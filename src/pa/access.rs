// SPDX-License-Identifier: Apache-2.0
//! Access points kept: per pin, cost rounds of candidates, each filtered by design-rule trials into
//! the directions (planar) and vias it may be reached by; the rounds stop once enough points are
//! kept.
//!
//! Stages, in order ([`gen_pin_access`]): the pin's merged shapes; per round, upper class outer and
//! lower class inner ([`gen_pin_access_cost_bounded`]): the round's candidates and their allowed
//! accesses ([`create_access_point`]), each planar direction tried ([`validate_ap_for_planar_access`],
//! [`filter_planar_access`]), the vias tried ([`filter_multiple_ap_accesses`],
//! [`filter_via_access`], [`check_via_planar_access`]), the points kept, the stopping test
//! ([`enough_access_points`]); finally each point's vias ordered by how far they stick out of the
//! pin ([`via_max_ext`]).
//!
//! Rules:
//! - a planar direction is tried only if allowed; its segment ends three layer-widths out (for a
//!   block, a pitch past the pin's extent); an end still INSIDE the pin (boundary included) drops
//!   the direction untried; otherwise the design-rule verdict decides;
//! - a standard cell's pin at or below the via-access layer (or in the via-in-pin range) gets no
//!   planar access; a layer without non-preferred tracks allows no wrong-way planar access;
//! - vias are the cut layer's single-cut vias in priority order, at most two (every one when
//!   retrying), plus — for a top-level port — those of the cut layer below; for a standard cell's
//!   or block's pin, a via whose shapes leave the cell is skipped (not when retrying); a via that
//!   sticks out of the pin is skipped when the via must stay in the pin (the via-in-pin range, or
//!   an enclosed-boundary point); a via is kept when a segment leaving it on its other layer passes
//!   in some direction (south, west, east, north, first to pass) — at most two per point;
//! - on a layer below the routing layers, a via whose pad makes the pin break the layer's LEF58_AREA
//!   rule, or whose cut sits nearer to a line end of the pin than the cut layer's
//!   LEF58_EOLENCLOSURE allows, is skipped, unless the pin then has no point at all (ours, see
//!   [`gen_pin_access`]);
//! - if no point got an access (for a standard cell: a via at or below the via-access layer, any
//!   access above it), every point's vias are tried again with the retry rules; a top-level port
//!   with a planar access skips the vias entirely;
//! - a point is kept when it has an access — for a standard cell at or below the via-access layer,
//!   an up via; the rounds stop when a top-level port has a point, or when the kept points,
//!   counting one per cluster of same-layer points within half a width, reach the minimum;
//! - a point's vias are ordered by the most they stick out of the pin, least first (stable).
//!
//! Not transcribed (a caller gets [`Unsupported`]): a nearby-track point that keeps an access (it
//! carries path segments, which the router would have to add to the route). The nearby-track
//! rounds themselves run as any other round, without the path segments: in the reference those
//! segments are only extra objects in the point's design-rule checks (`isPlanarViolationFree`,
//! `isViaViolationFree` add them with `addPAObj`), so they can only add markers and take accesses
//! away; a point that has no access without them has none with them, which is exact. A pin with
//! no shape the earlier rounds can use, or a stubborn terminal whose avoided via defs leave it no
//! via, reaches them and ends with no access point there. Taken as absent because the technologies here do not have them: the metal-width via
//! map, multi-mask layers (refused before this runs), right-way-on-grid-only layers, stubborn
//! terminals. A rect-only layer is unidirectional: no wrong-way planar access on it and no
//! wrong-way segment leaving a via onto it.

use std::collections::BTreeSet;

use crate::gc::{Marker, Owner};
use crate::pa::candidates::{merge_pin_shapes, round_candidates, ApType, Context, TermKind};
use crate::pa::verdict::{planar_markers, via_markers, TargetShape};
use crate::polygon90::{Edge, Polygon90Set, Rect};
use crate::tech::{Dir, LayerKind, ViaDef};

/// An access direction. `index` is the position in [`AccessPoint::access`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    E = 0,
    W = 1,
    S = 2,
    N = 3,
    U = 4,
    D = 5,
}

/// The planar directions, in the order they are tried.
pub const PLANAR: [Access; 4] = [Access::S, Access::W, Access::E, Access::N];

/// The router settings pin access reads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    /// `BOTTOM_ROUTING_LAYER` — the lowest layer a route may use.
    pub bottom_routing_layer: usize,
    pub via_access_layer: usize,
    /// The via-in-pin layer range, if set.
    pub via_in_pin: Option<(usize, usize)>,
    pub top_routing_layer: usize,
    pub min_std_cell_points: usize,
    pub min_macro_points: usize,
    pub use_nonpref_tracks: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AccessPoint {
    pub point: (i32, i32),
    pub layer: usize,
    pub lower: ApType,
    pub upper: ApType,
    /// E, W, S, N, U, D.
    pub access: [bool; 6],
    pub allow_via: bool,
    /// Single-cut vias (indices into `Tech::via_defs`), in order.
    pub vias: Vec<usize>,
}

impl AccessPoint {
    pub fn has(&self, d: Access) -> bool {
        self.access[d as usize]
    }
    fn set(&mut self, d: Access, v: bool) {
        self.access[d as usize] = v;
    }
    pub fn has_any(&self) -> bool {
        self.access.iter().any(|&a| a)
    }
    pub fn has_planar(&self) -> bool {
        PLANAR.iter().any(|&d| self.has(d))
    }
    /// The accesses as the design database stores them: bits N 1, S 2, E 4, W 8, U 16, D 32.
    pub fn db_access_bits(&self) -> u8 {
        [Access::N, Access::S, Access::E, Access::W, Access::U, Access::D].iter().enumerate().filter(|(_, &d)| self.has(d)).map(|(k, _)| 1u8 << k).sum()
    }
    /// The cost the pattern search reads: lower class plus four times the upper.
    pub fn cost(&self) -> i32 {
        self.lower as i32 + 4 * self.upper as i32
    }
}

/// A pin as its access points are searched.
pub struct Pin<'a> {
    pub cx: &'a Context<'a>,
    pub cfg: &'a Config,
    pub kind: TermKind,
    /// A block's pin (its planar segments end a pitch past the pin).
    pub is_block: bool,
    /// Its instance's placed box (none for a top-level port).
    pub boundary: Option<Rect>,
    /// The shapes the checks see: the instance's, or the port's.
    pub target: &'a [TargetShape],
    /// The owner of the trial shapes.
    pub owner: &'a Owner,
    /// The shapes a VIA trial is checked against when not `target`: a pin on a non-default-rule
    /// net without auto-taper is checked against every design shape (no target object), not
    /// only its own instance's or port's.
    pub via_target: Option<&'a [TargetShape]>,
    /// The via defs (indices into `Tech::via_defs`) a STUBBORN terminal's pin must not use — the
    /// LEF58_MAXSPACING pass's avoid list (`FlexPA::avoid_via_defs_`); `None` for any other pin.
    pub avoid: Option<&'a BTreeSet<usize>>,
}

/// What the search did, in order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    Round { lower: ApType, upper: ApType },
    Cand { point: (i32, i32), layer: usize, lower: ApType, upper: ApType },
    /// A planar trial: the segment's two stored points and the markers.
    Planar { point: (i32, i32), layer: usize, seg: ((i32, i32), (i32, i32)), markers: Vec<Marker> },
    VList { point: (i32, i32), layer: usize, try_all: bool, must_in_pin: bool, vias: Vec<usize> },
    /// A via considered: `None` checked, else the reason it was skipped (`B1`, `B2`, `P`); its
    /// extension when measured.
    VTry { via: usize, skip: Option<&'static str>, ext: Option<i32> },
    Via { point: (i32, i32), layer: usize, via: usize, seg: ((i32, i32), (i32, i32)), markers: Vec<Marker> },
    TryAll,
    State(AccessPoint),
    Enough { enough: bool, kept: usize },
    /// A kept point after its vias are ordered, with each via's extension.
    Apx(AccessPoint, Vec<i32>),
}

pub type Trace = Option<Vec<Event>>;

fn push(t: &mut Trace, e: impl FnOnce() -> Event) {
    if let Some(v) = t {
        v.push(e());
    }
}

/// A search step this transcription does not model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unsupported(pub &'static str);

/// The pin's shapes per routing layer: the merged set and its slices.
struct Shapes {
    sets: Vec<Polygon90Set>,
    rects: Vec<Vec<Rect>>,
    /// Whether a via no wire can make good later is skipped ([`pad_spoils_the_pin_area`],
    /// [`cut_is_too_near_a_line_end`], [`pad_covers_part_of_a_cut_edge`]).
    judge_pad: bool,
    /// The pin's cuts under each layer, unmerged.
    cuts_below: Vec<Vec<Rect>>,
}

/// The pin's cut shapes, filed under the routing layer right above them.
fn cuts_below(tech: &crate::tech::Tech, shapes: &[(usize, Rect)]) -> Vec<Vec<Rect>> {
    let mut out = vec![Vec::new(); tech.layers.len()];
    for &(l, r) in shapes {
        if tech.layers[l].kind == LayerKind::Cut && tech.layers.get(l + 1).is_some_and(|m| m.kind == LayerKind::Routing) {
            out[l + 1].push(r);
        }
    }
    out
}

/// Every kept access point of a pin whose shapes (design coordinates) are `shapes`.
///
/// DIVERGENCE, deliberate (D16, D18, D19): first without the vias whose pad spoils the pin's area
/// ([`pad_spoils_the_pin_area`]) or covers part of an edge of a cut below
/// ([`pad_covers_part_of_a_cut_edge`]) or whose cut is too near a line end
/// ([`cut_is_too_near_a_line_end`]), and without the nearby-track rounds; only a pin left with no
/// point is searched again as the reference searches it, so none loses its last access.
pub fn gen_pin_access(pin: &Pin<'_>, shapes: &[(usize, Rect)], trace: &mut Trace) -> Result<Vec<AccessPoint>, Unsupported> {
    let layers = &pin.cx.tech.layers;
    let judged = |l: usize| {
        l < pin.cfg.bottom_routing_layer && (!layers[l].lef58_area.is_empty() || layers.get(l + 1).is_some_and(|c| !c.eol_overhangs_below.is_empty()))
    };
    let cuts = cuts_below(pin.cx.tech, shapes);
    if shapes.iter().any(|s| judged(s.0)) || cuts.iter().take(pin.cfg.bottom_routing_layer).any(|c| !c.is_empty()) {
        let mut first: Trace = trace.as_ref().map(|_| Vec::new());
        let aps = gen_pin_access_rounds(pin, shapes, true, &mut first)?;
        if !aps.is_empty() {
            if let (Some(t), Some(f)) = (trace.as_mut(), first) {
                t.extend(f);
            }
            return Ok(aps);
        }
    }
    gen_pin_access_rounds(pin, shapes, false, trace)
}

/// The rounds over a pin, until enough points are kept.
fn gen_pin_access_rounds(pin: &Pin<'_>, shapes: &[(usize, Rect)], judge_pad: bool, trace: &mut Trace) -> Result<Vec<AccessPoint>, Unsupported> {
    let mut sets = merge_pin_shapes(pin.cx.tech, shapes);
    let rects = sets.iter_mut().map(|s| s.rectangles()).collect();
    let mut sh = Shapes { sets, rects, judge_pad, cuts_below: cuts_below(pin.cx.tech, shapes) };
    let mut aps: Vec<AccessPoint> = Vec::new();
    let mut apset: BTreeSet<((i32, i32), usize)> = BTreeSet::new();
    let mut enough = false;
    for upper in [ApType::OnGrid, ApType::HalfGrid, ApType::Center, ApType::EncOpt, ApType::NearbyGrid] {
        for lower in [ApType::OnGrid, ApType::HalfGrid, ApType::Center, ApType::EncOpt] {
            if upper == ApType::NearbyGrid && (judge_pad || !aps.is_empty()) {
                continue;
            }
            if enough {
                break;
            }
            enough = gen_pin_access_cost_bounded(pin, &mut sh, &mut aps, &mut apset, lower, upper, trace)?;
        }
    }
    for ap in &mut aps {
        let exts = sort_via_defs(pin, ap, &sh.rects[ap.layer]);
        push(trace, || Event::Apx(ap.clone(), exts));
    }
    Ok(aps)
}

/// A point's vias ordered by how far they stick out of the pin, least first (stable); returns the
/// extensions in the new order.
pub fn sort_via_defs(pin: &Pin<'_>, ap: &mut AccessPoint, pin_rects: &[Rect]) -> Vec<i32> {
    let mut sorted: Vec<(usize, i32)> = ap.vias.iter().map(|&v| (v, via_max_ext(pin, ap, pin_rects, &pin.cx.tech.via_defs[v]))).collect();
    sorted.sort_by_key(|&(_, e)| e);
    ap.vias = sorted.iter().map(|&(v, _)| v).collect();
    sorted.iter().map(|&(_, e)| e).collect()
}

/// One round: candidates, their filters, the points kept; whether enough are kept now.
/// Errors on a nearby-track point that keeps an access (its path segments are not transcribed).
#[allow(clippy::too_many_arguments)]
fn gen_pin_access_cost_bounded(pin: &Pin<'_>, sh: &mut Shapes, aps: &mut Vec<AccessPoint>, apset: &mut BTreeSet<((i32, i32), usize)>, lower: ApType, upper: ApType, trace: &mut Trace) -> Result<bool, Unsupported> {
    let cands = round_candidates(pin.cx, &mut sh.sets, pin.kind, pin.cfg.top_routing_layer, lower, upper, apset);
    push(trace, || Event::Round { lower, upper });
    for c in &cands {
        push(trace, || Event::Cand { point: (c.x, c.y), layer: c.layer, lower: c.lower, upper: c.upper });
    }
    let mut new_aps: Vec<AccessPoint> = cands.iter().map(|c| create_access_point(pin, (c.x, c.y), c.layer, c.lower, c.upper)).collect();
    for ap in &mut new_aps {
        validate_ap_for_planar_access(pin, sh, ap, trace);
    }
    filter_multiple_ap_accesses(pin, sh, &mut new_aps, trace);
    for ap in &new_aps {
        push(trace, || Event::State(ap.clone()));
    }
    if nearby_round_keeps_access(lower, upper, &new_aps) {
        return Err(Unsupported("a nearby-track point with an access"));
    }
    let std_cell = pin.kind == TermKind::StdCell;
    for ap in new_aps {
        if !ap.has_any() {
            continue;
        }
        if std_cell && ap.layer <= pin.cfg.via_access_layer && !ap.has(Access::U) {
            continue;
        }
        aps.push(ap);
    }
    let enough = enough_access_points(pin, aps);
    push(trace, || Event::Enough { enough, kept: aps.len() });
    Ok(enough)
}

/// A nearby-track round's point with any access after the filters: the only case the missing path
/// segments could change (they only add design-rule objects, so they can only take an access away),
/// and the case whose point the router would extend with them (`addApPathSegs`): not modelled.
fn nearby_round_keeps_access(lower: ApType, upper: ApType, aps: &[AccessPoint]) -> bool {
    (lower == ApType::NearbyGrid || upper == ApType::NearbyGrid) && aps.iter().any(|a| a.has_any())
}

fn in_via_in_pin(cfg: &Config, layer: usize) -> bool {
    cfg.via_in_pin.is_some_and(|(lo, hi)| layer >= lo && layer <= hi)
}

/// `isRoutableLayer` (OpenROAD #11772): a routing layer between the bottom and top routing layers.
pub fn is_routable_layer(pin: &Pin<'_>, layer: usize) -> bool {
    layer >= pin.cfg.bottom_routing_layer && layer <= pin.cfg.top_routing_layer && pin.cx.tech.layers.get(layer).is_some_and(|l| l.kind == LayerKind::Routing)
}

/// `hasRoutableLayerAbove`: some routable layer above `layer`, up to the top routing layer.
pub fn has_routable_layer_above(pin: &Pin<'_>, layer: usize) -> bool {
    (layer + 2..=pin.cfg.top_routing_layer).step_by(2).any(|l| is_routable_layer(pin, l))
}

/// `hasRoutableLayerBelow`: some routable layer below `layer`, down to the bottom routing layer.
pub fn has_routable_layer_below(pin: &Pin<'_>, layer: usize) -> bool {
    let mut l = layer as i64 - 2;
    while l >= pin.cfg.bottom_routing_layer as i64 {
        if is_routable_layer(pin, l as usize) {
            return true;
        }
        l -= 2;
    }
    false
}

/// A candidate's allowed accesses: every planar direction unless planar access is barred on the
/// layer, wrong-way ones only with non-preferred tracks and never on a unidirectional (rect-only)
/// layer.
///
/// ⛔ `createMultipleAccessPoints` at the f11b4276 pin (OpenROAD #11772): a standard cell's
/// terminal has no planar access on the via-in-pin layers or at or below the via-access layer,
/// and always via access; a macro's or a port's, both. Any OTHER instance's terminal has planar
/// access on a routable layer ([`is_routable_layer`]) and via access when a routable layer lies
/// above or below its own.
pub fn create_access_point(pin: &Pin<'_>, point: (i32, i32), layer: usize, lower: ApType, upper: ApType) -> AccessPoint {
    let cfg = pin.cfg;
    let (allow_planar, allow_via) = match pin.kind {
        TermKind::StdCell => (!(in_via_in_pin(cfg, layer) || layer <= cfg.via_access_layer), true),
        TermKind::Macro | TermKind::Io => (true, true),
        TermKind::Other => (is_routable_layer(pin, layer), has_routable_layer_above(pin, layer) || has_routable_layer_below(pin, layer)),
    };
    let mut ap = AccessPoint { point, layer, lower, upper, access: [false; 6], allow_via, vias: Vec::new() };
    for d in PLANAR {
        ap.set(d, allow_planar);
    }
    let l = &pin.cx.tech.layers[layer];
    if allow_planar && (l.is_unidirectional() || !cfg.use_nonpref_tracks) {
        match l.dir {
            Dir::Horizontal => {
                ap.set(Access::N, false);
                ap.set(Access::S, false);
            }
            Dir::Vertical => {
                ap.set(Access::W, false);
                ap.set(Access::E, false);
            }
            _ => {}
        }
    }
    // Right-way-on-grid-only forbids off-track right-way planar access: unless the point is on a
    // track across the layer (its lower class OnGrid), no access along the layer's direction.
    if allow_planar && l.right_way_on_grid_only && lower != ApType::OnGrid {
        match l.dir {
            Dir::Horizontal => {
                ap.set(Access::W, false);
                ap.set(Access::E, false);
            }
            Dir::Vertical => {
                ap.set(Access::N, false);
                ap.set(Access::S, false);
            }
            _ => {}
        }
    }
    ap
}

fn validate_ap_for_planar_access(pin: &Pin<'_>, sh: &Shapes, ap: &mut AccessPoint, trace: &mut Trace) -> bool {
    let mut allow = false;
    for d in PLANAR {
        allow |= filter_planar_access(pin, sh, ap, d, trace);
    }
    allow
}

/// The segment's two points as stored: toward W or S the far end first.
fn stored(d: Access, begin: (i32, i32), end: (i32, i32)) -> ((i32, i32), (i32, i32)) {
    if matches!(d, Access::W | Access::S) {
        (end, begin)
    } else {
        (begin, end)
    }
}

fn filter_planar_access(pin: &Pin<'_>, sh: &Shapes, ap: &mut AccessPoint, d: Access, trace: &mut Trace) -> bool {
    if !ap.has(d) {
        return false;
    }
    let end = gen_end_point(pin, &sh.rects[ap.layer], ap.point, ap.layer, d);
    if !is_point_outside_shapes(end, &sh.rects[ap.layer]) {
        ap.set(d, false);
        return false;
    }
    let markers = planar_markers(pin.cx.tech, pin.target, pin.owner, ap.point, ap.layer, end);
    let no_drv = markers.is_empty();
    push(trace, || Event::Planar { point: ap.point, layer: ap.layer, seg: stored(d, ap.point, end), markers });
    ap.set(d, no_drv);
    no_drv
}

/// Three widths of `layer` out from `begin` in `d`; for a block, a pitch past the pin's extent.
fn gen_end_point(pin: &Pin<'_>, rects: &[Rect], begin: (i32, i32), layer: usize, d: Access) -> (i32, i32) {
    let l = &pin.cx.tech.layers[layer];
    let step = 3 * l.width;
    let (mut x, mut y) = begin;
    let ext = pin.is_block.then(|| extents(rects));
    match (d, ext) {
        (Access::W, Some(e)) => x = e.xl - l.pitch,
        (Access::W, None) => x -= step,
        (Access::E, Some(e)) => x = e.xh + l.pitch,
        (Access::E, None) => x += step,
        (Access::S, Some(e)) => y = e.yl - l.pitch,
        (Access::S, None) => y -= step,
        (Access::N, Some(e)) => y = e.yh + l.pitch,
        (Access::N, None) => y += step,
        _ => unreachable!("a planar direction"),
    }
    (x, y)
}

fn extents(rects: &[Rect]) -> Rect {
    let mut e = rects[0];
    for r in &rects[1..] {
        e = Rect::new(e.xl.min(r.xl), e.yl.min(r.yl), e.xh.max(r.xh), e.yh.max(r.yh));
    }
    e
}

/// Outside every shape of the layer; a point on a shape's boundary is inside.
fn is_point_outside_shapes(p: (i32, i32), rects: &[Rect]) -> bool {
    !rects.iter().any(|r| r.contains(p.0, p.1))
}

fn filter_multiple_ap_accesses(pin: &Pin<'_>, sh: &Shapes, aps: &mut [AccessPoint], trace: &mut Trace) {
    if pin.kind == TermKind::Io && aps.iter().any(|ap| ap.has_planar()) {
        return;
    }
    let va = pin.cfg.via_access_layer;
    let mut has_access = false;
    for ap in aps.iter_mut() {
        filter_via_access(pin, sh, ap, false, trace);
        has_access |= if pin.kind == TermKind::StdCell { (ap.layer <= va && ap.has(Access::U)) || (ap.layer > va && ap.has_any()) } else { ap.has_any() };
    }
    if !has_access {
        push(trace, || Event::TryAll);
        for ap in aps.iter_mut() {
            filter_via_access(pin, sh, ap, true, trace);
        }
    }
}

/// The first `max` vias of the cut layer in priority order — at least one, even when `max` is not
/// positive (the reference checks the count only after adding) — skipping, for a stubborn
/// terminal, the via defs on its avoid list BEFORE they count (`getPriorityViaDefs`: `continue`
/// ahead of the push and the limit test).
fn get_priority_via_defs(pin: &Pin<'_>, cut: usize, max: i64) -> Vec<usize> {
    let mut out = Vec::new();
    if let Some(vias) = pin.cx.via_priority.get(&cut) {
        for &v in vias {
            if pin.avoid.is_some_and(|a| a.contains(&v)) {
                continue;
            }
            out.push(v);
            if out.len() as i64 >= max {
                break;
            }
        }
    }
    out
}

fn filter_via_access(pin: &Pin<'_>, sh: &Shapes, ap: &mut AccessPoint, try_all: bool, trace: &mut Trace) {
    if !ap.allow_via {
        return;
    }
    let cfg = pin.cfg;
    let layer = ap.layer;
    let must_in_pin = in_via_in_pin(cfg, layer)
        || (ap.lower == ApType::EncOpt && ap.upper != ApType::NearbyGrid)
        || (ap.upper == ApType::EncOpt && ap.lower != ApType::NearbyGrid);
    let max_vias: i64 = if try_all { i64::from(i32::MAX) } else { 2 };
    let mut via_defs: Vec<usize> = Vec::new();
    // ⛔ OpenROAD #11772: up vias when a routable layer lies above; down vias for a terminal that is
    // neither a standard cell's nor a macro's (a port's, or another instance's) when one lies below.
    let allow_up = has_routable_layer_above(pin, layer);
    let allow_down = !matches!(pin.kind, TermKind::StdCell | TermKind::Macro) && has_routable_layer_below(pin, layer);
    if allow_up {
        via_defs.extend(get_priority_via_defs(pin, layer + 1, max_vias));
    }
    if allow_down {
        let remaining = max_vias - via_defs.len() as i64;
        via_defs.extend(get_priority_via_defs(pin, layer - 1, remaining));
    }
    push(trace, || Event::VList { point: ap.point, layer, try_all, must_in_pin, vias: via_defs.clone() });
    let mut valid = 0;
    for v in via_defs {
        let vd = &pin.cx.tech.via_defs[v];
        if let (Some(b), false) = (pin.boundary, try_all) {
            if !contains_rect(b, shift(vd.layer1_bbox(), ap.point)) {
                push(trace, || Event::VTry { via: v, skip: Some("B1"), ext: None });
                continue;
            }
            if !contains_rect(b, shift(vd.layer2_bbox(), ap.point)) {
                push(trace, || Event::VTry { via: v, skip: Some("B2"), ext: None });
                continue;
            }
        }
        let ext = via_max_ext(pin, ap, &sh.rects[layer], vd);
        if must_in_pin && ext > 0 {
            push(trace, || Event::VTry { via: v, skip: Some("P"), ext: Some(ext) });
            continue;
        }
        if sh.judge_pad && vd.layer1 == layer && pad_spoils_the_pin_area(pin, sh, layer, shift(vd.layer1_bbox(), ap.point)) {
            push(trace, || Event::VTry { via: v, skip: Some("A"), ext: Some(ext) });
            continue;
        }
        if sh.judge_pad && vd.layer1 == layer && cut_is_too_near_a_line_end(pin, sh, layer, vd, ap.point) {
            push(trace, || Event::VTry { via: v, skip: Some("E"), ext: Some(ext) });
            continue;
        }
        if sh.judge_pad && vd.layer1 == layer && pad_covers_part_of_a_cut_edge(pin, sh, layer, vd, ap.point) {
            push(trace, || Event::VTry { via: v, skip: Some("C"), ext: Some(ext) });
            continue;
        }
        push(trace, || Event::VTry { via: v, skip: None, ext: Some(ext) });
        if check_via_planar_access(pin, sh, ap, v, trace) {
            ap.vias.push(v);
            if vd.layer1 == layer {
                ap.set(Access::U, true);
            } else {
                ap.set(Access::D, true);
            }
            valid += 1;
            if valid >= 2 {
                break;
            }
        }
    }
}

/// Whether a via pad turns a pin that meets its layer's LEF58_AREA rules into a shape that does
/// not: an EXCEPTRECTANGLE rule spares the pin as long as it is a rectangle, and a pad sticking
/// out of it ends that.
///
/// DIVERGENCE, deliberate (D16 of the divergence register; the reference with internal patch
/// 0027). The reference never reports this shape: its area check passes over any polygon with a
/// fixed edge, taking library metal as clean, and pin access runs without the area rules. Only on
/// a layer below the bottom routing layer, where no wire or patch can make the shape larger
/// later.
fn pad_spoils_the_pin_area(pin: &Pin<'_>, sh: &Shapes, layer: usize, pad: Rect) -> bool {
    let rules = &pin.cx.tech.layers[layer].lef58_area;
    if layer >= pin.cfg.bottom_routing_layer || rules.is_empty() {
        return false;
    }
    let breaks = |mut set: Polygon90Set| {
        set.polygons().into_iter().any(|mut poly| {
            let slices = poly.rectangles();
            let area = slices.iter().map(|r| i64::from(r.xh - r.xl) * i64::from(r.yh - r.yl)).sum();
            let is_rect = crate::polygon_formation::polygons_with_holes(&slices).first().is_some_and(|p| p.outer.len() == 4);
            rules.violated(is_rect, &poly.max_rectangles(), area).is_some()
        })
    };
    let mut with_pad = sh.sets[layer].clone();
    with_pad.insert_rect(pad);
    breaks(with_pad) && !breaks(sh.sets[layer].clone())
}

/// Whether a cut of the via, placed on the pin, sits nearer to a line end of the metal below (the
/// pin and the via's pad together) than a LEF58_EOLENCLOSURE rule of the cut layer allows. A line
/// end: a boundary edge shorter than the rule's width with both corners convex; it counts where
/// it faces away from the cut, over a stretch of the cut's edge.
///
/// DIVERGENCE, deliberate (D18 of the divergence register). The database keeps these rules as
/// text only and nothing in the reference reads them. Only on a layer below the bottom routing
/// layer, where no wire or patch can carry the metal further later.
fn cut_is_too_near_a_line_end(pin: &Pin<'_>, sh: &Shapes, layer: usize, vd: &ViaDef, at: (i32, i32)) -> bool {
    let cut_layer = &pin.cx.tech.layers[vd.cut];
    if layer >= pin.cfg.bottom_routing_layer || cut_layer.eol_overhangs_below.is_empty() {
        return false;
    }
    let mut metal = sh.sets[layer].clone();
    for f in &vd.layer1_figs {
        metal.insert_rect(shift(*f, at));
    }
    let edges = metal.boundary_edges();
    // a corner is convex when the edge across it leaves toward the inside
    let convex = |e: &Edge, end: i32| {
        edges.iter().any(|o| {
            o.vertical != e.vertical && o.line == end && o.low <= e.line && e.line <= o.high && if e.inner_increasing { o.low == e.line } else { o.high == e.line }
        })
    };
    vd.cut_figs.iter().map(|f| shift(*f, at)).any(|c| {
        let class = cut_layer.cut_class_of(c.dx().min(c.dy()), c.dx().max(c.dy())).checked_sub(1);
        cut_layer.eol_overhangs_below.iter().filter(|r| r.class.is_none() || r.class == class).any(|r| {
            edges.iter().any(|e| {
                let (lo, hi, side_lo, side_hi) = if e.vertical { (c.yl, c.yh, c.xl, c.xh) } else { (c.xl, c.xh, c.yl, c.yh) };
                let reach = if e.inner_increasing { side_lo - e.line } else { e.line - side_hi };
                (0..r.overhang).contains(&reach) && e.low.max(lo) < e.high.min(hi) && e.high - e.low < r.eol_width && convex(e, e.low) && convex(e, e.high)
            })
        })
    })
}

/// Whether the via's pad makes the metal above one of the pin's own cuts step along an edge of that
/// cut: the pin ends flush with the edge, and the pad reaches past it over a part of its length
/// only. The edge then is flush for the rest, a stretch shorter than the cut, which no rule for
/// cut edges expects; a pad past the whole edge, or past none of it, leaves it as the library or a
/// larger enclosure has it.
///
/// DIVERGENCE, deliberate (D19 of the divergence register). The reference does not look at the cuts
/// under a pin. Only on a layer below the bottom routing layer, where no wire can cover the rest of
/// the edge later.
fn pad_covers_part_of_a_cut_edge(pin: &Pin<'_>, sh: &Shapes, layer: usize, vd: &ViaDef, at: (i32, i32)) -> bool {
    if layer >= pin.cfg.bottom_routing_layer || sh.cuts_below[layer].is_empty() {
        return false;
    }
    let mut pad = Polygon90Set::new();
    for f in &vd.layer1_figs {
        pad.insert_rect(shift(*f, at));
    }
    let pad = pad.rectangles();
    // How much of a strip one unit wide the shapes cover: the area is the length.
    let covered = |rects: &[Rect], s: &Rect| -> i64 {
        rects.iter().map(|r| i64::from((r.xh.min(s.xh) - r.xl.max(s.xl)).max(0)) * i64::from((r.yh.min(s.yh) - r.yl.max(s.yl)).max(0))).sum()
    };
    sh.cuts_below[layer].iter().any(|c| {
        let strips = [
            Rect::new(c.xl - 1, c.yl, c.xl, c.yh),
            Rect::new(c.xh, c.yl, c.xh + 1, c.yh),
            Rect::new(c.xl, c.yl - 1, c.xh, c.yl),
            Rect::new(c.xl, c.yh, c.xh, c.yh + 1),
        ];
        strips.iter().any(|s| {
            let length = i64::from(s.dx().max(s.dy()));
            covered(&sh.rects[layer], s) == 0 && (1..length).contains(&covered(&pad, s))
        })
    })
}

fn shift(r: Rect, p: (i32, i32)) -> Rect {
    Rect::new(r.xl + p.0, r.yl + p.1, r.xh + p.0, r.yh + p.1)
}

fn contains_rect(outer: Rect, inner: Rect) -> bool {
    outer.xl <= inner.xl && outer.yl <= inner.yl && inner.xh <= outer.xh && inner.yh <= outer.yh
}

fn check_via_planar_access(pin: &Pin<'_>, sh: &Shapes, ap: &AccessPoint, v: usize, trace: &mut Trace) -> bool {
    PLANAR.iter().any(|&d| check_directional_via_access(pin, sh, ap, v, d, trace))
}

/// The via, and a segment leaving it on its other layer in `d`: wrong-way only with non-preferred
/// tracks and a layer that is not unidirectional; the end three of that layer's widths out.
fn check_directional_via_access(pin: &Pin<'_>, sh: &Shapes, ap: &AccessPoint, v: usize, d: Access, trace: &mut Trace) -> bool {
    let tech = pin.cx.tech;
    let vd = &tech.via_defs[v];
    let target_layer = if vd.layer1 == ap.layer { vd.layer2 } else { vd.layer1 };
    let tl = &tech.layers[target_layer];
    let vert = matches!(d, Access::S | Access::N);
    let wrong = (tl.is_horizontal() && vert) || (tl.is_vertical() && !vert);
    if wrong && (!pin.cfg.use_nonpref_tracks || tl.is_unidirectional()) {
        return false;
    }
    let end = gen_end_point(pin, &sh.rects[ap.layer], ap.point, target_layer, d);
    let markers = via_markers(tech, pin.via_target.unwrap_or(pin.target), pin.owner, ap.point, ap.layer, vd, end);
    let ok = markers.is_empty();
    push(trace, || Event::Via { point: ap.point, layer: ap.layer, via: v, seg: stored(d, ap.point, end), markers });
    ok
}

/// How far the via's shape on the access point's layer sticks out of the pin: over the overlap's
/// horizontal slices the x overhang; unless the point is within three widths of the cell's left or
/// right side, also the y overhang (over vertical slices when there is more than one).
///
/// Rules (reference `FlexPA::viaMaxExt`, since the b6cfa691 pin): the via shape measured is the
/// one on the point's layer (layer 1 for an up via, layer 2 for a down via), not always layer 1;
/// and a via whose shape has no positive-area overlap with the pin ranks WORST (`i32::MAX`), where
/// it used to rank first with no overhang.
pub fn via_max_ext(pin: &Pin<'_>, ap: &AccessPoint, pin_rects: &[Rect], vd: &ViaDef) -> i32 {
    let bx = shift(if vd.layer1 == ap.layer { vd.layer1_bbox() } else { vd.layer2_bbox() }, ap.point);
    let w = pin.cx.tech.layers[ap.layer].width;
    let side_bound = pin.boundary.is_some_and(|b| ap.point.0 <= b.xl + 3 * w || ap.point.0 >= b.xh - 3 * w);
    let pieces: Vec<Rect> = pin_rects
        .iter()
        .filter_map(|r| {
            // Not `Rect::new`: it orders the corners, and would turn an empty overlap into a box.
            let c = Rect { xl: r.xl.max(bx.xl), yl: r.yl.max(bx.yl), xh: r.xh.min(bx.xh), yh: r.yh.min(bx.yh) };
            (c.xl < c.xh && c.yl < c.yh).then_some(c)
        })
        .collect();
    if pieces.is_empty() {
        return i32::MAX;
    }
    let horizontal = slices(&pieces, false);
    let mut max_ext = 0;
    for r in &horizontal {
        max_ext = max_ext.max(bx.xh - r.xh).max(r.xl - bx.xl);
    }
    if !side_bound {
        let rs = if horizontal.len() > 1 { slices(&pieces, true) } else { horizontal };
        for r in &rs {
            max_ext = max_ext.max(bx.yh - r.yh).max(r.yl - bx.yl);
        }
    }
    max_ext
}

/// The union of `pieces` sliced into rectangles: horizontally (the set's own slicing), or
/// vertically (transposed).
fn slices(pieces: &[Rect], vertical: bool) -> Vec<Rect> {
    let t = |r: &Rect| if vertical { Rect::new(r.yl, r.xl, r.yh, r.xh) } else { *r };
    let mut set = Polygon90Set::new();
    for r in pieces {
        set.insert_rect(t(r));
    }
    set.rectangles().iter().map(t).collect()
}

/// A standard cell's or a macro's pin needs enough SPARSE points: one per point that has no later
/// same-layer point within half the layer's width of it; any other (a port's, or since OpenROAD
/// #11772 another instance's) one point.
fn enough_access_points(pin: &Pin<'_>, aps: &[AccessPoint]) -> bool {
    if matches!(pin.kind, TermKind::StdCell | TermKind::Macro) {
        return enough_sparse_points(pin, aps);
    }
    !aps.is_empty()
}

fn enough_sparse_points(pin: &Pin<'_>, aps: &[AccessPoint]) -> bool {
    let mut n = aps.len();
    for i in 0..aps.len() {
        let h = pin.cx.tech.layers[aps[i].layer].width / 2;
        let b = Rect::new(aps[i].point.0 - h, aps[i].point.1 - h, aps[i].point.0 + h, aps[i].point.1 + h);
        if aps[i + 1..].iter().any(|a| a.layer == aps[i].layer && b.contains(a.point.0, a.point.1)) {
            n -= 1;
        }
    }
    match pin.kind {
        TermKind::StdCell => n >= pin.cfg.min_std_cell_points,
        TermKind::Macro => n >= pin.cfg.min_macro_points,
        TermKind::Io | TermKind::Other => false,
    }
}


#[cfg(test)]
mod tests {
    use super::*;

    /// The gc test technology with one via: l2 → c3 → l4 (170 square below and in the cut, 140
    /// square above).
    fn tech() -> crate::tech::Tech {
        let mut t = crate::gc::tests::tech();
        let sq = |h: i32| Rect::new(-h, -h, h, h);
        t.via_defs.push(ViaDef { name: "v".into(), is_default: true, layer1: 2, cut: 3, layer2: 4, layer1_figs: vec![sq(85)], cut_figs: vec![sq(85)], layer2_figs: vec![sq(70)], cut_class: None });
        t
    }

    fn cfg(use_nonpref_tracks: bool) -> Config {
        Config { bottom_routing_layer: 2, via_access_layer: 2, via_in_pin: None, top_routing_layer: 4, min_std_cell_points: 3, min_macro_points: 3, use_nonpref_tracks }
    }

    fn shapes(t: &crate::tech::Tech, rects: &[(usize, Rect)]) -> Shapes {
        let mut sets = merge_pin_shapes(t, rects);
        let merged = sets.iter_mut().map(|s| s.rectangles()).collect();
        Shapes { sets, rects: merged, judge_pad: true, cuts_below: cuts_below(t, rects) }
    }

    fn ap(point: (i32, i32), layer: usize) -> AccessPoint {
        AccessPoint { point, layer, lower: ApType::OnGrid, upper: ApType::OnGrid, access: [false; 6], allow_via: true, vias: vec![] }
    }

    /// Two more vias on the same cut: `w` (wide below: 400 × 170) and `x` (like `v`, but not a
    /// default via — an equal priority would REPLACE `v`, see the next test).
    fn tech3() -> crate::tech::Tech {
        let mut t = tech();
        let sq = |h: i32| Rect::new(-h, -h, h, h);
        t.via_defs.push(ViaDef { name: "w".into(), is_default: true, layer1: 2, cut: 3, layer2: 4, layer1_figs: vec![Rect::new(-200, -85, 200, 85)], cut_figs: vec![sq(85)], layer2_figs: vec![sq(70)], cut_class: None });
        t.via_defs.push(ViaDef { name: "x".into(), is_default: false, layer1: 2, cut: 3, layer2: 4, layer1_figs: vec![sq(85)], cut_figs: vec![sq(85)], layer2_figs: vec![sq(70)], cut_class: None });
        t
    }

    /// Vias of EQUAL priority on a cut layer: the later one replaces the earlier (the reference
    /// assigns into a map keyed by priority).
    #[test]
    fn an_equal_priority_via_replaces_the_earlier() {
        let mut t = tech();
        let v2 = ViaDef { name: "v2".into(), ..t.via_defs[0].clone() };
        t.via_defs.push(v2);
        assert_eq!(crate::pa::candidates::via_priority(&t)[&3], vec![1]);
    }

    /// Rule: a pin no earlier round can use reaches the nearby-track rounds; when they make no
    /// point either, the pin ends with no access point (not a refusal). Witnessed by upstream's
    /// pa_above_top_layer (a8d25bb0e6): a cell pin whose only shape is on a cut layer, and one
    /// whose only shape lies above the top routing layer (here l4 with the top at l2).
    #[test]
    fn a_pin_no_round_can_use_ends_with_no_access_point() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let mut trace = Some(Vec::new());
        let got = gen_pin_access(&pin, &[(3, Rect::new(-85, -85, 85, 85))], &mut trace);
        assert_eq!(got, Ok(vec![]));
        let rounds = trace.unwrap().iter().filter(|e| matches!(e, Event::Round { upper: ApType::NearbyGrid, .. })).count();
        assert_eq!(rounds, 4);
        let low = Config { top_routing_layer: 2, ..cfg(true) };
        let pin2 = Pin { cfg: &low, ..pin };
        assert_eq!(gen_pin_access(&pin2, &[(4, Rect::new(-2000, -2000, 2000, 2000))], &mut None), Ok(vec![]));
    }

    /// Rule (nearby-track rounds, `FlexPA::createSingleAccessPoint` / `isPlanarViolationFree` /
    /// `isViaViolationFree`): a nearby-track point carries path segments that the reference adds
    /// to its design-rule checks as extra objects (they can only add markers), and that the router
    /// adds to the route when the point is used. So a nearby round whose points end with no access
    /// is exact without them, and only a nearby point that keeps an access is refused. Seen on the
    /// max-spacing re-runs: every nearby point of the stubborn terminals ends with no access (no via
    /// def left, no planar access), and those terminals then fall back (DRT-355).
    #[test]
    fn only_a_nearby_point_that_keeps_an_access_is_refused() {
        let mut a = ap((0, 0), 2);
        a.upper = ApType::NearbyGrid;
        assert!(!nearby_round_keeps_access(ApType::OnGrid, ApType::NearbyGrid, std::slice::from_ref(&a)));
        a.access[Access::U as usize] = true;
        assert!(nearby_round_keeps_access(ApType::OnGrid, ApType::NearbyGrid, std::slice::from_ref(&a)));
        assert!(nearby_round_keeps_access(ApType::NearbyGrid, ApType::OnGrid, std::slice::from_ref(&a)));
        assert!(!nearby_round_keeps_access(ApType::OnGrid, ApType::EncOpt, std::slice::from_ref(&a)), "not a nearby round");
        assert!(!nearby_round_keeps_access(ApType::OnGrid, ApType::NearbyGrid, &[]));
    }

    /// Rule (`FlexPA::getPriorityViaDefs`, LEF58_MAXSPACING): for a STUBBORN terminal a via def
    /// on the avoid list is skipped before it counts towards the limit — the two vias tried are
    /// the first two NOT avoided; a terminal that is not stubborn (no list) tries the first two.
    #[test]
    fn a_stubborn_pin_skips_avoided_vias_before_the_limit() {
        let t = tech3();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        // Priority on cut 3: the default `v` (0) and `w` (1), then `x` (2).
        assert_eq!(get_priority_via_defs(&pin, 3, 2), [0, 1]);
        let avoid = BTreeSet::from([0]);
        let stubborn = Pin { avoid: Some(&avoid), ..pin };
        assert_eq!(get_priority_via_defs(&stubborn, 3, 2), [1, 2]);
        let all = BTreeSet::from([0, 1, 2]);
        let none_left = Pin { avoid: Some(&all), ..stubborn };
        assert!(get_priority_via_defs(&none_left, 3, 2).is_empty());
    }

    /// Rule (OpenROAD #11772, `createMultipleAccessPoints`): a standard cell's terminal has no
    /// planar access at or below the via-access layer and always via access; a macro's or a
    /// port's has both. A terminal of any OTHER instance has planar access only on a routable
    /// layer (a routing layer between the bottom and top routing layers) and via access only when
    /// a routable layer lies above or below its own.
    #[test]
    fn an_other_instance_terminal_takes_access_from_the_routable_layers() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let owner = Owner::Net("n".into());
        let flags = |kind, c: &Config, layer| {
            let pin = Pin { cx: &cx, cfg: c, kind, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let a = create_access_point(&pin, (0, 0), layer, ApType::OnGrid, ApType::OnGrid);
            (a.has_planar(), a.allow_via)
        };
        let full = cfg(true);
        let only_l2 = Config { top_routing_layer: 2, ..cfg(true) };
        let only_l4 = Config { bottom_routing_layer: 4, ..cfg(true) };
        assert_eq!(flags(TermKind::Other, &full, 2), (true, true), "l4 above");
        assert_eq!(flags(TermKind::Other, &full, 4), (true, true), "l2 below");
        assert_eq!(flags(TermKind::Other, &only_l2, 2), (true, false), "nothing above or below");
        assert_eq!(flags(TermKind::Other, &only_l2, 4), (false, true), "l4 above the top; l2 below");
        assert_eq!(flags(TermKind::Other, &only_l4, 2), (false, true), "l2 below the bottom; l4 above");
        assert_eq!(flags(TermKind::StdCell, &only_l2, 2), (false, true));
        assert_eq!(flags(TermKind::StdCell, &full, 4), (true, true));
        assert_eq!(flags(TermKind::Macro, &only_l2, 4), (true, true));
        assert_eq!(flags(TermKind::Io, &only_l2, 4), (true, true));
    }

    /// Rule (OpenROAD #11772, `filterViaAccess`): up vias when a ROUTABLE layer lies above the
    /// point's (not merely when the next layer is within the top routing layer); down vias only
    /// for a terminal that is neither a standard cell's nor a macro's — a port's or another
    /// instance's — and only onto a routable layer below (here l4 down to l2 through c3).
    #[test]
    fn up_and_down_vias_follow_the_routable_layers() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let owner = Owner::Net("n".into());
        let sh = shapes(&t, &[(2, Rect::new(-2000, -2000, 2000, 2000)), (4, Rect::new(-2000, -2000, 2000, 2000))]);
        let listed = |kind, c: &Config, layer| {
            let pin = Pin { cx: &cx, cfg: c, kind, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let mut trace = Some(Vec::new());
            filter_via_access(&pin, &sh, &mut ap((0, 0), layer), false, &mut trace);
            trace.unwrap().iter().find_map(|e| if let Event::VList { vias, .. } = e { Some(vias.len()) } else { None }).unwrap()
        };
        let full = cfg(true);
        assert_eq!(listed(TermKind::StdCell, &full, 2), 1, "up to l4");
        assert_eq!(listed(TermKind::StdCell, &Config { top_routing_layer: 3, ..cfg(true) }, 2), 0, "c3 within the top, but no routable layer above");
        assert_eq!(listed(TermKind::Io, &full, 4), 1, "a port: down to l2");
        assert_eq!(listed(TermKind::Other, &full, 4), 1, "another instance: down to l2");
        assert_eq!(listed(TermKind::Macro, &full, 4), 0, "a macro: never down");
        assert_eq!(listed(TermKind::StdCell, &full, 4), 0, "a standard cell: never down");
        assert_eq!(listed(TermKind::Io, &Config { bottom_routing_layer: 4, ..cfg(true) }, 4), 0, "l2 below the bottom routing layer");
    }

    /// Rule (OpenROAD #11772, `EnoughAccessPoints`): a standard cell's or a macro's pin needs
    /// enough sparse points; any other — a port's or another instance's — one.
    #[test]
    fn an_other_instance_pin_needs_one_point() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let one = [ap((0, 0), 2)];
        let enough = |kind| enough_access_points(&Pin { cx: &cx, cfg: &c, kind, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None }, &one);
        assert_eq!([enough(TermKind::StdCell), enough(TermKind::Macro), enough(TermKind::Io), enough(TermKind::Other)], [false, false, true, true]);
        assert!(!enough_access_points(&Pin { cx: &cx, cfg: &c, kind: TermKind::Other, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None }, &[]));
    }

    /// Retrying tries EVERY via, but still keeps at most two.
    #[test]
    fn a_retry_keeps_at_most_two_vias() {
        let t = tech3();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let sh = shapes(&t, &[(2, Rect::new(-2000, -2000, 2000, 2000))]);
        let mut a = ap((0, 0), 2);
        let mut trace = Some(Vec::new());
        filter_via_access(&pin, &sh, &mut a, true, &mut trace);
        let listed = trace.unwrap().iter().find_map(|e| if let Event::VList { vias, .. } = e { Some(vias.len()) } else { None });
        assert_eq!((listed, a.vias.len()), (Some(3), 2));
    }

    /// D16: the pin, 180 × 400 = 72,000, is below the 100,000 an EXCEPTRECTANGLE rule asks of any
    /// other shape. The 170-wide pad centred on it stays inside and is kept; 10 off centre it
    /// sticks out 5, so the shape is no rectangle any more and the via is skipped.
    #[test]
    fn a_pad_that_spoils_a_rectangular_pin_is_skipped_below_the_routing_layers() {
        use crate::tech::AreaRule;
        let vias_on = |x: i32, bottom: usize, pin_rects: &[Rect]| {
            let mut t = tech();
            t.layers[2].lef58_area.add(AreaRule { index: 0, area: 100_000, rect_width: 0, except_rectangle: true });
            let cx = Context::new(&t, &[]);
            let (c, owner) = (Config { bottom_routing_layer: bottom, ..cfg(true) }, Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let mut a = ap((x, 0), 2);
            filter_via_access(&pin, &shapes(&t, &pin_rects.iter().map(|&r| (2, r)).collect::<Vec<_>>()), &mut a, true, &mut None);
            a.vias.len()
        };
        let vias = |x: i32, bottom: usize, pin_rect: Rect| vias_on(x, bottom, &[pin_rect]);
        let pin = Rect::new(-90, -200, 90, 200);
        assert_eq!(vias(0, 4, pin), 1, "inside the pin");
        assert_eq!(vias(10, 4, pin), 0, "sticking out, also when every via is tried again");
        assert_eq!(vias(10, 2, pin), 1, "a layer wires reach: the route can still make the shape larger");
        assert_eq!(vias(10, 4, Rect::new(-90, -400, 90, 400)), 1, "large enough whatever its form");
        assert_eq!(vias_on(10, 4, &[pin, Rect::new(90, 0, 110, 200)]), 1, "a pin that breaks the rule by itself is the library's");
    }

    /// D16, the whole pin, 180 wide: a 170-wide pad stays inside it near its middle only, and those
    /// are the points kept. A 200-wide pad fits nowhere: the pin gets the points it had without
    /// the rule.
    #[test]
    fn a_pin_no_pad_fits_in_keeps_its_access() {
        use crate::tech::AreaRule;
        let aps = |pad: i32, rule: bool| {
            let mut t = tech();
            t.via_defs[0].layer1_figs = vec![Rect::new(-pad / 2, -pad / 2, pad / 2, pad / 2)];
            if rule {
                t.layers[2].lef58_area.add(AreaRule { index: 0, area: 100_000, rect_width: 0, except_rectangle: true });
            }
            // l2 runs up, l4 across: tracks 10 off the pin's middle, so the on-track round comes
            // before the round at the middle.
            let tracks = [
                crate::tech::TrackPattern { layer: 2, vertical_tracks: true, start: 10, num: 1, spacing: 480 },
                crate::tech::TrackPattern { layer: 4, vertical_tracks: false, start: 0, num: 1, spacing: 370 },
            ];
            let cx = Context::new(&t, &tracks);
            let (c, owner) = (Config { bottom_routing_layer: 4, ..cfg(true) }, Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            gen_pin_access(&pin, &[(2, Rect::new(-90, -200, 90, 200))], &mut None).expect("supported")
        };
        let fits = |a: &AccessPoint| a.point.0.abs() <= 5;
        assert!(aps(170, false).iter().any(|a| !fits(a)), "without the rule an off-centre point is kept");
        let judged = aps(170, true);
        assert!(!judged.is_empty() && judged.iter().all(fits), "{judged:?}");
        assert!(!aps(200, true).is_empty());
        assert_eq!(aps(200, true), aps(200, false));
    }

    /// D18 (LEF58_EOLENCLOSURE: past the cut's edge the metal below reaches at least the overhang
    /// where it stops at an edge shorter than the EOL width). On a 180-wide pin ending at y 200 the
    /// 170-square cut needs 50 past it, so it fits up to y 65. The pin's long sides are no line
    /// end, nor is an end exactly the EOL width; an end in an inner corner is none either.
    #[test]
    fn a_cut_too_near_a_line_end_is_skipped_below_the_routing_layers() {
        use crate::tech::EolOverhang;
        let vias = |at: (i32, i32), bottom: usize, eol_width: i32, class: Option<usize>, pin_rects: &[Rect]| {
            let mut t = tech();
            t.layers[3].eol_overhangs_below.push(EolOverhang { class, eol_width, overhang: 50 });
            let cx = Context::new(&t, &[]);
            let (c, owner) = (Config { bottom_routing_layer: bottom, ..cfg(true) }, Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let mut a = ap(at, 2);
            filter_via_access(&pin, &shapes(&t, &pin_rects.iter().map(|&r| (2, r)).collect::<Vec<_>>()), &mut a, true, &mut None);
            a.vias.len()
        };
        let pin = [Rect::new(-90, -800, 90, 200)];
        assert_eq!(vias((0, 65), 4, 181, None, &pin), 1, "exactly the overhang past the cut");
        assert_eq!(vias((0, 70), 4, 181, None, &pin), 0, "one grid step less");
        assert_eq!(vias((0, 115), 4, 181, None, &pin), 0, "flush with the end");
        assert_eq!(vias((0, 70), 4, 180, None, &pin), 1, "an end of the EOL width is no line end");
        assert_eq!(vias((0, 70), 2, 181, None, &pin), 1, "a layer wires reach: a wire can carry the metal further");
        assert_eq!(vias((0, 70), 4, 181, Some(7), &pin), 1, "a rule of another cut class");
        let inner = [pin[0], Rect::new(90, -800, 400, 300)];
        assert_eq!(vias((0, 70), 4, 181, None, &inner), 1, "one corner of the end is an inner one");
    }

    /// D19: a pin with a cut under it, flush with the pin's left side from y 0 to 160. The 170-square
    /// pad reaches past that side. It may cover the whole edge or none of it; a part is refused, but
    /// not where the pin itself reaches past the edge, nor on a layer wires reach.
    #[test]
    fn a_pad_over_part_of_a_cut_edge_is_skipped_below_the_routing_layers() {
        let vias = |at: (i32, i32), bottom: usize, pin_rect: Rect| {
            let mut t = tech();
            t.layers[1].kind = LayerKind::Cut;
            let cx = Context::new(&t, &[]);
            let (c, owner) = (Config { bottom_routing_layer: bottom, ..cfg(true) }, Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let mut a = ap(at, 2);
            filter_via_access(&pin, &shapes(&t, &[(2, pin_rect), (1, Rect::new(0, 0, 160, 160))]), &mut a, true, &mut None);
            a.vias.len()
        };
        let pin = Rect::new(0, -600, 160, 600);
        assert_eq!(vias((80, -70), 4, pin), 0, "15 of the edge's 160 covered");
        assert_eq!(vias((80, -85), 4, pin), 1, "the pad ends where the edge starts");
        assert_eq!(vias((80, 80), 4, pin), 1, "the whole edge covered");
        assert_eq!(vias((80, 230), 4, pin), 0, "from the other end");
        assert_eq!(vias((90, -70), 4, pin), 0, "past the right side only, which is flush too");
        assert_eq!(vias((80, -70), 4, Rect::new(-1, -600, 161, 600)), 1, "the pin reaches past the edge by itself");
        assert_eq!(vias((80, -70), 2, pin), 1, "a layer wires reach");
    }

    /// Vias are ordered by how far their lower shape sticks out of the pin: on a 300-wide pin the
    /// 400-wide `w` sticks out 50 (x overhang), `v` not at all — so `v` comes first.
    #[test]
    fn vias_order_by_how_far_they_stick_out() {
        let t = tech3();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let w = t.via_defs.iter().position(|v| v.name == "w").unwrap();
        let mut a = AccessPoint { vias: vec![w, 0], ..ap((0, 0), 2) };
        let exts = sort_via_defs(&pin, &mut a, &[Rect::new(-150, -1000, 150, 1000)]);
        assert_eq!((a.vias.clone(), exts), (vec![0, w], vec![0, 50]));
    }

    /// The database's access bits run N, S, E, W, U, D — not the point's own E, W, S, N order.
    #[test]
    fn database_access_bits() {
        let mut a = ap((0, 0), 2);
        a.set(Access::N, true);
        a.set(Access::W, true);
        a.set(Access::U, true);
        assert_eq!(a.db_access_bits(), 1 | 8 | 16);
        let mut b = ap((0, 0), 2);
        b.set(Access::E, true);
        b.set(Access::D, true);
        assert_eq!(b.db_access_bits(), 4 | 32);
    }

    /// A top-level port also tries the vias of the cut layer BELOW; a via whose lower layer is not
    /// the point's gives a DOWN access. (Here the port is on the top routing layer: no via up.)
    #[test]
    fn a_port_also_tries_the_vias_below() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Io, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let sh = shapes(&t, &[(4, Rect::new(-2000, -2000, 2000, 2000))]);
        let mut a = ap((0, 0), 4);
        filter_via_access(&pin, &sh, &mut a, false, &mut None);
        assert_eq!((a.vias.clone(), a.has(Access::D), a.has(Access::U)), (vec![0], true, false));
    }

    /// The priority list stops only after adding: asked for none, it still gives one.
    #[test]
    fn priority_vias_take_at_least_one() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Io, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        assert_eq!(get_priority_via_defs(&pin, 3, 0), vec![0]);
        assert_eq!(get_priority_via_defs(&pin, 3, 2), vec![0]);
    }

    /// A cell pin's via whose lower shape leaves the cell's box is skipped untried (not when
    /// retrying).
    #[test]
    fn a_via_leaving_the_cell_is_skipped() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: Some(Rect::new(-80, -500, 500, 500)), target: &[], owner: &owner, via_target: None, avoid: None };
        let sh = shapes(&t, &[(2, Rect::new(-2000, -2000, 2000, 2000))]);
        let mut a = ap((0, 0), 2);
        let mut trace = Some(Vec::new());
        filter_via_access(&pin, &sh, &mut a, false, &mut trace);
        assert!(a.vias.is_empty());
        assert!(trace.unwrap().contains(&Event::VTry { via: 0, skip: Some("B1"), ext: None }));
        let mut b = ap((0, 0), 2);
        filter_via_access(&pin, &sh, &mut b, true, &mut None);
        assert_eq!(b.vias, vec![0]);
    }

    /// Without non-preferred tracks a planar access runs only along the layer (l2 is vertical).
    #[test]
    fn without_nonpreferred_tracks_no_wrong_way_access() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let owner = Owner::Net("n".into());
        let c = cfg(false);
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Macro, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let a = create_access_point(&pin, (0, 0), 2, ApType::OnGrid, ApType::OnGrid);
        assert_eq!([a.has(Access::N), a.has(Access::S), a.has(Access::E), a.has(Access::W)], [true, true, false, false]);
        let c2 = cfg(true);
        let pin2 = Pin { cfg: &c2, ..pin };
        assert!(create_access_point(&pin2, (0, 0), 2, ApType::OnGrid, ApType::OnGrid).has(Access::E));
    }

    /// Rule: a rect-only layer is unidirectional — even with non-preferred tracks, planar access
    /// runs only along it (l2 is vertical).
    #[test]
    fn a_rect_only_layer_takes_no_wrong_way_planar_access() {
        let mut t = tech();
        t.layers[2].rect_only = true;
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Macro, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let a = create_access_point(&pin, (0, 0), 2, ApType::OnGrid, ApType::OnGrid);
        assert_eq!([a.has(Access::N), a.has(Access::S), a.has(Access::E), a.has(Access::W)], [true, true, false, false]);
    }

    /// Rule (`createSingleAccessPoint`): right-way-on-grid-only forbids off-track right-way planar
    /// access — l2 is vertical, so a point whose lower class is not OnGrid loses N and S; an
    /// OnGrid one keeps them. Wrong-way access is untouched.
    #[test]
    fn a_right_way_on_grid_only_layer_takes_right_way_access_on_track_only() {
        let mut t = tech();
        t.layers[2].right_way_on_grid_only = true;
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Macro, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let a = create_access_point(&pin, (0, 0), 2, ApType::Center, ApType::OnGrid);
        assert_eq!([a.has(Access::N), a.has(Access::S), a.has(Access::E), a.has(Access::W)], [false, false, true, true]);
        let a = create_access_point(&pin, (0, 0), 2, ApType::OnGrid, ApType::Center);
        assert_eq!([a.has(Access::N), a.has(Access::S), a.has(Access::E), a.has(Access::W)], [true, true, true, true]);
    }

    /// Rule: a via's segment may leave it the wrong way on its other layer only when that layer
    /// is not unidirectional: onto a rect-only l4 (horizontal) the northward trial is refused
    /// untried, where otherwise it is checked.
    #[test]
    fn no_wrong_way_segment_leaves_a_via_onto_a_rect_only_layer() {
        let trial = |rect_only: bool| {
            let mut t = tech();
            t.layers[4].rect_only = rect_only;
            let cx = Context::new(&t, &[]);
            let (c, owner) = (cfg(true), Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Macro, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let sh = shapes(&t, &[(2, Rect::new(-2000, -2000, 2000, 2000))]);
            let mut trace = Some(Vec::new());
            let ok = check_directional_via_access(&pin, &sh, &ap((0, 0), 2), 0, Access::N, &mut trace);
            (ok, trace.unwrap().iter().any(|e| matches!(e, Event::Via { .. })))
        };
        assert_eq!(trial(true), (false, false));
        assert!(trial(false).1);
    }

    /// A block's planar segment ends a pitch past the pin's extent, not three widths out.
    #[test]
    fn a_block_pin_segment_ends_a_pitch_past_the_pin() {
        let t = tech();
        let cx = Context::new(&t, &[]);
        let (c, owner) = (cfg(true), Owner::Net("n".into()));
        let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Macro, is_block: true, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
        let rects = [Rect::new(0, 0, 1000, 200)];
        assert_eq!(gen_end_point(&pin, &rects, (500, 100), 2, Access::E), (1000 + 480, 100));
        assert_eq!(gen_end_point(&Pin { is_block: false, ..pin }, &rects, (500, 100), 2, Access::E), (500 + 3 * 170, 100));
    }

    /// The reference's ViaInPinTest (b6cfa691, OpenROAD #12347), ported. A via is `name` with its
    /// shapes on l2 (layer 1) and l4 (layer 2) around the point.
    mod via_in_pin {
        use super::*;

        fn via(name: &str, below: Rect, above: Rect) -> ViaDef {
            ViaDef { name: name.into(), is_default: true, layer1: 2, cut: 3, layer2: 4, layer1_figs: vec![below], cut_figs: vec![Rect::new(-50, -50, 50, 50)], layer2_figs: vec![above], cut_class: None }
        }

        fn sq() -> Rect {
            Rect::new(-100, -100, 100, 100)
        }

        /// `viaMaxExt` of `vd` at the origin on `layer` against the one pin rectangle `pin_box`;
        /// `boundary` is the instance's box (none for a port).
        fn ext(vd: &ViaDef, layer: usize, pin_box: Rect, boundary: Option<Rect>) -> i32 {
            let t = tech();
            let cx = Context::new(&t, &[]);
            let (c, owner) = (cfg(true), Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary, target: &[], owner: &owner, via_target: None, avoid: None };
            via_max_ext(&pin, &ap((0, 0), layer), &[pin_box], vd)
        }

        /// Rule: the overhang beyond the pin; a via that only touches the pin (an edge or a corner)
        /// or misses it has no positive-area overlap and costs `i32::MAX` (it used to cost 0).
        #[test]
        fn contact_maximum_extension() {
            let v = via("via", sq(), sq());
            for (pin, cost) in [
                (Rect::new(-100, -100, 100, 100), 0),
                (Rect::new(-50, -100, 100, 100), 50),
                (Rect::new(100, -100, 200, 100), i32::MAX),
                (Rect::new(100, 100, 200, 200), i32::MAX),
                (Rect::new(200, -100, 300, 100), i32::MAX),
            ] {
                assert_eq!(ext(&v, 2, pin, None), cost, "{pin:?}");
            }
        }

        /// Rule: a down via (the point on its layer 2) is measured by its layer-2 shape.
        #[test]
        fn down_uses_upper_landing() {
            let v = via("asymmetric", Rect::new(-400, -100, 100, 100), sq());
            assert_eq!(ext(&v, 4, Rect::new(-100, -100, 100, 100), None), 0);
            assert_eq!(ext(&v, 4, Rect::new(-50, -100, 100, 100), None), 50);
        }

        /// Rule: an up via (the point on its layer 1) is measured by its layer-1 shape.
        #[test]
        fn up_uses_lower_landing() {
            let v = via("asymmetric", Rect::new(-400, -100, 100, 100), sq());
            assert_eq!(ext(&v, 2, Rect::new(-400, -100, -200, 100), None), 300);
        }

        /// Rule (`filterViaAccess`): where the via must lie in the pin, an edge-only contact
        /// (cost `i32::MAX` > 0) is rejected.
        #[test]
        fn required_enclosure_rejects_edge_contact() {
            let mut t = crate::gc::tests::tech();
            t.via_defs.push(via("via", sq(), sq()));
            let cx = Context::new(&t, &[]);
            let owner = Owner::Net("n".into());
            let c = Config { via_in_pin: Some((2, 4)), ..cfg(true) };
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Io, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let sh = shapes(&t, &[(2, Rect::new(100, -100, 300, 100))]);
            let mut a = ap((0, 0), 2);
            let mut trace = Some(Vec::new());
            filter_via_access(&pin, &sh, &mut a, false, &mut trace);
            assert!(a.vias.is_empty());
            assert!(trace.unwrap().iter().any(|e| matches!(e, Event::VTry { skip: Some("P"), ext: Some(i32::MAX), .. })));
        }

        /// Rule (`sortViaDefs` on `viaMaxExt`): an enclosed via first, a partial one next, an
        /// edge-only contact last.
        #[test]
        fn optional_enclosure_ranks_edge_contact_last() {
            let mut t = crate::gc::tests::tech();
            t.via_defs.push(via("edge", sq(), sq()));
            t.via_defs.push(via("partial", Rect::new(50, -100, 250, 100), sq()));
            t.via_defs.push(via("enclosed", Rect::new(100, -100, 300, 100), sq()));
            let cx = Context::new(&t, &[]);
            let (c, owner) = (cfg(true), Owner::Net("n".into()));
            let pin = Pin { cx: &cx, cfg: &c, kind: TermKind::Io, is_block: false, boundary: None, target: &[], owner: &owner, via_target: None, avoid: None };
            let mut a = ap((0, 0), 2);
            a.vias = vec![0, 1, 2];
            let exts = sort_via_defs(&pin, &mut a, &[Rect::new(100, -100, 300, 100)]);
            assert_eq!(a.vias, [2, 1, 0]);
            assert_eq!(exts, [0, 50, i32::MAX]);
        }

        /// Rule: near the cell's left or right side only the x overhang counts, but an edge-only
        /// contact is still `i32::MAX`.
        #[test]
        fn side_boundary_ignores_only_y_extension() {
            let v = via("via", sq(), sq());
            let cell = Some(Rect::new(-1000, -1000, 1000, 1000));
            let at = |pin: Rect, b| {
                let t = tech();
                let cx = Context::new(&t, &[]);
                let (c, owner) = (cfg(true), Owner::Net("n".into()));
                let p = Pin { cx: &cx, cfg: &c, kind: TermKind::StdCell, is_block: false, boundary: b, target: &[], owner: &owner, via_target: None, avoid: None };
                via_max_ext(&p, &ap((-900, 0), 2), &[pin], &v)
            };
            assert_eq!(at(Rect::new(-1000, -50, -800, 50), cell), 0);
            assert_eq!(at(Rect::new(-1000, -50, -800, 50), None), 50);
            assert_eq!(at(Rect::new(-950, -50, -800, 50), cell), 50);
            assert_eq!(at(Rect::new(-800, -100, -600, 100), cell), i32::MAX);
        }
    }
}
