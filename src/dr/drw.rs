// SPDX-License-Identifier: Apache-2.0
//! Detailed routing's search and repair: workers over clipped boxes of the die, each routing the
//! nets that reach its box. This module: the workers' boxes and order, and each worker's nets.
//!
//! Stages, in order:
//! - [`gcell_boundary_pins`]: where each net's assigned wires (from track assignment) cross a
//!   gcell's side — the points a worker's box must connect its part of the net to;
//! - [`worker_boxes`]: one worker per `size × size` gcells from `offset`, its route box, its
//!   extended box (the route box plus a margin) and its check box; grouped into a 2 × 2
//!   checkerboard — workers of a group never touch — in groups (0,0), (0,1), (1,0), (1,1);
//! - [`init_nets_init_dr`] (the first iteration): the nets whose gr pins or guides touch the route
//!   box, ordered by net; each split into connected parts (its guides' gcells and its terminals,
//!   touching), each part a routed net with its terminals' access points inside the box and its
//!   boundary points.
//!
//! Rules:
//! - a terminal set is ordered block pins first, then instance terminals, each by database order;
//! - a boundary point set is ordered by point (x, then y), then layer;
//! - connected parts are found depth first with an explicit stack (the last neighbour first).

use std::collections::{BTreeMap, BTreeSet};

use crate::dr::guides::GCellGrid;
use crate::polygon90::Rect;
use crate::rtree::PackedRTree;

type P = (i32, i32);

/// A terminal set's key: block pins first, then database order; then the terminal.
type TermKey = ((bool, usize), usize);

/// One part of a net: its terminals and its boundary points.
type NetPart = (Vec<usize>, Vec<(P, usize)>, Vec<crate::dr::cost::DrFig>);

/// Per net, the boundary points `(point, layer)` of one gcell (ordered).
pub type BoundaryPins = BTreeMap<usize, BTreeSet<(P, usize)>>;

/// Where each net's assigned wires cross a gcell side: per gcell `[x][y]`, per net, the points on
/// the gcell's low side (the wire starts before it) and high side (it ends at or beyond it). A
/// wire of length 0 or 1 is skipped. `wires`: `(net, layer, begin, end)` with `begin <= end`.
pub fn gcell_boundary_pins(grid: &GCellGrid, wires: &[(usize, usize, P, P)]) -> Vec<Vec<BoundaryPins>> {
    let (nx, ny) = (grid.x.1 as usize, grid.y.1 as usize);
    let mut out = vec![vec![BoundaryPins::new(); ny]; nx];
    for &(net, layer, bp, ep) in wires {
        let d = (ep.0 - bp.0).abs() + (ep.1 - bp.1).abs();
        if d <= 1 {
            continue;
        }
        let (i1, i2) = (grid.idx(bp), grid.idx(ep));
        if bp.1 == ep.1 {
            let y = i1.1;
            for x in i1.0..=i2.0 {
                let b = grid.gcell_box((x, y));
                let cell = out[x as usize][y as usize].entry(net).or_default();
                if bp.0 < b.xl {
                    cell.insert(((b.xl, bp.1), layer));
                }
                if ep.0 >= b.xh {
                    cell.insert(((b.xh, ep.1), layer));
                }
            }
        } else if bp.0 == ep.0 {
            let x = i1.0;
            for y in i1.1..=i2.1 {
                let b = grid.gcell_box((x, y));
                let cell = out[x as usize][y as usize].entry(net).or_default();
                if bp.1 < b.yl {
                    cell.insert(((bp.0, b.yl), layer));
                }
                if ep.1 >= b.yh {
                    cell.insert(((ep.0, b.yh), layer));
                }
            }
        }
    }
    out
}

/// A worker's boundary points: those of its gcells lying on its route box's border.
pub fn merge_boundary_pins(pins: &[Vec<BoundaryPins>], start: P, size: i32, route_box: &Rect) -> BoundaryPins {
    let mut out = BoundaryPins::new();
    let nx = pins.len() as i32;
    let ny = pins.first().map_or(0, |c| c.len()) as i32;
    let mut i = start.0;
    while i < nx && i < start.0 + size {
        let mut j = start.1;
        while j < ny && j < start.1 + size {
            for (&net, s) in &pins[i as usize][j as usize] {
                for &(pt, l) in s {
                    if pt.0 == route_box.xl || pt.0 == route_box.xh || pt.1 == route_box.yl || pt.1 == route_box.yh {
                        out.entry(net).or_default().insert((pt, l));
                    }
                }
            }
            j += 1;
        }
        i += 1;
    }
    out
}

/// A worker's boxes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WorkerBoxes {
    /// The gcell index of its low corner.
    pub start: P,
    pub route: Rect,
    pub ext: Rect,
    pub drc: Rect,
}

/// The workers of one iteration, in the order they run: the four checkerboard groups, each in
/// creation order (x outer, y inner).
pub fn worker_boxes(grid: &GCellGrid, size: i32, offset: i32, mt_safe: i32, drc_safe: i32) -> Vec<WorkerBoxes> {
    worker_groups(grid, size, offset, mt_safe, drc_safe).into_iter().flatten().collect()
}

/// The workers of one iteration as its four checkerboard groups (each written back before the
/// next group starts).
pub fn worker_groups(grid: &GCellGrid, size: i32, offset: i32, mt_safe: i32, drc_safe: i32) -> Vec<Vec<WorkerBoxes>> {
    let (nx, ny) = (grid.x.1, grid.y.1);
    let mut groups: Vec<Vec<WorkerBoxes>> = vec![Vec::new(); 4];
    let bloat = |r: &Rect, d: i32| Rect { xl: r.xl - d, yl: r.yl - d, xh: r.xh + d, yh: r.yh + d };
    let mut xi = 0;
    let mut i = offset;
    while i < nx {
        let mut yi = 0;
        let mut j = offset;
        while j < ny {
            let b1 = grid.gcell_box((i, j));
            // ⚠️ The y bound is the gcell COUNT (not count − 1); the box lookup clamps it.
            let b2 = grid.gcell_box(((nx - 1).min(i + size - 1), ny.min(j + size - 1)));
            let route = Rect { xl: b1.xl, yl: b1.yl, xh: b2.xh, yh: b2.yh };
            groups[((xi % 2) * 2 + yi % 2) as usize].push(WorkerBoxes { start: (i, j), route, ext: bloat(&route, mt_safe), drc: bloat(&route, drc_safe) });
            yi += 1;
            j += size;
        }
        xi += 1;
        i += size;
    }
    groups
}

/// The workers a batch holds at most.
pub const BATCH_SIZE: usize = 1024;

/// The workers of one iteration as the batches they run in: each checkerboard group cut, in
/// creation order, into runs of at most `batch_size`. A batch initialises from the design as the
/// batches before it (in its group too) left it — all its workers route, then all write back.
pub fn worker_batches(groups: Vec<Vec<WorkerBoxes>>, batch_size: usize) -> Vec<Vec<WorkerBoxes>> {
    groups.into_iter().flat_map(|g| g.chunks(batch_size).map(<[WorkerBoxes]>::to_vec).collect::<Vec<_>>()).collect()
}

/// An access point as a worker reads it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DrAp {
    pub point: P,
    pub layer: usize,
    /// The access bits as the database stores them (north, south, east, west, up, down → 1, 2,
    /// 4, 8, 16, 32).
    pub access: u8,
    /// Via choices, best first.
    pub vias: Vec<usize>,
}

/// A terminal as a worker reads it.
#[derive(Debug, Clone)]
pub struct DrTerm {
    /// `inst/term` or `PIN/name`.
    pub name: String,
    pub is_port: bool,
    /// Database order among terminals of its kind.
    pub order: usize,
    pub net: Option<usize>,
    pub bbox: Rect,
    /// Per pin: whether it has access at all, its points (the instance's class), and the index of
    /// the instance's chosen point among them.
    pub pins: Vec<(bool, Vec<DrAp>, Option<usize>)>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DrAccessPattern {
    pub point: P,
    pub layer: usize,
    pub begin_area: i64,
    pub pin_cost: u32,
    pub ap: Option<DrAp>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DrPin {
    /// The terminal (index into the terminal list); none for a boundary point.
    pub term: Option<usize>,
    pub id: usize,
    pub patterns: Vec<DrAccessPattern>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DrNet {
    pub id: usize,
    pub net: usize,
    pub pins: Vec<DrPin>,
    pub num_pins_in: usize,
    pub pin_box: Rect,
    /// Committed shapes of the net around the route box (kept as they are while it reroutes).
    pub ext: Vec<crate::dr::cost::DrFig>,
    /// Its committed shapes inside the route box it starts from (none when everything is ripped
    /// up); ripped up when the net reroutes.
    pub route: Vec<crate::dr::cost::DrFig>,
}

/// What a worker reads of the design to build its nets.
pub struct DrNetInput<'a> {
    pub grid: &'a GCellGrid,
    /// Per layer, the guide tree: `(net, begin, end)` per guide.
    pub guides: &'a [PackedRTree<(usize, P, P)>],
    /// The gr pin tree: the terminal of each.
    pub gr_pins: &'a PackedRTree<usize>,
    pub terms: &'a [DrTerm],
    /// Per layer, its minimum area (0 without one).
    pub min_area: &'a [i64],
    /// The committed routes (none before the first worker writes back).
    pub routes: Option<(&'a crate::tech::Tech, &'a crate::dr::design::DesignRoutes)>,
    /// A net's terminals with a pin shape at the point on the layer.
    pub term_at: Option<&'a dyn Fn(P, usize, usize) -> Vec<usize>>,
    /// The top routing layer: the worker's grid ends there, so an access point above it is
    /// never a pin's pattern.
    pub top_routing_layer: usize,
    /// Where a terminal left out of the worker is reported (DRT-356, upstream fix 0009).
    pub skipped: Option<&'a std::sync::Mutex<Vec<String>>>,
}

fn sq_dist(a: &Rect, b: &Rect) -> i64 {
    let dx = i64::from((a.xl.max(b.xl) - a.xh.min(b.xh)).max(0));
    let dy = i64::from((a.yl.max(b.yl) - a.yh.min(b.yh)).max(0));
    dx * dx + dy * dy
}

fn touches(a: &Rect, b: &Rect) -> bool {
    a.xl <= b.xh && b.xl <= a.xh && a.yl <= b.yh && b.yl <= a.yh
}

/// The first iteration's nets of a worker (ripping everything up: no existing routes).
/// Errors as [`init_net_term`].
///
/// Incremental (`initial`: the nets routed before routing began): those nets take no gr pins and
/// no guides and are not built here — their committed shapes, split as above but all kept, build
/// them as search and repair does (route parts kept), after the others.
pub fn init_nets_init_dr(inp: &DrNetInput<'_>, route_box: &Rect, ext_box: &Rect, boundary: &BoundaryPins, initial: Option<&dyn Fn(usize) -> bool>) -> Result<Vec<DrNet>, String> {
    // Terminal order: block pins first, then instance terminals, each by database order.
    let term_key = |t: usize| (!inp.terms[t].is_port, inp.terms[t].order);
    let is_initial = |n: usize| initial.is_some_and(|f| f(n));
    let mut nets: BTreeSet<usize> = BTreeSet::new();
    let mut net_terms: BTreeMap<usize, BTreeSet<TermKey>> = BTreeMap::new();
    for v in inp.gr_pins.query(route_box) {
        let t = v.1;
        let Some(net) = inp.terms[t].net else { continue };
        if is_initial(net) {
            continue;
        }
        nets.insert(net);
        net_terms.entry(net).or_default().insert((term_key(t), t));
    }
    // Committed shapes in the extended box: each net's parts inside the route box (dropped — the
    // first iteration rips everything up) and outside it (kept, as the net's ext shapes).
    let mut net_route: BTreeMap<usize, Vec<crate::dr::cost::DrFig>> = BTreeMap::new();
    let mut net_ext: BTreeMap<usize, Vec<crate::dr::cost::DrFig>> = BTreeMap::new();
    if let Some((tech, d)) = inp.routes {
        for k in d.query(tech, ext_box) {
            let sh = d.shapes[k].as_ref().expect("a shape");
            nets.insert(sh.net);
            let (r, e) = split_obj(route_box, &sh.fig);
            net_route.entry(sh.net).or_default().extend(r);
            net_ext.entry(sh.net).or_default().extend(e);
        }
    }
    for (&net, objs) in &mut net_route {
        if is_initial(net) {
            continue;
        }
        let ext = net_ext.entry(net).or_default();
        for f in std::mem::take(objs) {
            if let crate::dr::cost::DrFig::Seg { layer, begin, end, begin_trunc, end_trunc, .. } = f {
                let on_border = seg_on_border(route_box, begin, end);
                if in_box(route_box, begin) && in_box(route_box, end) && (!on_border || (begin_trunc && end_trunc)) {
                    if on_border {
                        if let Some(term_at) = inp.term_at {
                            for p in [begin, end] {
                                for t in term_at(p, layer, net) {
                                    net_terms.entry(net).or_default().insert((term_key(t), t));
                                }
                            }
                        }
                    }
                } else {
                    ext.push(f);
                }
            }
        }
    }
    let mut guides: Vec<(usize, usize, P, P)> = Vec::new();
    for (l, tree) in inp.guides.iter().enumerate() {
        for v in tree.query(route_box) {
            let (net, b, e) = v.1;
            if is_initial(net) {
                continue;
            }
            nets.insert(net);
            guides.push((net, l, b, e));
        }
    }
    let mut net_guides: BTreeMap<usize, Vec<(usize, Rect)>> = BTreeMap::new();
    for &(net, l, b, e) in &guides {
        let (bb, eb) = (inp.grid.gcell_box(inp.grid.idx(b)), inp.grid.gcell_box(inp.grid.idx(e)));
        net_guides.entry(net).or_default().push((l, Rect { xl: bb.xl, yl: bb.yl, xh: eb.xh, yh: eb.yh }));
    }
    let mut out: Vec<DrNet> = Vec::new();
    let mut pin_cnt = 0usize;
    for &net in &nets {
        if is_initial(net) {
            continue;
        }
        let terms: Vec<usize> = net_terms.get(&net).map_or(Vec::new(), |s| s.iter().map(|&(_, t)| t).collect());
        let g = net_guides.get(&net).cloned().unwrap_or_default();
        let bounds: Vec<(P, usize)> = boundary.get(&net).map_or(Vec::new(), |s| s.iter().copied().collect());
        let ext = net_ext.remove(&net).unwrap_or_default();
        for (part_terms, part_bounds, part_ext) in init_nets_init_dr_helper(inp, &terms, &g, &bounds, ext) {
            let id = out.len();
            let mut dnet = DrNet { id, net, pins: Vec::new(), num_pins_in: 0, pin_box: *ext_box, ext: part_ext, route: Vec::new() };
            init_net_term(inp, route_box, &mut dnet, &part_terms, &mut pin_cnt)?;
            // Boundary points, ordered (a map by point then layer), area 0 in the first iteration.
            let set: BTreeSet<(P, usize)> = part_bounds.into_iter().collect();
            for (pt, l) in set {
                dnet.pins.push(DrPin { term: None, id: pin_cnt, patterns: vec![DrAccessPattern { point: pt, layer: l, begin_area: 0, pin_cost: 0, ap: None }] });
                pin_cnt += 1;
            }
            out.push(dnet);
        }
    }
    if let (Some((tech, _)), Some(_)) = (inp.routes, initial) {
        for &net in nets.iter().filter(|&&n| is_initial(n)) {
            let objs = net_route.remove(&net).unwrap_or_default();
            let ext = net_ext.remove(&net).unwrap_or_default();
            search_repair_net(inp, tech, route_box, ext_box, net, objs, ext, true, &mut out, &mut pin_cnt)?;
        }
    }
    init_nets_num_pins_in(&mut out, ext_box);
    if let Some((tech, _)) = inp.routes {
        init_nets_boundary_area(tech, route_box, &mut out);
    }
    Ok(out)
}

/// A committed shape against the route box after the first iteration: a wire across the box's
/// line (the orthogonal coordinate inside or ON the box) is cut at its sides — the part below
/// the box, a route part when it reaches the box (its end extending unless it ends exactly
/// there), else ext; the part inside (ends extending where the wire went on); the part above,
/// likewise — and one beside the box is ext; a via or patch is a route part when its origin is
/// inside or on the box.
fn split_obj_search_repair(rb: &Rect, f: &crate::dr::cost::DrFig) -> (Vec<crate::dr::cost::DrFig>, Vec<crate::dr::cost::DrFig>) {
    use crate::dr::cost::DrFig;
    let (mut route, mut ext) = (Vec::new(), Vec::new());
    match *f {
        DrFig::Seg { begin, end, .. } => {
            let vertical = begin.0 == end.0;
            let (c, clo, chi) = if vertical { (begin.0, rb.xl, rb.xh) } else { (begin.1, rb.yl, rb.yh) };
            if c < clo || chi < c {
                ext.push(f.clone());
                return (route, ext);
            }
            let (bc, ec, bmin, bmax) = if vertical { (begin.1, end.1, rb.yl, rb.yh) } else { (begin.0, end.0, rb.xl, rb.xh) };
            // A piece from lo to hi; `ext_begin` / `ext_end`: that end now extends (its extension
            // kept).
            let part = |lo: i32, hi: i32, ext_begin: bool, ext_end: bool| -> DrFig {
                let mut g = f.clone();
                if let DrFig::Seg { begin: b, end: e, begin_trunc, end_trunc, .. } = &mut g {
                    *b = if vertical { (c, lo) } else { (lo, c) };
                    *e = if vertical { (c, hi) } else { (hi, c) };
                    if ext_begin {
                        *begin_trunc = false;
                    }
                    if ext_end {
                        *end_trunc = false;
                    }
                }
                g
            };
            if bc < bmin {
                let ne = ec.min(bmin);
                if ec < bmin {
                    ext.push(part(bc, ne, false, false));
                } else {
                    route.push(part(bc, ne, false, ec != bmin));
                }
            }
            if bc < bmax && ec > bmin {
                route.push(part(bc.max(bmin), ec.min(bmax), bc < bmin, ec > bmax));
            }
            if ec > bmax {
                let nb = bc.max(bmax);
                if bc > bmax {
                    ext.push(part(nb, ec, false, false));
                } else {
                    route.push(part(nb, ec, bc != bmax, false));
                }
            }
        }
        DrFig::Via { origin, .. } | DrFig::Patch { origin, .. } => {
            if in_box(rb, origin) {
                route.push(f.clone());
            } else {
                ext.push(f.clone());
            }
        }
    }
    (route, ext)
}

/// A worker's nets after the first iteration (ripping everything up), from the committed shapes
/// in the extended box (region-query order): per net (by index), its route parts' connected
/// components — wire ends, via layers, patch origins, T-crossings, and the terms a truncated
/// wire end or pin-connected via layer INSIDE the route box lands on (terms by kind, then order)
/// — each becoming a worker net: its terms, and as ext shapes the net's ext parts (all on the
/// first component) plus its route wires not wholly inside the route box; its boundary points
/// where an ext wire leaves the route box from a side; route parts dropped.
/// Errors as [`init_net_term`].
/// `keep_routes`: the route parts stay on their worker nets (not everything is ripped up).
pub fn init_nets_search_repair(inp: &DrNetInput<'_>, route_box: &Rect, ext_box: &Rect, keep_routes: bool) -> Result<Vec<DrNet>, String> {
    use crate::dr::cost::DrFig;
    let mut nets: BTreeSet<usize> = BTreeSet::new();
    let mut net_route: BTreeMap<usize, Vec<DrFig>> = BTreeMap::new();
    let mut net_ext: BTreeMap<usize, Vec<DrFig>> = BTreeMap::new();
    let Some((tech, d)) = inp.routes else { return Ok(Vec::new()) };
    for k in d.query(tech, ext_box) {
        let sh = d.shapes[k].as_ref().expect("a shape");
        nets.insert(sh.net);
        let (r, e) = split_obj_search_repair(route_box, &sh.fig);
        net_route.entry(sh.net).or_default().extend(r);
        net_ext.entry(sh.net).or_default().extend(e);
    }
    let mut out: Vec<DrNet> = Vec::new();
    let mut pin_cnt = 0usize;
    for &net in &nets {
        let objs = net_route.remove(&net).unwrap_or_default();
        let ext = net_ext.remove(&net).unwrap_or_default();
        search_repair_net(inp, tech, route_box, ext_box, net, objs, ext, keep_routes, &mut out, &mut pin_cnt)?;
    }
    init_nets_num_pins_in(&mut out, ext_box);
    init_nets_boundary_area(tech, route_box, &mut out);
    Ok(out)
}

/// One net built from its committed shapes (search-and-repair): the terms at its route parts'
/// pin-facing ends, its connected components, per component a worker net (ext parts, route parts
/// — dropped unless kept —, terms, the boundary points of its ext parts).
#[allow(clippy::too_many_arguments)]
fn search_repair_net(inp: &DrNetInput<'_>, tech: &crate::tech::Tech, route_box: &Rect, ext_box: &Rect, net: usize, objs: Vec<crate::dr::cost::DrFig>, ext: Vec<crate::dr::cost::DrFig>, keep_routes: bool, out: &mut Vec<DrNet>, pin_cnt: &mut usize) -> Result<(), String> {
    use crate::dr::cost::DrFig;
    let term_key = |t: usize| (!inp.terms[t].is_port, inp.terms[t].order);
    {
        // The terms at the route parts' pin-facing ends inside the route box.
        let mut pin2ep: BTreeMap<TermKey, BTreeSet<(P, usize)>> = BTreeMap::new();
        let mut helper = |pt: P, l: usize| {
            if let Some(term_at) = inp.term_at {
                for t in term_at(pt, l, net) {
                    pin2ep.entry((term_key(t), t)).or_default().insert((pt, l));
                }
            }
        };
        for f in &objs {
            match *f {
                DrFig::Seg { layer, begin, end, begin_trunc, end_trunc, .. } => {
                    if in_box(route_box, begin) && begin_trunc {
                        helper(begin, layer);
                    }
                    if in_box(route_box, end) && end_trunc {
                        helper(end, layer);
                    }
                }
                DrFig::Via { via, origin, bottom_connected, top_connected, .. } => {
                    if in_box(route_box, origin) {
                        let vd = &tech.via_defs[via];
                        if bottom_connected {
                            helper(origin, vd.layer1);
                        }
                        if top_connected {
                            helper(origin, vd.layer2);
                        }
                    }
                }
                DrFig::Patch { .. } => {}
            }
        }
        let comp = search_repair_components(tech, &objs, &pin2ep);
        let subnets = comp.iter().copied().max().map_or(1, |m| m + 1);
        let mut v_ext: Vec<Vec<DrFig>> = vec![Vec::new(); subnets];
        let mut v_route: Vec<Vec<DrFig>> = vec![Vec::new(); subnets];
        let mut v_pins: Vec<Vec<usize>> = vec![Vec::new(); subnets];
        v_ext[0] = ext;
        let terms: Vec<usize> = pin2ep.keys().map(|&(_, t)| t).collect();
        for (i, &c) in comp.iter().enumerate() {
            if i < objs.len() {
                match objs[i] {
                    DrFig::Seg { begin, end, .. } if !(in_box(route_box, begin) && in_box(route_box, end)) => v_ext[c].push(objs[i].clone()),
                    _ => v_route[c].push(objs[i].clone()),
                }
            } else {
                v_pins[c].push(terms[i - objs.len()]);
            }
        }
        for ((ext, route), pins) in v_ext.into_iter().zip(v_route).zip(v_pins) {
            let id = out.len();
            let route = if keep_routes { route } else { Vec::new() };
            let mut dnet = DrNet { id, net, pins: Vec::new(), num_pins_in: 0, pin_box: *ext_box, ext, route };
            init_net_term(inp, route_box, &mut dnet, &pins, pin_cnt)?;
            for (pt, l) in ext_boundary_points(route_box, &dnet.ext) {
                dnet.pins.push(DrPin { term: None, id: *pin_cnt, patterns: vec![DrAccessPattern { point: pt, layer: l, begin_area: 0, pin_cost: 0, ap: None }] });
                *pin_cnt += 1;
            }
            out.push(dnet);
        }
    }
    Ok(())
}

/// The route parts' connected components (the terms numbered after them): nodes at every wire
/// end, via layer and patch origin, a wire end or via layer on another wire's interior (the
/// first wire of its track ending at or after it), and each term at its points; components by a
/// best-first flood from the lowest unreached index, (cost, index) smallest first.
fn search_repair_components(tech: &crate::tech::Tech, objs: &[crate::dr::cost::DrFig], pin2ep: &BTreeMap<TermKey, BTreeSet<(P, usize)>>) -> Vec<usize> {
    use crate::dr::cost::DrFig;
    let mut node_map: BTreeMap<(P, usize), BTreeSet<usize>> = BTreeMap::new();
    for (i, f) in objs.iter().enumerate() {
        match *f {
            DrFig::Seg { layer, begin, end, .. } => {
                node_map.entry((begin, layer)).or_default().insert(i);
                node_map.entry((end, layer)).or_default().insert(i);
            }
            DrFig::Via { via, origin, .. } => {
                let vd = &tech.via_defs[via];
                node_map.entry((origin, vd.layer1)).or_default().insert(i);
                node_map.entry((origin, vd.layer2)).or_default().insert(i);
            }
            DrFig::Patch { layer, origin, .. } => {
                node_map.entry((origin, layer)).or_default().insert(i);
            }
        }
    }
    // Layer → track → end coordinate → (begin coordinate, object).
    type Helper = BTreeMap<(usize, i32), BTreeMap<i32, (i32, usize)>>;
    let (mut horz, mut vert): (Helper, Helper) = (BTreeMap::new(), BTreeMap::new());
    for (i, f) in objs.iter().enumerate() {
        if let DrFig::Seg { layer, begin, end, .. } = *f {
            if begin.0 == end.0 {
                vert.entry((layer, begin.0)).or_default().insert(end.1, (begin.1, i));
            } else {
                horz.entry((layer, begin.1)).or_default().insert(end.0, (begin.0, i));
            }
        }
    }
    let cross = |cross_pt: P, track: i32, split: i32, l: usize, h: &Helper, node_map: &mut BTreeMap<(P, usize), BTreeSet<usize>>| {
        let Some(mp) = h.get(&(l, track)) else { return };
        let Some((&end, &(begin, idx))) = mp.range(split..).next() else { return };
        if end > split && begin < split {
            node_map.entry((cross_pt, l)).or_default().insert(idx);
        }
    };
    for f in objs {
        match *f {
            DrFig::Seg { layer, begin, end, .. } => {
                if begin.0 == end.0 {
                    cross(begin, begin.1, begin.0, layer, &horz, &mut node_map);
                    cross(end, end.1, end.0, layer, &horz, &mut node_map);
                } else {
                    cross(begin, begin.0, begin.1, layer, &vert, &mut node_map);
                    cross(end, end.0, end.1, layer, &vert, &mut node_map);
                }
            }
            DrFig::Via { via, origin, .. } => {
                let vd = &tech.via_defs[via];
                for l in [vd.layer1, vd.layer2] {
                    cross(origin, origin.1, origin.0, l, &horz, &mut node_map);
                    cross(origin, origin.0, origin.1, l, &vert, &mut node_map);
                }
            }
            DrFig::Patch { .. } => {}
        }
    }
    for (k, locs) in pin2ep.values().enumerate() {
        for &pr in locs {
            node_map.entry(pr).or_default().insert(objs.len() + k);
        }
    }
    let n = objs.len() + pin2ep.len();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for idxs in node_map.values() {
        let v: Vec<usize> = idxs.iter().copied().collect();
        for a in 0..v.len() {
            for &b in &v[a + 1..] {
                adj[v[a]].push(b);
                adj[b].push(v[a]);
            }
        }
    }
    let mut comp = vec![0usize; n];
    let mut visited = vec![false; n];
    let mut cur = 0usize;
    while let Some(src) = visited.iter().position(|&v| !v) {
        let mut pq: std::collections::BinaryHeap<std::cmp::Reverse<(u32, usize)>> = std::collections::BinaryHeap::new();
        pq.push(std::cmp::Reverse((0, src)));
        while let Some(std::cmp::Reverse((cost, i))) = pq.pop() {
            if visited[i] {
                continue;
            }
            visited[i] = true;
            comp[i] = cur;
            for &nb in &adj[i] {
                if !visited[nb] {
                    pq.push(std::cmp::Reverse((cost + 1, nb)));
                }
            }
        }
        cur += 1;
    }
    comp
}

/// Where a worker net's ext wires leave the route box from a side: a vertical wire within the
/// box's x span starting on its top edge going up, or ending on its bottom edge coming from
/// below; a horizontal one likewise on the right and left edges. Ordered by point, then layer.
fn ext_boundary_points(rb: &Rect, ext: &[crate::dr::cost::DrFig]) -> BTreeSet<(P, usize)> {
    use crate::dr::cost::DrFig;
    let mut out = BTreeSet::new();
    for f in ext {
        if let DrFig::Seg { layer, begin, end, .. } = *f {
            if begin.0 == end.0 && begin.0 >= rb.xl && end.0 <= rb.xh {
                if begin.1 == rb.yh && end.1 > rb.yh {
                    out.insert((begin, layer));
                }
                if end.1 == rb.yl && begin.1 < rb.yl {
                    out.insert((end, layer));
                }
            } else if begin.1 == end.1 && begin.1 >= rb.yl && end.1 <= rb.yh {
                if begin.0 == rb.xh && end.0 > rb.xh {
                    out.insert((begin, layer));
                }
                if end.0 == rb.xl && begin.0 < rb.xl {
                    out.insert((end, layer));
                }
            }
        }
    }
    out
}

/// Each boundary point's access area: the net's committed wires that start (or end) there and
/// leave the route box, length × width; plus half the box of a via of the net (a patch's whole
/// box) found AT THE POINT whose origin is the wire's far end (⛔ the reference searches the
/// shapes at the point, not at the far end — so this adds only when the far end is the point).
/// The FIRST such via or patch counts, in the worker region query's order: a via and a patch
/// both at the far end give different areas, and the reference's query returns the patch first
/// on overlapping_edges (its trace; ext order would take the via).
fn init_nets_boundary_area(tech: &crate::tech::Tech, rb: &Rect, nets: &mut [DrNet]) {
    use crate::dr::cost::DrFig;
    let layers: BTreeSet<usize> = nets.iter().flat_map(|n| n.pins.iter().filter(|p| p.term.is_none()).flat_map(|p| p.patterns.iter().map(|a| a.layer))).collect();
    if layers.is_empty() {
        return;
    }
    // A fig's boxes on layer `l` as the worker region query stores them: a shape's box; a via's
    // figs on that layer, each its own entry.
    let fig_boxes = |f: &DrFig, l: usize| -> Vec<Rect> {
        match f {
            DrFig::Via { via, origin, .. } => {
                let vd = &tech.via_defs[*via];
                let figs = if vd.layer1 == l { &vd.layer1_figs } else if vd.layer2 == l { &vd.layer2_figs } else if vd.cut == l { &vd.cut_figs } else { return Vec::new() };
                figs.iter().map(|r| Rect { xl: r.xl + origin.0, yl: r.yl + origin.1, xh: r.xh + origin.0, yh: r.yh + origin.1 }).collect()
            }
            _ => {
                let (fl, b) = crate::dr::design::stored_box(tech, f);
                if fl == l { vec![b] } else { Vec::new() }
            }
        }
    };
    // `FlexDRWorkerRegionQuery::init` on those layers: every net in order, its route figs then
    // its ext figs, bulk-loaded. Values: (net, ext?, fig).
    let trees: BTreeMap<usize, PackedRTree<(usize, bool, usize)>> = layers
        .iter()
        .map(|&l| {
            let mut v = Vec::new();
            for (ni, net) in nets.iter().enumerate() {
                for (is_ext, figs) in [(false, &net.route), (true, &net.ext)] {
                    for (k, f) in figs.iter().enumerate() {
                        v.extend(fig_boxes(f, l).into_iter().map(|b| (b, (ni, is_ext, k))));
                    }
                }
            }
            (l, PackedRTree::new(v))
        })
        .collect();
    let mut areas: Vec<(usize, usize, usize, i64)> = Vec::new();
    for (ni, net) in nets.iter().enumerate() {
        for (pi, pin) in net.pins.iter().enumerate() {
            if pin.term.is_some() {
                continue;
            }
            for (ai, ap) in pin.patterns.iter().enumerate() {
                let (bp, l) = (ap.point, ap.layer);
                let q = Rect { xl: bp.0, yl: bp.1, xh: bp.0, yh: bp.1 };
                // The net's shapes at the point on the layer, in the query's order, with their boxes.
                let here: Vec<(&DrFig, Rect)> = trees[&l]
                    .query(&q)
                    .into_iter()
                    .filter(|(_, (n, _, _))| *n == ni)
                    .map(|(b, (_, is_ext, k))| (if *is_ext { &net.ext[*k] } else { &net.route[*k] }, *b))
                    .collect();
                let mut area: i64 = 0;
                for &(f, _) in &here {
                    let DrFig::Seg { begin: psb, end: pse, width, .. } = *f else { continue };
                    let len = i64::from((pse.0 - psb.0).abs() + (pse.1 - psb.1).abs());
                    let far = if bp == psb && !in_box(rb, pse) {
                        Some(pse)
                    } else if !in_box(rb, psb) && bp == pse {
                        Some(psb)
                    } else {
                        None
                    };
                    let Some(far) = far else { continue };
                    area += len * i64::from(width);
                    for &(g, b) in &here {
                        match g {
                            DrFig::Via { origin, .. } if *origin == far => {
                                area += i64::from(b.dx()) * i64::from(b.dy()) / 2;
                                break;
                            }
                            DrFig::Patch { origin, .. } if *origin == far => {
                                area += i64::from(b.dx()) * i64::from(b.dy());
                                break;
                            }
                            _ => {}
                        }
                    }
                }
                areas.push((ni, pi, ai, area));
            }
        }
    }
    for (ni, pi, ai, area) in areas {
        nets[ni].pins[pi].patterns[ai].begin_area = area;
    }
}

/// A net's parts: its guides and terminals (terminals' boxes) that touch, depth first; parts
/// without a guide dropped. One part (or none): everything. Several: each terminal to the part
/// nearest it (its own part first), each boundary point to the part whose guide is nearest (plus
/// the layer difference).
fn init_nets_init_dr_helper(inp: &DrNetInput<'_>, terms: &[usize], guides: &[(usize, Rect)], bounds: &[(P, usize)], ext: Vec<crate::dr::cost::DrFig>) -> Vec<NetPart> {
    // Nodes: guides first, then terminals.
    let mut rects: Vec<Rect> = guides.iter().map(|g| g.1).collect();
    let n_guides = rects.len();
    rects.extend(terms.iter().map(|&t| inp.terms[t].bbox));
    let n = rects.len();
    let mut adj: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n {
        for j in i + 1..n {
            if touches(&rects[i], &rects[j]) {
                adj.entry(i).or_default().push(j);
                adj.entry(j).or_default().push(i);
            }
        }
    }
    let mut visited = vec![false; n];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for i in 0..n {
        if visited[i] {
            continue;
        }
        let mut comp = Vec::new();
        let mut stack = vec![i];
        while let Some(node) = stack.pop() {
            if visited[node] {
                continue;
            }
            visited[node] = true;
            comp.push(node);
            if let Some(nb) = adj.get(&node) {
                for &x in nb {
                    if !visited[x] {
                        stack.push(x);
                    }
                }
            }
        }
        comps.push(comp);
    }
    comps.retain(|c| c.iter().any(|&k| k < n_guides));
    if comps.len() <= 1 {
        return vec![(terms.to_vec(), bounds.to_vec(), ext)];
    }
    let mut out: Vec<NetPart> = vec![(Vec::new(), Vec::new(), Vec::new()); comps.len()];
    for (i, &t) in terms.iter().enumerate() {
        let r = inp.terms[t].bbox;
        let (mut best_d, mut best) = (i64::MAX, None);
        'parts: for (j, comp) in comps.iter().enumerate() {
            for &k in comp {
                let d = sq_dist(&rects[k], &r);
                if d < best_d {
                    best_d = d;
                    best = Some(j);
                }
                if k == n_guides + i {
                    best = Some(j);
                    break 'parts;
                }
            }
        }
        if let Some(j) = best {
            out[j].0.push(t);
        }
    }
    for &(pt, l) in bounds {
        let q = Rect { xl: pt.0, yl: pt.1, xh: pt.0, yh: pt.1 };
        let (mut best_d, mut best) = (i64::MAX, None);
        for (j, comp) in comps.iter().enumerate() {
            for &k in comp {
                if k >= n_guides {
                    continue;
                }
                let d = sq_dist(&rects[k], &q) + (guides[k].0 as i64 - l as i64).abs();
                if d < best_d {
                    best_d = d;
                    best = Some(j);
                }
            }
        }
        if let Some(j) = best {
            out[j].1.push((pt, l));
        }
    }
    // Each ext shape to the part whose guide it lies on (same layer, touching), else the nearest.
    for f in ext {
        if let Some(j) = obj_component(inp, &f, &comps, guides, n_guides) {
            out[j].2.push(f);
        }
    }
    out
}

fn obj_component(inp: &DrNetInput<'_>, f: &crate::dr::cost::DrFig, comps: &[Vec<usize>], guides: &[(usize, Rect)], n_guides: usize) -> Option<usize> {
    let (tech, _) = inp.routes?;
    let (layer, rect, same_layer_hit) = match f {
        crate::dr::cost::DrFig::Seg { layer, .. } | crate::dr::cost::DrFig::Patch { layer, .. } => (*layer, crate::dr::design::stored_box(tech, f).1, true),
        crate::dr::cost::DrFig::Via { .. } => (usize::MAX, crate::dr::design::stored_box(tech, f).1, false),
    };
    let (mut best_d, mut best) = (i64::MAX, None);
    for (j, comp) in comps.iter().enumerate() {
        for &k in comp {
            if k >= n_guides {
                continue;
            }
            if same_layer_hit && guides[k].0 == layer && touches(&guides[k].1, &rect) {
                return Some(j);
            }
            let d = sq_dist(&guides[k].1, &rect);
            if d < best_d {
                if !same_layer_hit && d == 0 {
                    return Some(j);
                }
                best_d = d;
                best = Some(j);
            }
        }
    }
    best
}

fn in_box(r: &Rect, p: P) -> bool {
    p.0 >= r.xl && p.0 <= r.xh && p.1 >= r.yl && p.1 <= r.yh
}

fn seg_on_border(r: &Rect, b: P, e: P) -> bool {
    if b.0 == e.0 {
        b.0 == r.xl || b.0 == r.xh
    } else {
        b.1 == r.yl || b.1 == r.yh
    }
}

/// A committed shape against the route box (the first iteration): a wire across it or on its
/// low sides split into the parts before, inside and after it (a part that reaches into the box
/// is a route part, its cut ends extending), one along the far side of it or wholly across its
/// line outside it ext; a via or patch a route part when its origin is strictly inside.
fn split_obj(rb: &Rect, f: &crate::dr::cost::DrFig) -> (Vec<crate::dr::cost::DrFig>, Vec<crate::dr::cost::DrFig>) {
    use crate::dr::cost::DrFig;
    let (mut route, mut ext) = (Vec::new(), Vec::new());
    match *f {
        DrFig::Seg { begin, end, .. } => {
            let vertical = begin.0 == end.0;
            let (c, clo, chi) = if vertical { (begin.0, rb.xl, rb.xh) } else { (begin.1, rb.yl, rb.yh) };
            if c <= clo || chi <= c {
                ext.push(f.clone());
                return (route, ext);
            }
            let (bc, ec, bmin, bmax) = if vertical { (begin.1, end.1, rb.yl, rb.yh) } else { (begin.0, end.0, rb.xl, rb.xh) };
            let part = |lo: i32, hi: i32, ext_begin: bool, ext_end: bool| -> DrFig {
                let mut g = f.clone();
                if let DrFig::Seg { begin: b, end: e, begin_trunc, end_trunc, .. } = &mut g {
                    *b = if vertical { (c, lo) } else { (lo, c) };
                    *e = if vertical { (c, hi) } else { (hi, c) };
                    if ext_begin {
                        *begin_trunc = false;
                    }
                    if ext_end {
                        *end_trunc = false;
                    }
                }
                g
            };
            if bc < bmin {
                let ne = ec.min(bmin);
                if ec < bmin {
                    ext.push(part(bc, ne, false, false));
                } else {
                    route.push(part(bc, ne, false, ec != bmin));
                }
            }
            if bc < bmax && ec > bmin {
                route.push(part(bc.max(bmin), ec.min(bmax), bc < bmin, ec > bmax));
            }
            if ec > bmax {
                let nb = bc.max(bmax);
                if bc > bmax {
                    ext.push(part(nb, ec, false, false));
                } else {
                    route.push(part(nb, ec, bc != bmax, false));
                }
            }
        }
        DrFig::Via { origin, .. } | DrFig::Patch { origin, .. } => {
            if origin.0 > rb.xl && origin.0 < rb.xh && origin.1 > rb.yl && origin.1 < rb.yh {
                route.push(f.clone());
            } else {
                ext.push(f.clone());
            }
        }
    }
    (route, ext)
}

/// Each terminal a pin: its pins' points (the instance's class) inside the route box, the chosen
/// one costing 0 and the rest 1, each with its layer's minimum area. A point above the top routing
/// layer is skipped (upstream a8d25bb0e6: the grid has no node there).
/// A terminal whose every routing-layer point lies OUTSIDE the route box (its access re-made
/// after it was routed, by the max-spacing pass's pin-access re-run) is left out of the worker,
/// as a terminal outside the box is, and reported (DRT-356): upstream fix 0009 for OpenROAD issue
/// #12200, where the reference stops (DRT-1231, register D2). Errors when a terminal has no
/// access point at all (the reference stops there), naming the top routing layer when every
/// point it has lies above it.
fn init_net_term(inp: &DrNetInput<'_>, route_box: &Rect, net: &mut DrNet, terms: &[usize], pin_cnt: &mut usize) -> Result<(), String> {
    for &t in terms {
        let term = &inp.terms[t];
        let mut patterns = Vec::new();
        let (mut above_top, mut in_routing, mut outside) = (false, false, false);
        // ⚠️ The chosen point is looked up by a counter that advances only past pins WITH
        // access, and compared by identity with this pin's points: once the counter falls behind
        // (a pin without access came first), nothing matches and every point costs 1.
        let mut pin_idx = 0usize;
        for (cur, (has, aps, _)) in term.pins.iter().enumerate() {
            let pref = if pin_idx == cur { term.pins[cur].2 } else { None };
            if !has {
                continue;
            }
            for (k, ap) in aps.iter().enumerate() {
                if ap.layer > inp.top_routing_layer {
                    above_top = true;
                    continue;
                }
                in_routing = true;
                let dap = DrAccessPattern { point: ap.point, layer: ap.layer, begin_area: inp.min_area.get(ap.layer).copied().unwrap_or(0), pin_cost: u32::from(Some(k) != pref), ap: Some(ap.clone()) };
                if touches(route_box, &Rect { xl: ap.point.0, yl: ap.point.1, xh: ap.point.0, yh: ap.point.1 }) {
                    patterns.push(dap);
                } else {
                    outside = true;
                }
            }
            pin_idx += 1;
        }
        if patterns.is_empty() {
            if above_top && !in_routing {
                return Err(format!("terminal {} is only accessible above the top routing layer", term.name));
            }
            if outside {
                if let Some(w) = inp.skipped {
                    w.lock().expect("no worker panics holding the warning list").push(format!("Pin {} has no access point in the route box; skipping it in this worker.", term.name));
                }
                continue;
            }
            return Err(format!("terminal {} has no access point in the worker's route box", term.name));
        }
        net.pins.push(DrPin { term: Some(t), id: *pin_cnt, patterns });
        *pin_cnt += 1;
    }
    Ok(())
}

/// Per net, how many of the worker's pins lie in the box of its pins' (chosen, else first)
/// points; a net without a point counts 99999 over the extended box.
fn init_nets_num_pins_in(nets: &mut [DrNet], ext_box: &Rect) {
    let point_of = |p: &DrPin| -> Option<P> { p.patterns.iter().find(|a| a.pin_cost == 0).or(p.patterns.first()).map(|a| a.point) };
    let all: Vec<P> = nets.iter().flat_map(|n| n.pins.iter().filter_map(point_of)).collect();
    for net in nets.iter_mut() {
        let (mut x1, mut x2, mut y1, mut y2) = (ext_box.xh, ext_box.xl, ext_box.yh, ext_box.yl);
        for pin in &net.pins {
            // A pin with no point leaves the point at the origin.
            let pt = point_of(pin).unwrap_or((0, 0));
            x1 = x1.min(pt.0);
            x2 = x2.max(pt.0);
            y1 = y1.min(pt.1);
            y2 = y2.max(pt.1);
        }
        if x1 <= x2 && y1 <= y2 {
            let b = Rect { xl: x1, yl: y1, xh: x2, yh: y2 };
            net.num_pins_in = all.iter().filter(|p| touches(&b, &Rect { xl: p.0, yl: p.1, xh: p.0, yh: p.1 })).count();
            net.pin_box = b;
        } else {
            net.num_pins_in = 99999;
            net.pin_box = *ext_box;
        }
    }
}

/// The routing settings a worker's grid reads.
#[derive(Debug, Clone, Copy)]
pub struct GridConfig {
    pub bottom_routing_layer: usize,
    pub top_routing_layer: usize,
}

/// The layer next to `l` routed across it (two up if within the top routing layer, else two
/// down if within the bottom one).
pub fn non_pref_layer(tech: &crate::tech::Tech, cfg: &GridConfig, l: usize) -> Option<usize> {
    let h = tech.layers[l].is_horizontal();
    if l + 2 <= cfg.top_routing_layer && l + 2 < tech.layers.len() && tech.layers[l + 2].is_horizontal() != h && tech.layers[l + 2].dir != crate::tech::Dir::None {
        return Some(l + 2);
    }
    if l >= 2 && l - 2 >= cfg.bottom_routing_layer && tech.layers[l - 2].is_horizontal() != h && tech.layers[l - 2].dir != crate::tech::Dir::None {
        return Some(l - 2);
    }
    None
}

/// The layers an access point's coordinate joins the grid on (`initTrackCoords_pin`): from its
/// layer, two at a time, to the next one routed across it (clamped into the routing layers).
fn ap_layers(tech: &crate::tech::Tech, cfg: &GridConfig, begin: usize) -> Vec<usize> {
    let end = if begin < cfg.bottom_routing_layer {
        cfg.bottom_routing_layer
    } else if begin > cfg.top_routing_layer {
        cfg.top_routing_layer
    } else {
        non_pref_layer(tech, cfg, begin).unwrap_or(begin)
    };
    let mut out = vec![begin];
    let mut l = begin;
    while l != end {
        l = if end > l { l + 2 } else { l - 2 };
        out.push(l);
    }
    out
}

/// Per layer, the access-point locations (`FlexGridGraph::ap_locs_`, filled with the grid
/// coordinates in `initTrackCoords_pin`): each access point of every pin, on each of its
/// [`ap_layers`]. Read by [`init_edges`] only — the reference clears them once the edges exist.
pub fn access_point_locations(tech: &crate::tech::Tech, cfg: &GridConfig, nets: &[DrNet]) -> ApLocs {
    let mut out = ApLocs::new();
    for pin in nets.iter().flat_map(|n| &n.pins) {
        for ap in &pin.patterns {
            for l in ap_layers(tech, cfg, ap.layer) {
                out.insert((l, ap.point));
            }
        }
    }
    out
}

/// (layer, point) of every access point location; see [`access_point_locations`].
pub type ApLocs = BTreeSet<(usize, (i32, i32))>;

/// Per layer, per coordinate: whether it is a real track (`true`) or added for an access point, a
/// route or a box side (`false`). Layer `None` holds the route and extended boxes' sides.
pub type CoordMaps = BTreeMap<Option<usize>, BTreeMap<i32, bool>>;

/// A worker's grid coordinates: the x and y maps (see [`CoordMaps`]), and the routing layers (up
/// to the top routing layer). Added in order — a later add of a real track overrides: each
/// access point's coordinate across its layer on every layer from it to the next one routed
/// across (clamped into the routing layers), the route and extended boxes' sides, then every
/// routing layer's PREFERRED-direction tracks inside the extended box (low side included, high
/// side not). A unidirectional layer takes its tracks in BOTH directions (wrong-way coordinates
/// join the grid, though no edge runs along them).
pub fn grid_maps(tech: &crate::tech::Tech, tracks: &[crate::tech::TrackPattern], cfg: &GridConfig, route_box: &Rect, ext_box: &Rect, nets: &[DrNet]) -> (CoordMaps, CoordMaps, Vec<usize>) {
    let mut xm: CoordMaps = BTreeMap::new();
    let mut ym: CoordMaps = BTreeMap::new();
    for b in [route_box, ext_box] {
        for c in [b.xl, b.xh] {
            xm.entry(None).or_default().insert(c, false);
        }
        for c in [b.yl, b.yh] {
            ym.entry(None).or_default().insert(c, false);
        }
    }
    for net in nets {
        // The net's committed shapes: a wire's ends and line, each via's point on its layers.
        // Its committed shapes: ext, then route.
        for f in net.ext.iter().chain(&net.route) {
            match *f {
                crate::dr::cost::DrFig::Seg { layer: l, begin, end, .. } => {
                    let l2 = non_pref_layer(tech, cfg, l).unwrap_or(l);
                    if begin.0 == end.0 {
                        let (lx, ly) = if tech.layers[l].is_horizontal() { (l2, l) } else { (l, l2) };
                        xm.entry(Some(lx)).or_default().insert(begin.0, false);
                        ym.entry(Some(ly)).or_default().insert(begin.1, false);
                        ym.entry(Some(ly)).or_default().insert(end.1, false);
                    } else {
                        let (lx, ly) = if tech.layers[l].is_vertical() { (l, l2) } else { (l2, l) };
                        xm.entry(Some(lx)).or_default().insert(begin.0, false);
                        xm.entry(Some(lx)).or_default().insert(end.0, false);
                        ym.entry(Some(ly)).or_default().insert(begin.1, false);
                    }
                }
                crate::dr::cost::DrFig::Via { via, origin, .. } => {
                    let vd = &tech.via_defs[via];
                    for l in [vd.layer1, vd.layer2] {
                        if tech.layers[l].is_horizontal() {
                            ym.entry(Some(l)).or_default().insert(origin.1, false);
                        } else {
                            xm.entry(Some(l)).or_default().insert(origin.0, false);
                        }
                    }
                }
                crate::dr::cost::DrFig::Patch { .. } => {}
            }
        }
        for pin in &net.pins {
            for ap in &pin.patterns {
                for l in ap_layers(tech, cfg, ap.layer) {
                    if tech.layers[l].is_horizontal() {
                        ym.entry(Some(l)).or_default().insert(ap.point.1, false);
                    } else {
                        xm.entry(Some(l)).or_default().insert(ap.point.0, false);
                    }
                }
            }
        }
    }
    let mut zs: Vec<usize> = Vec::new();
    for (l, layer) in tech.layers.iter().enumerate() {
        if layer.kind != crate::tech::LayerKind::Routing || l > cfg.top_routing_layer {
            continue;
        }
        for tp in tracks.iter().filter(|t| t.layer == l) {
            // ⚠️ With non-preferred tracks allowed, only the preferred-direction patterns — every
            // pattern on a unidirectional layer.
            let pref = (tp.vertical_tracks && layer.dir == crate::tech::Dir::Vertical) || (!tp.vertical_tracks && layer.dir == crate::tech::Dir::Horizontal);
            if !pref && !layer.is_unidirectional() {
                continue;
            }
            let (lo, hi) = if tp.vertical_tracks { (ext_box.xl, ext_box.xh) } else { (ext_box.yl, ext_box.yh) };
            let mut k = ((lo - tp.start) / tp.spacing).max(0);
            if k * tp.spacing + tp.start < lo {
                k += 1;
            }
            while k < tp.num && k * tp.spacing + tp.start < hi {
                let c = k * tp.spacing + tp.start;
                if tp.vertical_tracks {
                    xm.entry(Some(l)).or_default().insert(c, true);
                } else {
                    ym.entry(Some(l)).or_default().insert(c, true);
                }
                k += 1;
            }
        }
        zs.push(l);
    }
    (xm, ym, zs)
}

/// The sorted, distinct coordinates of all layers' maps.
pub fn coords(m: &CoordMaps) -> Vec<i32> {
    let s: BTreeSet<i32> = m.values().flat_map(|v| v.keys().copied()).collect();
    s.into_iter().collect()
}

/// [`grid_maps`], flattened: the x and y coordinates and the layers.
pub fn grid_coords(tech: &crate::tech::Tech, tracks: &[crate::tech::TrackPattern], cfg: &GridConfig, route_box: &Rect, ext_box: &Rect, nets: &[DrNet]) -> (Vec<i32>, Vec<i32>, Vec<usize>) {
    let (xm, ym, zs) = grid_maps(tech, tracks, cfg, route_box, ext_box, nets);
    (coords(&xm), coords(&ym), zs)
}

/// A grid node: its edges east, north and up; whether each is blocked, off-track (a "grid
/// cost") or an access point's (an "ap cost"); a special via at it; and its costs — each an
/// 8-bit count that saturates at 255 and floors at 0 (the adjacent-node getters read them).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Node {
    pub east: bool,
    pub north: bool,
    pub up: bool,
    pub blocked_e: bool,
    pub blocked_n: bool,
    pub blocked_u: bool,
    pub svia: bool,
    pub override_via: bool,
    pub grid_cost_e: bool,
    pub grid_cost_n: bool,
    pub grid_cost_u: bool,
    pub ap_cost_e: bool,
    pub ap_cost_n: bool,
    pub ap_cost_u: bool,
    pub route_planar: u8,
    pub route_via: u8,
    pub marker_planar: u8,
    pub marker_via: u8,
    pub fixed_via: u8,
    pub fixed_h: u8,
    pub fixed_v: u8,
    pub route_planar_ndr: u8,
    pub route_via_ndr: u8,
    pub fixed_via_ndr: u8,
    pub fixed_h_ndr: u8,
    pub fixed_v_ndr: u8,
}

/// A worker's grid graph.
#[derive(Debug, Clone)]
pub struct GridGraph {
    pub xs: Vec<i32>,
    pub ys: Vec<i32>,
    /// The routing layer of each z.
    pub zs: Vec<usize>,
    pub nodes: Vec<Node>,
}

impl GridGraph {
    pub fn idx(&self, x: usize, y: usize, z: usize) -> usize {
        (z * self.ys.len() + y) * self.xs.len() + x
    }
}

/// The edges: per layer (z), its preferred-direction edges along each of its own tracks (off-track
/// coordinates and the route box's sides costed), up-vias where the layer two above has a
/// coordinate (costed when either is off-track) unless the default via there would leave the
/// die, and non-preferred edges along the coordinates of the layer routed across it (all
/// costed; none on a unidirectional layer). An edge exists only with both ends inside the ROUTE
/// box. On a unidirectional layer a preferred edge is left out where the default via there leaves
/// the die and so would the ones above and below, across the layer's direction.
/// ⚠️ An off-track cost bit is set whether or not its edge was added (outside the route box it
/// was not).
#[allow(clippy::too_many_arguments)]
pub fn init_edges(tech: &crate::tech::Tech, defaults: &[Option<usize>], cfg: &GridConfig, xm: &CoordMaps, ym: &CoordMaps, zs: &[usize], route_box: &Rect, die: &Rect, ap_locs: &ApLocs) -> GridGraph {
    let (xs, ys) = (coords(xm), coords(ym));
    let mut g = GridGraph { nodes: vec![Node::default(); xs.len() * ys.len() * zs.len()], xs, ys, zs: zs.to_vec() };
    let empty: BTreeMap<i32, bool> = BTreeMap::new();
    let map = |m: &'_ CoordMaps, l: usize| -> BTreeMap<i32, bool> { m.get(&Some(l)).cloned().unwrap_or_else(|| empty.clone()) };
    let in_box = |p: P| route_box.xl <= p.0 && p.0 <= route_box.xh && route_box.yl <= p.1 && p.1 <= route_box.yh;
    let out_of_die_via = |g: &GridGraph, x: usize, y: usize, l: usize| -> bool {
        if l + 1 >= tech.layers.len() {
            return false;
        }
        let Some(v) = defaults.get(l + 1).copied().flatten() else { return true };
        let vd = &tech.via_defs[v];
        let (b1, b2) = (vd.layer1_bbox(), vd.layer2_bbox());
        let (px, py) = (g.xs[x], g.ys[y]);
        let b = Rect { xl: b1.xl.min(b2.xl) + px, yl: b1.yl.min(b2.yl) + py, xh: b1.xh.max(b2.xh) + px, yh: b1.yh.max(b2.yh) + py };
        !(die.xl <= b.xl && die.yl <= b.yl && b.xh <= die.xh && b.yh <= die.yh)
    };
    // Whether neither the via above nor the one below would stay inside the die across the
    // layer's direction (a missing via counts as leaving it; none above the top layer, as an
    // empty box at the origin, as staying — unless the die does not reach the origin).
    let has_out_of_die_viol = |g: &GridGraph, x: usize, y: usize, l: usize| -> bool {
        if !tech.layers[l].is_unidirectional() {
            return false;
        }
        let (px, py) = (g.xs[x], g.ys[y]);
        let test = |cut: usize| -> Rect {
            match defaults.get(cut).copied().flatten() {
                Some(v) => {
                    let vd = &tech.via_defs[v];
                    let (b1, b2) = (vd.layer1_bbox(), vd.layer2_bbox());
                    Rect { xl: b1.xl.min(b2.xl) + px, yl: b1.yl.min(b2.yl) + py, xh: b1.xh.max(b2.xh) + px, yh: b1.yh.max(b2.yh) + py }
                }
                None => Rect { xl: die.xl - 1, yl: die.yl - 1, xh: die.xh + 1, yh: die.yh + 1 },
            }
        };
        let zero = Rect { xl: 0, yl: 0, xh: 0, yh: 0 };
        let up = if l + 1 < tech.layers.len() { test(l + 1) } else { zero };
        let down = if l >= 1 { test(l - 1) } else { zero };
        if tech.layers[l].is_vertical() {
            (up.xh > die.xh || up.xl < die.xl) && (down.xh > die.xh || down.xl < die.xl)
        } else {
            (up.yh > die.yh || up.yl < die.yl) && (down.yh > die.yh || down.yl < die.yl)
        }
    };
    let (nx, ny) = (g.xs.len(), g.ys.len());
    for (z, &l) in zs.iter().enumerate() {
        let non_pref = if l + 2 <= cfg.top_routing_layer { l + 2 } else if l >= 2 { l - 2 } else { l };
        let in_range = l >= cfg.bottom_routing_layer && l <= cfg.top_routing_layer;
        let horizontal = tech.layers[l].is_horizontal();
        // Right-way-on-grid-only: a right-way edge only on a real track; an up-via off the grid
        // only at an access point location.
        let rwogo = tech.layers[l].right_way_on_grid_only;
        let (own, up2, np) = if horizontal { (map(ym, l), map(xm, l + 2), map(xm, non_pref)) } else { (map(xm, l), map(ym, l + 2), map(ym, non_pref)) };
        // Preferred edges and up-vias.
        let (outer, inner) = if horizontal { (ny, nx) } else { (nx, ny) };
        for o in 0..outer {
            let oc = if horizontal { g.ys[o] } else { g.xs[o] };
            let Some(&track) = own.get(&oc) else { continue };
            for i in 0..inner {
                let (x, y) = if horizontal { (i, o) } else { (o, i) };
                let ood = out_of_die_via(&g, x, y, l);
                if in_range && (!ood || !has_out_of_die_viol(&g, x, y, l)) && (!rwogo || track) {
                    let (x2, y2) = if horizontal { (x + 1, y) } else { (x, y + 1) };
                    let added = x2 < nx && y2 < ny && in_box((g.xs[x], g.ys[y])) && in_box((g.xs[x2], g.ys[y2]));
                    let border = if horizontal { oc == route_box.yl || oc == route_box.yh } else { oc == route_box.xl || oc == route_box.xh };
                    let k = g.idx(x, y, z);
                    if horizontal {
                        g.nodes[k].east |= added;
                        g.nodes[k].grid_cost_e |= !track || border;
                    } else {
                        g.nodes[k].north |= added;
                        g.nodes[k].grid_cost_n |= !track || border;
                    }
                }
                if ood {
                    continue;
                }
                let ic = if horizontal { g.xs[x] } else { g.ys[y] };
                let Some(&track2) = up2.get(&ic) else { continue };
                let on_grid = track && track2;
                if on_grid || !rwogo || ap_locs.contains(&(l, (g.xs[x], g.ys[y]))) {
                    let k = g.idx(x, y, z);
                    g.nodes[k].up |= z + 1 < zs.len() && in_box((g.xs[x], g.ys[y]));
                    g.nodes[k].grid_cost_u |= !on_grid;
                }
            }
        }
        // Non-preferred edges along the coordinates of the layer routed across.
        if in_range && !tech.layers[l].is_unidirectional() {
            for i in 0..inner {
                let ic = if horizontal { g.xs[i] } else { g.ys[i] };
                if !np.contains_key(&ic) {
                    continue;
                }
                for o in 0..outer {
                    let (x, y) = if horizontal { (i, o) } else { (o, i) };
                    let (x2, y2) = if horizontal { (x, y + 1) } else { (x + 1, y) };
                    let added = x2 < nx && y2 < ny && in_box((g.xs[x], g.ys[y])) && in_box((g.xs[x2], g.ys[y2]));
                    let k = g.idx(x, y, z);
                    if horizontal {
                        g.nodes[k].north |= added;
                        g.nodes[k].grid_cost_n = true;
                    } else {
                        g.nodes[k].east |= added;
                        g.nodes[k].grid_cost_e = true;
                    }
                }
            }
        }
    }
    g
}

/// The margin around a worker's route box (MTSAFEDIST): 2000, or when larger the largest spacing
/// any non-default rule sets on a routing layer at or below the top routing layer (io `setNDRs`),
/// or the largest LENGTH … WITHIN distance of a converted LEF58 minimum-cut rule (io
/// `convertLef58MinCutConstraints`, not limited by layer).
///
/// Rule (reference io `setNDRs`, since the b6cfa691 pin): only routing layers whose number is at
/// most TOP_ROUTING_LAYER grow the margin; a non-default spacing on a layer above it never applies
/// to a routed shape (the via stack to a pin up there uses the default rule). Layers below the
/// bottom routing layer still count, since pin access puts vias there. NDR spacings are held by
/// routing index z, the layer `2 * (z + 1)`.
pub fn mt_safe_dist(tech: &crate::tech::Tech, ndrs: &[&crate::dr::rules::NdrRule], top_routing_layer: usize) -> i32 {
    let routable = |z: usize| 2 * (z + 1) <= top_routing_layer;
    ndrs.iter()
        .flat_map(|n| n.spacings.iter().enumerate().filter(|&(z, _)| routable(z)).map(|(_, &s)| s))
        .chain(tech.layers.iter().map(|l| l.mt_safe_dist))
        .fold(2000, i32::max)
}

/// Each net's committed shapes placed on the worker's grid: a wire's ends (clamped into the
/// extended box), a via's point on its two layers. A shape whose point the grid lacks keeps
/// index 0 there.
pub fn localize_ext(tech: &crate::tech::Tech, g: &GridGraph, ext_box: &Rect, nets: &mut [DrNet]) {
    let ix = |v: &[i32], c: i32| v.binary_search(&c).unwrap_or(0);
    for n in nets.iter_mut() {
        // Its committed shapes, ext and route alike.
        for f in n.ext.iter_mut().chain(n.route.iter_mut()) {
            match f {
                crate::dr::cost::DrFig::Seg { layer, begin, end, bi, ei, .. } => {
                    let b = (begin.0.max(ext_box.xl), begin.1.max(ext_box.yl));
                    let e = (end.0.min(ext_box.xh), end.1.min(ext_box.yh));
                    let z = g.zs.iter().position(|&l| l == *layer).unwrap_or(0);
                    *bi = (ix(&g.xs, b.0), ix(&g.ys, b.1), z);
                    *ei = (ix(&g.xs, e.0), ix(&g.ys, e.1), z);
                }
                crate::dr::cost::DrFig::Via { via, origin, bi, ei, .. } => {
                    let vd = &tech.via_defs[*via];
                    let z1 = g.zs.iter().position(|&l| l == vd.layer1).unwrap_or(0);
                    let z2 = g.zs.iter().position(|&l| l == vd.layer2).unwrap_or(0);
                    *bi = (ix(&g.xs, origin.0), ix(&g.ys, origin.1), z1);
                    *ei = (ix(&g.xs, origin.0), ix(&g.ys, origin.1), z2);
                }
                crate::dr::cost::DrFig::Patch { .. } => {}
            }
        }
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::tech::{Dir, Layer, LayerKind, Tech, TrackPattern, ViaDef};

    /// 2 horizontal (tracks y = 100 + 200k, and a wrong-way pattern x = 50 + 200k), 3 cut (a
    /// default via 300 × 300), 4 vertical (tracks x = 100 + 200k); die and boxes 0..1000.
    fn uni(rect_only: bool) -> (Tech, Vec<TrackPattern>, Vec<Option<usize>>, GridConfig, Rect) {
        let routing = |dir| Layer { kind: LayerKind::Routing, dir, width: 100, min_width: 100, pitch: 200, rect_only, ..Default::default() };
        let sq = Rect::new(-150, -150, 150, 150);
        let mut t = Tech {
            layers: vec![Layer::default(), Layer::default(), routing(Dir::Horizontal), Layer { kind: LayerKind::Cut, ..Default::default() }, routing(Dir::Vertical)],
            via_defs: vec![ViaDef { name: "v".into(), is_default: true, layer1: 2, cut: 3, layer2: 4, layer1_figs: vec![sq], cut_figs: vec![sq], layer2_figs: vec![sq], cut_class: None }],
            ..Default::default()
        };
        t.layers[4].rect_only = false;
        let tracks = vec![
            TrackPattern { layer: 2, vertical_tracks: false, start: 100, num: 5, spacing: 200 },
            TrackPattern { layer: 2, vertical_tracks: true, start: 50, num: 5, spacing: 200 },
            TrackPattern { layer: 4, vertical_tracks: true, start: 100, num: 5, spacing: 200 },
        ];
        (t, tracks, vec![None, None, None, Some(0), None], GridConfig { bottom_routing_layer: 2, top_routing_layer: 4 }, Rect::new(0, 0, 1000, 1000))
    }

    // Rule: in an incremental first iteration a net routed before takes no gr pin and no guide:
    // one whose gr pin or guide lies in the route box while none of its shapes reaches the
    // extended box makes no worker net (it would otherwise become an empty one).
    #[test]
    fn a_net_routed_before_takes_no_gr_pin_and_no_guide() {
        use crate::dr::guides::GCellGrid;
        use crate::rtree::PackedRTree;
        let grid = GCellGrid { x: (0, 10, 1000), y: (0, 10, 1000), die: Rect::new(0, 0, 10000, 10000) };
        let route_box = Rect::new(0, 0, 3000, 3000);
        let ext_box = Rect::new(-500, -500, 3500, 3500);
        let t = Tech::default();
        let routes = crate::dr::design::DesignRoutes::default();
        let term = DrTerm { name: "i/a".into(), is_port: false, order: 0, net: Some(0), bbox: Rect::new(900, 900, 1100, 1100), pins: Vec::new() };
        let initial = |n: usize| n == 0;
        let run = |gr: bool, guide: bool| {
            let mut trees: Vec<PackedRTree<(usize, P, P)>> = (0..3).map(|_| PackedRTree::new(Vec::new())).collect();
            if guide {
                trees[2] = PackedRTree::new(vec![(Rect::new(500, 500, 1500, 500), (0, (500, 500), (1500, 500)))]);
            }
            let gr_pins = PackedRTree::new(if gr { vec![(Rect::new(1000, 1000, 1000, 1000), 0)] } else { Vec::new() });
            let terms = [term.clone()];
            let inp = DrNetInput { grid: &grid, guides: &trees, gr_pins: &gr_pins, terms: &terms, min_area: &[0, 0, 0], routes: Some((&t, &routes)), term_at: None, top_routing_layer: usize::MAX, skipped: None };
            init_nets_init_dr(&inp, &route_box, &ext_box, &BoundaryPins::new(), Some(&initial)).expect("nets").len()
        };
        assert_eq!((run(true, false), run(false, true)), (0, 0));
    }

    // Rule (upstream a8d25bb0e6, initNet_term_helper): an access point above the top routing layer
    // is skipped (the grid has no node there); the chosen point is still matched by identity, so
    // when the chosen one was skipped every kept point costs 1. A terminal whose every point lies
    // above it is an error naming the top routing layer.
    #[test]
    fn an_access_point_above_the_top_routing_layer_is_skipped() {
        use crate::dr::guides::GCellGrid;
        use crate::rtree::PackedRTree;
        let grid = GCellGrid { x: (0, 10, 1000), y: (0, 10, 1000), die: Rect::new(0, 0, 10000, 10000) };
        let route_box = Rect::new(0, 0, 3000, 3000);
        let t = Tech::default();
        let routes = crate::dr::design::DesignRoutes::default();
        let trees: Vec<PackedRTree<(usize, P, P)>> = (0..7).map(|_| PackedRTree::new(Vec::new())).collect();
        let gr_pins = PackedRTree::new(Vec::new());
        let ap = |layer| DrAp { point: (1000, 1000), layer, access: 16, vias: vec![] };
        let term = |aps: Vec<DrAp>| DrTerm { name: "i/a".into(), is_port: false, order: 0, net: Some(0), bbox: Rect::new(900, 900, 1100, 1100), pins: vec![(true, aps, Some(1))] };
        let run = |aps: Vec<DrAp>| {
            let terms = [term(aps)];
            let inp = DrNetInput { grid: &grid, guides: &trees, gr_pins: &gr_pins, terms: &terms, min_area: &[0; 7], routes: Some((&t, &routes)), term_at: None, top_routing_layer: 4, skipped: None };
            let mut net = DrNet { id: 0, net: 0, pins: Vec::new(), num_pins_in: 0, pin_box: route_box, ext: Vec::new(), route: Vec::new() };
            let mut cnt = 0;
            init_net_term(&inp, &route_box, &mut net, &[0], &mut cnt).map(|()| net.pins[0].patterns.iter().map(|p| (p.layer, p.pin_cost)).collect::<Vec<_>>())
        };
        assert_eq!(run(vec![ap(2), ap(6)]), Ok(vec![(2, 1)]));
        assert_eq!(run(vec![ap(2), ap(4)]), Ok(vec![(2, 1), (4, 0)]));
        assert!(run(vec![ap(6), ap(6)]).is_err_and(|e| e.contains("only accessible above the top routing layer")));
    }

    // Rule (upstream fix 0009, OpenROAD issue #12200, register D2): a terminal whose every
    // routing-layer access point lies outside the route box is left out of the worker (no pin),
    // with DRT-356 — the clean reference stops there with DRT-1231. A terminal with no access
    // point at all is still an error.
    #[test]
    fn a_terminal_with_every_access_point_outside_the_route_box_is_skipped() {
        use crate::dr::guides::GCellGrid;
        use crate::rtree::PackedRTree;
        let grid = GCellGrid { x: (0, 10, 1000), y: (0, 10, 1000), die: Rect::new(0, 0, 10000, 10000) };
        let route_box = Rect::new(0, 0, 3000, 3000);
        let t = Tech::default();
        let routes = crate::dr::design::DesignRoutes::default();
        let trees: Vec<PackedRTree<(usize, P, P)>> = (0..7).map(|_| PackedRTree::new(Vec::new())).collect();
        let gr_pins = PackedRTree::new(Vec::new());
        let ap = |x| DrAp { point: (x, 1000), layer: 2, access: 16, vias: vec![] };
        let term = |aps: Vec<DrAp>| DrTerm { name: "i/a".into(), is_port: false, order: 0, net: Some(0), bbox: Rect::new(900, 900, 1100, 1100), pins: vec![(true, aps, None)] };
        let run = |aps: Vec<DrAp>| {
            let terms = [term(aps)];
            let warn = std::sync::Mutex::new(Vec::new());
            let inp = DrNetInput { grid: &grid, guides: &trees, gr_pins: &gr_pins, terms: &terms, min_area: &[0; 7], routes: Some((&t, &routes)), term_at: None, top_routing_layer: 4, skipped: Some(&warn) };
            let mut net = DrNet { id: 0, net: 0, pins: Vec::new(), num_pins_in: 0, pin_box: route_box, ext: Vec::new(), route: Vec::new() };
            let mut cnt = 0;
            init_net_term(&inp, &route_box, &mut net, &[0], &mut cnt).map(|()| (net.pins.len(), cnt, warn.into_inner().expect("no panic")))
        };
        assert_eq!(run(vec![ap(5000), ap(6000)]), Ok((0, 0, vec!["Pin i/a has no access point in the route box; skipping it in this worker.".to_string()])));
        assert_eq!(run(vec![ap(5000), ap(1000)]), Ok((1, 1, Vec::new())));
        assert!(run(Vec::new()).is_err_and(|e| e.contains("has no access point")));
    }

    // Rule: a unidirectional layer takes its track patterns in BOTH directions into the grid —
    // layer 2's wrong-way x = 50 joins the coordinates only when it is rect-only.
    #[test]
    fn a_unidirectional_layer_adds_its_wrong_way_tracks_to_the_grid() {
        for ro in [true, false] {
            let (t, tracks, _, cfg, b) = uni(ro);
            let (xm, _, _) = grid_maps(&t, &tracks, &cfg, &b, &b, &[]);
            assert_eq!(coords(&xm).contains(&50), ro);
        }
    }

    // Rule: no non-preferred edges on a unidirectional layer (layer 2 is horizontal: no north
    // edge along layer 4's x = 100 track), and a preferred edge is left out where the default
    // via there leaves the die and so would the ones above and below (row y = 100: the via
    // reaches y = −50; there is no via below).
    #[test]
    fn a_unidirectional_layer_has_no_wrong_way_edges_and_none_leaving_the_die() {
        for ro in [true, false] {
            let (t, tracks, defaults, cfg, b) = uni(ro);
            let (xm, ym, zs) = grid_maps(&t, &tracks, &cfg, &b, &b, &[]);
            let g = init_edges(&t, &defaults, &cfg, &xm, &ym, &zs, &b, &b, &ApLocs::new());
            let x = g.xs.iter().position(|&c| c == 100).unwrap();
            let y1 = g.ys.iter().position(|&c| c == 100).unwrap();
            let y3 = g.ys.iter().position(|&c| c == 300).unwrap();
            assert_eq!(g.nodes[g.idx(x, y3, 0)].north, !ro);
            assert_eq!(g.nodes[g.idx(x, y1, 0)].east, !ro);
            assert!(g.nodes[g.idx(x, y3, 0)].east);
        }
    }

    // Rule (`FlexGridGraph::initEdges`, right-way-on-grid-only): on such a layer a right-way edge
    // runs only along a real track (not along a coordinate an access point added), and an up-via
    // off the grid only at an access point location (`isAccessPointLocation`) — there it costs as
    // off-grid. Without the constraint both exist. Layer 2 is horizontal; y = 400 is off-track.
    #[test]
    fn a_right_way_on_grid_only_layer_keeps_edges_on_tracks_and_off_grid_vias_at_access_points() {
        for rwogo in [true, false] {
            let (mut t, tracks, defaults, cfg, b) = uni(false);
            t.layers[2].right_way_on_grid_only = rwogo;
            let (xm, mut ym, zs) = grid_maps(&t, &tracks, &cfg, &b, &b, &[]);
            ym.entry(Some(2)).or_default().insert(400, false);
            let g = init_edges(&t, &defaults, &cfg, &xm, &ym, &zs, &b, &b, &ApLocs::new());
            let x = g.xs.iter().position(|&c| c == 300).unwrap();
            let (y3, y4) = (g.ys.iter().position(|&c| c == 300).unwrap(), g.ys.iter().position(|&c| c == 400).unwrap());
            assert!(g.nodes[g.idx(x, y3, 0)].east && g.nodes[g.idx(x, y3, 0)].up);
            assert_eq!(g.nodes[g.idx(x, y4, 0)].east, !rwogo);
            assert_eq!(g.nodes[g.idx(x, y4, 0)].up, !rwogo);
            let at_ap = init_edges(&t, &defaults, &cfg, &xm, &ym, &zs, &b, &b, &ApLocs::from([(2, (300, 400))]));
            let n = &at_ap.nodes[at_ap.idx(x, y4, 0)];
            assert!(n.up && n.grid_cost_u);
        }
    }

    fn wb(i: i32) -> WorkerBoxes {
        let r = Rect { xl: i, yl: 0, xh: i + 1, yh: 1 };
        WorkerBoxes { start: (i, 0), route: r, ext: r, drc: r }
    }

    /// Rule: a checkerboard group larger than the batch size runs as several batches, cut in
    /// creation order; groups never share a batch.
    #[test]
    fn a_group_runs_in_batches_of_at_most_the_batch_size() {
        let groups = vec![(0..5).map(wb).collect::<Vec<_>>(), vec![wb(9)]];
        let starts: Vec<Vec<i32>> = worker_batches(groups, 2).iter().map(|b| b.iter().map(|w| w.start.0).collect()).collect();
        assert_eq!(starts, vec![vec![0, 1], vec![2, 3], vec![4], vec![9]]);
    }

    // Rule (`initNets_boundaryArea`): a boundary point's area counts the FIRST via or patch at the
    // wire's far end in the worker region query's order (route figs then ext figs per net,
    // bulk-loaded) — not in the net's storage order. overlapping_edges' trace: a via and a patch
    // at one far end, the reference takes the patch (39900, not 37550). Here: a 30-long wire
    // (4200), a patch 255 × 140 (35700) and a via 300 × 300 (half: 45000). Alone, the one-leaf
    // tree keeps the storage order (via first); with another net's 15 shapes on the layer the
    // pack returns the patch first.
    #[test]
    fn a_boundary_area_takes_the_first_via_or_patch_in_query_order() {
        use crate::dr::cost::DrFig;
        let (t, _, _, _, rb) = uni(false);
        let via = DrFig::Via { via: 0, origin: (500, -30), bi: (0, 0, 0), ei: (0, 0, 0), tapered: false, bottom_connected: false, top_connected: false, lonely: false };
        let patch = DrFig::Patch { layer: 4, origin: (500, -30), offset: Rect::new(0, -70, 255, 70) };
        let seg = DrFig::Seg { layer: 4, begin: (500, -30), end: (500, 0), width: 140, begin_ext: 70, end_ext: 70, bi: (0, 0, 0), ei: (0, 0, 0), tapered: false, begin_trunc: false, end_trunc: false };
        let fill = [(810, -485, -159), (1656, -438, 212), (1002, 225, 808), (-1542, -1828, -1609), (-1308, -1941, -1704), (-1292, -1923, -1476), (505, -393, 250), (1669, -889, -128), (-681, 143, 379), (1119, -1187, -792), (1847, 859, 1601), (-1662, -1918, -1742), (239, 1934, 2413), (-734, -691, -151), (-162, -409, 187)];
        let area = |filled: bool| {
            let pin = DrPin { term: None, id: 0, patterns: vec![DrAccessPattern { point: (500, 0), layer: 4, begin_area: 0, pin_cost: 0, ap: None }] };
            let net = |id, pins, ext| DrNet { id, net: id, pins, num_pins_in: 0, pin_box: rb, ext, route: Vec::new() };
            let mut nets = vec![net(0, vec![pin], vec![via.clone(), patch.clone(), seg.clone()])];
            if filled {
                nets.push(net(1, Vec::new(), fill.iter().map(|&(x, yl, yh)| DrFig::Patch { layer: 4, origin: (x, yl), offset: Rect::new(0, 0, 140, yh - yl) }).collect()));
            }
            init_nets_boundary_area(&t, &rb, &mut nets);
            nets[0].pins[0].patterns[0].begin_area
        };
        assert_eq!((area(false), area(true)), (4200 + 45000, 4200 + 35700));
    }

    /// The reference's NdrSafeDistTest (parserTest, b6cfa691), ported. Layers: m1 = 2, m2 = 4,
    /// m3 = 6 (routing), cuts between; one non-default rule. Rule (io `setNDRs`): a routing layer
    /// above TOP_ROUTING_LAYER never grows the worker margin; the top layer itself and the layers
    /// below the bottom routing layer do; a spacing below the default keeps the default.
    mod ndr_safe_dist {
        use super::*;
        use crate::dr::rules::NdrRule;

        const DEFAULT: i32 = 2000;

        fn tech() -> Tech {
            let routing = || Layer { kind: LayerKind::Routing, ..Default::default() };
            let cut = || Layer { kind: LayerKind::Cut, ..Default::default() };
            Tech { layers: vec![Layer::default(), cut(), routing(), cut(), routing(), cut(), routing()], ..Default::default() }
        }

        /// One rule with `(layer, spacing)` pairs; NDR spacings are held by routing index z.
        fn safe_dist(spacings: &[(usize, i32)], top: usize) -> i32 {
            let mut n = NdrRule { name: "ndr".into(), widths: vec![0; 3], spacings: vec![0; 3], vias: vec![Vec::new(); 3] };
            for &(l, s) in spacings {
                n.spacings[l / 2 - 1] = s;
            }
            mt_safe_dist(&tech(), &[&n], top)
        }

        #[test]
        fn ignore_spacing_above_top_routing_layer() {
            assert_eq!(safe_dist(&[(6, 5 * DEFAULT)], 4), DEFAULT);
        }

        #[test]
        fn use_spacing_on_top_routing_layer() {
            assert_eq!(safe_dist(&[(4, 2 * DEFAULT), (6, 5 * DEFAULT)], 4), 2 * DEFAULT);
        }

        #[test]
        fn use_spacing_below_bottom_routing_layer() {
            assert_eq!(safe_dist(&[(2, 3 * DEFAULT)], 4), 3 * DEFAULT);
        }

        #[test]
        fn use_spacing_when_top_routing_layer_is_raised() {
            assert_eq!(safe_dist(&[(6, 5 * DEFAULT)], 6), 5 * DEFAULT);
        }

        #[test]
        fn keep_default_for_small_spacing() {
            assert_eq!(safe_dist(&[(4, DEFAULT / 2)], 4), DEFAULT);
        }
    }
}
