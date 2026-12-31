// SPDX-License-Identifier: Apache-2.0
//! Detailed routing end to end on a design database, in the router's call sequence: the design
//! ([`init_design_io`]), the stop when no net has two terminals ([`has_routable_nets`], DRT-0040),
//! the access points ([`pa_main`]), the route guides ([`init_guide`]), the rule tables
//! ([`prep`]), track assignment ([`ta`]), the search-and-repair iterations ([`dr`]) and the
//! write-out ([`end_fr`]). Each stage is its own function; [`detailed_route`] only calls them.
//!
//! What a stage does not model is refused (`Err`), never approximated.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use vyges_opendb::Db;

use crate::dr::cost::{init_maze_cost, CostCtx, CostWorker, DrFig};
use crate::dr::db::TaDesign;
use crate::dr::design::{connectivity_check, DesignRoutes, WriteBack};
use crate::dr::drw::{access_point_locations, gcell_boundary_pins, grid_maps, init_edges, init_nets_init_dr, init_nets_search_repair, localize_ext, merge_boundary_pins, mt_safe_dist, worker_batches, worker_groups, DrAp, DrNet, DrNetInput, DrPin, DrTerm, GridConfig, WorkerBoxes, BATCH_SIZE};
use crate::dr::flow::{guide_tile_boxes, in_check_box, sources_in_id_order, start_iteration, strategy, tile_batches, worker_markers, written_back, ClipSize, Flow, FlowState, RipUp, MARKER_COST, ROUTE_SHAPE_COST};
use crate::dr::log::{Line, Sink};
use crate::dr::guides::{build_gcell_patterns, gen_guides, GCellGrid, GuideConfig, GuideNet, GuidePin};
use crate::dr::maze::{MazeCfg, MazeState};
use crate::dr::queue::{initial_marker_cost, recheck_markers, route_queue, Event, QueueCtx, Start};
use crate::dr::route::{abs_priority, init_queue, NetCtx};
use crate::dr::max_spacing::{fix_max_spacing, prepare_secondary_vias, BlockVia, MaxSpacingState, PaIn, PassIn};
use crate::dr::rules::{default_vias, rule_tables, EolTable, NdrRule, NdrTables, RuleConfig, RuleTables};
use crate::dr::ta::{track_assignment, Fixed, TaConfig, TaGuide, TaInput, TaState, TaTerm};
use crate::gc::{Marker, Owner};
use crate::pa::access::{AccessPoint, Config};
use crate::pa::flow::{pin_access_with, DesignInst, DesignPort, MasterClass, PinAccess};
use crate::polygon90::Rect;
use crate::rtree::PackedRTree;
use crate::tech::{read, LayerKind, Master, Tech, TrackPattern};

type Res<T> = Result<T, String>;
type P = (i32, i32);
/// A committed guide: net, begin, end.
type GuideSpan = (usize, P, P);
/// A net's committed guides (layer, begin, end) and gr pins (pin name, point).
type NetGuides = (Vec<(usize, P, P)>, Vec<(String, P)>);

/// The router's settings a caller may give; the rest are its defaults.
#[derive(Debug, Clone, Default)]
pub struct Options {
    /// The via-access layer (default: the second routing layer).
    pub via_access_layer: Option<usize>,
    /// ⛔ MEASUREMENT ONLY — route past the rule census, ignoring the families it would refuse.
    /// The correlation harness sets it to make layouts that break those rules, so the design-rule
    /// check can be scored against the reference's on them. The CLI never sets it: a user's run
    /// must refuse a rule it does not model, never route as if it were absent.
    pub unchecked_rules: bool,
    /// The last iteration to run (the reference's `-droute_end_iter`; default `END_ITERATION`).
    /// Routing stops after it with whatever markers stand.
    pub end_iteration: Option<usize>,
    /// ⛔ MEASUREMENT ONLY — log the max-spacing pass's steps in the correlation instrument's
    /// format (`VYC MAXSPC …`, lines of this engine's own). The CLI never sets it.
    pub max_spacing_trace: bool,
    /// Write the markers standing here (`detailed_route -output_drc`), rewritten after every
    /// iteration so a long run can be looked into while it runs.
    pub output_drc: Option<String>,
}

/// What routing did.
#[derive(Debug, Clone)]
pub struct Summary {
    /// Iterations run (the one that left no marker included).
    pub iterations: usize,
    /// Markers standing at the end (0 when routing is clean).
    pub markers: usize,
    /// Markers standing after each iteration (the reference's per-iteration `Number of violations`).
    pub markers_by_iteration: Vec<usize>,
    /// Each iteration's flow (`getFlowName`: optimization, guides tiles, stubborn tiles, skip).
    pub flow_by_iteration: Vec<&'static str>,
    /// Nets whose routing was written.
    pub nets_written: usize,
    /// Nets routed before routing began (an incremental run), and the nets any worker rerouted.
    pub routed_before: usize,
    /// Of those, the nets with a FIXED wire: kept as they were.
    pub nets_fixed: usize,
    pub rerouted: usize,
    /// Rules the technology carries that were SKIPPED with a warning, neither checked nor refused
    /// ([`crate::dr::db::skipped_rules`]).
    pub skipped_rules: Vec<crate::dr::db::SkippedRule>,
    /// LEF58 layer properties the database reader left unparsed, NOT checked (informational,
    /// [`crate::dr::db::lef58_not_checked`]).
    pub lef58_not_checked: Vec<crate::dr::db::UnparsedProperty>,
    /// Minimum-area and LEF58_AREA patches dropped for want of a worker net, over every worker
    /// and iteration. The reference drops them silently; the owner is looked up where the patch is,
    /// on its layer (OpenROAD #12310, which fixed issue #12191), so the count should be 0.
    pub area_patches_dropped_no_owner: usize,
    /// The run stopped before pin access because no net of the block has two or more terminals
    /// (the reference's DRT-0040): nothing was routed and the database is as it was read.
    pub no_routable_net: bool,
}

/// The one warning a run logs when [`Summary::area_patches_dropped_no_owner`] is not zero.
pub fn area_patches_dropped_warning(n: usize) -> String {
    format!("{n} minimum-area or LEF58_AREA patches were dropped for want of a worker net (no worker net of the patch's net meets it; see OpenROAD issue #12191); a minimum-area marker they would have fixed may remain, so sign-off DRC must cover minimum area.")
}

/// Route the design and write the routes into the database.
pub fn detailed_route(db: &mut Db, tech: &Tech, opts: &Options) -> Res<Summary> {
    detailed_route_logged(db, tech, opts, &mut |_| {})
}

/// [`detailed_route`], each stage writing its log lines to `log` as it runs.
pub fn detailed_route_logged(db: &mut Db, tech: &Tech, opts: &Options, log: Sink) -> Res<Summary> {
    // Stage lines (VYGES_STAGE_TIMES) carry the reference's function names.
    let s = crate::debug::stage("io::Parser::readDb");
    let r = init_design_io(db, tech, opts, log)?;
    drop(s);
    // TritonRoute::main stops here, between initDesign and pin access, when no net could be
    // routed: DRT-0040, nothing run and nothing written back.
    if !has_routable_nets(db) {
        log(Line::Warn(40, NO_ROUTABLE_NET.into()));
        return Ok(Summary::no_routable_net(r.skipped_rules, r.lef58_not_checked));
    }
    let s = crate::debug::stage("FlexPA::main");
    let d = pa_main(db, r, log)?;
    drop(s);
    let s = crate::debug::stage("GuideProcessor::process");
    let g = init_guide(db, &d, log)?;
    drop(s);
    let s = crate::debug::stage("prep");
    let p = prep(&d);
    drop(s);
    let s = crate::debug::stage("FlexTA::main");
    let t = ta(&d, &g, &p, log);
    drop(s);
    let end = opts.end_iteration.unwrap_or(crate::dr::flow::END_ITERATION);
    let s = crate::debug::stage("FlexDR::main");
    let (routes, markers_by_iteration, flow_by_iteration, area_patches_dropped_no_owner) = dr(&d, &g, &p, &t, end, opts, log)?;
    drop(s);
    if area_patches_dropped_no_owner > 0 {
        log(Line::OwnWarnCode("DRT-PATCH-DROPPED", area_patches_dropped_warning(area_patches_dropped_no_owner)));
    }
    let iterations = markers_by_iteration.len();
    let markers = routes.markers().count();
    // The writer's (`fillConnFigs`).
    log(Line::Info(180, "Post processing.".into()));
    let s = crate::debug::stage("io::Writer::updateDb");
    let nets_written = end_fr(db, &d, &g, &p, &routes)?;
    drop(s);
    let routed_before = d.initial.iter().filter(|r| r.is_some()).count();
    let nets_fixed = (0..d.initial.len()).filter(|&n| d.is_fixed(n)).count();
    Ok(Summary { iterations, markers, markers_by_iteration, flow_by_iteration, nets_written, routed_before, nets_fixed, rerouted: routes.rerouted.len(), skipped_rules: d.skipped_rules.clone(), lef58_not_checked: d.lef58_not_checked.clone(), area_patches_dropped_no_owner, no_routable_net: false })
}

/// The reference's DRT-0040 warning text (TritonRoute::main).
pub const NO_ROUTABLE_NET: &str = "Design does not have any routable net (with at least 2 terms)";

/// Whether any net of the block could be routed, as `TritonRoute::main` asks after `initDesign`:
/// a net (any net of the block, special nets included) with more than one instance terminal, more
/// than one port, or at least one of each.
pub fn has_routable_nets(db: &Db) -> bool {
    db.net_names().iter().any(|n| routable_terms(db.net_iterms(n).len(), db.net_bterms(n).len()))
}

/// The per-net test of [`has_routable_nets`] on its instance-terminal and port counts.
pub fn routable_terms(iterms: usize, bterms: usize) -> bool {
    iterms > 1 || bterms > 1 || (iterms > 0 && bterms > 0)
}

impl Summary {
    /// The run that stopped at DRT-0040: no iteration, nothing written, the tech load's lists kept.
    fn no_routable_net(skipped_rules: Vec<crate::dr::db::SkippedRule>, lef58_not_checked: Vec<crate::dr::db::UnparsedProperty>) -> Summary {
        Summary { iterations: 0, markers: 0, markers_by_iteration: Vec::new(), flow_by_iteration: Vec::new(), nets_written: 0, routed_before: 0, nets_fixed: 0, rerouted: 0, skipped_rules, lef58_not_checked, area_patches_dropped_no_owner: 0, no_routable_net: true }
    }
}

/// The design as the router reads it: technology, tracks, instances, ports, nets and their
/// non-default rules, the fixed shapes, and the access points.
pub struct DesignIn {
    pub tech: Tech,
    pub tracks: Vec<TrackPattern>,
    pub cfg: Config,
    pub masters: HashMap<String, Master>,
    pub insts: Vec<DesignInst>,
    pub ports: Vec<DesignPort>,
    pub pa: PinAccess,
    pub design: TaDesign,
    pub ndrs: Vec<NdrRule>,
    /// Nets on a non-default rule with auto-taper turned off.
    pub no_taper: HashSet<usize>,
    pub bottom_layer: usize,
    pub die: Rect,
    /// Per net, its routing read from the database when it has a wire (an incremental run).
    pub initial: Vec<Option<crate::dr::db::InitialRouting>>,
    /// Nets the global router gave antenna jumpers (`dbNet::hasJumpers`, read as `addNet` does):
    /// routing them costs ten times more off their guides.
    pub jumpers: HashSet<usize>,
    /// Database units per micron (the wire-length report's divisor).
    pub dbu: i64,
    /// The DRC markers the database already holds ([`crate::dr::db::set_markers`]).
    pub db_markers: Vec<Marker>,
    /// Rules skipped with a warning at tech load ([`crate::dr::db::skipped_rules`]).
    pub skipped_rules: Vec<crate::dr::db::SkippedRule>,
    /// LEF58 layer properties left unparsed, listed at tech load ([`crate::dr::db::lef58_not_checked`]).
    pub lef58_not_checked: Vec<crate::dr::db::UnparsedProperty>,
    /// The design's vias on layers the router holds, as the max-spacing pass reads them.
    pub block_vias: Vec<BlockVia>,
}

impl DesignIn {
    /// Whether the net came with a FIXED wire: it stays as it is.
    pub fn is_fixed(&self, net: usize) -> bool {
        self.initial[net].as_ref().is_some_and(|r| r.fixed)
    }
}

/// The block's bottom routing layer (its minimum routing level), else layer 2.
pub fn bottom_routing_layer(db: &Db, tech: &Tech) -> usize {
    let min_level = db.block_get_min_routing_layer();
    (0..tech.layers.len()).find(|&l| min_level > 0 && tech.layers[l].kind == LayerKind::Routing && db.layer_get_routing_level(&tech.layers[l].name) == min_level).unwrap_or(2)
}

/// `tech` with every routing layer's minimum-cut rules as io's postProcess leaves them, the
/// per-cut-class LEF58 rules converted against the default vias (`with_vias`: the technology with
/// the generated vias, `defaults` its default per layer; [`crate::tech::read::resolve_lef58_min_cuts`],
/// divergence D9). `Err`: a per-cut-class rule whose default via has no cut class, refused.
pub fn with_resolved_min_cuts(db: &Db, tech: &Tech, with_vias: &Tech, defaults: &[Option<usize>]) -> Res<Tech> {
    let mut t = with_vias.clone();
    crate::tech::read::resolve_lef58_min_cuts(db, &mut t, defaults).map_err(|e| format!("rule families not modelled: {e}"))?;
    let mut out = tech.clone();
    for (o, l) in out.layers.iter_mut().zip(&t.layers) {
        o.min_cuts = l.min_cuts.clone();
        o.mt_safe_dist = l.mt_safe_dist;
    }
    Ok(out)
}

/// The tech as pin access reads it on its own (the `pin_access` command): the default vias for
/// the block's routing layers, then [`with_resolved_min_cuts`].
pub fn pin_access_tech(db: &Db, tech: &Tech, top_routing_layer: usize) -> Res<Tech> {
    let mut t = tech.clone();
    let defaults = default_vias(&mut t, &RuleConfig { bottom_routing_layer: bottom_routing_layer(db, tech), top_routing_layer, enable_via_gen: true });
    with_resolved_min_cuts(db, tech, &t, &defaults)
}

/// The reader, then pin access.
pub fn init_design(db: &Db, tech: &Tech, opts: &Options, log: Sink) -> Res<DesignIn> {
    let r = init_design_io(db, tech, opts, log)?;
    pa_main(db, r, log)
}

/// The design as `initDesign` leaves it, before pin access.
pub struct DesignRead {
    tech: Tech,
    tracks: Vec<TrackPattern>,
    cfg: Config,
    bottom_layer: usize,
    masters: HashMap<String, Master>,
    insts: Vec<DesignInst>,
    ports: Vec<DesignPort>,
    design: TaDesign,
    shapes: Vec<crate::pa::verdict::TargetShape>,
    db_markers: Vec<Marker>,
    skipped_rules: Vec<crate::dr::db::SkippedRule>,
    lef58_not_checked: Vec<crate::dr::db::UnparsedProperty>,
    block_vias: Vec<BlockVia>,
}

/// `TritonRoute::initDesign`: the technology, the design and the shape region query, up to
/// (not including) pin access.
pub fn init_design_io(db: &Db, tech: &Tech, opts: &Options, log: Sink) -> Res<DesignRead> {
    let unmodelled = crate::dr::db::unmodelled_rules(db, tech);
    if !unmodelled.is_empty() && !opts.unchecked_rules {
        return Err(format!("rule families not modelled: {}", unmodelled.join("; ")));
    }
    // ⛔ Not the reference's: the rules it misreads that we skip, each warned about loudly.
    let skipped_rules = crate::dr::db::skipped_rules(db, tech);
    for r in &skipped_rules {
        log(Line::OwnWarn(r.warning()));
    }
    // Informational, ours too: what the database reader left unparsed is not checked either.
    let lef58_not_checked = crate::dr::db::lef58_not_checked(db);
    for u in &lef58_not_checked {
        log(Line::OwnInfo(u.notice()));
    }
    let tracks = read::tracks(db, tech).map_err(|e| e.to_string())?;
    let mut cfg = crate::pa::db::config(db, tech);
    let bottom_layer = bottom_routing_layer(db, tech);
    // The tech read generates the default vias (and warns), then the design read.
    let mut t = tech.clone();
    let defaults = default_vias(&mut t, &RuleConfig { bottom_routing_layer: bottom_layer, top_routing_layer: cfg.top_routing_layer, enable_via_gen: true });
    // postProcess `convertLef58MinCutConstraints`, once the default vias exist: the per-cut-class
    // minimum-cut rules (divergence D9), on everything from pin access on.
    let resolved = with_resolved_min_cuts(db, tech, &t, &defaults)?;
    let tech = &resolved;
    // setLayers' io warnings, layer by layer in the technology's order: on a routing layer the
    // LEF58 end-of-line rules it drops or skips (DRT-400 / 401 / 403, then 357 / 358 per rule),
    // then its skipped LEF58_SPACING … WRONGDIRECTION rules (LENGTH DRT-333, negative PRL
    // DRT-334), then its skipped LEF58_MINSTEP rules (MAXEDGES above 1, DRT-335), then its skipped
    // LEF58_AREA rules (DRT-311..316) (`setRoutingLayerProperties`), then its skipped
    // LEF58_MINIMUMCUT rules (DRT-317..319, later in `addRoutingLayer`); on a cut layer its skipped
    // LEF58 cut spacing rules (ADJACENTCUTS DRT-45 / 46 / 48 / 51 / 52,
    // unchecked LAYER rules DRT-353 / 354, in rule order), then its skipped LEF58_ENCLOSURE
    // rules, then its skipped LEF58_MAXSPACING rules (no CUTCLASS, DRT-350)
    // (`setCutLayerProperties` reads them in that order).
    let skipped: Vec<(u16, String)> = t.layers.iter()
        .flat_map(|l| match l.kind {
            LayerKind::Routing => crate::tech::read::lef58_eol_skip_warnings(db, &l.name).into_iter()
                .chain(crate::tech::read::lef58_wrong_dir_spacing_skip_warnings(db, &l.name))
                .chain(crate::tech::read::lef58_min_step_skip_warnings(db, &l.name))
                .chain(crate::tech::read::lef58_area_skip_warnings(db, &l.name))
                .chain(crate::tech::read::lef58_min_cut_skip_warnings(db, &l.name))
                .collect::<Vec<_>>(),
            LayerKind::Cut => crate::tech::read::lef58_cut_spacing_skip_warnings(db, &l.name, &l.cut_classes).into_iter()
                .chain((0..db.num_layer_get_tech_layer_cut_enclosure_rules(&l.name))
                    .filter_map(|k| crate::tech::read::cut_enclosure_skip(db, &l.name, k))
                    .map(|(id, what)| (id, format!("LEF58_ENCLOSURE {what}. Skipping for layer {}", l.name))))
                .chain(crate::tech::read::max_spacing_skips(db, &l.name))
                .collect::<Vec<_>>(),
            _ => Vec::new(),
        })
        .collect();
    // The block's vias join the technology's (`setVias`), skipping one on a layer the router
    // does not hold or on the masterslice.
    let held = |name: &str| t.layers.iter().any(|l| l.name == name && l.kind != LayerKind::Placeholder);
    let block_vias = crate::dr::db::block_vias(db, &t, &held);
    let stats = crate::dr::log::TechStats {
        dbu: db.tech_get_db_units_per_micron(),
        vias: t.via_defs.len() + block_vias.len(),
        masters: db.num_masters().unwrap_or(0),
        via_rule_generates: db.tech_get_via_generate_rules().len(),
    };
    crate::dr::log::reading(&t, tech.via_defs.len(), &skipped, stats).into_iter().for_each(&mut *log);
    let (masters, insts, ports) = crate::pa::db::read_design(db, tech, cfg.top_routing_layer)?;
    // The reader's last step: markers already in the database.
    let db_markers = crate::dr::db::set_markers(db, tech)?;
    if !db_markers.is_empty() {
        log(Line::Info(628, format!("Read {} marker(s) from the '{}' category in the database.", db_markers.len(), crate::dr::flow::DRC_MARKER_CATEGORY)));
    }
    {
        let nets = db.net_names();
        let snets = nets.iter().filter(|n| db.net_is_special(n)).count();
        let patterns: usize = t.layers.iter().map(|l| db.track_patterns(&l.name).map_or(0, |(x, y)| x.len() + y.len())).sum();
        crate::dr::log::design_stats(&crate::dr::log::DesignStats {
            name: db.block_get_name(),
            die: (db.block_get_die_area_x_min(), db.block_get_die_area_y_min(), db.block_get_die_area_x_max(), db.block_get_die_area_y_max()),
            track_patterns: patterns,
            components: db.num_insts(),
            terminals: db.num_bterms(),
            snets,
            nets: nets.len() - snets,
        }).into_iter().for_each(&mut *log);
    }
    if let Some(v) = opts.via_access_layer {
        cfg.via_access_layer = v;
    }
    // The reader's post-process: the default-via list, instance analysis, the shape region query.
    crate::dr::log::default_vias(&t, &defaults, bottom_layer).into_iter().for_each(&mut *log);
    log(Line::Info(162, "Library cell analysis.".into()));
    log(Line::Info(163, "Instance analysis.".into()));
    let uinsts: Vec<_> = insts.iter().map(|i| i.unique.clone()).collect();
    log(Line::Info(164, format!("Number of unique instances = {}.", crate::pa::unique::inst_analysis_count(tech, &tracks, &masters, &uinsts))));
    // The shape region query holds exactly the fixed shapes.
    let design = crate::dr::db::ta_design(db, tech, &masters, &insts, &ports)?;
    log(Line::Info(168, "Init region query.".into()));
    crate::dr::log::layers_complete(tech, 24, "").into_iter().for_each(&mut *log);
    let sizes: Vec<usize> = design.fixed.iter().map(Vec::len).collect();
    crate::dr::log::region_query_sizes(tech, 33, "shape", &sizes).into_iter().for_each(&mut *log);
    // Every design shape with its check owner: what a via trial of a pin on a non-default-rule
    // net without auto-taper is checked against.
    let shapes: Vec<crate::pa::verdict::TargetShape> = design.fixed.iter().zip(&design.owners).enumerate().flat_map(|(l, (v, o))| v.iter().zip(o).map(move |((r, _), o)| (o.clone(), l, *r))).collect();
    Ok(DesignRead { tech: tech.clone(), tracks, cfg, bottom_layer, masters, insts, ports, design, shapes, db_markers, skipped_rules, lef58_not_checked, block_vias })
}

/// `genAllAccessPoints`' and `prepPattern`'s counts over the unique classes' representatives
/// (class, terminal count): every class's terminals are pins — since OpenROAD #11772 no class is
/// skipped for its master type — and only a standard-cell class makes patterns.
pub fn pin_access_counts(reps: impl Iterator<Item = (MasterClass, usize)>) -> (usize, usize) {
    let (mut pins, mut patterns) = (0, 0);
    for (class, terms) in reps {
        pins += terms;
        patterns += usize::from(class == MasterClass::StdCell);
    }
    (pins, patterns)
}

/// `FlexPA::main` on the design read, then the reads the router needs after it (non-default
/// rules, the routing already in the database, auto-taper and jumpers); those log nothing.
pub fn pa_main(db: &Db, r: DesignRead, log: Sink) -> Res<DesignIn> {
    let DesignRead { tech, tracks, cfg, bottom_layer, masters, insts, ports, mut design, shapes, db_markers, skipped_rules, lef58_not_checked, block_vias } = r;
    let tech = &tech;
    log(Line::Info(165, "Start pin access.".into()));
    let pa = pin_access_with(tech, &tracks, &cfg, &masters, &insts, &ports, Some(&shapes)).map_err(|e| format!("pin access: {e:?}"))?;
    {
        let reps = pa.classes.iter().enumerate().map(|(c, cl)| (&insts[pa.reps[c]], &masters[&cl.key.master]));
        let (pins, patterns) = pin_access_counts(reps.map(|(rep, m)| (rep.class, m.terms.len())));
        crate::dr::log::pin_access(pins, patterns, pa.rows).into_iter().for_each(&mut *log);
    }
    let ndrs = read_ndrs(db, tech)?;
    assign_ndrs(db, &mut design, &ndrs)?;
    // A net routed already (a wire in the database) makes the first iterations incremental.
    let initial = crate::dr::db::initial_routing(db, tech, &design.nets)?;
    // Non-default-rule nets without auto-taper: their routes are never tapered at the pins.
    let no_taper: HashSet<usize> = design.nets.iter().enumerate().filter(|(_, n)| n.ndr.is_some() && !db.net_is_auto_taper_enabled(&n.name)).map(|(i, _)| i).collect();
    let die = Rect { xl: db.block_get_die_area_x_min(), yl: db.block_get_die_area_y_min(), xh: db.block_get_die_area_x_max(), yh: db.block_get_die_area_y_max() };
    let jumpers: HashSet<usize> = design.nets.iter().enumerate().filter(|(_, n)| db.net_has_jumpers(&n.name)).map(|(i, _)| i).collect();
    Ok(DesignIn { tech: tech.clone(), tracks, cfg, masters, insts, ports, pa, design, ndrs, no_taper, bottom_layer, die, initial, jumpers, dbu: i64::from(db.tech_get_db_units_per_micron()), db_markers, skipped_rules, lef58_not_checked, block_vias })
}

/// Each net's non-default rule, by the name the database gives it (`dbNet::getNonDefaultRule`),
/// from the rules [`read_ndrs`] read; a net without one keeps the default rule.
pub fn assign_ndrs(db: &Db, design: &mut TaDesign, ndrs: &[NdrRule]) -> Res<()> {
    for n in &mut design.nets {
        let r = db.net_get_non_default_rule(&n.name);
        if !r.is_empty() {
            n.ndr = Some(ndrs.iter().find(|x| x.name == r).cloned().ok_or_else(|| format!("net {}: rule {r} not read", n.name))?);
        }
    }
    Ok(())
}

/// The non-default rules, the technology's then the block's (a name already read is skipped):
/// per routing layer its width and spacing (0 without a layer rule), its use-vias at their
/// bottom layer. Refused: a hard-spacing rule, a wire extension, use-via generate rules.
pub fn read_ndrs(db: &Db, tech: &Tech) -> Res<Vec<NdrRule>> {
    let n_routing = tech.layers.iter().filter(|l| l.kind == LayerKind::Routing).count();
    let z_of = |l: usize| (l / 2).saturating_sub(1);
    let mut out: Vec<NdrRule> = Vec::new();
    for name in db.tech_get_non_default_rules().into_iter().chain(db.block_get_non_default_rules()) {
        if out.iter().any(|r| r.name == name) {
            continue;
        }
        let e = |e: vyges_opendb::Error| e.to_string();
        if db.ndr_get_hard_spacing(&name) {
            return Err(format!("non-default rule {name}: hard spacing not modelled"));
        }
        if !db.ndr_use_via_rules(&name).map_err(e)?.is_empty() {
            return Err(format!("non-default rule {name}: via generate rules not modelled"));
        }
        if db.ndr_layer_rule_wire_exts(&name).map_err(e)?.iter().any(|&w| w != 0) {
            return Err(format!("non-default rule {name}: wire extension not modelled"));
        }
        let mut rule = NdrRule { name: name.clone(), widths: vec![0; n_routing], spacings: vec![0; n_routing], vias: vec![Vec::new(); n_routing] };
        for (layer, w, s) in db.ndr_layer_rules(&name).map_err(e)? {
            let l = tech.layer_num(&layer).ok_or_else(|| format!("non-default rule {name}: layer {layer}"))?;
            let z = z_of(l);
            if z < n_routing {
                rule.widths[z] = w;
                rule.spacings[z] = s;
            }
        }
        for v in db.ndr_use_vias(&name).map_err(e)? {
            let k = tech.via_defs.iter().position(|d| d.name == v).ok_or_else(|| format!("non-default rule {name}: via {v}"))?;
            let z = z_of(tech.via_defs[k].layer1);
            if z < n_routing {
                rule.vias[z].push(k);
            }
        }
        out.push(rule);
    }
    Ok(out)
}

/// The route guides processed: per net its guides and gr pins, the gcell grid.
pub struct GuidesIn {
    pub grid: GCellGrid,
    /// Per net name: its guides as read (layer, rectangle), in the database's order.
    pub raw: HashMap<String, Vec<(usize, Rect)>>,
    /// Per net name: its committed guides (layer, begin, end) and gr pins (pin name, point).
    pub by_net: HashMap<String, NetGuides>,
}

/// Guides read from the database (the layer check), the gcell grid (the database's single
/// pattern per axis, else built from the guides), each net's guides generated.
pub fn init_guide(db: &Db, d: &DesignIn, log: Sink) -> Res<GuidesIn> {
    let tech = &d.tech;
    let top = d.cfg.top_routing_layer;
    let grid_db = db.gcell_grid_pattern_x(0).is_ok() && db.gcell_grid_pattern_x(1).is_err() && db.gcell_grid_pattern_y(0).is_ok() && db.gcell_grid_pattern_y(1).is_err();
    let level = |l: i64| db.layer_get_routing_level(&db.layer_name_by_number(l));
    let top_level = db.layer_get_routing_level(&tech.layers[top].name);
    let above_top = |net: &str| -> Res<bool> {
        for t in db.net_bterms(net) {
            let mut bottom = i32::MAX;
            for p in 0..db.num_bterm_get_b_pins(&t) {
                for (l, ..) in db.bpin_layer_boxes(&t, p).map_err(|e| e.to_string())? {
                    bottom = bottom.min(level(l));
                }
            }
            if bottom != i32::MAX && bottom > top_level {
                return Ok(true);
            }
        }
        Ok(false)
    };
    // readGuides: nets in database order, each guide checked against the routing range.
    let s = crate::debug::stage("GuideProcessor::readGuides");
    let mut raw: HashMap<String, Vec<(usize, Rect)>> = HashMap::new();
    let mut order: Vec<String> = Vec::new();
    for net in db.net_names() {
        let guides = db.net_guides(&net).map_err(|e| e.to_string())?;
        if guides.is_empty() {
            continue;
        }
        if db.net_is_special(&net) {
            return Err(format!("special net {net} has guides"));
        }
        for (layer, _, b, congested) in guides {
            if congested {
                return Err("input route guides are congested".into());
            }
            let l = tech.layer_num(&layer).ok_or_else(|| format!("guide layer {layer}"))?;
            if l > top {
                if above_top(&net)? {
                    continue;
                }
                return Err(format!("guide in net {net} on {layer}, above the top routing layer"));
            }
            let r = Rect { xl: b[0], yl: b[1], xh: b[2], yh: b[3] };
            if l < d.bottom_layer && grid_db {
                let (a, z) = ((r.xl + 1, r.yl + 1), (r.xh - 1, r.yh - 1));
                let one = db.gcell_x_idx(a.0).ok() == db.gcell_x_idx(z.0).ok() && db.gcell_y_idx(a.1).ok() == db.gcell_y_idx(z.1).ok();
                if !one {
                    return Err(format!("guide in net {net} on {layer}, below the bottom routing layer"));
                }
            }
            if !raw.contains_key(&net) {
                order.push(net.clone());
            }
            raw.entry(net.clone()).or_default().push((l, r));
        }
    }
    drop(s);
    let guide_count: usize = order.iter().map(|n| raw[n].len()).sum();
    crate::dr::log::guides_read(guide_count).into_iter().for_each(&mut *log);
    if !order.is_empty() {
        log(Line::Info(169, "Post process guides.".into()));
    }
    let grid = if grid_db {
        GCellGrid { x: db.gcell_grid_pattern_x(0).map_err(|e| e.to_string())?, y: db.gcell_grid_pattern_y(0).map_err(|e| e.to_string())?, die: d.die }
    } else {
        let all: Vec<(usize, Rect)> = order.iter().flat_map(|n| raw[n].iter().copied()).collect();
        build_gcell_patterns(tech, d.die, &all).ok_or("no gcell grid from the guides")?
    };
    crate::dr::log::gcell_grid(grid.x, grid.y).into_iter().for_each(&mut *log);
    // initOrigGuide: every guide read enters the region query, counted as it goes.
    crate::dr::log::orig_guides(guide_count).into_iter().for_each(&mut *log);
    crate::dr::log::layers_complete(tech, 28, "").into_iter().for_each(&mut *log);
    let gcfg = GuideConfig { bottom_routing_layer: d.bottom_layer, top_routing_layer: top, via_access_layer: d.cfg.via_access_layer, allow_pin_feedthrough: tech.allow_pin_feedthrough() };
    let inst_index: HashMap<&str, usize> = d.insts.iter().enumerate().map(|(i, x)| (x.name.as_str(), i)).collect();
    let port_index: HashMap<&str, usize> = d.ports.iter().enumerate().map(|(k, p)| (p.name.as_str(), k)).collect();
    let class_of = classes_of(d);
    let s = crate::debug::stage("GuideProcessor::genGuides");
    // Each net's pins, from the database in net order; then `genGuides` per net, in parallel as
    // the reference's `omp parallel for` over the nets (each reads only its own net's guides and
    // pins); the results taken in net order, the first failure in that order returned.
    let mut net_pins: Vec<Vec<GuidePin>> = Vec::with_capacity(order.len());
    for name in &order {
        let mut pins: Vec<GuidePin> = Vec::new();
        for it in db.net_iterms(name) {
            let (iname, tname) = it.rsplit_once('/').ok_or("inst/term")?;
            let i = *inst_index.get(iname).ok_or_else(|| format!("instance {iname}"))?;
            let c = class_of[i];
            let m = &d.masters[&d.insts[i].unique.master];
            let t = m.terms.iter().position(|x| x.name == tname).ok_or_else(|| format!("terminal {it}"))?;
            let rep = &d.insts[d.pa.reps[c]];
            let loc = d.insts[i].unique.location;
            let aps = d.pa.class_aps[c][t].iter().flatten().map(|a| ((a.point.0 - rep.unique.location.0 + loc.0, a.point.1 - rep.unique.location.1 + loc.1), a.layer)).collect();
            pins.push(GuidePin { name: it.clone(), is_port: false, id: i, shapes: Vec::new(), aps });
        }
        let mut covered = vec![false; pins.len()];
        for bt in db.net_bterms(name) {
            let k = port_index[bt.as_str()];
            let aps = d.pa.port_aps[k].iter().flatten().map(|a| (a.point, a.layer)).collect();
            covered.push(port_covered(db, &bt, &db.net_iterms(name))?);
            pins.push(GuidePin { name: format!("PIN/{bt}"), is_port: true, id: k, shapes: Vec::new(), aps });
        }
        net_pins.push(crate::dr::guides::guide_pins(pins, &covered));
    }
    let gen = |(name, pins): (&String, Vec<GuidePin>)| -> Option<NetGuides> {
        let net = GuideNet { tech, grid: &grid, cfg: &gcfg, pins };
        let (guides, gr) = gen_guides(&net, &raw[name], &mut None)?;
        let gs = guides.iter().map(|g| (g.layer, g.begin, g.end)).collect();
        let gps = gr.iter().map(|&(p, pt)| (net.pins[p].name.clone(), pt)).collect();
        Some((gs, gps))
    };
    let per_net: Vec<Option<NetGuides>> = {
        use rayon::prelude::*;
        if rayon::current_num_threads() > 1 {
            order.par_iter().zip(net_pins.into_par_iter()).map(gen).collect()
        } else {
            order.iter().zip(net_pins).map(gen).collect()
        }
    };
    let mut by_net: HashMap<String, NetGuides> = HashMap::with_capacity(order.len());
    for (name, r) in order.iter().zip(per_net) {
        let r = r.ok_or_else(|| format!("net {name}: guides do not connect its pins"))?;
        by_net.insert(name.clone(), r);
    }
    drop(s);
    // The guide region query: per layer, the committed guides.
    let mut sizes = vec![0; tech.layers.len()];
    for (gs, _) in by_net.values() {
        for &(l, ..) in gs {
            sizes[l] += 1;
        }
    }
    log(Line::Info(178, "Init guide query.".into()));
    crate::dr::log::layers_complete(tech, 35, " (guide)").into_iter().for_each(&mut *log);
    crate::dr::log::region_query_sizes(tech, 36, "guide", &sizes).into_iter().for_each(&mut *log);
    log(Line::Info(179, "Init gr pin query.".into()));
    log(Line::Info(245, "skipped writing guide updates to database.".into()));
    Ok(GuidesIn { grid, raw, by_net })
}

/// `findCoveringITerm(bterm) != nullptr` over the database: the port's ROUTING-layer boxes on
/// its placed pins, each inside a same-layer box of one of the net's instance terminals
/// (`inst/term`) on a placed instance ([`crate::pin_geometry::is_covered`]).
fn port_covered(db: &Db, bterm: &str, net_iterms: &[String]) -> Result<bool, String> {
    let e = |x: vyges_opendb::Error| x.to_string();
    let routing = |n: i64| n >= 0 && db.layer_get_type(&db.layer_name_by_number(n)).is_ok_and(|t| t == "ROUTING");
    let placed = |s: &str| matches!(s, "PLACED" | "FIRM" | "LOCKED" | "FIXED" | "COVER");
    let mut port = Vec::new();
    for p in 0..db.num_bterm_get_b_pins(bterm) {
        if !placed(&db.bpin_get_placement_status(bterm, p)) {
            continue;
        }
        for (n, x0, y0, x1, y1) in db.bpin_layer_boxes(bterm, p).map_err(e)? {
            if routing(n) {
                port.push((n, Rect::new(x0, y0, x1, y1)));
            }
        }
    }
    if port.is_empty() {
        return Ok(false);
    }
    let mut candidates = Vec::with_capacity(net_iterms.len());
    for it in net_iterms {
        let (inst, term) = it.rsplit_once('/').ok_or("inst/term")?;
        if !db.inst_is_placed(inst) {
            candidates.push((false, Vec::new()));
            continue;
        }
        let master = db.inst_get_master(inst);
        let xf = crate::tech::read::transform(db, inst);
        let mut shapes = Vec::new();
        for p in 0..db.num_mpins(&master, term) {
            for (n, x0, y0, x1, y1) in db.mpin_boxes(&master, term, p).map_err(e)? {
                shapes.push((n, xf.apply(Rect::new(x0, y0, x1, y1))));
            }
        }
        candidates.push((true, shapes));
    }
    Ok(crate::pin_geometry::is_covered(&port, &candidates))
}

/// Per instance, its unique class.
fn classes_of(d: &DesignIn) -> Vec<usize> {
    d.pa.class_of.clone()
}

/// The rule tables, on the technology with its default and generated vias.
pub struct Prep {
    pub tech: Tech,
    pub defaults: Vec<Option<usize>>,
    pub rules: RuleTables,
    /// How many of `tech`'s via defs are the layers' own; the max-spacing pass's generated
    /// secondaries follow them.
    pub layer_vias: usize,
}

pub fn prep(d: &DesignIn) -> Prep {
    let rcfg = RuleConfig { bottom_routing_layer: d.bottom_layer, top_routing_layer: d.cfg.top_routing_layer, enable_via_gen: true };
    let mut tech = d.tech.clone();
    let defaults = default_vias(&mut tech, &rcfg);
    crate::dr::rules::prep_cut_spc_tbl(&mut tech, &defaults);
    let rules = rule_tables(&tech, &defaults, &d.ndrs, &rcfg);
    let layer_vias = prepare_secondary_vias(&mut tech, &defaults, &d.block_vias);
    Prep { tech, defaults, rules, layer_vias }
}

/// Track assignment's result and the terminal tables detailed routing reads.
pub struct TaOut {
    pub guides: Vec<TaGuide>,
    pub gr_pins: Vec<(usize, (i32, i32))>,
    pub dr_terms: Vec<DrTerm>,
    pub macro_term: Vec<bool>,
    pub term_fixed: Vec<Fixed>,
}

/// A net's terminals by the names its gr pins would carry: its block pins (`PIN/<name>`, block
/// order), then its instance terminals (`<inst>/<term>`, instance then master order).
pub fn net_terminals(insts: &[DesignInst], masters: &HashMap<String, Master>, ports: &[DesignPort], net: &str) -> Vec<(String, Option<(i32, i32)>)> {
    let mut out: Vec<(String, Option<(i32, i32)>)> = ports.iter().filter(|p| p.owner == Owner::Net(net.to_string())).map(|p| (format!("PIN/{}", p.name), None)).collect();
    for inst in insts {
        let m = &masters[&inst.unique.master];
        for (t, n) in inst.nets.iter().enumerate() {
            if n.as_deref() == Some(net) {
                out.push((format!("{}/{}", inst.name, m.terms[t].name), None));
            }
        }
    }
    out
}

/// A net's terminals, each with its gr pin point when it has one (see [`net_terminals`]).
pub type NetTerms = Vec<(String, Option<(i32, i32)>)>;

/// [`net_terminals`] for every net at once, in one pass: each net's list in the same order (block
/// pins in block order, then instance terminals in instance then master order). The reference
/// reads a net's terminals off the net itself (`frNet` holds its terms); a scan of every instance
/// per net costs instances × unguided nets.
pub fn net_terminal_index<'d>(insts: &'d [DesignInst], masters: &HashMap<String, Master>, ports: &'d [DesignPort]) -> HashMap<&'d str, NetTerms> {
    let mut out: HashMap<&str, NetTerms> = HashMap::new();
    for p in ports {
        if let Owner::Net(n) = &p.owner {
            out.entry(n.as_str()).or_default().push((format!("PIN/{}", p.name), None));
        }
    }
    for inst in insts {
        let m = &masters[&inst.unique.master];
        for (t, n) in inst.nets.iter().enumerate() {
            if let Some(n) = n {
                out.entry(n.as_str()).or_default().push((format!("{}/{}", inst.name, m.terms[t].name), None));
            }
        }
    }
    out
}

/// `frPin::hasPinAccess`: the pin carries a pin-access entry — one per unique class of its master,
/// made for every pin of every terminal whether or not access points are found for it. So a pin
/// with NO access point still has pin access, and still advances the worker's and track
/// assignment's chosen-point counter. (Witnessed by upstream's pa_above_top_layer: an output pin
/// whose only shape is on a cut layer ends with no access point, and the pins after it keep their
/// chosen points.)
pub fn pin_has_pin_access(class_aps: &[Vec<Vec<Vec<AccessPoint>>>], same_master: &[usize], t: usize, pi: usize) -> bool {
    same_master.iter().any(|&c| class_aps[c].get(t).and_then(|x| x.get(pi)).is_some())
}

/// An instance terminal's pins as a worker reads them: per pin, whether it has pin access at
/// all, its access points (its class's, shifted from the class representative to the instance),
/// and the index of the instance's preferred point among them.
pub fn inst_dr_pins(pa: &PinAccess, insts: &[DesignInst], masters: &HashMap<String, Master>, i: usize, t: usize) -> Vec<(bool, Vec<DrAp>, Option<usize>)> {
    let m = &masters[&insts[i].unique.master];
    let prefs = pa.pref_access_points(insts, masters, i, t);
    let same_master: Vec<usize> = (0..pa.classes.len()).filter(|&c| pa.classes[c].key.master == insts[i].unique.master).collect();
    let loc = insts[i].unique.location;
    let c = pa.class_of[i];
    let rep = &insts[pa.reps[c]];
    let shift = (loc.0 - rep.unique.location.0, loc.1 - rep.unique.location.1);
    let mut out = Vec::new();
    for pi in 0..m.terms[t].pins.len() {
        let has = pin_has_pin_access(&pa.class_aps, &same_master, t, pi);
        let pref = prefs.get(pi).copied().flatten().map(|(q, l)| ((q.0 + loc.0, q.1 + loc.1), l));
        let aps: Vec<DrAp> = pa.class_aps[c].get(t).and_then(|x| x.get(pi)).map_or(Vec::new(), |v| v.iter().map(|a| DrAp { point: (a.point.0 + shift.0, a.point.1 + shift.1), layer: a.layer, access: a.db_access_bits(), vias: a.vias.clone() }).collect());
        let pref_idx = pref.and_then(|(q, l)| aps.iter().position(|a| a.point == q && a.layer == l));
        out.push((has, aps, pref_idx));
    }
    out
}

pub fn ta(d: &DesignIn, g: &GuidesIn, p: &Prep, log: Sink) -> TaOut {
    let (masters, insts, ports, pa, design) = (&d.masters, &d.insts, &d.ports, &d.pa, &d.design);
    let inst_index: HashMap<&str, usize> = insts.iter().enumerate().map(|(i, x)| (x.name.as_str(), i)).collect();
    let port_index: HashMap<&str, usize> = ports.iter().enumerate().map(|(k, p)| (p.name.as_str(), k)).collect();
    let mut term_base = vec![0usize; insts.len() + 1];
    for (i, x) in insts.iter().enumerate() {
        term_base[i + 1] = term_base[i] + masters[&x.unique.master].terms.len();
    }
    let mut ta_terms: Vec<TaTerm> = Vec::new();
    let mut dr_terms: Vec<DrTerm> = Vec::new();
    let mut macro_term: Vec<bool> = Vec::new();
    let mut term_fixed: Vec<Fixed> = Vec::new();
    let mut term_of: HashMap<String, usize> = HashMap::new();
    let mut guides = Vec::new();
    // Built on the first net without guides, and only then.
    let mut unguided_terms: Option<HashMap<&str, NetTerms>> = None;
    let mut gr_pins = Vec::new();
    let ap_of = |a: &AccessPoint, shift: (i32, i32)| DrAp { point: (a.point.0 + shift.0, a.point.1 + shift.1), layer: a.layer, access: a.db_access_bits(), vias: a.vias.clone() };
    for (ni, net) in design.nets.iter().enumerate() {
        let named: Vec<(String, Option<(i32, i32)>)> = match g.by_net.get(&net.name) {
            Some((gs, gps)) => {
                for &(layer, b, e) in gs {
                    guides.push(TaGuide { net: ni, layer, begin: b, end: e, route: None });
                }
                gps.iter().map(|(n, pt)| (n.clone(), Some(*pt))).collect()
            }
            // A net with no guides (routed before routing began) has no gr pin, but its
            // terminals are in the reference's region query all the same: the worker finds them
            // at its route ends (initNets_searchRepair_pin2epMap, initNets_segmentTerms).
            None => unguided_terms.get_or_insert_with(|| net_terminal_index(insts, masters, ports)).get(net.name.as_str()).cloned().unwrap_or_default(),
        };
        for (name, pt) in &named {
            let t = *term_of.entry(name.clone()).or_insert_with(|| {
                if let Some(pn) = name.strip_prefix("PIN/") {
                    let k = port_index[pn];
                    let net = match &ports[k].owner {
                        Owner::Net(n) => design.net_index.get(n).copied(),
                        _ => None,
                    };
                    ta_terms.push(TaTerm::Port { net, pins: pa.port_aps[k].iter().map(|aps| (!aps.is_empty(), aps.iter().map(|a| (a.point, a.layer)).collect())).collect() });
                    let bbox = ports[k].pins.iter().flatten().map(|&(_, r)| r).reduce(|a, r| Rect::new(a.xl.min(r.xl), a.yl.min(r.yl), a.xh.max(r.xh), a.yh.max(r.yh))).expect("a pin box");
                    macro_term.push(false);
                    term_fixed.push(Fixed::BTerm { net, port: k });
                    dr_terms.push(DrTerm { name: name.clone(), is_port: true, order: k, net, bbox, pins: pa.port_aps[k].iter().map(|aps| (!aps.is_empty(), aps.iter().map(|a| ap_of(a, (0, 0))).collect(), None)).collect() });
                } else {
                    let (iname, tname) = name.rsplit_once('/').expect("inst/term");
                    let i = inst_index[iname];
                    let m = &masters[&insts[i].unique.master];
                    let t = m.terms.iter().position(|x| x.name == tname).expect("term");
                    let prefs = pa.pref_access_points(insts, masters, i, t);
                    let same_master: Vec<usize> = (0..pa.classes.len()).filter(|&c| pa.classes[c].key.master == insts[i].unique.master).collect();
                    let c0 = same_master[0];
                    let rep0 = &insts[pa.reps[c0]];
                    let loc = insts[i].unique.location;
                    let mut ta_pins = Vec::new();
                    for pi in 0..m.terms[t].pins.len() {
                        let has = pin_has_pin_access(&pa.class_aps, &same_master, t, pi);
                        let first = pa.class_aps[c0].get(t).and_then(|x| x.get(pi)).and_then(|a| a.first()).map(|a| ((a.point.0 - rep0.unique.location.0 + loc.0, a.point.1 - rep0.unique.location.1 + loc.1), a.layer));
                        let pref = prefs.get(pi).copied().flatten().map(|(q, l)| ((q.0 + loc.0, q.1 + loc.1), l));
                        ta_pins.push((has, pref, first));
                    }
                    let dr_pins = inst_dr_pins(pa, insts, masters, i, t);
                    let net = insts[i].nets[t].as_ref().and_then(|n| design.net_index.get(n)).copied();
                    ta_terms.push(TaTerm::Inst { net, pins: ta_pins });
                    let xf = &insts[i].transform;
                    let bbox = m.terms[t].pins.iter().flat_map(|p| p.shapes.iter()).map(|&(_, r)| xf.apply(r)).reduce(|a, r| Rect::new(a.xl.min(r.xl), a.yl.min(r.yl), a.xh.max(r.xh), a.yh.max(r.yh))).expect("a pin box");
                    dr_terms.push(DrTerm { name: name.clone(), is_port: false, order: term_base[i] + t, net, bbox, pins: dr_pins });
                    macro_term.push(matches!(insts[i].class, MasterClass::Macro));
                    term_fixed.push(Fixed::InstTerm { net, inst: i, term: t });
                }
                ta_terms.len() - 1
            });
            if let Some(pt) = pt {
                gr_pins.push((t, *pt));
            }
        }
    }
    let input = TaInput {
        tech: &p.tech,
        defaults: &p.defaults,
        eol: &p.rules.eol,
        tables: &p.rules.layers,
        grid: &g.grid,
        die: d.die,
        tracks: &d.tracks,
        nets: &design.nets,
        fixed: &design.fixed,
        terms: &ta_terms,
        gr_pins: &gr_pins,
        cfg: TaConfig { bottom_routing_layer: d.bottom_layer, top_routing_layer: d.cfg.top_routing_layer, use_min_spacing_obs: !p.tech.obs_own_width, ..TaConfig::default() },
    };
    let mut st = TaState::new(input, guides);
    log(Line::Info(181, "Start track assignment.".into()));
    let counts = track_assignment(&mut st, &mut None);
    for (iter, [a, b]) in counts.passes.iter().enumerate() {
        log(crate::dr::log::ta_pass(iter, counts.h_first, *a, *b));
    }
    log(Line::Info(182, "Complete track assignment.".into()));
    TaOut { guides: st.guides, gr_pins, dr_terms, macro_term, term_fixed }
}

/// What every worker reads of the design (built once).
struct DrCtx<'a> {
    d: &'a DesignIn,
    g: &'a GuidesIn,
    p: &'a Prep,
    t: &'a TaOut,
    guide_trees: Vec<PackedRTree<GuideSpan>>,
    gr_tree: PackedRTree<usize>,
    bpins: Vec<Vec<crate::dr::drw::BoundaryPins>>,
    min_area: Vec<i64>,
    through: Vec<[bool; 4]>,
    /// Pin access as the workers read it (the first run's, or the max-spacing pass's re-run's).
    pv: PaView,
    fixed_trees: Vec<PackedRTree<Fixed>>,
    index_trees: Vec<PackedRTree<usize>>,
    inst_index: HashMap<&'a str, usize>,
    term_base: Vec<usize>,
    /// Area patches dropped for want of a worker net, summed over the workers (any thread).
    area_patches_dropped: std::sync::atomic::AtomicUsize,
    /// The workers' DRT-356 warnings (a terminal left out), logged after each batch.
    skipped: std::sync::Mutex<Vec<String>>,
}

impl DrCtx<'_> {
    /// The workers' warnings so far, logged and cleared.
    fn log_skipped(&self, log: Sink) {
        for w in std::mem::take(&mut *self.skipped.lock().expect("no worker panics holding the warning list")) {
            log(Line::Warn(356, w));
        }
    }
}

/// The main loop: the strategy's rows in order until no marker stands, each row one
/// search-and-repair iteration and the connectivity check after it, none past `end_iteration`.
/// `FlexDR::main`'s count of nets with guides but no routing (OpenROAD #12136): the routed nets
/// (special nets are not among them) without an initial routing whose guides are not empty.
fn unrouted_nets(d: &DesignIn, g: &GuidesIn) -> usize {
    count_unrouted(d.design.nets.iter().zip(&d.initial).map(|(n, init)| (init.is_some(), g.by_net.get(&n.name).is_some_and(|(guides, _)| !guides.is_empty()))))
}

/// Per net (has an initial routing, has guides): those with guides and no routing.
pub fn count_unrouted(nets: impl Iterator<Item = (bool, bool)>) -> usize {
    nets.filter(|&(routed, guided)| !routed && guided).count()
}

/// The routes, the markers standing after each iteration run, and each iteration's flow.
pub fn dr(d: &DesignIn, g: &GuidesIn, p: &Prep, t: &TaOut, end_iteration: usize, opts: &Options, log: Sink) -> Res<(DesignRoutes, Vec<usize>, Vec<&'static str>, usize)> {
    log(Line::Info(187, "Start routing data preparation.".into()));
    let s = crate::debug::stage("FlexDR::init");
    let mut cx = dr_init(d, g, p, t);
    drop(s);
    let mut pa_reruns_seen = 0;
    log(Line::Info(194, "Start detail routing.".into()));
    let incremental = d.initial.iter().any(Option::is_some);
    let has_fixed = (0..d.initial.len()).any(|n| d.is_fixed(n));
    let mut routes = DesignRoutes::with_initial(&p.tech, crate::dr::db::initial_shapes(&p.tech, &d.design.nets, &d.insts, &d.masters, &d.ports, &d.initial)?);
    let mut flow = FlowState::default();
    let mut clip = ClipSize::default();
    let mut increase_clip = false;
    let mut markers_by_iteration = Vec::new();
    let mut flow_by_iteration = Vec::new();
    // What the LEF58_MAXSPACING pass keeps between its calls (its secondary via lists grow).
    let mut max_spacing = MaxSpacingState { trace: opts.max_spacing_trace, ..Default::default() };
    // Markers read from the database stand as the design's (and in its region query) from the
    // start, and make the run resume past the first, rip-up-everything rows.
    for m in &d.db_markers {
        routes.add_marker(m.clone());
    }
    let unrouted = if d.db_markers.is_empty() { 0 } else { unrouted_nets(d, g) };
    let start = start_iteration(d.db_markers.len(), unrouted, end_iteration);
    if let Some((id, line)) = crate::dr::flow::resume_line(d.db_markers.len(), unrouted, start) {
        log(Line::Info(id, line));
    }
    // The strategy rows are indexed by the iteration, so a resumed run takes its own rows.
    for (iter, row) in strategy(ROUTE_SHAPE_COST, MARKER_COST).into_iter().enumerate().skip(start) {
        if iter > end_iteration {
            break;
        }
        let mut args = row;
        // `increaseClipsize_`: set by a congested worker of the last OPTIMIZATION iteration (the only
        // flow that resets and sets it), read at the start of every row that does not rip up all.
        args.size = clip.size(&row, increase_clip);
        args.ripup = crate::dr::flow::effective_ripup(args.ripup, incremental, has_fixed, iter);
        let s = crate::debug::stage(&format!("FlexDR::searchRepair/{iter}"));
        search_repair(&cx, &mut routes, &mut flow, iter, &args, &mut increase_clip, &mut max_spacing, &mut *log)?;
        drop(s);
        // The pass re-ran pin access: every later worker reads it (`updateDirtyPAData` writes it
        // into the database).
        if max_spacing.pa_reruns != pa_reruns_seen {
            pa_reruns_seen = max_spacing.pa_reruns;
            if let Some(pa) = &max_spacing.pa {
                cx.pv = pa_view(d, t, pa, true);
            }
        }
        flow_by_iteration.push(flow.current.name());
        let standing = routes.markers().count();
        markers_by_iteration.push(standing);
        crate::dr::log::iteration(iter, flow.current.name(), standing).into_iter().for_each(&mut *log);
        // reportIterationViolations' table, then `end()`'s report on the routes as they stand.
        if flow.current.name() != "skip" {
            crate::dr::log::violation_table(&p.tech, routes.markers().map(|m| (m.rule, m.layer))).into_iter().for_each(&mut *log);
            crate::dr::log::route_stats(&p.tech, d.dbu, routes.shapes.iter().flatten().map(|s| &s.fig)).into_iter().for_each(&mut *log);
        }
        if let Some(f) = &opts.output_drc {
            std::fs::write(f, crate::dr::log::drc_report(&p.tech, d.dbu, routes.markers())).map_err(|e| format!("{f}: {e}"))?;
        }
        if standing == 0 {
            break;
        }
    }
    // `end(true)` writes the DRC report first, or warns that none was asked for.
    if opts.output_drc.is_none() {
        log(Line::Warn(290, "Warning: no DRC report specified, skipped writing DRC report".into()));
    }
    log(Line::Info(198, "Complete detail routing.".into()));
    crate::dr::log::route_stats(&p.tech, d.dbu, routes.shapes.iter().flatten().map(|s| &s.fig)).into_iter().for_each(&mut *log);
    Ok((routes, markers_by_iteration, flow_by_iteration, cx.area_patches_dropped.load(std::sync::atomic::Ordering::Relaxed)))
}

/// What the workers read of pin access: the access points themselves, every connected terminal's
/// points (point, layer, net), and the terminals' pins. `refresh`: `pa` is not the first run's
/// (the max-spacing pass re-ran it; `TritonRoute::updateDirtyPAData` writes the instances' new
/// access into the database the workers read), so each instance terminal's pins are rebuilt.
struct PaView {
    pa: PinAccess,
    term_aps: HashSet<((i32, i32), usize, usize)>,
    dr_terms: Vec<DrTerm>,
}

fn pa_view(d: &DesignIn, t: &TaOut, pa: &PinAccess, refresh: bool) -> PaView {
    let mut term_aps = HashSet::new();
    for (i, inst) in d.insts.iter().enumerate() {
        let c = pa.class_of[i];
        if c == usize::MAX {
            continue;
        }
        let rep = &d.insts[pa.reps[c]];
        let shift = (inst.unique.location.0 - rep.unique.location.0, inst.unique.location.1 - rep.unique.location.1);
        for (k, net) in inst.nets.iter().enumerate() {
            let Some(n) = net.as_ref().and_then(|n| d.design.net_index.get(n)).copied() else { continue };
            for aps in pa.class_aps[c].get(k).into_iter().flatten() {
                for a in aps {
                    term_aps.insert(((a.point.0 + shift.0, a.point.1 + shift.1), a.layer, n));
                }
            }
        }
    }
    for (k, port) in d.ports.iter().enumerate() {
        let Owner::Net(name) = &port.owner else { continue };
        let Some(&n) = d.design.net_index.get(name) else { continue };
        for a in pa.port_aps[k].iter().flatten() {
            term_aps.insert((a.point, a.layer, n));
        }
    }
    let mut dr_terms = t.dr_terms.clone();
    if refresh {
        for (k, term) in dr_terms.iter_mut().enumerate() {
            if let Fixed::InstTerm { inst, term: tt, .. } = t.term_fixed[k] {
                term.pins = inst_dr_pins(pa, &d.insts, &d.masters, inst, tt);
            }
        }
    }
    PaView { pa: pa.clone(), term_aps, dr_terms }
}

/// Routing's set-up: what the workers share.
fn dr_init<'a>(d: &'a DesignIn, g: &'a GuidesIn, p: &'a Prep, t: &'a TaOut) -> DrCtx<'a> {
    let wires: Vec<(usize, usize, P, P)> = t.guides.iter().filter_map(|x| x.route.map(|(b, e)| (x.net, x.layer, b, e))).collect();
    let bpins = gcell_boundary_pins(&g.grid, &wires);
    let mut per_layer: Vec<Vec<(Rect, GuideSpan)>> = vec![Vec::new(); p.tech.layers.len()];
    for x in &t.guides {
        let b = Rect { xl: x.begin.0.min(x.end.0), yl: x.begin.1.min(x.end.1), xh: x.begin.0.max(x.end.0), yh: x.begin.1.max(x.end.1) };
        per_layer[x.layer].push((b, (x.net, x.begin, x.end)));
    }
    let guide_trees = per_layer.into_iter().map(PackedRTree::new).collect();
    let gr_tree = PackedRTree::new(t.gr_pins.iter().map(|&(k, pt)| (Rect { xl: pt.0, yl: pt.1, xh: pt.0, yh: pt.1 }, k)).collect());
    let min_area = p.tech.layers.iter().map(|l| l.min_area).collect();
    let through = p.rules.layers.iter().map(|l| l.through).collect();
    let pv = pa_view(d, t, &d.pa, false);
    let fixed_trees = d.design.fixed.iter().map(|v| PackedRTree::new(v.clone())).collect();
    let index_trees = d.design.fixed.iter().map(|v| PackedRTree::new(v.iter().enumerate().map(|(k, (b, _))| (*b, k)).collect())).collect();
    let inst_index = d.insts.iter().enumerate().map(|(i, x)| (x.name.as_str(), i)).collect();
    let mut term_base = vec![0usize; d.insts.len() + 1];
    for (i, x) in d.insts.iter().enumerate() {
        term_base[i + 1] = term_base[i] + d.masters[&x.unique.master].terms.len();
    }
    DrCtx { d, g, p, t, guide_trees, gr_tree, bpins, min_area, through, pv, fixed_trees, index_trees, inst_index, term_base, area_patches_dropped: Default::default(), skipped: Default::default() }
}

impl DrCtx<'_> {
    /// A terminal's shapes (layer, rectangle), design coordinates.
    fn term_shapes(&self, f: &Fixed) -> Vec<(usize, Rect)> {
        match *f {
            Fixed::InstTerm { inst, term, .. } => {
                let m = &self.d.masters[&self.d.insts[inst].unique.master];
                m.terms[term].pins.iter().flat_map(|p| p.shapes.iter()).map(|&(l, r)| (l, self.d.insts[inst].transform.apply(r))).collect()
            }
            Fixed::BTerm { port, .. } => self.d.ports[port].pins.iter().flatten().copied().collect(),
            _ => Vec::new(),
        }
    }
}

/// One search-and-repair iteration: the flow for this iteration, its workers in batches, each batch
/// routed then written back worker by worker; the connectivity check after.
#[allow(clippy::too_many_arguments)]
fn search_repair(cx: &DrCtx<'_>, routes: &mut DesignRoutes, flow_state: &mut FlowState, iter: usize, args: &crate::dr::flow::IterArgs, increase_clip: &mut bool, max_spacing: &mut MaxSpacingState, log: Sink) -> Res<()> {
    let fixing_max_spacing = flow_state.fixing_max_spacing;
    let flow = flow_state.next(routes.markers().count(), args, fixing_max_spacing);
    if matches!(args.ripup, RipUp::Drc | RipUp::NearDrc) && routes.markers().next().is_none() {
        return Ok(());
    }
    // Every rip-up mode is modelled: ALL and INCR start from nets, DRC from markers, NEARDRC from
    // the nets near them.
    let ripup_all = matches!(args.ripup, RipUp::All | RipUp::Incr);
    let tech = &cx.p.tech;
    let mt = mt_safe_dist(tech, &cx.d.ndrs.iter().collect::<Vec<_>>(), cx.d.cfg.top_routing_layer);
    let batches: Vec<Vec<WorkerBoxes>> = match flow {
        Flow::Optimization => worker_batches(worker_groups(&cx.g.grid, args.size, args.offset, mt, 500), BATCH_SIZE),
        Flow::Guides => {
            let net_of: HashMap<&str, usize> = cx.d.design.nets.iter().enumerate().map(|(i, n)| (n.name.as_str(), i)).collect();
            let markers: Vec<Marker> = routes
                .markers()
                .cloned()
                .map(|mut m| {
                    sources_in_id_order(&mut m.owners, &|n| net_of.get(n).copied());
                    m
                })
                .collect();
            let guides = |o: &Owner| -> Option<Vec<Rect>> {
                match o {
                    Owner::Net(n) => Some(cx.g.raw.get(n).map_or(Vec::new(), |v| v.iter().map(|&(_, r)| r).collect())),
                    _ => None,
                }
            };
            let guided = |o: &Owner| -> Option<usize> {
                match o {
                    Owner::Net(n) if cx.g.raw.get(n).is_some_and(|v| !v.is_empty()) => net_of.get(n.as_str()).copied(),
                    _ => None,
                }
            };
            let boxes = guide_tile_boxes(&markers, &guides, &|m| crate::dr::design::off_guide_boxes(routes, tech, &cx.g.grid, m, &guided));
            let bloat = |r: &Rect, k: i32| Rect { xl: r.xl - k, yl: r.yl - k, xh: r.xh + k, yh: r.yh + k };
            tile_batches(&boxes, mt).into_iter().map(|b| b.into_iter().map(|i| WorkerBoxes { start: (0, 0), route: boxes[i], ext: bloat(&boxes[i], mt), drc: bloat(&boxes[i], 500) }).collect()).collect()
        }
        Flow::Stubborn => {
            let done = stubborn_tiles_flow(cx, routes, flow_state, iter, args, ripup_all, mt);
            cx.log_skipped(&mut *log);
            done?;
            return check_then_fix_max_spacing(cx, routes, flow_state, max_spacing, log);
        }
        // `case SKIP: return;` — before the connectivity check and the max-spacing pass.
        Flow::Skip => return check(cx, routes),
    };
    let mut changed = false;
    // optimizationFlow clears the flag before its workers; endWorkersBatch sets it for any
    // congested worker. The tile flows touch neither.
    if flow == Flow::Optimization {
        *increase_clip = false;
    }
    for (b, group) in batches.into_iter().enumerate() {
        let jobs: Vec<(WorkerBoxes, crate::dr::flow::IterArgs)> = group.into_iter().map(|w| (w, *args)).collect();
        let s = crate::debug::stage(&format!("FlexDR::processWorkersBatch/{iter}/{b}"));
        let results = route_batch(cx, routes, iter, ripup_all, &jobs);
        drop(s);
        let s = crate::debug::stage(&format!("FlexDR::endWorkersBatch/{iter}/{b}"));
        cx.log_skipped(&mut *log);
        let results = results?;
        if flow == Flow::Optimization && results.iter().any(|r| r.4) {
            *increase_clip = true;
        }
        // The batch written back, worker by worker.
        for (w, routed, markers, wm, _) in &results {
            let best = in_check_box(markers, &w.drc).len();
            let wb = written_back(iter, args.ripup, wm, best);
            vygw_worker(cx, iter, w, routed, wm.init_num, wb, &in_check_box(markers, &w.drc));
            if !wb {
                continue;
            }
            changed |= best != wm.init_num;
            end_worker(cx, routes, w, routed, markers, iter);
        }
        drop(s);
        if crate::debug::on(crate::debug::Group::WorkerRecord) {
            vygw_line(&format!("VYGW|b|{iter}|{}", routes.markers().count()));
        }
    }
    if flow == Flow::Guides {
        flow_state.last_effective = changed;
    }
    check_then_fix_max_spacing(cx, routes, flow_state, max_spacing, log)
}

// Debug group `drt:vy_worker_record` (old name VYGW_OUT), write-only (outputs identical with it on and off): one record per
// worker at its batch's write-back, in batch order, and the design's marker count after each batch:
//   VYGW|w|<iter>|<route box xl,yl,xh,yh>|<routed nets>|<starting markers>|<best markers>|<written>|<name@layer=n;...>
//   VYGW|b|<iter>|<design markers>
// The reference side writes the same record from its batch write-back (internal worker-record
// instrument), so the first worker whose result differs can be found on a large design.
fn vygw_line(l: &str) {
    use std::io::Write;
    static OUT: std::sync::OnceLock<Option<std::sync::Mutex<std::fs::File>>> = std::sync::OnceLock::new();
    if !crate::debug::on(crate::debug::Group::WorkerRecord) {
        return;
    }
    let o = OUT.get_or_init(|| crate::debug::worker_record_path().map(|f| std::sync::Mutex::new(std::fs::OpenOptions::new().create(true).append(true).open(f).expect("worker record file"))));
    match o {
        Some(m) => writeln!(m.lock().expect("vygw"), "{l}").expect("vygw write"),
        None => eprintln!("{l}"),
    }
}

fn vygw_worker(cx: &DrCtx<'_>, iter: usize, w: &WorkerBoxes, routed: &[(usize, Vec<DrFig>)], init: usize, written: bool, best: &[Marker]) {
    let nets = routed.len();
    if !crate::debug::on(crate::debug::Group::WorkerRecord) {
        return;
    }
    let mut h: BTreeMap<(String, String), usize> = BTreeMap::new();
    for m in best {
        *h.entry((crate::dr::log::viol_name(m.rule).to_string(), cx.p.tech.layers[m.layer].name.clone())).or_default() += 1;
    }
    let hs: Vec<String> = h.iter().map(|((n, l), c)| format!("{n}@{l}={c}")).collect();
    let r = &w.route;
    vygw_line(&format!("VYGW|w|{iter}|{},{},{},{}|{nets}|{init}|{}|{}|{}", r.xl, r.yl, r.xh, r.yh, best.len(), written as u8, hs.join(";")));
    // `drt:vy_worker_detail` (old name VYGW_BOX=<xl>,<yl>): the boxed worker's detail, after its
    // record: per routed net (its order here) its shapes, sorted (s|layer|lower point|upper
    // point|width, v|via|origin, p|layer|box), and its best markers, sorted (name|layer|box).
    if !crate::debug::box_wanted(crate::debug::Group::WorkerDetail, r) {
        return;
    }
    let tech = &cx.p.tech;
    for (k, (n, figs)) in routed.iter().enumerate() {
        let mut f: Vec<String> = figs
            .iter()
            .map(|g| match *g {
                DrFig::Seg { layer, begin, end, width, .. } => {
                    let (a, b) = if begin <= end { (begin, end) } else { (end, begin) };
                    format!("s|{}|{},{}|{},{}|{width}", tech.layers[layer].name, a.0, a.1, b.0, b.1)
                }
                DrFig::Via { via, origin, .. } => format!("v|{}|{},{}", tech.via_defs[via].name, origin.0, origin.1),
                DrFig::Patch { layer, origin, offset } => format!("p|{}|{},{},{},{}", tech.layers[layer].name, origin.0 + offset.xl, origin.1 + offset.yl, origin.0 + offset.xh, origin.1 + offset.yh),
            })
            .collect();
        f.sort();
        vygw_line(&format!("VYGW|dn|{k}|{}|{}|{}", cx.d.design.nets[*n].name, figs.len(), f.join(";")));
    }
    let mut ms: Vec<String> = best.iter().map(|m| format!("{}|{}|{},{},{},{}", crate::dr::log::viol_name(m.rule), tech.layers[m.layer].name, m.bbox.xl, m.bbox.yl, m.bbox.xh, m.bbox.yh)).collect();
    ms.sort();
    for m in ms {
        vygw_line(&format!("VYGW|dm|{m}"));
    }
}

/// The end of `searchRepair` after its flow: the connectivity check, the max-spacing flag
/// cleared, and — when no marker stands and the technology keeps a LEF58_MAXSPACING rule — the
/// max-spacing pass, which sets the flag again (it makes the next flow an optimization one).
fn check_then_fix_max_spacing(cx: &DrCtx<'_>, routes: &mut DesignRoutes, flow_state: &mut FlowState, max_spacing: &mut MaxSpacingState, log: Sink) -> Res<()> {
    check(cx, routes)?;
    flow_state.fixing_max_spacing = false;
    let has_max_spacing = cx.p.tech.layers.iter().any(|l| !l.lef58_max_spacing.is_empty());
    if routes.markers().next().is_none() && has_max_spacing {
        let net_name = |n: usize| cx.d.design.nets[n].name.clone();
        let inst_term_name = |i: usize, t: usize| {
            let inst = &cx.d.insts[i];
            (inst.name.clone(), cx.d.masters[&inst.unique.master].terms[t].name.clone())
        };
        let d = cx.d;
        let pa = PaIn { tech: &d.tech, tracks: &d.tracks, cfg: &d.cfg, masters: &d.masters, insts: &d.insts, first: &d.pa };
        let pass = PassIn { tech: &cx.p.tech, defaults: &cx.p.defaults, block_vias: &d.block_vias, layer_vias: cx.p.layer_vias, fixed: &d.design.fixed, fixed_trees: &cx.fixed_trees, grid: &cx.g.grid, net_name: &net_name, inst_term_name: &inst_term_name, pa: Some(pa) };
        fix_max_spacing(&pass, routes, max_spacing, log, &mut |routes, merged, st, log| via_swap_workers(cx, routes, merged, st, log))?;
        flow_state.fixing_max_spacing = true;
    }
    Ok(())
}

/// What a via-swap worker reads beyond a worker's: per cut layer, its secondary via defs (indices
/// into the router's technology); the pass's trace lines, when tracing.
struct SwapIn<'a> {
    tech: &'a Tech,
    secondary: &'a [Vec<usize>],
    trace: Option<std::cell::RefCell<Vec<String>>>,
}

impl SwapIn<'_> {
    /// ⛔ MEASUREMENT ONLY: the queue's swap events as the correlation instrument prints the
    /// reference's (`VYC MAXSPC VS init/swap/gc`).
    fn trace(&self, ev: &Event, name: &dyn Fn(usize) -> String) {
        let Some(lines) = &self.trace else { return };
        let def = |v: usize| self.tech.via_defs[v].name.clone();
        let line = match ev {
            Event::SwapInit { net, via } => format!("VYC MAXSPC VS init net={} def={}", name(*net), def(*via)),
            Event::Swap { net, reroute, old, new, no_solution } => format!("VYC MAXSPC VS swap net={} reroute={reroute} old={} new={} nosol={}", name(*net), def(*old), def(*new), u8::from(*no_solution)),
            Event::SwapCheck { net, markers } => format!("VYC MAXSPC VS gc net={} markers={markers}", name(*net)),
            _ => return,
        };
        lines.borrow_mut().push(line);
    }
}

/// `FlexDR::fixMaxSpacing`'s workers: per merged region in order (serially: the reference's loop
/// runs them in parallel but writes each back in a critical section, and its runs here are
/// single-threaded), a worker on the region (extended by the multi-thread safe distance, its check
/// box by 500), iteration 64, `RipUpMode::VIASWAP`, the worker's default costs; written back
/// unless it ends worse. The workers read pin access as the pass's re-run left it. A generated
/// `_FR` secondary is held by the router's technology from prep on ([`prepare_secondary_vias`]).
fn via_swap_workers(cx: &DrCtx<'_>, routes: &mut DesignRoutes, merged: &[Rect], st: &MaxSpacingState, log: Sink) -> Res<()> {
    let tech = &cx.p.tech;
    let mut secondary: Vec<Vec<usize>> = vec![Vec::new(); tech.layers.len()];
    for (l, defs) in st.secondary.iter().enumerate() {
        for v in defs {
            let k = tech.via_defs.iter().position(|x| x.name == v.name).ok_or_else(|| format!("lef58_max_spacing: the secondary via def {} was not prepared in the router's technology", v.name))?;
            secondary[l].push(k);
        }
    }
    let fresh;
    let pv = match &st.pa {
        Some(pa) => {
            fresh = pa_view(cx.d, cx.t, pa, true);
            &fresh
        }
        None => &cx.pv,
    };
    let mt = mt_safe_dist(tech, &cx.d.ndrs.iter().collect::<Vec<_>>(), cx.d.cfg.top_routing_layer);
    let bloat = |r: &Rect, k: i32| Rect { xl: r.xl - k, yl: r.yl - k, xh: r.xh + k, yh: r.yh + k };
    // `FlexDRWorker`'s defaults: maze end 1, the shape and marker costs, no fixed-shape cost, no
    // decay, guides not followed.
    let args = crate::dr::flow::IterArgs { size: 0, offset: 0, maze_end: 1, drc_cost: ROUTE_SHAPE_COST, marker_cost: MARKER_COST, fixed_cost: 0, decay: 0.0, ripup: RipUp::ViaSwap, follow_guide: false };
    const ITER: usize = 64;
    for r in merged {
        let w = WorkerBoxes { start: (0, 0), route: *r, ext: bloat(r, mt), drc: bloat(r, 500) };
        let sw = SwapIn { tech, secondary: &secondary, trace: st.trace.then(Default::default) };
        let res = route_worker(cx, pv, routes, ITER, &args, false, &w, Some(&sw));
        cx.log_skipped(&mut *log);
        let (w, routed, markers, wm, _) = res?;
        let best = in_check_box(&markers, &w.drc).len();
        if let Some(lines) = sw.trace {
            for l in lines.into_inner() {
                log(Line::OwnInfo(l));
            }
            log(Line::OwnInfo(format!("VYC MAXSPC WORKER box=({},{},{},{}) init={} best={best}", r.xl, r.yl, r.xh, r.yh, wm.init_num)));
        }
        if written_back(ITER, RipUp::ViaSwap, &wm, best) {
            end_worker(cx, routes, &w, &routed, &markers, ITER);
        }
    }
    if st.trace {
        log(Line::OwnInfo(format!("VYC MAXSPC DONE markers={}", routes.markers().count())));
    }
    Ok(())
}

/// The stubborn-tiles flow: route boxes grown around the markers, and per box nine workers (the
/// DRC and marker costs each as given, halved and doubled), all of a batch on the same design; per
/// worker id the first with the fewest markers is written back, in id order.
fn stubborn_tiles_flow(cx: &DrCtx<'_>, routes: &mut DesignRoutes, flow_state: &mut FlowState, iter: usize, args: &crate::dr::flow::IterArgs, ripup_all: bool, mt: i32) -> Res<()> {
    let markers: Vec<Marker> = routes.markers().cloned().collect();
    let (boxes, batches) = crate::dr::flow::stubborn_boxes(&markers, &cx.g.grid, mt);
    let bloat = |r: &Rect, k: i32| Rect { xl: r.xl - k, yl: r.yl - k, xh: r.xh + k, yh: r.yh + k };
    let drc_costs = [args.drc_cost, args.drc_cost / 2, args.drc_cost * 2];
    let marker_costs = [args.marker_cost, args.marker_cost / 2, args.marker_cost * 2];
    let mut changed = false;
    for batch in batches {
        let mut ids = Vec::new();
        let mut jobs = Vec::new();
        for &id in &batch {
            for route in &boxes[id] {
                for &drc_cost in &drc_costs {
                    for &marker_cost in &marker_costs {
                        let wargs = crate::dr::flow::IterArgs { drc_cost, marker_cost, ..*args };
                        ids.push(id);
                        jobs.push((WorkerBoxes { start: (0, 0), route: *route, ext: bloat(route, mt), drc: bloat(route, 500) }, wargs));
                    }
                }
            }
        }
        let results: Vec<(usize, WorkerResult)> = ids.into_iter().zip(route_batch(cx, routes, iter, ripup_all, &jobs)?).collect();
        // Per worker id, the first with the fewest markers in its check box.
        let mut best: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        for (k, (id, (w, _, markers, _, _))) in results.iter().enumerate() {
            let n = in_check_box(markers, &w.drc).len();
            if best.get(id).is_none_or(|&(_, b)| n < b) {
                best.insert(*id, (k, n));
            }
        }
        for (_, (k, n)) in best {
            let (_, (w, routed, markers, wm, _)) = &results[k];
            if !written_back(iter, args.ripup, wm, n) {
                continue;
            }
            changed |= n != wm.init_num;
            end_worker(cx, routes, w, routed, markers, iter);
        }
    }
    flow_state.last_effective = changed;
    Ok(())
}

/// `FlexDR::processWorkersBatch`: one batch's workers routed — in parallel when the thread pool
/// has more than one thread — each on the design as the batch found it (`route_worker` only reads
/// it), the results in the batch's order. The write-back that follows is serial and in that order
/// (`endWorkersBatch`), so the routes do not depend on the thread count. The first error in batch
/// order is the one returned, as the serial loop would.
fn route_batch(cx: &DrCtx<'_>, routes: &DesignRoutes, iter: usize, ripup_all: bool, jobs: &[(WorkerBoxes, crate::dr::flow::IterArgs)]) -> Res<Vec<WorkerResult>> {
    use rayon::prelude::*;
    let one = |(w, a): &(WorkerBoxes, crate::dr::flow::IterArgs)| {
        let start = std::time::Instant::now();
        let r = route_worker(cx, &cx.pv, routes, iter, a, ripup_all, w, None);
        slow_worker(iter, a, w, start.elapsed(), &r);
        r
    };
    let routed: Vec<Res<WorkerResult>> = if rayon::current_num_threads() > 1 { jobs.par_iter().map(one).collect() } else { jobs.iter().map(one).collect() };
    routed.into_iter().collect()
}

/// Debug group `drt:vy_slow_worker`: a worker that took long, on stderr as it ends. A few of them
/// in a batch hold up the whole iteration.
fn slow_worker(iter: usize, a: &crate::dr::flow::IterArgs, w: &WorkerBoxes, took: std::time::Duration, r: &Res<WorkerResult>) {
    if took < crate::debug::SLOW_WORKER || !crate::debug::on(crate::debug::Group::SlowWorker) {
        return;
    }
    let (nets, end, init) = r.as_ref().map_or((0, 0, 0), |(_, routed, markers, wm, _)| (routed.len(), markers.len(), wm.init_num));
    let b = &w.route;
    eprintln!("slow worker: iter {iter} {:.0} s box {},{} {},{} {a:?} nets rerouted {nets} markers {init} -> {end}", took.as_secs_f64(), b.xl, b.yl, b.xh, b.yh);
}

/// A routed worker: its boxes, each net's routes, its markers, its starting markers, and whether
/// it found itself congested (`identifyCongestionLevel`, iterations 7 to 30).
type WorkerResult = (WorkerBoxes, Vec<(usize, Vec<DrFig>)>, Vec<Marker>, crate::dr::flow::WorkerMarkers, bool);

/// One worker: its nets, grid, costs and queue. Its routed nets' shapes, its final markers.
#[allow(clippy::too_many_arguments)]
fn route_worker(cx: &DrCtx<'_>, pv: &PaView, routes: &DesignRoutes, iter: usize, args: &crate::dr::flow::IterArgs, ripup_all: bool, w: &WorkerBoxes, swap: Option<&SwapIn<'_>>) -> Res<WorkerResult> {
    let (d, p, t) = (cx.d, cx.p, cx.t);
    let tech = &p.tech;
    let term_shape_at = |k: usize, pt: (i32, i32), l: usize| cx.term_shapes(&t.term_fixed[k]).iter().any(|&(tl, r)| tl == l && r.xl <= pt.0 && pt.0 <= r.xh && r.yl <= pt.1 && pt.1 <= r.yh);
    let term_at = |pt: (i32, i32), l: usize, net: usize| -> Vec<usize> { (0..pv.dr_terms.len()).filter(|&k| pv.dr_terms[k].net == Some(net) && term_shape_at(k, pt, l)).collect() };
    let dinp = DrNetInput { grid: &cx.g.grid, guides: &cx.guide_trees, gr_pins: &cx.gr_tree, terms: &pv.dr_terms, min_area: &cx.min_area, routes: Some((tech, routes)), term_at: Some(&term_at), top_routing_layer: d.cfg.top_routing_layer, skipped: Some(&cx.skipped) };
    let wm = worker_markers(routes.markers_in(&w.drc), iter);
    let built = if wm.skipped(iter) {
        Vec::new()
    } else if iter == 0 {
        let bp = merge_boundary_pins(&cx.bpins, w.start, args.size, &w.route);
        let initial = |n: usize| d.initial[n].is_some();
        init_nets_init_dr(&dinp, &w.route, &w.ext, &bp, (args.ripup == RipUp::Incr).then_some(&initial as &dyn Fn(usize) -> bool))?
    } else {
        // Only ripping up everything drops the committed routes (incremental keeps them).
        init_nets_search_repair(&dinp, &w.route, &w.ext, args.ripup != RipUp::All)?
    };
    let mut nets = built;
    if nets.is_empty() {
        // `FlexDRWorker::init`: no nets in ALL or INCR mode sets `skipRouting_` (nothing written back).
        let mut wm = wm;
        wm.skip_routing = crate::dr::flow::skips_routing(true, args.ripup);
        return Ok((*w, Vec::new(), Vec::new(), wm, false));
    }
    // NEARDRC (`initRipUpNetsFromMarkers`, in initNets before any cost): the nets near a starting
    // marker lose their routes here, so those never cost.
    let near_ripped = if args.ripup == RipUp::NearDrc { crate::dr::route::near_drc_ripped(tech, &nets, &wm.markers, &w.route) } else { Vec::new() };
    for &i in &near_ripped {
        nets[i].route.clear();
    }
    let gcfg = GridConfig { bottom_routing_layer: d.bottom_layer, top_routing_layer: d.cfg.top_routing_layer };
    let (xm, ym, zs) = grid_maps(tech, &d.tracks, &gcfg, &w.route, &w.ext, &nets);
    let mut g = init_edges(tech, &p.defaults, &gcfg, &xm, &ym, &zs, &w.route, &d.die, &access_point_locations(tech, &gcfg, &nets));
    localize_ext(tech, &g, &w.ext, &mut nets);
    let rule_of = |n: &DrNet| -> Option<(&NdrRule, &[Option<EolTable>])> {
        let r = d.design.nets[n.net].ndr.as_ref()?;
        let rule = d.ndrs.iter().find(|x| x.name == r.name)?;
        let eol = p.rules.ndrs.iter().find(|x| x.name == r.name).map(|x| x.eol.as_slice()).unwrap_or(&[]);
        Some((rule, eol))
    };
    let ndr_of: Vec<(&NdrRule, Vec<Option<EolTable>>)> = nets
        .iter()
        .filter_map(|n| d.design.nets[n.net].ndr.as_ref())
        .map(|r| (d.ndrs.iter().find(|x| x.name == r.name).expect("a rule"), p.rules.ndrs.iter().find(|x| x.name == r.name).map(|x| x.eol.clone()).unwrap_or_default()))
        .collect();
    let term_shapes = |f: &Fixed| cx.term_shapes(f);
    let port_aps = |k: usize| -> Vec<DrAp> { pv.pa.port_aps[k].iter().flatten().map(|a| DrAp { point: a.point, layer: a.layer, access: a.db_access_bits(), vias: a.vias.clone() }).collect() };
    let inst_is_block = |i: usize| d.insts[i].is_block;
    let inst_is_macro = |i: usize| d.insts[i].class == crate::pa::flow::MasterClass::Macro;
    // A terminal's access points per pin, in design coordinates: its class representative's,
    // shifted by the instance's offset from it (as the connected-terminal set is built).
    let inst_term_aps = |i: usize, k: usize| -> Vec<Vec<DrAp>> {
        let pa = &pv.pa;
        let c = pa.class_of[i];
        if c == usize::MAX {
            return Vec::new();
        }
        let (inst, rep) = (&d.insts[i], &d.insts[pa.reps[c]]);
        let shift = (inst.unique.location.0 - rep.unique.location.0, inst.unique.location.1 - rep.unique.location.1);
        pa.class_aps[c].get(k).map_or(Vec::new(), |pins| {
            pins.iter().map(|aps| aps.iter().map(|a| DrAp { point: (a.point.0 + shift.0, a.point.1 + shift.1), layer: a.layer, access: a.db_access_bits(), vias: a.vias.clone() }).collect()).collect()
        })
    };
    let ccx = CostCtx {
        tech,
        defaults: &p.defaults,
        eol: &p.rules.eol,
        ndrs: ndr_of,
        use_min_spacing_obs: !tech.obs_own_width,
        through: &cx.through,
        via_access_layer: d.cfg.via_access_layer,
        fixed: &cx.fixed_trees,
        term_shapes: &term_shapes,
        port_aps: &port_aps,
        inst_is_block: &inst_is_block,
        inst_is_macro: &inst_is_macro,
        inst_term_aps: &inst_term_aps,
    };
    let mut cw = CostWorker { cx: &ccx, g: &mut g, ap_svia: Default::default() };
    crate::dr::route::STAGE_CL.with(|c| c.set(crate::dr::route::stage_cl_wanted(&w.route)));
    init_maze_cost(&mut cw, &nets, &w.ext, &rule_of).map_err(|e| e.0)?;
    let (routed, markers) = run_queue(cx, pv, &mut cw, &nets, &wm, iter, args, ripup_all, &near_ripped, w, swap);
    // identifyCongestionLevel, at the worker's end, iterations 7 to 30.
    let congested = (7..=30).contains(&iter) && {
        let pts: Vec<Vec<((i32, i32), usize)>> = nets.iter().map(|n| n.pins.iter().filter(|p| p.term.is_none()).flat_map(|p| p.patterns.iter().map(|a| (a.point, a.layer))).collect()).collect();
        crate::dr::flow::worker_congested(&pts, &w.route, &zs, &|l| tech.layers[l].dir == crate::tech::Dir::Vertical, &d.tracks)
    };
    Ok((*w, routed, markers, wm, congested))
}

/// The worker's search-and-repair queue: the nets it rerouted (every worker net of a net any of
/// whose worker nets rerouted, in worker order: a rerouted one's last shapes, another's the
/// routes it started from) and its final markers.
#[allow(clippy::too_many_arguments)]
fn run_queue(cx: &DrCtx<'_>, pv: &PaView, cw: &mut CostWorker<'_, '_>, nets: &[DrNet], wm: &crate::dr::flow::WorkerMarkers, iter: usize, args: &crate::dr::flow::IterArgs, ripup_all: bool, near_ripped: &[usize], w: &WorkerBoxes, swap: Option<&SwapIn<'_>>) -> (Vec<(usize, Vec<DrFig>)>, Vec<Marker>) {
    let (d, p, t) = (cx.d, cx.p, cx.t);
    let tech = &p.tech;
    let (r, e) = (w.route, w.ext);
    let st_nets = &d.design.nets;
    let name_of = |i: usize| st_nets[nets[i].net].name.clone();
    // Per net: its guides in the route box (none when not following guides), its rule.
    let guides: Vec<Vec<(usize, Rect)>> = nets.iter().map(|n| if !args.follow_guide { Vec::new() } else { cx.g.raw.get(&st_nets[n.net].name).map_or(Vec::new(), |v| v.iter().filter(|(_, b)| b.xh >= r.xl && b.xl <= r.xh && b.yh >= r.yl && b.yl <= r.yh).copied().collect()) }).collect();
    let ndr_rule: Vec<Option<&NdrRule>> = nets.iter().map(|n| st_nets[n.net].ndr.as_ref().and_then(|rr| d.ndrs.iter().find(|x| x.name == rr.name))).collect();
    let ndr_t: Vec<Option<(&NdrTables, &[i32])>> = nets
        .iter()
        .zip(&ndr_rule)
        .map(|(n, rule)| {
            let rr = st_nets[n.net].ndr.as_ref()?;
            let tables = p.rules.ndrs.iter().find(|x| x.name == rr.name)?;
            Some((tables, (*rule)?.widths.as_slice()))
        })
        .collect();
    let ndr_eol: Vec<Option<crate::dr::cost::Ndr<'_>>> = nets
        .iter()
        .zip(&ndr_rule)
        .map(|(n, rule)| {
            let rr = st_nets[n.net].ndr.as_ref()?;
            let eol = p.rules.ndrs.iter().find(|x| x.name == rr.name).map(|x| x.eol.as_slice()).unwrap_or(&[]);
            Some((rule.as_ref().copied()?, eol))
        })
        .collect();
    type ApTest<'x> = Box<dyn Fn(P, usize) -> bool + 'x>;
    let haps: Vec<ApTest<'_>> = nets
        .iter()
        .map(|n| {
            let id = n.net;
            Box::new(move |pt: (i32, i32), l: usize| pv.term_aps.contains(&(pt, l, id))) as Box<dyn Fn((i32, i32), usize) -> bool>
        })
        .collect();
    let pin_name = |pn: &DrPin| pn.term.map_or(String::new(), |k| pv.dr_terms[k].name.strip_prefix("PIN/").unwrap_or(&pv.dr_terms[k].name).to_string());
    let tf = |k: usize| t.term_fixed[k];
    let mt = |k: usize| t.macro_term[k];
    let ipt = |k: usize| pv.dr_terms[k].is_port;
    let net_ctx = |i: usize| NetCtx { ext_box: &e, guides: &guides[i], term_fixed: &tf, is_macro_term: &mt, pin_name: &pin_name, ndr: ndr_t[i], auto_taper: !d.no_taper.contains(&nets[i].net), route_with_jumpers: d.jumpers.contains(&nets[i].net), is_port_term: &ipt, has_access_point: haps[i].as_ref(), ndr_rule: ndr_rule[i], route_box: r, ndr_cost: ndr_eol[i] };
    let ndr = |i: usize| ndr_eol[i];
    let max_avoids = |i: usize| if st_nets[nets[i].net].is_clock { 100 } else if st_nets[nets[i].net].ndr.is_some() { 3 } else { 0 };
    let is_supply = |n: &str| !d.design.net_index.contains_key(n);
    let inst_idx = |n: &str| cx.inst_index.get(n).copied().unwrap_or(0);
    // The design's shapes in the extended box, layer by layer in the region query's order.
    let mut fixed: Vec<(Owner, usize, Rect)> = Vec::new();
    for (l, tree) in cx.index_trees.iter().enumerate() {
        for v in tree.query(&e) {
            fixed.push((d.design.owners[l][v.1].clone(), l, v.0));
        }
    }
    let nz = tech.layers.iter().filter(|l| l.kind == LayerKind::Routing).count();
    let max_ndr: Vec<i32> = (0..nz).map(|z| d.ndrs.iter().map(|n| n.spacings.get(z).copied().unwrap_or(0)).max().unwrap_or(0)).collect();
    let ndr_spacing = |i: usize| ndr_rule[i].map(|rr| rr.spacings.clone());
    let mcfg = MazeCfg { tech, rules: &p.rules, drc_cost: args.drc_cost, marker_cost: args.marker_cost, fixed_cost: args.fixed_cost, iter: iter as i32, bottom_routing_layer: d.bottom_layer, top_routing_layer: d.cfg.top_routing_layer, ripup_all };
    let q = QueueCtx {
        mcfg: &mcfg,
        route_box: r,
        drc_box: w.drc,
        name: &name_of,
        net_ctx: &net_ctx,
        ndr: &ndr,
        max_ripup_avoids: &max_avoids,
        is_supply: &is_supply,
        inst_index: &inst_idx,
        fixed: &fixed,
        pin_shapes: &|k| cx.term_shapes(&t.term_fixed[k]),
        ndr_spacing: &ndr_spacing,
        max_ndr_spacing: &max_ndr,
        marker_decay: args.decay,
        maze_end_iter: args.maze_end,
        // The gc-version skip is DRC's alone (not NEARDRC's).
        markers_drive: args.ripup == RipUp::Drc,
        net_fixed: &|i: usize| d.is_fixed(nets[i].net),
        pinned: &|i: usize| crate::dr::flow::ripup_pinned(args.ripup, d.initial[nets[i].net].is_some(), d.is_fixed(nets[i].net)),
    };
    // The design's markers in the check box (or, with a re-check marker there, a check's; copies
    // too) cost first, then the via reservations.
    let touches_drc = |m: &Marker| m.bbox.xh >= w.drc.xl && m.bbox.xl <= w.drc.xh && m.bbox.yh >= w.drc.yl && m.bbox.yl <= w.drc.yh;
    let worker_markers: Vec<Marker> = if wm.need_recheck { recheck_markers(&q, nets).into_iter().filter(touches_drc).map(|m| m.copied()).collect() } else { wm.markers.clone() };
    let hist = initial_marker_cost(cw, &q, nets, &worker_markers);
    crate::dr::route::stage_cost_list(cw, "markerCost");
    let abs = |n: &DrNet| abs_priority(st_nets[n.net].is_clock, st_nets[n.net].ndr.is_some());
    let net_name = |n: &DrNet| st_nets[n.net].name.as_str();
    let ndr_of = |n: &DrNet| -> Option<crate::dr::cost::Ndr<'_>> { nets.iter().position(|x| std::ptr::eq(x, n)).and_then(|i| ndr_eol[i]) };
    // NEARDRC routes its ripped nets (their priorities from the markers the queue starts from —
    // after any re-check), reserving their vias as rip-up-all does but never unreserving them.
    let near = args.ripup == RipUp::NearDrc;
    let prio = if near { crate::dr::route::near_drc_priorities(nets, near_ripped, &worker_markers, &name_of) } else { vec![0; nets.len()] };
    let ripped = |n: &DrNet| {
        if near {
            nets.iter().position(|x| std::ptr::eq(x, n)).is_some_and(|i| near_ripped.contains(&i))
        } else {
            crate::dr::flow::first_ripped(args.ripup, n.pins.len(), d.initial[n.net].is_some())
        }
    };
    let order = if ripup_all || near { init_queue(cw, nets, &abs, &net_name, &ndr_of, &|k| t.macro_term[k], &ripped, &|i| prio[i]) } else { Vec::new() };
    crate::dr::route::stage_cost_list(cw, "initQueue");
    crate::dr::route::STAGE_CL.with(|c| c.set(false));
    let mut mst = MazeState::new(tech, cw.g, d.die);
    if !args.follow_guide {
        mst.all_guided();
    }
    // Per worker net, its latest figures; the worker nets marked modified (`setModified`).
    let mut last: BTreeMap<usize, Vec<DrFig>> = BTreeMap::new();
    let mut kept: BTreeSet<usize> = BTreeSet::new();
    let mut final_markers = Vec::new();
    let start = match swap {
        Some(sw) => Start::ViaSwap(sw.secondary),
        None if ripup_all || near => Start::Nets(&order),
        None => Start::Markers(&worker_markers),
    };
    for ev in route_queue(cw, &mut mst, &q, nets, start, hist) {
        if let Some(sw) = swap {
            sw.trace(&ev, &name_of);
        }
        match ev {
            Event::Route { net, figs, .. } => {
                last.insert(net, figs);
                kept.insert(net);
            }
            // A check patch joins the net's route (and marks it modified).
            Event::Patch { net, fig, .. } => {
                last.entry(net).or_insert_with(|| nets[net].route.clone()).push(fig);
                kept.insert(net);
            }
            // A skipped patch still marks its net modified.
            Event::PatchSkipped { net } => {
                last.entry(net).or_insert_with(|| nets[net].route.clone());
                kept.insert(net);
            }
            // A swap changes the net's figures; only a clean check keeps the net.
            Event::SwapFigs { net, figs } => {
                last.insert(net, figs);
            }
            Event::SwapCheck { net, markers: 0 } => {
                kept.insert(net);
            }
            Event::Final { markers, .. } => final_markers = markers,
            Event::AreaPatchesDropped(n) => {
                cx.area_patches_dropped.fetch_add(n, std::sync::atomic::Ordering::Relaxed);
            }
            _ => {}
        }
    }
    let modified: BTreeSet<usize> = kept.iter().map(|&i| nets[i].net).collect();
    let mut routed = Vec::new();
    for (i, n) in nets.iter().enumerate() {
        if modified.contains(&n.net) {
            routed.push((n.net, last.get(&i).cloned().unwrap_or_else(|| n.route.clone())));
        }
    }
    (routed, final_markers)
}

/// A worker's end: its routes and markers into the design.
fn end_worker(cx: &DrCtx<'_>, routes: &mut DesignRoutes, w: &WorkerBoxes, routed: &[(usize, Vec<DrFig>)], markers: &[Marker], iter: usize) {
    let tech = &cx.p.tech;
    let on_pin = |pt: (i32, i32), l: usize, net: usize| cx.fixed_trees.get(l).is_some_and(|tr| tr.query(&Rect { xl: pt.0, yl: pt.1, xh: pt.0, yh: pt.1 }).iter().any(|v| v.1.term_net() == Some(Some(net))));
    crate::dr::design::end(routes, tech, &WriteBack { route_box: w.route, ext_box: w.ext, drc_box: w.drc, routed, markers, on_pin: &on_pin, manufacturing_grid: tech.manufacturing_grid, init_dr: iter == 0 });
}

/// The connectivity check between iterations: over the modified nets, applied to the design.
fn check(cx: &DrCtx<'_>, routes: &mut DesignRoutes) -> Res<()> {
    let _s = crate::debug::stage("FlexDR::checkConnectivity");
    let tech = &cx.p.tech;
    let term_key = |net: usize, pt: (i32, i32), l: usize| -> Vec<(u8, usize)> {
        let q = Rect { xl: pt.0, yl: pt.1, xh: pt.0, yh: pt.1 };
        cx.fixed_trees.get(l).map_or(Vec::new(), |tr| {
            tr.query(&q)
                .iter()
                .filter_map(|v| match v.1 {
                    Fixed::BTerm { net: Some(n), port } if n == net => Some((0, port)),
                    Fixed::InstTerm { net: Some(n), inst, term } if n == net => Some((1, cx.term_base[inst] + term)),
                    _ => None,
                })
                .collect()
        })
    };
    let name = |n: usize| cx.d.design.nets[n].name.clone();
    let check = |n: usize, shapes: &mut crate::dr::conn::NetShapes| crate::dr::conn::check_net(tech, shapes, &|pt, l| term_key(n, pt, l));
    connectivity_check(routes, tech, &name, &check).map_err(|e| format!("connectivity check: {e}"))
}

/// The write-out: the routes and the gcell grid into the database. The nets written.
pub fn end_fr(db: &mut Db, d: &DesignIn, g: &GuidesIn, p: &Prep, routes: &DesignRoutes) -> Res<usize> {
    let names: Vec<String> = d.design.nets.iter().map(|n| n.name.clone()).collect();
    let has_ndr = |i: usize| d.design.nets[i].ndr.is_some();
    crate::dr::db::write_gcell_grid(db, &g.grid)?;
    crate::dr::db::write_routes(db, &p.tech, d.tech.via_defs.len(), routes, &names, &has_ndr, &|n| d.is_fixed(n))?;
    Ok(crate::dr::design::net_shapes(routes).len())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rule (`genAllAccessPoints` at the f11b4276 pin, OpenROAD #11772): every unique class's
    /// terminals count as pins, whatever its master type (no class is skipped any more); only a
    /// standard-cell class makes patterns.
    #[test]
    fn a_net_counts_as_unrouted_with_guides_and_no_routing() {
        // Rule (OpenROAD #12136, `FlexDR::main`): `!hasInitialRouting() && !getGuides().empty()`.
        let nets = [(true, true), (false, true), (false, false), (true, false), (false, true)];
        assert_eq!(count_unrouted(nets.into_iter()), 2);
    }

    #[test]
    fn every_class_counts_its_pins_only_standard_cells_their_patterns() {
        let reps = [(MasterClass::StdCell, 3), (MasterClass::Macro, 5), (MasterClass::Other, 2)];
        assert_eq!(pin_access_counts(reps.into_iter()), (10, 1));
    }
    use crate::pa::unique::UniqueInst;
    use crate::tech::{MasterPin, MasterTerm, Transform};

    /// Rule (`frPin::hasPinAccess`): a pin of a master with a unique class has pin access even with
    /// no access point; a pin index past the class's entries, or a master with no class, does not.
    #[test]
    fn a_pin_without_access_points_still_has_pin_access() {
        let class_aps: Vec<Vec<Vec<Vec<AccessPoint>>>> = vec![vec![vec![Vec::new(), Vec::new()]]];
        assert!(pin_has_pin_access(&class_aps, &[0], 0, 0));
        assert!(pin_has_pin_access(&class_aps, &[0], 0, 1));
        assert!(!pin_has_pin_access(&class_aps, &[0], 0, 2));
        assert!(!pin_has_pin_access(&class_aps, &[], 0, 0));
    }

    // Upstream rule (FlexDRWorker::initNets_searchRepair_pin2epMap, initNets_segmentTerms): the
    // terminals at a route's ends come from the design's region query, which holds EVERY
    // terminal — a net routed before routing began has no guides and no gr pin, and still finds
    // its block pin and instance terminals there. Our terminal table takes a guided net's from
    // its gr pins; an unguided net's are these: block pins first (block order), then instance
    // terminals (instance order, master order), only the net's own.
    #[test]
    fn an_unguided_net_lists_its_block_pins_then_its_instance_terminals() {
        let pin = || MasterPin { shapes: vec![(2, Rect::new(0, 0, 100, 100))] };
        let master = Master { terms: vec![MasterTerm { name: "A".into(), sig: "SIGNAL".into(), pins: vec![pin()] }, MasterTerm { name: "B".into(), sig: "SIGNAL".into(), pins: vec![pin()] }], blockages: vec![], blockage_rules: vec![] };
        let masters: HashMap<String, Master> = [("m".to_string(), master)].into();
        let inst = |name: &str, a: Option<&str>, b: Option<&str>| DesignInst {
            name: name.into(),
            unique: UniqueInst { master: "m".into(), orient: "R0".into(), location: (0, 0), bbox: Rect::new(0, 0, 1000, 1000), routes: vec![a.is_some(), b.is_some()], ndr_no_taper: false },
            class: MasterClass::StdCell,
            is_block: false,
            pad_or_macro: false,
            transform: Transform { orient: "R0".into(), origin: (0, 0) },
            nets: vec![a.map(String::from), b.map(String::from)],
            target: vec![],
            no_taper: vec![false, false],
        };
        let insts = vec![inst("u0", Some("other"), Some("clk")), inst("u1", Some("clk"), None)];
        let port = |name: &str, net: &str| DesignPort { name: name.into(), routed: true, owner: Owner::Net(net.into()), pins: vec![vec![]], target: vec![], no_taper: false };
        let ports = vec![port("in", "other"), port("clk", "clk")];
        let names: Vec<String> = net_terminals(&insts, &masters, &ports, "clk").into_iter().map(|(n, pt)| {
            assert_eq!(pt, None);
            n
        }).collect();
        assert_eq!(names, ["PIN/clk", "u0/B", "u1/A"]);
        assert!(net_terminals(&insts, &masters, &ports, "none").is_empty());
        // The one-pass index gives every net the same list, in the same order, as the scan.
        let index = net_terminal_index(&insts, &masters, &ports);
        for net in ["clk", "other", "none"] {
            assert_eq!(index.get(net).cloned().unwrap_or_default(), net_terminals(&insts, &masters, &ports, net), "{net}");
        }
    }

    /// `TritonRoute::main` (pin 4155ac31), after `initDesign`: a net is routable when it has more
    /// than one instance terminal, more than one port, or at least one of each; when no net of
    /// the block is, the reference warns DRT-0040 and returns before pin access.
    #[test]
    fn a_net_is_routable_with_two_terminals_of_any_kind() {
        assert!(!routable_terms(0, 0));
        assert!(!routable_terms(1, 0));
        assert!(!routable_terms(0, 1));
        assert!(routable_terms(2, 0));
        assert!(routable_terms(0, 2));
        assert!(routable_terms(1, 1));
        assert_eq!(NO_ROUTABLE_NET, "Design does not have any routable net (with at least 2 terms)");
    }
}
