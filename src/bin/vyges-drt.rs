// SPDX-License-Identifier: Apache-2.0
//! `vyges-drt` — detailed routing, starting with pin access. See [`USAGE`].
use std::process::ExitCode;

use vyges_drt::pa::{db as padb, flow};
use vyges_drt::tech::read;
use vyges_opendb::Db;

const USAGE: &str = "vyges-drt — detailed routing

USAGE:
  vyges-drt pin_access (--db IN.odb | --lef A.lef [--lef B.lef …] --def D.def)
                       [--max-routing-layer LAYER] --out OUT.odb [-o REPORT.json]
  vyges-drt detailed_route --db IN.odb [--via-access-layer LAYER] [--end-iteration N]
                       [--output-drc FILE]
                       --out OUT.def|OUT.odb [-o REPORT.json]
  vyges-drt --describe
  vyges-drt --help
  vyges-drt --version

pin_access groups the instances into unique classes, finds every pin's access points (cost rounds
of candidates, each planar direction and via checked against the design rules), chooses one
access pattern per class and one per instance along each row of abutting cells, and writes the
results into the database: every master pin's access points, each routed instance terminal's
preferred points, each single-pin port's points. The report (JSON) goes to stdout.

detailed_route routes the design on its route guides: pin access, guide processing, track
assignment, then search-and-repair iterations until no design-rule marker stands, and writes the
routes (a DEF or a database). The routing layers are the block's minimum and maximum routing
layers as the database holds them; the non-default rules are the database's. Nets already routed
in the database are kept: their wires are read, the first three iterations reroute only the other
nets, and the report counts both (routed_before, rerouted). A net whose wire is FIXED is never
ripped up and keeps that wire exactly (nets_fixed). Refused: a wire using
one of the design's own vias, a routed net on a non-default rule.

Skipped with a warning, neither checked nor refused (both commands): a LEF58 end-of-line spacing
rule with TOCONCAVECORNER or TONOTCHLENGTH, and a LEF58 minimum-cut rule the reference routes
without (AREA, SAMEMETALOVERLAP, FULLYENCLOSED). Each is warned about at
tech load and listed in the report's skipped_rules; the status does not change, so sign-off DRC
must cover these rules.
The report's lef58_not_checked lists, per layer and property kind, the LEF58 layer properties
the database reader left unparsed (no rule reaches routing): informational, never refused.

OPTIONS:
  --db IN.odb                 read the design from a database
  --lef FILE / --def FILE     or from LEF files and a DEF
  --max-routing-layer LAYER   set the block's maximum routing layer first (as a
                              signal-layer range ending at LAYER does)
  --via-access-layer LAYER    detailed_route: the via-access layer (default the second
                              routing layer)
  --end-iteration N           detailed_route: stop after search-and-repair iteration N
                              (counted from 0), whatever markers stand
  --output-drc FILE           detailed_route: write the violations standing (rule, nets, box, layer)
                              to FILE, rewritten after each iteration
  --out OUT.odb               write the database here
  -o FILE                     write the JSON report to FILE instead of stdout
  --threads N                 worker threads (also VYGES_THREADS); default a balanced count
                              from the machine's physical cores; 1 is serial. The routes are
                              the same at any count
  --json                      accepted; the report is JSON either way
  --describe                  print a machine-readable JSON description of the command

EXIT STATUS:
  0  written   access points computed (or the design routed clean) and the output written
  1  markers   detailed_route: routing ended with design-rule markers standing; written
  2  vacuous   nothing to access: no routed instance terminal and no routed port. NOT a pass;
               nothing is written
  2  error     usage, unreadable input
  3  refused   a step this engine does not model (a rule family named in `reason`), a
               terminal with no access point, or a row with no pattern combination — see
               `reason`
  4  refused   detailed_route: the reference itself aborts on this input (an upstream defect);
               refused at the same point, nothing written. `reason` and `reference_aborts`
               name the reference's error and the upstream issue
";

/// The pin, inherited from the database crate this binary links.
const CRATE_PIN: &str = vyges_opendb::OPENROAD_PIN;

/// ⛔ The `openroad_pin` FIELD is this token, substituted at print time — a hand-typed pin
/// reports what was typed, not what the binary links. A correlation claim in the prose names the
/// date it was MEASURED and stays a literal.
const PIN_TOKEN: &str = "@OPENROAD_PIN@";

fn describe() -> String {
    let text = DESCRIBE.replace(PIN_TOKEN, CRATE_PIN).replace("@THREADS@", vyges_loom::threads::DESCRIBE_THREADS);
    // The debug groups (VYGES_DEBUG) and stage times, from the one table the engine reads.
    match serde_json::from_str::<serde_json::Value>(&text) {
        Ok(mut d) => {
            d["debug"] = vyges_events::debug::describe_debug_groups(vyges_drt::debug::TOOL, &vyges_drt::debug::debug_groups());
            d["debug"]["stage_times_env"] = serde_json::json!("VYGES_STAGE_TIMES");
            d["debug"]["box_env"] = serde_json::json!("VYGES_DRT_DEBUG_BOX");
            serde_json::to_string_pretty(&d).unwrap_or(text)
        }
        Err(_) => text,
    }
}

/// ⚠️ **Two commands, one descriptor.** `invocation` is `detailed_route` — what a caller that
/// reads only the primary invocation (the MCP registry) should run; `commands` lists both, each
/// with its own assertion, as `vyges-dpl` does. ⚠️ `maturity` is `structured`: the correlation
/// runs against the reference outside this repository, so the `workflow-validated` rung is not
/// claimed.
const DESCRIBE: &str = r#"{
  "schema": "vyges-tool-descriptor/1.1",
  "openroad_pin": "@OPENROAD_PIN@",
  "name": "drt",
  "summary": "detailed routing on the design's route guides: pin access, track assignment and search-and-repair until no design-rule marker stands, the routes written as a DEF or a database; pin access alone is its own command",
  "maturity": "structured",
  "provenance_limitations": [
    "detailed_route status is one of written, markers, vacuous, refused or error: written is routed with no design-rule marker standing (exit 0); markers is routed and written with markers standing (exit 1, a finding, not a pass); vacuous is a design with no net of two or more terminals, where the reference stops before pin access with DRT-0040: nothing is routed and the database is written back unchanged (exit 2, never a pass); error is exit 2; refused is exit 3, or exit 4 where the reference itself aborts on the input (an upstream defect: the report's reference_aborts gives its error code and issue).",
    "pin_access status is one of written, vacuous, refused or error. VACUOUS IS NOT WRITTEN: the design has no routed instance terminal and no routed port, and nothing is written. Exit status is 0 for written, 2 for vacuous and for error, 3 for refused.",
    "detailed_route is correlated end to end on the DEF it writes, compared WHOLE and byte for byte against a fresh reference run: 16 of 16 cases, 2026-09-25 -- 14 of the reference router's own regression scripts (the largest 16,880 nets over 5 search-and-repair iterations), its incremental-routing script, and one constructed incremental case. Each stage (guides, rule tables, track assignment, every worker of every iteration) is also correlated against an instrumented reference. The correlation harness is not part of this repository.",
    "An incremental run's DEF cannot tell incremental rip-up from rerouting everything, which writes the same DEF: the report's routed_before and rerouted counts say which ran.",
    "pin_access is correlated stage by stage against an instrumented reference router, and end to end on the database it writes (preferred points, point counts, port points, pin-access indices) on sky130hs designs, and stage by stage on Nangate45 and GF180 designs, 2026-09-25.",
    "Design rules modelled: shorts (metal and cut), non-sufficient metal, the parallel-run spacing table, the two-widths spacing table (SPACINGTABLE TWOWIDTHS, looked up on both widths; kept over a parallel-run table on the same layer, as the reference keeps it), LEF 5.4 spacing limited to a width range (SPACING ... RANGE), cut spacing (one plain rule per cut layer), LEF 5.4 end-of-line spacing (with or without a parallel edge), minimum width, minimum area (patched where the router can, reported where it cannot), minimum enclosed area (MINENCLOSEDAREA without a WIDTH; a rule with one is skipped, as the reference skips it), minimum step (MINSTEP; on a layer whose default vias' pads break it, a stacked via's minimum-step marker is patched with the marker box as the reference patches it), minimum cut (MINIMUMCUT, and LEF58_MINIMUMCUT as the reference converts it into the same rule; LENGTH ... WITHIN also widens the worker margin; a rule written per cut class, MINIMUMCUT CUTCLASS c n, takes the count of the class of the default via below, else above, as the reference fixed for upstream OpenROAD issue #12176 does, where the unpatched reference drops it unread; refused where that default via has no cut class), rect-only layers (which are also unidirectional), right-way-on-grid-only layers, multi-patterned routing layers (LEF MASK above 1: unidirectional and right-way on grid, as the reference routes them; no colour is assigned), LEF58 end-of-line keep-out, LEF58 end-of-line spacing with SPACING, ENDOFLINE, WITHIN, ENDTOEND (with EXTENSION: twice the extension replaces WITHIN beside the line end, and a facing line end is measured with both ends widened by it, in the check only, as the reference), OPPOSITEWIDTH (the rule applies only when the wire beyond the line end spans less than the opposite width, as the LEF defines it, in the check only; the reference stores the clause and never reads it, upstream OpenROAD issue #12226), PARALLELEDGE, MINLENGTH or MAXLENGTH (with TWOSIDES) and SAMEMASK (checked on every pair whatever its masks, as the reference checks it) (a rule with EXCEPTEXACTWIDTH, FILLCONCAVECORNER or EQUALRECTWIDTH is skipped, as the reference skips it), LEF58 corner spacing (CONVEXCORNER, with CORNERONLY or CORNERTOCORNER; the router patches corners that break it whenever the technology has corner spacing, where the reference patches them only when the technology also has a MINSTEP rule: its own fix, upstream OpenROAD issue #12207; a BLOCK master's pin also costs the router a square at each of its corners, sized from the rule, as the reference costs it), LEF58 cut classes, the LEF58 different-net and SAMENET cut spacing tables of a cut layer (the SAMENET table judges cuts of one net, which the different-net table then leaves to it, and is read first by the via-to-via prep), the LEF58 default inter-layer cut spacing table of a cut layer (SPACINGTABLE ... LAYER l, neither SAMENET nor SAMEMETAL: checked between cuts of two nets on the two layers, from either layer, with NOSTACK; the router's cost around a cut reads its default for the other layer's vias, except vias outside the routing grid, which the reference indexes past its grid: OpenROAD issue #12184), LEF58 cut spacing to a concave corner or to a non-end-of-line convex corner of the metal on another layer (SPACING s LAYER l CUTCLASS c CONCAVECORNER, its plain form, and SPACING s LAYER l CUTCLASS c NONEOLCONVEXCORNER w [MINLENGTH m]), LEF58 cut spacing with adjacent cuts (SPACING s [CENTERTOCENTER] ADJACENTCUTS n [TWOCUTS t] WITHIN w [EXCEPTSAMEPGNET] [CUTCLASS c] [NOPRL]; with EXCEPTSAMEPGNET two cuts of one power or ground net are exempt, being fixed shapes; a rule with EXACTALIGNED, TO ALL, SIDEPARALLELOVERLAP or SAMEMASK is skipped with a warning, as the reference skips it; with two WITHIN values the first is a lower bound, below which a cut other than the checked one is not counted, and the second the upper bound, as the reference reads them since OpenROAD #12260), a LEF58 cut spacing LAYER rule with no CUTCLASS, or with a CUTCLASS but neither CONCAVECORNER nor NONEOLCONVEXCORNER (skipped with DRT-353 or DRT-354, as the reference fixed for OpenROAD issue #12187 skips it: the unpatched reference keeps it but its check acts only on a cut class with one of those corners, so it never checks it, and a SAMENET one makes the reference judge only cuts of one net in every other LEF58 cut spacing rule of the layer; sign-off DRC must cover it), LEF58 enclosure (only the rules the reference itself keeps), LEF58_AREA on a routing layer (AREA a with RECTWIDTH w or EXCEPTRECTANGLE: checked, and patched on the routed net as the reference patches it; a rule with EXCEPTMINWIDTH, EXCEPTEDGELENGTH, EXCEPTMINSIZE, EXCEPTSTEP, MASK or LAYER is skipped with a warning, as the reference skips it; a minimum-area or LEF58_AREA patch on a net with several pieces in one worker goes to the first piece with metal on the patch's layer touching it where it is (its boundary shapes, its route shapes, then its pins' shapes), as the reference looks it up since OpenROAD #12310, and is written at the nearest point of the new path on its layer, or not at all when the path has none there; one still without a piece is dropped and counted in the report's area_patches_dropped_no_owner, with one DRT-PATCH-DROPPED warning), LEF58_MINSTEP on a routing layer (MINSTEP l ... NOBETWEENEOL w: a line end narrower than w between two edges shorter than l; MINSTEP l ... MINADJACENTLENGTH m, with EXCEPTRECTANGLE: an edge shorter than l beside one shorter than m; checked per rule, the marker named Min Step as the reference names it, and patched by the via-swap workers' minimum-step patch as the reference patches it; a rule with MAXEDGES above 1 is skipped with the reference's warning, DRT-335; a rule with NOADJACENTEOL, EXCEPTRECTANGLE with NOBETWEENEOL, MINBETWEENLENGTH, a second MINADJACENTLENGTH value or its corner forms, or neither checked form, is refused, since the reference's check reads none of them as the LEF defines them; upstream OpenROAD issue #12229 asks about the first two, which the reference's own fix checks), LEF58_WIDTHTABLE ... ORTHOGONAL on a routing layer (the first width of the last orthogonal table, and of the last one with WRONGDIRECTION for the other axis, the width when there is none: two concave corners of one polygon closer than both, across and along, are a marker named WidthTableOrth as the reference names it; checked only, as the reference only checks it; a table without ORTHOGONAL is not read, as the reference does not read it), LEF58_SPACING ... WRONGDIRECTION on a routing layer (SPACING s WRONGDIRECTION [NONEOL w] [PRL p]: two wrong-direction edges, vertical on a horizontal layer and horizontal on a vertical one, of any shapes, neither shorter than w when NONEOL is given, running parallel longer than p (0 without PRL), and closer than s, are a marker named Lef58SpacingWrongDir as the reference names it, once per rule; checked only, as the reference only checks it; a rule with LENGTH or a negative PRL is skipped with the reference's warning, DRT-333 or DRT-334), LEF58_FORBIDDENSPACING on a routing layer (FORBIDDENSPACING min max [SAMEMASK] WIDTH w PRL p TWOEDGES t: a maximal rectangle narrower than w and longer than p, with metal within t of it on both sides, and a rectangle running the same way min to max across from it, parallel longer than p, with a third shape between the two touching neither, is a marker named ForbiddenSpc as the reference names it, once per rule; checked only, as the reference only checks it; read from the layer's property text, so a SAMEMASK rule, which the reference's reader drops with ODB-0438, is kept and checked on every pair whatever its masks, as this router checks a SAMEMASK end-of-line rule; a rule without TWOEDGES, PRL or WIDTH, or with WITHIN, is skipped with a warning, as the reference skips it with DRT-619 to DRT-622), the orthogonal spacing table of a cut layer (SPACINGTABLE ORTHOGONAL: per row, a cut within WITHIN of a pair of cuts that run parallel on one axis, and closer than SPACING across that run, is marked; each marker names the pair as its victims, each box its cut, as upstream's fix for OpenROAD issue #12198 gives them (after our pin; the same fix gives the LEF58 cut spacing table and LEF58 enclosure markers their victim and aggressor boxes, the cuts and metal they name), where the reference at our pin takes each box's top from the cut's right edge), and a cell obstruction with its own DESIGNRULEWIDTH or SPACING (checked as a blockage of its own, by its own rule). LEF58 max spacing (LEF58_MAXSPACING max CUTCLASS c) runs the router's repair pass as the reference runs it, after an iteration that ends with no marker: its secondary via defs and its search for vias of the class with no other cut within max; a rule with no CUTCLASS is skipped with the reference's warning (DRT-350). Then, per such via, its marker, the three-by-three-gcell region around it and the pin terminals it lands on (marked stubborn), the pin-access re-run for those terminals' instances (a class of their own, the stubborn terminals avoiding every via def of the rule's class, the rows around them choosing their patterns again), and the regions' merge, and the via-swap workers (one per merged region, each trying the layer's secondary via defs on every lonely via in it and keeping a swap only when its check is clean), as the reference does them. Three places differ from the reference, by its own upstream fixes: a stubborn terminal the avoided via defs leave with no access point has its access made again with every via def, with warning DRT-355 (the reference stops with DRT-0073, OpenROAD issue #12199); a via whose secondary defs are all tried goes back to the def it had, and the worker's check is told (the reference takes the layer's default via there and checks the last one it tried, leaving markers for a via that is not in the route: OpenROAD issue #12203); and a worker that holds none of a re-run terminal's new access points leaves the terminal out with warning DRT-356 (the reference stops with DRT-1231, OpenROAD issue #12200). A swapped via whose pad leaves a minimum-step violation on a MINSTEP layer beside the cut layer has its pad end patched out to the MINSTEP length in the worker's check, as the reference patches it. Where the reference itself aborts, this router refuses at the same point with exit 4 (status refused, nothing written; the reason and the report's reference_aborts name the reference's error and the upstream issue): DRT-0073 when a re-run terminal has no access point even with every via def. A net carrying antenna jumpers (the database's hasJumpers, set by global routing's antenna repair) is routed at ten times the off-guide cost.",
    "DIVERGES from the reference BY DECISION where the reference misreads a rule: each divergence is correlated against the reference patched with the fix (named builds), and on every case it does not reach the routes still match the unpatched reference. (1) A SAMEMASK end-of-line rule's WITHIN is read as written; the reference reads it as 0 (upstream OpenROAD issue #12182). (2) An end-of-line rule with TOCONCAVECORNER or TONOTCHLENGTH is skipped with DRT-357/358; the reference reads it as a plain rule with WITHIN 0 (#12174). (3) A cut spacing LAYER rule the reference never checks is skipped with DRT-353/354, so a SAMENET one no longer narrows the layer's other rules to one net (#12187, #12188). (4) The victim and aggressor boxes of an orthogonal spacing table, LEF58 cut spacing table or LEF58 enclosure marker are the cuts and metal it names, as upstream fixed it after our pin (#12198); the reference at our pin takes each box's top from its right edge. (5) A per-cut-class LEF58 minimum-cut rule is converted against the default vias; the reference drops it (#12176). (6) A LEF58 adjacent-cuts spacing rule with EXCEPTSAMEPGNET is checked, with its exemption; the reference skips the whole rule with DRT-46.",
    "REFUSED rather than approximated, by detailed_route: any other rule family a layer carries (other LEF58 end-of-line clauses, LEF58 minimum step, SPACINGTABLE INFLUENCE, two-wires forbidden spacing, a metal-width via map and the rest, named in the reason; only the rules the reference itself keeps count); corner spacing with CONCAVECORNER, SAMEMASK or EXCEPTEOL; any other LEF58 cut spacing between layers (LAYER), an ADJACENTCUTS rule with SAMENET, SAMEMETAL, SAMEVIA or TWOCUTS SAMECUT, a cut spacing table with SAMEMETAL, and an inter-layer (LAYER) cut spacing table with SAMENET or SAMEMETAL; more than one plain cut spacing rule on a cut layer; a non-default rule with hard spacing, via generate rules or wire extension; a via or patch with no wire, or a routed net on a non-default rule already in the database; and congested input guides. From iteration 7 a congested worker widens the clip of later rows, and from iteration 23 NEARDRC rips up the nets near each marker; both are transcribed but no correlated design exercises them yet.",
    "SKIPPED WITH A WARNING, neither checked nor refused, by detailed_route and pin_access: a LEF58 end-of-line spacing rule with TOCONCAVECORNER or TONOTCHLENGTH, and a LEF58 minimum-cut rule the reference routes without (one with AREA, SAMEMETALOVERLAP or FULLYENCLOSED, which the reference warns about and skips), and a LEF58 wrong-direction spacing rule with LENGTH or a negative PRL (DRT-333, DRT-334, as the reference warns and skips it). The unpatched reference reads either end-of-line form as a plain end-of-line rule with WITHIN 0 (upstream OpenROAD issue #12174); this router follows the reference's fix instead, by decision, and logs its warning (DRT-357 TOCONCAVECORNER, DRT-358 TONOTCHLENGTH). Each skipped rule is warned about at tech load (event DRT-SKIPPED) and listed in the report's skipped_rules (layer, rule, clause, checked false); the status does not change, so sign-off DRC must cover these rules. Every rule the reference itself skips at tech load also gets the reference's own coded warning, in its order: DRT-400/401/403 (end-of-line EXCEPTEXACTWIDTH, FILLCONCAVECORNER, EQUALRECTWIDTH), DRT-311..316 (LEF58_AREA EXCEPTMINWIDTH, EXCEPTEDGELENGTH, EXCEPTMINSIZE, EXCEPTSTEP, MASK, LAYER), DRT-317..319 (LEF58_MINIMUMCUT AREA, SAMEMETALOVERLAP, FULLYENCLOSED), DRT-45/48/51/52 (ADJACENTCUTS EXACTALIGNED, TO ALL, SIDEPARALLELOVERLAP, SAMEMASK).",
    "NOT CHECKED, informational, by detailed_route and pin_access: a LEF58 layer property the database's LEF reader leaves unparsed (it keeps only the raw text, with an unsupported-property INFO), e.g. ENCLOSUREEDGE, JOINTCORNERSPACING, VIACLUSTER, PRLTWOSIDESSPACING or EOLENCLOSURE. No rule reaches routing, as in the reference. Each is listed per layer and property kind in the report's lef58_not_checked (event DRT-NOT-CHECKED); never a refusal.",
    "REFUSED rather than approximated, by pin_access: a nearby-track access point that keeps an access (a pin that no other round can reach; the rounds themselves run, and a point with no access is dropped as the reference drops it); and every rule family or layer property detailed_route refuses (the access points are judged by the same design-rule check), named in the reason.",
    "The router settings are its defaults: via-access layer the second routing layer (detailed_route takes --via-access-layer), no via-in-pin range, three sparse points per pin, non-preferred tracks allowed. detailed_route routes between the block's minimum and maximum routing layers as the database holds them, with the database's non-default rules; pin_access's top routing layer is the block's maximum routing layer, else the topmost."
  ],
  "invocation": {
    "args_template": ["detailed_route", "--db", "{db}", "--out", "{out}"],
    "optional": [ { "arg": "report", "flag": "-o" }, { "arg": "via_access_layer", "flag": "--via-access-layer" }, { "arg": "end_iteration", "flag": "--end-iteration" }, { "arg": "output_drc", "flag": "--output-drc" }, { "arg": "threads", "flag": "--threads" } ],
    "emits_json": true,
    "findings_exit_codes": [1]
  },
  "inputs": {
    "type": "object",
    "required": ["db", "out"],
    "properties": {
      "db": { "type": "string", "description": "the design database to read (detailed_route: placed, with route guides)" },
      "out": { "type": "string", "description": "where to write the result: detailed_route writes a DEF if the name ends in .def, else a database; pin_access writes a database" },
      "via_access_layer": { "type": "string", "description": "detailed_route: the via-access layer (default the second routing layer)" },
      "end_iteration": { "type": "integer", "description": "detailed_route: stop after this search-and-repair iteration (counted from 0)" },
      "output_drc": { "type": "string", "description": "detailed_route: write the violations standing to this file, rewritten after each iteration" },
      "threads": { "type": "integer", "description": "bound the worker threads; leave unset (the results are identical at any count)" },
      "report": { "type": "string", "description": "write the JSON report to FILE instead of stdout" }
    }
  },
  "consumes": ["odb"],
  "threads": @THREADS@,
  "artifacts": [ { "role": "routed_design", "field": "out" } ],
  "assertion": {
    "id": "routed-clean",
    "field": "status",
    "pass_when": { "eq": "written" }
  },
  "exit_codes": { "0": "written", "1": "markers (detailed_route)", "2": "vacuous or error", "3": "refused", "4": "refused where the reference aborts (detailed_route)" },
  "tools": [
    {
      "name": "drt.pin_access",
      "summary": "compute every pin's access points and write them into the database",
      "invocation": {
        "args_template": ["pin_access", "--db", "{db}", "--out", "{out}"],
        "optional": [ { "arg": "report", "flag": "-o" }, { "arg": "max_routing_layer", "flag": "--max-routing-layer" }, { "arg": "threads", "flag": "--threads" } ],
        "emits_json": true
      },
      "inputs": {
        "type": "object",
        "required": ["db", "out"],
        "properties": {
          "db": { "type": "string", "description": "the placed design database to read" },
          "out": { "type": "string", "description": "the database to write, access points included" },
          "max_routing_layer": { "type": "string", "description": "the block's maximum routing layer, set first" },
          "threads": { "type": "integer", "description": "bound the worker threads; leave unset" },
          "report": { "type": "string", "description": "write the JSON report to FILE instead of stdout" }
        }
      },
      "assertion": { "id": "pin-access-written", "field": "status", "pass_when": { "eq": "written" } }
    }
  ]
}"#;

/// The `vyges-events` causal trail: every event goes to STDERR, the report to stdout (or `-o`), so
/// a caller can parse one without the other. Codes name a situation, not a message:
///
/// | code | meaning |
/// |---|---|
/// | `DRT-nnnn` | detailed_route: the reference's own log lines, each printed on stderr as `[INFO DRT-nnnn] text` as its stage runs — reading, default vias, instance analysis, pin access, guides, track assignment, and per iteration its header (`Start Nth <flow> iteration.`, or `Skipping iteration N`) and `  Number of violations = M.` |
/// | `DRT-DONE` | the run finished; a census of what it did (detailed_route: iterations, markers, markers after each iteration, nets written, routed before, rerouted; pin_access: unique classes, preferred points, port points). `warn` when the status is not the pass word |
/// | `DRT-REFUSED` | a step this engine does not model; the reason names it |
/// | `DRT-NOT-CHECKED` | informational: a LEF58 layer property the database reader left unparsed, so routing does not check it (listed in the report's `lef58_not_checked`; the reference is silent about it too) |
/// | `DRT-SKIPPED` | a rule SKIPPED with a warning, neither checked nor refused (listed in the report's `skipped_rules`); the `DRT-DONE` event is then a `warn` |
/// | `DRT-PATCH-DROPPED` | detailed_route: one warning per run when minimum-area or LEF58_AREA patches were dropped for want of a worker net (the owner is the first worker net with metal on the patch's layer touching it, as the reference looks it up since OpenROAD #12310; the reference drops such patches silently); the count is the report's `area_patches_dropped_no_owner` |
/// | `DRT-ERROR` | usage, unreadable input, or a failed write |
mod events {
    use vyges_events::{emit, Event, Severity};

    const TOOL: &str = "vyges-drt";

    /// One of the run's log lines, through the process's one logger: printed on stderr as it is
    /// logged, and an event under its code.
    pub fn line(l: vyges_drt::dr::log::Line) {
        use std::sync::{Mutex, OnceLock};
        use vyges_drt::dr::log::Line;
        use vyges_events::logger::Logger;
        static LOG: OnceLock<Mutex<Logger>> = OnceLock::new();
        let mut log = LOG.get_or_init(|| Mutex::new(Logger::new().events(TOOL))).lock().unwrap_or_else(|e| e.into_inner());
        match l {
            Line::Info(id, t) => log.info("DRT", id, &t),
            Line::Warn(id, t) => log.warn("DRT", id, &t),
            Line::Report(t) => log.report(&t),
            Line::OwnWarn(t) => {
                // Ours, not the reference's: no DRT-nnnn code, its own event code.
                for l in log.take_lines() {
                    eprintln!("{l}");
                }
                eprintln!("[WARNING vyges-drt] {t}");
                emit(&Event::new(TOOL, Severity::Warn, t).with_code("DRT-SKIPPED"));
            }
            Line::OwnWarnCode(code, t) => {
                // Ours, a run-level count under its own event code.
                for l in log.take_lines() {
                    eprintln!("{l}");
                }
                eprintln!("[WARNING vyges-drt] {t}");
                emit(&Event::new(TOOL, Severity::Warn, t).with_code(code));
            }
            Line::OwnInfo(t) => {
                for l in log.take_lines() {
                    eprintln!("{l}");
                }
                eprintln!("[INFO vyges-drt] {t}");
                emit(&Event::new(TOOL, Severity::Info, t).with_code("DRT-NOT-CHECKED"));
            }
        }
        for l in log.take_lines() {
            eprintln!("{l}");
        }
    }

    /// One event for the run's outcome, from its status word and the report's own fields. A
    /// pass with skipped rules is a `warn`: the pass holds only for the rules that were checked.
    pub fn outcome(status: &str, pass: &str, reason: Option<&str>, census: &str, skipped: usize) {
        let (code, severity) = match status {
            "refused" => ("DRT-REFUSED", Severity::Error),
            "error" => ("DRT-ERROR", Severity::Error),
            s if s == pass && skipped == 0 => ("DRT-DONE", Severity::Info),
            _ => ("DRT-DONE", Severity::Warn),
        };
        let text = match reason {
            Some(r) => format!("{status}: {r}"),
            None => format!("{status}: {census}"),
        };
        emit(&Event::new(TOOL, severity, text).with_code(code));
    }
}

struct Args {
    lefs: Vec<String>,
    def: Option<String>,
    db: Option<String>,
    out: Option<String>,
    report: Option<String>,
    max_layer: Option<String>,
    via_access: Option<String>,
    end_iteration: Option<String>,
    output_drc: Option<String>,
}

fn parse(args: &[String]) -> Option<Args> {
    let mut a = Args { lefs: Vec::new(), def: None, db: None, out: None, report: None, max_layer: None, via_access: None, end_iteration: None, output_drc: None };
    let mut it = args.iter();
    while let Some(k) = it.next() {
        // ⚠️ Accepted and ignored — the report is JSON either way. The descriptor says
        // `emits_json`, so a registry caller appends `--json`; rejecting it failed every such call.
        if k == "--json" {
            continue;
        }
        let v = it.next()?.clone();
        match k.as_str() {
            "--lef" => a.lefs.push(v),
            "--def" => a.def = Some(v),
            "--db" => a.db = Some(v),
            "--out" => a.out = Some(v),
            "-o" => a.report = Some(v),
            "--max-routing-layer" => a.max_layer = Some(v),
            "--via-access-layer" => a.via_access = Some(v),
            "--end-iteration" => a.end_iteration = Some(v),
            "--output-drc" => a.output_drc = Some(v),
            _ => return None,
        }
    }
    let one_source = a.db.is_some() != (a.def.is_some() || !a.lefs.is_empty());
    let def_with_lefs = a.def.is_some() == !a.lefs.is_empty();
    (a.out.is_some() && one_source && def_with_lefs).then_some(a)
}

fn json_str(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// The outcome: status, exit code, and the report's other fields.
struct Outcome {
    status: &'static str,
    code: u8,
    fields: Vec<(&'static str, String)>,
    /// Rules skipped with a warning (the report's `skipped_rules`).
    skipped: usize,
}

fn fail(status: &'static str, code: u8, reason: String) -> Outcome {
    Outcome { status, code, fields: vec![("reason", json_str(&reason))], skipped: 0 }
}

/// detailed_route refused: exit 3, or exit 4 with `reference_aborts` (its error code and the
/// upstream issue) where the reason says the reference itself aborts there.
fn refused(reason: String) -> Outcome {
    match vyges_drt::dr::max_spacing::upstream_abort(&reason) {
        Some(a) => Outcome { status: "refused", code: 4, fields: vec![("reason", json_str(&reason)), ("reference_aborts", format!("{{\"code\":{},\"issue\":{}}}", json_str(a.code), a.issue))], skipped: 0 },
        None => fail("refused", 3, reason),
    }
}

/// The report's `skipped_rules`: every rule skipped with a warning, never checked. Always written
/// with a routed or accessed design, `[]` when none was skipped.
fn skipped_json(rules: &[vyges_drt::dr::db::SkippedRule]) -> String {
    let one = |r: &vyges_drt::dr::db::SkippedRule| {
        format!(
            "{{\"layer\":{},\"family\":{},\"rule\":{},\"clause\":{},\"checked\":false,\"upstream\":{}}}",
            json_str(&r.layer),
            json_str(r.family),
            r.index,
            json_str(r.clause),
            r.upstream().map_or("null".to_string(), json_str)
        )
    };
    format!("[{}]", rules.iter().map(one).collect::<Vec<_>>().join(","))
}

/// The report's `lef58_not_checked`: per layer and property kind, the LEF58 properties the
/// database reader left unparsed (informational). Always written with `skipped_rules`.
fn not_checked_json(props: &[vyges_drt::dr::db::UnparsedProperty]) -> String {
    let one = |u: &vyges_drt::dr::db::UnparsedProperty| format!("{{\"layer\":{},\"property\":{},\"statements\":{}}}", json_str(&u.layer), json_str(&u.kind), u.statements);
    format!("[{}]", props.iter().map(one).collect::<Vec<_>>().join(","))
}

fn route(a: &Args) -> Outcome {
    let Some(p) = &a.db else { return fail("error", 2, "detailed_route reads a database (--db)".into()) };
    let mut db = match Db::open(p) {
        Ok(d) => d,
        Err(e) => return fail("error", 2, format!("{p}: {e}")),
    };
    let tech = match read::tech(&db) {
        Ok(t) => t,
        Err(e) => return fail("error", 2, e.to_string()),
    };
    let mut opts = vyges_drt::dr::run::Options::default();
    if let Some(l) = &a.via_access {
        match tech.layer_num(l) {
            Some(n) => opts.via_access_layer = Some(n),
            None => return fail("error", 2, format!("no layer {l}")),
        }
    }
    if let Some(n) = &a.end_iteration {
        match n.parse() {
            Ok(n) => opts.end_iteration = Some(n),
            Err(_) => return fail("error", 2, format!("--end-iteration {n}: not an iteration number")),
        }
    }
    opts.output_drc.clone_from(&a.output_drc);
    let s = match vyges_drt::dr::run::detailed_route_logged(&mut db, &tech, &opts, &mut events::line) {
        Ok(s) => s,
        Err(e) => return refused(e),
    };
    let out = a.out.as_ref().expect("--out");
    let written = if out.ends_with(".def") { db.write_def(out) } else { db.write(out) };
    if let Err(e) = written {
        return fail("error", 2, e.to_string());
    }
    // DRT-0040: nothing routed, the database written back as it was read (the reference's script
    // writes it the same way). Vacuous: no pass word for a run that routed nothing.
    if s.no_routable_net {
        let reason = format!("{} (DRT-0040): nothing routed, the database written back unchanged", vyges_drt::dr::run::NO_ROUTABLE_NET);
        return Outcome { status: "vacuous", code: 2, fields: vec![("reason", json_str(&reason)), ("out", json_str(out)), ("skipped_rules", skipped_json(&s.skipped_rules)), ("lef58_not_checked", not_checked_json(&s.lef58_not_checked))], skipped: s.skipped_rules.len() };
    }
    Outcome {
        status: if s.markers == 0 { "written" } else { "markers" },
        code: u8::from(s.markers > 0),
        fields: vec![("out", json_str(out)), ("iterations", s.iterations.to_string()), ("markers", s.markers.to_string()), ("markers_by_iteration", format!("[{}]", s.markers_by_iteration.iter().map(usize::to_string).collect::<Vec<_>>().join(","))), ("nets_written", s.nets_written.to_string()), ("routed_before", s.routed_before.to_string()), ("nets_fixed", s.nets_fixed.to_string()), ("rerouted", s.rerouted.to_string()), ("skipped_rules", skipped_json(&s.skipped_rules)), ("lef58_not_checked", not_checked_json(&s.lef58_not_checked)), ("area_patches_dropped_no_owner", s.area_patches_dropped_no_owner.to_string())],
        skipped: s.skipped_rules.len(),
    }
}

fn run(a: &Args) -> Outcome {
    let mut db = if let Some(p) = &a.db {
        match Db::open(p) {
            Ok(d) => d,
            Err(e) => return fail("error", 2, format!("{p}: {e}")),
        }
    } else {
        let mut db = Db::new();
        for l in &a.lefs {
            if let Err(e) = db.read_lef(l) {
                return fail("error", 2, format!("{l}: {e}"));
            }
        }
        let def = a.def.as_ref().expect("a DEF");
        if let Err(e) = db.read_def(def, "default") {
            return fail("error", 2, format!("{def}: {e}"));
        }
        db
    };
    if let Some(l) = &a.max_layer {
        let level = db.layer_get_routing_level(l);
        if level <= 0 {
            return fail("error", 2, format!("{l} is not a routing layer"));
        }
        if let Err(e) = db.block_set_max_routing_layer(level) {
            return fail("error", 2, e.to_string());
        }
    }
    let tech = match read::tech(&db) {
        Ok(t) => t,
        Err(e) => return fail("error", 2, e.to_string()),
    };
    let tracks = match read::tracks(&db, &tech) {
        Ok(t) => t,
        Err(e) => return fail("error", 2, e.to_string()),
    };
    // Pin access judges each access point with the design-rule check, so every rule family that
    // check does not model is refused here as detailed routing refuses it — an obstruction with
    // its own rule among them.
    // Checking points while silently ignoring a rule the technology carries is the one outcome
    // that must not happen (asap7's LEF58 families reached it before).
    let unmodelled: Vec<String> = vyges_drt::dr::db::unmodelled_rules(&db, &tech);
    if !unmodelled.is_empty() {
        return fail("refused", 3, format!("not modelled: {}", unmodelled.join("; ")));
    }
    // The rules skipped with a warning (not checked when judging a point), as detailed routing
    // skips them.
    let skipped = vyges_drt::dr::db::skipped_rules(&db, &tech);
    for r in &skipped {
        events::line(vyges_drt::dr::log::Line::OwnWarn(r.warning()));
    }
    let not_checked = vyges_drt::dr::db::lef58_not_checked(&db);
    for u in &not_checked {
        events::line(vyges_drt::dr::log::Line::OwnInfo(u.notice()));
    }
    let cfg = padb::config(&db, &tech);
    // io postProcess: the per-cut-class minimum-cut rules once the default vias exist (D9).
    let tech = match vyges_drt::dr::run::pin_access_tech(&db, &tech, cfg.top_routing_layer) {
        Ok(t) => t,
        Err(e) => return fail("refused", 3, e),
    };
    let (masters, insts, ports) = match padb::read_design(&db, &tech, cfg.top_routing_layer) {
        Ok(d) => d,
        Err(e) => return fail("error", 2, e),
    };
    if !insts.iter().any(|i| i.unique.routes.iter().any(|&r| r)) && !ports.iter().any(|p| p.routed) {
        return fail("vacuous", 2, "no routed instance terminal and no routed port".into());
    }
    let pa = match flow::pin_access(&tech, &tracks, &cfg, &masters, &insts, &ports) {
        Ok(p) => p,
        Err(e) => return fail("refused", 3, format!("{e:?}")),
    };
    let mut pref = 0usize;
    for (i, inst) in insts.iter().enumerate() {
        for t in 0..masters[&inst.unique.master].terms.len() {
            pref += pa.pref_access_points(&insts, &masters, i, t).iter().flatten().count();
        }
    }
    let port_points: usize = ports.iter().zip(&pa.port_aps).filter(|(p, _)| p.routed && p.pins.len() == 1).map(|(_, a)| a[0].len()).sum();
    if let Err(e) = padb::update_db(&mut db, &tech, &masters, &insts, &ports, &pa) {
        return fail("error", 2, e);
    }
    let out = a.out.as_ref().expect("--out");
    if let Err(e) = db.write(out) {
        return fail("error", 2, e.to_string());
    }
    Outcome {
        status: "written",
        code: 0,
        fields: vec![
            ("out", json_str(out)),
            ("unique_classes", pa.classes.len().to_string()),
            ("instances_in_rows", pa.picks.iter().filter(|p| p.is_some()).count().to_string()),
            ("preferred_points", pref.to_string()),
            ("port_points", port_points.to_string()),
            ("skipped_rules", skipped_json(&skipped)),
            ("lef58_not_checked", not_checked_json(&not_checked)),
        ],
        skipped: skipped.len(),
    }
}

// On Linux the whole binary (Rust, C and C++) allocates through TCMalloc, as the reference does: naming
// the crate links it in place of `malloc` and `operator new`. See Cargo.toml for the pin.
// Not when this file is built into the library as `cli_main` (feature `suite`): the suite's binaries link
// it themselves.
#[cfg(not(feature = "suite"))]
extern crate vyges_tcmalloc_lib;

pub fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // Worker threads for the search-and-repair batches: `--threads N`, else `VYGES_THREADS` (or
    // the older `VYGES_DRT_THREADS`), else the suite's balanced default (`vyges_loom::threads`).
    // The routes do not depend on it — workers only read the design and are written back in batch
    // order; the route gate is identical at 1 and at 16 — which is what makes a default other
    // than 1 safe.
    let flag = match vyges_loom::threads::take_flag(&mut args) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("vyges-drt: {e}");
            return ExitCode::from(2);
        }
    };
    let choice = vyges_loom::threads::pick(flag, &["VYGES_DRT_THREADS"]);
    if let Err(e) = rayon::ThreadPoolBuilder::new().num_threads(choice.threads).build_global() {
        eprintln!("vyges-drt: thread pool: {e}");
        return ExitCode::from(2);
    }
    vyges_drt::debug::init();
    match args.first().map(String::as_str) {
        Some("--version") => {
            println!("vyges-drt {} ({})\nCopyright (c) Vyges. Apache-2.0.", env!("CARGO_PKG_VERSION"), env!("VYGES_GIT_SHA"));
            return ExitCode::SUCCESS;
        }
        Some("--describe") => {
            println!("{}", describe());
            return ExitCode::SUCCESS;
        }
        Some("--help") | Some("-h") => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("pin_access") | Some("detailed_route") => {}
        _ => {
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    }
    // ⛔ Before any database exists: libodb then logs to the events trail (stderr) only, and
    // stdout carries nothing but the JSON report a caller parses.
    vyges_opendb::init_events_logging();
    // what was chosen, and why — stderr, with the rest of the trail
    eprintln!("vyges-drt: {}", choice.line());
    let Some(a) = parse(&args[1..]) else {
        eprint!("{USAGE}");
        return ExitCode::from(2);
    };
    let o = if args[0] == "detailed_route" { route(&a) } else { run(&a) };
    let mut report = format!("{{\"tool\":\"drt\",\"status\":{},\"threads\":{}", json_str(o.status), choice.threads);
    for (k, v) in &o.fields {
        report.push_str(&format!(",\"{k}\":{v}"));
    }
    report.push_str("}\n");
    // The census counts the skipped rules; each is named in its own DRT-SKIPPED event.
    let mut census: Vec<String> = o.fields.iter().filter(|(k, _)| !matches!(*k, "reason" | "skipped_rules" | "lef58_not_checked")).map(|(k, v)| format!("{k}={}", v.trim_matches('"'))).collect();
    if o.fields.iter().any(|(k, _)| *k == "skipped_rules") {
        census.push(format!("skipped_rules={}", o.skipped));
    }
    let reason = o.fields.iter().find(|(k, _)| *k == "reason").map(|(_, v)| v.trim_matches('"').to_string());
    events::outcome(o.status, "written", reason.as_deref(), &census.join(" "), o.skipped);
    match &a.report {
        Some(p) => {
            if let Err(e) = std::fs::write(p, &report) {
                eprintln!("vyges-drt: {e}");
                return ExitCode::from(2);
            }
        }
        None => print!("{report}"),
    }
    ExitCode::from(o.code)
}

#[cfg(test)]
mod descriptor_args_tests {
    use super::describe;

    /// Every advertised input reaches the command line, and every command-line token is
    /// advertised -- for the main operation and each `tools[]` entry. `vyges mcp` builds the
    /// argv from these and refuses an argument the template would drop; 0.1.51 shipped inputs
    /// that never arrived (ifp's die area, ppl's layers, fin's rules).
    #[test]
    fn every_advertised_input_reaches_the_command_line() {
        use std::collections::BTreeSet;
        let d: serde_json::Value = serde_json::from_str(&describe()).expect("descriptor is valid JSON");
        let mut ops = vec![d.clone()];
        ops.extend(d["tools"].as_array().cloned().unwrap_or_default());
        for op in &ops {
            let inv = &op["invocation"];
            let mut used: BTreeSet<String> = inv["args_template"]
                .as_array()
                .expect("an args_template")
                .iter()
                .filter_map(|t| t.as_str())
                .filter(|t| t.starts_with('{') && t.ends_with('}'))
                .map(|t| t[1..t.len() - 1].to_string())
                .collect();
            if let Some(o) = inv.get("optional") {
                let o = o.as_array().expect("invocation.optional is an array of {arg, flag}");
                used.extend(o.iter().map(|x| x["arg"].as_str().expect("an arg").to_string()));
            }
            let props: BTreeSet<String> = op["inputs"]["properties"]
                .as_object()
                .expect("inputs.properties")
                .keys()
                .cloned()
                .collect();
            assert_eq!(used, props, "{}: command line vs advertised inputs", op["name"]);
        }
    }
}

#[cfg(test)]
mod refused_tests {
    use super::refused;
    use vyges_drt::dr::max_spacing::{upstream_abort_reason, UPSTREAM_ABORTS};

    /// A refusal where the reference itself aborts exits 4 and names the reference's error and
    /// the upstream issue in `reference_aborts`; any other refusal exits 3 without it. (Since the
    /// 0008 fallback is followed no witness case reaches DRT-0073, so the mapping is pinned here.)
    #[test]
    fn a_refusal_where_the_reference_aborts_exits_four_and_names_it() {
        let o = refused(upstream_abort_reason(UPSTREAM_ABORTS[0], "u1/A (CELLA)"));
        assert_eq!((o.status, o.code), ("refused", 4));
        assert!(o.fields.iter().any(|(k, v)| *k == "reference_aborts" && v == "{\"code\":\"DRT-0073\",\"issue\":12199}"), "{:?}", o.fields);
        let o = refused("lef58_max_spacing: something not modelled".into());
        assert_eq!((o.status, o.code), ("refused", 3));
        assert!(o.fields.iter().all(|(k, _)| *k != "reference_aborts"));
    }
}
