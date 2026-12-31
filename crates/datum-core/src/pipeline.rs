//! The end-to-end compiler pipeline driver.
//!
//! Wires the phases in order:
//! ```text
//!   lex  →  parse  →  typeck  →  evaluate → IR  →  static check
//! ```
//! Each phase short-circuits on hard errors so later phases never run on a
//! malformed program. The driver collects all diagnostics and a final
//! accept/reject.
//!
//! All phases are fully implemented: the driver wires the working entry points
//! in [`crate::lexer`], [`crate::parser`], [`crate::typeck`], [`crate::eval`],
//! and [`crate::check`]. A caller may still drive the pipeline only as far as a
//! requested [`Phase`] — used by tooling/tests that want to stop early (e.g.
//! `datum lex`) — but the CLI's [`compile`] runs the full pipeline through
//! [`Phase::Check`].

use crate::ast::Program;
use crate::diag::Diagnostic;
use crate::joints::JointRequest;
use crate::units::Quantity;
use crate::writes::MadeFrom;
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

/// How far to run the pipeline. Lets a caller stop early at a chosen phase
/// (e.g. `datum lex` stops at [`Phase::Lex`]); the full pipeline runs through
/// [`Phase::Check`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Phase {
    /// Tokenize only.
    Lex,
    /// Tokenize + build the AST.
    Parse,
    /// ...through the dimensioned type checker.
    Typeck,
    /// ...through evaluation into the IR.
    Eval,
    /// ...through the static composition checks (the full M0 pipeline).
    Check,
}

/// The outcome of running the pipeline.
#[derive(Debug, Default)]
pub struct CompileResult {
    /// The parsed program (empty if parsing did not complete).
    pub program: Program,
    /// All diagnostics from every phase that ran, in production order. Render
    /// them in source order via [`crate::diag::render_all`].
    pub diagnostics: Vec<Diagnostic>,
    /// The number of obligations deferred to post-build (0 until the check
    /// phase runs).
    pub deferred_obligations: usize,
    /// The last phase that actually ran to completion.
    pub reached: Option<Phase>,
    /// The evaluated IR design, present once the eval phase completes with no
    /// hard errors. Geometry lowering ([`crate::geom::lower`]) consumes this.
    pub design: Option<crate::ir::Design>,
    /// The deliverables `fn main` declared via `emit <expr>;` (LANGUAGE v2), in
    /// source order. Empty until the eval phase runs; the first emit is the
    /// default deliverable the CLI reports.
    pub emits: Vec<crate::eval::EmittedDeliverable>,
    /// The build's DEFAULT process (the ident set by `process <ident>;` in
    /// `fn main`), or `None` if `main` set none. Present once eval runs.
    pub default_process: Option<String>,
    /// The SOURCE text the diagnostics' spans index into. For a single-source
    /// compile this is the input string; for a MODULE compile
    /// ([`compile_path`]) it is the loader's COMBINED source (every module's
    /// files concatenated). The CLI renders diagnostics against this so a module
    /// error still lands under the right bytes. Empty for the default result.
    pub source: String,
    /// The FILE TABLE of [`CompileResult::source`] for a module compile (one entry per
    /// loaded file, see [`crate::module::LoadedModule::files`]); empty for a
    /// single-source compile. Render through [`CompileResult::source_map`] so a caret
    /// raised inside an IMPORTED file shows that file's path and line.
    pub files: Vec<crate::diag::SourceFile>,
    /// Every module `context` and the functions that read it ([`crate::context`]).
    pub contexts: Vec<crate::context::ContextInfo>,
    /// The files a module compile imports ([`crate::module::LoadedModule::asset_paths`]).
    pub asset_paths: Vec<crate::module::AssetPath>,
    /// The `.datum` files of a module compile ([`crate::module::LoadedModule::module_paths`]).
    pub module_paths: Vec<std::path::PathBuf>,
    /// The PROJECT governing a module compile (`datum.toml`, found walking up from the
    /// entry, LANGUAGE.md §7.5): its naming convention and name registry, both appended to
    /// [`CompileResult::source`] / [`CompileResult::files`] so their diagnostics render
    /// under their own paths. `None` for a single-source compile or without a project file.
    pub project: Option<crate::naming::LoadedProject>,
    /// The PRINTER CALIBRATION the design is built with (LANGUAGE.md §11.4): every printed
    /// thread call without a clearance argument takes its clearance from it. `None`: datum's
    /// tested threads (the compile is exactly the uncalibrated one).
    pub calibration: crate::calibration::Calibration,
    /// The design's mechanism joints, when the compile was asked about them
    /// ([`compile_loaded_with_joints`]) and reached their evaluation.
    pub joints: Option<crate::joints::JointReport>,
    /// The form of the design that the checks read, where it is another one ([`Self::into_machine`]).
    pub listed: Option<Box<crate::taken_apart::Listed>>,
}

impl CompileResult {
    /// With [`Self::design`] and [`Self::emits`] as the checks read them: an assembly has the parts of a
    /// group that is moved as a whole as members of its own, and none of its members is such a group, but
    /// for those that cannot be taken apart (LANGUAGE.md §9.1). Everything else is as the source has it, by the same
    /// ids. A command that does not take this form has to say so ([`Self::groups_not_looked_into`]).
    pub fn into_machine(mut self) -> Self {
        if let Some(listed) = self.listed.take() {
            self.design = Some(listed.design);
            self.emits = listed.emits;
        }
        self
    }

    /// `W0418`, what a command has to say that reads the source, where [`Self::into_machine`] takes a group
    /// apart: what is not measured is no pass.
    pub fn groups_not_looked_into(&self) -> Option<Diagnostic> {
        self.listed.as_ref()?.not_looked_into()
    }

    /// Whether any hard error was produced.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// Whether the program was accepted (ran to the requested phase with no hard
    /// errors).
    pub fn accepted(&self) -> bool {
        !self.has_errors()
    }

    /// The [`crate::diag::SourceMap`] to render this result's diagnostics with
    /// ([`crate::diag::render_all_mapped`]): the combined source + its file table, so
    /// each caret lands in the file (and line) it came from. `name` is the fallback
    /// header for a single-source compile (no file table) — the entry path.
    pub fn source_map(&self, name: &str) -> crate::diag::SourceMap {
        crate::diag::SourceMap::new(name, self.source.clone(), self.files.clone())
    }

    /// The name of the compiled part: the FIRST deliverable `fn main` emitted
    /// (LANGUAGE v2), e.g. `gear_pair` from `emit gear_pair(...)`. Returns `None`
    /// if `main` emitted nothing (a program that builds no deliverable).
    ///
    /// This is what the CLI reports in `OK: <part> compiled; ...`. v2 replaces v1's
    /// "last zero-arg fn" convention: the deliverable is whatever `main`/`emit`
    /// declares.
    pub fn part_name(&self) -> Option<&str> {
        self.emits.first().map(|e| e.name.as_str())
    }
}

/// Run the pipeline over `source` up to and including `up_to`.
///
/// Every phase is implemented; each is delegated to its module entry point
/// ([`crate::lexer`], [`crate::parser`], [`crate::typeck`], [`crate::eval`],
/// [`crate::check`]). Requesting an earlier [`Phase`] simply stops the driver
/// at that point. The CLI's [`compile`] requests [`Phase::Check`] (the full
/// M0 pipeline).
pub fn compile_up_to(source: &str, up_to: Phase) -> CompileResult {
    let empty = BTreeMap::new();
    compile_up_to_with_overrides(source, up_to, &empty)
}

/// Run the pipeline over `source` up to `up_to`, with one or more top-level
/// `param` values OVERRIDDEN at runtime (Milestone 5).
///
/// Identical to [`compile_up_to`] except the eval phase binds the supplied
/// overrides over the params' source defaults (see
/// [`crate::eval::evaluate_with_overrides`]). This is the optimizer's recompile
/// primitive: it varies a design param and re-runs the full front end (so a
/// statically-rejected override — a wrong dimension, a non-existent param, or a
/// composition that now fails — is reported as a hard error and treated as
/// infeasible, never a panic).
///
/// Deterministic: the override map is a key-ordered [`BTreeMap`], so a given
/// (source, overrides) pair always produces the same [`CompileResult`].
pub fn compile_up_to_with_overrides(
    source: &str,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_up_to_calibrated(source, up_to, overrides, &None)
}

/// [`compile_up_to_with_overrides`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_up_to_calibrated(
    source: &str,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let mut result = CompileResult {
        source: source.to_string(),
        calibration: calibration.clone(),
        ..CompileResult::default()
    };

    // --- Phase: Lex ---
    let lexed = crate::lexer::lex(source);
    result.diagnostics.extend(lexed.errors);
    result.reached = Some(Phase::Lex);
    if up_to == Phase::Lex {
        return result;
    }
    // A lex error is fatal: don't try to parse a broken token stream further
    // than recovery allows. We still parse to surface structure, but lexical
    // garbage stays reported.

    // --- Phase: Parse ---
    let toks = crate::doc::toks(&lexed.tokens);
    let parsed = crate::parser::parse(lexed.tokens, source.len());
    result.program = parsed.program;
    result.diagnostics.extend(parsed.errors);
    // The `///` doc comments describe parameters, fields and contexts (LANGUAGE.md §1.1).
    result.diagnostics.extend(crate::doc::attach(
        &mut result.program,
        &toks,
        &lexed.comments,
    ));
    // Module contexts lower to ordinary parameters (the module loader does this for
    // a module compile; a single source is one module) — part of the front end, so a
    // `Parse`-phase compile hands on the lowered program like `module::load` does.
    if !result.has_errors() {
        let report = crate::context::lower(&mut result.program);
        result.diagnostics.extend(report.diagnostics);
        result.contexts = report.contexts;
    }
    result.reached = Some(Phase::Parse);
    if up_to == Phase::Parse || result.has_errors() {
        return result;
    }

    // The rest of the pipeline (typeck → eval → check) is shared with the MODULE
    // compile, which arrives with an already-flattened program. Drive it here.
    run_semantic_phases(&mut result, up_to, overrides, None);
    result
}

/// Run the typeck → eval → check phases over `result.program` (already lexed +
/// parsed, and — for a module compile — already flattened by the module loader).
/// Shared by [`compile_up_to_with_overrides`] (single source) and
/// [`compile_path_up_to_with_overrides`] (a module directory). Each phase short-
/// circuits on a hard error or when `up_to` is reached.
fn run_semantic_phases(
    result: &mut CompileResult,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    joints: Option<&JointRequest>,
) {
    // --- Phase: Typeck ---
    let typeck = crate::typeck::check_program(&result.program);
    result.diagnostics.extend(typeck.diagnostics);
    result.reached = Some(Phase::Typeck);
    if up_to == Phase::Typeck || result.has_errors() {
        return;
    }

    // --- Phase: Eval ---
    // The ONLY phase that consumes the overrides: the eval phase binds them over
    // the params' source defaults, validating each (declared name, matching
    // dimension, finite). An empty map is exactly the ordinary compile. This is an
    // ENTRY compilation (the CLI / pipeline always build a deliverable), so a
    // missing `fn main` — or a `main` that emits nothing — is a HARD ERROR here, not
    // a silent "OK; 0 obligations".
    let (eval, applied) = crate::eval::evaluate_entry_with_joints(
        &result.program,
        overrides,
        &result.calibration,
        joints.map(|request| (request, result.source.as_str())),
    );
    result.diagnostics.extend(eval.diagnostics);
    result.emits = eval.emits;
    result.default_process = eval.default_process;
    result.reached = Some(Phase::Eval);
    if up_to == Phase::Eval || result.has_errors() {
        return;
    }
    // Before anything solves the machine.
    if let Some(applied) = applied {
        result.joints = Some(applied.report);
        result.diagnostics.extend(applied.diagnostics);
        if result.has_errors() {
            return;
        }
    }

    // --- Phase: Check ---
    let (deferred_obligations, listed) = check_evaluated_design_inner(
        &eval.design,
        &result.emits,
        &result.program,
        result.project.as_ref(),
        &mut result.diagnostics,
    );
    result.deferred_obligations = deferred_obligations;

    result.reached = Some(Phase::Check);
    // Hand the evaluated IR to the caller (geometry lowering needs it). The
    // borrow above is finished, so we can move it out of `eval`.
    result.listed = listed.map(Box::new);
    result.design = Some(eval.design);
}

/// `design` and `emits` in the form the commands build ([`CompileResult::into_machine`]), for a frontend that
/// has an evaluated design and no [`CompileResult`].
pub fn machine_form(
    design: &crate::ir::Design,
    emits: &[crate::eval::EmittedDeliverable],
) -> (crate::ir::Design, Vec<crate::eval::EmittedDeliverable>) {
    match crate::taken_apart::listed(design, emits) {
        Some(listed) => (listed.design, listed.emits),
        None => (design.clone(), emits.to_vec()),
    }
}

/// Run every kernel-free `Phase::Check` pass over an evaluated [`crate::ir::Design`],
/// appending diagnostics to `diagnostics` and returning the deferred obligation count.
///
/// Shared by the native `.datum` compiler and external frontends (such as `datum-py`)
/// so every design goes through the exact same static checks.
pub fn check_evaluated_design(
    design: &crate::ir::Design,
    emits: &[crate::eval::EmittedDeliverable],
    program: &Program,
    project: Option<&crate::naming::LoadedProject>,
    diagnostics: &mut Vec<Diagnostic>,
) -> usize {
    check_evaluated_design_inner(design, emits, program, project, diagnostics).0
}

fn check_evaluated_design_inner(
    source: &crate::ir::Design,
    source_emits: &[crate::eval::EmittedDeliverable],
    program: &Program,
    project: Option<&crate::naming::LoadedProject>,
    diagnostics: &mut Vec<Diagnostic>,
) -> (usize, Option<crate::taken_apart::Listed>) {
    // The checks read the machine; what the author wrote about its parts is asked of the source.
    let listed = crate::taken_apart::listed(source, source_emits);
    let machine = listed.as_ref().filter(|listed| !listed.apart.is_empty());
    let (design, emits) = match machine {
        Some(machine) => (&machine.design, &machine.emits[..]),
        None => (source, source_emits),
    };
    let roots: Vec<crate::ir::ShapeId> = emits.iter().filter_map(|e| e.shape).collect();
    if !source.stated_orders.is_empty() {
        let mut owners = std::collections::BTreeSet::new();
        for &root in &roots {
            let graph = crate::assembly::build_graph_for(design, root);
            if let Some(shape) = design.shapes.get(root.0) {
                if let Err((why, at)) = crate::insertion::validate_steps(design, &graph, shape.span)
                {
                    diagnostics.push(Diagnostic::error(why, at).with_code("E0616"));
                }
            }
            for &id in &graph.groups {
                let order = design.stated_orders.iter().find(|o| o.root == id);
                if order.is_none() {
                    continue;
                }
                let mut original = design
                    .written
                    .as_ref()
                    .and_then(|w| w.from.get(&id))
                    .copied()
                    .unwrap_or(id);
                while let Some(shape) = source.shapes.get(original.0) {
                    if source.manufacturing.assemblies.contains(&original) {
                        break;
                    }
                    let Some(&next) = shape.grouped().first().filter(|&&s| s < original) else {
                        break;
                    };
                    original = next;
                }
                owners.insert(original);
            }
        }
        for order in source
            .stated_orders
            .iter()
            .filter(|o| !owners.contains(&o.root))
        {
            if let Some(shape) = source.shapes.get(order.root.0) {
                diagnostics.push(
                    Diagnostic::error(
                        "this stated order has no owning assembly in the emitted machine",
                        shape.span,
                    )
                    .with_code("E0617"),
                );
            }
        }
    }
    let check = crate::check::check_design_for_roots(design, roots.iter().copied());
    let deferred_obligations = check.deferred_obligations;
    diagnostics.extend(check.diagnostics);

    // Manufacturing validity (E0702, E0708): native `.datum` runs this at eval end;
    // re-checking here (deduplicated) guarantees external frontends reject steel-in-FDM
    // and unprintable FDM settings with the exact same E-codes.
    let of_parts = (listed.as_ref()).map(|listed| listed.design.resolver_without(&listed.replaced));
    let resolvers = (&source.manufacturing_resolver(), of_parts.as_ref());
    for d in crate::part_settings::unmakeable(source, listed.as_ref(), resolvers) {
        if !diagnostics.contains(&d) {
            diagnostics.push(d);
        }
    }

    // Located-interface consistency (kernel-free): a mate frame that cannot be
    // carried into its member (E0364) or a redundant located connector whose frames
    // do not coincide in the solved pose (E0365) is rejected by `check` itself.
    {
        let graph = crate::assembly::build_graph(design);
        let (solved, pose) = crate::assembly::solve_with_pose(design, &graph);
        let refused = crate::assembly::connector_frame_diagnostics(design, &graph, &solved);
        // The poses of the machines with a loop that nothing here refuses.
        let is_open = |solved: &crate::assembly::SolveResult, refused: &[Diagnostic]| {
            !solved.redundant_connectors.is_empty()
                && refused
                    .iter()
                    .all(|d| d.severity != crate::diag::Severity::Error)
        };
        let mut stand = Vec::new();
        if is_open(&solved, &refused) {
            stand.push((&graph, pose));
        }
        diagnostics.extend(refused);
        // B4: with several `emit`s, an EARLIER deliverable's located connectors are
        // checked in its own graph too (the root graph above is the last one's); a
        // diagnostic two deliverables share is reported once.
        let graphs = crate::joint::deliverable_graphs(design, &roots);
        let wrong = crate::position::wrong_places(design, &roots);
        diagnostics.extend(wrong);
        let mut checked = vec![(&graph, solved)];
        for g in &graphs {
            if checked.iter().any(|(c, _)| *c == g) {
                continue;
            }
            let (solved, pose) = crate::assembly::solve_with_pose(design, g);
            let refused = crate::assembly::connector_frame_diagnostics(design, g, &solved);
            if is_open(&solved, &refused) {
                stand.push((g, pose));
            }
            for d in refused {
                if !diagnostics.contains(&d) {
                    diagnostics.push(d);
                }
            }
            checked.push((g, solved));
        }
        // A pose the source leaves open (W0773, W0776): once for a joint, whichever of the emitted
        // machines hold it.
        let mut told: Vec<(usize, Option<String>)> = Vec::new();
        stand.retain(|(g, _)| roots.is_empty() || graphs.contains(g));
        let machines = match roots.is_empty() {
            true => std::slice::from_ref(&graph),
            false => &graphs[..],
        };
        let stands = joint_stands(design, machines, &stand);
        for (g, pose) in &stand {
            for (joint, d) in crate::mechanism::unsaid(design, g, pose, &stands) {
                let of = (joint, d.code.clone());
                if !told.contains(&of) {
                    told.push(of);
                    diagnostics.push(d);
                }
            }
        }
        // A part whose place in a stack of plates is not known (W0370).
        let unplaced = crate::stack_height::warnings(design, machines);
        diagnostics.extend(unplaced);
        // A connector that seats no part of its deliverable, or cannot say which (E0336 to E0338).
        let [not_followed, on_one_part] = crate::seating::diagnostics(design, &roots, &checked);
        for d in not_followed {
            if !diagnostics.contains(&d) {
                diagnostics.push(d);
            }
        }
        // A missing chain stays an error even if an un-emitted inferred assembly
        // contains it. A purchased-only entry has no emitted geometry graph.
        let emitted_graphs = if roots.is_empty() {
            &[][..]
        } else {
            &graphs[..]
        };
        for d in crate::ride::emitted_diagnostics(design, emitted_graphs) {
            if !diagnostics.contains(&d) {
                diagnostics.push(d);
            }
        }
        // A `rack_drive` no emitted deliverable couples (its `rail_along` and `pivot` in no
        // one emitted assembly together) is E0526, never skipped.
        for d in crate::mechanism::split_drive_diagnostics(design, emitted_graphs) {
            if !diagnostics.contains(&d) {
                diagnostics.push(d);
            }
        }
        let geared = |g| crate::spring_statics::geared_diagnostic(design, g);
        let geared: Vec<_> = emitted_graphs.iter().filter_map(geared).collect();
        let split = crate::mechanism::gears::split_diagnostics(design, emitted_graphs);
        for d in split.into_iter().chain(geared) {
            if !diagnostics.contains(&d) {
                diagnostics.push(d);
            }
        }
        // Mechanism joints (pivot / slide / rail / rest): the kernel-free fit warnings.
        diagnostics.extend(crate::mechanism::check_diagnostics(design));
        // Printed screws: which part turns, when the declaration looks like the wrong one
        // (W0772, a hint only).
        if !source.screws.is_empty() {
            let graphs = crate::joint::deliverable_graphs(design, &roots);
            diagnostics.extend(crate::mechanism::screw_turning_hints(design, &graphs));
        }
        if !source.joints.is_empty() {
            diagnostics.extend(crate::joint::analytic_diagnostics(design, &graphs));
        }
        // Dovetails: the analytic proofs (cannot pull apart, the fit, the tail's strength,
        // printable) with each half's resolved tolerance, material and print orientation;
        // the measured ones run in `datum assembly`.
        if !source.dovetails.is_empty() {
            let graphs = crate::joint::deliverable_graphs(design, &roots);
            diagnostics.extend(crate::dovetail::analytic_diagnostics(design, &graphs));
        }
        // A connector with a side in no deliverable is dropped by every graph
        // (`crate::unjoined`, E0368 / W0368). A connector whose own proof already rejected it
        // at the same call (a joint's E0723, a dovetail's E0794) keeps that more specific
        // error alone. The same for a connector with both sides on one part (E0339).
        let orphans = crate::unjoined::unjoined(design, &roots).diagnostics;
        for d in orphans.into_iter().chain(on_one_part) {
            let reported = diagnostics.iter().any(|e| {
                (e.severity == crate::diag::Severity::Error || e.code == d.code) && e.span == d.span
            });
            if !reported {
                diagnostics.push(d);
            }
        }
    }

    // --- Phase: Check / part names ---
    // LANGUAGE.md §7.5: every name names one distinct part, follows the project's
    // convention and agrees with its registry (kernel-free).
    diagnostics.extend(crate::naming::check_design(source, program, project));

    // --- Phase: Check / DFM ---
    // Design-for-manufacture obligations (buildability pillar): measure each
    // emitted deliverable against its DECLARED process and reject an
    // unmanufacturable part (v1: a too-thin bored-cylinder wall) with a localized
    // E-code. Runs in the same `Check` phase as the static composition checks, so
    // `datum check`/`datum build` both honor it via `result.accepted()`. It reads
    // the effective per-emit process from `result.emits` (set above) and traverses
    // the evaluated IR deterministically.
    diagnostics.extend(crate::dfm::check_dfm(design, emits));

    (deferred_obligations, listed)
}

/// Run the full M0 pipeline (lex → check). Convenience wrapper.
pub fn compile(source: &str) -> CompileResult {
    compile_up_to(source, Phase::Check)
}

/// [`compile`] with the printer calibration `calibration` (LANGUAGE.md §11.4).
pub fn compile_calibrated(
    source: &str,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    compile_up_to_calibrated(source, Phase::Check, &BTreeMap::new(), calibration)
}

// ---------------------------------------------------------------------------
// Module-aware entry points (LANGUAGE v2): compile a FILE or a DIRECTORY.
// ---------------------------------------------------------------------------

/// Compile a `.datum` FILE or a MODULE DIRECTORY through the full pipeline
/// (LANGUAGE v2).
///
/// Loads the entry (a single file is a self-contained module; a directory loads
/// all its `.datum` files into one shared scope) and every module it `import`s,
/// FLATTENS them into one program + combined source ([`crate::module::load`]),
/// then runs typeck → eval → check exactly as the single-source path does. The
/// returned [`CompileResult::source`] is the combined source the diagnostics index
/// into — the CLI renders against it.
pub fn compile_path(entry: &Path) -> CompileResult {
    let empty = BTreeMap::new();
    compile_path_up_to_with_overrides(entry, Phase::Check, &empty)
}

/// Compile a FILE or DIRECTORY with top-level argument OVERRIDES applied to
/// `main`'s emitted calls (the optimizer recompile hook over a module). See
/// [`compile_path`] and [`compile_with_overrides`].
pub fn compile_path_with_overrides(
    entry: &Path,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_path_up_to_with_overrides(entry, Phase::Check, overrides)
}

/// The module-aware driver: load + flatten the module graph, then run the shared
/// semantic phases (typeck → eval → check) up to `up_to` with `overrides`.
///
/// A load/resolution error (cyclic import, a missing module, a private name used
/// across a boundary, a duplicate symbol) is surfaced exactly like a parse error:
/// it short-circuits before typeck and is reported with a caret against the
/// combined source. Determinism is inherited from the loader (sorted file order).
pub fn compile_path_up_to_with_overrides(
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_path_up_to_calibrated(entry, up_to, overrides, &None)
}

/// [`compile_path_up_to_with_overrides`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_path_up_to_calibrated(
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    compile_loaded(
        crate::module::load(entry),
        entry,
        up_to,
        overrides,
        calibration,
    )
}

/// [`compile_path_up_to_calibrated`] of the module `loaded` from `entry`: what a caller
/// changed in it ([`crate::tune::apply`]) meets every check of the source on disk.
pub fn compile_loaded(
    loaded: crate::module::LoadedModule,
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    compile_module(loaded, entry, up_to, overrides, calibration, None)
}

/// [`compile_loaded`] through the full pipeline, with the joint values of `joints` in place of
/// the positions the source gives, and [`CompileResult::joints`] telling what the design's
/// joints are ([`crate::joints`]).
pub fn compile_loaded_with_joints(
    loaded: crate::module::LoadedModule,
    entry: &Path,
    joints: &JointRequest,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let overrides = BTreeMap::new();
    compile_module(
        loaded,
        entry,
        Phase::Check,
        &overrides,
        calibration,
        Some(joints),
    )
}

fn compile_module(
    loaded: crate::module::LoadedModule,
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
    joints: Option<&JointRequest>,
) -> CompileResult {
    let mut result = CompileResult {
        program: loaded.program,
        source: loaded.source,
        diagnostics: loaded.diagnostics,
        files: loaded.files,
        contexts: loaded.contexts,
        asset_paths: loaded.asset_paths,
        module_paths: loaded.module_paths,
        calibration: calibration.clone(),
        ..CompileResult::default()
    };
    // The loader has done lex + parse + flatten. Treat that as having reached the
    // Parse phase; a load error (or a requested early stop) short-circuits.
    result.reached = Some(Phase::Parse);
    if up_to == Phase::Lex || up_to == Phase::Parse || result.has_errors() {
        return result;
    }
    // The project file + name registry (LANGUAGE.md §7.5), for the full pipeline only.
    // Their own errors are reported AFTER the design's, so a broken project file never
    // hides the design's diagnostics.
    let mut project_diags = Vec::new();
    if up_to == Phase::Check {
        if let Some((project, diags)) =
            crate::naming::load_project(entry, &mut result.source, &mut result.files)
        {
            result.project = Some(project);
            project_diags = diags;
        }
    }
    run_semantic_phases(&mut result, up_to, overrides, joints);
    result.diagnostics.extend(project_diags);
    result
}

/// Compile `entry` (a file or directory) through the full pipeline with ONE extra
/// in-memory file joined to the entry module as a sibling
/// ([`crate::module::load_with_sibling`]). `datum configure` uses it to
/// compile-check a generated wrapper against the module it will be saved into.
pub fn compile_path_with_sibling(entry: &Path, sibling: &Path, text: &str) -> CompileResult {
    compile_path_with_sibling_calibrated(entry, sibling, text, &None)
}

/// [`compile_path_with_sibling`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_path_with_sibling_calibrated(
    entry: &Path,
    sibling: &Path,
    text: &str,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let loaded = crate::module::load_with_sibling(entry, sibling, text);
    let mut result = CompileResult {
        program: loaded.program,
        source: loaded.source,
        diagnostics: loaded.diagnostics,
        files: loaded.files,
        contexts: loaded.contexts,
        asset_paths: loaded.asset_paths,
        module_paths: loaded.module_paths,
        calibration: calibration.clone(),
        ..CompileResult::default()
    };
    result.reached = Some(Phase::Parse);
    if result.has_errors() {
        return result;
    }
    run_semantic_phases(&mut result, Phase::Check, &BTreeMap::new(), None);
    result
}

/// Run the module-aware pipeline up to a chosen [`Phase`] (no overrides).
pub fn compile_path_up_to(entry: &Path, up_to: Phase) -> CompileResult {
    let empty = BTreeMap::new();
    compile_path_up_to_with_overrides(entry, up_to, &empty)
}

/// What a recompile-driven consumer (the optimizer) was handed: a bare SOURCE
/// string, or a module ENTRY path (a file or a directory). Both lower through the
/// same overrides-aware pipeline; this lets the optimizer vary a `main` argument
/// and recompile WHETHER the input is a single file or a multi-file module,
/// without itself knowing about the module loader.
#[derive(Clone, Copy, Debug)]
pub enum CompileInput<'a> {
    /// A single source string (the v2 single-file / embedded-test case).
    Source(&'a str),
    /// A module entry on disk — a `.datum` file or a module directory.
    Path(&'a Path),
    /// A module entry on disk built with its printer calibration (LANGUAGE.md §11.4), as
    /// `datum build` builds it: what `datum optimize` recompiles.
    CalibratedPath(&'a Path, &'a crate::calibration::Calibration),
}

impl<'a> CompileInput<'a> {
    /// Compile this input (source or module path) with `overrides` applied, through
    /// the full pipeline. The optimizer's single recompile primitive.
    pub fn compile_with_overrides(self, overrides: &BTreeMap<String, Quantity>) -> CompileResult {
        match self {
            CompileInput::Source(s) => compile_with_overrides(s, overrides),
            CompileInput::Path(p) => compile_path_with_overrides(p, overrides),
            CompileInput::CalibratedPath(p, calibration) => {
                compile_path_up_to_calibrated(p, Phase::Check, overrides, calibration)
            }
        }
    }
}

/// Run the full pipeline (lex → check) with top-level `param` OVERRIDES applied.
/// The optimizer's recompile entry point (Milestone 5); see
/// [`compile_up_to_with_overrides`].
pub fn compile_with_overrides(
    source: &str,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_up_to_with_overrides(source, Phase::Check, overrides)
}

/// Metadata for a single formal parameter of a `.datum` function.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParamMeta {
    pub name: String,
    pub type_str: String,
    pub has_default: bool,
    pub default_str: Option<String>,
    /// Whether this parameter is a lowered module `context` parameter (keyword-only).
    pub is_context: bool,
    pub doc: Option<String>,
}

/// Metadata for a `.datum` function declaration.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FnMeta {
    /// Entry-module function name.
    pub name: String,
    /// Internal symbol in [`LoadedModule::program`].
    pub symbol: String,
    pub is_pub: bool,
    pub is_main: bool,
    pub doc: Option<String>,
    pub params: Vec<ParamMeta>,
    pub return_type_str: String,
}

/// Metadata for a module-level `context` declaration.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContextMeta {
    pub name: String,
    pub type_str: String,
    pub default_str: String,
    pub doc: Option<String>,
    pub readers: Vec<String>,
}

/// A loaded, flattened, context-lowered, and typechecked `.datum` module ready for
/// introspection and direct function evaluation without requiring `fn main`.
#[derive(Clone, Debug)]
pub struct LoadedModule {
    /// Filesystem path the module was loaded from, if loaded from disk.
    pub path: Option<std::path::PathBuf>,
    /// Display name (the entry path or an in-memory buffer name like `"<datum>"`).
    pub name: String,
    /// Flattened, context-lowered AST ready for evaluation.
    pub program: Arc<Program>,
    /// Source map covering every loaded file for localized diagnostic rendering.
    pub source_map: crate::diag::SourceMap,
    /// Diagnostics from loading, lexing, parsing, doc comments, context lowering,
    /// and typechecking.
    pub diagnostics: Vec<Diagnostic>,
    /// Entry-module functions (excluding synthesized context default helpers), in
    /// declaration order.
    pub functions: Vec<FnMeta>,
    /// Entry-module `context` declarations, in declaration order.
    pub contexts: Vec<ContextMeta>,
    /// Printer calibration applied during evaluation (defaults to `None`).
    pub calibration: crate::calibration::Calibration,
    /// The files it was loaded from.
    pub made_from: MadeFrom,
}

impl LoadedModule {
    /// Load, flatten, context-lower, and typecheck a `.datum` file or module directory
    /// without requiring `fn main`.
    pub fn from_path(entry: &Path) -> Self {
        let name = entry.display().to_string();
        let raw = crate::module::load(entry);
        let mut diagnostics = raw.diagnostics;
        let has_load_errors = diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error);
        if !has_load_errors {
            let typeck = crate::typeck::check_program(&raw.program);
            diagnostics.extend(typeck.diagnostics);
        }
        let source_map = crate::diag::SourceMap::new(name.clone(), raw.source, raw.files);
        let functions = extract_fn_metas(&raw.program, &source_map);
        let contexts = extract_context_metas(&raw.program, &raw.contexts);
        let program = Arc::new(raw.program);
        LoadedModule {
            path: Some(entry.to_path_buf()),
            name,
            program: Arc::clone(&program),
            source_map,
            diagnostics,
            functions,
            contexts,
            calibration: None,
            made_from: MadeFrom::entry(entry, &raw.module_paths, &raw.asset_paths, program),
        }
    }

    /// Lex, parse, context-lower, and typecheck in-memory `.datum` source without
    /// requiring `fn main`.
    pub fn from_source(source: &str, name: &str) -> Self {
        let mut diagnostics = Vec::new();
        let lexed = crate::lexer::lex(source);
        diagnostics.extend(lexed.errors);
        let toks = crate::doc::toks(&lexed.tokens);
        let parsed = crate::parser::parse(lexed.tokens, source.len());
        let mut program = parsed.program;
        diagnostics.extend(parsed.errors);
        diagnostics.extend(crate::doc::attach(&mut program, &toks, &lexed.comments));

        let mut context_infos = Vec::new();
        let has_front_errors = diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error);
        if !has_front_errors {
            let report = crate::context::lower(&mut program);
            diagnostics.extend(report.diagnostics);
            context_infos = report.contexts;
        }
        let has_ctx_errors = diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error);
        if !has_ctx_errors {
            let typeck = crate::typeck::check_program(&program);
            diagnostics.extend(typeck.diagnostics);
        }

        let source_map = crate::diag::SourceMap::single(name, source);
        let functions = extract_fn_metas(&program, &source_map);
        let contexts = extract_context_metas(&program, &context_infos);
        LoadedModule {
            path: None,
            name: name.to_string(),
            program: Arc::new(program),
            source_map,
            diagnostics,
            functions,
            contexts,
            calibration: None,
            made_from: MadeFrom::default(),
        }
    }

    /// Whether loading, parsing, context lowering, or typechecking produced any hard error.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// Whether this module declares `fn main`.
    pub fn has_main(&self) -> bool {
        self.functions.iter().any(|f| f.is_main)
    }

    /// Look up a function's metadata by entry-module name.
    pub fn function(&self, name: &str) -> Option<&FnMeta> {
        self.functions.iter().find(|f| f.name == name)
    }

    /// All `pub fn` declarations in this module, in declaration order.
    pub fn public_functions(&self) -> Vec<&FnMeta> {
        self.functions.iter().filter(|f| f.is_pub).collect()
    }

    /// Evaluate any named function in this module directly with typed arguments,
    /// replayable shape/part arguments, and optional context overrides.
    pub fn call(&self, call: &crate::eval::CallReplay) -> crate::eval::FnCallResult {
        if self.has_errors() {
            return crate::eval::FnCallResult {
                value: None,
                design: crate::ir::Design::default(),
                emits: Vec::new(),
                default_process: None,
                diagnostics: self.diagnostics.clone(),
            };
        }
        crate::eval::evaluate_fn_call_calibrated(
            &self.program,
            call,
            crate::eval::DEFAULT_FUEL,
            &self.calibration,
        )
    }

    /// Evaluate `fn main` (if present) through `Phase::Check` with optional argument overrides.
    pub fn eval_main(&self, overrides: &BTreeMap<String, Quantity>) -> CompileResult {
        let mut result = CompileResult {
            program: Program::clone(&self.program),
            diagnostics: self.diagnostics.clone(),
            reached: Some(Phase::Typeck),
            source: self.source_map.text.clone(),
            files: self.source_map.files.clone(),
            calibration: self.calibration.clone(),
            ..CompileResult::default()
        };
        if result.has_errors() {
            return result;
        }
        let (eval, _) = crate::eval::evaluate_entry_with_joints(
            &result.program,
            overrides,
            &result.calibration,
            None,
        );
        result.diagnostics.extend(eval.diagnostics);
        result.emits = eval.emits;
        result.default_process = eval.default_process;
        result.reached = Some(Phase::Eval);
        if result.has_errors() {
            return result;
        }
        let (deferred_obligations, listed) = check_evaluated_design_inner(
            &eval.design,
            &result.emits,
            &result.program,
            result.project.as_ref(),
            &mut result.diagnostics,
        );
        result.deferred_obligations = deferred_obligations;
        result.reached = Some(Phase::Check);
        result.listed = listed.map(Box::new);
        result.design = Some(eval.design);
        result
    }
}

/// Convenience wrapper for [`LoadedModule::from_path`].
pub fn load_module_path(entry: &Path) -> LoadedModule {
    LoadedModule::from_path(entry)
}

/// Convenience wrapper for [`LoadedModule::from_source`].
pub fn load_module_source(source: &str, name: &str) -> LoadedModule {
    LoadedModule::from_source(source, name)
}

fn extract_fn_metas(program: &Program, source_map: &crate::diag::SourceMap) -> Vec<FnMeta> {
    let mut out = Vec::new();
    for item in program {
        let crate::ast::Item::Fn(f) = item else {
            continue;
        };
        // Skip synthesized `context#*` helper functions and imported modules' mangled functions.
        if crate::context::default_fn_context(&f.name.node).is_some()
            || crate::module::is_imported_symbol(&f.name.node)
        {
            continue;
        }
        let params = f
            .params
            .iter()
            .map(|p| ParamMeta {
                name: p.name.node.clone(),
                type_str: crate::context::type_text(&p.ty),
                has_default: p.has_default(),
                default_str: p.default.as_ref().map(|d| {
                    if p.context {
                        // Look up the human-readable context default expression if available.
                        program
                            .iter()
                            .find_map(|it| match it {
                                crate::ast::Item::Context(c)
                                    if c.module.is_empty() && c.name.node == p.name.node =>
                                {
                                    Some(crate::pretty::format_expr(&c.default))
                                }
                                _ => None,
                            })
                            .unwrap_or_else(|| crate::pretty::format_expr(d))
                    } else {
                        crate::pretty::format_expr(d)
                    }
                }),
                is_context: p.context,
                doc: p.doc.clone(),
            })
            .collect();
        let return_type_str = f
            .ret
            .as_ref()
            .map(crate::context::type_text)
            .unwrap_or_else(|| "()".to_string());
        out.push(FnMeta {
            name: f.name.node.clone(),
            symbol: f.name.node.clone(),
            is_pub: f.vis.is_public(),
            is_main: f.is_main(),
            doc: extract_leading_fn_doc(source_map, f.span),
            params,
            return_type_str,
        });
    }
    out
}

fn extract_context_metas(
    program: &Program,
    infos: &[crate::context::ContextInfo],
) -> Vec<ContextMeta> {
    let mut out = Vec::new();
    for item in program {
        let crate::ast::Item::Context(c) = item else {
            continue;
        };
        if !c.module.is_empty() {
            continue;
        }
        let info = infos
            .iter()
            .find(|ci| ci.module.is_empty() && ci.name == c.name.node);
        out.push(ContextMeta {
            name: c.name.node.clone(),
            type_str: crate::context::type_text(&c.ty),
            default_str: info
                .map(|ci| ci.default_text.clone())
                .unwrap_or_else(|| crate::pretty::format_expr(&c.default)),
            doc: c.doc.clone(),
            readers: info
                .map(|ci| {
                    ci.readers
                        .iter()
                        .filter(|r| !crate::module::is_imported_symbol(r))
                        .cloned()
                        .collect()
                })
                .unwrap_or_default(),
        });
    }
    out
}

/// Extract contiguous leading `///` doc-comment lines immediately preceding `span`.
fn extract_leading_fn_doc(
    source_map: &crate::diag::SourceMap,
    span: crate::span::Span,
) -> Option<String> {
    let (_, file_text, local) = source_map.locate(span);
    let prefix = file_text.get(..local.start.min(file_text.len()))?;
    let nl = prefix.rfind('\n')?;
    let before = &prefix[..nl];
    let mut lines: Vec<&str> = Vec::new();
    for raw_line in before.rsplit('\n') {
        let trimmed = raw_line.trim();
        let Some(rest) = trimmed.strip_prefix("///") else {
            break;
        };
        if rest.starts_with('/') {
            break;
        }
        lines.push(rest.trim());
    }
    lines.reverse();
    let non_empty: Vec<&str> = lines.into_iter().filter(|l| !l.is_empty()).collect();
    (!non_empty.is_empty()).then(|| non_empty.join("\n"))
}

/// By joint the coordinate it has in `machines`, the emitted ones: as `stand` has it for one that
/// was solved with a loop, else at its position or as it is drawn.
fn joint_stands(
    design: &crate::ir::Design,
    machines: &[crate::assembly::AssemblyGraph],
    stand: &[(
        &crate::assembly::AssemblyGraph,
        crate::mechanism::PoseSolution,
    )],
) -> Vec<Option<f64>> {
    let mut stands = vec![None; design.slot_count()];
    for g in machines {
        let solved = stand.iter().find(|(of, _)| *of == g);
        let joints =
            (g.edges.iter()).filter_map(|e| design.connectors.get(e.connector)?.kind.mech_joint());
        for j in joints {
            for slot in design.motion_slots(j) {
                let motion = design.motion_ref(slot);
                let drawn = || design.motion_coordinate(slot).at.unwrap_or(0.0);
                let coords =
                    solved.and_then(|(_, pose)| pose.coords.get(j)?.get(motion.component).copied());
                stands[slot].get_or_insert_with(|| coords.unwrap_or_else(drawn));
            }
        }
    }
    stands
}
