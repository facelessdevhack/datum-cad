//! The `datum` command-line compiler driver.
//!
//! Milestone 0 (zero OCCT): drive the full front end — lex → parse → typeck →
//! evaluate → static composition checks — over a `.datum` source file, and
//! render any diagnostics with `ariadne` (carets under the offending source).
//!
//! Subcommands:
//! - `datum check <FILE>` — compile and report. On success prints
//!   `OK: <part> compiled; N obligation(s) deferred to post-build` and exits `0`;
//!   on failure renders all diagnostics and exits `1`.
//! - `datum build <FILE>` — compile, lower to a real OCCT b-rep, and export by the
//!   `-o` extension (`.stl`/`.step`). After a successful build it ALSO discharges
//!   the deferred obligations against the built geometry (Milestone 2): each is
//!   reported PASS / FAIL / INDETERMINATE with a measured-vs-required caret, and a
//!   hard FAIL makes the command exit nonzero. The exported file is still written.
//! - `datum verify <FILE>` — compile and discharge obligations only (no export):
//!   build the geometry, MEASURE it, report per-obligation, exit nonzero on a hard
//!   FAIL.
//! - `datum export <FILE> -o <DIR>` — PER-PART export: every fabricated part (each
//!   single-part deliverable, each leaf member of an assembly deliverable, each custom
//!   panel-mount nut solid) as its own
//!   `<part>.step` + `<part>.stl` in `<DIR>`, plus one `<deliverable>.3mf` of each
//!   deliverable's 3-D printed parts (see [`part_export`], [`threemf`]), then the same
//!   obligation discharge as `build`.
//! - `datum bom <FILE>` — emit a deterministic BILL OF MATERIALS of the design's
//!   purchasable standard parts (grouped, counted, sorted). Exit 0 on success (an
//!   empty BOM is still success); 1 if rejected at compile time; 2 on a missing file.
//! - `datum inspect <PATH>` — measure a geometry file (STEP / STL) or a design's built
//!   deliverables: bodies, `--section` curves, `--ray` crossings, `--thread` fits and
//!   screw / hole pairs (see [`inspect`]).
//! - `datum calibrate coupon -o <coupon.datum> --size M8 …` — write the marked printed-thread
//!   test coupon (see [`calibrate`]).
//! - `datum lookup <PATH> --at x,y,z` — what lies at a point: the part, the construction
//!   step and source line that made the surface there (see [`display`]).
//! - `datum lex <FILE>` — print the token stream (front-end debugging).
//!
//! Exit codes:
//! - `0` — accepted (and, where obligations are discharged, every one was
//!   MEASURED and none hard-fails);
//! - `1` — rejected with hard errors OR an obligation hard-fails (a real
//!   violation against the built geometry);
//! - `2` — usage / I/O problems (e.g. file not found, a bad output extension);
//! - `3` — INDETERMINATE: an obligation could NOT be measured (geometry build
//!   failed, or the no-OCCT path cannot measure), so the design was never
//!   verified. Distinct from `1` so CI never green-lights an unmeasured design
//!   and can also tell "violated" (`1`) apart from "unmeasured" (`3`).
//!
//! Malformed *input* never panics — it is always reported as diagnostics.

use clap::{Parser, Subcommand};
use datum_core::diag::SourceMap;
use datum_core::pipeline::CompileResult;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

mod bodies;
mod calibrate;
mod configure;
mod display;
mod fusion_push;
mod fusion_sync;
mod gaps;
mod gate_cache;
mod help;
mod imported_files;
mod inspect;
mod laser;
mod machine;
mod mcp;
mod memory;
mod motion;
mod mounting_pose;
mod names;
mod param_export;
mod part_export;
mod phases;
#[cfg(feature = "occt")]
mod plan_view;
mod quiet;
mod report;
mod requirements;
mod serve;
mod simulate;
mod sources;
mod spring_report;
mod threemf;
mod verdict_cache;
mod web_assets;
mod writes;

use requirements::Within;

/// Exit code `3` — INDETERMINATE: an obligation could not be MEASURED (the
/// geometry build failed, or the kernel-free path cannot measure), so the design
/// was never verified. Distinct from `1` (a measured hard FAIL / rejected) so CI
/// can tell an unmeasured design apart from a violated one and never green-light
/// either. Used by `datum verify` / `datum build`.
pub(crate) const EXIT_INDETERMINATE: u8 = 3;

/// datum cad — a compiler-style CAD DSL (compile, check, build, export).
#[derive(Parser, Debug)]
#[command(name = "datum", version = gate_cache::DATUM_VERSION, about, disable_help_subcommand = true)]
struct Cli {
    #[command(subcommand)]
    command: Command,

    /// The DEFAULT printer of the design's `datum-printer.toml` (LANGUAGE.md §11.4): it
    /// prints every part whose source names no printer (`fdm { printer: … }`), over the
    /// project's `[printer] default`. For `datum calibrate record`: the printer to record.
    #[arg(long, global = true, value_name = "ID")]
    printer: Option<String>,
}

/// `--printed-threads` of `build` / `export` / `assembly` / `fusion-push` (set once in `main`):
/// CAD exchange files carry the printed thread geometry instead of the ISO 68-1 basic thread
/// (LANGUAGE.md §11.4).
static PRINTED_THREADS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether this run writes the PRINTED thread geometry into STEP files and the Fusion export.
pub(crate) fn printed_threads() -> bool {
    PRINTED_THREADS.load(std::sync::atomic::Ordering::Relaxed)
}

/// The ISO export view of `design` for a STEP / the Fusion export of this run
/// (`printed_thread::iso_export_view`): `Ok(None)` with `--printed-threads` or when no thread
/// changes. `Err`: a thread the view cannot rewrite (an `E0517` diagnostic; nothing may be
/// written).
pub(crate) fn step_thread_view(
    design: &datum_core::ir::Design,
) -> Result<Option<datum_core::printed_thread::IsoView>, Vec<datum_core::Diagnostic>> {
    if printed_threads() {
        return Ok(None);
    }
    datum_core::printed_thread::iso_export_view(design).map_err(|why| {
        vec![datum_core::Diagnostic::error(
            format!(
                "cannot write the ISO 68-1 thread into the STEP: {why} — write the printed \
                 thread with `--printed-threads`"
            ),
            datum_core::Span::new(0, 0),
        )
        .with_code("E0517")]
    })
}

/// `", ISO 68-1 threads"` / `", printed threads"` when the STEP of `root` (the whole design:
/// `None`) holds a printed thread, else nothing — the report line of a STEP.
pub(crate) fn thread_note(
    design: &datum_core::ir::Design,
    root: Option<datum_core::ir::ShapeId>,
) -> String {
    let threads: std::collections::BTreeSet<datum_core::ir::ShapeId> =
        design.threads.iter().map(|t| t.shape).collect();
    let holds = match root {
        Some(r) => datum_core::printed_thread::reaches(design, r, &threads),
        None => !threads.is_empty(),
    };
    if holds {
        format!(", {}", step_thread_words())
    } else {
        String::new()
    }
}

/// How a report line names the thread geometry a STEP carries.
pub(crate) fn step_thread_words() -> &'static str {
    if printed_threads() {
        "printed threads"
    } else {
        "ISO 68-1 threads"
    }
}

/// `--printer` (set once in `main`, read by every compile: [`load_calibration`]).
static PRINTER: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();

/// The `--printer` of this run.
pub(crate) fn printer_flag() -> Option<&'static str> {
    PRINTER.get().and_then(|p| p.as_deref())
}

/// The printer calibration that governs `file` (LANGUAGE.md §11.4): the nearest
/// `datum-printer.toml` walking up to the repository root, its default printer chosen by
/// `--printer` over datum.toml's `[printer] default` over the only printer. A `--printer` that
/// names no printer is a usage error: printed, and the process exits `2`. A broken file or
/// project default is returned as its diagnostics (with their own source).
pub(crate) fn load_calibration(file: &Path) -> datum_core::calibration::discover::Loaded {
    let loaded = read_calibration(file);
    if let Some(msg) = &loaded.flag_error {
        report::error(msg);
        let _ = report::finish(ExitCode::from(2));
        std::process::exit(2);
    }
    loaded
}

/// [`load_calibration`] for a process that goes on: a `--printer` that names no printer is left in
/// `flag_error`.
pub(crate) fn read_calibration(file: &Path) -> datum_core::calibration::discover::Loaded {
    datum_core::calibration::discover::load(file, printer_flag())
}

#[derive(Subcommand, Debug)]
enum Command {
    /// What the manuals say about one name: a builtin (`datum help cylinder`), an error code
    /// (`datum help E0422`), a section of the language reference (`datum help 9.6`), a command
    /// (`datum help build`), or a short guide (`datum help quickstart`, `datum help mechanisms`).
    ///
    /// Exits 2 for a name the manuals do not know, with those close to it.
    Help {
        /// The name; for a command of a command, both words. Without one: the list of commands.
        topic: Vec<String>,

        /// Every passage that mentions it, not only the few that say most.
        #[arg(long)]
        all: bool,
    },
    /// Type-check and compose-check a .datum source file (no output produced).
    ///
    /// Runs the full M0 pipeline and statically REJECTS malformed composition
    /// with localized errors. Geometry is stubbed; obligations are generated and
    /// deferred to post-build, not discharged.
    Check {
        /// The .datum source file to compile.
        file: PathBuf,

        /// Process target to compile against (e.g. `fdm`). Recorded for the
        /// static phase; obligation discharge against it is Milestone 2.
        #[arg(long)]
        target: Option<String>,

        #[command(flatten)]
        report: report::Flags,
    },

    /// Build a .datum source file into a real solid and export it.
    ///
    /// Compiles the source (same checks as `check`), then lowers the IR to an
    /// b-rep and exports by the `-o` extension: `.stl` (mesh) or
    /// `.step`/`.stp` (b-rep). After exporting, it discharges the deferred
    /// obligations against the built geometry (Milestone 2) and exits nonzero if
    /// any hard-FAILs. With no `-o`, behaves like `check`.
    Build {
        /// The .datum source file to compile.
        file: PathBuf,

        /// Output file: .stl, .step, .stp, or .svg / .dxf for a single laser_cut plate.
        #[arg(short, long)]
        output: Option<PathBuf>,

        /// STL meshing deflection in mm: the largest distance between the mesh and the exact
        /// surface (smaller = finer). Ignored for STEP.
        #[arg(long, default_value_t = MESH_DEFLECTION_MM)]
        deflection: f64,

        /// Write text STL files. By default use binary and warn if precision requires ASCII.
        #[arg(long)]
        ascii_stl: bool,

        /// Process target to compile against (e.g. `fdm`).
        #[arg(long)]
        target: Option<String>,

        /// Skip post-build obligation discharge (export only). By default `build`
        /// discharges obligations against the built geometry.
        #[arg(long)]
        no_check_obligations: bool,

        /// Also run the FEM obligations (`safety_factor` / `max_deflection`): gmsh +
        /// FieldCraft, seconds to minutes per load case. Without it a design with FEM
        /// obligations exits 3 ("FEM obligations not run").
        #[arg(long)]
        fem: bool,

        /// Write the file even when a retained joint, spring or threaded circulation check is INDETERMINATE.
        /// A failed check exits 1 before writing.
        #[arg(long)]
        allow_indeterminate: bool,

        /// Also run the MOTION check of every `ride(...)` (as `datum simulate --motion`):
        /// a full circulation covering joint ranges, tensioner and clearance. Threaded
        /// rides require this proof before writing, with or without this flag. The
        /// other rides are checked after writing. A failure exits 1, an undecided
        /// bound exits 3.
        #[arg(long)]
        motion: bool,

        /// Write the PRINTED thread geometry (datum's pretuned thread with the printer
        /// calibration — exactly what the STL / 3MF print) into a STEP (`-o x.step`) instead of the default
        /// ISO 68-1 basic thread (no printer clearance: a STEP may be machined, a printer's fit
        /// is not the part's). STL and 3MF always carry the printed geometry; every check runs
        /// on it.
        #[arg(long)]
        printed_threads: bool,

        #[command(flatten)]
        report: report::Flags,
    },

    /// Export EVERY part as its own STL (for printing) + STEP (the B-rep solid).
    ///
    /// Compiles the source (same checks as `check`), then writes one `<part>.step` and
    /// one `<part>.stl` per fabricated part into the `-o` DIRECTORY (created if missing):
    /// each single-part deliverable (named by its `emit`), and each leaf member of an
    /// assembly deliverable (named like the assembled STEP's products: its
    /// `assembly(a, b, …)` binding, nested `br/a` → `br_a`, else `part-<i>`), plus each
    /// custom `panel_mount` nut solid (`<part> nut`), lowered in its OWN modeling frame —
    /// not its assembled pose (that is `datum assembly -o`). Names are file-system safe and de-duplicated
    /// deterministically (`-2`, `-3`, … case-insensitively). A purchased (standard-part)
    /// deliverable is skipped with a note. Each deliverable with 3-D printed parts also gets
    /// ONE `<deliverable>.3mf` holding all of them (one object per print file, in print
    /// orientation, one build item per copy) for a slicer to arrange on its beds. Every part
    /// is built before anything is
    /// written; files are staged and moved into place only when all are written, and a
    /// failure keeps nothing from the export and never loses a previous file. Files are
    /// byte-deterministic (a part's STEP equals `datum build -o <part>.step`). Like
    /// `build`, it then discharges the obligations (exit 1 on a FAIL, 3 if unmeasured).
    Export {
        /// The .datum source file (or module directory) to export.
        file: PathBuf,

        /// Output DIRECTORY (REQUIRED; created if missing). Receives `<part>.step` +
        /// `<part>.stl` per part, plus SVG and DXF cut paths for laser plates and one
        /// `<deliverable>.3mf` of its printed parts per deliverable. An existing non-directory is refused (E0508).
        #[arg(short, long)]
        output: PathBuf,

        /// STL and 3MF meshing deflection in mm: the largest distance between the mesh and the
        /// exact surface (smaller = finer; positive). Ignored for STEP.
        #[arg(long, default_value_t = MESH_DEFLECTION_MM, value_parser = parse_deflection,
              allow_hyphen_values = true)]
        deflection: f64,

        /// Write text STL files. By default use binary and warn if precision requires ASCII.
        #[arg(long)]
        ascii_stl: bool,

        /// Skip post-export obligation discharge (export only), as for `build`.
        #[arg(long)]
        no_check_obligations: bool,

        /// Also run the FEM obligations, as for `build --fem`.
        #[arg(long)]
        fem: bool,

        /// Write the file even when a retained joint, spring or threaded circulation check is INDETERMINATE.
        /// A failed check exits 1 before writing.
        #[arg(long)]
        allow_indeterminate: bool,

        /// PARAMETRIC export to another CAD program instead of per-part STEP + STL:
        /// `fusion` writes `<design>.fusion.ts` (a TypeScript script for the Fusion MCP's
        /// `MCP.ExecuteTypeScript` that rebuilds the design with its parameters as Fusion
        /// user parameters; every distinct part its own component, identical copies its
        /// occurrences at the solved poses) plus `<design>.fusion.params.ts`. The joint
        /// proofs and the obligations run BEFORE anything is written.
        #[arg(long, value_enum)]
        target: Option<param_export::ExportTarget>,

        /// With `--target`: the part function to export (`name` or `alias::name`); default
        /// the first `emit` of `fn main`.
        #[arg(long = "fn", requires = "target")]
        fn_name: Option<String>,

        /// With `--target`: pin a parameter, `--set name=value` (`datum configure`'s value
        /// syntax: `w=62.5mm`, `a=90deg`, `n=4`). Repeatable.
        #[arg(long = "set", requires = "target")]
        set: Vec<String>,

        /// With `--target`: emit ONE component alone (a component or member name), built at
        /// the origin in its own frame.
        #[arg(long, requires = "target")]
        part: Option<String>,

        /// With `--target`: refuse (exit 1, nothing written) an export that is not fully
        /// parametric — any frozen number or body, fixed pose, structural parameter or
        /// component the target could not build.
        #[arg(long, requires = "target")]
        strict: bool,

        /// With `--target`: leave the environment out — every `reference(…)` / imported
        /// member (a playing field, a bought motor) and its connectors; the parts it placed
        /// stay at their solved poses, grounded.
        #[arg(long = "no-references", requires = "target")]
        no_references: bool,

        /// With `--target`: one Fusion DOCUMENT per distinct part (built alone, like
        /// `--part`) plus assembly scripts that insert the saved parts at their solved
        /// poses — run and saved by `datum fusion-push --project`.
        #[arg(long, requires = "target", conflicts_with = "part")]
        documents: bool,

        /// With `--target`: say, for every FROZEN body (exact geometry at export, no
        /// feature history), why the construct has no parametric form, and how many faces
        /// and bytes of script data it costs (`note:` lines on stderr).
        #[arg(long = "explain-frozen", requires = "target")]
        explain_frozen: bool,

        /// With `--target`: write the scripts readable (comments, indentation) instead of
        /// minified — for debugging; a readable script may need more calls.
        #[arg(long, requires = "target")]
        readable: bool,

        /// With `--documents`: a MOTION check, `--motion name=value` (`--set`'s syntax) —
        /// datum re-solves the design at that value; a motion script moves the mechanism's
        /// driving joints there in Fusion and checks every occurrence against that solve
        /// (docs/targets/JOINTS.md §6). Repeatable.
        #[arg(long = "motion", requires = "documents")]
        motion: Vec<String>,

        /// With `--target`: export ONLY this parameter (a parameter name, or a field of a
        /// struct argument / module context: `--param hub --param c.tb`). Repeatable; every
        /// parameter not named is a constant at its value. Default: every parameter.
        #[arg(long = "param", requires = "target")]
        param: Vec<String>,

        /// With `--documents`: a PARAMETER check, `--param-check name=value` (`--set`'s
        /// syntax) — datum builds and solves the design at that value; `datum fusion-push`
        /// sets it in the PARAMETERS document, updates the parts it changes and the assembly,
        /// checks each part against datum's build and every occurrence against datum's solve
        /// there, then sets it back (docs/targets/FUSION.md §13.6). Repeatable.
        #[arg(long = "param-check", requires = "documents")]
        param_check: Vec<String>,

        /// Write the PRINTED thread geometry (datum's pretuned thread with the printer
        /// calibration — exactly what the STL / 3MF print) into the STEP files (each part's, each assembly's) and, with `--target fusion`,
        /// the Fusion export (a modeled helix solid instead of Fusion's ISO thread feature) instead of the default
        /// ISO 68-1 basic thread (no printer clearance: a STEP may be machined, a printer's fit
        /// is not the part's). STL and 3MF always carry the printed geometry; every check runs
        /// on it.
        #[arg(long)]
        printed_threads: bool,

        #[command(flatten)]
        report: report::Flags,
    },

    /// Compile and discharge obligations against built geometry (no export).
    ///
    /// Runs the full front end, lowers the IR to a real b-rep, MEASURES
    /// it, and discharges each deferred obligation: reports PASS / FAIL /
    /// INDETERMINATE with measured-vs-required and a source caret. Exits nonzero if
    /// any obligation hard-FAILs.
    Verify {
        /// The .datum source file to verify.
        file: PathBuf,

        /// Process target to verify against (e.g. `fdm`).
        #[arg(long)]
        target: Option<String>,

        /// Also run the FEM obligations (`safety_factor` / `max_deflection`): gmsh +
        /// FieldCraft. Without it a design with FEM obligations exits 3 ("FEM
        /// obligations not run").
        #[arg(long)]
        fem: bool,

        /// Also run the MOTION check of every `ride(...)` (as `datum simulate --motion`).
        #[arg(long)]
        motion: bool,

        #[command(flatten)]
        report: report::Flags,
    },

    /// Run every FEM load case (`load_case(...)`) and discharge the FEM obligations.
    ///
    /// Meshes each loaded part with gmsh and solves it with FieldCraft at two mesh sizes
    /// (the convergence gate), then prints a deterministic table — part, case, material,
    /// max von Mises, max interlayer stress, safety factor, max deflection, mesh,
    /// status (settled / mesh-limited upper bound / fixture-rim) — plus notes, the FEM
    /// obligations' PASS / FAIL / INDETERMINATE, and (last, non-deterministic) the
    /// timings. `-o DIR` writes one VTU file per case (ParaView). Exits 1 on a defective
    /// load case or a failed FEM obligation, 3 when something could not be measured
    /// (Gmsh missing, not converged, timeout), else 0.
    ///
    /// `--motion` runs the MOTION check of every `ride(...)` instead (add `--fem` for
    /// both): the chain over a complete circulation (or its proven pattern period) — each
    /// joint's tilt / twist (turn / off-axis) against its operating range, certified
    /// between samples; the tensioner's closing travel; the chord deviation; and the
    /// clearance of every moving body against the track / structure, kernel-measured and
    /// certified between samples. Exit 1 on a violation (E0757–E0759), 3 on an undecided
    /// bound (W0750). It also checks spring operating poses and certifies spring travel.
    Simulate {
        /// The .datum source file (or module directory) to simulate.
        file: PathBuf,

        /// Write `<part>-<case>.vtu` per load case into this DIRECTORY (created).
        #[arg(short, long)]
        output: Option<PathBuf>,

        /// Check ride and spring motion. Add `--fem` to run the FEM load cases too.
        #[arg(long)]
        motion: bool,

        /// With `--motion`: run the FEM load cases too.
        #[arg(long)]
        fem: bool,
    },

    /// Run a `datum export --target fusion` export in cloud Fusion and save it (optional).
    ///
    /// Sends the frozen-data scripts the main script's header lists, in order, then the
    /// main script, each as one `MCP.ExecuteTypeScript` call over the Fusion MCP server
    /// (no ~30 KB limit: nothing is retyped). A script that fails stops the run (`E0925`); a
    /// part or assembly that Fusion built differently from datum's own geometry fails the
    /// scripts' datum check (`E0926`, docs/targets/FUSION.md §12).
    /// With `--project` the built document is saved into that project of the active hub
    /// (created when missing — never by `--dry-run` or an `--into` lookup). Login:
    /// `DATUM_FUSION_TOKEN` (a bearer token for the Fusion MCP server); server:
    /// `DATUM_FUSION_MCP_URL` (default Autodesk's).
    FusionPush {
        /// The main script, `<design>.fusion.ts`.
        script: PathBuf,
        /// Push through the Fusion running on THIS machine instead of a cloud engine: turn on
        /// Preferences → General → API → Fusion MCP Server there. No login is needed; server:
        /// `DATUM_FUSION_LOCAL_URL` (default `http://127.0.0.1:27182/mcp`).
        #[arg(long, conflicts_with_all = ["session", "keep_session"])]
        local: bool,
        /// Reuse this engine session (else one is started, and stopped at the end).
        #[arg(long)]
        session: Option<String>,
        /// Save the built document into this project of the active hub (created when
        /// missing).
        #[arg(long)]
        project: Option<String>,
        /// The saved document's name (default: the export's design name); for a documents
        /// export also the new folder's.
        #[arg(long)]
        name: Option<String>,
        /// Keep a session this command started running.
        #[arg(long)]
        keep_session: bool,
        /// Resume after a failure: skip the scripts before this one (1-based, in run
        /// order); use with `--session` (they ran in its active document).
        #[arg(long, default_value_t = 1)]
        start_at: usize,
        /// A documents export: bring this EXISTING folder (a Fusion folder id) up to date
        /// instead of pushing into a new folder — unchanged documents untouched, changed ones a
        /// new version of the same document, new parts new documents, removed ones reported
        /// (docs/targets/FUSION.md §14). Run it again to resume after a failure.
        #[arg(long)]
        folder: Option<String>,
        /// A documents export: like `--folder`, the existing folder of this name in the root
        /// folder of `--project`.
        #[arg(long, requires = "project", conflicts_with = "folder")]
        into: Option<String>,
        /// Update into an existing folder even where a datum document was edited in Fusion
        /// since datum saved it (E0929 otherwise): it is rebuilt — the edit stays in its version
        /// history. Also adopts a datum document that carries no export stamp naming this
        /// export (never one of another export), and builds a part anew that an export by an older
        /// datum cannot compare with its new build.
        #[arg(long)]
        force: bool,
        /// A documents export: print what would change (the plan) and change nothing in
        /// Fusion — no document, folder or project is made. Refused for a single-document
        /// export and with `--checks-only` (both would save).
        #[arg(long = "dry-run")]
        dry_run: bool,
        /// A documents export: build and save ONLY this part (a `PART` name of the main
        /// script's list; repeatable), and no assembly.
        #[arg(long = "only")]
        only: Vec<String>,
        /// A documents export: a part whose datum check fails (E0926) is still SAVED (so the
        /// assembly is complete) and the run goes on; the command ends E0926 naming every such
        /// part.
        #[arg(long = "keep-going")]
        keep_going: bool,
        /// A documents export already saved in `--folder` (its parameters document and its
        /// assembly named after `--name`): run only its PARAMETER checks, from the
        /// `--start-at`-th step on.
        #[arg(long = "checks-only", requires = "folder")]
        checks_only: bool,
        /// A documents export: place every document into the folder TREE under this folder
        /// of `--project`'s root folder (made when missing; `/`: the root folder itself), by the `[tree]` rules of the
        /// project file the export was made with — each document found anywhere in the tree by
        /// its datum identity, MOVED when its rule gives another folder (a rename, a retired
        /// name, a Rang change); folders made only where a document goes, a single-document
        /// subfolder collapsed into its parent (docs/targets/FUSION.md §15).
        #[arg(long, requires = "project", conflicts_with_all = ["folder", "into", "only", "checks_only"])]
        tree: Option<String>,
        /// Find `--project` in the hub of this name (else the active hub). The project must
        /// exist there (E0956; no hub of that name: E0955) — it is never created in it.
        #[arg(long, requires = "project")]
        hub: Option<String>,
        /// The export carries the PRINTED thread geometry (`datum export --target fusion
        /// --printed-threads`: a modeled helix solid) instead of Fusion's ISO thread feature.
        /// The flag must match the export: an export made with it is pushed only with it, one
        /// made without only without (exit 2 otherwise).
        #[arg(long)]
        printed_threads: bool,
    },

    /// Solve the assembly and check it: every part held, nothing collides as built or on the way,
    /// it can be put together, and its requirements hold.
    ///
    /// Places every part by its connectors (the first one is the ground), takes every joint with
    /// a range through it, one drive at a time, with the linkages solved, proves that no part comes loose or collides,
    /// between the positions too, finds an order in which everything goes in, with room for the
    /// tool at every bolt, and measures the requirements (`obligation(…)`) as `datum verify`
    /// does. Prints that and the mounting instructions. How to write a machine and what the
    /// answers mean: `datum help mechanisms`.
    ///
    /// Exits 1 if any part is LOOSE, any pair COLLIDES (as built or on the way), any
    /// fastener is OBSTRUCTED, no insertion order exists or a requirement FAILS; 3 if
    /// one of these could not be decided or measured, FEM requirements without `--fem`
    /// included; 0 only if all of them pass.
    ///
    /// `--json` also hands out the machine as numbers: what can move, joints, bodies,
    /// motions with the gap of every pair, what holds each part, and with `--poses`
    /// where everything stands: `datum help records`.
    ///
    /// With `-o out.step` it also writes ONE assembled STEP: every member at its
    /// solved pose as a separate named, coloured solid (names from the
    /// `assembly(a, b, …)` bindings) plus every bolted fastener's envelope, under a
    /// top assembly product. The file is byte-deterministic. Retained joint, spring and threaded circulation
    /// checks can refuse the write. The exit code reports the results.
    Assembly {
        /// The .datum source file to analyze.
        file: PathBuf,
        /// Write the assembled multi-body STEP here (`.step` / `.stp`).
        #[arg(short, long)]
        output: Option<PathBuf>,

        /// Write the file even when a retained joint, spring or threaded circulation check is INDETERMINATE.
        /// A failed check exits 1 before writing.
        #[arg(long)]
        allow_indeterminate: bool,
        /// Run the FEM obligations and any requested printed spring FEM cross-checks.
        #[arg(long)]
        fem: bool,

        /// Where everything stands at N even steps of every drive, both ends of its range
        /// included: the value of each joint, and the place of each body against the pose the
        /// machine is emitted in. The other drives stay where they are built.
        #[arg(long, value_name = "N", value_parser = clap::value_parser!(u16).range(2..=1000))]
        poses: Option<u16>,

        /// Write one binary STL for each body (the parts that move as one) into this folder, in
        /// the machine's place as it is emitted. All files or none; a body with an open surface
        /// is left out and named.
        #[arg(long, value_name = "DIR")]
        bodies: Option<PathBuf>,

        /// Write the PRINTED thread geometry (datum's pretuned thread with the printer
        /// calibration — exactly what the STL / 3MF print) into the assembled STEP (`-o`) instead of the default
        /// ISO 68-1 basic thread (no printer clearance: a STEP may be machined, a printer's fit
        /// is not the part's). STL and 3MF always carry the printed geometry; every check runs
        /// on it.
        #[arg(long)]
        printed_threads: bool,

        #[command(flatten)]
        report: report::Flags,
    },

    /// Choose a design PARAM or a MATERIAL from declared constraints (Milestone 5).
    ///
    /// Two modes, selected by the flags:
    ///
    ///  - PARAM SEARCH (`--var <param> --range <lo>..<hi> --minimize|--maximize
    ///    <param|mass>`): vary the named param over the range and find the OPTIMAL
    ///    value that is FEASIBLE — i.e. the override compiles AND every obligation
    ///    discharges to PASS. A deterministic coarse-sample + bisection on the
    ///    feasible-interval boundary; an INDETERMINATE obligation is treated
    ///    conservatively as infeasible (we never ship an uncertain-thin wall) but
    ///    reported distinctly. Exits nonzero if no feasible value exists.
    ///
    ///  - MATERIAL SELECTION (`--material <mass-budget-grams>`): for the FIXED
    ///    geometry, pick the tabulated material that meets the mass budget while
    ///    minimizing relative cost. Exits nonzero if no material meets the budget.
    ///
    /// In-language `optimize` declarations are a v2 concern; the config lives here.
    Optimize {
        /// The .datum source file to optimize.
        file: PathBuf,

        /// PARAM SEARCH: the name of the top-level `param` to vary.
        #[arg(long, value_name = "PARAM", requires = "range")]
        var: Option<String>,

        /// PARAM SEARCH: the inclusive range `<lo>..<hi>` (param canonical unit, mm
        /// for a Length). E.g. `--range 4.0..12.0`.
        #[arg(
            long,
            value_name = "LO..HI",
            requires = "var",
            allow_hyphen_values = true
        )]
        range: Option<String>,

        /// PARAM SEARCH: minimize the objective — `param` (the param value itself,
        /// e.g. the thinnest wall) or `mass` (volume * density of `--material-name`).
        #[arg(long, value_name = "param|mass", conflicts_with = "maximize")]
        minimize: Option<String>,

        /// PARAM SEARCH: maximize the objective — `param` or `mass`.
        #[arg(long, value_name = "param|mass", conflicts_with = "minimize")]
        maximize: Option<String>,

        /// The material name for a `mass` objective or for material selection
        /// (e.g. `PLA`, `ABS`, `Aluminium 6061`, `Steel (mild)`). Defaults to PLA.
        #[arg(long, value_name = "NAME", default_value = "PLA")]
        material_name: String,

        /// MATERIAL SELECTION: a mass budget in GRAMS. Picks the cheapest tabulated
        /// material whose mass (volume * density) at the fixed geometry is within
        /// the budget. Mutually exclusive with the param-search flags.
        #[arg(
            long,
            value_name = "GRAMS",
            value_parser = parse_mass_budget,
            allow_hyphen_values = true,
            conflicts_with_all = ["var", "range", "minimize", "maximize"]
        )]
        material: Option<f64>,
    },

    /// Emit a deterministic BILL OF MATERIALS of the design's purchasable parts.
    ///
    /// Compiles the source (same checks as `check`), then walks the design's
    /// standard parts, GROUPS identical parts into counted line items, sorts them
    /// deterministically by designation, and prints a stable columnar table
    /// (`Qty | Norm | Designation | Kind`) with a total line-item + total-quantity
    /// count — the orderable parts, straight out of the compiler. A design with NO
    /// standard parts prints an empty-BOM line and exits 0 (not an error). Exits 1
    /// if the design is rejected at compile time; 2 on a usage / I/O error.
    Bom {
        /// The .datum source file (or module directory) to bill.
        file: PathBuf,
    },

    /// Project orthographic engineering views of a part and write a deterministic drawing.
    ///
    /// Compiles the source (same checks as `check`), selects the single emitted
    /// deliverable (reusing the same `emit`-controls-export rule as `build`), lowers it
    /// to an b-rep, HLR-projects it into the four standard views (front,
    /// top, right, iso), and writes a deterministic sheet with measured overall
    /// dimensions and a title block. The `-o` output is REQUIRED; its extension selects
    /// the format: `.svg` / `.pdf` (vector) or `.png` (raster).
    Draw {
        /// The .datum source file to compile.
        file: PathBuf,

        /// Output file (REQUIRED). Extension selects the format: `.svg`, `.pdf`, `.png`.
        #[arg(short, long)]
        output: PathBuf,

        /// Fill faces with distinct colors so surfaces are differentiable.
        #[arg(long)]
        color: bool,

        /// Add a SECTION view cut by the plane `<axis>=<offset>` (axis x|y|z, offset in mm,
        /// e.g. `x=0`, `y=12.5mm`, `z=-30mm`). Repeatable (at most 8). Each section shows the
        /// part cut by the plane, seen face-on, with the cut faces hatched — the way to SEE
        /// internal features (slots, pockets, channels).
        #[arg(long = "section", value_name = "AXIS=OFFSET")]
        section: Vec<String>,

        /// Instead of a drawing, a PICTURE (`.png`) where every `part` or every construction
        /// step (`feature`) has ONE flat colour with a plain name, and a legend that says what
        /// each colour is: part, source line, call chain. An assembly is shown as assembled,
        /// several `emit`s together. With `--section`, the cut-away side is gone in every view.
        #[arg(long = "color-by", value_enum, conflicts_with = "color")]
        color_by: Option<display::ColorByArg>,

        /// With `--color-by`: write the legend here as JSON (else it is printed, short).
        #[arg(long, requires = "color_by")]
        legend: Option<PathBuf>,

        /// With `--color-by`: ONE view instead of four, from this side, seen from the model:
        /// `1,1,-1` looks from +X, +Y and below. With `--section` what is on that side of the
        /// plane is cut away.
        #[arg(
            long,
            value_name = "X,Y,Z",
            requires = "color_by",
            allow_hyphen_values = true,
            value_parser = display::parse_point
        )]
        from: Option<[f64; 3]>,

        /// With `--color-by`: fill the picture with this part, group or step instead of with
        /// all (names as in the legend; repeatable).
        #[arg(long, value_name = "NAME", requires = "color_by")]
        frame: Vec<String>,

        /// The assembly pulled apart: one large iso view, every part moved out along the way it
        /// goes in, with numbered balloons, dashed lines to the seats and a part list with
        /// counts. `--exploded=groups` moves whole groups of the source and keeps their parts
        /// together. The title block says when datum has not proven a mounting order.
        #[arg(
            long,
            value_enum,
            value_name = "WHAT",
            num_args = 0..=1,
            require_equals = true,
            default_missing_value = "parts",
            conflicts_with_all = ["section", "color", "color_by", "legend", "from", "frame"]
        )]
        exploded: Option<display::ExplodedArg>,
    },

    /// Say what lies at a point: the part, the step that made the surface, its source line.
    ///
    /// Builds the design as `datum build` does (an assembly solved, as `datum assembly -o`
    /// writes it) and finds the surface nearest to `--at`. Prints the distance, the part, the
    /// construction step that made that surface, where its builder stands in the source, the
    /// calls and loop passes that led there, and the exact surface (a bore's diameter and
    /// axis). A point on an edge lies on two surfaces; both are printed. Exit 0 when
    /// something was found, 1 when the design is rejected or emits nothing, 2 for a usage
    /// error, 3 when the kernel could not measure it (`E0792`).
    Lookup(display::LookupArgs),

    /// The viewer's display build (internal; `src/display/protocol.rs`).
    #[command(name = "__display-build", hide = true)]
    DisplayBuild(display::DisplayBuildArgs),
    /// The viewer's exact queries (internal).
    #[command(name = "__display-query", hide = true)]
    DisplayQuery { dir: PathBuf },
    /// The viewer's search for the mounting order (internal).
    #[command(name = "__display-mounting", hide = true)]
    DisplayMounting { dir: PathBuf },

    /// Internal: move the parts of a scene by hand.
    #[command(name = "__display-motion", hide = true)]
    DisplayMotion { dir: PathBuf },
    /// The viewer's pictures (internal).
    #[command(name = "__display-render", hide = true)]
    DisplayRender(display::DisplayRenderArgs),

    /// Measure what a geometry file or a design contains: bodies, sections, rays, threads.
    ///
    /// `<PATH>` is a `.step` / `.stp` file (every solid, named by its product path), an `.stl`
    /// mesh, or a .datum file / module directory (its emitted deliverables, built). Prints per
    /// body its volume, area, centroid, tight box, topology and face kinds, then whatever the
    /// options ask for — all measured on the exact geometry, deterministic text. Use it instead
    /// of writing a kernel or mesh script to analyse a supplied part.
    Inspect {
        /// The geometry file (.step/.stp/.stl) or .datum design to inspect.
        path: PathBuf,

        /// The curves the plane `<axis>=<offset>` cuts from each body (lines, arcs, other
        /// curves), in the plane's coordinates (`x=c` → (y, z), `y=c` → (x, z), `z=c` → (x, y)).
        /// Repeatable.
        #[arg(long = "section", value_name = "AXIS=OFFSET")]
        section: Vec<String>,

        /// Where the line through `x,y,z` along `dx,dy,dz` (mm) enters and leaves each body.
        /// Repeatable.
        #[arg(
            long = "ray",
            value_name = "X,Y,Z:DX,DY,DZ",
            allow_hyphen_values = true
        )]
        ray: Vec<String>,

        /// Measure the thread of each body (pitch, diameters, flanks, matching ISO 68-1 profile)
        /// and every screw / hole pair of one pitch (flank gap, axial play, engagement).
        #[arg(long)]
        thread: bool,

        /// The thread axis (a point near it and its direction) for every body — else each body's
        /// symmetry axis of inertia. Only with --thread.
        #[arg(long, value_name = "X,Y,Z:DX,DY,DZ", allow_hyphen_values = true)]
        axis: Option<String>,

        /// Only these bodies (1-based, as numbered in the report). Repeatable.
        #[arg(long = "body", value_name = "N")]
        body: Vec<usize>,

        /// List every sample point of a section curve that is not a line or an arc.
        #[arg(long)]
        points: bool,
    },

    /// Plan a ROBOT assembly of the design and write a plan folder (manifest + per-part sheets).
    ///
    /// Compiles + solves the assembly (the `assembly` path), then builds the deterministic
    /// robot-plan manifest: one part plan (pick pose, seat pose, measured grasp, pick→seat
    /// motion) per sub-part, in solved order. For EACH member it renders a SHADED four-view
    /// sheet of the part IN ITS OWN FEEDER FRAME with the grip point + jaw-close direction
    /// drawn on, and writes `plan.json` (pretty). `-o` is a DIRECTORY (created if missing).
    /// Needs the `occt` feature to measure grasps; without it every grasp is INDETERMINATE
    /// and the command exits `3` (never a fabricated plan).
    RobotPlan {
        /// The .datum source file (or module directory) to plan.
        file: PathBuf,

        /// Output DIRECTORY (REQUIRED). Receives `plan.json` + one `part-N.png` per part.
        #[arg(short, long)]
        output: PathBuf,

        /// INFER the assembly motion from a multi-body imported assembly (no declared
        /// connectors): explode the emitted `import_assembly` into its members and recover the
        /// insertion + any lock twist from geometry. Without this flag behavior is unchanged
        /// (the motion comes from the declared connectors, never inferred). An un-inferrable /
        /// unmeasurable assembly is INDETERMINATE (exit 3), never a fabricated plan.
        #[arg(long)]
        infer: bool,
    },

    /// Try a part function's arguments in the browser and save them as a wrapper function.
    ///
    /// Serves the viewer with a parameter panel: change a value, see the part rebuilt, save
    /// the wrapper. It opens in the browser and runs until Ctrl+C. `--headless` and
    /// `--render` open nothing.
    ///
    /// Every argument that is a number of a named dimension (Length, Angle, Count, Force,
    /// Stress, Area, Mass, …) can be tuned. The wrapper at `-o`, `fn <part>_configured()`,
    /// pins each to its value (its default, overridden by `--set name=value`). It is a
    /// private function beside the part — no `pub`, no `fn main` — that other files in the
    /// same module folder call. It is compile-checked; a function it cannot resolve in its
    /// folder is the usage error E0476.
    Configure {
        /// The .datum source file containing the part function.
        file: PathBuf,

        /// The part function to configure. Defaults to the function `fn main` emits.
        #[arg(long = "fn")]
        fn_name: Option<String>,

        /// Output wrapper file (REQUIRED), e.g. `tuned.gen.datum`.
        #[arg(short, long)]
        output: PathBuf,

        /// Pin an argument: `--set name=value` (e.g. `--set plate_len=62.5mm`,
        /// `--set load=20N`, `--set s=30MPa`). Repeatable; overrides the argument's
        /// default. The unit must match the argument's dimension.
        #[arg(long = "set")]
        set: Vec<String>,

        /// No viewer: write the wrapper from the defaults + `--set`.
        #[arg(long)]
        headless: bool,

        /// No viewer: write PNGs (the shaded part and its three plans with the arguments as
        /// dimensions) to this folder.
        #[arg(long)]
        render: Option<PathBuf>,

        #[command(flatten)]
        access: serve::Access,
    },

    /// PRINTER CALIBRATION (LANGUAGE.md §11.4): write the marked thread test coupon that
    /// measures a printer's thread fit.
    Calibrate {
        #[command(subcommand)]
        action: calibrate::CalibrateAction,
    },

    /// Part names and the project's name REGISTRY (LANGUAGE.md §7.5): list the design's
    /// named parts, register new names, rename / retire / rebind a registered one.
    Names {
        #[command(subcommand)]
        action: names::NamesAction,
    },

    /// Show designs to the user in a browser and bring their messages to an AI agent: an MCP
    /// server on stdin / stdout, started by the agent's client (docs/VIEWER_AGENT.md).
    ///
    /// Register it once, e.g. `claude mcp add datum -- /path/to/datum mcp`. The agent then
    /// opens a design, gives the user the link, reads what they say about the parts they
    /// click, edits the source and shows the result.
    Mcp {
        #[command(flatten)]
        access: serve::Access,

        /// Stop a build for the viewer after this many seconds, and the search for a mounting
        /// order, which runs beside everything else, after six times as many.
        #[arg(long, value_name = "SECONDS", default_value_t = serve::DEFAULT_BUILD_TIMEOUT.as_secs(),
              value_parser = clap::value_parser!(u64).range(1..))]
        build_timeout: u64,

        /// Build and measure with this program instead of this binary (the tests' stand-in).
        #[arg(long, hide = true)]
        datum_exe: Option<PathBuf>,
    },

    /// Print the token stream for a source file (front-end debugging).
    Lex {
        /// The .datum source file to tokenize.
        file: PathBuf,
    },
}

fn main() -> ExitCode {
    memory::share_arenas();
    report::end_quietly_on_a_closed_pipe();
    // Mesa's graphics drivers name every card that is not theirs on stderr, whenever one of them
    // is looked for. (Set while there is just this one thread.)
    if std::env::var_os("MESA_LOG").is_none() {
        std::env::set_var("MESA_LOG", "null");
    }
    #[cfg(feature = "occt")]
    datum_occt::measure_stacks();
    let cli = Cli::parse();
    let _ = PRINTER.set(cli.printer.clone());
    if let Command::Check { report: flags, .. }
    | Command::Build { report: flags, .. }
    | Command::Export { report: flags, .. }
    | Command::Verify { report: flags, .. }
    | Command::Assembly { report: flags, .. } = &cli.command
    {
        report::set(*flags);
    }
    if let Command::Build {
        allow_indeterminate: true,
        ..
    }
    | Command::Export {
        allow_indeterminate: true,
        ..
    }
    | Command::Assembly {
        allow_indeterminate: true,
        ..
    } = &cli.command
    {
        ALLOW_INDETERMINATE.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    if let Command::Build {
        printed_threads: true,
        ..
    }
    | Command::Export {
        printed_threads: true,
        ..
    }
    | Command::Assembly {
        printed_threads: true,
        ..
    }
    | Command::FusionPush {
        printed_threads: true,
        ..
    } = &cli.command
    {
        PRINTED_THREADS.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    report::finish(run(cli.command))
}

fn run(command: Command) -> ExitCode {
    match command {
        Command::Help { topic, all } => {
            help::run(&topic, all, <Cli as clap::CommandFactory>::command())
        }
        Command::Check { file, .. } => run_compile(&file),
        Command::Build {
            file,
            output,
            deflection,
            ascii_stl,
            target: _,
            no_check_obligations,
            fem,
            allow_indeterminate: _,
            motion,
            ..
        } => run_build(
            &file,
            output.as_deref(),
            StlOptions {
                deflection,
                ascii_stl,
            },
            !no_check_obligations,
            fem,
            motion,
        ),
        Command::Verify {
            file, fem, motion, ..
        } => run_verify(&file, fem, motion),
        Command::Simulate {
            file,
            output,
            motion,
            fem,
        } => run_simulate(&file, output.as_deref(), motion, fem),
        Command::Export {
            file,
            output,
            target: Some(target),
            no_check_obligations,
            fem,
            fn_name,
            set,
            part,
            strict,
            no_references,
            documents,
            explain_frozen,
            readable,
            motion,
            param,
            param_check,
            ..
        } => run_target_export(&param_export::TargetArgs {
            target,
            file: &file,
            output: &output,
            fn_name: fn_name.as_deref(),
            sets: &set,
            part: part.as_deref(),
            strict,
            check_obligations: !no_check_obligations,
            fem,
            no_references,
            documents,
            explain_frozen,
            readable,
            motions: &motion,
            params: &param,
            param_checks: &param_check,
        }),
        Command::Export {
            file,
            output,
            deflection,
            ascii_stl,
            no_check_obligations,
            fem,
            ..
        } => run_export(
            &file,
            &output,
            StlOptions {
                deflection,
                ascii_stl,
            },
            !no_check_obligations,
            fem,
        ),
        Command::Assembly {
            file,
            output,
            fem,
            poses,
            bodies,
            ..
        } => run_assembly(
            &file,
            fem,
            poses.map_or(0, usize::from),
            (output.as_deref(), bodies.as_deref()),
        ),
        Command::FusionPush {
            script,
            local,
            session,
            project,
            name,
            keep_session,
            start_at,
            folder,
            only,
            keep_going,
            checks_only,
            into,
            force,
            dry_run,
            tree,
            hub,
            printed_threads,
        } => fusion_push::run(&fusion_push::PushArgs {
            script: &script,
            session: session.as_deref(),
            project: project.as_deref(),
            name: name.as_deref(),
            keep_session,
            start_at,
            folder: folder.as_deref(),
            only: &only,
            keep_going,
            checks_only,
            into: into.as_deref(),
            force,
            dry_run,
            tree: tree.as_deref(),
            hub: hub.as_deref(),
            printed_threads,
            local,
        }),
        Command::Optimize {
            file,
            var,
            range,
            minimize,
            maximize,
            material_name,
            material,
        } => run_optimize(
            &file,
            var.as_deref(),
            range.as_deref(),
            minimize.as_deref(),
            maximize.as_deref(),
            &material_name,
            material,
        ),
        Command::Bom { file } => run_bom(&file),
        Command::Names { action } => names::run(&action),
        Command::Calibrate { action } => calibrate::run(&action),
        Command::Draw {
            file,
            output,
            exploded: Some(by),
            ..
        } => display::run(display::DisplayCommand::Sheet(display::SheetArgs {
            file,
            output,
            by,
        })),
        Command::Draw {
            file,
            output,
            color,
            section,
            color_by,
            legend,
            from,
            frame,
            exploded: None,
        } => match color_by {
            None => run_draw(&file, &output, color, &section),
            Some(by) => display::run(display::DisplayCommand::Draw(display::ColorDrawArgs {
                file,
                output,
                by,
                legend,
                sections: section,
                from,
                frame,
            })),
        },
        Command::Lookup(args) => display::run(display::DisplayCommand::Lookup(args)),
        Command::DisplayBuild(args) => display::run(display::DisplayCommand::Build(args)),
        Command::DisplayQuery { dir } => display::run(display::DisplayCommand::Query { dir }),
        Command::DisplayMotion { dir } => display::run(display::DisplayCommand::Motion { dir }),
        Command::DisplayMounting { dir } => display::run(display::DisplayCommand::Mounting { dir }),
        Command::DisplayRender(args) => display::run(display::DisplayCommand::Render(args)),
        Command::Inspect {
            path,
            section,
            ray,
            thread,
            axis,
            body,
            points,
        } => inspect::run_inspect(&inspect::InspectArgs {
            path: &path,
            sections: &section,
            rays: &ray,
            thread,
            axis: axis.as_deref(),
            bodies: &body,
            points,
        }),
        Command::RobotPlan {
            file,
            output,
            infer,
        } => run_robot_plan(&file, &output, infer),
        Command::Configure {
            file,
            fn_name,
            output,
            set,
            headless,
            render,
            access,
        } => run_configure(
            &file,
            fn_name.as_deref(),
            &output,
            &set,
            headless,
            render.as_deref(),
            access,
        ),
        Command::Mcp {
            access,
            build_timeout,
            datum_exe,
        } => mcp::run(mcp::Setup {
            access,
            build_timeout: std::time::Duration::from_secs(build_timeout),
            datum_exe,
        }),
        Command::Lex { file } => run_lex(&file),
    }
}

/// Read a file to a string, reporting a clean error (no panic) on failure.
fn read_source(file: &Path) -> Result<String, ExitCode> {
    match std::fs::read_to_string(file) {
        Ok(s) => Ok(s),
        Err(e) => {
            report::error(format_args!("cannot read `{}`: {}", file.display(), e));
            Err(ExitCode::from(2))
        }
    }
}

/// Compile a `.datum` FILE or a MODULE DIRECTORY (LANGUAGE v2) through the full
/// pipeline, returning the [`CompileResult`]. The result carries the COMBINED
/// source the module loader produced; every diagnostic span indexes into it, so the
/// caller renders against `result.source` (NOT a re-read of the entry file).
///
/// The pipeline runs on its own thread with a [`COMPILE_STACK_BYTES`] stack: its passes
/// recurse over the AST, and the main thread's default stack (8 MiB) is the wrong place
/// to find out how deep a hostile source nests. The parser additionally refuses input
/// nested beyond `parser::MAX_PARSE_NESTING` (`E0005`), so the depth every pass sees is
/// bounded; the big stack keeps that bound far from any overflow.
///
/// The design is built with its PRINTER CALIBRATION ([`load_calibration`], LANGUAGE.md
/// §11.4); a broken one rejects the compile with its own diagnostics (the result's source is
/// then the calibration's files).
fn compile_input(file: &Path) -> CompileResult {
    compile_changed(file, load_calibration(file), |_| {}, None)
}

/// [`compile_input`] as the checks read it: with the parts of moved groups listed one by one.
fn compile_machine(file: &Path) -> CompileResult {
    compile_input(file).into_machine()
}

/// [`compile_input`] with the calibration `loaded` of `file`, and of the module as `change` leaves
/// it. `joints`: positions to put in place of the source's ([`datum_core::joints`]).
pub(crate) fn compile_changed(
    file: &Path,
    loaded: datum_core::calibration::discover::Loaded,
    change: impl Fn(&mut datum_core::module::LoadedModule) + Sync,
    joints: Option<&datum_core::joints::JointValues>,
) -> CompileResult {
    if loaded.has_errors() {
        return CompileResult {
            diagnostics: loaded.diagnostics,
            source: loaded.source,
            files: loaded.files,
            ..CompileResult::default()
        };
    }
    let calibration = loaded.calibration;
    let compile = || {
        let mut loaded = datum_core::module::load(file);
        // The keys of the parameters as the source has them, before `change`.
        let request = joints.map(|values| datum_core::joints::JointRequest {
            parameters: datum_core::tune::discover(&loaded),
            values: values.clone(),
        });
        change(&mut loaded);
        match &request {
            Some(request) => datum_core::pipeline::compile_loaded_with_joints(
                loaded,
                file,
                request,
                &calibration,
            ),
            None => datum_core::pipeline::compile_loaded(
                loaded,
                file,
                datum_core::pipeline::Phase::Check,
                &std::collections::BTreeMap::new(),
                &calibration,
            ),
        }
    };
    on_compile_stack(compile)
}

/// Run `f` on a thread with a [`COMPILE_STACK_BYTES`] stack.
pub(crate) fn on_compile_stack<R: Send>(f: impl Fn() -> R + Sync) -> R {
    let spawned = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .name("datum-compile".into())
            .stack_size(COMPILE_STACK_BYTES)
            .spawn_scoped(scope, &f)
            .map(|handle| handle.join())
    });
    match spawned {
        Ok(Ok(result)) => result,
        // A panic inside the pipeline is re-raised here unchanged.
        Ok(Err(panic)) => std::panic::resume_unwind(panic),
        // The thread could not be spawned: run on this thread instead.
        Err(_) => f(),
    }
}

/// The stack reserved for the compile thread (virtual memory — pages are committed only
/// as they are touched).
pub(crate) const COMPILE_STACK_BYTES: usize = 256 * 1024 * 1024;

/// Guard the documented "missing file = exit 2" convention BEFORE compiling.
///
/// Without this, a missing entry path reaches `module::load`, which reports it as the
/// diagnostic `E0380` — a *rejection* (exit 1), conflating "you typed a bad path" (a
/// usage / I/O error, exit 2) with "your design is broken" (exit 1). Every
/// file-consuming subcommand calls this first so the two are never confused.
/// Returns `Some(exit 2)` when the path does not exist, else `None` (proceed).
fn missing_file_guard(file: &Path) -> Option<ExitCode> {
    if file.exists() {
        return None;
    }
    report::error(format_args!(
        "cannot read `{}`: no such file or directory",
        file.display()
    ));
    Some(ExitCode::from(2))
}

/// Render the success headline listing EVERY emitted deliverable with its name and
/// EFFECTIVE fabrication process (the part's `process` if set, else `main`'s default
/// — exactly what [`datum_core::eval::EmittedDeliverable::process`] resolves to).
/// This makes the M6 per-part `process` feature observable: a build with two emits
/// of different processes prints both, not just the first.
///
/// - one deliverable:   `OK: <name> [<process>] compiled`
/// - many deliverables: `OK: compiled N deliverables: a [p1], b [p2]`
/// - none (a process default but no emit cannot reach here — the entry check rejects
///   it — so we keep a defensive fallback to the filename).
fn describe_deliverables(result: &CompileResult, filename: &str) -> String {
    let proc_of = |p: &Option<String>| p.as_deref().unwrap_or("(default)").to_string();
    // A composite Part (built by `assembly(...)`) is annotated with its make-up so
    // the connector-derived composition is visible at a glance; `datum assembly`
    // prints the derived positions. A plain solid / standard part gets no suffix.
    let compose_of = |e: &datum_core::eval::EmittedDeliverable| -> String {
        match (result.design.as_ref(), e.part) {
            (Some(design), Some(pid)) => {
                let part = &design.parts[pid.0];
                if part.is_leaf() {
                    String::new()
                } else {
                    // (A group that is moved as a whole is taken for its parts.)
                    let listed = e
                        .shape
                        .filter(|root| design.stands.keys().any(|(r, _)| r == root));
                    let parts = listed.map_or(part.children().len(), |root| {
                        datum_core::assembly::leaf_members(design, root).len()
                    });
                    format!(
                        " {{assembly: {parts} parts joined by {} connector(s); positions derived — see `datum assembly`}}",
                        part.connectors().len()
                    )
                }
            }
            _ => String::new(),
        }
    };
    // A named deliverable shows its name (LANGUAGE.md §7.5): `verschalung «1-BS-D-2000_…»`.
    let named = |e: &datum_core::eval::EmittedDeliverable| -> String {
        match (result.design.as_ref(), e.shape) {
            (Some(d), Some(s)) => d
                .part_name(s)
                .map(|n| format!(" «{n}»"))
                .unwrap_or_default(),
            _ => String::new(),
        }
    };
    match result.emits.as_slice() {
        [] => format!("OK: {} compiled", filename),
        [one] => format!(
            "OK: {}{} [{}]{} compiled",
            one.name,
            named(one),
            proc_of(&one.process),
            compose_of(one)
        ),
        many => {
            let list = many
                .iter()
                .map(|e| {
                    format!(
                        "{}{} [{}]{}",
                        e.name,
                        named(e),
                        proc_of(&e.process),
                        compose_of(e)
                    )
                })
                .collect::<Vec<_>>()
                .join(", ");
            format!("OK: compiled {} deliverables: {}", many.len(), list)
        }
    }
}

/// The trailing `; default process <p>` note, when `fn main` set a build default
/// process. Empty when none was set (every emit then carries its own resolved
/// process already shown by [`describe_deliverables`]).
fn describe_default_process(result: &CompileResult) -> String {
    match &result.default_process {
        Some(p) => format!("; default process {p}"),
        None => String::new(),
    }
}

/// Compile a source file through the full M0 pipeline and report the outcome.
///
/// On success: print `OK: <part> compiled; N obligation(s) deferred to
/// post-build` to stdout and exit `0`. On failure: render every diagnostic with
/// ariadne (carets) to stderr and exit `1`.
fn run_compile(file: &Path) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    let filename = file.display().to_string();
    let result = compile_machine(file);
    let source = result.source_map(&filename);

    report_compile(&result, &source, &filename)
}

/// The requirements about the place of a part: they need nothing built.
fn placed(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> datum_core::discharge::DischargeReport {
    datum_core::discharge::DischargeReport {
        results: datum_core::position::judge(design, roots)
            .into_values()
            .collect(),
        ..Default::default()
    }
}

/// Says which requirements about the place of a part are broken: that is known before anything is
/// built, so nothing is written then.
fn misplaced(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
) -> ExitCode {
    let mut placed = placed(design, roots);
    placed.results.retain(|r| r.status.is_hard_fail());
    if placed.results.is_empty() {
        return ExitCode::SUCCESS;
    }
    print_obligation_results(design, &placed, source, Within::Export, &[]);
    report::error(MISPLACED);
    ExitCode::FAILURE
}

const MISPLACED: &str = "a part is not where it is required to be — nothing was written";

fn report_compile(result: &CompileResult, source: &SourceMap, filename: &str) -> ExitCode {
    if result.accepted() {
        // The deferral note (if any) is informational; the success line below is
        // the headline. We still surface any non-error diagnostics (e.g. the
        // "N obligations deferred" note rendered with its source caret) so the
        // user sees where the deferral originates.
        report::diagnostics(&result.diagnostics, source);
        if let Some(design) = result.design.as_ref() {
            emit_layout_warnings(design, &emit_roots(result), source);
        }
        // Report EVERY emitted deliverable with its name and EFFECTIVE process (the
        // per-part `process` if set, else `main`'s default), so the M6 per-part
        // process is observable, not just the first emit.
        let design = result.design.as_ref();
        let mut placed = design
            .map(|d| placed(d, &emit_roots(result)))
            .unwrap_or_default();
        // (What is open here `datum verify` counts as not measured.)
        let open = datum_core::discharge::Status::Indeterminate;
        placed.results.retain(|r| r.status != open);
        let n = result
            .deferred_obligations
            .saturating_sub(placed.results.len());
        let plural = if n == 1 { "" } else { "s" };
        report::line(format_args!(
            "{}; {} obligation{} deferred to post-build{}",
            describe_deliverables(result, filename),
            n,
            plural,
            describe_default_process(result),
        ));
        // Buildability coverage: every deliverable that WAS judged for
        // design-for-manufacture (it named a known process) accepted the DFM
        // checks, since `accepted()` is true here. Surface which parts were judged
        // and against which process, deterministically (BTreeMap order).
        let judged = datum_core::dfm::measured_processes(&result.emits);
        if !judged.is_empty() {
            let parts: Vec<String> = judged
                .iter()
                .map(|(name, process)| format!("{name} ({process})"))
                .collect();
            report::line(format_args!(
                "DFM: manufacturability checks passed for {}",
                parts.join(", ")
            ));
        }
        let Some(design) = design.filter(|_| !placed.results.is_empty()) else {
            return ExitCode::SUCCESS;
        };
        print_obligation_results(design, &placed, source, Within::Verify, &[]);
        match placed.has_hard_failure() {
            true => ExitCode::FAILURE,
            false => ExitCode::SUCCESS,
        }
    } else {
        // Render all diagnostics (errors + any notes) in deterministic source
        // order with ariadne carets, to stderr.
        report::rejected(result, source, filename)
    }
}

/// Generate a Go-style configured wrapper for a part function's arguments.
///
/// Pipeline: LOAD the entry through the module loader (the same path `build` uses,
/// so a part that calls into — or lives in — an imported module evaluates) →
/// resolve the part function (`--fn name` / `--fn alias::name`, or the `fn main`
/// emit target — local or qualified — else E0473) → discover its tunable args
/// (E0475 on a parameter that is not a number of a named dimension) → pin each to its
/// default overridden by `--set` (E0477 on a bad spec) → render the wrapper →
/// COMPILE-CHECK it as a sibling of the entry module (E0476 if it cannot resolve the
/// part) → write `-o`.
fn run_configure(
    file: &Path,
    fn_name: Option<&str>,
    output: &Path,
    sets: &[String],
    headless: bool,
    render: Option<&Path>,
    access: serve::Access,
) -> ExitCode {
    if !headless && render.is_none() {
        report::serves(); // the viewer
    }
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    let target = match configure::load(file, fn_name, output) {
        Ok(target) => target,
        Err(fail) => return fail.print(),
    };
    let mut set_pins = std::collections::BTreeMap::new();
    for spec in sets {
        match parse_set(spec, &target.model) {
            Ok((name, q)) => {
                set_pins.insert(name, q);
            }
            Err(msg) => {
                report::error(format_args!("[E0477] {msg}"));
                return ExitCode::from(2);
            }
        }
    }

    // `--render <dir>`: write PNGs of the views and exit (no window, no wrapper).
    if let Some(dir) = render {
        return run_configure_render(file, &target, &set_pins, dir);
    }

    // Default: the viewer with a parameter panel. It starts from the pins of an existing
    // wrapper at `-o`, the only record of an earlier session, overlaid with any `--set`.
    if !headless {
        if let Err(theirs) = configure::earlier(output, &target.model) {
            return theirs.fail().print();
        }
        let typed = sets.iter().filter_map(|spec| spec.split_once('='));
        let panel = serve::Panel {
            function: Some(target.model.callee),
            output: output.to_path_buf(),
            pins: typed.map(|(n, v)| (n.into(), v.into())).collect(),
        };
        return open_configure_viewer(file, panel, access);
    }

    let checked = match configure::numbers_kept(output, &target, &set_pins) {
        Ok(held) => held,
        Err(theirs) => return theirs.fail().print(),
    };

    match configure::write_wrapper(file, output, &target, &set_pins, Some(&checked)) {
        Ok(written) => {
            println!("{}", written.line);
            for note in written.notes {
                eprintln!("{note}");
            }
            ExitCode::SUCCESS
        }
        Err(fail) => fail.print(),
    }
}

/// Serve the viewer for an already-validated part until Ctrl+C.
#[cfg(feature = "occt")]
fn open_configure_viewer(file: &Path, panel: serve::Panel, access: serve::Access) -> ExitCode {
    serve::host_configure(file, panel, access)
}

/// Without the OCCT backend there is no geometry to show.
#[cfg(not(feature = "occt"))]
fn open_configure_viewer(_file: &Path, _panel: serve::Panel, _access: serve::Access) -> ExitCode {
    report::error(
        "the viewer needs the `occt` build; re-run with `--headless` to \
         generate the wrapper without it",
    );
    ExitCode::from(2)
}

/// Write PNGs of the part and its plans to `dir`.
#[cfg(feature = "occt")]
fn run_configure_render(
    file: &Path,
    target: &configure::Target,
    sets: &std::collections::BTreeMap<String, datum_core::units::Quantity>,
    dir: &Path,
) -> ExitCode {
    match configure::render(file, target, sets, dir) {
        Ok(written) => {
            for p in &written {
                println!("wrote {}", p.display());
            }
            ExitCode::SUCCESS
        }
        Err(fail) => fail.print(),
    }
}

/// Without the OCCT backend there is no geometry to render.
#[cfg(not(feature = "occt"))]
fn run_configure_render(
    _file: &Path,
    _target: &configure::Target,
    _sets: &std::collections::BTreeMap<String, datum_core::units::Quantity>,
    _dir: &Path,
) -> ExitCode {
    report::error("`--render` needs the `occt` build");
    ExitCode::from(2)
}

/// Parse one `--set name=value` override against the discovered model. The value's
/// unit must be a unit of the argument's dimension (`configure::parse_value`:
/// `62.5mm`, `90deg`, `4`, `20N`, `2.5kN`, `30MPa`, `12mm²`, `2kg`, `5N/mm`, …).
fn parse_set(
    spec: &str,
    model: &datum_core::configure::ArgModel,
) -> Result<(String, datum_core::units::Quantity), String> {
    let (name, valstr) = split_set(spec)?;
    let q = configure::parse_pin(model, name, valstr)?;
    Ok((name.to_string(), q))
}

/// The two halves of `--set name=value`.
pub(crate) fn split_set(spec: &str) -> Result<(&str, &str), String> {
    spec.split_once('=')
        .ok_or_else(|| format!("`--set {spec}` must be `name=value`"))
}

/// Compile, then (when `-o` is given) lower the IR to geometry and export it.
/// With no `-o`, this is exactly `check`. When `check_obligations` is set (the
/// default), it ALSO discharges the deferred obligations against the built
/// geometry after exporting, exiting nonzero if any hard-FAILs (the export still
/// happens — a failed obligation reports a real, built solid that violates it).
fn run_build(
    file: &Path,
    output: Option<&Path>,
    options: StlOptions,
    check_obligations: bool,
    fem: bool,
    motion: bool,
) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    let filename = file.display().to_string();
    let result = compile_machine(file);
    let source = result.source_map(&filename);

    let Some(output) = output else {
        let code = report_compile(&result, &source, &filename);
        if motion && code == ExitCode::SUCCESS {
            if let Some(design) = &result.design {
                let roots = emit_roots(&result);
                let (springs, ways) = spring_report::check_roots(design, &roots, &source, None);
                gaps::not_judged(design, &ways);
                let code = combine_exit(code, status_exit(springs));
                let reports = circulations(design, &roots, false, true);
                return report_motion(code, design, &reports, &source);
            }
        }
        return code;
    };
    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    // Surface any non-error notes (e.g. the obligation-deferred note) with carets.
    report::diagnostics(&result.diagnostics, &source);
    if let Err(code) = names_gate(&result, &source) {
        return code;
    }

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to build");
        return ExitCode::from(2);
    };

    // Choose WHICH deliverable `-o` exports. `emit` controls export (BUG D2): with
    // exactly one emit, export THAT emit's shape — not the design's last unconsumed
    // shape, so a trailing extra shape after the emit cannot change the artifact.
    // With MULTIPLE emits and a single `-o`, do NOT silently pick one: that would
    // ship the wrong part. It is a usage error (exit 2) telling the user to
    // disambiguate (one `-o` cannot name which of N deliverables to write).
    let emitted = match select_export_target(&result, output) {
        Ok(e) => e,
        Err(code) => return code,
    };
    let inputs = writes::Inputs::of(file, &result);
    if let Err(code) = keep_sources(&inputs, &[output.to_path_buf()]) {
        return code;
    }

    // Surface every deliverable + its effective process (the M6 per-part process)
    // alongside the export.
    report::line(format_args!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    ));

    // The exported STL/STEP carries the solved poses; if an even-driven gear chain
    // tilted the layout off-axis, warn BEFORE writing so the bent train isn't shipped
    // silently (the meshes are still interference-free — this is a pose, not a mesh,
    // defect).
    emit_layout_warnings(design, &emit_roots(&result), &source);

    // D13: the shared pre-write gate runs BEFORE the file is written.
    let roots = emit_roots(&result);
    let mut reports = Vec::new();
    let ways = match pre_write_gate(
        design,
        &roots,
        &source,
        check_obligations,
        fem,
        motion.then_some(&mut reports),
    ) {
        Ok(ways) => ways,
        Err(code) if motion => {
            if reports.is_empty() {
                reports = circulations(design, &roots, false, true);
            }
            return report_motion(code, design, &reports, &source);
        }
        Err(code) => return code,
    };
    if !output
        .extension()
        .and_then(|s| s.to_str())
        .is_some_and(|s| s.eq_ignore_ascii_case("svg") || s.eq_ignore_ascii_case("dxf"))
    {
        if let Err(code) = laser::verify(design, &emit_roots(&result), &source) {
            return code;
        }
    }
    let code = match export(design, emitted, (&inputs, output), options) {
        Ok((message, warnings)) => {
            report::diagnostics(&warnings, &source);
            report::line(&message);
            // Discharge obligations against the built geometry (Milestone 2). The
            // file is already written; a hard FAIL still flips the exit code. The
            // export already reported the build warnings, so discharge must not
            // repeat them.
            if check_obligations {
                gated_exit(discharge_remaining_obligations(
                    design,
                    &source,
                    Within::Export,
                    fem,
                    &emit_roots(&result),
                    &ways,
                ))
            } else {
                let n = result.deferred_obligations;
                let plural = if n == 1 { "" } else { "s" };
                report::line(format_args!(
                    "note: {} obligation{} not discharged (--no-check-obligations)",
                    n, plural
                ));
                gated_exit(ExitCode::SUCCESS)
            }
        }
        Err(diags) => {
            report::diagnostics(&diags, &source);
            report::error("geometry build failed");
            ExitCode::FAILURE
        }
    };
    if motion {
        let reports = if reports.is_empty() {
            circulations(design, &roots, false, true)
        } else {
            reports
        };
        report_motion(code, design, &reports, &source)
    } else {
        code
    }
}

/// [`writes::keep`] for a command that writes single files.
fn keep_sources(inputs: &writes::Inputs, targets: &[PathBuf]) -> Result<(), ExitCode> {
    writes::keep(inputs, targets, "file").map_err(|why| {
        report::refused("E0510", format_args!("{why} — nothing was written"));
        ExitCode::FAILURE
    })
}

/// The E0510 `why` of [`writes`] as a command's diagnostic, `outcome` saying what was not done.
#[cfg(feature = "occt")]
fn kept_diagnostic(why: String, outcome: impl std::fmt::Display) -> datum_core::Diagnostic {
    let why = format!("{why} — {outcome}");
    datum_core::Diagnostic::error(why, datum_core::Span::new(0, 0)).with_code("E0510")
}

/// [`writes::keep`] again, right before a file that took long to make is written.
#[cfg(feature = "occt")]
fn keep_at_write(
    inputs: &writes::Inputs,
    output: &Path,
) -> Result<(), Vec<datum_core::Diagnostic>> {
    writes::keep(inputs, &[output.to_path_buf()], "file")
        .map_err(|why| vec![kept_diagnostic(why, "nothing was written")])
}

/// Decide WHICH emitted deliverable a single `-o` should export (BUG D2: `emit`
/// controls export):
/// - exactly one `emit`  => export THAT deliverable (its shape, or the envelope of a pure
///   purchased part);
/// - multiple `emit`s + one `-o` => a usage error (exit 2): one output path cannot
///   name which of N deliverables to write, and silently picking one would ship the
///   WRONG artifact. The user must disambiguate (split the emits, or build per
///   deliverable);
/// - zero `emit`s => unreachable for an entry program (the entry check rejects a
///   `main` that emits nothing), but handled defensively as a usage error.
///
/// `Err(code)` is the exit code.
fn select_export_target<'r>(
    result: &'r CompileResult,
    output: &Path,
) -> Result<&'r datum_core::eval::EmittedDeliverable, ExitCode> {
    only_emit(&result.emits, |e| &e.name, output).map_err(|why| {
        report::error(why);
        ExitCode::from(2)
    })
}

/// The rule of [`select_export_target`]; `Err`: what to say.
pub(crate) fn only_emit<'e, E>(
    emits: &'e [E],
    name: impl Fn(&E) -> &str,
    output: &Path,
) -> Result<&'e E, String> {
    match emits {
        [one] => Ok(one),
        [] => Err("nothing to export: the program declared no `emit <deliverable>;`".to_string()),
        many => Err(format!(
            "`-o {}` is ambiguous: the program has {} `emit`s ({}), and one output \
             path cannot name which deliverable to write. Build one deliverable per file \
             (e.g. emit a single deliverable, or run `datum build` once per part) so `-o` \
             names exactly one artifact — or write every part at once with \
             `datum export <PATH> -o <DIR>`.",
            output.display(),
            many.len(),
            many.iter().map(name).collect::<Vec<_>>().join(", ")
        )),
    }
}

/// The NAMES GATE of every command that writes geometry (`build -o`, `export`, `export
/// --target`, `assembly -o`; LANGUAGE.md §7.5): a part name the project's registry does not
/// hold yet (`W0200`) reaches no file — each is `E0209` here and the command exits `1`
/// before anything is written.
pub(crate) fn names_gate(result: &CompileResult, source: &SourceMap) -> Result<(), ExitCode> {
    let refusals = datum_core::naming::unregistered_refusals(&result.diagnostics);
    if refusals.is_empty() {
        return Ok(());
    }
    report::diagnostics(&refusals, source);
    report::error(format_args!(
        "{} part name{} not in the registry — nothing written (`datum names \
         register <path>` records {})",
        refusals.len(),
        if refusals.len() == 1 { " is" } else { "s are" },
        if refusals.len() == 1 { "it" } else { "them" }
    ));
    Err(ExitCode::FAILURE)
}

/// THE SINGLE PRE-WRITE HOOK (D13 / record R11). Every command that writes a geometry
/// artifact calls this after the design compiled and BEFORE its first byte reaches the
/// disk: `build -o` (before [`export`]), `assembly -o` (before [`assembly_step`]) and
/// `export -o` (inside [`part_export`]'s one writer, before the output directory is even
/// created). `Err(code)` refuses the write: the caller exits with `code` and NOTHING is
/// written.
///
/// Retained joints and springs are proven in their own emitted roots. The optional
/// force obligations also run here so a failed load requirement cannot ship a file, and so do the
/// requirements about the place of a part.
/// Threaded rides also need a passing circulation before any export.
fn pre_write_gate(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
    check_obligations: bool,
    fem: bool,
    motion_report: Option<&mut Vec<Circulation>>,
) -> Result<Vec<gaps::Way>, ExitCode> {
    use datum_core::discharge::Status;

    let (report, orders) = gate_verdict(design, roots);
    let joints = joint_gate(&report, &orders, source, false);
    if joints == Err(ExitCode::FAILURE) && motion_report.is_none() {
        return Err(ExitCode::FAILURE);
    }
    let reports = circulations(design, roots, true, true);
    let motion = circulation_gate(&reports, source, motion_report.is_some());
    if let Some(output) = motion_report {
        *output = reports;
    }
    let mut code = combine_exit(
        joints.err().unwrap_or(ExitCode::SUCCESS),
        motion.err().unwrap_or(ExitCode::SUCCESS),
    );
    if check_obligations {
        code = combine_exit(code, misplaced(design, roots, source));
    }
    let mut ways = Vec::new();
    if !design.spring_sites.is_empty() || datum_core::spring_statics::requested(design) {
        let mounting = Some((&report, &orders[..]));
        let physics;
        (physics, ways) = spring_report::check_roots(design, roots, source, mounting);
        let force = if check_obligations {
            spring_report::force_obligations(design, roots, source, Within::Export)
        } else {
            Status::Pass
        };
        let fem = spring_report::fem_status(design, roots, source, fem, None, true);
        let status = datum_core::joint::worst(datum_core::joint::worst(physics, force), fem);
        let springs = spring_report::allow_write(status);
        code = combine_exit(code, springs.err().unwrap_or(ExitCode::SUCCESS));
    }
    if code != ExitCode::SUCCESS || !check_obligations {
        gaps::not_judged(design, &ways);
        ways.clear();
    }
    match code {
        ExitCode::SUCCESS => Ok(ways),
        code => Err(code),
    }
}

/// The kernel that computes the gate's verdicts (part of the gate-verdict cache key).
fn kernel_version() -> String {
    if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        return "stub".to_string();
    }
    #[cfg(feature = "occt")]
    return format!("occt {}", datum_occt::occt_version());
    #[cfg(not(feature = "occt"))]
    return "stub".to_string();
}

/// THE GATE'S VERDICT over `design`'s deliverables `roots`: the joint report (every row's
/// insertion verdict folded in) and each jointed deliverable's insertion order. Reused
/// from the gate-verdict cache ([`gate_cache`], `DATUM_GATE_CACHE`) when an entry with an
/// equal key exists — `note: gate verdict reused from cache (key …)` on stderr — else
/// computed and stored (best effort). The analytic proofs always re-run; the cache
/// replaces the kernel proofs and the insertion search only.
fn gate_verdict(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> (
    datum_core::joint::JointReport,
    Vec<(usize, datum_core::insertion::InsertionOrder)>,
) {
    if design.joints.is_empty() {
        return (datum_core::joint::JointReport::default(), Vec::new());
    }
    let cache = gate_cache::GateCache::from_env();
    let key = cache
        .as_ref()
        .map(|_| gate_cache::cache_key(design, roots, &kernel_version()));
    if let (Some(c), Some(k)) = (&cache, &key) {
        if let Some(v) = c.load(k) {
            let mut report = joint_report_with(design, roots, Some(v.kernel.clone()));
            // Used only when the stored kernel proofs are this design's, row for row.
            if report.kernel_proofs() == v.kernel {
                for (scope, order) in &v.orders {
                    report.apply_insertion_in(order, *scope);
                }
                report::note(format_args!(
                    "gate verdict reused from cache (key {})",
                    k.hex
                ));
                return (report, v.orders);
            }
        }
    }
    let mut report = joint_report(design, roots);
    let orders = joint_orders(design, roots, &mut report, None);
    if let (Some(c), Some(k)) = (&cache, &key) {
        let verdict = gate_cache::Verdict {
            kernel: report.kernel_proofs(),
            orders: orders.clone(),
        };
        if let Err(e) = c.store(k, &verdict) {
            report::note(format_args!("the gate verdict could not be cached: {e}"));
        }
    }
    (report, orders)
}

/// The shapes of the program's `emit`s, in emit order (a purchased deliverable has none)
/// — the deliverables the joint proofs are scoped to.
fn emit_roots(result: &CompileResult) -> Vec<datum_core::ir::ShapeId> {
    result.emits.iter().filter_map(|e| e.shape).collect()
}

/// The collision-free insertion order of every DELIVERABLE with retained joints (the
/// assembly motion their `assembleable` proofs assume: a keyed joint's turn, a snap
/// joint's push through its certified interference), each solved over that
/// deliverable's own graph ([`datum_core::joint::JointReport::scopes`]) and folded into
/// its rows. `known` is an order already solved over a graph (`datum assembly`'s), reused
/// for the deliverable with that graph. Empty when no joint joins two parts. A deliverable with
/// springs and no order at its own pose among the emitted `roots` takes the order of the pose
/// it is put together in ([`mounting_pose::settle`]).
fn joint_orders(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    report: &mut datum_core::joint::JointReport,
    known: Option<(
        &datum_core::assembly::AssemblyGraph,
        &datum_core::insertion::InsertionOrder,
    )>,
) -> Vec<(usize, datum_core::insertion::InsertionOrder)> {
    let uncertified = uncertified_joints(report);
    let mut out = Vec::new();
    for scope in report.jointed_scopes() {
        let Some(js) = report.scopes.get(scope) else {
            continue;
        };
        let graph = &js.graph;
        let order = match known {
            Some((g, o)) if g == graph => o.clone(),
            _ => {
                // The deliverable's own lowering: the design scoped to it.
                let design = datum_core::joint::scoped_design(design, js.root);
                let solved = datum_core::assembly::solve(&design, graph);
                // Printed screws / mechanism joints: the order is searched on the CHECK
                // VIEW (threads as cylinders, screwed parts as their turn envelopes), the
                // very view `datum assembly`'s own search uses, so the gate, the assembly
                // report and the cached verdict describe one view (the poses stay the
                // real design's, as there).
                let checked;
                let view: &datum_core::ir::Design = if datum_core::mounting::applies(&design) {
                    checked = datum_core::mechanism::check_view(&design);
                    &checked
                } else {
                    &design
                };
                if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
                    let mut backend = datum_core::geom::StubBackend::new();
                    datum_core::insertion::solve_order_with(
                        view,
                        graph,
                        &solved,
                        &mut backend,
                        &uncertified,
                    )
                } else {
                    insertion_order_with(view, graph, &solved, &uncertified)
                }
            }
        };
        out.push((scope, order));
    }
    if !std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        let roots: Vec<_> = roots.iter().copied().map(Some).collect();
        let own = out.clone();
        let root_of = |scope: usize| report.scopes.get(scope).and_then(|s| s.root);
        for (scope, order) in &mut out {
            let root = root_of(*scope);
            let Some(index) = roots.iter().position(|r| *r == root) else {
                continue;
            };
            let this = std::mem::take(order);
            *order = mounting_pose::settle(design, &roots, index, this, &uncertified, |k| {
                let of = |(s, _): &&(usize, _)| root_of(*s) == roots[k];
                own.iter().find(of).map(|(_, o)| o.clone())
            });
        }
    }
    for (scope, order) in &out {
        report.apply_insertion_in(order, *scope);
    }
    out
}

/// The joint connectors whose features were ALTERED in their parts (`intact` FAIL):
/// review 9 — no certified insertion interference stands on such geometry.
fn uncertified_joints(report: &datum_core::joint::JointReport) -> Vec<usize> {
    report
        .rows
        .iter()
        .filter(|r| r.altered())
        .map(|r| r.site.connector)
        .collect()
}

/// The verdict of a jointed design's insertion order on the proof lattice, with its
/// diagnostic: proven that there is no order → `E0737` (FAIL), none found or unmeasured → `W0721`
/// (INDETERMINATE).
///
/// Over every jointed deliverable's order ([`joint_orders`]): the worst verdict, one
/// diagnostic per deliverable that is not a pass (at its first joint).
fn insertion_verdict(
    report: &datum_core::joint::JointReport,
    orders: &[(usize, datum_core::insertion::InsertionOrder)],
) -> (datum_core::discharge::Status, Vec<datum_core::Diagnostic>) {
    let mut status = datum_core::discharge::Status::Pass;
    let mut diags = Vec::new();
    for (scope, o) in orders {
        let Some(first) = report.rows.iter().find(|r| r.site.scope == *scope) else {
            continue;
        };
        let (s, d) = order_verdict(first, o);
        status = datum_core::joint::worst(status, s);
        diags.extend(d);
    }
    (status, diags)
}

/// One deliverable's insertion verdict (see [`insertion_verdict`]), located at `first`.
fn order_verdict(
    first: &datum_core::joint::JointRow,
    o: &datum_core::insertion::InsertionOrder,
) -> (datum_core::discharge::Status, Vec<datum_core::Diagnostic>) {
    use datum_core::discharge::Status;
    // (W6b) A ride's chain decided it: its own localized codes (E0763–E0767 / W0750), not
    // a generic blocked-joint E0737.
    if !o.is_ordered() && !o.chain_diagnostics.is_empty() {
        return (o.status(), o.chain_diagnostics.clone());
    }
    if o.has_no_order() {
        let d = datum_core::Diagnostic::error(
            format!(
                "the jointed assembly cannot be put together: {} — a joint's assembly motion \
                 (the snap push / the keyed turn and push) is blocked, so its `assembleable` \
                 proof does not hold in this design",
                o.detail
            ),
            first.site.span,
        )
        .with_code("E0737");
        (Status::Fail, vec![d])
    } else if o.is_indeterminate() {
        let d = datum_core::Diagnostic::warning(
            format!(
                "the jointed assembly's insertion order is INDETERMINATE: {}",
                o.detail
            ),
            first.site.span,
        )
        .with_code("W0721");
        (Status::Indeterminate, vec![d])
    } else {
        (Status::Pass, Vec::new())
    }
}

/// `--allow-indeterminate` on `build` / `export` / `assembly` (set once in `main`).
static ALLOW_INDETERMINATE: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// Set when the gate admitted a write despite an INDETERMINATE joint proof
/// (`--allow-indeterminate`): the command still exits 3 (review 8) — the file exists,
/// the design was not verified.
static JOINT_INDETERMINATE_WRITTEN: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

static CIRCULATION_INDETERMINATE_WRITTEN: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// A would-be success becomes exit 3 after writing with an indeterminate proof.
fn gated_exit(code: ExitCode) -> ExitCode {
    if code != ExitCode::SUCCESS {
        return code;
    }
    if JOINT_INDETERMINATE_WRITTEN.load(std::sync::atomic::Ordering::Relaxed) {
        report::error(format_args!(
            "written with --allow-indeterminate, but a retained joint's proof is \
             INDETERMINATE — not verified, exit {EXIT_INDETERMINATE}"
        ));
        return ExitCode::from(EXIT_INDETERMINATE);
    }
    if CIRCULATION_INDETERMINATE_WRITTEN.load(std::sync::atomic::Ordering::Relaxed) {
        return ExitCode::from(EXIT_INDETERMINATE);
    }
    spring_report::written_exit(code)
}

/// Every retained joint's proofs (analytic + kernel) against the best available
/// backend: OCCT under the `occt` feature, else the stub (kernel proofs INDETERMINATE —
/// never a silent pass).
///
/// `DATUM_JOINT_KERNEL=off` forces the stub for the kernel half (a diagnostic knob: the
/// kernel proofs then read INDETERMINATE — exit 3 before a write — never a pass).
///
/// `DATUM_JOINT_MEMO=off` proves every joint on its own instead of reusing the verdict of
/// a structurally identical joint (the verdicts are identical; a debugging knob).
///
/// `roots` are the emitted deliverables ([`emit_roots`]): each joint is proven inside the
/// deliverable that holds it.
fn joint_report(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> datum_core::joint::JointReport {
    joint_report_with(design, roots, None)
}

/// [`joint_report`] with the kernel proofs `precomputed` (the gate-verdict cache) — see
/// [`datum_core::joint::report_for_with`].
fn joint_report_with(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    precomputed: Option<Vec<datum_core::joint::KernelProof>>,
) -> datum_core::joint::JointReport {
    let options = datum_core::joint::KernelOptions {
        memo: !std::env::var("DATUM_JOINT_MEMO").is_ok_and(|v| v == "off"),
    };
    if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        let mut backend = datum_core::geom::StubBackend::new();
        return datum_core::joint::report_for_with(
            design,
            roots,
            &mut backend,
            options,
            precomputed,
        );
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    datum_core::joint::report_for_with(design, roots, &mut backend, options, precomputed)
}

/// D13 enforcement of a computed joint report: render the kernel diagnostics (the
/// analytic ones were reported by the compile), print one verdict line per joint
/// (unless `table_printed`), and decide: any FAIL → exit 1; any INDETERMINATE → exit 3
/// unless `--allow-indeterminate`; else admit the write.
fn joint_gate(
    report: &datum_core::joint::JointReport,
    orders: &[(usize, datum_core::insertion::InsertionOrder)],
    source: &SourceMap,
    table_printed: bool,
) -> Result<(), ExitCode> {
    use datum_core::discharge::Status;
    if report.is_empty() {
        return Ok(());
    }
    let mut diags = report.kernel_diagnostics();
    let (order_status, order_diag) = insertion_verdict(report, orders);
    diags.extend(order_diag);
    report::diagnostics(&diags, source);
    if !table_printed {
        for (i, r) in report.rows.iter().enumerate() {
            report::line(format_args!(
                "joint #{i} {} `{}` ⟵ `{}`: {}",
                r.label,
                r.site.names.0,
                r.site.names.1,
                r.status().tag()
            ));
        }
        // An unjoined builder feature (W0723, reported by the compile) is INDETERMINATE.
        for line in report.unjoined_lines() {
            report::line(line);
        }
    }
    let joined = datum_core::joint::worst(report.status(), order_status);
    match joined {
        Status::Pass => Ok(()),
        Status::Fail => {
            if orders.iter().any(|(_, o)| {
                o.chain_diagnostics
                    .iter()
                    .any(|d| d.severity == datum_core::Severity::Error)
            }) {
                report::error(
                    "a ride's chain cannot be put together — nothing was written (see \
                     the errors above)",
                );
            } else {
                report::error(
                    "a retained joint failed its proofs — nothing was written (fix the \
                     joint, see the errors above)",
                );
            }
            Err(ExitCode::FAILURE)
        }
        Status::Indeterminate => {
            if ALLOW_INDETERMINATE.load(std::sync::atomic::Ordering::Relaxed) {
                JOINT_INDETERMINATE_WRITTEN.store(true, std::sync::atomic::Ordering::Relaxed);
                report::warning(
                    "a retained joint's proof is INDETERMINATE; writing anyway \
                     (--allow-indeterminate)",
                );
                Ok(())
            } else {
                report::error(format_args!(
                    "a retained joint's proof could not be decided (indeterminate) — \
                     nothing was written; exit {EXIT_INDETERMINATE} (pass --allow-indeterminate \
                     to write anyway)"
                ));
                Err(ExitCode::from(EXIT_INDETERMINATE))
            }
        }
    }
}

#[derive(Clone, Copy)]
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
struct StlOptions {
    deflection: f64,
    ascii_stl: bool,
}

#[cfg(feature = "occt")]
fn stl_warning(path: &Path, reason: &str, span: datum_core::Span) -> datum_core::Diagnostic {
    datum_core::Diagnostic::warning(
        format!("wrote `{}` as ASCII STL because {reason}", path.display()),
        span,
    )
    .with_code("W0517")
}

/// The default `--deflection` of the exported meshes (STL, 3MF), mm: the largest distance
/// between a mesh and the exact surface — the usual CAD export tolerance (Rhino's "maximum
/// distance, edge to surface" 0.01 mm), fine enough that a print shows no facets.
const MESH_DEFLECTION_MM: f64 = 0.01;

/// `--deflection` for `export`: a positive, finite mesh deflection in mm (a usage error
/// otherwise — the STL mesher would refuse it only after the STEP files were written).
fn parse_deflection(s: &str) -> Result<f64, String> {
    match s.trim().parse::<f64>() {
        Ok(v) if v.is_finite() && v > 0.0 => Ok(v),
        Ok(_) => Err("the mesh deflection must be a positive, finite number of mm".to_string()),
        Err(e) => Err(format!("not a number: {e}")),
    }
}

/// `datum export <PATH> -o <DIR>`: compile, then write every fabricated part as its own
/// `<part>.step` + `<part>.stl` into `output` (see [`part_export`]), then discharge the
/// obligations exactly like `build -o`. Exits:
///   - `2` on a usage / I/O problem: a missing entry path, an `-o` that exists but is not
///     a directory or cannot be created (`E0508`), or a design with nothing to fabricate
///     (`E0509`);
///   - `1` if the program is rejected, a part does not build (nothing is written), a
///     write / move fails (`E0510`; nothing from this export is kept, previous files are
///     untouched or restored), or an obligation FAILs;
///   - `3` if an obligation could not be measured; `0` otherwise.
fn run_export(
    file: &Path,
    output: &Path,
    options: StlOptions,
    check_obligations: bool,
    fem: bool,
) -> ExitCode {
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    // The output must be a DIRECTORY: refuse to clobber an existing file (the source
    // itself, a previous single-file export, …) before any compile work — and refuse a
    // single-file path (`-o part.stl`), which would otherwise become a DIRECTORY named
    // like a file (that is `datum build -o`).
    let ext = output
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if output.exists() && !output.is_dir() {
        report::refused(
            "E0508",
            format_args!(
                "`datum export -o` writes a DIRECTORY of per-part files; `{}` \
             exists and is not a directory — refusing to overwrite it",
                output.display()
            ),
        );
        return ExitCode::from(2);
    }
    if !output.is_dir() && matches!(ext.as_str(), "stl" | "step" | "stp" | "svg" | "dxf" | "3mf") {
        // `build -o` writes one file of every kind but a 3MF, which only the export writes
        // (one per deliverable, inside its directory).
        let hint = if ext == "3mf" {
            "the export writes each deliverable's `.3mf` inside it"
        } else {
            "or use `datum build -o` for one file"
        };
        report::refused(
            "E0508",
            format_args!(
                "`datum export -o` writes a DIRECTORY of per-part files; `{}` \
             names a single `.{ext}` file — pass a directory ({hint})",
                output.display()
            ),
        );
        return ExitCode::from(2);
    }
    let filename = file.display().to_string();
    let t_compile = std::time::Instant::now();
    let result = compile_machine(file);
    part_export::export_profile("compile (check)", t_compile);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    report::diagnostics(&result.diagnostics, &source);
    if let Err(code) = names_gate(&result, &source) {
        return code;
    }
    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to export");
        return ExitCode::from(2);
    };
    report::line(format_args!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    ));

    let t_plan = std::time::Instant::now();
    let plan = part_export::plan_parts(design, &result.emits);
    part_export::export_profile("plan parts", t_plan);
    for name in &plan.purchased {
        report::line(format_args!(
            "note: `{name}` is a purchased (standard) part — not fabricated, so not exported \
             (order it: `datum bom`; `datum build -o` writes its envelope)"
        ));
    }
    if plan.parts.is_empty() {
        report::refused(
            "E0509",
            "nothing to export: the design has no fabricated part (every \
             emitted deliverable is a purchased standard part)",
        );
        return ExitCode::from(2);
    }
    emit_layout_warnings(design, &emit_roots(&result), &source);

    match part_export::export_parts(
        design,
        &emit_roots(&result),
        &source,
        &plan,
        (output, &writes::Inputs::of(file, &result)),
        options,
        part_export::ExportChecks {
            obligations: check_obligations,
            fem,
        },
    ) {
        Ok(exported) => {
            report::diagnostics(&exported.warnings, &source);
            for p in &exported.parts {
                // A re-oriented part says so (W7 B7); every other line is unchanged.
                let oriented = p
                    .print_up
                    .map(|up| {
                        format!(
                            "; STL in print orientation, part {} up",
                            datum_core::process::describe_up(up)
                        )
                    })
                    .unwrap_or_default();
                // The file's own count: two mechanism files can share a part name.
                let copies = p.count;
                let times = if copies > 1 {
                    format!(" × {copies}")
                } else {
                    String::new()
                };
                // A named part (LANGUAGE.md §7.5) keeps its member name beside it.
                let member = p
                    .member
                    .as_ref()
                    .map(|m| format!(" (member `{m}`)"))
                    .unwrap_or_default();
                report::line(format_args!(
                    "part `{}`{member}{times} (deliverable `{}`): {} + {} ({} triangles{oriented}{})",
                    p.name,
                    p.deliverable,
                    p.step.display(),
                    p.stl.display(),
                    p.triangles,
                    // The thread geometry its STEP carries (LANGUAGE.md §11.4).
                    p.threads.replacen(", ", "; STEP with ", 1)
                ));
                if let Some((svg, dxf, thickness)) = &p.cut {
                    report::line(format_args!(
                        "  laser cut ({} mm stock): {} + {}",
                        datum_core::ir::format_value(*thickness),
                        svg.display(),
                        dxf.display()
                    ));
                }
            }
            // A mechanism assembly also gets its GLOBAL STEP (every part at its solved
            // pose, real threads, identical parts one product placed many times), planned
            // and committed together with the parts.
            for a in &exported.assemblies {
                report::line(format_args!(
                    "assembly `{}`: {} ({} parts at their solved poses{}, {})",
                    a.name,
                    a.step.display(),
                    a.members,
                    a.threads,
                    file_size(&a.step)
                ));
            }
            // Each deliverable's printed parts in one 3MF, for the slicer to arrange.
            for p in &exported.prints {
                report::line(format_args!(
                    "3MF `{}`: {} ({} print{}, {} cop{}, {})",
                    p.name,
                    p.path.display(),
                    p.objects,
                    if p.objects == 1 { "" } else { "s" },
                    p.copies,
                    if p.copies == 1 { "y" } else { "ies" },
                    file_size(&p.path)
                ));
            }
            let n = exported.parts.len();
            let plates = exported.parts.iter().filter(|p| p.cut.is_some()).count();
            let mut cuts = if plates > 0 {
                format!(" + {plates} SVG + {plates} DXF")
            } else {
                String::new()
            };
            if !exported.prints.is_empty() {
                cuts.push_str(&format!(" + {} 3MF", exported.prints.len()));
            }
            report::line(format_args!(
                "OK: wrote {n} part{} to {} ({n} STEP + {n} STL{cuts})",
                if n == 1 { "" } else { "s" },
                output.display()
            ));
            let t_dis = std::time::Instant::now();
            let code = if check_obligations {
                gated_exit(discharge_remaining_obligations(
                    design,
                    &source,
                    Within::Export,
                    fem,
                    &emit_roots(&result),
                    &exported.ways,
                ))
            } else {
                let n = result.deferred_obligations;
                let plural = if n == 1 { "" } else { "s" };
                report::line(format_args!(
                    "note: {} obligation{} not discharged (--no-check-obligations)",
                    n, plural
                ));
                gated_exit(ExitCode::SUCCESS)
            };
            part_export::export_profile("discharge obligations", t_dis);
            code
        }
        Err(err) => {
            report::diagnostics(&err.diags, &source);
            report::failed(&err.message);
            err.code
        }
    }
}

/// `datum export <PATH> --target <t> -o <DIR>`: the PARAMETRIC export ([`param_export`]),
/// after the same usage checks as the per-part export (a missing entry path, an `-o` that
/// exists and is not a directory or names a single file: `E0508`, exit 2).
fn run_target_export(args: &param_export::TargetArgs<'_>) -> ExitCode {
    if let Some(code) = missing_file_guard(args.file) {
        return code;
    }
    let output = args.output;
    let ext = output
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if output.exists() && !output.is_dir() {
        report::refused(
            "E0508",
            format_args!(
                "`datum export -o` writes a DIRECTORY of files; `{}` exists and is \
             not a directory — refusing to overwrite it",
                output.display()
            ),
        );
        return ExitCode::from(2);
    }
    if !output.is_dir()
        && matches!(
            ext.as_str(),
            "stl" | "step" | "stp" | "svg" | "dxf" | "ts" | "js"
        )
    {
        report::refused(
            "E0508",
            format_args!(
                "`datum export -o` writes a DIRECTORY of files; `{}` names a single \
             `.{ext}` file — pass a directory",
                output.display()
            ),
        );
        return ExitCode::from(2);
    }
    param_export::run(args)
}

/// Compile, build geometry, and discharge obligations only (no export). Exits
/// nonzero on a rejected program or a hard-FAILing obligation.
fn run_verify(file: &Path, fem: bool, motion: bool) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    let filename = file.display().to_string();
    let result = compile_machine(file);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    report::diagnostics(&result.diagnostics, &source);
    // Surface every deliverable + its effective process before discharging, so the
    // M6 per-part process is visible in `verify` too.
    report::line(format_args!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    ));

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to verify");
        return ExitCode::from(2);
    };
    let roots = emit_roots(&result);
    say_not_checked(design, &roots);
    let code = verify_design(design, &roots, &source, fem, motion);
    // The checks of springs and settled forces sweep the motions of their assembly themselves.
    let unswept = |scoped: &_, graph: &_| !spring_report::measured_at_all(scoped, graph);
    if let Some(motions) = datum_core::motion_check::position::motions_text(design, &roots, unswept)
    {
        report::line(format_args!(
            "NOT CHECKED: the motion of {motions}. `datum verify` measures the machine as built; \
             `datum assembly` sweeps it."
        ));
    }
    code
}

/// Says how many connectors no `emit` holds, which no check looks at. Returns it with how many join
/// nothing at all (W0368): no verdict says of either that they are fine.
fn say_not_checked(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> machine::LeftOut {
    let unjoined = datum_core::unjoined::unjoined(design, roots);
    let n = unjoined.not_checked.len();
    if n > 0 {
        let (connectors, join) = if n == 1 {
            ("connector", "joins")
        } else {
            ("connectors", "join")
        };
        let together = if unjoined.apart.is_empty() {
            ""
        } else {
            " together"
        };
        report::line(format_args!(
            "note: {n} {connectors} {join} parts that are not emitted{together} here: not checked"
        ));
    }
    machine::LeftOut {
        not_checked: n,
        joins_nothing: unjoined.joins_nothing.len(),
    }
}

/// All that `datum verify` proves of a compiled design and its emitted deliverables `roots`, reported as
/// it goes. (`datum optimize` calls a value feasible that comes out of this with
/// [`ExitCode::SUCCESS`].)
fn verify_design(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
    fem: bool,
    motion: bool,
) -> ExitCode {
    if let Err(code) = laser::verify(design, roots, source) {
        return code;
    }
    // A tilted gear chain still discharges (meshes are interference-free), so warn
    // about the off-axis layout here rather than let `verify` pass it silently.
    emit_layout_warnings(design, roots, source);
    // D13: `verify` writes nothing, so it runs the retained-joint proofs directly.
    let (joints, orders) = gate_verdict(design, roots);
    let jointed_roots: Vec<_> = orders
        .iter()
        .filter_map(|(scope, _)| joints.scopes.get(*scope)?.root)
        .collect();
    let reports = if motion {
        circulations(design, roots, false, true)
    } else {
        circulations(design, &jointed_roots, true, true)
    };
    let threading = reports.iter().fold(ExitCode::SUCCESS, |code, report| {
        combine_exit(
            code,
            status_exit(report_threading_circulation(report, source, motion)),
        )
    });
    let joint_verdict = if joints.is_empty() {
        None
    } else {
        report::table(
            "joint proofs",
            joints.status(),
            joints.rows.len(),
            &joints.render_table(),
            &joints.holds(),
        );
        let mut diags = joints.kernel_diagnostics();
        let (order_status, order_diag) = insertion_verdict(&joints, &orders);
        diags.extend(order_diag);
        report::diagnostics(&diags, source);
        Some(datum_core::joint::worst(joints.status(), order_status))
    };
    let mounting = Some((&joints, &orders[..]));
    let (spring_status, ways) = spring_report::check_roots(design, roots, source, mounting);
    let discharged = discharge_obligations(design, source, Within::Verify, fem, roots, &ways);
    let spring_status = datum_core::joint::worst(
        spring_status,
        spring_report::fem_status(design, roots, source, fem, None, true),
    );
    let discharged = combine_exit(discharged, status_exit(spring_status));
    let code = match joint_verdict {
        Some(datum_core::discharge::Status::Fail) => {
            report::error("a retained joint failed its proofs");
            ExitCode::FAILURE
        }
        Some(datum_core::discharge::Status::Indeterminate) if discharged == ExitCode::SUCCESS => {
            report::error(format_args!(
                "a retained joint's proof could not be decided (indeterminate) — exit \
                 {EXIT_INDETERMINATE}"
            ));
            ExitCode::from(EXIT_INDETERMINATE)
        }
        _ => discharged,
    };
    let code = combine_exit(code, threading);
    if motion {
        report_motion(code, design, &reports, source)
    } else {
        code
    }
}

/// `datum simulate <PATH> [-o DIR]`: compile, then run every FEM load case and discharge
/// the FEM obligations (see [`simulate`]). A rejected program is exit `1`; an `-o` that
/// exists and is not a directory is `E0811` (exit `2`, before anything runs).
fn run_simulate(file: &Path, output: Option<&Path>, motion: bool, fem: bool) -> ExitCode {
    let mut looked = ExitCode::SUCCESS;
    let code = simulate_design(file, output, motion, fem, &mut looked);
    combine_exit(code, looked)
}

/// Says `W0418` where the command takes a moved group for one part ([`CompileResult::into_machine`]). That is
/// no pass.
fn say_not_looked_into(result: &CompileResult, source: &SourceMap) -> ExitCode {
    match result.groups_not_looked_into() {
        Some(told) => {
            report::diagnostics(&[told], source);
            ExitCode::from(EXIT_INDETERMINATE)
        }
        None => ExitCode::SUCCESS,
    }
}

/// `looked`: whether it looked into all that it simulates.
fn simulate_design(
    file: &Path,
    output: Option<&Path>,
    motion: bool,
    fem: bool,
    looked: &mut ExitCode,
) -> ExitCode {
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    if let Some(out) = output {
        if out.exists() && !out.is_dir() {
            report::refused(
                "E0811",
                format_args!(
                    "`datum simulate -o` writes a DIRECTORY of VTU files; `{}` exists \
                 and is not a directory",
                    out.display()
                ),
            );
            return ExitCode::from(2);
        }
    }
    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source_map(&filename);
    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    report::diagnostics(&result.diagnostics, &source);
    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to simulate");
        return ExitCode::from(2);
    };
    // (A load case on one part has nothing to do with what the machine is put together from.)
    let is_sprung = !design.spring_sites.is_empty() || !design.rides.is_empty();
    let of_machine = is_sprung || design.fem_cases.iter().any(|c| c.assembly.is_some());
    if of_machine {
        *looked = say_not_looked_into(&result, &source);
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    // The fields are written only when the load cases run.
    let fields = match output.filter(|_| !motion || fem) {
        None => None,
        Some(dir) => {
            let inputs = writes::Inputs::of(file, &result);
            let targets = field_files(design, &result, dir);
            if let Err(why) = writes::keep(&inputs, &targets, "folder") {
                report::refused("E0510", format_args!("{why} — nothing was written"));
                return ExitCode::FAILURE;
            }
            match simulate::Fields::new(dir, inputs) {
                Ok(fields) => Some(fields),
                Err(e) => {
                    report::error(format_args!("cannot create a temporary folder: {e}"));
                    return ExitCode::from(2);
                }
            }
        }
    };
    let spring_fem = spring_report::fem_status(
        design,
        &emit_roots(&result),
        &source,
        !motion || fem,
        fields.as_ref(),
        motion,
    );
    if !motion {
        let code = simulate::simulate(
            design,
            &result.emits,
            &source,
            fields.as_ref(),
            &mut backend,
        );
        if !design.rides.is_empty() {
            println!(
                "note: {} ride(s) not checked for motion here (`datum simulate --motion`)",
                design.rides.len()
            );
        }
        return combine_exit(code, status_exit(spring_fem));
    }
    let fem_code = if fem {
        Some(simulate::simulate(
            design,
            &result.emits,
            &source,
            fields.as_ref(),
            &mut backend,
        ))
    } else {
        None
    };
    let roots = emit_roots(&result);
    let (springs, ways) = spring_report::check_roots(design, &roots, &source, None);
    gaps::not_judged(design, &ways);
    let code = combine_exit(
        fem_code.unwrap_or(ExitCode::SUCCESS),
        status_exit(datum_core::joint::worst(springs, spring_fem)),
    );
    report_motion(
        code,
        design,
        &circulations(design, &roots, false, false),
        &source,
    )
}

/// Every `.vtu` that `datum simulate -o dir` can write: one for each load case, and one for each
/// pose of a printed spring's (at most a pose for each root).
fn field_files(
    design: &datum_core::ir::Design,
    result: &CompileResult,
    dir: &Path,
) -> Vec<PathBuf> {
    let cases = datum_core::fem_run::fem_run_names(design, &result.emits);
    let poses = 1..=emit_roots(result).len().max(1);
    let springs = (design.fem_springs.iter()).flat_map(|id| {
        let site = id.0 + 1;
        (poses.clone()).map(move |pose| format!("spring-{site}-pose-{pose}"))
    });
    (cases.into_iter().map(|(.., stem)| stem))
        .chain(springs)
        .map(|stem| dir.join(format!("{stem}.vtu")))
        .collect()
}

/// The exit code of a motion verdict (`0` / `1` / `3`).
fn status_exit(status: datum_core::discharge::Status) -> ExitCode {
    match status {
        datum_core::discharge::Status::Pass => ExitCode::SUCCESS,
        datum_core::discharge::Status::Fail => ExitCode::FAILURE,
        datum_core::discharge::Status::Indeterminate => ExitCode::from(EXIT_INDETERMINATE),
    }
}

/// The worse of two exit codes: `2` (usage) and `1` (failure) beat `3` (indeterminate),
/// which beats `0`.
fn combine_exit(a: ExitCode, b: ExitCode) -> ExitCode {
    let rank = |c: &ExitCode| {
        if *c == ExitCode::SUCCESS {
            0
        } else if *c == ExitCode::from(EXIT_INDETERMINATE) {
            1
        } else if *c == ExitCode::FAILURE {
            2
        } else {
            3
        }
    };
    if rank(&b) > rank(&a) {
        b
    } else {
        a
    }
}

/// The exit code of what was measured, with that of the files to write: a failed write does not hide
/// a proven failure.
fn beside_a_write(measured: ExitCode, written: ExitCode) -> ExitCode {
    if measured == ExitCode::FAILURE {
        measured
    } else {
        combine_exit(measured, written)
    }
}

/// A circulation proof scoped to a deliverable. Only threaded rides use its margin.
struct Circulation {
    outcome: motion::MotionOutcome,
    reused: Option<String>,
    thread_span: Option<datum_core::Span>,
}

fn circulations(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    threaded_only: bool,
    reuse: bool,
) -> Vec<Circulation> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let mut seen = std::collections::BTreeSet::new();
    roots
        .iter()
        .copied()
        .filter(|root| seen.insert(*root))
        .filter_map(|root| {
            let scoped = design.scoped_to(root);
            let graph = datum_core::assembly::build_graph(&scoped);
            circulation(&scoped, &graph, threaded_only, reuse)
        })
        .collect()
}

fn circulation(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    threaded_only: bool,
    reuse: bool,
) -> Option<Circulation> {
    use datum_core::ir::RideAssembly;
    let ride = datum_core::ride::ride_in_graph(design, graph)?;
    let thread_span = match ride.assembly {
        RideAssembly::Thread { span, .. } => Some(span),
        _ => None,
    };
    if threaded_only && thread_span.is_none() {
        return None;
    }

    #[cfg(feature = "occt")]
    let kernel = format!("occt {}", datum_occt::occt_version());
    #[cfg(not(feature = "occt"))]
    let kernel = "stub";
    let cache = gate_cache::GateCache::from_env();
    let roots: Vec<_> = design.scope_root.into_iter().collect();
    let key = cache
        .as_ref()
        .map(|_| gate_cache::motion_key(design, &roots, &kernel));
    if let Some((cache, key)) = cache.as_ref().zip(key.as_ref()) {
        if let Some(v) = reuse.then(|| cache.load_motion(key)).flatten() {
            report::note(format_args!(
                "motion verdict reused from cache (key {})",
                key.hex
            ));
            return Some(Circulation {
                outcome: motion::MotionOutcome {
                    status: v.status,
                    shared_margin: v.shared_margin,
                    report: v.report,
                    diagnostics: v.diagnostics,
                    timings: Vec::new(),
                },
                reused: Some(key.hex.clone()),
                thread_span,
            });
        }
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    let outcome = motion::motion_outcome(design, graph, &mut backend);
    if let Some((cache, key)) = cache.as_ref().zip(key.as_ref()) {
        let verdict = gate_cache::MotionVerdict {
            status: outcome.status,
            shared_margin: outcome.shared_margin,
            report: outcome.report.clone(),
            diagnostics: outcome.diagnostics.clone(),
        };
        if let Err(e) = cache.store_motion(key, &verdict) {
            report::note(format_args!("the motion verdict could not be cached: {e}"));
        }
    }
    Some(Circulation {
        outcome,
        reused: None,
        thread_span,
    })
}

fn report_motion(
    mut code: ExitCode,
    design: &datum_core::ir::Design,
    reports: &[Circulation],
    source: &SourceMap,
) -> ExitCode {
    if reports.is_empty() {
        if design.spring_sites.is_empty() {
            report::line("OK: no rides to simulate (define one with `ride(...)`)");
        }
        return code;
    }
    for report in reports {
        motion::print_report(&report.outcome, source);
        code = combine_exit(code, status_exit(report.outcome.status));
    }
    report::line("timings (wall clock; not part of the deterministic report above):");
    for report in reports {
        if let Some(key) = &report.reused {
            report::line(format_args!(
                "  reused from the gate-verdict cache (key {key})"
            ));
        } else {
            for timing in &report.outcome.timings {
                report::line(timing);
            }
        }
    }
    code
}

fn threading_circulation_status(
    status: datum_core::discharge::Status,
    margin: f64,
) -> datum_core::discharge::Status {
    use datum_core::discharge::Status;
    use datum_core::ride_motion::SHARED_CLEARANCE_MARGIN;
    if status == Status::Pass && (margin.is_nan() || margin < SHARED_CLEARANCE_MARGIN) {
        Status::Indeterminate
    } else {
        status
    }
}

fn report_threading_circulation(
    report: &Circulation,
    source: &SourceMap,
    full_report: bool,
) -> datum_core::discharge::Status {
    use datum_core::discharge::Status;
    let Some(span) = report.thread_span else {
        return Status::Pass;
    };
    let motion = &report.outcome;
    let status = threading_circulation_status(motion.status, motion.shared_margin);
    report::finding(
        "circulation",
        status,
        status.tag(),
        "threading circulation proof",
    );
    if !full_report && !motion.diagnostics.is_empty() {
        report::diagnostics(&motion.diagnostics, source);
    }
    if status != motion.status {
        let margin = if motion.shared_margin.is_nan() {
            "unmeasured".to_string()
        } else {
            format!("{} mm", motion.shared_margin)
        };
        let d = datum_core::Diagnostic::warning(
            format!(
                "the threading circulation clearance is {margin}; at least {} mm is required",
                datum_core::ride_motion::SHARED_CLEARANCE_MARGIN,
            ),
            span,
        )
        .with_code("W0750");
        report::diagnostics(&[d], source);
    }
    status
}

fn circulation_gate(
    reports: &[Circulation],
    source: &SourceMap,
    full_report: bool,
) -> Result<(), ExitCode> {
    let status = reports
        .iter()
        .fold(datum_core::discharge::Status::Pass, |status, report| {
            datum_core::joint::worst(
                status,
                report_threading_circulation(report, source, full_report),
            )
        });
    require_threading_circulation(status)
}

fn require_threading_circulation(status: datum_core::discharge::Status) -> Result<(), ExitCode> {
    use datum_core::discharge::Status;
    match status {
        Status::Pass => Ok(()),
        Status::Fail => {
            report::error("the threading circulation proof failed — nothing was written");
            Err(ExitCode::FAILURE)
        }
        Status::Indeterminate if ALLOW_INDETERMINATE.load(std::sync::atomic::Ordering::Relaxed) => {
            CIRCULATION_INDETERMINATE_WRITTEN.store(true, std::sync::atomic::Ordering::Relaxed);
            report::warning("the threading circulation proof is INDETERMINATE; writing anyway (--allow-indeterminate)");
            Ok(())
        }
        Status::Indeterminate => {
            report::error("the threading circulation proof is INDETERMINATE — nothing was written (pass --allow-indeterminate to write anyway)");
            Err(ExitCode::from(EXIT_INDETERMINATE))
        }
    }
}

/// Compile, derive the connector-based assembly, and report it (Milestone 4):
/// print the deterministic assembly instructions, then the no-loose-parts (DOF)
/// verdict, the pairwise assembly-collision verdict, the fastener/tool
/// ACCESSIBILITY verdict (per bolted fastener: REACHABLE / OBSTRUCTED-by-part), and
/// the collision-free INSERTION ORDER (the ordered part list, or the blocked
/// parts). Exits:
///   - `1` if the program is rejected, OR any part is LOOSE, OR any pair COLLIDES,
///     OR any fastener is OBSTRUCTED, OR no insertion order exists;
///   - `3` if none of the above hard-fails but a collision / accessibility / order
///     result could NOT be confidently measured (indeterminate) — an unmeasured
///     result is not a pass, so it surfaces non-zero, mirroring `verify`/`build`
///     obligation discharge (which also exits `3` on indeterminate);
///   - `0` otherwise (genuinely all-clear: every result measured, none failing).
///
/// `output`: the file of the assembled STEP; `bodies`: the folder for one STL per body.
fn run_assembly(
    file: &Path,
    fem: bool,
    poses: usize,
    (output, bodies): (Option<&Path>, Option<&Path>),
) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    // The assembled export is STEP only — a wrong extension is a usage error (exit 2),
    // caught before any compile work.
    if let Some(out) = output {
        let ext = out
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if ext != "step" && ext != "stp" {
            report::refused(
                "E0501",
                format_args!(
                    "`datum assembly -o` writes an assembled STEP; `{}` is not a \
                 `.step` / `.stp` path",
                    out.display()
                ),
            );
            return ExitCode::from(2);
        }
    }
    let filename = file.display().to_string();
    let t_front = datum_core::profile::Stamp::now();
    let result = compile_machine(file);
    datum_core::ride_assembly::note("assembly: compile (load, parse, check, evaluate)", t_front);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    report::diagnostics(&result.diagnostics, &source);
    let inputs = writes::Inputs::of(file, &result);
    let kept = output.map_or(Ok(()), |out| keep_sources(&inputs, &[out.to_path_buf()]));
    if let Err(code) = kept {
        return code;
    }
    let writes = output.is_some() || bodies.is_some();
    if writes {
        if let Err(code) = names_gate(&result, &source) {
            return code;
        }
    }

    // Surface every deliverable + its effective process (the M6 per-part process).
    report::line(format_args!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    ));

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to assemble");
        return ExitCode::from(2);
    };

    // WHICH assembly: the EMITTED deliverable(s), never a non-emitted last-built shape
    // (each analysed on the design scoped to it, `Design::scoped_to`).
    let targets = assembly_targets(&result, design);
    let step = output.map(|out| ("-o", out, "assembled STEP"));
    let folder = bodies.map(|dir| ("--bodies", dir, "folder"));
    for (flag, path, what) in step.into_iter().chain(folder) {
        if let Some(code) = ambiguous_output(&targets, (flag, path), what) {
            return code;
        }
    }
    // The verdict cache: the laser plates, then each deliverable's report, are reused on an
    // unchanged design (and the spring checks a later `verify` / `export` runs are stored as
    // they are checked here).
    let digest = verdict_cache::Digest::of(design, &source);
    let roots = emit_roots(&result);
    emit_layout_warnings(design, &roots, &source);
    let left_out = say_not_checked(design, &roots);
    if let Err(code) = verdict_cache::laser_verify(design, &roots, &source, digest.as_ref()) {
        return code;
    }
    // The joint proofs run once for every deliverable; each section shows its own rows.
    // The gate's verdict (every deliverable's joint proofs + jointed insertion orders),
    // computed once — or reused from the gate-verdict cache.
    let t_phase = datum_core::profile::Stamp::now();
    let (all_joints, all_orders) = gate_verdict(design, &roots);
    datum_core::ride_assembly::note(
        "assembly: the gate verdict (joint proofs, jointed orders)",
        t_phase,
    );
    let fallback = result
        .part_name()
        .map(str::to_string)
        .or_else(|| {
            file.file_stem()
                .and_then(|s| s.to_str())
                .map(str::to_string)
        })
        .unwrap_or_else(|| "assembly".to_string());
    let several = targets.len() > 1;
    let orders = mounting_pose::Orders::new(design, &roots, &all_joints, &all_orders);
    let t_phase = datum_core::profile::Stamp::now();
    let force = spring_report::force_obligations(design, &roots, &source, Within::Export);
    let support = datum_core::joint::worst(
        force,
        spring_report::fem_status(design, &roots, &source, fem, None, true),
    );
    datum_core::ride_assembly::note("assembly: force obligations + FEM status", t_phase);
    let own = bodies::Own {
        design: file,
        inputs: &inputs,
    };
    // Known before anything is built. (Said with the other requirements, below.)
    let misplaced = writes && placed(design, &roots).has_hard_failure();
    let mut code = ExitCode::SUCCESS;
    let mut ways = Vec::new();
    for (i, t) in targets.iter().enumerate() {
        let asked = machine::Asked {
            poses,
            step: output.map(|out| (out, own)),
            bodies: bodies.map(|dir| (dir, own)),
            number: emit_number(design, t.root),
            misplaced,
            left_out,
        };
        if several {
            report::line(format_args!("== assembly `{}` ==", t.name));
        }
        let scoped = match t.root.filter(|_| !design.rides.is_empty()) {
            Some(root) => std::borrow::Cow::Owned(design.scoped_to(root)),
            None => datum_core::joint::scoped_design(design, t.root),
        };
        let joints = all_joints.for_deliverable(t.root, i == 0);
        // A named assembly's STEP top product is its name (LANGUAGE.md §7.5).
        let top = t
            .root
            .map(|r| {
                design
                    .part_name(r)
                    .map(str::to_string)
                    .unwrap_or_else(|| t.name.clone())
            })
            .unwrap_or_else(|| fallback.clone());
        // Everything the deliverable's report reads besides the design and the source (files
        // to write are never replayed).
        let unit = (!writes).then(|| {
            let inputs = (
                t.root,
                &top,
                &joints,
                &all_joints.scopes,
                &all_orders,
                i,
                support,
                poses,
                asked.number,
                left_out,
            );
            verdict_cache::Unit::new(
                "assembly",
                format!("assembly `{}`", t.name),
                digest.as_ref(),
                &inputs,
            )
        });
        let prefill = spring_report::prefill_for(
            digest.as_ref(),
            design,
            &roots,
            t.root,
            (&all_joints, &all_orders),
        );
        let (c, seen) = verdict_cache::run(unit.flatten().as_ref(), || {
            let _prefill = verdict_cache::Prefill::install(prefill);
            let mut seen = Vec::new();
            let code = assemble_deliverable(
                &scoped,
                &source,
                &top,
                joints,
                (&orders, orders.index(t.root).unwrap_or(usize::MAX)),
                (i == 0, support),
                (asked, &mut seen),
            );
            // Part of what the cache records and shows again.
            report::omitted();
            (code, seen)
        });
        code = combine_exit(code, c);
        ways.extend(seen);
    }
    if let Some(measured) = requirements(design, &source, fem, &roots, digest.as_ref(), &ways) {
        if code != ExitCode::SUCCESS {
            // The last word is not that of the requirements alone.
            report::error("the assembly itself did not pass its checks (above)");
        }
        code = beside_a_write(measured, code);
    }
    datum_core::ride_assembly::note("assembly: total", t_front);
    if misplaced {
        report::error(MISPLACED);
    }
    spring_report::written_exit(beside_a_write(status_exit(support), code))
}

/// The design's own requirements, measured as `datum verify` measures them. (Those on forces are
/// judged with the springs: [`spring_report::force_obligations`].) Kept by the verdict cache
/// unless a FEM run is part of it. `None`: there are none.
fn requirements(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    fem: bool,
    roots: &[datum_core::ir::ShapeId],
    digest: Option<&verdict_cache::Digest>,
    ways: &[gaps::Way],
) -> Option<ExitCode> {
    let measured_here = |o| !datum_core::discharge::is_spring_metric(o);
    if !design.obligations.iter().any(measured_here) {
        return None;
    }
    let what = "the requirements".to_string();
    let inputs = (roots, ways);
    let unit = (!fem).then(|| verdict_cache::Unit::new("requirements", what, digest, &inputs));
    Some(verdict_cache::run(unit.flatten().as_ref(), || {
        let t_phase = datum_core::profile::Stamp::now();
        let within = Within::Assembly;
        let code = discharge_remaining_obligations(design, source, within, fem, roots, ways);
        datum_core::ride_assembly::note("assembly: the requirements", t_phase);
        code
    }))
}

/// Why no file of a machine is written.
const REFUSED: &str = "a check that files have to pass did not pass";

/// Which `emit` of the program made it, from 1, as the requirements about places name it.
fn emit_number(design: &datum_core::ir::Design, root: Option<datum_core::ir::ShapeId>) -> usize {
    let of = root.and_then(|r| design.emit_numbers.get(&r));
    of.copied().unwrap_or(1)
}

/// One assembly `datum assembly` analyses: an emitted deliverable's name and shape
/// (`root: None` — a program whose only deliverable is a purchased part — analyses the
/// design's inferred root, as before).
struct AssemblyTarget {
    name: String,
    root: Option<datum_core::ir::ShapeId>,
}

/// The assemblies `datum assembly` analyses (W7 bug 2): exactly the emitted deliverable
/// when there is one; with several `emit`s each one that is an ASSEMBLY (more than one
/// leaf member), in emit order (a shape emitted twice once) — or the first deliverable
/// when none is. Never a non-emitted shape built last.
fn assembly_targets(
    result: &CompileResult,
    design: &datum_core::ir::Design,
) -> Vec<AssemblyTarget> {
    let mut seen = std::collections::BTreeSet::new();
    let emitted: Vec<AssemblyTarget> = result
        .emits
        .iter()
        .filter_map(|e| e.shape.map(|r| (e, r)))
        .filter(|(_, r)| seen.insert(*r))
        .map(|(e, r)| AssemblyTarget {
            name: e.name.clone(),
            root: Some(r),
        })
        .collect();
    if emitted.len() <= 1 {
        return if emitted.is_empty() {
            vec![AssemblyTarget {
                name: result.part_name().unwrap_or("assembly").to_string(),
                root: None,
            }]
        } else {
            emitted
        };
    }
    let is_assembly = |t: &AssemblyTarget| {
        t.root
            .is_some_and(|r| datum_core::assembly::leaf_members(design, r).len() > 1)
    };
    if emitted.iter().any(is_assembly) {
        emitted.into_iter().filter(is_assembly).collect()
    } else {
        emitted.into_iter().take(1).collect()
    }
}

/// Exit 2 when the path of `flag` holds one assembly (`what` it is written as) and there are
/// several.
fn ambiguous_output(
    targets: &[AssemblyTarget],
    (flag, out): (&str, &Path),
    what: &str,
) -> Option<ExitCode> {
    if targets.len() <= 1 {
        return None;
    }
    let names: Vec<&str> = targets.iter().map(|t| t.name.as_str()).collect();
    report::error(format_args!(
        "`{flag} {}` is ambiguous: the program emits {} assemblies ({}), and one {what} holds one of \
         them. Emit one assembly per file (or run `datum assembly` without `{flag}` to check them all).",
        out.display(),
        names.len(),
        names.join(", ")
    ));
    Some(ExitCode::from(2))
}

/// `datum assembly` for ONE deliverable: `design` is scoped to it (its root graph,
/// lowering and insertion order are the deliverable's), `joints` its joint rows; `top`
/// names the assembled STEP's top product. `orders` settles its insertion order, as the
/// `index`-th emitted deliverable ([`mounting_pose`]). `first` runs the design-wide
/// insertion-channel check (once per run). `ways` gets what its motions have seen of the
/// requirements.
fn assemble_deliverable(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    top: &str,
    joints: datum_core::joint::JointReport,
    (orders, index): (&mounting_pose::Orders<'_>, usize),
    (first, force): (bool, datum_core::discharge::Status),
    (asked, ways): (machine::Asked<'_>, &mut Vec<gaps::Way>),
) -> ExitCode {
    use datum_core::assembly::{build_graph, instructions, solve};
    let output = asked.step.map(|(out, _)| out);

    // Derive the part graph and SOLVE positions from the connector graph.
    let t_phase = datum_core::profile::Stamp::now();
    let graph = build_graph(design);

    // Reject a gear train the closed-form solver cannot place (3+ meshing gears —
    // the IR carries no mesh bearing angle). Producing collinearly-stacked geometry
    // would be silently wrong (false collisions / hidden ones), so we surface the
    // localized diagnostic and exit nonzero instead. A single gear pair is fine.
    let train_diags = datum_core::assembly::gear_train_diagnostics(design, &graph);
    if !train_diags.is_empty() {
        report::diagnostics(&train_diags, source);
        report::error(
            "the assembly has a gear train that cannot be placed (needs an explicit \
             mesh bearing angle, not yet modeled)",
        );
        return ExitCode::FAILURE;
    }

    let solved = solve(design, &graph);
    let unplaced = datum_core::stack_height::diagnostics(design, &graph);
    if !unplaced.is_empty() {
        report::diagnostics(&unplaced, source);
        return assemble_the_rest(design, source, &graph, &solved);
    }
    // The assembly CHECK VIEW (printed threads as conservative cylinders, screwed parts
    // as their turn envelopes) for collision / access / insertion; the design itself for
    // the retention proofs and the export. Identical to `design` without printed threads.
    let check = datum_core::mechanism::check_view(design);

    // (4) Deterministic, ordered assembly instructions.
    let steps = instructions(design, &graph);
    report::steps("Assembly instructions", &steps.render());
    datum_core::ride_assembly::note("assembly: graph, solve, check view, instructions", t_phase);

    if graph.is_empty() {
        report::line("note: no assembly members (a single-solid design has nothing to assemble)");
        return ExitCode::SUCCESS;
    }

    // Report redundant positioning edges (a part reachable by more than one
    // connector path). These do not re-position anything — the first derivation is
    // kept — but they still contribute to the DOF tally (a second bolt pins spin),
    // so this is an informational note, never an error or a loop.
    // (W6b) The joints between consecutive links of a ride are articulated by the ride,
    // not redundant positioning; the rides' build-phase closure is reported here.
    let ride_joints = datum_core::ride::ride_resolved_joints(design, &graph);
    let redundant = solved
        .redundant_connectors
        .iter()
        .filter(|c| !ride_joints.contains(c))
        .count();
    if redundant > 0 {
        let n = redundant;
        let plural = if n == 1 { "" } else { "s" };
        report::line(format_args!(
            "note: {n} redundant positioning connector{plural} (a part reached by more than one \
             connector path); the first derivation is kept for placement"
        ));
    }
    for line in datum_core::ride::build_phase_summary(design, &graph) {
        report::line(&line);
    }

    // The collision check, the insertion-order search and the dovetail proofs read none of
    // the other checks' results: they start now on two lanes of their own (threads with
    // their own backends, `phases`), while this thread runs the motion check and the
    // retention proofs; the report waits for each where it prints it. The dovetail proofs
    // follow the collision check on its lane (both lower the design itself, once). The
    // lanes the available memory does not hold (`phases::plan`; `DATUM_CONCURRENT_PHASES=off`:
    // none) leave their checks at their place, on this thread.
    // The gate already solved (or the cache recalled) the order of every JOINTED
    // deliverable and folded it into the joint rows; this deliverable's is reused.
    let (scopes, gate_orders) = orders.gate();
    let gate_order = deliverable_gate_order(scopes, gate_orders, &graph).cloned();
    let uncertified = uncertified_joints(&joints);
    let plan = phases::plan(graph.parts.len());
    if datum_core::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile] assembly: lanes: {} of {} (insertion {}, collision {}, springs \
             {}; {} parts)",
            plan.lanes(),
            phases::LANES,
            plan.insertion,
            plan.collision,
            plan.springs,
            graph.parts.len()
        );
    }
    phases::lower_check_view_ahead(plan.checks_on_lanes(), &check);
    std::thread::scope(|scope| {
        let check = &check;
        let (graph, solved) = (&graph, &solved);
        let uncertified = &uncertified;
        let mut collision_lane = phases::Lane::new(plan.collision);
        let mut insertion_lane = phases::Lane::new(plan.insertion);
        let jobs = CheckJobs {
            collision: collision_lane.add(move || {
                let t_phase = datum_core::profile::Stamp::now();
                let collision = collision_report(check, design, graph);
                datum_core::ride_assembly::note("assembly: collision", t_phase);
                collision
            }),
            order: match gate_order {
                Some(o) => phases::Job::Ready(o),
                None => insertion_lane.add(move || {
                    let t_phase = datum_core::profile::Stamp::now();
                    let order = orders.order(index, || {
                        insertion_order_with(check, graph, solved, uncertified)
                    });
                    datum_core::ride_assembly::note("assembly: insertion order", t_phase);
                    order
                }),
            },
            dovetails: if design.dovetails.is_empty() {
                phases::Job::Ready(datum_core::dovetail::DovetailReport::default())
            } else {
                collision_lane.add(move || {
                    let t_phase = datum_core::profile::Stamp::now();
                    let r = dovetail_report(design, graph, solved);
                    datum_core::ride_assembly::note("assembly: dovetails", t_phase);
                    r
                })
            },
            plan,
        };
        collision_lane.start(scope, "datum-collision");
        insertion_lane.start(scope, "datum-insertion");
        report_checks(
            Deliverable {
                design,
                source,
                output,
                top,
                graph,
                solved,
                check,
                asked,
            },
            joints,
            gate_orders,
            (first, force),
            jobs,
            ways,
        )
    })
}

fn report_loose(design: &datum_core::ir::Design, loose: &datum_core::assembly::LooseReport) {
    if loose.has_loose() {
        for l in &loose.loose {
            let residual = if l.residual.is_empty() || l.detail.is_some() {
                String::new()
            } else {
                format!(": residual free DOF {}", l.residual.describe())
            };
            let detail = l
                .detail
                .as_ref()
                .map(|d| format!(": {d}"))
                .unwrap_or_default();
            let dovetail_only = l.reason == datum_core::assembly::LooseReason::Unretained
                && !l.claims.is_empty()
                && l.claims
                    .iter()
                    .all(|c| datum_core::assembly::claim_is_dovetail(design, c));
            report::loose(
                l.reason.status(),
                format_args!(
                    "part #{} ({}){residual}{detail}",
                    l.member,
                    if dovetail_only {
                        "not held in its dovetail: nothing holds the slide back out"
                    } else {
                        l.reason.label()
                    },
                ),
            );
        }
    } else {
        report::line("no loose parts: every sub-part is constrained to ground");
    }
}

fn report_pairs(collision: &datum_core::assembly_collision::CollisionReport) {
    for p in &collision.pairs {
        report::check(
            "part pairs",
            p.status,
            p.status.tag(),
            format_args!("parts #{} / #{} — {}", p.a, p.b, p.detail),
        );
    }
}

/// The checks of an assembly in which a part has no place: what is loose or collides whatever that place is.
fn assemble_the_rest(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> ExitCode {
    let root = datum_core::history::assembly_root(design);
    let placed = root.and_then(|root| datum_core::stack_height::placed_only(design, root));
    let design = placed.as_ref().map_or(design, |(placed, _)| placed);
    let (loose, retention) = loose_report(design, graph, solved, &[]);
    let retention = datum_core::retention::retention_diagnostics(design, &retention);
    report::diagnostics(&retention, source);
    report_loose(design, &loose);
    let check = datum_core::mechanism::check_view(design);
    let collision = collision_report(&check, design, graph);
    report_pairs(&collision);
    let collides = collision
        .pairs
        .iter()
        .any(|p| p.status == datum_core::discharge::Status::Fail);
    if loose.has_definite_loose() {
        report::error("the assembly has loose (under-constrained) part(s)");
        return ExitCode::FAILURE;
    }
    if collides {
        report::error("the assembly has colliding part(s)");
        return ExitCode::FAILURE;
    }
    report::error(format_args!(
        "not every part of the assembly has its place (indeterminate), so no more of it was checked; \
         treat as NOT verified — exit {EXIT_INDETERMINATE}"
    ));
    ExitCode::from(EXIT_INDETERMINATE)
}

/// The gate's insertion order [`assemble_deliverable`] reuses for the deliverable over
/// `graph` (a jointed deliverable's: the gate solved it on the same graph), if any.
fn deliverable_gate_order<'a>(
    scopes: &[datum_core::joint::JointScope],
    gate_orders: &'a [(usize, datum_core::insertion::InsertionOrder)],
    graph: &datum_core::assembly::AssemblyGraph,
) -> Option<&'a datum_core::insertion::InsertionOrder> {
    gate_orders
        .iter()
        .find(|(scope, _)| scopes.get(*scope).is_some_and(|s| s.graph == *graph))
        .map(|(_, o)| o)
}

/// The checks [`assemble_deliverable`] runs off the main thread (as [`CheckJobs::plan`]
/// says), read where the report prints them.
struct CheckJobs<'scope> {
    collision: phases::Job<'scope, datum_core::assembly_collision::CollisionReport>,
    order: phases::Job<'scope, datum_core::insertion::InsertionOrder>,
    dovetails: phases::Job<'scope, datum_core::dovetail::DovetailReport>,
    /// The lanes: with a check of the report on one ([`phases::Plan::checks_on_lanes`]) the
    /// main thread also runs its own checks (an unsettled motion check, the accessibility
    /// scan) before waiting on them; the motion check's spring half runs on its side lane
    /// with [`phases::Plan::springs`].
    plan: phases::Plan,
}

/// One deliverable as [`report_checks`] reads it.
struct Deliverable<'a> {
    design: &'a datum_core::ir::Design,
    source: &'a SourceMap,
    output: Option<&'a Path>,
    top: &'a str,
    graph: &'a datum_core::assembly::AssemblyGraph,
    solved: &'a datum_core::assembly::SolveResult,
    /// The assembly check view ([`datum_core::mechanism::check_view`]).
    check: &'a datum_core::ir::Design,
    asked: machine::Asked<'a>,
}

/// The checks of [`assemble_deliverable`] and their report, in report order: the settled
/// motion, loose parts and retention, collision, motion, accessibility, insertion order,
/// joints, dovetails, springs, channels, circulation, the assembled STEP and the exit code.
fn report_checks(
    deliverable: Deliverable<'_>,
    joints: datum_core::joint::JointReport,
    gate_orders: &[(usize, datum_core::insertion::InsertionOrder)],
    (first, force): (bool, datum_core::discharge::Status),
    jobs: CheckJobs<'_>,
    ways: &mut Vec<gaps::Way>,
) -> ExitCode {
    let Deliverable {
        design,
        source,
        output,
        top,
        graph,
        solved,
        check,
        asked,
    } = deliverable;
    let machine = machine::Machine::new((design, graph, solved), source, top, asked);
    let steps = asked.poses;
    // (2) No-loose-parts (DOF) check, then the geometric RETENTION proof for every
    // form-fit `nest` (lift out / spin) the DOF tally could not settle by itself.
    let t_phase = datum_core::profile::Stamp::now();
    let side = jobs.plan.springs;
    let settled_motion = datum_core::spring_statics::requested(design)
        .then(|| motion_report(check, design, graph, side, steps));
    datum_core::ride_assembly::note("assembly: settled motion", t_phase);
    let stops = settled_motion
        .as_ref()
        .map_or(&[][..], |m| &m.statics.stops);
    let t_phase = datum_core::profile::Stamp::now();
    let (loose, retention) = loose_report(design, graph, solved, stops);
    datum_core::ride_assembly::note("assembly: retention", t_phase);
    machine.retention(&retention);
    let mut retention_diags = datum_core::retention::retention_diagnostics(design, &retention);
    if let Some(motion) = &settled_motion {
        retention_diags.extend(datum_core::retention::preload_diagnostics(
            design,
            graph,
            &loose,
            &retention,
            &motion.statics,
        ));
    }
    report::diagnostics(&retention_diags, source);
    report_loose(design, &loose);

    // With the jobs on their own threads, this thread runs its own remaining checks (an
    // unsettled motion check, the accessibility scan) before it waits for them; otherwise
    // each runs at its place in the report below.
    let has_motion = !(design.mech_joints.is_empty() && design.spring_sites.is_empty());
    let early = jobs.plan.checks_on_lanes();
    let unsettled_motion = (early && settled_motion.is_none() && has_motion)
        .then(|| motion_check(check, design, graph, side, steps));
    let early_access = early.then(|| accessibility_check(check, graph, solved));

    // (3) Assembly collision in the solved positions.
    let collision = jobs.collision.get();
    report_pairs(&collision);
    // A `panel_mount(hole, part, nut)`'s nut against every member but its own part.
    for n in &collision.nuts {
        report::check(
            "panel nuts",
            n.status,
            n.status.tag(),
            format_args!(
                "panel nut of part #{} / part #{} — {}",
                n.part, n.member, n.detail
            ),
        );
    }
    for w in &collision.washers {
        report::check(
            "washers",
            w.status,
            w.status.tag(),
            format_args!(
                "washer at connector #{} / part #{} — {}",
                w.connector, w.member, w.detail
            ),
        );
    }
    for pair in &collision.bolt_hardware {
        report::check(
            "washers",
            pair.status,
            pair.status.tag(),
            format_args!(
                "washer at connector #{} / {} at connector #{} — {}",
                pair.washer_connector,
                pair.other_kind.name(),
                pair.other_connector,
                pair.detail
            ),
        );
    }
    for pair in &collision.bolts {
        let [a, b] = &pair.names;
        report::check(
            "bolts",
            pair.status,
            pair.status.tag(),
            format_args!("{a} / {b} — {}", pair.detail),
        );
    }
    report::line(format_args!(
        "collision: {} pair(s) clear, {} colliding, {} indeterminate",
        collision.passed(),
        collision.failed(),
        collision.indeterminate()
    ));
    // The screwed parts the check view could not turn (W0771): every check below that reads
    // them is left INDETERMINATE.
    let turn_warnings: Vec<datum_core::Diagnostic> = collision
        .untraced
        .iter()
        .map(|u| u.warning(design))
        .collect();
    report::diagnostics(&turn_warnings, source);
    report::diagnostics_once(&collision.warnings, source);

    // (MECHANISMS) The motion check: every declared range swept with the loops solved at
    // every sample; no two parts may collide anywhere along it, no joint leave its range.
    let motion = settled_motion.or_else(|| {
        let unsettled = || motion_check(check, design, graph, side, steps);
        has_motion.then(|| unsettled_motion.unwrap_or_else(unsettled))
    });
    if let Some(r) = &motion {
        print_teeth(design, graph, r, source);
        ways.extend(print_motion(design, graph, r, asked.number));
    }
    machine.report(motion.as_ref(), &loose);

    // (BUILD 1) Fastener / tool ACCESSIBILITY in the solved positions: per bolted
    // fastener, can a tool reach the head along the fastener axis from outside
    // without hitting another part? REACHABLE / OBSTRUCTED-by-part / indeterminate.
    // The verdict is read by the mounting order: with the parts that are in when a bolt goes in.
    let mut access = early_access.unwrap_or_else(|| accessibility_check(check, graph, solved));
    let order = jobs.order.get();
    let covered = access.judge_in_order(design, graph, &order);
    report::diagnostics(&covered, source);
    report::diagnostics(&order.grip_warnings(design, graph), source);
    if access.fasteners.is_empty() {
        report::line("accessibility: no bolted fasteners to check");
    } else {
        for f in &access.fasteners {
            // Headline by the lattice STATUS (`tag()`), not by `reach.label()`:
            // an Indeterminate fastener must read INDETERMINATE, never a
            // self-contradictory "REACHABLE: … left indeterminate".
            report::check(
                "screw access",
                f.status,
                f.tag(),
                format_args!("fastener at connector #{} — {}", f.connector, f.detail),
            );
        }
        report::line(format_args!(
            "accessibility: {} fastener(s) reachable, {} obstructed, {} indeterminate",
            access.reachable(),
            access.obstructed(),
            access.indeterminate()
        ));
    }

    // (BUILD 2) Collision-free INSERTION ORDER: does an order exist to add the parts
    // one by one, each slid into its seat along its insertion axis (+Z) without
    // colliding with the already-placed parts? Report the found order, or the
    // blocked parts.
    // (W5) The retained-joint proofs run first: an ALTERED joint (review 9) gets no
    // certified insertion interference below.
    // (The gate's order of a JOINTED deliverable is reused: `assemble_deliverable`.)
    let joint_orders = gate_orders.to_vec();
    report::order("insertion order", &order);
    if order.is_ordered() {
        report::line(format_args!(
            "insertion order: {}",
            render_insertion_order(&order.order)
        ));
        // Printed screws / mechanism joints: the mounting instructions are written from
        // the VERIFIED order (each step was swept along its recorded direction).
        if datum_core::mounting::applies(design)
            || !order.rigid_paths.is_empty()
            || order.withdrawal_pre.iter().any(Option::is_some)
            || !order.spring_steps.is_empty()
            || !order.hardware.is_empty()
            || !design.dovetails.is_empty()
            || order.in_place.is_some()
        {
            let m = datum_core::mounting::instructions(design, graph, solved, &order);
            report::steps("Mounting instructions (verified order)", &m.render());
        }
    }
    // (W6b) A ride's chain that cannot be assembled: its localized E0763–E0767 (with `-o`
    // the pre-write gate reports them, below).
    // (Its W0771s, a screwed part the view could not turn, were printed with the collisions.)
    let chain: Vec<datum_core::Diagnostic> = order
        .chain_diagnostics
        .iter()
        .filter(|d| !turn_warnings.contains(d))
        .cloned()
        .collect();
    let has_spring_report = !collision.springs.poses.is_empty()
        || !collision.springs.diagnostics.is_empty()
        || motion
            .as_ref()
            .is_some_and(|r| r.statics.equilibrium.is_some() || !r.statics.diagnostics.is_empty());
    if output.is_none() && !has_spring_report && !chain.is_empty() {
        report::diagnostics(&chain, source);
    }

    // (BUILD 3) INSERTION-CHANNEL verification: for every `insertion_channel` node, the
    // carved channel is rebuilt (the SAME derivation the lowering uses) and VERIFIED to
    // CLEAR its insert — a straight-line path sweep of the seated insert along the entry
    // normal against the carved body, plus a ~0 seat overlap. This is the "verified, not
    // hoped" gate: a kernel offset/copy-fusion quirk or a mis-seated insert is caught
    // here. (The insert is a CARVING REFERENCE, not an assembled part, so it is correctly
    // absent from the loose-parts / insertion-order checks above.)
    // (W5) RETAINED JOINTS: every joint's analytic + kernel proofs, as a table.
    if !joints.is_empty() {
        report::table(
            "joint proofs",
            joints.status(),
            joints.rows.len(),
            &joints.render_table(),
            &joints.holds(),
        );
    }
    // DOVETAILS: every dovetail's proofs (the analytic ones again, and the measured ones on
    // the built halves), as a table; the measured failures as localized diagnostics.
    let dovetails = jobs.dovetails.get();
    if !dovetails.is_empty() {
        report::table(
            "dovetail proofs",
            dovetails.status(),
            dovetails.rows.len(),
            &dovetails.render_table(),
            &dovetails.holds(),
        );
        let diags = dovetails.kernel_diagnostics(design);
        report::diagnostics(&diags, source);
    }

    let t_phase = datum_core::profile::Stamp::now();
    let springs = motion
        .as_ref()
        .map_or(datum_core::discharge::Status::Pass, |motion| {
            let status =
                spring_report::render(design, source, &collision.springs, motion, Some(&order));
            if motion.statics.applies() && loose.has_definite_loose() {
                datum_core::discharge::Status::Fail
            } else if motion.statics.applies() && loose.has_pending() {
                datum_core::joint::worst(status, datum_core::discharge::Status::Indeterminate)
            } else {
                status
            }
        });
    // The verdict cache: the spring checks `verify` / `export` run for this deliverable's
    // root, stored from these very measurements where they are provably the same.
    spring_report::prefill_from_assembly(
        spring_report::Assembled {
            design,
            graph,
            check,
            springs: &collision.springs,
            motion: motion.as_ref(),
            order: &order,
            order_from_gate: deliverable_gate_order(&joints.scopes, gate_orders, graph).is_some(),
            uncertified: &uncertified_joints(&joints),
            retention: &retention_diags,
            loose: &loose,
        },
        source,
    );

    // (Insertion channels are design-wide nodes: verified once, with the first
    // deliverable.)
    let channels = if first {
        channel_report(design)
    } else {
        Default::default()
    };
    if !channels.channels.is_empty() {
        for c in &channels.channels {
            report::check(
                "insertion channels",
                c.status,
                c.status.tag(),
                format_args!("insertion channel — {}", c.detail),
            );
        }
        report::line(format_args!(
            "channel insertion: {} verified, {} blocked, {} indeterminate",
            channels.verified(),
            channels.blocked(),
            channels.indeterminate()
        ));
    }

    let writes = output.is_some() || asked.bodies.is_some();
    let joint_gate_result = if writes {
        let result = joint_gate(&joints, &joint_orders, source, true);
        if result == Err(ExitCode::FAILURE) {
            if asked.bodies.is_some() {
                machine.list_bodies(Some(Err(REFUSED)));
            }
            return ExitCode::FAILURE;
        }
        result
    } else {
        Ok(())
    };
    let circulation = circulation(design, graph, true, true);
    let circulation_status = circulation
        .as_ref()
        .map_or(datum_core::discharge::Status::Pass, |report| {
            report_threading_circulation(report, source, false)
        });
    datum_core::ride_assembly::note(
        "assembly: the spring report, channels, circulation",
        t_phase,
    );

    // (EXPORT) The assembled multi-body STEP, when asked for. Written even if a check
    // failed (it is a faithful picture of the solve); a refusal (unplaced member,
    // unplaceable fastener, writer failure) is told beside the verdict.
    let mut unwritten = ExitCode::SUCCESS;
    if writes {
        // D13: the shared pre-write gate runs BEFORE the assembled STEP is written
        // (the joint proofs were just computed for the table — the same verdict).
        let circulation = require_threading_circulation(circulation_status);
        let springs = spring_report::allow_write(datum_core::joint::worst(springs, force));
        unwritten = combine_exit(
            combine_exit(
                joint_gate_result.err().unwrap_or(ExitCode::SUCCESS),
                circulation.err().unwrap_or(ExitCode::SUCCESS),
            ),
            springs.err().unwrap_or(ExitCode::SUCCESS),
        );
    }
    let refused = unwritten != ExitCode::SUCCESS || asked.misplaced;
    let written = asked.bodies.map(|into| {
        if asked.misplaced {
            return Err("a part is not where it is required to be".to_string());
        }
        if refused {
            return Err(REFUSED.to_string());
        }
        bodies::write(&machine, into, output, MESH_DEFLECTION_MM).map_err(|e| {
            report::diagnostics(&e.diags, source);
            report::failed(&e.message);
            unwritten = combine_exit(unwritten, e.code);
            e.message
        })
    });
    machine.list_bodies(
        written
            .as_ref()
            .map(|w| w.as_deref().map_err(String::as_str)),
    );
    // Both or neither.
    let refused = refused || written.is_some_and(|w| w.is_err());
    if let Some((out, own)) = asked.step.filter(|_| !refused) {
        let bodies = asked.bodies.map(|(dir, _)| machine.body_files(dir));
        let barred = own.bars(out, &bodies.unwrap_or_default());
        let step = || assembly_step(design, graph, solved, top, (own.inputs, out));
        match barred.map_or_else(|| Ok(step()), Err) {
            Err(why) => {
                report::refused("E0510", format_args!("{why} — it was not written"));
                unwritten = combine_exit(unwritten, ExitCode::FAILURE);
            }
            Ok(Ok(summary)) => report::line(&summary),
            Ok(Err(diags)) => {
                report::diagnostics(&diags, source);
                report::error("the assembled STEP was not written");
                let code = if diags.is_empty() { 2 } else { 1 };
                unwritten = combine_exit(unwritten, ExitCode::from(code));
            }
        }
    }

    // Exit nonzero on a loose part, a confident collision, an OBSTRUCTED fastener,
    // no insertion order found, OR a channel that does not clear its insert. An
    // indeterminate (unmeasured) collision / accessibility / order / channel result is
    // NOT a pass: it surfaces as exit 3, exactly as an indeterminate obligation does in
    // `verify`/`build`. Only a fully-measured, all-clear assembly reaches the affirmative
    // `OK:` line and exit 0 — we never print "all clear" while a result is unmeasured
    // (that would be self-contradictory and could green-light CI on an un-checked
    // collision/order/channel).
    if output.is_none() && !joints.is_empty() {
        let diags = joints.kernel_diagnostics();
        report::diagnostics(&diags, source);
    }
    let measured = if loose.has_definite_loose() {
        report::error("the assembly has loose (under-constrained) part(s)");
        ExitCode::FAILURE
    } else if joints.status() == datum_core::discharge::Status::Fail {
        report::error("a retained joint failed its proofs");
        ExitCode::FAILURE
    } else if circulation_status == datum_core::discharge::Status::Fail {
        ExitCode::FAILURE
    } else if dovetails.status() == datum_core::discharge::Status::Fail {
        report::error("a dovetail failed its proofs");
        ExitCode::FAILURE
    } else if collision.has_collision() {
        if collision.springs.diagnostics.iter().any(|d| {
            d.severity == datum_core::Severity::Error && d.code.as_deref() == Some("E0741")
        }) {
            report::error("a printed spring failed its root embedment or attachment proof");
        } else {
            report::error("the assembly has colliding part(s)");
        }
        ExitCode::FAILURE
    } else if motion
        .as_ref()
        .is_some_and(|m| m.statics.status() == datum_core::discharge::Status::Fail)
    {
        report::error("the settled assembly failed its spring or stop proofs");
        ExitCode::FAILURE
    } else if motion
        .as_ref()
        .is_some_and(|m| m.status() == datum_core::discharge::Status::Fail)
    {
        let of_teeth = |m: &datum_core::motion_check::MotionReport| {
            (m.teeth.iter()).any(|t| t.status == datum_core::discharge::Status::Fail)
        };
        report::error(match motion.as_ref().is_some_and(of_teeth) {
            true => "a `gear_drive` lacks teeth where its gears need them",
            false => {
                "the mechanism's motion fails (parts collide along it, a joint leaves its \
                 range, or a loop does not close)"
            }
        });
        ExitCode::FAILURE
    } else if access.has_obstruction() {
        report::error(
            "the assembly has OBSTRUCTED fastener(s) (one cannot be put in and tightened, or \
             does not reach its thread)",
        );
        ExitCode::FAILURE
    } else if order.has_no_order() {
        report::error("the assembly has no collision-free insertion order");
        ExitCode::FAILURE
    } else if force == datum_core::discharge::Status::Fail {
        if datum_core::spring_statics::requested(design) {
            report::error("a spring or settled effort obligation failed");
        } else {
            report::error("a spring force obligation failed");
        }
        ExitCode::FAILURE
    } else if channels.has_blocked() {
        report::error(
            "an insertion channel does not clear its insert (a carved channel fouls / \
             mis-seats the insert)",
        );
        ExitCode::FAILURE
    } else {
        let indeterminate = circulation_status == datum_core::discharge::Status::Indeterminate
            || collision.indeterminate() > 0
            || access.indeterminate() > 0
            || order.is_indeterminate()
            || channels.indeterminate() > 0
            || loose.has_pending()
            || springs == datum_core::discharge::Status::Indeterminate
            || force == datum_core::discharge::Status::Indeterminate
            || motion
                .as_ref()
                .is_some_and(|m| m.status() == datum_core::discharge::Status::Indeterminate)
            || joints.status() == datum_core::discharge::Status::Indeterminate
            || dovetails.status() == datum_core::discharge::Status::Indeterminate;
        if indeterminate {
            if dovetails.status() == datum_core::discharge::Status::Indeterminate {
                report::warning("a dovetail's proof could not be decided (indeterminate)");
            }
            if loose.has_pending() {
                report::warning("a part is not proven to be held, nor to be loose (indeterminate)");
            }
            if collision.indeterminate() > 0 {
                report::warning(format_args!(
                    "{} collision pair(s) could not be confidently measured (indeterminate)",
                    collision.indeterminate()
                ));
            }
            if access.indeterminate() > 0 {
                report::warning(format_args!(
                    "{} fastener(s) could not be confidently checked for accessibility \
                     (indeterminate)",
                    access.indeterminate()
                ));
            }
            if order.no_way.is_some() {
                report::warning(
                    "no order was found in which everything goes in, and nothing shows that there is none \
                     (indeterminate): free the way that is told above, or make sure by hand that the \
                     part goes in",
                );
            } else if order.is_indeterminate() {
                report::warning(
                    "the insertion order could not be confidently decided (indeterminate)",
                );
            }
            if joints.status() == datum_core::discharge::Status::Indeterminate {
                report::warning("a retained joint's proof could not be decided (indeterminate)");
            }
            if channels.indeterminate() > 0 {
                report::warning(format_args!(
                    "{} insertion channel(s) could not be confidently verified \
                     (indeterminate)",
                    channels.indeterminate()
                ));
            }
            // No hard fail, but the assembly was not fully measured — an unmeasured
            // result must not read as "OK". Surface non-zero (exit 3) instead.
            report::error(format_args!(
                "the assembly could not be fully measured (indeterminate); \
                 treat as NOT verified — exit {EXIT_INDETERMINATE}"
            ));
            ExitCode::from(EXIT_INDETERMINATE)
        } else {
            if unwritten == ExitCode::SUCCESS {
                let of_these = if asked.left_out.not_checked > 0 {
                    " of the parts that are emitted here"
                } else {
                    ""
                };
                match asked.left_out.joins_nothing {
                    0 => report::line(format_args!(
                        "OK: assembly is fully constrained, with no collisions, all fasteners \
                         reachable{of_these}, a collision-free insertion order, and every \
                         insertion channel clears its insert"
                    )),
                    n => report::line(format_args!(
                        "OK, but for {n} connector(s) that join nothing (W0368, above): they are \
                         not checked. The assembly without them is fully constrained, with no \
                         collisions, a collision-free insertion order, and every insertion \
                         channel clears its insert"
                    )),
                }
            }
            ExitCode::SUCCESS
        }
    };
    beside_a_write(measured, unwritten)
}

/// Emit a deterministic BILL OF MATERIALS of the design's purchasable standard parts.
///
/// Compiles the source through the same front end as `check` (rejecting a malformed
/// design with localized diagnostics + exit 1), then groups the design's standard
/// parts into counted, deterministically-sorted line items and prints the BOM table
/// to stdout. A design with ZERO standard parts prints an empty-BOM line and exits 0
/// (not an error). Exit codes: 0 on success, 1 if the design is rejected at compile
/// time, 2 on a usage / I/O error (missing file — surfaced by the pipeline as a read
/// failure) or the defensive "compiled but no IR" internal case.
fn run_bom(file: &Path) -> ExitCode {
    use datum_core::bom::Bom;

    // A usage / I/O error (a missing path) is exit 2, distinct from a compile
    // rejection (exit 1): the design was never even read, so it was not "rejected".
    if let Some(code) = missing_file_guard(file) {
        return code;
    }

    let filename = file.display().to_string();
    let result = compile_machine(file);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    // Surface non-fatal diagnostics (warnings) to stderr, leaving stdout for the BOM.
    report::diagnostics(&result.diagnostics, &source);

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to bill");
        return ExitCode::from(2);
    };

    // Pure datum-core: group → sort → render. Deterministic by construction (a
    // BTreeMap-keyed grouping), so two runs print a byte-identical table.
    let bom = Bom::of_emits(design, &result.emits);
    if let Some(too_many) = bom.error() {
        report::diagnostics(&[too_many], &source);
        return ExitCode::from(1);
    }
    print!("{}", bom.render());
    // The NAMED parts the deliverables hold (LANGUAGE.md §7.5), when the design names any.
    let parts = datum_core::naming::parts_list(design, &emit_roots(&result));
    if !parts.is_empty() {
        println!("named parts:");
        let qty_w = parts
            .iter()
            .map(|l| l.qty.to_string().len())
            .max()
            .unwrap_or(1)
            .max(3);
        let name_w = parts.iter().map(|l| l.name.len()).max().unwrap_or(4).max(4);
        println!(
            "{:>qty_w$}  {:<name_w$}  {:<8}  Member",
            "Qty", "Name", "Kind"
        );
        println!(
            "{}  {}  --------  ------",
            "-".repeat(qty_w),
            "-".repeat(name_w)
        );
        for l in &parts {
            println!(
                "{:>qty_w$}  {:<name_w$}  {:<8}  {}",
                l.qty,
                l.name,
                if l.assembly { "assembly" } else { "part" },
                l.member.as_deref().unwrap_or("-")
            );
        }
        let total: usize = parts.iter().filter(|l| !l.assembly).map(|l| l.qty).sum();
        println!("total: {} names, {total} named parts", parts.len());
    }
    ExitCode::SUCCESS
}

/// Compile, select the single emitted deliverable, project its four standard views,
/// and write a deterministic SVG to `output`.
///
/// Mirrors [`run_build`] (minus the export-format/deflection/obligations machinery):
/// `missing_file_guard` (exit 2) → reject a non-`.svg` output extension as a usage error
/// (exit 2, BEFORE compiling) → `compile_input` → `accepted()` gate (render diagnostics,
/// exit 1) → surface non-error notes → `result.design` (exit 2 if none) →
/// `select_export_target` (reused; multiple emits + one `-o` ⇒ exit 2) →
/// `describe_deliverables` → the cfg-paired `draw`. A degenerate part that projects no
/// visible edges is the hard error E0470 (exit 1), never a blank SVG. `color` is the
/// `--color` flag: when set, the cfg `draw` also projects the part's front faces and the
/// renderers fill them with distinct colors (M11) — off by default (a clean line drawing).
fn run_draw(file: &Path, output: &Path, color: bool, section_args: &[String]) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }

    // The output extension selects the format: `.svg` / `.pdf` (vector) or `.png`
    // (raster). Reject any other extension as a usage error (exit 2) BEFORE compiling —
    // `draw` writes only these three, and there is no `check` fallback for a bad `-o`.
    let format = match datum_core::draw::SheetFormat::of(output) {
        Ok(format) => format,
        Err(why) => {
            report::error(why);
            return ExitCode::from(2);
        }
    };

    // `--section <axis>=<offset>` specs are a usage concern: a malformed one (or more than
    // fit one sheet) is exit 2, BEFORE compiling. A well-formed plane that misses the part
    // is a design-level E0484 (exit 1), decided later against the built geometry.
    let mut sections = Vec::with_capacity(section_args.len());
    for arg in section_args {
        match datum_core::draw::parse_section_spec(arg) {
            Ok(spec) => sections.push(spec),
            Err(msg) => {
                report::error(&msg);
                return ExitCode::from(2);
            }
        }
    }
    if sections.len() > datum_core::draw::MAX_SECTIONS {
        report::error(format_args!(
            "too many --section views ({}); at most {} fit one sheet",
            sections.len(),
            datum_core::draw::MAX_SECTIONS
        ));
        return ExitCode::from(2);
    }

    let filename = file.display().to_string();
    let result = compile_machine(file);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    // Surface any non-error notes (e.g. the obligation-deferred note) with carets.
    report::diagnostics(&result.diagnostics, &source);

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to draw");
        return ExitCode::from(2);
    };

    // `emit` controls which deliverable is drawn (same rule as `build`): exactly one
    // emit selects THAT emit's shape; multiple emits + one `-o` is a usage error (exit 2).
    let emitted = match select_export_target(&result, output) {
        Ok(e) => e,
        Err(code) => return code,
    };

    let inputs = writes::Inputs::of(file, &result);
    if let Err(code) = keep_sources(&inputs, &[output.to_path_buf()]) {
        return code;
    }

    // The title block names the SINGLE selected deliverable (amendment F): its `emit`
    // name, not the `describe_deliverables` sentence. `select_export_target` guaranteed
    // exactly one emit, so the slice has exactly one element here. Its span localizes a
    // section-view error (E0484) at the `emit` that produced the drawn part.
    let (title, emit_span) = match result.emits.as_slice() {
        [one] => (one.name.clone(), one.span),
        // Defensive: `select_export_target` already rejected the zero/many cases.
        _ => (filename.clone(), datum_core::Span::new(0, 0)),
    };

    // Surface every deliverable + its effective process alongside the draw.
    println!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    );

    let output = (output, format);
    match draw(
        design,
        emitted,
        (&inputs, output.0, output.1),
        &title,
        color,
        &sections,
        emit_span,
    ) {
        Ok((message, warnings)) => {
            report::diagnostics(&warnings, &source);
            println!("{message}");
            ExitCode::SUCCESS
        }
        Err(diags) => {
            report::diagnostics(&diags, &source);
            report::error("drawing export failed");
            ExitCode::FAILURE
        }
    }
}

/// Lower the EMITTED deliverable, project its four standard views, and write a
/// deterministic drawing to `output` in the format chosen by its extension: `.svg`
/// (vector text), `.pdf` (vector bytes), or `.png` (raster bytes). All three serialize
/// the SAME projected `Drawing` (via `render_svg` / `render_pdf` / `render_png`), so they
/// can never disagree. Mirrors [`export`] (the lowering is IDENTICAL): a made-solid emit
/// lowers its recorded shape; a pure purchased part lowers its envelope. `title` names the
/// deliverable in the title block. The per-view warnings from `project_drawing` are printed as `note:` lines
/// (amendment D/F — a dropped view is never silent). An all-views-empty projection
/// surfaces as the E0470 diagnostic. Returns a success line, or diagnostics.
#[cfg(feature = "occt")]
fn draw(
    design: &datum_core::ir::Design,
    emitted: &datum_core::eval::EmittedDeliverable,
    (inputs, output, format): (&writes::Inputs, &Path, datum_core::draw::SheetFormat),
    title: &str,
    color: bool,
    sections: &[datum_core::draw::SectionSpec],
    emit_span: datum_core::Span,
) -> Result<Built, Vec<datum_core::Diagnostic>> {
    use datum_core::assembly_export::plan_spring_assembly;
    use datum_core::geom::{lower_shape_to_with_warnings, lower_standard_part};
    use datum_core::{Diagnostic, Span};
    use datum_occt::OcctBackend;
    use datum_render::pictures::Painter;

    let mut backend = OcctBackend::new();
    let (handle, build_warnings) = match emitted.shape {
        Some(root) => {
            if let Some((plan, warnings)) = plan_spring_assembly(design, root, &mut backend)? {
                let handle = plan
                    .compound(&mut backend)
                    .map_err(|e| vec![e.into_diagnostic(emit_span)])?;
                (handle, warnings)
            } else {
                let lowered = lower_shape_to_with_warnings(design, &mut backend, root)?;
                (lowered.handle, lowered.warnings)
            }
        }
        None => {
            let Some(part) = emitted.purchased(design) else {
                return Err(vec![Diagnostic::error(
                    "nothing to draw: the emitted deliverable has no buildable geometry",
                    Span::new(0, 0),
                )
                .with_code("E0403")]);
            };
            let h = lower_standard_part(part, &mut backend)
                .map_err(|e| vec![e.into_diagnostic(part.span)])?;
            (h, Vec::new())
        }
    };

    let version = gate_cache::DATUM_VERSION.to_string();
    // `--color` (`color`) opts into the shaded views: `project_drawing_with` ALSO asks for a
    // picture of each view and the sheet holds it instead of the lines (the PNG switches to
    // RGB). Off by default — a clean black-on-white line drawing, byte-for-byte the
    // wireframe output.
    let (mut drawing, warnings) = if color {
        let mut painter = Painter::new().map_err(|e| vec![e.into_diagnostic(emit_span)])?;
        shaded_drawing(
            &mut painter,
            &mut backend,
            handle,
            title.to_string(),
            version,
        )
    } else {
        datum_core::draw::project_drawing(&mut backend, handle, title.to_string(), version)
    }
    .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
    // `--section` views: cut, project and attach each requested plane. Any failure (a
    // plane missing the part, lying on a face, cutting no material) is the localized
    // E0484 at the `emit` that produced the part — never a blank view.
    drawing.sections = datum_core::draw::project_sections(&mut backend, handle, sections)
        .map_err(|e| vec![e.into_diagnostic(emit_span)])?;
    // A dropped view is never silent (amendment D/F): print each per-view warning.
    for w in &warnings {
        println!("note: {w}");
    }
    // Nor is a nudged section plane: the sheet's label says so, and so does the CLI.
    for sec in drawing.sections.iter().filter(|s| s.nudged()) {
        println!(
            "note: {} lies on a planar face of the part; cut at {}={} instead (the label says so)",
            sec.spec.label(),
            sec.spec.axis.letter(),
            datum_core::ir::format_value(sec.cut_offset),
        );
    }

    // A `std::fs::write` failure is a plain error Diagnostic (no code), matching the
    // surrounding pattern.
    let sheet = format.render(&drawing.layout());
    let files = [(output.to_path_buf(), sheet.as_slice())];
    writes::write(inputs, &files, "file").map_err(|e| {
        vec![match e {
            writes::NotWritten::Source(why) => kept_diagnostic(why, "nothing was written"),
            writes::NotWritten::Failed(_, e) => Diagnostic::error(
                format!("could not write {}: {e}", output.display()),
                Span::new(0, 0),
            ),
        }]
    })?;
    let message = format!(
        "OK: wrote {} ({}, {}){}{}",
        output.display(),
        format.label(),
        file_size(output),
        if color { " (colored)" } else { "" },
        match sections.len() {
            0 => String::new(),
            1 => " (1 section view)".to_string(),
            n => format!(" ({n} section views)"),
        }
    );
    Ok((message, build_warnings))
}

/// A drawing of `shape` whose views are shaded pictures.
#[cfg(feature = "occt")]
fn shaded_drawing(
    painter: &mut datum_render::pictures::Painter,
    backend: &mut datum_occt::OcctBackend,
    shape: datum_core::geom::Handle,
    title: String,
    version: String,
) -> datum_core::geom::GeometryResult<(datum_core::draw::Drawing, Vec<String>)> {
    let shade = &mut |b: &mut _, h, p: &_| painter.render_view(b, h, p);
    datum_core::draw::project_drawing_with(backend, shape, title, version, Some(shade))
}

/// Without the `occt` feature there is no kernel to project the drawing.
#[cfg(not(feature = "occt"))]
fn draw(
    _design: &datum_core::ir::Design,
    _emitted: &datum_core::eval::EmittedDeliverable,
    _output: (&writes::Inputs, &Path, datum_core::draw::SheetFormat),
    _title: &str,
    _color: bool,
    _sections: &[datum_core::draw::SectionSpec],
    _emit_span: datum_core::Span,
) -> Result<Built, Vec<datum_core::Diagnostic>> {
    report::error(
        "this `datum` was built without a geometry kernel (--no-default-features); \
         `draw` needs the `occt` feature",
    );
    Err(vec![])
}

/// Run `datum robot-plan <FILE> -o <DIR>`: compile + solve the assembly, build the
/// deterministic robot-plan manifest, render one own-frame shaded sheet (with the grip
/// overlay) per sub-part, and write `plan.json` + the sheets into `output`.
///
/// The compile / select path mirrors `assembly` (a missing file is exit 2, a rejected
/// design exit 1). Robot-plan MEASURES each part's grasp, so — exactly like `draw` — a build
/// without the `occt` feature can never measure: every grasp is INDETERMINATE and the command
/// exits `3` (never a fabricated plan), before touching the kernel. The OCCT-gated
/// [`robot_plan`] does the measurement + rendering under the feature.
fn run_robot_plan(file: &Path, output: &Path, infer: bool) -> ExitCode {
    // A missing path is a usage / I/O error (exit 2), not a compile rejection (exit 1).
    if let Some(code) = missing_file_guard(file) {
        return code;
    }
    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source_map(&filename);

    if !result.accepted() {
        return report::rejected(&result, &source, &filename);
    }
    // Surface any non-error notes (e.g. the obligation-deferred note) with carets.
    report::diagnostics(&result.diagnostics, &source);

    #[cfg(feature = "occt")]
    let inputs = writes::Inputs::of(file, &result);
    // Surface every deliverable + its effective process (the M6 per-part process).
    println!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    );

    let Some(design) = result.design.as_ref() else {
        report::error("internal: compile succeeded but produced no IR to plan");
        return ExitCode::from(2);
    };
    // (With `--infer` the parts are those of an import, and no connector is read.)
    #[cfg(feature = "occt")]
    let looked = match infer {
        true => ExitCode::SUCCESS,
        false => say_not_looked_into(&result, &source),
    };

    // No-OCCT gate (exactly like `draw`): robot-plan can only MEASURE grasps with the kernel;
    // without it every grasp is INDETERMINATE, so the plan is never produced — exit 3. Under
    // `--infer` the arity of a multi-body import is also unknown without the kernel (the
    // explode is a build-time op), so it is Indeterminate for the same reason.
    #[cfg(not(feature = "occt"))]
    {
        let _ = (design, output, infer, &result);
        report::error(format_args!("this `datum` was built without a geometry kernel (--no-default-features); `robot-plan` \
             needs the `occt` feature to MEASURE each part's grasp{} — INDETERMINATE, so no \
             plan was produced (exit 3)",
            if infer {
                " (and to explode a multi-body import for `--infer`)"
            } else {
                ""
            }
        ));
        ExitCode::from(3)
    }
    #[cfg(feature = "occt")]
    {
        // `--infer` reconstructs the motion from the geometry of a multi-body import instead of
        // the declared connectors. Its give-ups are INDETERMINATE (exit 3), distinct from a
        // hard failure (exit 1) — a genuinely un-inferrable assembly is not a tool error.
        if infer {
            return match robot_plan_infer(design, &result, (&inputs, output), &source) {
                Ok(message) => {
                    println!("{message}");
                    ExitCode::SUCCESS
                }
                Err(err) => {
                    report::diagnostics(&err.diags, &source);
                    eprintln!("{}", err.message);
                    err.code
                }
            };
        }
        // The EMITTED assembly, as `datum assembly` picks it: never what else the program built.
        let targets = assembly_targets(&result, design);
        if let Some(code) = ambiguous_output(&targets, ("-o", output), "robot plan") {
            return code;
        }
        let target = targets.first();
        if let Some(t) = target.filter(|_| result.emits.len() > 1) {
            report::note(format_args!("the plan is for `{}`", t.name));
        }
        let design = datum_core::joint::scoped_design(design, target.and_then(|t| t.root));
        match robot_plan(&design, (&inputs, output), &source) {
            Ok(message) => {
                println!("{message}");
                looked
            }
            Err(diags) => {
                report::diagnostics(&diags, &source);
                report::error("robot-plan failed");
                ExitCode::FAILURE
            }
        }
    }
}

/// [`writes::keep`] for every file of a robot plan, before the first is written and again once
/// its folder is there.
#[cfg(feature = "occt")]
fn keep_plan_sources(
    inputs: &writes::Inputs,
    output: &Path,
    manifest: &datum_core::robot_plan::Manifest,
) -> Result<(), Vec<datum_core::Diagnostic>> {
    let parts = (manifest.parts.iter()).flat_map(|p| [&p.image, &p.grab_image]);
    let steps = manifest.steps.iter().map(|s| &s.image);
    let targets: Vec<PathBuf> = (parts.chain(steps))
        .chain([&manifest.start_image])
        .map(|name| output.join(name))
        .chain([output.join("plan.json")])
        .collect();
    writes::keep(inputs, &targets, "folder").map_err(|why| {
        let outcome = format!("nothing was written to `{}`", output.display());
        vec![kept_diagnostic(why, outcome)]
    })
}

/// One picture or the plan of a robot plan.
#[cfg(feature = "occt")]
fn write_plan_file(
    inputs: &writes::Inputs,
    path: &Path,
    bytes: &[u8],
) -> Result<(), datum_core::Diagnostic> {
    writes::write(inputs, &[(path.to_path_buf(), bytes)], "folder").map_err(|e| match e {
        writes::NotWritten::Source(why) => {
            kept_diagnostic(why, format_args!("`{}` was not written", path.display()))
        }
        writes::NotWritten::Failed(_, e) => datum_core::Diagnostic::error(
            format!("could not write {}: {e}", path.display()),
            datum_core::Span::new(0, 0),
        ),
    })
}

/// Build the robot-plan manifest, render one own-frame shaded sheet per sub-part (with its
/// grip overlay), and write `plan.json` + the sheets into `output`.
///
/// EACH member is lowered SEPARATELY in its OWN feeder frame (not the assembled seat
/// placement handed back by the solver), so its pick/feeder image shows the part as
/// presented at the feeder — the frame the manifest's own-frame grasp was measured in. The
/// grip point + jaw-close direction (from the manifest `Grip`) are drawn on each sheet.
/// `plan.json` is deterministic (a `Vec`-ordered manifest, finiteness-gated before
/// serialization); the shaded PNGs are per-machine GPU renders (like `draw --color`). Every
/// failure is a localized diagnostic, never a panic. Returns a success line, or diagnostics.
#[cfg(feature = "occt")]
fn robot_plan(
    design: &datum_core::ir::Design,
    (inputs, output): (&writes::Inputs, &Path),
    source: &SourceMap,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    use datum_core::assembly::{build_graph, solve};
    use datum_core::draw::{GripOverlay, GripperOverlay, ReferenceMarker};
    use datum_core::geom::{lower_shape_to, lower_shape_to_with_warnings, GeometryBackend, Handle};
    use datum_core::robot_plan::{build_manifest, MotionStep};
    use datum_core::{Diagnostic, Span};
    use datum_occt::OcctBackend;

    // A plain-error diagnostic (no code) for an I/O failure — matching the `draw` path.
    let io_err = |msg: String| vec![Diagnostic::error(msg, Span::new(0, 0))];

    let graph = build_graph(design);
    let solved = solve(design, &graph);

    let mut backend = OcctBackend::new();
    // The manifest measures each part's OWN-FRAME grasp box via the backend; an ungraspable
    // / disconnected / non-finite part is a localized E06xx diagnostic (exit 1).
    let manifest = build_manifest(design, &graph, &solved, &mut backend).map_err(|d| vec![d])?;
    let mut painter = datum_render::pictures::Painter::new()
        .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;

    keep_plan_sources(inputs, output, &manifest)?;

    // The output DIRECTORY (created if missing) receives plan.json + the per-part sheets.
    std::fs::create_dir_all(output).map_err(|e| {
        io_err(format!(
            "could not create output directory {}: {e}",
            output.display()
        ))
    })?;

    keep_plan_sources(inputs, output, &manifest)?;

    // The project's canonical version (the workspace VERSION file), embedded at compile time.
    let version = gate_cache::DATUM_VERSION.to_string();

    // Render one own-frame shaded sheet per member, with its grip overlay. `zip` pairs each
    // graph member with its plan in the SAME solved order (both are member-ordered `Vec`s),
    // so no indexing can panic even if the lengths ever drifted.
    for (part, plan) in graph.parts.iter().zip(manifest.parts.iter()) {
        // OWN FRAME: lower THIS member's shape subtree at its CAD frame — NOT the assembled
        // seat placement — so the sheet is the part as fed to the robot.
        let lowered = lower_shape_to_with_warnings(design, &mut backend, part.shape)?;
        report::diagnostics(&lowered.warnings, source);
        let (mut drawing, warnings) = shaded_drawing(
            &mut painter,
            &mut backend,
            lowered.handle,
            plan.name.clone(),
            version.clone(),
        )
        .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
        // A dropped view is never silent — print each per-view warning.
        for w in &warnings {
            println!("note: {w}");
        }
        // Attach the measured grip(s) as own-frame overlays: the grasp point + the jaw-close
        // span (position ± close_axis · jaw_width/2). The layout projects them into all four
        // views consistently.
        drawing.overlays = plan
            .grip
            .iter()
            .map(|g| GripOverlay {
                position: g.position,
                close_axis: g.close_axis,
                half_len_mm: g.jaw_width_mm * 0.5,
            })
            .collect();
        let png = drawing.render_png();
        let path = output.join(&plan.image);
        write_plan_file(inputs, &path, &png).map_err(|e| vec![e])?;

        // The "how to grab" sheet: the SAME own-frame shaded part, but with a two-jaw parallel
        // gripper drawn straddling the measured grasp (fingers offset along the close axis,
        // approaching along the grip's approach axis), in a distinct color. The plain
        // `part-N.png` above stays clean (crosshair + jaw span only); this adds the gripper.
        drawing.grippers = plan
            .grip
            .iter()
            .map(|g| GripperOverlay {
                position: g.position,
                close_axis: g.close_axis,
                approach: g.approach,
                jaw_width_mm: g.jaw_width_mm,
            })
            .collect();
        let grab_png = drawing.render_png();
        let grab_path = output.join(&plan.grab_image);
        write_plan_file(inputs, &grab_path, &grab_png).map_err(|e| vec![e])?;
    }

    // --- Whole-assembly BUILD-SEQUENCE images: start + one after each motion step ---
    //
    // So an AI can watch the build progress: `start.png` shows the ground part seated with each
    // mated part held at its `start_pose` standoff; then one image after every motion step
    // (Insert seats along −Z, Twist locks about +Z). Each image marks the WORLD ORIGIN (the
    // datum reference every part is placed against) in a distinct colour.
    //
    // Lower each member ONCE in its own frame; the base handle is reused (transformed) at every
    // configuration — `translate`/`rotate_z` return FRESH handles, so the base stays valid.
    let mut base_handles: Vec<Handle> = Vec::with_capacity(graph.parts.len());
    for part in &graph.parts {
        let (h, _placements) = lower_shape_to(design, &mut backend, part.shape)?;
        base_handles.push(h);
    }

    // The current world pose of each member: a translation plus an accumulated +Z twist (poses
    // are Rz + translation only). The ground (member 0) seats from the start; every mated part
    // is held at its `start_pose` (+Z standoff, identity rotation), ready to insert.
    let mut trans: Vec<[f64; 3]> = Vec::with_capacity(manifest.parts.len());
    let mut twist: Vec<f64> = Vec::with_capacity(manifest.parts.len());
    for (i, plan) in manifest.parts.iter().enumerate() {
        trans.push(if i == 0 {
            plan.seat.translation
        } else {
            plan.start_pose.translation
        });
        twist.push(0.0);
    }

    // The datum-reference marker: the world origin plus short +X/+Y/+Z axis stubs, drawn on
    // every assembly-state image in its own colour.
    let ref_marker = ReferenceMarker {
        position: [0.0, 0.0, 0.0],
        axis_len_mm: 12.0,
    };

    // Render the assembly at the CURRENT pose set: place each member (rotate_z twist, then
    // translate), compound, shaded-project, mark the datum origin, and write `filename`.
    let mut render_state = |backend: &mut OcctBackend,
                            trans: &[[f64; 3]],
                            twist: &[f64],
                            filename: &str|
     -> Result<(), Vec<Diagnostic>> {
        let mut handles: Vec<Handle> = Vec::with_capacity(base_handles.len());
        for (i, &base) in base_handles.iter().enumerate() {
            let rotated = backend
                .rotate_z(base, twist[i])
                .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
            let placed = backend
                .translate(rotated, trans[i][0], trans[i][1], trans[i][2])
                .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
            handles.push(placed);
        }
        let root = backend
            .compound(&handles)
            .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
        let (mut drawing, warnings) = shaded_drawing(
            &mut painter,
            backend,
            root,
            "assembly".to_string(),
            version.clone(),
        )
        .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
        for w in &warnings {
            println!("note: {w}");
        }
        drawing.reference_markers = vec![ref_marker];
        let png = drawing.render_png();
        let path = output.join(filename);
        write_plan_file(inputs, &path, &png).map_err(|e| vec![e])
    };

    // start.png — the retracted, aligned start configuration.
    render_state(&mut backend, &trans, &twist, &manifest.start_image)?;

    // Walk the mated parts' motion paths in the SAME order the manifest built its `steps`,
    // applying each step to its part's current pose, then rendering the resulting state.
    let mut step_idx = 0usize;
    for (i, plan) in manifest.parts.iter().enumerate().skip(1) {
        for step in &plan.path {
            match step {
                MotionStep::Insert { axis, distance_mm } => {
                    trans[i][0] += axis[0] * distance_mm;
                    trans[i][1] += axis[1] * distance_mm;
                    trans[i][2] += axis[2] * distance_mm;
                }
                MotionStep::Twist { angle_deg, .. } => {
                    twist[i] += angle_deg.to_radians();
                }
            }
            let image = manifest.steps[step_idx].image.clone();
            render_state(&mut backend, &trans, &twist, &image)?;
            step_idx += 1;
        }
    }

    // plan.json — pretty, deterministic (the manifest is `Vec`-ordered + finiteness-gated).
    let json = serde_json::to_string_pretty(&manifest)
        .map_err(|e| io_err(format!("could not serialize the robot plan: {e}")))?;
    let plan_path = output.join("plan.json");
    write_plan_file(inputs, &plan_path, json.as_bytes()).map_err(|e| vec![e])?;

    let n = manifest.parts.len();
    let s = manifest.steps.len();
    Ok(format!(
        "OK: wrote robot plan to {} ({} part{}: plan.json + {} sheet{} + {} grab sheet{} + start.png + {} step image{})",
        output.display(),
        n,
        if n == 1 { "" } else { "s" },
        n,
        if n == 1 { "" } else { "s" },
        n,
        if n == 1 { "" } else { "s" },
        s,
        if s == 1 { "" } else { "s" },
    ))
}

/// A `robot-plan --infer` failure, carrying the localized diagnostics AND the exit CODE the
/// give-up maps to: an INDETERMINATE / IMPOSSIBLE inference is exit 3 (no plan could be honestly
/// recovered — not a tool error), a usage problem (not a multi-body import) is exit 2, a hard
/// build/render failure is exit 1.
#[cfg(feature = "occt")]
struct InferError {
    code: ExitCode,
    diags: Vec<datum_core::Diagnostic>,
    message: String,
}

/// INFER the robot-assembly motion of a multi-body imported assembly from GEOMETRY (assembly-
/// motion inference M4) and write the SAME `plan.json` + sheets + build-sequence images the
/// declared path emits.
///
/// The emitted deliverable must be a single `import_assembly` (a multi-body STEP). Its members
/// are exploded ([`explode_imported_assembly`]) in the canonical order, the ordered `(member-0,
/// member-1)` pair is fed to [`infer_pair_motion`] (M1 axis → M2 straight-separation → M3 twist
/// search), and the recovered motion is REDUCED to the canonical `+Z` frame
/// ([`reduce_axis_to_z`]) so the shipped `+Z` pose/standoff/grip + rendering code is reused
/// unchanged. member-0 is GROUND (seated first, `[Insert]` only); member-1 is the MOVING part,
/// carrying the inferred `[Insert]` (slip) or `[Insert, Twist(θ)]` (bayonet).
///
/// A genuinely un-inferrable / unmeasurable / physically-impossible assembly is an
/// [`InferError`] with exit 3 (localized E-code), never a fabricated plan. Only the
/// two-body vertical slice is supported; a different member count is Indeterminate.
#[cfg(feature = "occt")]
fn robot_plan_infer(
    design: &datum_core::ir::Design,
    result: &CompileResult,
    (inputs, output): (&writes::Inputs, &Path),
    source: &SourceMap,
) -> Result<String, InferError> {
    use datum_core::assembly::{AssemblyGraph, SolveResult, SubPart, Transform};
    use datum_core::geom::{explode_imported_assembly, GeometryBackend, Handle};
    use datum_core::motion_infer::{
        infer_pair_motion, reduce_axis_to_z, MateTol, MatingAxis, PairMotion,
    };
    use datum_core::robot_plan::{
        build_manifest_with_paths, MotionStep, DEFAULT_JAW_MAX_MM, START_STANDOFF_MM,
    };
    use datum_core::{Diagnostic, Span};
    use datum_occt::OcctBackend;

    // The emitted deliverable to infer from: exactly one `emit`, whose shape is present.
    let deliverable = match result.emits.as_slice() {
        [one] => match one.shape {
            Some(shape) => shape,
            None => {
                return Err(InferError {
                    code: ExitCode::from(2),
                    diags: Vec::new(),
                    message: "error: `robot-plan --infer` needs a multi-body `import_assembly` \
                              deliverable to infer the motion from, but the emitted deliverable \
                              is a purchased part with no made solid"
                        .to_string(),
                })
            }
        },
        [] => {
            return Err(InferError {
                code: ExitCode::from(2),
                diags: Vec::new(),
                message: "error: nothing to infer: the program declared no `emit <deliverable>;`"
                    .to_string(),
            })
        }
        many => {
            return Err(InferError {
                code: ExitCode::from(2),
                diags: Vec::new(),
                message: format!(
                    "error: `robot-plan --infer` needs exactly one deliverable, but the program \
                     has {} `emit`s — infer one multi-body assembly per file",
                    many.len()
                ),
            })
        }
    };
    let span = design
        .shapes
        .get(deliverable.0)
        .map(|s| s.span)
        .unwrap_or_else(|| Span::new(0, 0));

    let mut backend = OcctBackend::new();

    // EXPLODE the imported assembly into its distinct, non-fused members (the only place the
    // asset is read). A non-`import_assembly` deliverable is E0402 → a usage error (exit 2);
    // any other explode failure is a hard build error (exit 1).
    let exploded = explode_imported_assembly(design, &mut backend, deliverable);
    let (members, warnings) = exploded.map_err(|d| {
        let is_usage = d.code.as_deref() == Some("E0402");
        InferError {
            code: if is_usage {
                ExitCode::from(2)
            } else {
                ExitCode::FAILURE
            },
            diags: vec![d],
            message: "error: robot-plan --infer could not explode the imported assembly"
                .to_string(),
        }
    })?;
    report::diagnostics(&warnings, source);

    // Only the TWO-BODY vertical slice is supported; N-body sequencing is deferred (TODOS.md).
    if members.len() != 2 {
        return Err(InferError {
            code: ExitCode::from(3),
            diags: vec![Diagnostic::error(
                format!(
                    "assembly-motion inference supports the two-body slice only; this import \
                     exploded into {} members — INDETERMINATE (no plan produced)",
                    members.len()
                ),
                span,
            )
            .with_code("E0482")],
            message: "error: robot-plan --infer is indeterminate".to_string(),
        });
    }
    let static_h = members[0];
    let moving_h = members[1];

    // Run the M1→M2→M3 pipeline over the ordered pair (member-0 = ground/static, member-1 =
    // moving). An honest give-up (Indeterminate/Impossible) is exit 3 with the localized E-code.
    let indet3 = |code: &'static str, reason: String| InferError {
        code: ExitCode::from(3),
        diags: vec![
            Diagnostic::error(format!("assembly-motion inference: {reason}"), span).with_code(code),
        ],
        message: "error: robot-plan --infer is indeterminate".to_string(),
    };
    let (axis, moving_steps): (MatingAxis, Vec<MotionStep>) =
        match infer_pair_motion(&mut backend, static_h, moving_h, &MateTol::default()) {
            // Emit the PROVEN full-clear retraction as the Insert travel — NOT a fixed 25 mm.
            // A deep/tall assembly needing (say) 80 mm to clear starts fully retracted, and the
            // start pose (derived from this Insert by `build_manifest_with_paths`) is the actual
            // collision-free pose, not one buried inside the static part.
            PairMotion::Slip {
                axis,
                insert_distance_mm,
            } => (axis, vec![canonical_insert(insert_distance_mm)]),
            PairMotion::Twist {
                axis,
                twist_rad,
                insert_distance_mm,
            } => {
                // The recovered DISASSEMBLY twist θ ∈ (0, 2π]; the ASSEMBLY lock twist is −θ
                // played backwards, normalized to (−180°, 180°].
                let assembly_deg = normalize_deg(-twist_rad.to_degrees());
                (
                    axis,
                    vec![
                        canonical_insert(insert_distance_mm),
                        MotionStep::Twist {
                            axis: [0.0, 0.0, 1.0],
                            center: [0.0, 0.0, 0.0],
                            angle_deg: assembly_deg,
                        },
                    ],
                )
            }
            PairMotion::Indeterminate { code, reason } => return Err(indet3(code, reason)),
            PairMotion::Impossible { code, reason } => return Err(indet3(code, reason)),
        };

    // REDUCE the recovered world-space mating axis to the canonical +Z frame: a rigid transform
    // that carries the axis LINE onto +Z through the origin, applied to BOTH members. Then the
    // shipped +Z standoff/insert/twist code renders correctly for ANY inferred axis. The guard
    // cannot fail here (infer_pair_motion already proved the axis reduces), but is honest if it
    // somehow does.
    let (rax, ray, raz, rangle) = reduce_axis_to_z(axis.dir).ok_or_else(|| {
        indet3(
            datum_core::motion_infer::E_NO_MATING_AXIS,
            "the recovered mating axis could not be reduced to a canonical +Z frame".to_string(),
        )
    })?;
    let hard = |e: datum_core::geom::GeometryError| InferError {
        code: ExitCode::FAILURE,
        diags: vec![e.into_diagnostic(span)],
        message: "error: robot-plan --infer failed to build the canonical-frame geometry"
            .to_string(),
    };
    // T = Rotate(axis→+Z) ∘ Translate(−loc): translate the axis point to the origin, then rotate
    // by the INVERSE of align_z_to (−angle about the same axis) so the axis direction lands on +Z.
    let to_z = |backend: &mut OcctBackend, h: Handle| -> Result<Handle, InferError> {
        let t = backend
            .translate(h, -axis.loc[0], -axis.loc[1], -axis.loc[2])
            .map_err(hard)?;
        backend.rotate(t, rax, ray, raz, -rangle).map_err(hard)
    };
    let base_handles: Vec<Handle> =
        vec![to_z(&mut backend, static_h)?, to_z(&mut backend, moving_h)?];

    // A synthetic 2-member graph + solve: both seated at the identity (the members already carry
    // their canonical-frame world poses), no connectors. The shape id is the import leaf for both
    // (used only for the naming/span, never re-lowered — the paths + grasp boxes are injected).
    let graph = AssemblyGraph {
        parts: vec![
            SubPart {
                shape: deliverable,
                index: 0,
            },
            SubPart {
                shape: deliverable,
                index: 1,
            },
        ],
        edges: Vec::new(),
        ..Default::default()
    };
    let solve = SolveResult {
        placements: vec![Some(Transform::IDENTITY), Some(Transform::IDENTITY)],
        disconnected: Vec::new(),
        redundant_connectors: Vec::new(),
        coords: Vec::new(),
    };

    // Build the manifest: grasp boxes MEASURED on the canonical-frame members, motion paths
    // INJECTED (member-0 = ground `[Insert]`; member-1 = the inferred slip/bayonet path).
    let bbox_err = |d: Diagnostic| InferError {
        code: ExitCode::FAILURE,
        diags: vec![d],
        message: "error: robot-plan --infer failed to measure a part's grasp".to_string(),
    };
    let manifest = {
        let base = &base_handles;
        let backend_ref = &mut backend;
        build_manifest_with_paths(
            design,
            &graph,
            &solve,
            DEFAULT_JAW_MAX_MM,
            |i| {
                backend_ref.measure_bbox_tight(base[i]).map_err(|e| {
                    let mut d = e.into_diagnostic(span);
                    if d.code.is_none() {
                        d = d.with_code("E0602");
                    }
                    d
                })
            },
            |i, _parent, _seat| {
                if i == 0 {
                    vec![canonical_insert(START_STANDOFF_MM)]
                } else {
                    moving_steps.clone()
                }
            },
        )
        .map_err(bbox_err)?
    };

    // Render the sheets + build-sequence images + plan.json exactly as the declared path does,
    // driving the CANONICAL-FRAME member handles (which already carry their world poses).
    keep_plan_sources(inputs, output, &manifest).map_err(|diags| InferError {
        code: ExitCode::FAILURE,
        diags,
        message: "error: robot-plan --infer wrote nothing".to_string(),
    })?;
    write_infer_plan(
        &mut backend,
        &manifest,
        &base_handles,
        (inputs, output),
        span,
    )
}

/// A canonical `+Z` seating insert (−Z travel by the standoff) — the SAME `MotionStep::Insert`
/// the declared path emits, so the inferred `plan.json` matches its shape.
#[cfg(feature = "occt")]
fn canonical_insert(standoff: f64) -> datum_core::robot_plan::MotionStep {
    datum_core::robot_plan::MotionStep::Insert {
        axis: [0.0, 0.0, -1.0],
        distance_mm: standoff,
    }
}

/// Normalize an angle (degrees) into the half-open interval `(−180°, 180°]` — deterministic.
#[cfg(feature = "occt")]
fn normalize_deg(deg: f64) -> f64 {
    let wrapped = (deg + 180.0).rem_euclid(360.0) - 180.0;
    // rem_euclid maps −180 to +180's slot boundary; keep the closed +180 end deterministic.
    if wrapped <= -180.0 {
        wrapped + 360.0
    } else {
        wrapped
    }
}

/// Render an INFERRED plan's per-part sheets, grab sheets, build-sequence images, and
/// `plan.json` from the CANONICAL-FRAME member handles (own-frame == world for an imported
/// member). Mirrors the declared `robot_plan` renderer, but the base handles are the exploded,
/// +Z-reduced members rather than per-member lowered shapes.
#[cfg(feature = "occt")]
fn write_infer_plan(
    backend: &mut datum_occt::OcctBackend,
    manifest: &datum_core::robot_plan::Manifest,
    base_handles: &[datum_core::geom::Handle],
    (inputs, output): (&writes::Inputs, &Path),
    span: datum_core::Span,
) -> Result<String, InferError> {
    use datum_core::draw::{GripOverlay, GripperOverlay, ReferenceMarker};
    use datum_core::geom::{GeometryBackend, Handle};
    use datum_core::robot_plan::MotionStep;
    use datum_core::Diagnostic;

    let render_fail = |diags: Vec<Diagnostic>| InferError {
        code: ExitCode::FAILURE,
        diags,
        message: "error: robot-plan --infer failed to render the plan".to_string(),
    };
    let io_err = |msg: String| render_fail(vec![Diagnostic::error(msg, span)]);
    let mut painter = datum_render::pictures::Painter::new()
        .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;

    std::fs::create_dir_all(output).map_err(|e| {
        io_err(format!(
            "could not create output directory {}: {e}",
            output.display()
        ))
    })?;

    keep_plan_sources(inputs, output, manifest).map_err(render_fail)?;

    let version = gate_cache::DATUM_VERSION.to_string();

    // One own-frame shaded sheet + grab sheet per member (the member IS its own frame).
    for (base, plan) in base_handles.iter().zip(manifest.parts.iter()) {
        let (mut drawing, warnings) = shaded_drawing(
            &mut painter,
            backend,
            *base,
            plan.name.clone(),
            version.clone(),
        )
        .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;
        for w in &warnings {
            println!("note: {w}");
        }
        drawing.overlays = plan
            .grip
            .iter()
            .map(|g| GripOverlay {
                position: g.position,
                close_axis: g.close_axis,
                half_len_mm: g.jaw_width_mm * 0.5,
            })
            .collect();
        let png = drawing.render_png();
        let path = output.join(&plan.image);
        write_plan_file(inputs, &path, &png).map_err(|e| render_fail(vec![e]))?;

        drawing.grippers = plan
            .grip
            .iter()
            .map(|g| GripperOverlay {
                position: g.position,
                close_axis: g.close_axis,
                approach: g.approach,
                jaw_width_mm: g.jaw_width_mm,
            })
            .collect();
        let grab_png = drawing.render_png();
        let grab_path = output.join(&plan.grab_image);
        write_plan_file(inputs, &grab_path, &grab_png).map_err(|e| render_fail(vec![e]))?;
    }

    // Build-sequence images: start + one after each motion step. The base handles already carry
    // their canonical-frame world poses, so ground seats at the identity and the moving member
    // is held at its +Z standoff.
    let mut trans: Vec<[f64; 3]> = Vec::with_capacity(manifest.parts.len());
    let mut twist: Vec<f64> = Vec::with_capacity(manifest.parts.len());
    for (i, plan) in manifest.parts.iter().enumerate() {
        trans.push(if i == 0 {
            plan.seat.translation
        } else {
            plan.start_pose.translation
        });
        // The base handle is the imported part in its MOUNTED (seated, locked) canonical pose. The
        // path's Twist steps rotate it FROM the start orientation onto that seat, so to render the
        // PRE-insert start we pre-rotate the part BACK by the total path twist: a bayonet is
        // inserted SLOT-ALIGNED and then twisted onto the lock, never driven straight into the
        // locked pocket. As the Twist step(s) below re-accumulate +θ, the part lands exactly on the
        // mounted seat (twist returns to 0). Ground / slip parts (no Twist) start at 0.
        let pre_twist: f64 = plan
            .path
            .iter()
            .map(|s| match s {
                MotionStep::Twist { angle_deg, .. } => angle_deg.to_radians(),
                MotionStep::Insert { .. } => 0.0,
            })
            .sum();
        twist.push(-pre_twist);
    }
    let ref_marker = ReferenceMarker {
        position: [0.0, 0.0, 0.0],
        axis_len_mm: 12.0,
    };

    let mut render_state = |backend: &mut datum_occt::OcctBackend,
                            trans: &[[f64; 3]],
                            twist: &[f64],
                            filename: &str|
     -> Result<(), InferError> {
        let mut handles: Vec<Handle> = Vec::with_capacity(base_handles.len());
        for (i, &base) in base_handles.iter().enumerate() {
            let rotated = backend
                .rotate_z(base, twist[i])
                .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;
            let placed = backend
                .translate(rotated, trans[i][0], trans[i][1], trans[i][2])
                .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;
            handles.push(placed);
        }
        let root = backend
            .compound(&handles)
            .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;
        let (mut drawing, warnings) = shaded_drawing(
            &mut painter,
            backend,
            root,
            "assembly".to_string(),
            version.clone(),
        )
        .map_err(|e| render_fail(vec![e.into_diagnostic(span)]))?;
        for w in &warnings {
            println!("note: {w}");
        }
        drawing.reference_markers = vec![ref_marker];
        let png = drawing.render_png();
        let path = output.join(filename);
        write_plan_file(inputs, &path, &png).map_err(|e| render_fail(vec![e]))
    };

    render_state(backend, &trans, &twist, &manifest.start_image)?;

    let mut step_idx = 0usize;
    for (i, plan) in manifest.parts.iter().enumerate().skip(1) {
        for step in &plan.path {
            match step {
                MotionStep::Insert { axis, distance_mm } => {
                    trans[i][0] += axis[0] * distance_mm;
                    trans[i][1] += axis[1] * distance_mm;
                    trans[i][2] += axis[2] * distance_mm;
                }
                MotionStep::Twist { angle_deg, .. } => {
                    twist[i] += angle_deg.to_radians();
                }
            }
            let image = manifest.steps[step_idx].image.clone();
            render_state(backend, &trans, &twist, &image)?;
            step_idx += 1;
        }
    }

    let json = serde_json::to_string_pretty(manifest)
        .map_err(|e| io_err(format!("could not serialize the robot plan: {e}")))?;
    let plan_path = output.join("plan.json");
    write_plan_file(inputs, &plan_path, json.as_bytes()).map_err(|e| render_fail(vec![e]))?;

    let n = manifest.parts.len();
    let s = manifest.steps.len();
    Ok(format!(
        "OK: wrote INFERRED robot plan to {} ({} part{}: plan.json + {} sheet{} + {} grab sheet{} + start.png + {} step image{})",
        output.display(),
        n,
        if n == 1 { "" } else { "s" },
        n,
        if n == 1 { "" } else { "s" },
        n,
        if n == 1 { "" } else { "s" },
        s,
        if s == 1 { "" } else { "s" },
    ))
}

/// Run the Milestone-5 OPTIMIZER: either a PARAM search (`--var/--range/--minimize|
/// --maximize`) or a MATERIAL selection (`--material <budget>`). Reports the chosen
/// value/material, the objective, and the feasibility; exits `1` if no feasible
/// solution exists and `3` if that is not known.
///
/// The optimizer uses the param-override compile + the obligation-discharge engine
/// as the feasibility oracle, building geometry with a FRESH backend per probe (the
/// real OCCT kernel under the `occt` feature, else the dependency-free stub — which
/// makes every feasibility INDETERMINATE / every mass UNAVAILABLE, never a fabricated
/// answer).
fn run_optimize(
    file: &Path,
    var: Option<&str>,
    range: Option<&str>,
    minimize: Option<&str>,
    maximize: Option<&str>,
    material_name: &str,
    material_budget: Option<f64>,
) -> ExitCode {
    use datum_core::discharge::Status;
    use datum_core::pipeline::CompileInput;

    // The optimizer recompiles the WHOLE input each probe; a `.datum` file and a
    // module directory both lower through the same path-aware pipeline, so we hand
    // it the entry path (file OR directory) rather than a pre-read source string.
    // Every probe is built with the printer calibration, as `datum build` builds the design.
    let printers = load_calibration(file);
    if printers.has_errors() {
        report::diagnostics(&printers.diagnostics, &printers.source_map());
        report::error(format_args!(
            "`{}` rejected: its printer calibration is broken",
            file.display()
        ));
        return ExitCode::FAILURE;
    }
    let input = CompileInput::CalibratedPath(file, &printers.calibration);

    // MATERIAL SELECTION mode: `--material <budget grams>`.
    if let Some(budget) = material_budget {
        report_left_out(&input.compile_with_overrides(&Default::default()), file);
        return run_material_selection(input, budget);
    }

    // PARAM SEARCH mode: requires --var, --range, and a direction.
    let (Some(var), Some(range)) = (var, range) else {
        report::error(
            "`optimize` needs either `--var <param> --range <lo>..<hi> \
             --minimize|--maximize <param|mass>` (param search) or `--material <grams>` \
             (material selection)",
        );
        return ExitCode::from(2);
    };
    let (lo, hi) = match parse_range(range) {
        Ok(r) => r,
        Err(msg) => {
            report::error(&msg);
            return ExitCode::from(2);
        }
    };

    // Resolve the objective direction + kind.
    let (direction, obj_text) = match (minimize, maximize) {
        (Some(t), None) => (datum_core::optimize::Direction::Minimize, t),
        (None, Some(t)) => (datum_core::optimize::Direction::Maximize, t),
        _ => {
            report::error(
                "`optimize --var` needs exactly one of `--minimize <param|mass>` or \
                 `--maximize <param|mass>`",
            );
            return ExitCode::from(2);
        }
    };
    let objective = match obj_text {
        "param" => datum_core::optimize::Objective {
            direction,
            kind: datum_core::optimize::ObjectiveKind::ParamValue,
        },
        "mass" => {
            let Some(material) = datum_core::material::material_by_name(material_name) else {
                report::error(format_args!(
                    "unknown material `{}` (try PLA, ABS, `Aluminium 6061`, `Steel (mild)`)",
                    material_name
                ));
                return ExitCode::from(2);
            };
            datum_core::optimize::Objective {
                direction,
                kind: datum_core::optimize::ObjectiveKind::Mass(*material),
            }
        }
        other => {
            report::error(format_args!(
                "the objective must be `param` or `mass`, found `{other}`"
            ));
            return ExitCode::from(2);
        }
    };

    // `--range` holds plain numbers: millimetres for a length, else numbers without a unit.
    use datum_core::units::Dimension;
    let declared = datum_core::optimize::variable_dimensions(input, var);
    let dimension = declared.first().map_or(Dimension::Length, |(_, d)| *d);
    if declared.iter().any(|(_, other)| *other != dimension) {
        let each: Vec<String> = declared
            .iter()
            .map(|(function, d)| format!("`{function}` ({})", d.type_name()))
            .collect();
        report::error(format_args!(
            "`optimize` gives `--var {var}` one value, and the functions that take `{var}` declare \
             it with different dimensions: {}; give them different names",
            each.join(", ")
        ));
        return ExitCode::from(2);
    }
    if ![
        Dimension::Length,
        Dimension::Count,
        Dimension::Dimensionless,
    ]
    .contains(&dimension)
    {
        report::error(format_args!(
            "`optimize` varies a Length, a Count or a Dimensionless number; `{var}` is of \
             dimension {}",
            dimension.type_name()
        ));
        return ExitCode::from(2);
    }
    if dimension == Dimension::Count {
        if let Some(fault) = datum_core::optimize::count_range_fault(var, lo, hi) {
            report::error(fault);
            return ExitCode::from(2);
        }
    }
    let config = datum_core::optimize::OptimizeConfig::from_input(input, var, lo, hi, objective)
        .with_dimension(dimension);
    let filename = file.display().to_string();
    // The answer has to pass everything that `datum verify` asks, not the obligations alone.
    let verify = |result: &CompileResult| {
        let source = result.source_map(&filename);
        quiet::quietly(|| match result.design.as_ref() {
            Some(design) => verify_design(design, &emit_roots(result), &source, false, false),
            None => ExitCode::from(EXIT_INDETERMINATE),
        })
    };
    let verdict = |result: &CompileResult| match verify(result) {
        ExitCode::SUCCESS => Status::Pass,
        code if code == ExitCode::from(EXIT_INDETERMINATE) => Status::Indeterminate,
        _ => Status::Fail,
    };
    let outcome = run_param_search(&config, &verdict);
    let answered = match outcome.point() {
        Some(p) => config.compile_at(p.value),
        None => input.compile_with_overrides(&Default::default()),
    };
    report_left_out(&answered, file);
    report_optimize_outcome(&config, &outcome, &filename)
}

/// Say once (`W0448`) which surfaces of an imported assembly the measured volume is without. The
/// probes build without warnings, so only such a design is built once more: `result`, at the values
/// of the answer, or at its defaults where there is none.
fn report_left_out(result: &CompileResult, file: &Path) {
    #[cfg(feature = "occt")]
    {
        let Some(design) = result.design.as_ref().filter(|_| result.accepted()) else {
            return;
        };
        let imports = |s: &datum_core::ir::Shape| {
            matches!(s.kind, datum_core::ir::ShapeKind::ImportedAssembly { .. })
        };
        if !design.shapes.iter().any(imports) {
            return;
        }
        let mut backend = datum_occt::OcctBackend::new();
        let mut left_out: Vec<datum_core::Diagnostic> = Vec::new();
        for root in emit_roots(result) {
            let Ok(lowered) =
                datum_core::geom::lower_shape_to_with_warnings(design, &mut backend, root)
            else {
                continue; // the outcome says what does not build
            };
            for warning in lowered.warnings {
                if warning.code.as_deref() == Some("W0448") && !left_out.contains(&warning) {
                    left_out.push(warning);
                }
            }
        }
        report::diagnostics(&left_out, &result.source_map(&file.display().to_string()));
    }
}

/// Parse a `<lo>..<hi>` range string into `(lo, hi)`. A missing `..`, an
/// unparseable bound, or a non-finite bound is a clean error message (never a
/// panic).
fn parse_range(s: &str) -> Result<(f64, f64), String> {
    let (lo_s, hi_s) = s
        .split_once("..")
        .ok_or_else(|| format!("range `{s}` must be written `<lo>..<hi>` (e.g. 4.0..12.0)"))?;
    let lo: f64 = lo_s
        .trim()
        .parse()
        .map_err(|_| format!("range lower bound `{lo_s}` is not a number"))?;
    let hi: f64 = hi_s
        .trim()
        .parse()
        .map_err(|_| format!("range upper bound `{hi_s}` is not a number"))?;
    if !lo.is_finite() || !hi.is_finite() {
        return Err(format!("range bounds must be finite (got {lo}..{hi})"));
    }
    Ok((lo, hi))
}

/// Parse a mass budget in grams: a part cannot be held against `nan`, `inf` or less than nothing.
fn parse_mass_budget(s: &str) -> Result<f64, String> {
    let budget: f64 = s.trim().parse().map_err(|_| "not a number".to_string())?;
    if budget.is_finite() && budget >= 0.0 {
        Ok(budget)
    } else {
        Err("a mass budget is a finite number of grams, 0 or more".to_string())
    }
}

/// Run the param search with the best available backend factory (a fresh OCCT
/// backend per probe under the `occt` feature, else a fresh stub).
#[cfg(feature = "occt")]
fn run_param_search(
    config: &datum_core::optimize::OptimizeConfig,
    verify: datum_core::optimize::Verify,
) -> datum_core::optimize::OptimizeOutcome {
    use datum_occt::OcctBackend;
    datum_core::optimize::optimize_verified(config, verify, &mut OcctBackend::new)
}

/// Without OCCT every probe measures with the stub (feasibility INDETERMINATE,
/// mass UNAVAILABLE), so the search reports no confident feasible value — never a
/// fabricated answer.
#[cfg(not(feature = "occt"))]
fn run_param_search(
    config: &datum_core::optimize::OptimizeConfig,
    verify: datum_core::optimize::Verify,
) -> datum_core::optimize::OptimizeOutcome {
    use datum_core::geom::StubBackend;
    datum_core::optimize::optimize_verified(config, verify, &mut StubBackend::new)
}

/// Report a param-search outcome and choose the exit code: success with the optimum
/// printed, or nonzero with the reason: `3` where the answer is not known, `1` where no value of the
/// range is feasible.
fn report_optimize_outcome(
    config: &datum_core::optimize::OptimizeConfig,
    outcome: &datum_core::optimize::OptimizeOutcome,
    filename: &str,
) -> ExitCode {
    use datum_core::optimize::{NoFeasibleReason, ObjectiveKind, OptimizeOutcome};

    let unit = match config.dimension {
        datum_core::units::Dimension::Length => "mm",
        datum_core::units::Dimension::Angle => "rad",
        _ => "",
    };
    match outcome {
        OptimizeOutcome::Found(p) => {
            println!(
                "OK: {} {} = {}{} [{}] ({} {})",
                if p.open.is_some() || p.untried {
                    "best known"
                } else {
                    "optimal"
                },
                config.variable,
                fmt(p.value),
                unit,
                p.feasibility.tag(),
                config.objective.direction.name(),
                objective_label(&config.objective.kind),
            );
            match (&config.objective.kind, p.objective) {
                (ObjectiveKind::ParamValue, Some(v)) => {
                    println!("objective: param value = {}{}", fmt(v), unit);
                }
                (ObjectiveKind::Mass(m), Some(v)) => {
                    println!("objective: mass = {} g ({})", fmt(v), m.name);
                }
                (kind, None) => match p.objective_between {
                    Some((low, high)) => {
                        let unit = match kind {
                            ObjectiveKind::ParamValue => unit,
                            ObjectiveKind::Mass(_) => " g",
                        };
                        println!("objective: between {} and {}{unit}", fmt(low), fmt(high));
                    }
                    None => println!("objective: (not measured)"),
                },
            }
            if let Some(open) = p.open {
                println!(
                    "not known: {} = {}{unit} {} be better, and whether it is feasible is \
                     INDETERMINATE (set it and run `datum verify` to see why)",
                    config.variable,
                    fmt(open.value),
                    if open.better { "would" } else { "could" },
                );
            }
            if p.untried {
                println!(
                    "not known: not every whole number of the range was tried (there are more than \
                     {}); one of the others may be better",
                    datum_core::optimize::MAX_WHOLE_VALUES
                );
            }
            if let Some(weighed) = &p.weighed {
                println!("{weighed}");
            }
            if let Some(searched) = &p.searched {
                println!(
                    "searched: {} value(s) of {} over the feasible range and {} beside the best one",
                    searched.values, config.variable, searched.beside
                );
            }
            ExitCode::SUCCESS
        }
        OptimizeOutcome::NoFeasible(reason) => {
            if let NoFeasibleReason::NoneCompiles { .. } = reason {
                let rejected = config.compile_at(config.lo);
                let source = rejected.source_map(filename);
                report::diagnostics(&rejected.diagnostics, &source);
            }
            report::error(format_args!(
                "no feasible value for `{}` — {}",
                config.variable,
                reason.describe()
            ));
            match reason {
                NoFeasibleReason::Undecided(_)
                | NoFeasibleReason::NoneInRange {
                    any_indeterminate: true,
                } => ExitCode::from(EXIT_INDETERMINATE),
                NoFeasibleReason::NoneInRange {
                    any_indeterminate: false,
                }
                | NoFeasibleReason::NoneCompiles { .. }
                | NoFeasibleReason::InvalidConfig(_) => ExitCode::FAILURE,
            }
        }
    }
}

/// A short label for an objective kind, for reports.
fn objective_label(kind: &datum_core::optimize::ObjectiveKind) -> String {
    match kind {
        datum_core::optimize::ObjectiveKind::ParamValue => "param value".to_string(),
        datum_core::optimize::ObjectiveKind::Mass(m) => format!("mass of {}", m.name),
    }
}

/// Run MATERIAL SELECTION (minimize relative cost under a mass budget) for the fixed
/// geometry, with the best available backend. The input is the entry path (a file or
/// a module directory), recompiled to measure the design's volume.
fn run_material_selection(
    input: datum_core::pipeline::CompileInput,
    budget_grams: f64,
) -> ExitCode {
    use datum_core::optimize::{
        MaterialConstraint, MaterialObjective, MaterialOutcome, NoMaterialReason,
    };

    let outcome = run_select_material(
        input,
        MaterialConstraint::MassBudgetGrams(budget_grams),
        MaterialObjective::MinCost,
    );
    match outcome {
        MaterialOutcome::Chosen(choice) => {
            println!(
                "OK: material = {} (density {} g/cm³; {})",
                choice.material.name,
                fmt(choice.material.density_g_cm3),
                choice.material.source,
            );
            if let Some(mass) = choice.mass_grams {
                println!("mass = {} g (<= {} g budget)", fmt(mass), fmt(budget_grams));
            }
            if let Some((low, high)) = choice.mass_between {
                println!(
                    "mass = between {} and {} g (<= {} g budget): what the solids of the design \
                     share is known no closer",
                    fmt(low),
                    fmt(high),
                    fmt(budget_grams)
                );
            }
            if let Some(cost) = choice.relative_cost {
                println!("relative cost = {} (minimized)", fmt(cost));
            }
            if let Some(weighed) = &choice.weighed {
                println!("{weighed}");
            }
            ExitCode::SUCCESS
        }
        MaterialOutcome::None(reason) => {
            report::error(format_args!("no material selected — {}", reason.describe()));
            match reason {
                NoMaterialReason::Undecided(_) => ExitCode::from(EXIT_INDETERMINATE),
                _ => ExitCode::FAILURE,
            }
        }
    }
}

/// Material selection with the best available backend (OCCT measures the design's
/// volume; the stub cannot, so the result is VOLUME UNAVAILABLE — never a fabricated
/// choice).
#[cfg(feature = "occt")]
fn run_select_material(
    input: datum_core::pipeline::CompileInput,
    constraint: datum_core::optimize::MaterialConstraint,
    objective: datum_core::optimize::MaterialObjective,
) -> datum_core::optimize::MaterialOutcome {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::optimize::select_material(input, constraint, objective, &mut backend)
}

#[cfg(not(feature = "occt"))]
fn run_select_material(
    input: datum_core::pipeline::CompileInput,
    constraint: datum_core::optimize::MaterialConstraint,
    objective: datum_core::optimize::MaterialObjective,
) -> datum_core::optimize::MaterialOutcome {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::optimize::select_material(input, constraint, objective, &mut backend)
}

/// Render an f64 without a trailing `.0` when integral, for the optimizer reports.
fn fmt(v: f64) -> String {
    datum_core::ir::format_value(v)
}

/// Render an insertion order (member indices, in placement order) as a readable
/// arrow chain, e.g. `part #0 (ground) -> part #1 -> part #2`.
fn render_insertion_order(order: &[usize]) -> String {
    if order.is_empty() {
        return "(no members)".to_string();
    }
    order
        .iter()
        .enumerate()
        .map(|(pos, &m)| {
            if pos == 0 {
                format!("part #{m} (ground)")
            } else {
                format!("part #{m}")
            }
        })
        .collect::<Vec<_>>()
        .join(" -> ")
}

/// Run the pairwise assembly-collision check against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (every pair indeterminate — never a silent pass).
#[cfg(feature = "occt")]
fn collision_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
) -> datum_core::assembly_collision::CollisionReport {
    use datum_core::assembly_collision::{check_collisions_in_view, PairFilter};
    with_check_backend(|backend| {
        check_collisions_in_view(design, actual, graph, backend, PairFilter::BoundingBox)
    })
}

#[cfg(feature = "occt")]
thread_local! {
    /// The ONE kernel backend the checks of `datum assembly` share: each lowers its view
    /// through it, so a view lowered once is reused (`datum_core::geom::LoweringMemo`) and
    /// so are its collision meshes — the results are those of a fresh backend per check.
    static CHECK_BACKEND: std::cell::RefCell<Option<datum_occt::OcctBackend>> =
        const { std::cell::RefCell::new(None) };
}

/// Run `f` on the shared check backend ([`CHECK_BACKEND`]).
#[cfg(feature = "occt")]
fn with_check_backend<R>(f: impl FnOnce(&mut datum_occt::OcctBackend) -> R) -> R {
    CHECK_BACKEND.with(|cell| {
        let mut slot = cell.borrow_mut();
        f(slot.get_or_insert_with(datum_occt::OcctBackend::new))
    })
}

/// Drop this thread's check backend ([`CHECK_BACKEND`]) and every shape, mesh and memo it
/// holds: the spring checks call it between two emitted roots, the export once the pre-write
/// gate has admitted the design, so neither the next root nor the writes carry the earlier
/// kernel state. A later check builds a fresh backend — with the results of the dropped one
/// (they are those of a fresh backend per check).
#[cfg(feature = "occt")]
fn release_check_backend() {
    CHECK_BACKEND.with(|cell| drop(cell.borrow_mut().take()));
}

/// A fresh kernel backend for a lane of its own (the motion check's side lane): made on
/// the lane's thread and dropped with it. Every lane lowers the views it reads through its
/// backend — this is where a view shared between lanes would be handed in.
#[cfg(feature = "occt")]
fn lane_backend() -> datum_occt::OcctBackend {
    datum_occt::OcctBackend::new()
}

/// The motion check (see `datum_core::motion_check`) with the real kernel, on this thread's
/// check backend, with the poses at `steps` even steps of every drive — and with its spring half on a side lane of its own with `side`
/// ([`phases::Plan::springs`]; the report is the same either way).
#[cfg(feature = "occt")]
fn motion_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    side: bool,
    steps: usize,
) -> datum_core::motion_check::MotionReport {
    let side: Option<&(dyn Fn() -> datum_occt::OcctBackend + Sync)> = side.then_some(&lane_backend);
    with_check_backend(|backend| {
        datum_core::motion_check::check_motion_with_poses(
            design, actual, graph, backend, side, steps,
        )
    })
}

/// Without OCCT the motion cannot be measured: indeterminate, never a silent pass.
#[cfg(not(feature = "occt"))]
fn motion_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    _side: bool,
    _steps: usize,
) -> datum_core::motion_check::MotionReport {
    let mut backend = datum_core::geom::StubBackend::new();
    datum_core::motion_check::check_motion_in_view(design, actual, graph, &mut backend)
}

/// The (unsettled) motion check, with its profile line (`side`: [`motion_report`]).
fn motion_check(
    check: &datum_core::ir::Design,
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    side: bool,
    steps: usize,
) -> datum_core::motion_check::MotionReport {
    let t_phase = datum_core::profile::Stamp::now();
    let r = motion_report(check, design, graph, side, steps);
    datum_core::ride_assembly::note("assembly: motion", t_phase);
    r
}

/// The accessibility scan, with its profile line.
fn accessibility_check(
    check: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::accessibility::AccessibilityReport {
    let t_phase = datum_core::profile::Stamp::now();
    let access = accessibility_report(check, graph, solved);
    datum_core::ride_assembly::note("assembly: accessibility", t_phase);
    access
}

/// Whether the gears of every `gear_drive`, the rack and the pinion of every `rack_drive` have their teeth on the finished parts: a line for each that has or that
/// nobody could look at, the error (`E0526`) where they are missing.
fn print_teeth(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    r: &datum_core::motion_check::MotionReport,
    source: &SourceMap,
) {
    if r.teeth.is_empty() {
        return;
    }
    let names = datum_core::assembly::member_display_names(design, graph);
    for t in &r.teeth {
        match t.error(design) {
            Some(error) => report::diagnostics(&[error], source),
            None => {
                let [a, b] = t.members.map(|m| names.get(m).map_or("?", String::as_str));
                let what = match t.drive {
                    datum_core::gear_drive::meshing::Meshed::Gears(_) => "gears",
                    datum_core::gear_drive::meshing::Meshed::Rack(_) => "rack",
                };
                report::finding(
                    what,
                    t.status,
                    t.status.tag(),
                    format_args!("{what} `{a}` / `{b}` — {}", t.detail),
                );
            }
        }
    }
    for (drive, others) in datum_core::gear_drive::turns_with(design, graph) {
        let turns = others.iter().map(|(k, by)| format!("pivot #{k} {by:.4}"));
        let turns = turns.collect::<Vec<_>>().join(", ");
        report::line(format_args!(
            "gears: turns for one turn of pivot #{drive}: {turns}"
        ));
    }
}

/// Print the motion report: one line per swept motion, then every pair that collides or
/// could not be measured, every joint pushed out of range. Returned is what the sweeps have seen
/// of the `clearance` requirements, to be told with them. `emit`: which one was swept.
fn print_motion(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    r: &datum_core::motion_check::MotionReport,
    emit: usize,
) -> Vec<gaps::Way> {
    use datum_core::discharge::Status;
    use datum_core::motion_check::Shown;
    let names = datum_core::assembly::member_display_names(design, graph);
    let nm = |m: usize| {
        names
            .get(m)
            .cloned()
            .unwrap_or_else(|| format!("part #{m}"))
    };
    if let Some(e) = &r.error {
        report::finding(
            "motion",
            Status::Indeterminate,
            Status::Indeterminate.tag(),
            format_args!("motion — {e}"),
        );
        return Vec::new();
    }
    let required = datum_core::motion_check::required_gaps(design, graph);
    let named = required.values().flatten().copied().collect();
    let mut ways = Vec::new();
    for s in &r.sweeps {
        let spec = &design.mech_joints[s.joint];
        let unit = |v: f64| Shown::of(design, s.joint).text(v);
        let certified = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && p.certified)
            .count();
        let sampled = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && !p.certified)
            .count();
        report::finding("motion", s.status(), s.status().tag(), format_args!("motion of {} #{} from {} to {} ({} samples, {} joint(s) moving with it): {} moving pair(s) certified clear, {} clear at every sample",
            spec.kind.form(),
            s.joint,
            unit(s.lo),
            unit(s.hi),
            s.samples,
            s.moved_with.len(),
            certified,
            sampled));
        for p in &s.pairs {
            if p.status != Status::Pass {
                report::finding(
                    "motion",
                    p.status,
                    &format!("  {}", p.status.tag()),
                    format_args!("`{}` / `{}` — {}", nm(p.a), nm(p.b), p.detail),
                );
            }
        }
        for (k, q, v) in &s.out_of_range {
            let kspec = &design.mech_joints[*k];
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!(
                    "{} #{k} leaves its range at driver {} (it reaches {})",
                    kspec.kind.form(),
                    unit(*q),
                    Shown::of(design, *k).text(*v)
                ),
            );
        }
        for q in &s.unsolved {
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!("the loops do not close at driver {}", unit(*q)),
            );
        }
        for (q, why) in &s.unsettled {
            let none = datum_core::motion_check::NO_REST;
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!("{none} at driver {}: {why}", unit(*q)),
            );
        }
        for u in &s.undecided {
            report::finding(
                "motion",
                Status::Indeterminate,
                &format!("  {}", Status::Indeterminate.tag()),
                format_args!("{}", u.text(unit)),
            );
        }
        if spec.range.is_none() && s.status() != Status::Pass {
            report::line(format_args!(
                "  note: {} #{} turns a train of gears and has no range, so it is turned until all gears stand as \
                 before. {}",
                spec.kind.form(),
                s.joint,
                datum_core::motion_check::WRITE_A_RANGE
            ));
        }
        gaps::Others::of(s, &named).print(design, s, nm);
        ways.extend(gaps::ways(design, s, &required, emit, nm));
        // No `at` names the drive: say how far the one taken for it takes the others.
        if !s.partly.is_empty() {
            let part = |&(k, from, to): &(usize, f64, f64)| {
                let (kspec, shown) = (&design.mech_joints[k], Shown::of(design, k));
                let (lo, hi) = kspec.range.unwrap_or((from, to));
                format!(
                    "{} #{k} moves from {} to {} of its {} to {}",
                    kspec.kind.form(),
                    shown.text(from),
                    shown.text(to),
                    shown.text(lo),
                    shown.text(hi)
                )
            };
            let parts: Vec<String> = s.partly.iter().map(part).collect();
            report::line(format_args!(
                "  note: driven by {} #{} (no `at` names the drive): {}",
                spec.kind.form(),
                s.joint,
                parts.join(", ")
            ));
        }
    }
    for (_, why) in &r.unturned {
        let left = Status::Indeterminate;
        report::finding("motion", left, left.tag(), format_args!("motion — {why}"));
    }
    if r.sweeps.len() > 1 {
        report::line(format_args!(
            "note: {} independent motions, each swept with the others at their pose (their combinations are not swept)",
            r.sweeps.len()
        ));
    }
    // A free pivot no sweep turns (one a loop drives turns with the swept joint and is
    // checked with it): its turn is not checked, which the report says once per pivot. Each
    // side is named by its role (`pivot(axle, hub)`: `a` carries the pin, `b` the bore),
    // whichever of them is the fixed one.
    for &j in &r.unswept_free {
        let parts = graph
            .edges
            .iter()
            .find(|e| {
                design
                    .connectors
                    .get(e.connector)
                    .and_then(|c| c.kind.mech_joint())
                    == Some(j)
            })
            .map(|e| format!(" (the pin of `{}` in the bore of `{}`)", nm(e.a), nm(e.b)))
            .unwrap_or_default();
        report::line(format_args!(
            "note: pivot #{j}{parts} turns freely and no swept motion turns it: its turn is not checked for collisions (give it a range to sweep it)"
        ));
    }
    ways
}

/// Without OCCT there is no kernel to measure overlap, so every pair is
/// indeterminate (a soft fail), reported distinctly — never a silent pass.
#[cfg(not(feature = "occt"))]
fn collision_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
) -> datum_core::assembly_collision::CollisionReport {
    use datum_core::assembly_collision::{check_collisions_in_view, PairFilter};
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    check_collisions_in_view(design, actual, graph, &mut backend, PairFilter::BoundingBox)
}

/// Write the ASSEMBLED STEP (members at their solved poses + fastener envelopes,
/// named and coloured) with the real kernel. Returns the success line.
#[cfg(feature = "occt")]
fn assembly_step(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    top: &str,
    (inputs, out): (&writes::Inputs, &Path),
) -> Result<String, Vec<datum_core::Diagnostic>> {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    // The ISO 68-1 basic thread unless `--printed-threads` (LANGUAGE.md §11.4): the members
    // lowered from the export view, at the poses solved on the printed design.
    let threads = graph
        .parts
        .iter()
        .map(|p| thread_note(design, Some(p.shape)))
        .find(|n| !n.is_empty())
        .unwrap_or_default();
    let iso = step_thread_view(design)?;
    let design = iso.as_ref().map_or(design, |v| &v.design);
    use datum_core::assembly_export::{plan_assembly_export, write_assembly_plan};
    let plan = plan_assembly_export(design, graph, solved, &mut backend)?;
    keep_at_write(inputs, out)?;
    write_assembly_plan(&plan, top, out, &mut backend)?;
    let nuts = if plan.nuts > 0 {
        format!(" + {} panel nut(s)", plan.nuts)
    } else {
        String::new()
    };
    Ok(format!(
        "OK: wrote {} (assembled STEP: {} part(s) + {} fastener(s){nuts} as named solids{threads}, {})",
        out.display(),
        plan.members,
        plan.fasteners,
        file_size(out)
    ))
}

/// Without OCCT there is no kernel to build or write the assembly.
#[cfg(not(feature = "occt"))]
fn assembly_step(
    _design: &datum_core::ir::Design,
    _graph: &datum_core::assembly::AssemblyGraph,
    _solved: &datum_core::assembly::SolveResult,
    _top: &str,
    _out: (&writes::Inputs, &Path),
) -> Result<String, Vec<datum_core::Diagnostic>> {
    report::error(
        "this `datum` was built without a geometry kernel (--no-default-features); \
         `assembly -o` needs the `occt` feature",
    );
    Err(vec![])
}

/// What nothing holds: the members after their retention proofs, then the bodies of them that a
/// connector to another body of the same member does not hold.
fn loose_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    stops: &[datum_core::spring_statics::VerifiedStop],
) -> (
    datum_core::assembly::LooseReport,
    datum_core::retention::RetentionReport,
) {
    let mut loose = datum_core::assembly::loose_parts_with_preload(design, graph, solved, stops);
    let bodies =
        datum_core::bodies::loose_bodies(design, graph, solved, stops, &loose, &mut |bodies| {
            nearest_body(design, bodies)
        });
    // The retention proofs run on the SUBSET view (threads thinner, holes wider, screwed
    // parts their turn cores): a part stopped there is stopped by the real parts.
    let view = datum_core::mechanism::retention_view(design);
    let retention = retention_report(&view, graph, solved, &loose);
    datum_core::retention::apply_retention(&mut loose, &retention);
    loose.loose.extend(bodies);
    loose.loose.sort_by_key(|l| l.member);
    (loose, retention)
}

/// [`datum_core::bodies::nearest`] with the real kernel.
#[cfg(feature = "occt")]
fn nearest_body(
    design: &datum_core::ir::Design,
    bodies: &[(datum_core::ir::ShapeId, [f64; 3])],
) -> Option<usize> {
    with_check_backend(|backend| datum_core::bodies::nearest(design, bodies, backend))
}

/// Without a kernel nobody can tell.
#[cfg(not(feature = "occt"))]
fn nearest_body(
    _: &datum_core::ir::Design,
    _: &[(datum_core::ir::ShapeId, [f64; 3])],
) -> Option<usize> {
    None
}

/// PROVE every pending `nest` retention claim against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the stub (every claim
/// indeterminate — a nested part is never silently reported retained).
#[cfg(feature = "occt")]
fn retention_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    loose: &datum_core::assembly::LooseReport,
) -> datum_core::retention::RetentionReport {
    with_check_backend(|backend| {
        datum_core::retention::prove_retention(design, graph, solved, loose, backend)
    })
}

/// RUN every dovetail's proofs (analytic + measured) against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the stub (every measured proof
/// indeterminate — never a silent pass).
#[cfg(feature = "occt")]
fn dovetail_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::dovetail::DovetailReport {
    with_check_backend(|backend| datum_core::dovetail::report(design, graph, solved, backend))
}

#[cfg(not(feature = "occt"))]
fn dovetail_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::dovetail::DovetailReport {
    let mut backend = datum_core::geom::StubBackend::new();
    datum_core::dovetail::report(design, graph, solved, &mut backend)
}

/// Without OCCT a nest retention claim cannot be measured: indeterminate, never a pass.
#[cfg(not(feature = "occt"))]
fn retention_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    loose: &datum_core::assembly::LooseReport,
) -> datum_core::retention::RetentionReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::retention::prove_retention(design, graph, solved, loose, &mut backend)
}

/// Run the fastener/tool ACCESSIBILITY check against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (every scanned fastener indeterminate — never a silent pass).
#[cfg(feature = "occt")]
fn accessibility_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::accessibility::AccessibilityReport {
    with_check_backend(|backend| {
        datum_core::accessibility::check_accessibility(design, graph, solved, backend)
    })
}

/// Without OCCT there is no kernel to measure the tool-clearance overlap, so a
/// fastener with another part to scan is indeterminate (a soft fail), never a
/// silent REACHABLE. A fastener with nothing else to scan is genuinely reachable.
#[cfg(not(feature = "occt"))]
fn accessibility_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::accessibility::AccessibilityReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::accessibility::check_accessibility(design, graph, solved, &mut backend)
}

/// Search for a collision-free INSERTION ORDER against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (the order indeterminate once a second part must be cleared — never a silent
/// "assemblable"). `uncertified`: the joint connectors whose snap interference is not
/// certified (see [`uncertified_joints`]).
#[cfg(feature = "occt")]
fn insertion_order_with(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    uncertified: &[usize],
) -> datum_core::insertion::InsertionOrder {
    with_check_backend(|backend| {
        datum_core::insertion::solve_order_with(design, graph, solved, backend, uncertified)
    })
}

/// Without OCCT there is no kernel to clear the insertion samples, so an order
/// involving a second part is indeterminate (a soft fail), never a silent
/// "assemblable". A single-part design is trivially ordered.
#[cfg(not(feature = "occt"))]
fn insertion_order_with(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    uncertified: &[usize],
) -> datum_core::insertion::InsertionOrder {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::insertion::solve_order_with(design, graph, solved, &mut backend, uncertified)
}

/// VERIFY every `insertion_channel` node against the best available backend: the real
/// OCCT kernel under the `occt` feature, else the dependency-free stub. Each channel is
/// rebuilt (the same derivation the lowering uses) and the carved channel is checked to
/// CLEAR its insert (a path sweep) with a ~0 seat overlap.
#[cfg(feature = "occt")]
fn channel_report(design: &datum_core::ir::Design) -> datum_core::channel::ChannelReport {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::channel::check_channels(design, &mut backend)
}

/// Without OCCT there is no kernel to build/measure the carved channel, so every
/// `insertion_channel` is indeterminate (a soft fail), never a silent pass on an
/// un-built carve.
#[cfg(not(feature = "occt"))]
fn channel_report(design: &datum_core::ir::Design) -> datum_core::channel::ChannelReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::channel::check_channels(design, &mut backend)
}

/// Lower the EMITTED deliverable (`emitted`, BUG D2) and write it to `output`,
/// choosing the format by extension: its shape, or the envelope of a pure purchased part.
/// Either way this exports the DECLARED deliverable, never the design's last unconsumed
/// shape or last standard part. Returns a human-readable success line, or diagnostics on
/// failure.
#[cfg(feature = "occt")]
fn export(
    design: &datum_core::ir::Design,
    emitted: &datum_core::eval::EmittedDeliverable,
    (inputs, output): (&writes::Inputs, &Path),
    options: StlOptions,
) -> Result<Built, Vec<datum_core::Diagnostic>> {
    use datum_core::assembly_export::{plan_spring_assembly, write_named_plan};
    use datum_core::geom::{
        lower_shape_to_with_warnings, lower_standard_part, GeometryBackend, GeometryError,
    };
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let ext = output
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let made_at = (emitted.shape)
        .map(|root| design.shapes[root.0].span)
        .or_else(|| emitted.purchased(design).map(|part| part.span));
    let made_at = made_at.unwrap_or(datum_core::Span::new(0, 0));
    let to_diag = |e: GeometryError| vec![e.into_diagnostic(made_at)];
    // A STEP carries the ISO 68-1 basic thread (LANGUAGE.md §11.4), unless
    // `--printed-threads`: the deliverable is lowered from the export view of the design.
    let step = matches!(ext.as_str(), "step" | "stp");
    let iso = if step {
        step_thread_view(design)?
    } else {
        None
    };
    let threads = if step {
        thread_note(design, emitted.shape)
    } else {
        String::new()
    };
    let design = iso.as_ref().map_or(design, |v| &v.design);
    // Export EXACTLY the emitted deliverable. A made-solid emit lowers its recorded
    // shape; a pure purchased part (no made solid) exports its
    // envelope. We never fall back to the design's last unconsumed shape.
    let (handle, mut warnings) = match emitted.shape {
        Some(root) => {
            if let Some((plan, warnings)) = plan_spring_assembly(design, root, &mut backend)? {
                if matches!(ext.as_str(), "step" | "stp") {
                    let stem = output
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("part");
                    keep_at_write(inputs, output)?;
                    write_named_plan(&plan, stem, output, &mut backend)?;
                    return Ok((
                        format!(
                            "OK: wrote {} (STEP{threads}, {})",
                            output.display(),
                            file_size(output)
                        ),
                        warnings,
                    ));
                }
                (plan.compound(&mut backend).map_err(to_diag)?, warnings)
            } else {
                let lowered = lower_shape_to_with_warnings(design, &mut backend, root)?;
                (lowered.handle, lowered.warnings)
            }
        }
        None => {
            let Some(part) = emitted.purchased(design) else {
                return Err(vec![datum_core::Diagnostic::error(
                    "nothing to export: the emitted deliverable has no buildable geometry",
                    datum_core::Span::new(0, 0),
                )
                .with_code("E0403")]);
            };
            let h = lower_standard_part(part, &mut backend)
                .map_err(|e| vec![e.into_diagnostic(part.span)])?;
            (h, Vec::new())
        }
    };

    keep_at_write(inputs, output)?;
    match ext.as_str() {
        "svg" | "dxf" => {
            laser::write_single(design, emitted.shape, &mut backend, handle, output, &ext)
                .map(|message| (message, warnings))
        }
        "stl" => {
            // The STL is a print file: a SINGLE part is written in its print orientation
            // (W7 B7, like `datum export`); an assembly's STL is the assembled picture.
            let up = (emitted.shape)
                .filter(|&root| datum_core::assembly::leaf_members(design, root) == [root])
                .map(|root| design.manufacturing_resolver().part(root).print_up);
            let rotation = up.and_then(datum_core::process::print_rotation);
            let mesh = match rotation {
                Some((axis, angle)) => backend
                    .rotate(handle, axis[0], axis[1], axis[2], angle)
                    .map_err(to_diag)?,
                None => handle,
            };
            let written = datum_occt::write_print_stl(
                &mut backend,
                mesh,
                output,
                options.deflection,
                options.ascii_stl,
            )
            .map_err(to_diag)?;
            if let Some(reason) = written.fallback {
                warnings.push(stl_warning(output, reason, made_at));
            }
            let tris = written.mesh.tris.len();
            let oriented = match (rotation, up) {
                (Some(_), Some(up)) => format!(
                    ", in print orientation: part {} up",
                    datum_core::process::describe_up(up)
                ),
                _ => String::new(),
            };
            let message = format!(
                "OK: wrote {} ({} triangles, {}{oriented})",
                output.display(),
                tris,
                file_size(output)
            );
            Ok((message, warnings))
        }
        "step" | "stp" => {
            // A union deliverable is written as a named, grouped STEP (one sub-assembly
            // per nested union, one named component per member).
            let stem = output
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("part")
                .to_string();
            match (emitted.shape)
                .and_then(|root| datum_core::step_names::named_tree(design, root, &stem))
            {
                Some(tree) => backend.write_step_named(handle, &tree, output),
                None => backend.write_step(handle, output),
            }
            .map_err(to_diag)?;
            let message = format!(
                "OK: wrote {} (STEP{threads}, {})",
                output.display(),
                file_size(output)
            );
            Ok((message, warnings))
        }
        other => {
            report::error(format_args!(
                "unsupported output extension `.{other}` (use .stl, .step, .stp, .svg, or .dxf)"
            ));
            Err(vec![])
        }
    }
}

/// Without the `occt` feature there is no kernel to build with.
#[cfg(not(feature = "occt"))]
fn export(
    _design: &datum_core::ir::Design,
    _emitted: &datum_core::eval::EmittedDeliverable,
    _output: (&writes::Inputs, &Path),
    _options: StlOptions,
) -> Result<Built, Vec<datum_core::Diagnostic>> {
    report::error(
        "this `datum` was built without a geometry kernel (--no-default-features); \
         `build -o` needs the `occt` feature",
    );
    Err(vec![])
}

/// A successful geometry build: the `OK: wrote …` line plus the lowering's non-fatal
/// warnings (W0491 — a `cut_opt` whose tool removed nothing), which the caller renders
/// with source carets.
type Built = (String, Vec<datum_core::Diagnostic>);

/// Surface any TILTED gear-chain layout warning (W0420) from the solved assembly,
/// so no command SILENTLY emits a bent train when an even-tooth
/// driven gear phases the closed-form layout off-axis. It looks at what is emitted, each of the `roots` on its
/// own, never at the last shape of the source. Kernel-free; never flips the exit code (a
/// warning, not an error) — the meshes themselves stay interference-free.
fn emit_layout_warnings(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
) {
    use datum_core::assembly::{layout_warnings, solve};
    let is_mesh = |c: &datum_core::ir::Connector| c.kind == datum_core::ir::ConnectorKind::GearMesh;
    if roots.is_empty() || !design.connectors.iter().any(is_mesh) {
        return;
    }
    let mut diags = Vec::new();
    for graph in datum_core::joint::deliverable_graphs(design, roots) {
        let solved = solve(design, &graph);
        for warning in layout_warnings(design, &graph, &solved) {
            // (A sub-assembly emitted on its own and in a bigger one is told about once.)
            if !diags.contains(&warning) {
                diags.push(warning);
            }
        }
    }
    report::diagnostics(&diags, source);
}

/// Discharge the design's deferred obligations against built OCCT geometry and
/// report each PASS / FAIL / INDETERMINATE with a measured-vs-required caret.
/// Exit code:
/// - [`ExitCode::FAILURE`] (`1`) iff any obligation HARD-fails (a measured
///   violation);
/// - [`EXIT_INDETERMINATE`] (`3`) iff none hard-fails but one or more could NOT
///   be MEASURED — the design was not verified, so CI must not green-light it
///   (distinct from `1` so a violation and an unmeasured obligation read apart);
/// - [`ExitCode::SUCCESS`] (`0`) iff every obligation was measured and passed.
///
/// STL/STEP export already happened; this only reports + sets the status.
#[cfg(feature = "occt")]
fn discharge_obligations(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    within: Within,
    fem: bool,
    roots: &[datum_core::ir::ShapeId],
    ways: &[gaps::Way],
) -> ExitCode {
    discharge_obligations_with_backend(design, source, within, fem, (roots, ways), None)
}

/// A design without obligations: it is verified where each part of it has its place.
fn nothing_to_discharge(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    roots: &[datum_core::ir::ShapeId],
) -> ExitCode {
    let graphs = datum_core::joint::deliverable_graphs(design, roots);
    let unplaced = |g| datum_core::stack_height::diagnostics(design, g);
    let unplaced: Vec<datum_core::Diagnostic> = graphs.iter().flat_map(unplaced).collect();
    if unplaced.is_empty() {
        report::line("OK: no obligations to discharge");
        return ExitCode::SUCCESS;
    }
    report::diagnostics_once(&unplaced, source);
    report::error(format_args!(
        "not every part of what is emitted has its place, so the design was not verified — exit \
         {EXIT_INDETERMINATE}"
    ));
    ExitCode::from(EXIT_INDETERMINATE)
}

#[cfg(feature = "occt")]
fn discharge_obligations_with_backend(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    within: Within,
    fem: bool,
    (roots, ways): (&[datum_core::ir::ShapeId], &[gaps::Way]),
    backend: Option<&mut datum_occt::OcctBackend>,
) -> ExitCode {
    use datum_core::discharge::Status;
    if design.obligations.is_empty() {
        return nothing_to_discharge(design, source, roots);
    }

    let mut owned_backend;
    let backend = match backend {
        Some(backend) => backend,
        None => {
            owned_backend = datum_occt::OcctBackend::new();
            &mut owned_backend
        }
    };
    // FEM obligations run only with `--fem` (decision D5); otherwise each is
    // INDETERMINATE "FEM obligations not run (datum simulate or --fem)".
    let opts = datum_core::discharge::DischargeOptions {
        fem: fem.then(simulate::fem_run_options),
        ..datum_core::discharge::DischargeOptions::on_emitted(roots.to_vec())
    };
    // A mechanism design measures only the forms that are CONSERVATIVE on its check view
    // there (printed threads as their envelope cylinders, screwed parts as their turn
    // envelopes — supersets of the real parts): `clearance(a, b) >= x` and a pair's
    // `interference(a, b) <= v`, without booleaning hundreds of helical threads. Every
    // other obligation (volume / mass / weight, FEM, the opposite bounds) is measured on
    // the REAL parts, as `datum simulate` does. Thread engagement is the `screw`
    // connector's own proof. One report, in the obligations' order.
    let mut report = datum_core::discharge::discharge_with_check_view(design, backend, &opts);
    datum_core::motion_check::position::say_where_measured(design, roots, &mut report.results);
    // A FEM result that could not be cached still stands (best effort).
    for note in &report.notes {
        report::note(note);
    }
    // `verify` builds the geometry ONLY here, so its build warnings (W0491) surface
    // here; `build -o` already printed them from the export.
    if within == Within::Verify {
        report::diagnostics(&report.warnings, source);
    } else {
        // A screwed part the obligations' CHECK VIEW could not turn (W0771) is no warning of
        // the export (which builds the real parts): reported here, with the obligations it
        // leaves indeterminate. So are the FEM cases' singular edge peaks (W0816), which
        // only `--fem` measures.
        let turns: Vec<datum_core::Diagnostic> = report
            .warnings
            .iter()
            .filter(|w| matches!(w.code.as_deref(), Some("W0771" | "W0816" | "W0817")))
            .cloned()
            .collect();
        report::diagnostics(&turns, source);
    }

    print_obligation_results(design, &report, source, within, ways);
    report::diagnostics(&report.unbuilt, source);

    let not_run = report
        .results
        .iter()
        .filter(|r| r.code == Some("W0800"))
        .count();
    if not_run > 0 {
        report::error(format_args!(
            "{not_run} {}",
            datum_core::discharge::FEM_NOT_RUN.replacen(
                "FEM obligations",
                if not_run == 1 {
                    "FEM obligation"
                } else {
                    "FEM obligations"
                },
                1
            )
        ));
    }
    let status = report.status();
    match status {
        Status::Fail => report::error("one or more obligations FAILED against the built geometry"),
        // Indeterminate is NOT a pass: the design was never measured, so exit 3
        // (distinct from 1 = a measured violation, 0 = measured + passed). CI
        // must not green-light a design whose obligations could not be measured.
        Status::Indeterminate if report.indeterminate() > 0 => report::error(format_args!(
            "{} obligation(s) could NOT be measured (indeterminate); the design was not \
             verified — exit 3",
            report.indeterminate()
        )),
        Status::Indeterminate => report::error(
            "an emitted deliverable could NOT be built, or not with all of its parts, so the design was not verified — exit 3",
        ),
        // (The sum says it.)
        Status::Pass if within.short() => {}
        Status::Pass => report::line("OK: all obligations discharged against the built geometry"),
    }
    status_exit(status)
}

/// `ways`: what was seen on the way of the requirements of `design`, if `report` has a result for each
/// of them, in their order; else empty.
fn print_obligation_results(
    design: &datum_core::ir::Design,
    report: &datum_core::discharge::DischargeReport,
    source: &SourceMap,
    within: Within,
    ways: &[gaps::Way],
) {
    // Render each obligation result as a localized diagnostic (caret at the
    // predicate). A hard FAIL is an error, indeterminate a warning, pass a note.
    let diags = obligation_diagnostics(report);
    report::diagnostics(&diags, source);

    // A deterministic, machine-readable per-obligation summary on stdout.
    let full = |r: &datum_core::discharge::ObligationResult| {
        format!("{} [{}] — {}", r.description, r.target, r.detail)
    };
    let (lines, place) = if within.short() {
        requirements::in_short(&report.results)
    } else {
        (report.results.iter().map(full).collect(), None)
    };
    for (i, (r, text)) in report.results.iter().zip(lines).enumerate() {
        let on_the_way = match design.obligations.get(i) {
            Some(o) if !ways.is_empty() => gaps::Way::under(ways, o),
            _ => Vec::new(),
        };
        report::requirement(r.status, text, gaps::Way::records(&on_the_way));
        for line in gaps::Way::lines(&on_the_way) {
            report::line(format_args!("  gap: {line}"));
        }
        requirements::place_record(design, source, r);
    }
    report::line(format_args!(
        "obligations: {} passed, {} failed, {} indeterminate{}",
        report.passed(),
        report.failed(),
        report.indeterminate(),
        place.map_or(String::new(), |at| {
            let others = report.results.iter().any(|r| r.placed.is_some());
            let but = if others {
                " where no position is said"
            } else {
                ""
            };
            format!("; as built{but}, with {at}")
        })
    ));
}

fn discharge_remaining_obligations(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    within: Within,
    fem: bool,
    roots: &[datum_core::ir::ShapeId],
    ways: &[gaps::Way],
) -> ExitCode {
    discharge_after_spring_gate(design, |design| {
        discharge_obligations(design, source, within, fem, roots, ways)
    })
}

fn discharge_after_spring_gate(
    design: &datum_core::ir::Design,
    discharge: impl FnOnce(&datum_core::ir::Design) -> ExitCode,
) -> ExitCode {
    use datum_core::discharge::is_spring_metric;
    if !design.obligations.iter().any(is_spring_metric) {
        return discharge(design);
    }
    let remaining: Vec<_> = design
        .obligations
        .iter()
        .filter(|o| !is_spring_metric(o))
        .cloned()
        .collect();
    if remaining.is_empty() {
        return ExitCode::SUCCESS;
    }
    let mut design = design.clone();
    design.obligations = remaining;
    discharge(&design)
}

/// Map a discharge report's per-obligation results to localized diagnostics so
/// the predicate gets an ariadne caret: FAIL -> error, INDETERMINATE -> warning,
/// PASS -> note. Deterministic (results are already in IR order).
fn obligation_diagnostics(
    report: &datum_core::discharge::DischargeReport,
) -> Vec<datum_core::Diagnostic> {
    use datum_core::discharge::Status;
    use datum_core::Diagnostic;

    let mut out: Vec<Diagnostic> = Vec::new();
    for r in &report.results {
        let msg = r.detail.clone();
        // A FEM result carries its own code (W4b): `E08xx` for a defective load case,
        // `W08xx` for an unmeasured one.
        let d = match r.status {
            Status::Fail => Diagnostic::error(msg, r.span).with_code(r.code.unwrap_or("D0001")),
            Status::Indeterminate => {
                Diagnostic::warning(msg, r.span).with_code(r.code.unwrap_or("D0002"))
            }
            Status::Pass => Diagnostic::note(msg, r.span).with_code("D0003"),
        };
        // Several obligations on one defective / unmeasured load case: report it once.
        if r.code.is_some() && out.contains(&d) {
            continue;
        }
        out.push(d);
    }
    out
}

/// Without the `occt` feature there is no kernel to measure geometry, so the
/// obligations cannot be discharged. This is the INDETERMINATE outcome: the design
/// was never measured, so it must surface NON-ZERO (exit 3), never a silent pass —
/// CI cannot green-light a design whose obligations could not be measured. A design
/// with NO obligations has nothing to measure and still exits 0.
#[cfg(not(feature = "occt"))]
fn discharge_obligations(
    design: &datum_core::ir::Design,
    source: &SourceMap,
    within: Within,
    _fem: bool,
    roots: &[datum_core::ir::ShapeId],
    _ways: &[gaps::Way],
) -> ExitCode {
    if design.obligations.is_empty() {
        return nothing_to_discharge(design, source, roots);
    }
    // Where a part is needs no kernel.
    let placed = placed(design, roots);
    if !placed.results.is_empty() {
        print_obligation_results(design, &placed, source, within, &[]);
    }
    let n = design
        .obligations
        .len()
        .saturating_sub(placed.results.len());
    if placed.has_hard_failure() {
        report::error("one or more obligations FAILED");
        return ExitCode::FAILURE;
    }
    if n == 0 {
        return status_exit(placed.status());
    }
    let (plural, verb) = if n == 1 { ("", "is") } else { ("s", "are") };
    report::error(format_args!(
        "this `datum` was built without a geometry kernel (--no-default-features); \
         cannot measure geometry, so {} obligation{} {} left INDETERMINATE (not discharged) — \
         the design was not verified, exit 3",
        n, plural, verb
    ));
    ExitCode::from(EXIT_INDETERMINATE)
}

/// A human-readable byte size for `path`, or a fallback string.
fn file_size(path: &Path) -> String {
    match std::fs::metadata(path) {
        Ok(m) => format!("{} bytes", m.len()),
        Err(_) => "size unknown".to_string(),
    }
}

fn run_lex(file: &Path) -> ExitCode {
    let source = match read_source(file) {
        Ok(s) => s,
        Err(code) => return code,
    };
    let filename = file.display().to_string();

    let lexed = datum_core::lexer::lex(&source);
    for tok in &lexed.tokens {
        println!("{:?}", tok);
    }
    if !lexed.errors.is_empty() {
        report::diagnostics(&lexed.errors, &SourceMap::single(filename, source));
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod threading_gate_tests {
    use super::*;
    use datum_core::discharge::Status;
    use datum_core::ride_motion::SHARED_CLEARANCE_MARGIN;

    #[test]
    fn circulation_requires_a_measured_margin() {
        for margin in [f64::NAN, 0.0, SHARED_CLEARANCE_MARGIN * 0.5] {
            assert_eq!(
                threading_circulation_status(Status::Pass, margin),
                Status::Indeterminate
            );
        }
        for margin in [SHARED_CLEARANCE_MARGIN, f64::INFINITY] {
            assert_eq!(
                threading_circulation_status(Status::Pass, margin),
                Status::Pass
            );
            assert_eq!(
                threading_circulation_status(Status::Fail, margin),
                Status::Fail
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Cli;
    use clap::CommandFactory;

    /// The `about` and the long help of subcommand `name`.
    fn help(name: &str) -> (String, String) {
        let cmd = Cli::command();
        let sub = cmd
            .find_subcommand(name)
            .unwrap_or_else(|| panic!("no subcommand `{name}`"));
        (
            sub.get_about().map(|s| s.to_string()).unwrap_or_default(),
            sub.get_long_about()
                .map(|s| s.to_string())
                .unwrap_or_default(),
        )
    }

    #[test]
    fn each_subcommand_keeps_its_own_help() {
        let (about, long) = help("assembly");
        assert!(about.starts_with("Solve the assembly"), "{about}");
        assert!(!long.contains("Fusion"), "{long}");
        let (about, long) = help("fusion-push");
        assert!(
            about.starts_with("Run a `datum export --target fusion` export"),
            "{about}"
        );
        assert!(!long.contains("Solve the assembly"), "{long}");
        Cli::command().debug_assert();
    }

    /// A bug report asks for it (`.github/ISSUE_TEMPLATE/bug.yml`).
    #[test]
    fn the_version_is_that_of_the_version_file() {
        let file = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../VERSION"))
            .expect("the VERSION file");
        assert_eq!(
            Cli::command().render_version(),
            format!("datum {}\n", file.trim())
        );
    }
}
