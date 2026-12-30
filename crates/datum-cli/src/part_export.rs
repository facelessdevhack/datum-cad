//! PER-PART EXPORT — `datum export <PATH> -o <DIR>` (plan W3, task T6).
//!
//! Writes EVERY fabricated part of the design as its own pair of files in `<DIR>`:
//! `<stem>.step` (the B-rep solid — the CAD deliverable) and `<stem>.stl` (the mesh, for
//! printing). What counts as a part:
//!
//! - a **single-part deliverable** (an `emit` of a solid / leaf part) is one part, named
//!   by the deliverable (`machined_housing`) — in a mechanism design not when it is
//!   environment geometry (`reference(…)`, an import), which is never printed;
//! - an **assembly deliverable** (`assembly(...)` / `union(...)`) contributes each of its
//!   LEAF members — a nested sub-assembly is flattened exactly the way the connector
//!   graph flattens it (`assembly::leaf_members`) — named exactly like the assembled
//!   STEP's products (`assembly::member_display_names`: the source binding `base` /
//!   `br/a`, else `part-<i>`), plus every custom nut SOLID of a
//!   `panel_mount(hole, part, nut)` (named `<part> nut`, like the assembled STEP; one nut
//!   shape shared by several mounts is one file counted once per mount);
//! - a **purchased deliverable** (a bare standard part) is not fabricated: it is SKIPPED
//!   with a note (order it — `datum bom`; `datum build -o` writes its envelope). A design
//!   with nothing to fabricate is `E0509`.
//!
//! Each part is lowered in its OWN modeling frame — never its assembled pose — which is
//! the frame it was designed in; `datum assembly -o` is the assembled picture.
//!
//! **Print orientation (W7 B7).** Every STL is written ALREADY IN PRINT ORIENTATION: a
//! part whose resolved `print_up` (`part.print_up = (0, 0, -1);`, or inherited from an
//! enclosing assembly) is not its `+Z` is turned by the smallest rotation about its
//! origin that brings that direction to `+Z` ([`datum_core::process::print_rotation`]).
//! The STEP stays in the modeling frame (the B-rep CAD deliverable, byte-identical to
//! `datum build -o <stem>.step`).
//!
//! **On the bed.** The STL of a 3-D printed part ([`PlannedPart::printed`]) is then moved along
//! Z alone until its lowest point is at `z = 0`
//! ([`datum_core::geom::TriMesh::stand_on_bed`]), unless `--no-bed`. A laser-cut plate, a
//! milled, turned or cast part and environment geometry stay at the height they are drawn.
//!
//! **File names** ([`datum_core::part_plan::file_stems`]): the part name with every character outside
//! `[A-Za-z0-9_-]` replaced by `_` (`br/a` → `br_a`), capped at [`datum_core::part_plan::MAX_STEM`] bytes, a
//! Windows device name (`con`, `nul`, `com1`, …) suffixed with `_`, then de-duplicated
//! CASE-INSENSITIVELY (so the set is collision-free on every file system) in part order by
//! appending `-2`, `-3`, … — deterministic for a given source.
//!
//! **Determinism.** The STEP writer pins its header and names the product after the file
//! stem, so a part's STEP is byte-identical to `datum build -o <stem>.step` of the same
//! solid; STL meshing is deterministic for a fixed deflection. Every STEP is written
//! BEFORE any STL, so each is taken from the unmeshed solid, exactly as `build -o` does.
//!
//! **Mechanism assemblies** (printed screws / mechanism joints) also get one GLOBAL STEP per
//! assembly deliverable ([`datum_core::part_plan::PlannedAssembly`]: every member at its solved pose, real
//! threads), named by the `emit` (`<emit>_assembly` when a part already has that name).
//! Its stem is planned together with the parts' (after them), so it
//! never overwrites a part's file or another assembly's, whatever the case or sanitizing.
//! An assembly with a spring also gets a global STEP. The purchased spring appears
//! there at its installed length and contributes to the BOM.
//!
//! **3MF print files** ([`datum_core::part_plan::PlannedPrintSet`], [`crate::threemf`]): every
//! deliverable with a 3-D printed part ([`PlannedPart::printed`]: not laser-cut, not milled /
//! turned / cast, not environment geometry) also gets ONE `<stem>.3mf` holding all of them —
//! each print file one object (its STL's mesh, in print orientation, resting on the bed) with
//! one build item per copy, laid out apart — so a slicer loads the whole print set at once
//! and arranges it on its beds. A print mesh that is not one closed surface is written as it
//! is, with a `W0516` warning naming the part.
//!
//! **Nothing half-written, nothing lost.** Every part is lowered BEFORE anything touches
//! the disk (a build failure writes nothing); every file — the assemblies' STEPs included —
//! is then written by [`write_part_files`], the one writer, which first passes the shared
//! pre-write gate ([`crate::pre_write_gate`] — where the D13 joint proofs will run), stages
//! all files in a uniquely named temporary directory and only then moves them into place
//! ([`commit_staged`]: preflight, move replaced files aside, roll back on failure). A
//! failure (`E0510`) keeps nothing from the export and leaves the user's previous files
//! as they were.

#[cfg(feature = "occt")]
use datum_core::assembly::build_graph_for;
use datum_core::export_files::{cannot_make, in_export_dir, KeptFiles, Staging};
pub use datum_core::export_files::export_profile;
#[cfg(feature = "occt")]
use datum_core::export_files::part_paths;
#[cfg(feature = "occt")]
use datum_core::geom::GeometryError;
use datum_core::geom::StlOptions;
use datum_core::ir::{Design, ShapeId};
pub use datum_core::part_plan::plan_parts;
use datum_core::part_plan::PartPlan;
#[cfg(feature = "occt")]
use datum_core::part_plan::{PlannedAssembly, PlannedPart, PlannedPrintSet};
#[cfg(feature = "occt")]
use datum_occt::part_files::{
    build_parts, stage_parts as stage_files, BuiltParts, Folders, NotStaged,
};
use std::path::{Path, PathBuf};

impl KeptFiles for crate::writes::Inputs {
    fn keep(&self, touched: &[PathBuf]) -> Result<(), String> {
        crate::writes::keep(self, touched, "folder")
    }

    fn moved(&self, target: &Path, aside: &Path) -> bool {
        self.moved(target, aside)
    }

    fn refusal(&self, target: &Path) -> String {
        crate::writes::refusal(&[target], "folder")
    }
}

/// A refused / failed export: what to print and the exit code.
pub struct ExportError {
    /// Localized diagnostics to render (may be empty).
    pub diags: Vec<datum_core::Diagnostic>,
    /// The closing `error: …` / `[E05xx] Error: …` line.
    pub message: String,
    /// The process exit code.
    pub code: std::process::ExitCode,
}

/// One written part.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenPart {
    /// The part's name.
    pub name: String,
    /// Its deliverable.
    pub deliverable: String,
    /// The STEP file.
    pub step: PathBuf,
    /// The STL file.
    pub stl: PathBuf,
    /// The STL's triangle count.
    pub triangles: usize,
    /// SVG and DXF centerlines, plus measured sheet thickness in mm.
    pub cut: Option<(PathBuf, PathBuf, f64)>,
    /// The print orientation the STL was turned to (`None`: printed in its own `+Z`,
    /// written as modelled).
    pub print_up: Option<[f64; 3]>,
    /// How many copies to print from this file ([`datum_core::part_plan::PlannedPart::count`]) — carried with the
    /// file itself, since two mechanism files can share a part name (`brett`, `brett-2`).
    pub count: usize,
    /// A named part's member name ([`PlannedPart::member`]).
    pub member: Option<String>,
    /// The thread geometry its STEP carries (`", ISO 68-1 threads"` / `", printed
    /// threads"`), empty when it holds no printed thread ([`crate::thread_note`]).
    pub threads: String,
}

/// One written mechanism assembly STEP.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenAssembly {
    /// The deliverable's name.
    pub name: String,
    /// The STEP file.
    pub step: PathBuf,
    /// How many members it places.
    pub members: usize,
    /// The thread geometry its STEP carries ([`WrittenPart::threads`]).
    pub threads: String,
}

/// One written 3MF print file.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct WrittenPrintSet {
    /// The deliverable's name ([`datum_core::part_plan::PlannedPrintSet::name`]).
    pub name: String,
    /// The 3MF file.
    pub path: PathBuf,
    /// How many objects (distinct print files) it holds.
    pub objects: usize,
    /// How many copies (build items) in all.
    pub copies: usize,
}

/// A successful export: the written parts and the lowering's non-fatal warnings.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
pub struct Exported {
    /// Every written part, in plan order.
    pub parts: Vec<WrittenPart>,
    /// Every written mechanism assembly STEP, in plan order.
    pub assemblies: Vec<WrittenAssembly>,
    /// Every written 3MF print file, in plan order.
    pub prints: Vec<WrittenPrintSet>,
    /// Non-fatal warnings (`W0491` lowering, `W0516` print meshes), rendered by the caller.
    pub warnings: Vec<datum_core::Diagnostic>,
    /// What the motions have seen of the `clearance` requirements that are judged after the export.
    pub ways: Vec<crate::gaps::Way>,
}

/// Checks required before the staged files can be written.
#[derive(Clone, Copy)]
pub struct ExportChecks {
    pub obligations: bool,
    pub fem: bool,
}

/// Lower every planned part (nothing is written if one fails), then write them all
/// through [`write_part_files`].
#[cfg(feature = "occt")]
pub fn export_parts(
    design: &Design,
    roots: &[ShapeId],
    source: &datum_core::diag::SourceMap,
    plan: &PartPlan,
    (dir, inputs): (&Path, &crate::writes::Inputs),
    options: StlOptions,
    checks: ExportChecks,
) -> Result<Exported, ExportError> {
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let iso = crate::step_thread_view(design).map_err(|diags| ExportError {
        diags,
        message: "error: the STEP thread geometry could not be made — nothing was written"
            .to_string(),
        code: std::process::ExitCode::FAILURE,
    })?;
    let BuiltParts {
        lowered,
        step_handles,
        mut warnings,
    } = build_parts(design, iso.as_ref(), plan, &mut backend).map_err(|why| ExportError {
        diags: why.diags,
        message: why.message,
        code: std::process::ExitCode::FAILURE,
    })?;
    let step_design = iso.as_ref().map_or(design, |v| &v.design);
    let (written, ways) = write_part_files(
        &mut backend,
        (design, step_design, &step_handles),
        roots,
        source,
        (&lowered, &plan.assemblies, &plan.print_sets, checks),
        (dir, inputs),
        options,
    )?;
    warnings.extend(written.warnings);
    Ok(Exported {
        parts: written.parts,
        assemblies: written.assemblies,
        prints: written.prints,
        warnings,
        ways,
    })
}

/// Without the `occt` feature there is no kernel to build with (mirrors `build -o`).
#[cfg(not(feature = "occt"))]
pub fn export_parts(
    _design: &Design,
    _roots: &[ShapeId],
    _source: &datum_core::diag::SourceMap,
    _plan: &PartPlan,
    _to: (&Path, &crate::writes::Inputs),
    _options: StlOptions,
    _checks: ExportChecks,
) -> Result<Exported, ExportError> {
    Err(ExportError {
        diags: Vec::new(),
        message:
            "error: this `datum` was built without a geometry kernel (--no-default-features); \
                  `export` needs the `occt` feature — nothing was written"
                .to_string(),
        code: std::process::ExitCode::FAILURE,
    })
}

/// A planned part and its lowered solid (its modeling frame).
#[cfg(feature = "occt")]
type LoweredPart<'a> = (&'a PlannedPart, datum_core::geom::Handle);

/// Where the STEPs come from: the printed design (every check, STL and 3MF), the design the
/// STEPs are lowered from (the ISO export view, else the same), and per lowered part the
/// ISO-thread solid of its STEP (`None`: its printed solid; LANGUAGE.md §11.4).
#[cfg(feature = "occt")]
type StepSource<'a> = (
    &'a Design,
    &'a Design,
    &'a [Option<datum_core::geom::Handle>],
);

/// THE writer of the per-part export: every file `datum export` produces is written
/// here and nowhere else.
///
/// 1. The shared PRE-WRITE GATE ([`crate::pre_write_gate`]) — the single place the D13
///    joint proofs will refuse a design — runs before anything touches the disk.
/// 2. `dir` is created if missing (`E0508` if it cannot be).
/// 3. Every part's STEP, then STL, then every mechanism assembly's global STEP
///    ([`PlannedAssembly`]), then every deliverable's 3MF print file ([`PlannedPrintSet`])
///    is written into a fresh, uniquely named staging directory
///    inside `dir` (`tempfile`; same file system), under its FINAL file name — so the STEP
///    header / product name is exactly what `build -o <stem>.step` writes.
/// 4. [`commit_staged`] moves them ALL into place in one transaction: every target is
///    preflighted first (absent or a plain file), a file it replaces is first moved aside
///    into the staging directory, and on any failure everything is rolled back.
///
/// A failure is `E0510`, exit 1 (an assembly STEP that cannot be written carries its own
/// diagnostics): nothing from this export is kept, the user's previous files in `dir` are
/// left (or put back) exactly as they were, and a `dir` this call created is removed again
/// when left empty.
#[cfg(feature = "occt")]
fn write_part_files(
    backend: &mut impl datum_core::geom::GeometryBackend,
    (design, step_design, step_handles): StepSource<'_>,
    roots: &[ShapeId],
    source: &datum_core::diag::SourceMap,
    (lowered, assemblies, print_sets, checks): (
        &[LoweredPart<'_>],
        &[PlannedAssembly],
        &[PlannedPrintSet],
        ExportChecks,
    ),
    (dir, inputs): (&Path, &crate::writes::Inputs),
    options: StlOptions,
) -> Result<(Written, Vec<crate::gaps::Way>), ExportError> {
    // Told before the work; the commit asks again.
    let parts = lowered.iter().flat_map(|(part, _)| {
        let (step, stl) = part_paths(dir, &part.stem);
        let cut = (part.laser_kerf_mm.iter())
            .flat_map(|_| ["svg", "dxf"].map(|ext| dir.join(format!("{}.{ext}", part.stem))));
        [step, stl].into_iter().chain(cut)
    });
    let steps = (assemblies.iter()).map(|a| dir.join(format!("{}.step", a.stem)));
    let prints = (print_sets.iter()).map(|p| dir.join(format!("{}.3mf", p.stem)));
    let targets: Vec<PathBuf> = parts.chain(steps).chain(prints).collect();
    crate::writes::keep(inputs, &targets, "folder").map_err(|why| ExportError {
        diags: Vec::new(),
        message: format!(
            "[E0510] Error: {why} — nothing was written to `{}`",
            dir.display()
        ),
        code: std::process::ExitCode::FAILURE,
    })?;
    // D13 — nothing may be written before the gate admits the design.
    let t0 = std::time::Instant::now();
    let gate = crate::pre_write_gate(design, roots, source, checks.obligations, checks.fem, None);
    export_profile(
        "pre-write gate (joint, insertion, spring and circulation proofs)",
        t0,
    );
    let ways = gate.map_err(|code| ExportError {
        diags: Vec::new(),
        message: "error: the design was refused before writing — nothing was written".into(),
        code,
    })?;
    // The writes do not use the gate's kernel state: give its memory back before the
    // assemblies' global STEPs are planned.
    crate::release_check_backend();
    give_back_freed_memory();
    let stage_error = |e: StageError| ExportError {
        diags: e.diags,
        message: format!("[{}] Error: {}", e.code, e.why),
        code: std::process::ExitCode::FAILURE,
    };
    let written = in_export_dir(
        dir,
        |e| no_folder(dir, &e),
        || {
            stage_and_commit(
                backend,
                (design, step_design, step_handles),
                (lowered, assemblies, print_sets),
                (dir, inputs),
                options,
            )
            .map_err(stage_error)
        },
    )?;
    Ok((written, ways))
}

/// Return the heap memory the pre-write gate freed to the system before the writes start.
/// The gate measures its roots on worker threads (each root's checks, each root's mounting
/// order lane), each with its own kernel backend; a backend dropped on its thread frees its
/// shapes and meshes into that thread's malloc arena, which glibc keeps (gigabytes on a
/// large machine) after the thread is gone — so the writes' peak would sit on top of it.
/// Memory only: nothing computed or written depends on it.
#[cfg(feature = "occt")]
fn give_back_freed_memory() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        extern "C" {
            fn malloc_trim(pad: usize) -> std::ffi::c_int;
        }
        // SAFETY: `malloc_trim` only returns free heap pages to the system; it takes no
        // pointer and is safe to call from any thread at any time.
        unsafe {
            malloc_trim(0);
        }
    }
}

/// Why staging / committing the export failed: the E0510 reason, plus the diagnostics of an
/// assembly STEP that could not be written (empty otherwise).
#[cfg(feature = "occt")]
struct StageError {
    code: &'static str,
    why: String,
    diags: Vec<datum_core::Diagnostic>,
}

#[cfg(feature = "occt")]
impl From<NotStaged> for StageError {
    fn from(not: NotStaged) -> Self {
        StageError {
            code: "E0510",
            why: not.why,
            diags: not.diags,
        }
    }
}

#[cfg(feature = "occt")]
impl From<String> for StageError {
    fn from(why: String) -> Self {
        StageError {
            code: "E0510",
            why,
            diags: Vec::new(),
        }
    }
}

/// Everything one export wrote, plus the warnings of its print meshes (`W0516`).
#[cfg(feature = "occt")]
struct Written {
    parts: Vec<WrittenPart>,
    assemblies: Vec<WrittenAssembly>,
    prints: Vec<WrittenPrintSet>,
    warnings: Vec<datum_core::Diagnostic>,
}

/// Stage every file — each part's STEP + STL, then each mechanism assembly's global STEP,
/// then each deliverable's 3MF — in a fresh staging directory, then [`commit_staged`] them all
/// at once. `Err` carries the E0510 reason. The staging directory is removed on return (the
/// `TempDir` drop), unless a rollback could not put a user's file back — then it is kept and
/// named.
#[cfg(feature = "occt")]
fn stage_and_commit(
    backend: &mut impl datum_core::geom::GeometryBackend,
    (design, step_design, step_handles): StepSource<'_>,
    (lowered, assemblies, print_sets): (&[LoweredPart<'_>], &[PlannedAssembly], &[PlannedPrintSet]),
    (dir, inputs): (&Path, &crate::writes::Inputs),
    options: StlOptions,
) -> Result<Written, StageError> {
    // A 3MF in the way that datum did not write — a slicer saves its project (supports,
    // modifiers, plates) into the 3MF it opened — is never replaced: refused before anything
    // is meshed or staged, and checked again right before the commit (meshing takes a while,
    // the slicer may save meanwhile).
    foreign_3mf(dir, print_sets)?;
    let staging = Staging::new(dir, inputs)?;
    let new_dir = staging.new_dir.clone();
    let untouched = || format!("nothing was written to `{}`", dir.display());
    let mut warnings = Vec::new();
    let (parts, print_meshes, written_assemblies) = std::thread::scope(|scope| {
        // Each assembly's global STEP is PLANNED (the design scoped to the deliverable, every
        // member lowered at its solved pose on a fresh backend) on a worker thread while the
        // parts are staged here, then staged under its planned stem like a part's STEP.
        let steps = AssemblySteps::prepare(scope, (design, step_design), assemblies, &new_dir);
        let (parts, print_meshes) = match stage_parts(
            backend,
            (design, step_design, step_handles),
            lowered,
            &staging,
            dir,
            options,
            &mut warnings,
        ) {
            Ok(staged) => staged,
            Err(e) => {
                steps.discard();
                return Err(e);
            }
        };
        let mut written_assemblies = Vec::with_capacity(assemblies.len());
        for (a, written) in assemblies.iter().zip(steps.write()) {
            let members = written.map_err(|diags| StageError {
                code: "E0510",
                why: format!(
                    "could not write the assembled STEP of `{}` — {}",
                    a.name,
                    untouched()
                ),
                diags,
            })?;
            written_assemblies.push(WrittenAssembly {
                name: a.name.clone(),
                step: dir.join(format!("{}.step", a.stem)),
                members,
                threads: crate::thread_note(design, Some(a.root)),
            });
        }
        Ok((parts, print_meshes, written_assemblies))
    })?;
    let (prints, print_warnings) =
        stage_print_sets(design, (lowered, print_sets), &print_meshes, &new_dir, dir)?;
    warnings.extend(print_warnings);
    let targets: Vec<PathBuf> = parts
        .iter()
        .flat_map(|p| [p.step.clone(), p.stl.clone()])
        .chain(
            parts
                .iter()
                .filter_map(|p| p.cut.as_ref())
                .flat_map(|(svg, dxf, _)| [svg.clone(), dxf.clone()]),
        )
        .chain(written_assemblies.iter().map(|a| a.step.clone()))
        .chain(prints.iter().map(|p| p.path.clone()))
        .collect();
    foreign_3mf(dir, print_sets)?;
    staging.commit(&targets)?;
    Ok(Written {
        parts,
        assemblies: written_assemblies,
        prints,
        warnings,
    })
}

/// Stage every part's STEP, then every part's STL (and a laser plate's SVG + DXF), into
/// `staging`; the written parts name their FINAL paths in `dir`. Also returns each printed
/// part's 3MF mesh ([`PlannedPart::printed`], index-aligned with `lowered`).
#[cfg(feature = "occt")]
fn stage_parts(
    backend: &mut impl datum_core::geom::GeometryBackend,
    (design, step_design, step_handles): StepSource<'_>,
    lowered: &[LoweredPart<'_>],
    staging: &Staging<'_>,
    dir: &Path,
    options: StlOptions,
    warnings: &mut Vec<datum_core::Diagnostic>,
) -> Result<(Vec<WrittenPart>, Vec<Option<crate::threemf::PrintMesh>>), StageError> {
    let new_dir = staging.new_dir.clone();
    let mut parts = Vec::with_capacity(lowered.len());
    // The 3MF mesh of each printed part (index-aligned with `lowered`).
    let mut print_meshes: Vec<Option<crate::threemf::PrintMesh>> =
        Vec::with_capacity(lowered.len());
    stage_files(
        backend,
        design,
        lowered,
        Some((step_design, step_handles)),
        Some(options),
        Folders {
            staged: &new_dir,
            dir,
        },
        // A laser-cut plate also gets its cut files.
        |backend, part, mesh| -> Result<_, StageError> {
            let Some(kerf) = part.laser_kerf_mm else {
                return Ok(None);
            };
            let profile = backend.laser_profile(mesh, kerf).map_err(|e| StageError {
                code: "E0512",
                why: format!("invalid laser plate `{}`", part.name),
                diags: vec![e
                    .with_code("E0512")
                    .into_diagnostic(design.shapes[part.shape.0].span)],
            })?;
            let svg = format!("{}.svg", part.stem);
            let dxf = format!("{}.dxf", part.stem);
            for (file, content) in [(&svg, profile.svg()), (&dxf, profile.dxf())] {
                std::fs::write(new_dir.join(file), content)
                    .map_err(|e| format!("could not stage `{file}`: {e}"))?;
            }
            Ok(Some((dir.join(svg), dir.join(dxf), profile.thickness_mm)))
        },
        |part, cut, reoriented, written| {
            let triangles = written.mesh.tris.len();
            let (step, stl) = part_paths(dir, &part.stem);
            if let Some(reason) = written.fallback {
                warnings.push(crate::stl_warning(
                    &stl,
                    reason,
                    design.shapes[part.shape.0].span,
                ));
            }
            // The 3MF mesh: the STL's own triangulation (the same deflection, the shape is
            // already meshed), welded.
            print_meshes.push(if part.printed {
                let t0 = std::time::Instant::now();
                let mesh = crate::threemf::PrintMesh::new(&written.mesh)
                    .map_err(GeometryError::new)
                    .map_err(|e| NotStaged::write("write the 3MF of", design, part, e, dir))?;
                export_profile(&format!("3MF mesh `{}`", part.name), t0);
                Some(mesh)
            } else {
                None
            });
            parts.push(WrittenPart {
                name: part.name.clone(),
                deliverable: part.deliverable.clone(),
                step,
                stl,
                triangles,
                cut,
                print_up: reoriented.then_some(part.print_up),
                count: part.count,
                member: part.member.clone(),
                threads: crate::thread_note(design, Some(part.shape)),
            });
            Ok(())
        },
    )?;
    Ok((parts, print_meshes))
}

/// The mechanism assemblies' global STEPs, PREPARED on worker threads while the parts are
/// staged (after the pre-write gate admitted the design): each worker takes the next
/// assembly in plan order and PLANS it — the design scoped to its deliverable, every member
/// lowered at its solved pose on a fresh backend
/// ([`datum_core::assembly_export::plan_named_assembly`]) — then WAITS for the verdict:
/// [`AssemblySteps::write`] lets every worker write its plan as `<stem>.step` into the
/// staging directory (on the same backend) and go on with the next assembly,
/// [`AssemblySteps::discard`] ends every worker without writing anything. At most
/// [`assembly_threads`] assemblies are held at once (each holds a whole lowered machine);
/// the files are those of planning and writing one after another.
#[cfg(feature = "occt")]
struct AssemblySteps<'scope> {
    assemblies: &'scope [PlannedAssembly],
    /// Shared with the workers: the next assembly to take, and the verdict.
    shared: std::sync::Arc<StepsShared>,
    workers: Vec<std::thread::ScopedJoinHandle<'scope, Vec<(usize, AssemblyStep)>>>,
    /// Plans and writes the assemblies on the calling thread (in `write`): no worker could be
    /// spawned.
    here: Box<dyn Fn() -> Vec<(usize, AssemblyStep)> + 'scope>,
}

/// What [`AssemblySteps`]' workers share.
#[cfg(feature = "occt")]
#[derive(Default)]
struct StepsShared {
    /// The position (in plan order) of the next assembly to take.
    next: std::sync::atomic::AtomicUsize,
    /// `None` until decided; `Some(true)`: write, `Some(false)`: discard.
    verdict: std::sync::Mutex<Option<bool>>,
    decided: std::sync::Condvar,
}

#[cfg(feature = "occt")]
impl StepsShared {
    /// Record the verdict and wake every waiting worker.
    fn decide(&self, write: bool) {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *verdict = Some(write);
        self.decided.notify_all();
    }

    /// Record `write` as the verdict unless one was recorded, and wake every waiting worker.
    fn decide_unless_decided(&self, write: bool) {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        verdict.get_or_insert(write);
        self.decided.notify_all();
    }

    /// Wait for the verdict: whether to write.
    fn wait(&self) -> bool {
        let mut verdict = self
            .verdict
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        loop {
            if let Some(write) = *verdict {
                return write;
            }
            verdict = self
                .decided
                .wait(verdict)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }
}

/// What writing one assembly STEP gave: the members it placed, or why it failed.
#[cfg(feature = "occt")]
type AssemblyStep = Result<usize, Vec<datum_core::Diagnostic>>;

/// How many of the mechanism `assemblies` [`AssemblySteps`] plans at once: as many as the
/// available memory and the cores allow ([`crate::memory::concurrent_jobs`], each assembly
/// assumed to hold [`crate::memory::job_bytes`] of its leaf members), at least one.
#[cfg(feature = "occt")]
fn assembly_threads(design: &Design, assemblies: &[PlannedAssembly]) -> usize {
    let needs: Vec<u64> = assemblies
        .iter()
        .map(|a| crate::memory::job_bytes(datum_core::assembly::leaf_members(design, a.root).len()))
        .collect();
    crate::memory::concurrent_jobs(
        &needs,
        &crate::memory::Memory::now(),
        crate::memory::cores(),
    )
}

#[cfg(feature = "occt")]
impl<'scope> AssemblySteps<'scope> {
    /// Start planning `assemblies` on up to `threads` workers (see the type docs); `dir`: the
    /// staging directory the STEPs are written into.
    fn prepare<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        (design, step_design): (&'env Design, &'env Design),
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
    ) -> Self {
        let threads = assembly_threads(design, assemblies);
        if assemblies.len() > 1 && std::env::var("DATUM_EXPORT_PROFILE").is_ok_and(|v| v == "1") {
            eprintln!(
                "[export-profile] assembly STEPs: {}, {threads} planned at once",
                assemblies.len()
            );
        }
        Self::prepare_with_step(scope, (design, step_design), assemblies, dir, threads)
    }

    /// [`AssemblySteps::prepare`] with `threads` workers (none when `assemblies` is empty).
    #[cfg(test)]
    fn prepare_with<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        design: &'env Design,
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
        threads: usize,
    ) -> Self {
        Self::prepare_with_step(scope, (design, design), assemblies, dir, threads)
    }

    /// [`AssemblySteps::prepare_with`] whose STEPs lower `step_design` (the ISO export view,
    /// LANGUAGE.md §11.4) at the poses solved on `design`.
    fn prepare_with_step<'env>(
        scope: &'scope std::thread::Scope<'scope, 'env>,
        (design, step_design): (&'env Design, &'env Design),
        assemblies: &'env [PlannedAssembly],
        dir: &'env Path,
        threads: usize,
    ) -> Self {
        let shared = std::sync::Arc::new(StepsShared::default());
        let work = {
            let shared = shared.clone();
            move || {
                let mut done = Vec::new();
                loop {
                    let at = shared
                        .next
                        .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(a) = assemblies.get(at) else {
                        return done;
                    };
                    let mut backend = datum_occt::OcctBackend::new();
                    let scoped = design.scoped_to(a.root);
                    let graph = build_graph_for(&scoped, a.root);
                    // The members of the STEP design at the poses solved on the printed one.
                    let step_scoped =
                        (!std::ptr::eq(design, step_design)).then(|| step_design.scoped_to(a.root));
                    let t0 = std::time::Instant::now();
                    let plan = datum_core::assembly_export::plan_named_assembly(
                        step_scoped.as_ref().unwrap_or(&scoped),
                        &graph,
                        &mut backend,
                    );
                    export_profile(&format!("assembly STEP plan `{}`", a.name), t0);
                    if !shared.wait() {
                        // Discarded: nothing is written.
                        return done;
                    }
                    let t0 = std::time::Instant::now();
                    let path = dir.join(format!("{}.step", a.stem));
                    let written = plan.and_then(|plan| {
                        datum_core::assembly_export::write_named_plan(
                            &plan,
                            &a.name,
                            &path,
                            &mut backend,
                        )?;
                        Ok(plan.members)
                    });
                    export_profile(&format!("assembly STEP `{}`", a.name), t0);
                    done.push((at, written));
                }
            }
        };
        let work = std::sync::Arc::new(work);
        let workers = (0..threads.min(assemblies.len()))
            .filter_map(|w| {
                let work = work.clone();
                std::thread::Builder::new()
                    .name(format!("datum-assembly-step-{w}"))
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, move || (*work)())
                    .ok()
            })
            .collect();
        AssemblySteps {
            assemblies,
            shared,
            workers,
            here: Box::new(move || (*work)()),
        }
    }

    /// Write every assembly's STEP (see the type docs) and return what each gave, in plan
    /// order. A panic while planning or writing is re-raised unchanged.
    fn write(mut self) -> Vec<AssemblyStep> {
        self.shared.decide(true);
        let mut done = if self.workers.is_empty() {
            (self.here)()
        } else {
            Vec::new()
        };
        for worker in std::mem::take(&mut self.workers) {
            match worker.join() {
                Ok(steps) => done.extend(steps),
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        // Every assembly was taken by exactly one worker.
        done.sort_by_key(|(at, _)| *at);
        debug_assert!(done.iter().map(|(at, _)| *at).eq(0..self.assemblies.len()));
        done.into_iter().map(|(_, step)| step).collect()
    }

    /// End every preparation without writing anything (an earlier file failed): each worker
    /// is told so and joined; what it planned is dropped. Returns how many STEPs were written
    /// (none: a worker writes only after [`AssemblySteps::write`]).
    fn discard(mut self) -> usize {
        self.shared.decide(false);
        std::mem::take(&mut self.workers)
            .into_iter()
            .map(|worker| worker.join().map_or(0, |steps| steps.len()))
            .sum()
    }
}

#[cfg(feature = "occt")]
impl Drop for AssemblySteps<'_> {
    /// Left without a verdict (this thread unwinds from a panic): discard, so no worker waits
    /// forever for it and the thread scope can join them.
    fn drop(&mut self) {
        self.shared.decide_unless_decided(false);
    }
}

/// Stage each deliverable's 3MF print file ([`PlannedPrintSet`]) from its printed parts'
/// meshes (`print_meshes`, index-aligned with `lowered`) into `new_dir`; the written print
/// sets name their FINAL paths in `dir`. Also returns a `W0516` warning for every print mesh
/// that is not one closed surface.
#[cfg(feature = "occt")]
fn stage_print_sets(
    design: &Design,
    (lowered, print_sets): (&[LoweredPart<'_>], &[PlannedPrintSet]),
    print_meshes: &[Option<crate::threemf::PrintMesh>],
    new_dir: &Path,
    dir: &Path,
) -> Result<(Vec<WrittenPrintSet>, Vec<datum_core::Diagnostic>), StageError> {
    let untouched = || format!("nothing was written to `{}`", dir.display());
    // Each deliverable's 3MF: its printed parts' meshes, one object per print file.
    let mut warnings = Vec::new();
    for (k, (part, _)) in lowered.iter().enumerate() {
        let Some(mesh) = &print_meshes[k] else {
            continue;
        };
        if mesh.defects() > 0 {
            warnings.push(
                datum_core::Diagnostic::warning(
                    format!(
                        "the 3MF mesh of part `{}` is not one closed surface: {} edge{} not \
                         shared by exactly two triangles, once each way — written as it is \
                         (the slicer may repair it); make the part one valid solid (`fuse` \
                         touching bodies instead of `union`)",
                        part.name,
                        mesh.defects(),
                        if mesh.defects() == 1 { " is" } else { "s are" }
                    ),
                    design
                        .shapes
                        .get(part.shape.0)
                        .map_or(datum_core::span::Span::new(0, 0), |s| s.span),
                )
                .with_code("W0516"),
            );
        }
    }
    let mut prints = Vec::with_capacity(print_sets.len());
    for set in print_sets {
        let objects: Vec<crate::threemf::PrintObject<'_>> = set
            .parts
            .iter()
            .filter_map(|&k| {
                let mesh = print_meshes.get(k)?.as_ref()?;
                let (part, _) = lowered.get(k)?;
                // Named like its files (`brett-2`): two print files can share a part name.
                Some(crate::threemf::PrintObject {
                    name: &part.stem,
                    mesh,
                    count: part.count,
                })
            })
            .collect();
        if objects.len() != set.parts.len() {
            return Err(format!(
                "internal: the 3MF of `{}` is missing a planned part's mesh — {}",
                set.name,
                untouched()
            )
            .into());
        }
        let t0 = std::time::Instant::now();
        let bytes = crate::threemf::package(&set.name, &objects).map_err(|why| {
            format!(
                "could not write the 3MF of `{}`: {why} — {}",
                set.name,
                untouched()
            )
        })?;
        let file = format!("{}.3mf", set.stem);
        std::fs::write(new_dir.join(&file), bytes)
            .map_err(|e| format!("could not stage `{file}`: {e} — {}", untouched()))?;
        export_profile(&format!("3MF `{}`", set.name), t0);
        prints.push(WrittenPrintSet {
            name: set.name.clone(),
            path: dir.join(file),
            objects: objects.len(),
            copies: objects.iter().map(|o| o.count).sum(),
        });
    }
    Ok((prints, warnings))
}

/// `Err` (the E0510 reason) when a print set's `<stem>.3mf` in `dir` is not one datum wrote
/// ([`crate::threemf::written_by_datum`]): a symbolic link, a file larger than any 3MF datum
/// writes, or a package that is not datum's. Absent is fine; a directory is left to the
/// commit's own preflight.
#[cfg(feature = "occt")]
fn foreign_3mf(dir: &Path, print_sets: &[PlannedPrintSet]) -> Result<(), String> {
    for set in print_sets {
        let path = dir.join(format!("{}.3mf", set.stem));
        let Ok(meta) = std::fs::symlink_metadata(&path) else {
            continue; // absent
        };
        if meta.is_dir() {
            continue;
        }
        let ours = meta.is_file()
            && meta.len() < u64::from(u32::MAX)
            && std::fs::read(&path)
                .map(|bytes| crate::threemf::written_by_datum(&bytes))
                .map_err(|e| format!("could not read `{}`: {e}", path.display()))?;
        if !ours {
            return Err(format!(
                "`{}` was not written by datum (a slicer project saved into it?) — move or \
                 rename it to export `{}`'s 3MF; nothing was written to `{}`",
                path.display(),
                set.name,
                dir.display()
            ));
        }
    }
    Ok(())
}

/// The folder `dir` of an export cannot be made.
pub(crate) fn no_folder(dir: &Path, why: &std::io::Error) -> ExportError {
    ExportError {
        diags: Vec::new(),
        message: cannot_make(dir, why),
        code: std::process::ExitCode::from(2),
    }
}

/// Write `files` (`(file name, contents)`) into the export directory `dir` with the same
/// discipline as the per-part export: `dir` created if missing (`E0508`, exit 2, if it cannot
/// be), every file staged, then all moved into place at once ([`Staging`]) — and every file
/// of `dir` that `stale` picks (by file name) and `files` does not contain REMOVED in the same
/// transaction (an earlier export's files this one no longer writes); a failure is `E0510`
/// (exit 1) — nothing from this export is kept, the previous files in `dir` are left as they
/// were and a `dir` this call created is removed again when left empty. Returns the written
/// paths, in order, and the removed ones. The caller runs the pre-write gate first.
pub(crate) fn write_files(
    (dir, inputs): (&Path, &crate::writes::Inputs),
    files: &[(String, &[u8])],
    stale: &dyn Fn(&str) -> bool,
) -> Result<(Vec<PathBuf>, Vec<PathBuf>), ExportError> {
    let staged = || -> Result<(Vec<PathBuf>, Vec<PathBuf>), String> {
        let staging = Staging::new(dir, inputs)?;
        for (name, contents) in files {
            let p = staging.new_dir.join(name);
            std::fs::write(&p, contents).map_err(|e| {
                format!(
                    "could not write `{name}`: {e} — nothing was written to `{}`",
                    dir.display()
                )
            })?;
        }
        let targets: Vec<PathBuf> = files.iter().map(|(n, _)| dir.join(n)).collect();
        let entries = std::fs::read_dir(dir)
            .map_err(|e| format!("could not list `{}`: {e}", dir.display()))?;
        let mut removed: Vec<PathBuf> = Vec::new();
        for entry in entries {
            let entry = entry.map_err(|e| format!("could not list `{}`: {e}", dir.display()))?;
            let name = entry.file_name();
            let Some(name) = name.to_str() else { continue };
            if !files.iter().any(|(n, _)| n == name) && stale(name) {
                removed.push(entry.path());
            }
        }
        removed.sort();
        staging.commit_removing(&targets, &removed)?;
        Ok((targets, removed))
    };
    in_export_dir(
        dir,
        |e| no_folder(dir, &e),
        || {
            staged().map_err(|why| ExportError {
                diags: Vec::new(),
                message: format!("[E0510] Error: {why}"),
                code: std::process::ExitCode::FAILURE,
            })
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    // The stem rules' own tests live with them (`datum_core::part_plan`).

    /// What an export would remove as its own, the design may import by now.
    #[test]
    fn a_stale_file_that_the_design_imports_is_not_removed() {
        let dir = tempfile::tempdir().unwrap();
        let design = dir.path().join("d.datum");
        std::fs::write(
            &design,
            "import_geometry was \"was.stl\";\nfn main() { emit box(1mm, 1mm, 1mm); }\n",
        )
        .unwrap();
        std::fs::write(dir.path().join("was.stl"), "the user's").unwrap();
        let new: [(String, &[u8]); 1] = [("new.txt".into(), b"new")];
        let stale = |name: &str| name == "was.stl";
        let compiled = datum_core::pipeline::compile_path(&design);
        let inputs = crate::writes::Inputs::of(&design, &compiled);
        let refused = write_files((dir.path(), &inputs), &new, &stale).unwrap_err();
        assert!(
            refused.message.starts_with("[E0510]"),
            "{}",
            refused.message
        );
        assert!(refused.message.contains("was.stl` is read by the design"));
        assert_eq!(
            std::fs::read(dir.path().join("was.stl")).unwrap(),
            b"the user's"
        );
        assert!(!dir.path().join("new.txt").exists());
    }

    fn plan_of(src: &str) -> PartPlan {
        let r = datum_core::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        plan_parts(r.design.as_ref().expect("ir"), &r.emits)
    }

    #[test]
    fn an_assembly_contributes_its_flattened_leaf_members() {
        let plan = plan_of(
            r#"
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(40.0mm, 6.0mm, axis);
            }
            fn inner() -> Part {
                let a = plate();
                let b = plate();
                return assembly(a, b);
            }
            fn outer() -> Part {
                let br = inner();
                let lid = plate();
                return assembly(br, lid);
            }
            fn main() { emit outer(); }
        "#,
        );
        let got: Vec<(&str, &str, &str)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.stem.as_str()))
            .collect();
        assert_eq!(
            got,
            [
                ("br/a", "outer", "br_a"),
                ("br/b", "outer", "br_b"),
                ("lid", "outer", "lid")
            ]
        );
        assert!(plan.purchased.is_empty());
    }

    #[test]
    fn single_parts_are_named_by_their_deliverable_and_purchased_ones_are_skipped() {
        let plan = plan_of(
            r#"
            fn main() {
                let axis: Axis = datum_z();
                let housing = cylinder(40.0mm, 20.0mm, axis);
                emit housing;
                emit cap_screw(M8, 40);
            }
        "#,
        );
        assert_eq!(plan.parts.len(), 1);
        assert_eq!(plan.parts[0].name, "housing");
        assert_eq!(plan.parts[0].stem, "housing");
        assert_eq!(plan.purchased.len(), 1);
    }

    #[test]
    fn unnamed_members_are_named_exactly_like_the_assembled_step() {
        // An unbound member's fallback is the assembled STEP's `part-<i>` (one shared
        // naming function), not an export-only variant.
        let src = r#"
            fn main() {
                let axis: Axis = datum_z();
                emit union(cylinder(10.0mm, 5.0mm, axis), cylinder(12.0mm, 5.0mm, axis));
            }
        "#;
        let plan = plan_of(src);
        let names: Vec<&str> = plan.parts.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["part-0", "part-1"]);
        let r = datum_core::pipeline::compile(src);
        let d = r.design.expect("ir");
        let step_names =
            datum_core::assembly::member_display_names(&d, &datum_core::assembly::build_graph(&d));
        assert_eq!(names, step_names);
    }

    #[test]
    fn a_custom_panel_nut_solid_is_a_part_and_a_shared_one_is_exported_once() {
        // `panel_mount(hole, part, nut)` with a custom nut SOLID: the nut is fabricated, so
        // it is a part (`<part> nut`, as in the assembled STEP); two mounts sharing ONE nut
        // shape export it once, counted twice. A norm `hex_nut(M8)` is purchased and is not
        // a part.
        let plan = plan_of(
            r#"
            struct Panel { d: Length, t: Length }
            fn stud() -> Solid {
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
                return s;
            }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                let nut = cylinder(14.0mm, 5.0mm, z);
                panel_mount(plate.hole, left.flange, nut);
                panel_mount(plate.hole2, right.flange, nut);
                return assembly(plate, left, right);
            }
            fn main() { emit rig(); }
        "#,
        );
        let names: Vec<&str> = plan.parts.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["plate", "left", "right", "left nut"]);
        let stems: Vec<&str> = plan.parts.iter().map(|p| p.stem.as_str()).collect();
        assert_eq!(stems, ["plate", "left", "right", "left_nut"]);
        let shapes: BTreeSet<ShapeId> = plan.parts.iter().map(|p| p.shape).collect();
        assert_eq!(shapes.len(), plan.parts.len(), "no shape exported twice");
        // One file, but the assembled STEP places that nut under BOTH mounts: two to print.
        let counts: Vec<usize> = plan.parts.iter().map(|p| p.count).collect();
        assert_eq!(counts, [1, 1, 1, 2], "{plan:#?}");
    }

    // Value: protects=a custom nut SOLID shared by two `panel_mount`s of a mechanism is counted
    // once per mount — the assembled STEP places it under each — digested or not, while a
    // second pose of the machine still adds nothing; fails_when=the planner skips a shape it
    // already holds before counting it (`left nut` × 1 for two physical nuts); why_new=the
    // mechanism nut test gave every mount its own nut shape; seam=none; no_claim=the files
    // written (cli_export covers writing).
    #[test]
    fn a_mechanism_counts_a_nut_shared_by_two_mounts_twice() {
        let src = |nut: &str| {
            format!(
                r#"
            struct Panel {{ d: Length, t: Length }}
            struct S {{ d: Length }}
            fn stud() -> Solid {{
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel {{ d: 8.4mm, t: 2.0mm }}, cylinder(14.0mm, 1.5mm, z));
                return s;
            }}
            fn rig() -> Part {{
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel {{ d: 8.4mm, t: 2.0mm }}, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel {{ d: 8.4mm, t: 2.0mm }}, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                let nut = {nut};
                panel_mount(plate.hole, left.flange, nut);
                panel_mount(plate.hole2, right.flange, nut);
                let table = box(100.0mm, 100.0mm, 5.0mm);
                rest(provide(table.top, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, z)));
                return assembly(table, plate, left, right);
            }}
            fn main() {{
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }}
        "#
            )
        };
        // A digested nut, then one without a digest (`cut_opt`): each its own print file.
        let digested = plan_of(&src("cylinder(14.0mm, 5.0mm, z)"));
        let got: Vec<(&str, &str, usize)> = digested
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "a", 1),
                ("plate", "a", 1),
                ("left", "a", 2),
                ("left nut", "a", 2)
            ],
            "{digested:#?}"
        );
        let undigested = plan_of(&src(
            "cut_opt(cylinder(14.0mm, 5.0mm, z), cylinder(8.0mm, 5.0mm, z))",
        ));
        let got: Vec<(&str, &str, usize)> = undigested
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "a", 1),
                ("plate", "a", 1),
                ("left", "a", 2),
                ("left nut", "a", 2),
                ("left nut", "b", 2)
            ],
            "{undigested:#?}"
        );
    }

    // Value: protects=a standalone `reference(…)` deliverable of a mechanism design is not a
    // print file, like a reference member of its assembly; fails_when=the single-part branch
    // plans the emitted root before asking `is_reference` (the fixture gets a STEP and a
    // printable STL); why_new=only reference MEMBERS were tested; seam=none; no_claim=a
    // reference emitted by a design that is no mechanism (no reference filter there).
    #[test]
    fn a_mechanism_never_prints_a_standalone_reference_deliverable() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{
                process fdm;
                let fixture = reference(box(50.0mm, 50.0mm, 10.0mm));
                emit rig();
                emit fixture;
            }}",
            machine("rig", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1")
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.deliverable.as_str()))
            .collect();
        assert_eq!(
            got,
            [("table", "rig"), ("plate", "rig"), ("p1", "rig")],
            "{plan:#?}"
        );
    }

    // Value: protects=a mechanism assembly's identical custom panel nuts are ONE counted print
    // file and a second pose of the machine adds none, exactly like its parts;
    // fails_when=mechanism nuts are deduplicated by ShapeId only (`left nut`, `right nut`, then
    // the second pose's again as `left_nut-2` …, each × 1); why_new=no test planned nuts of a
    // mechanism assembly; seam=none; no_claim=the files written (cli_export covers writing).
    #[test]
    fn a_mechanism_groups_its_identical_panel_nuts_like_its_parts() {
        let plan = plan_of(
            r#"
            struct Panel { d: Length, t: Length }
            struct S { d: Length }
            fn stud() -> Solid {
                let z: Axis = datum_z();
                let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
                provide(s.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
                return s;
            }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let one = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
                let plate = cut(one, move(cylinder(8.4mm, 4.0mm, z), 60.0mm, 20.0mm, -1.0mm));
                provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
                provide(plate.hole2, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 60.0mm, 20.0mm, 2.0mm));
                let left = stud();
                let right = stud();
                panel_mount(plate.hole, left.flange, cylinder(14.0mm, 5.0mm, z));
                panel_mount(plate.hole2, right.flange, cylinder(14.0mm, 5.0mm, z));
                let table = box(100.0mm, 100.0mm, 5.0mm);
                rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                return assembly(table, plate, left, right);
            }
            fn main() {
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }
        "#,
        );
        let got: Vec<(&str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.stem.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "table", 1),
                ("plate", "plate", 1),
                ("left", "left", 2),
                ("left nut", "left_nut", 2)
            ],
            "{plan:#?}"
        );
        assert!(plan.parts.iter().all(|p| p.deliverable == "a"), "{plan:#?}");
    }

    // Value: protects=two mechanism parts of identical modeling geometry but different resolved
    // `print_up` are two print files, each in its own orientation and counted apart (also
    // across a second pose of the machine); fails_when=the grouping key is the geometry digest
    // alone (one `left` × 2 in `left`'s orientation, the flipped `right` lost); why_new=no test
    // planned identical mechanism parts printed differently; seam=none; no_claim=the STL bytes
    // written (cli_export covers the print rotation).
    #[test]
    fn a_mechanism_groups_identical_parts_only_when_they_print_the_same_way() {
        let plan = plan_of(
            r#"
            struct S { d: Length }
            fn rig() -> Part {
                let z: Axis = datum_z();
                let table = box(100.0mm, 100.0mm, 5.0mm);
                let left = box(20.0mm, 10.0mm, 4.0mm);
                let mid = box(20.0mm, 10.0mm, 4.0mm);
                let right = box(20.0mm, 10.0mm, 4.0mm);
                right.print_up = (0, 0, -1);
                rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(left.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                rest(provide(table.top2, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 40.0mm, 30.0mm, 5.0mm)), provide(mid.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                rest(provide(table.top3, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 70.0mm, 30.0mm, 5.0mm)), provide(right.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
                return assembly(table, left, mid, right);
            }
            fn main() {
                process fdm;
                let a = rig();
                let b = rig();
                emit a;
                emit b;
            }
        "#,
        );
        let got: Vec<(&str, &str, usize, [f64; 3])> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.stem.as_str(), p.count, p.print_up))
            .collect();
        assert_eq!(
            got,
            [
                ("table", "table", 1, [0.0, 0.0, 1.0]),
                ("left", "left", 2, [0.0, 0.0, 1.0]),
                ("right", "right", 1, [0.0, 0.0, -1.0])
            ],
            "{plan:#?}"
        );
        assert!(plan.parts.iter().all(|p| p.deliverable == "a"), "{plan:#?}");
    }

    /// A mechanism `NAME()`: a table, a `rest`ed plate and the boxes `PARTS` (statements
    /// binding `p1`, `p2`, …) — every box the same 20 × 10 × 4.
    fn machine(name: &str, parts: &str, members: &str) -> String {
        format!(
            "fn {name}() -> Part {{
                let z: Axis = datum_z();
                let table = box(100.0mm, 100.0mm, 5.0mm);
                let plate = box(30.0mm, 30.0mm, 3.0mm);
                rest(provide(table.top, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, z)));
                {parts}
                return assembly(table, plate, {members});
            }}"
        )
    }

    // Value: protects=identical mechanism geometry made of another MATERIAL (or process) is
    // another print file, counted apart; fails_when=the grouping key ignores the resolved
    // manufacturing beyond `print_up` (one `p1` × 2 in PLA, the PETG copy lost);
    // why_new=the print_up test does not cover material / process; seam=none; no_claim=FDM
    // setting overrides (the whole resolved manufacturing is the key).
    #[test]
    fn a_mechanism_groups_identical_parts_only_when_made_of_the_same_material() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{ process fdm; emit rig(); }}",
            machine(
                "rig",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 p1.material = pla;
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 p2.material = pla;
                 let p3 = box(20.0mm, 10.0mm, 4.0mm);
                 p3.material = petg;",
                "p1, p2, p3"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, usize)> = plan
            .parts
            .iter()
            .map(|p| (p.name.as_str(), p.count))
            .collect();
        assert_eq!(
            got,
            [("table", 1), ("plate", 1), ("p1", 2), ("p3", 1)],
            "{plan:#?}"
        );
    }

    #[test]
    fn identical_plates_share_a_cut_file_only_with_the_same_resolved_kerf() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{ process laser_cut {{ kerf: 0.18mm }}; emit rig(); }}",
            machine(
                "rig",
                "let first = box(20mm, 10mm, 4mm);
                 let same = box(20mm, 10mm, 4mm);
                 same.process = laser_cut { kerf: 0.18mm };
                 let other = box(20mm, 10mm, 4mm);
                 other.process = laser_cut { kerf: 0.25mm };",
                "first, same, other"
            )
        );
        let plan = plan_of(&src);
        let plates: Vec<_> = plan
            .parts
            .iter()
            .filter(|p| p.name == "first" || p.name == "other")
            .map(|p| (p.name.as_str(), p.count, p.laser_kerf_mm))
            .collect();
        assert_eq!(plates, [("first", 2, Some(0.18)), ("other", 1, Some(0.25))]);
    }

    // Value: protects=a SECOND, DIFFERENT machine emitted from the same file is counted (its
    // parts shared with the first are its own files), while the same machine in another pose
    // adds nothing; fails_when=a later emit skips every part whose digest an earlier emit
    // planned (machine `b`'s boxes vanish from the export); why_new=every multi-emit test was
    // one machine in two poses; seam=none; no_claim=merging the counts of two machines into
    // one file.
    #[test]
    fn a_second_different_machine_is_counted_and_a_second_pose_is_not() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = a();
                let z = b();
                emit x;
                emit y;
                emit z;
            }}",
            machine("a", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1"),
            machine(
                "b",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 let p3 = box(20.0mm, 10.0mm, 4.0mm);",
                "p1, p2, p3"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| {
                (
                    p.name.as_str(),
                    p.deliverable.as_str(),
                    p.stem.as_str(),
                    p.count,
                )
            })
            .collect();
        assert_eq!(
            got,
            [
                ("table", "x", "table", 1),
                ("plate", "x", "plate", 1),
                ("p1", "x", "p1", 1),
                ("table", "z", "table-2", 1),
                ("plate", "z", "plate-2", 1),
                ("p1", "z", "p1-2", 3)
            ],
            "{plan:#?}"
        );
    }

    // Value: protects=a second pose of the same machine holding a print WITHOUT a digest
    // (`cut_opt`) adds only that print again, not the whole machine; fails_when=a machine is
    // the same pose only when every print has a digest (table, plate and the boxes doubled
    // as `-2` files, each with its own count); why_new=every pose test had digested prints
    // only; seam=none; no_claim=counting the undigested print once (it cannot be proven the
    // same part).
    #[test]
    fn a_second_pose_with_an_undigested_print_doubles_only_that_print() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = a();
                emit x;
                emit y;
            }}",
            machine(
                "a",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 10.0mm, 4.0mm);
                 let q = cut_opt(box(20.0mm, 10.0mm, 4.0mm), move(cylinder(1mm, 10.0mm, z), 5.0mm, 5.0mm, -1.0mm));",
                "p1, p2, q"
            )
        );
        let plan = plan_of(&src);
        let got: Vec<(&str, &str, &str, usize)> = plan
            .parts
            .iter()
            .map(|p| {
                (
                    p.name.as_str(),
                    p.deliverable.as_str(),
                    p.stem.as_str(),
                    p.count,
                )
            })
            .collect();
        assert_eq!(
            got,
            [
                ("table", "x", "table", 1),
                ("plate", "x", "plate", 1),
                ("p1", "x", "p1", 2),
                ("q", "x", "q", 1),
                ("q", "y", "q-2", 1)
            ],
            "{plan:#?}"
        );
    }

    // Value: protects=the assemblies' global STEPs PLANNED on worker threads (each assembly on
    // a fresh backend, a worker taking the next assembly once it wrote its last) and WRITTEN
    // once the parts are staged are byte for byte the STEPs `write_named_assembly` writes on a
    // fresh backend, in plan order, for every worker count (none: planned and written on the
    // calling thread), and a DISCARDED preparation — or one left without a verdict by a panic
    // — writes nothing although every worker knows its path; fails_when=a worker writes before
    // the verdict, a panic leaves the workers waiting (the scope hangs), an assembly is taken
    // twice or not at all, the results come back out of order, or the plan and the write do
    // not share one backend; why_new=`AssemblySteps`; seam=the export's staging;
    // no_claim=the gate's own verdicts.
    #[cfg(feature = "occt")]
    #[test]
    fn prepared_assembly_steps_equal_direct_writes_and_a_discarded_one_writes_nothing() {
        let src = format!(
            "struct S {{ d: Length }}
            {}
            {}
            fn main() {{
                process fdm;
                let x = a();
                let y = b();
                emit x;
                emit y;
            }}",
            machine("a", "let p1 = box(20.0mm, 10.0mm, 4.0mm);", "p1"),
            machine(
                "b",
                "let p1 = box(20.0mm, 10.0mm, 4.0mm);
                 let p2 = box(20.0mm, 12.0mm, 4.0mm);",
                "p1, p2"
            )
        );
        let r = datum_core::pipeline::compile(&src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.as_ref().expect("ir");
        let plan = plan_parts(design, &r.emits);
        assert_eq!(plan.assemblies.len(), 2, "{plan:#?}");

        for threads in [1, 2] {
            let discarded = tempfile::tempdir().expect("tempdir");
            let wrote = std::thread::scope(|scope| {
                AssemblySteps::prepare_with(
                    scope,
                    design,
                    &plan.assemblies,
                    discarded.path(),
                    threads,
                )
                .discard()
            });
            assert_eq!(wrote, 0, "threads: {threads}");
            assert_eq!(
                std::fs::read_dir(discarded.path())
                    .expect("read dir")
                    .count(),
                0,
                "threads: {threads}"
            );
        }

        // Left without a verdict (a panic while the parts are staged): discarded, so the
        // scope's join does not wait forever and nothing is written.
        let unwound = tempfile::tempdir().expect("tempdir");
        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            std::thread::scope(|scope| {
                let _steps =
                    AssemblySteps::prepare_with(scope, design, &plan.assemblies, unwound.path(), 2);
                std::panic::resume_unwind(Box::new("staging failed"));
            })
        }));
        assert!(caught.is_err());
        assert_eq!(
            std::fs::read_dir(unwound.path()).expect("read dir").count(),
            0
        );

        let direct = tempfile::tempdir().expect("tempdir");
        let members: Vec<usize> = plan
            .assemblies
            .iter()
            .map(|a| {
                let scoped = design.scoped_to(a.root);
                let graph = build_graph_for(&scoped, a.root);
                datum_core::assembly_export::write_named_assembly(
                    &scoped,
                    &graph,
                    &a.name,
                    &direct.path().join(format!("{}.step", a.stem)),
                    &mut datum_occt::OcctBackend::new(),
                )
                .expect("a direct write")
            })
            .collect();
        for threads in [0, 1, 2, 3] {
            let prepared = tempfile::tempdir().expect("tempdir");
            let written = std::thread::scope(|scope| {
                AssemblySteps::prepare_with(
                    scope,
                    design,
                    &plan.assemblies,
                    prepared.path(),
                    threads,
                )
                .write()
            });
            assert_eq!(written.len(), 2, "threads: {threads}");
            for ((a, written), members) in plan.assemblies.iter().zip(written).zip(&members) {
                assert_eq!(
                    written.expect("a prepared write"),
                    *members,
                    "{} with {threads} threads",
                    a.name
                );
                let read = |dir: &Path| {
                    std::fs::read(dir.join(format!("{}.step", a.stem))).expect("the STEP")
                };
                assert!(
                    read(prepared.path()) == read(direct.path()),
                    "{} with {threads} threads differs from its direct write",
                    a.name
                );
            }
        }
    }
}
