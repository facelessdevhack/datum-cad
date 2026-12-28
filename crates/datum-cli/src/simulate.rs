//! `datum simulate <PATH> [-o DIR]` — run every FEM load case of the design (wave W4b,
//! task T8; decision D5: FEM runs only here and with `--fem`).
//!
//! Output, in order:
//!
//! 1. **The table** (stdout): one row per load case in source order — part, case,
//!    material, max von Mises stress, max interlayer stress (+ the governing layer
//!    mode), the governing safety factor (+ its check), max deflection, the mesh (base
//!    / refined size h, refined tetrahedra), and the status (`settled`, the
//!    mesh-limited upper-bound flags, `rim` when the governing stress is at a fixture
//!    edge, or `INDETERMINATE` / `INVALID` with the code). Every number is a fixed
//!    4-significant-digit rendering of a deterministic value, so the table is
//!    BYTE-IDENTICAL run to run (and between a computed and a cached run).
//! 2. **Notes** per measured case: where the safety factor governs (check, stresses,
//!    location, zone), where the deflection peaks, the print model, and the fixture-edge
//!    flag spelled out (`governed at fixture edge (idealized clamp)`).
//! 3. **Diagnostics** (stderr, with carets): a defective case is its `E08xx` at the
//!    region / load case to fix; an unmeasurable one its `W08xx` with the reason + fix.
//! 4. **The FEM obligations** (`safety_factor` / `max_deflection`), discharged against
//!    the runs above (`PASS:` / `FAIL:` / `INDETERMINATE:` lines, like `verify`).
//! 5. **VTU files** (`-o DIR`): one `<part>-<case>.vtu` per measured case.
//! 6. **Timings** — the ONLY non-deterministic section, printed last under its own
//!    header: wall clock per case, the stage split per mesh level, and whether the
//!    analysis came from the result cache (D12: measured and reported, never enforced).
//!
//! Exit: `1` if the program is rejected, a load case is defective or a FEM obligation
//! FAILS; else `3` if a case or a FEM obligation could not be measured; else `0`.
//! `-o` naming an existing non-directory is `E0811` (exit `2`, before anything runs); a
//! VTU that could not be written is `E0811` too (exit `1`, the analysis still stands).

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use datum_core::diag::SourceMap;
use datum_core::discharge::{
    discharge_fem, fem_edge_peak_warning, fem_gaps_missed_text, fem_indeterminate_code,
    fem_indeterminate_detail, fem_indeterminate_span, fem_invalid_code, fem_invalid_span,
    fem_null_response, fem_unloaded_warning, Status,
};
use datum_core::fem_run::{run_fem_cases, FemCaseRun, FemRunOptions, FemRunOutcome};
use datum_core::geom::{FemBound, FemOutcome, FemReport, FemZone, FEM_ELEMENTS_ENV};
use datum_core::ir::Design;
use datum_core::Diagnostic;

use crate::EXIT_INDETERMINATE;

/// `x` with 4 significant digits, trailing zeros dropped (deterministic, locale-free).
fn sig(x: f64) -> String {
    if !x.is_finite() {
        return if x > 0.0 { "inf".into() } else { "nan".into() };
    }
    if x == 0.0 {
        return "0".into();
    }
    let digits = 4 - 1 - x.abs().log10().floor() as i32;
    let s = if digits > 0 {
        format!("{:.*}", digits as usize, x)
    } else {
        let f = 10f64.powi(-digits);
        format!("{}", (x / f).round() * f)
    };
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    }
}

fn point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3}) mm", p[0], p[1], p[2])
}

fn zone(z: FemZone) -> &'static str {
    match z {
        FemZone::Shell => "shell",
        FemZone::Infill => "infill",
    }
}

/// The status column of a measured case.
fn measured_status(r: &FemReport) -> String {
    let mut parts = Vec::new();
    match r.bound {
        FemBound::Settled => parts.push("settled".to_string()),
        FemBound::MeshLimitedUpperBound {
            von_mises,
            interlayer,
            deflection,
        } => {
            let which: Vec<&str> = [
                (von_mises, "von Mises"),
                (interlayer, "interlayer"),
                (deflection, "deflection"),
            ]
            .iter()
            .filter(|(f, _)| *f)
            .map(|(_, n)| *n)
            .collect();
            parts.push(format!("upper bound ({})", which.join(", ")));
        }
    }
    if let Some(g) = r.governing_edge {
        parts.push(if g.hot_spot { "hot spot" } else { "edge" }.to_string());
    }
    if !r.edge_peaks.is_empty() {
        parts.push(format!("{} edge peak(s) W0816", r.edge_peaks.len()));
    }
    parts.join(", ")
}

/// One table row (cells) for a run.
fn row(run: &FemCaseRun) -> Vec<String> {
    let dash = || "-".to_string();
    let mut cells = vec![run.part.clone(), run.case.clone(), run.material.clone()];
    match &run.outcome {
        FemRunOutcome::Outcome(FemOutcome::Measured(r)) => {
            cells.push(format!("{} MPa", sig(r.max_von_mises.value)));
            cells.push(format!(
                "{} MPa {}",
                sig(r.max_interlayer.value),
                r.max_interlayer.mode.label()
            ));
            cells.push(format!(
                "{} {}",
                sig(r.safety_factor.value),
                r.safety_factor.mode.label()
            ));
            cells.push(format!("{} mm", sig(r.max_deflection.value)));
            cells.push(format!(
                "h {}/{} mm, {} tets{}",
                sig(r.run.coarse.mesh_size),
                sig(r.run.refined.mesh_size),
                r.run.refined.elements,
                if r.run.auto_mesh_size { " (auto)" } else { "" }
            ));
            cells.push(match fem_null_response(r) {
                // A numerically zero response under a nonzero load is no measurement.
                Some(_) => "INDETERMINATE (W0804)".to_string(),
                None => measured_status(r),
            });
        }
        other => {
            for _ in 0..5 {
                cells.push(dash());
            }
            cells.push(match other {
                FemRunOutcome::Outcome(FemOutcome::Invalid(e)) => {
                    format!("INVALID ({})", fem_invalid_code(e))
                }
                FemRunOutcome::Outcome(FemOutcome::Indeterminate(i)) => {
                    format!("INDETERMINATE ({})", fem_indeterminate_code(i))
                }
                _ => "INDETERMINATE (W0804)".to_string(),
            });
        }
    }
    cells
}

/// The table: a header, a rule, one row per run, columns padded to their widest cell
/// (by `char` count, so `σ`-free ASCII stays aligned; deterministic).
fn table(runs: &[FemCaseRun]) -> String {
    let header: Vec<String> = [
        "part",
        "case",
        "material",
        "max von Mises",
        "max interlayer",
        "safety factor",
        "max deflection",
        "mesh",
        "status",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    let rows: Vec<Vec<String>> = runs.iter().map(row).collect();
    let mut widths: Vec<usize> = header.iter().map(|h| h.chars().count()).collect();
    for r in &rows {
        for (w, c) in widths.iter_mut().zip(r) {
            *w = (*w).max(c.chars().count());
        }
    }
    let line = |cells: &[String]| {
        let padded: Vec<String> = cells
            .iter()
            .zip(&widths)
            .map(|(c, w)| format!("{c}{}", " ".repeat(w - c.chars().count())))
            .collect();
        padded.join(" | ").trim_end().to_string()
    };
    let mut out = String::new();
    out.push_str(&line(&header));
    out.push('\n');
    let rule: Vec<String> = widths.iter().map(|w| "-".repeat(*w)).collect();
    out.push_str(&rule.join("-+-"));
    out.push('\n');
    for r in &rows {
        out.push_str(&line(r));
        out.push('\n');
    }
    out
}

/// The deterministic notes of a measured run.
fn notes(run: &FemCaseRun, r: &FemReport) -> Vec<String> {
    let who = format!("{} / {}", run.part, run.case);
    let sf = &r.safety_factor;
    let mut v = vec![format!(
        "{who}: safety factor {} = {} MPa / {} MPa ({} check) at {}, {} zone{}",
        sig(sf.value),
        sig(sf.strength),
        sig(sf.stress),
        sf.mode.label(),
        point(&sf.location),
        zone(sf.zone),
        r.governing_edge.map_or(
            String::new(),
            datum_core::discharge::fem_governing_edge_text
        )
    )];
    // The singular edge peaks the safety factor does not count (W0816), each with its
    // location and the safety factor it would imply.
    for p in &r.edge_peaks {
        v.push(format!(
            "{who}: singular edge peak (W0816, not counted): {}",
            datum_core::discharge::fem_edge_peak_text(p)
        ));
    }
    v.push(format!(
        "{who}: max deflection {} mm at {}; max von Mises {} MPa at {}",
        sig(r.max_deflection.value),
        point(&r.max_deflection.location),
        sig(r.max_von_mises.value),
        point(&r.max_von_mises.location)
    ));
    v.push(format!(
        "{who}: max interlayer {} MPa (normal {} MPa, shear {} MPa, {}) at {}",
        sig(r.max_interlayer.value),
        sig(r.max_interlayer.normal),
        sig(r.max_interlayer.shear),
        r.max_interlayer.mode.label(),
        point(&r.max_interlayer.location)
    ));
    v.push(format!(
        "{who}: {}; mesh h {} mm ({} tets) → {} mm ({} tets){}; gmsh {}, solver {}",
        match &r.assembly {
            Some(a) => format!(
                "{} members, each its own material and print model",
                a.members.len()
            ),
            None => format!("{} {}", run.material, run.print),
        },
        sig(r.run.coarse.mesh_size),
        r.run.coarse.elements,
        sig(r.run.refined.mesh_size),
        r.run.refined.elements,
        r.run.finer_mesh_size.map_or(String::new(), |h| format!(
            ", h {} mm where that was too coarse",
            sig(h)
        )),
        r.run.gmsh_version,
        r.run.solver_version
    ));
    // How each region resolved on the refined mesh: the selected facets' area against
    // the exact overlap of the region with the part's surface.
    for f in &r.run.fixtures {
        v.push(format!(
            "{who}: fixture `{}` selects {} mm² of an exact {} mm² ({} facets, {} clamped nodes)",
            f.name,
            sig(f.area),
            sig(f.exact_area),
            f.facets,
            f.nodes
        ));
    }
    for f in &r.run.forces {
        v.push(format!(
            "{who}: force `{}` selects {} mm² of an exact {} mm² ({} facets), applies ({}, {}, {}) N",
            f.name,
            sig(f.area),
            sig(f.exact_area),
            f.facets,
            newtons(f.applied[0]),
            newtons(f.applied[1]),
            newtons(f.applied[2])
        ));
    }
    if r.bound.is_upper_bound() {
        v.push(format!(
            "{who}: {} — a value shrank under mesh refinement; the larger (base-mesh) value \
             is reported, a safe-side upper bound",
            measured_status(r)
        ));
    }
    if let Some(a) = &r.assembly {
        v.extend(assembly_notes(&who, a));
    }
    v
}

/// The per-member / per-joint / per-fastener lines of an assembly case.
fn assembly_notes(who: &str, a: &datum_core::geom::FemAssemblyReport) -> Vec<String> {
    let mut v = Vec::new();
    let name = |i: usize| a.members.get(i).map_or("?", |m| m.name.as_str());
    let unloaded = a.unloaded();
    for (i, m) in a.members.iter().enumerate() {
        if unloaded.contains(&m.name.as_str()) {
            v.push(format!(
                "{who}: member `{}`: the load does not reach it (W0817), no stress to measure",
                m.name
            ));
            continue;
        }
        v.push(format!(
            "{who}: member `{}`: safety factor {} {}{}, max von Mises {} MPa, max deflection {} mm{}",
            m.name,
            sig(m.safety_factor.value),
            m.safety_factor.mode.label(),
            if i == a.governing { " (governs)" } else { "" },
            sig(m.max_von_mises.value),
            sig(m.max_deflection.value),
            m.governing_edge
                .map_or(String::new(), datum_core::discharge::fem_governing_edge_text)
        ));
    }
    for j in &a.joints {
        if j.tied {
            v.push(format!(
                "{who}: joint `{}`–`{}`: tied, {} mm² of an exact {} mm² ({} mm² touching)",
                name(j.a),
                name(j.b),
                sig(j.area),
                sig(j.exact_area),
                sig(j.closed_area)
            ));
        } else {
            v.push(format!(
                "{who}: joint `{}`–`{}`: contact, {} mm² of an exact {} mm² ({} mm² touching), gap {}, \
                 slip {} mm, pressure {} MPa",
                name(j.a),
                name(j.b),
                sig(j.area),
                sig(j.exact_area),
                sig(j.closed_area),
                j.max_gap.as_ref().map_or_else(
                    || {
                        let why = if a.gaps_missed.contains(&(j.a, j.b)) {
                            "on both mesh levels"
                        } else {
                            "(nothing touches in the design)"
                        };
                        format!("not measured {why}")
                    },
                    |g| format!("{} mm at {}", sig(g.value), point(&g.location))
                ),
                sig(j.max_slip),
                sig(j.max_pressure)
            ));
        }
    }
    v.push(match &a.joint_gap {
        Some(g) => format!(
            "{who}: joint gap {} mm at {} (the largest opening of faces that touch in the \
             design)",
            sig(g.value),
            point(&g.location)
        ),
        None => format!(
            "{who}: joint gap not measured (W0808): no contact joint has faces that touch in \
             the design on both mesh levels"
        ),
    });
    if !a.gaps_missed.is_empty() {
        v.push(format!("{who}: {} (W0808)", fem_gaps_missed_text(a)));
    }
    for f in &a.fasteners {
        let n = |x: Option<f64>| x.map_or("-".to_string(), |x| format!("{} N", sig(x)));
        v.push(format!(
            "{who}: fastener `{}`: preload {} (target {} N), under load {}{}",
            f.name,
            n(f.preload),
            sig(f.preload_target),
            n(f.force),
            f.note.as_ref().map_or(String::new(), |s| format!(" — {s}"))
        ));
    }
    v
}

/// A force component, N: rounding noise below a micronewton reads `0`.
fn newtons(x: f64) -> String {
    if x.abs() < 1e-6 {
        "0".to_string()
    } else {
        sig(x)
    }
}

/// The FEM run options from the environment: `DATUM_FEM_TIMEOUT` (seconds, > 0) raises or
/// lowers the wall-clock limit of each mesh or solve (default 600 s) — an assembly's
/// contact solve on a big part can need more. [`FEM_ELEMENTS_ENV`] (> 0) is the most tetrahedra of
/// a mesh, also of one that datum makes finer by itself. An unparsable value keeps the default.
pub fn fem_run_options() -> FemRunOptions {
    let mut opts = FemRunOptions::default();
    if let Some(t) = fem_timeout(std::env::var("DATUM_FEM_TIMEOUT").ok().as_deref()) {
        opts.limits.timeout = t;
    }
    if let Some(n) = fem_elements(std::env::var(FEM_ELEMENTS_ENV).ok().as_deref()) {
        opts.limits.element_cap = n;
        opts.limits.spend_cap = true;
    }
    opts
}

fn fem_elements(v: Option<&str>) -> Option<u64> {
    v?.trim().parse().ok().filter(|&n| n > 0)
}

/// A `DATUM_FEM_TIMEOUT` value as a duration: `None` (the default stays) for no value, one that
/// is no number, not finite or not positive — and one no `Duration` holds (`1e20` s would panic
/// `Duration::from_secs_f64`).
fn fem_timeout(v: Option<&str>) -> Option<std::time::Duration> {
    v.and_then(|v| v.trim().parse::<f64>().ok())
        .filter(|s| s.is_finite() && *s > 0.0)
        .and_then(|s| std::time::Duration::try_from_secs_f64(s).ok())
}

/// Metadata for measured and mesh-nonconverged cases.
fn completed_analysis(o: &FemRunOutcome) -> Option<&datum_core::geom::FemRun> {
    match o {
        FemRunOutcome::Outcome(FemOutcome::Measured(r)) => Some(&r.run),
        FemRunOutcome::Outcome(FemOutcome::Indeterminate(i)) => match i.as_ref() {
            datum_core::geom::FemIndeterminate::NonConverged { run, .. }
            | datum_core::geom::FemIndeterminate::TooCoarse { run, .. } => Some(run),
            _ => None,
        },
        _ => None,
    }
}

/// The timing lines (non-deterministic).
fn timings(runs: &[FemCaseRun]) -> Vec<String> {
    runs.iter()
        .map(|run| {
            let total = run.elapsed.as_secs_f64();
            let detail = match completed_analysis(&run.outcome) {
                Some(r) => {
                    let lv = |name: &str, l: &datum_core::geom::FemLevel| {
                        format!(
                            "{name}: mesh {:.2} s, setup {:.2} s, solve {:.2} s, post {:.2} s",
                            l.timings.mesh.as_secs_f64(),
                            l.timings.setup.as_secs_f64(),
                            l.timings.solve.as_secs_f64(),
                            l.timings.post.as_secs_f64()
                        )
                    };
                    format!(
                        "; analysis {:.2} s{} ({}; {}; {})",
                        r.elapsed.as_secs_f64(),
                        if r.from_cache {
                            " when first computed, this run from the result cache"
                        } else {
                            ", computed"
                        },
                        lv("base", &r.coarse),
                        lv("refined", &r.refined),
                        r.solver_work
                    )
                }
                _ => String::new(),
            };
            format!("  {} / {}: {total:.2} s{detail}", run.part, run.case)
        })
        .collect()
}

/// The diagnostic of a run that did not measure (a defective case or an unmeasurable
/// one), at the region / load case to fix.
fn run_diagnostic(design: &Design, run: &FemCaseRun) -> Option<Diagnostic> {
    let case_span = design.fem_cases.get(run.id.0)?.span;
    let who = format!("load case `{}` (part `{}`)", run.case, run.part);
    Some(match &run.outcome {
        FemRunOutcome::Outcome(FemOutcome::Measured(r)) => Diagnostic::warning(
            format!("{who} is INDETERMINATE: {}", fem_null_response(r)?),
            case_span,
        )
        .with_code("W0804"),
        FemRunOutcome::Outcome(FemOutcome::Invalid(e)) => Diagnostic::error(
            format!("{who}: {e}"),
            fem_invalid_span(design, run.id, e).unwrap_or(case_span),
        )
        .with_code(fem_invalid_code(e)),
        FemRunOutcome::Outcome(FemOutcome::Indeterminate(i)) => Diagnostic::warning(
            format!("{who} is INDETERMINATE: {}", fem_indeterminate_detail(i)),
            fem_indeterminate_span(design, run.id, i).unwrap_or(case_span),
        )
        .with_code(fem_indeterminate_code(i)),
        FemRunOutcome::Failed(msg) => Diagnostic::warning(
            format!("{who} is INDETERMINATE: FEM could not run: {msg}"),
            case_span,
        )
        .with_code("W0804"),
    })
}

/// Run `datum simulate` on a compiled design (see the module docs).
/// Where `-o` puts the fields. The solver writes each into a folder of its own; from there it is
/// written like every other file of a command ([`crate::writes::write`]).
pub(crate) struct Fields {
    out: PathBuf,
    staging: tempfile::TempDir,
    inputs: crate::writes::Inputs,
}

/// Why a field is not in the folder of `-o`.
pub(crate) enum NotPlaced {
    /// The E0510 message.
    Source(String),
    /// The file and why.
    Failed(PathBuf, String),
}

impl Fields {
    pub(crate) fn new(out: &Path, inputs: crate::writes::Inputs) -> std::io::Result<Self> {
        Ok(Fields {
            out: out.to_path_buf(),
            staging: tempfile::tempdir()?,
            inputs,
        })
    }

    pub(crate) fn staging(&self) -> PathBuf {
        self.staging.path().to_path_buf()
    }

    /// `message` of the solver, with `-o`'s folder for the one it wrote into.
    pub(crate) fn shown(&self, message: &str) -> String {
        let staging = self.staging.path().display().to_string();
        message.replace(&staging, &self.out.display().to_string())
    }

    /// The field that the solver has written at `staged`: in `-o`'s folder, under its name.
    pub(crate) fn place_path(&self, staged: PathBuf) -> Result<PathBuf, NotPlaced> {
        let path = self.out.join(staged.file_name().unwrap_or_default());
        let failed = |why: String| NotPlaced::Failed(path.clone(), why);
        std::fs::create_dir_all(&self.out)
            .map_err(|e| failed(format!("cannot create {}: {e}", self.out.display())))?;
        let bytes = std::fs::read(&staged).map_err(|e| failed(e.to_string()))?;
        crate::writes::write(&self.inputs, &[(path.clone(), &bytes)], "folder").map_err(
            |e| match e {
                crate::writes::NotWritten::Source(why) => {
                    NotPlaced::Source(format!("{why} — it was not written"))
                }
                crate::writes::NotWritten::Failed(_, e) => failed(e.to_string()),
            },
        )?;
        Ok(path)
    }
}

impl NotPlaced {
    pub(crate) fn print(&self) {
        match self {
            NotPlaced::Source(why) => crate::report::refused("E0510", why),
            NotPlaced::Failed(path, why) => crate::report::refused(
                "E0811",
                format_args!("VTU not written to {}: {why}", path.display()),
            ),
        }
    }
}

pub fn simulate(
    design: &Design,
    emits: &[datum_core::eval::EmittedDeliverable],
    source: &SourceMap,
    output: Option<&Fields>,
    backend: &mut impl datum_core::geom::GeometryBackend,
) -> ExitCode {
    if design.fem_cases.is_empty() {
        if design.fem_springs.is_empty() {
            println!("OK: no FEM load cases to simulate (define one with `load_case(...)`)");
        }
        return ExitCode::SUCCESS;
    }
    let opts = FemRunOptions {
        vtu_dir: output.map(Fields::staging),
        ..fem_run_options()
    };
    let runs = run_fem_cases(design, backend, emits, &opts);

    let n = runs.len();
    println!("FEM: {n} load case{}", if n == 1 { "" } else { "s" });
    print!("{}", table(&runs));
    for run in &runs {
        if let FemRunOutcome::Outcome(FemOutcome::Measured(r)) = &run.outcome {
            for line in notes(run, r) {
                println!("note: {line}");
            }
        }
    }
    // A result that could not be cached still stands: a note on stderr (it depends on
    // the machine, so it stays out of the deterministic stdout report).
    for run in &runs {
        if let Some(w) = completed_analysis(&run.outcome).and_then(|r| r.cache_warning.as_deref()) {
            eprintln!("note: {} / {}: result cache: {w}", run.part, run.case);
        }
    }

    // Defective / unmeasurable cases, with carets; then the measured cases' singular
    // edge peaks (W0816: reported, never a status — the exit code ignores them).
    let case_diags: Vec<Diagnostic> = runs
        .iter()
        .filter_map(|r| run_diagnostic(design, r))
        .chain(runs.iter().filter_map(|r| fem_edge_peak_warning(design, r)))
        .chain(runs.iter().filter_map(|r| fem_unloaded_warning(design, r)))
        .collect();
    crate::report::diagnostics(&case_diags, source);
    let invalid = runs
        .iter()
        .filter(|r| matches!(r.outcome, FemRunOutcome::Outcome(FemOutcome::Invalid(_))))
        .count();
    let unmeasured = runs
        .iter()
        .filter(|r| match &r.outcome {
            FemRunOutcome::Failed(_) | FemRunOutcome::Outcome(FemOutcome::Indeterminate(_)) => true,
            FemRunOutcome::Outcome(FemOutcome::Measured(m)) => fem_null_response(m).is_some(),
            FemRunOutcome::Outcome(FemOutcome::Invalid(_)) => false,
        })
        .count();

    // VTU files.
    let mut vtu_failed = false;
    if let Some(fields) = output {
        for run in &runs {
            if let FemRunOutcome::Outcome(FemOutcome::Measured(r)) = &run.outcome {
                if let Some(v) = &r.run.vtu {
                    let placed = match &v.error {
                        Some(why) => Err(NotPlaced::Failed(
                            fields.shown(&v.path.display().to_string()).into(),
                            fields.shown(why),
                        )),
                        None => fields.place_path(v.path.clone()),
                    };
                    match placed {
                        Ok(path) => println!("wrote {}", path.display()),
                        Err(NotPlaced::Source(why)) => {
                            vtu_failed = true;
                            crate::report::refused("E0510", why);
                        }
                        Err(NotPlaced::Failed(path, why)) => {
                            vtu_failed = true;
                            eprintln!(
                                "[E0811] Error: VTU for {} / {} not written to {}: {why} \
                                     (the analysis above still stands)",
                                run.part,
                                run.case,
                                path.display(),
                            );
                        }
                    }
                }
            }
        }
    }

    // The FEM obligations, against the same runs.
    let report = discharge_fem(design, &runs);
    let obligation_diags: Vec<Diagnostic> = report
        .results
        .iter()
        // A defective / unmeasurable case was reported once above.
        .filter(|r| r.code.is_none() || r.code == Some("W0805"))
        .map(|r| {
            let msg = r.detail.clone();
            match r.status {
                Status::Fail => Diagnostic::error(msg, r.span).with_code("D0001"),
                Status::Indeterminate => {
                    Diagnostic::warning(msg, r.span).with_code(r.code.unwrap_or("D0002"))
                }
                Status::Pass => Diagnostic::note(msg, r.span).with_code("D0003"),
            }
        })
        .collect();
    crate::report::diagnostics(&obligation_diags, source);
    for r in &report.results {
        println!(
            "{}: {} [{}] — {}",
            r.status.tag(),
            r.description,
            r.target,
            r.detail
        );
    }
    if !report.results.is_empty() {
        println!(
            "FEM obligations: {} passed, {} failed, {} indeterminate",
            report.passed(),
            report.failed(),
            report.indeterminate()
        );
    }
    let geometric = design
        .obligations
        .iter()
        .filter(|o| {
            o.predicate
                .as_ref()
                .is_none_or(|p| p.metric.fem_case().is_none())
        })
        .count();
    if geometric > 0 {
        println!(
            "note: {geometric} geometric obligation{} not discharged here (`datum verify`)",
            if geometric == 1 { " is" } else { "s are" }
        );
    }

    println!("timings (wall clock; not part of the deterministic report above):");
    for line in timings(&runs) {
        println!("{line}");
    }

    if invalid > 0 || report.has_hard_failure() || vtu_failed {
        eprintln!(
            "error: {} defective load case{}, {} FEM obligation{} FAILED",
            invalid,
            if invalid == 1 { "" } else { "s" },
            report.failed(),
            if report.failed() == 1 { "" } else { "s" }
        );
        ExitCode::FAILURE
    } else if unmeasured > 0 || report.indeterminate() > 0 {
        eprintln!(
            "error: {unmeasured} load case{} could NOT be measured and {} FEM obligation{} \
             INDETERMINATE; the design was not verified — exit 3",
            if unmeasured == 1 { "" } else { "s" },
            report.indeterminate(),
            if report.indeterminate() == 1 {
                " is"
            } else {
                "s are"
            }
        );
        ExitCode::from(EXIT_INDETERMINATE)
    } else {
        println!("OK: every load case measured; every FEM obligation passed");
        ExitCode::SUCCESS
    }
}

#[cfg(test)]
mod tests {
    use super::{fem_elements, fem_timeout, sig};
    use std::time::Duration;

    #[test]
    fn a_number_of_elements_that_is_none_keeps_the_default() {
        assert_eq!(fem_elements(Some(" 2000000 ")), Some(2_000_000));
        for v in ["", "0", "-1", "1e6", "many"] {
            assert_eq!(fem_elements(Some(v)), None, "{v}");
        }
        assert_eq!(fem_elements(None), None);
    }

    #[test]
    fn a_fem_timeout_no_duration_holds_keeps_the_default() {
        assert_eq!(fem_timeout(Some(" 900 ")), Some(Duration::from_secs(900)));
        assert_eq!(fem_timeout(Some("0.5")), Some(Duration::from_millis(500)));
        // `Duration::from_secs_f64(1e20)` panics: the default stays instead.
        assert_eq!(fem_timeout(Some("1e20")), None);
        for v in ["0", "-5", "inf", "NaN", "zehn", ""] {
            assert_eq!(fem_timeout(Some(v)), None, "{v}");
        }
        assert_eq!(fem_timeout(None), None);
    }

    #[test]
    fn four_significant_digits_are_deterministic() {
        assert_eq!(sig(18.12345), "18.12");
        assert_eq!(sig(0.0012346), "0.001235");
        assert_eq!(sig(2.0), "2");
        assert_eq!(sig(12345.6), "12350");
        assert_eq!(sig(0.0), "0");
        assert_eq!(sig(f64::INFINITY), "inf");
        assert_eq!(sig(-3.5), "-3.5");
    }
}
