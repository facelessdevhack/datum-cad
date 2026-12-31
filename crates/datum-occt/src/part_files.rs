//! The parts of a [`PartPlan`] as solids, STEP and STL files, for every writer of per-part files (`datum
//! export`, Python `export_parts`).

use std::path::Path;

use datum_core::export_files::{export_profile, part_paths};
use datum_core::geom::{
    lower_shape_to_with_warnings, turned_to_print, GeometryBackend, GeometryError, Handle,
    StlOptions,
};
use datum_core::ir::Design;
use datum_core::laser::CutProfile;
use datum_core::part_plan::{PartPlan, PlannedPart};
use datum_core::printed_thread::IsoView;
use datum_core::Diagnostic;

use crate::{not_written, write_print_stl, PrintStl};

/// Every part of a plan, lowered in its own frame.
pub struct BuiltParts<'p> {
    /// In plan order, each with its printed solid.
    pub lowered: Vec<(&'p PlannedPart, Handle)>,
    /// Index-aligned: the solid of the STEP where it is another one.
    pub step_handles: Vec<Option<Handle>>,
    /// Non-fatal.
    pub warnings: Vec<Diagnostic>,
}

/// Why a part could not be built.
#[derive(Debug)]
pub struct NotBuilt {
    pub diags: Vec<Diagnostic>,
    pub message: String,
}

/// Lower every part of `plan`; `iso` is the [`datum_core::printed_thread::iso_step_view`] of `design`, `None` to write the printed
/// threads.
pub fn build_parts<'p>(
    design: &Design,
    iso: Option<&IsoView>,
    plan: &'p PartPlan,
    backend: &mut impl GeometryBackend,
) -> Result<BuiltParts<'p>, NotBuilt> {
    let mut lowered: Vec<(&PlannedPart, Handle)> = Vec::with_capacity(plan.parts.len());
    let mut warnings: Vec<Diagnostic> = Vec::new();
    let mut step_handles: Vec<Option<Handle>> = Vec::with_capacity(plan.parts.len());
    let mut iso_once: std::collections::BTreeMap<usize, Handle> = std::collections::BTreeMap::new();
    // Structurally IDENTICAL parts (the same construction — `joint::Canon`: same kinds,
    // parameters, profiles and inputs; 34 identical chain links) are lowered ONCE and every
    // copy is written from that solid: a part is lowered in its own frame, so identical
    // constructions are identical solids and their files are byte-identical to separate
    // builds (each STEP still names its own product). Warnings repeat per part, as before.
    let canon = datum_core::joint::Canon::new(design);
    let mut built_once: std::collections::BTreeMap<usize, (Handle, Vec<Diagnostic>)> =
        std::collections::BTreeMap::new();
    for part in &plan.parts {
        // A group that is moved as a whole is printed without what is bought in it; its STEP holds all.
        let made = datum_core::discharge::groups_as_printed(design, &[part.shape]);
        if part.printed {
            warnings.extend(datum_core::discharge::fused_with_bought(design, part.shape));
        }
        let made = made.filter(|_| part.coil.is_none() && part.hinge.is_none());
        let key = if part.coil.is_some() || part.hinge.is_some() || made.is_some() {
            None
        } else {
            canon.id(part.shape)
        };
        // A STEP of its own: the ISO thread of a part whose geometry the export view changes, or all of a group.
        let of_step = match iso {
            Some(view)
                if part.coil.is_none() && part.hinge.is_none() && view.changes(part.shape) =>
            {
                let instead = " (`--printed-threads` writes the printed thread)";
                Some((&view.design, "ISO-thread STEP", instead))
            }
            _ => made.as_ref().map(|_| (design, "STEP", "")),
        };
        let own_step = match of_step {
            None => None,
            Some((of, what, instead)) => match key.and_then(|k| iso_once.get(&k)) {
                Some(h) => Some(*h),
                None => {
                    let t0 = std::time::Instant::now();
                    let built = lower_shape_to_with_warnings(of, backend, part.shape);
                    export_profile(&format!("lower {what} `{}`", part.name), t0);
                    match built {
                        Ok(l) => {
                            if let Some(k) = key {
                                iso_once.insert(k, l.handle);
                            }
                            // (Of a group the print has less, so the warnings are those of all of it.)
                            warnings.extend(l.warnings.into_iter().filter(|_| made.is_some()));
                            Some(l.handle)
                        }
                        Err(diags) => {
                            return Err(NotBuilt {
                                diags,
                                message: format!(
                                    "error: geometry build failed for the {what} of part `{}` — \
                                     nothing was written{instead}",
                                    part.name
                                ),
                            })
                        }
                    }
                }
            },
        };
        step_handles.push(own_step);
        if let Some((h, w)) = key.and_then(|k| built_once.get(&k)) {
            warnings.extend(w.iter().cloned());
            lowered.push((part, *h));
            continue;
        }
        let t0 = std::time::Instant::now();
        let built = if let Some(hinge) = part.hinge {
            hinge.lower_relaxed(design, backend)
        } else if let Some(coil) = part.coil {
            let mut scratch = Design::default();
            let span = design
                .shapes
                .get(part.shape.0)
                .map_or(datum_core::span::Span::new(0, 0), |s| s.span);
            let shape = coil.geometry(&mut scratch, coil.free, span);
            lower_shape_to_with_warnings(&scratch, backend, shape).and_then(|l| {
                match backend.valid_single_solid(l.handle) {
                    Ok(true) => Ok(l),
                    Ok(false) => Err(vec![Diagnostic::error(
                        "relaxed printed coil is not one solid",
                        span,
                    )
                    .with_code("E0845")]),
                    Err(e) => Err(vec![Diagnostic::error(e.message, span).with_code("E0845")]),
                }
            })
        } else {
            let made = made.as_ref().unwrap_or(design);
            lower_shape_to_with_warnings(made, backend, part.shape)
        };
        export_profile(&format!("lower part `{}`", part.name), t0);
        match built {
            Ok(l) => {
                if let Some(k) = key {
                    built_once.insert(k, (l.handle, l.warnings.clone()));
                }
                warnings.extend(l.warnings.into_iter().filter(|_| made.is_none()));
                lowered.push((part, l.handle));
            }
            Err(diags) => {
                return Err(NotBuilt {
                    diags,
                    message: format!(
                        "error: geometry build failed for part `{}` — nothing was written",
                        part.name
                    ),
                })
            }
        }
    }
    Ok(BuiltParts {
        lowered,
        step_handles,
        warnings,
    })
}

/// Why [`stage_parts`], or a file made beside its, failed: the reason with its code, and what stands where
/// the source makes the part.
pub struct NotStaged {
    pub code: &'static str,
    pub why: String,
    pub diags: Vec<Diagnostic>,
}

impl NotStaged {
    /// Nothing could be done of `to_do` (`write the STEP of`, say) for the export into `dir`.
    pub fn write(
        to_do: &str,
        design: &Design,
        part: &PlannedPart,
        error: GeometryError,
        dir: &Path,
    ) -> Self {
        NotStaged {
            code: "E0510",
            why: format!(
                "could not {to_do} part `{}` — nothing was written to `{}`",
                part.name,
                dir.display()
            ),
            diags: vec![not_written(error).into_diagnostic(design.shapes[part.shape.0].span)],
        }
    }
}

/// Where [`stage_parts`] writes: the files go into `staged`, and are for `dir`.
#[derive(Clone, Copy)]
pub struct Folders<'a> {
    pub staged: &'a Path,
    pub dir: &'a Path,
}

/// Write every part's STEP, then every part's STL, into the staging folder ([`part_paths`]).
///
/// `steps`: the design the STEPs name their members from and the [`BuiltParts::step_handles`]; `None`
/// writes no STEP. `stl`: `None` writes no STL. A laser-cut plate that no laser can cut is `E0512`, whatever
/// is written of it. `cut` gets the outline of each such plate and `None` of every other part, `written`
/// what that gave, whether the part was turned, and the STL.
#[allow(clippy::too_many_arguments)]
pub fn stage_parts<B: GeometryBackend, T, E: From<NotStaged>>(
    backend: &mut B,
    design: &Design,
    lowered: &[(&PlannedPart, Handle)],
    steps: Option<(&Design, &[Option<Handle>])>,
    stl: Option<StlOptions>,
    Folders { staged, dir }: Folders<'_>,
    mut cut: impl FnMut(&PlannedPart, Option<CutProfile>) -> Result<T, E>,
    mut written: impl FnMut(&PlannedPart, T, bool, PrintStl) -> Result<(), E>,
) -> Result<(), E> {
    // ALL STEPs first, from the still-unmeshed solids (meshing for an STL adds a
    // triangulation to the shape in place, and two parts may share kernel geometry).
    if let Some((step_design, step_handles)) = steps {
        for (i, (part, handle)) in lowered.iter().enumerate() {
            let (step, _) = part_paths(staged, &part.stem);
            let t0 = std::time::Instant::now();
            // The ISO-thread solid of a threaded part, or all of a group.
            let handle = step_handles.get(i).copied().flatten().unwrap_or(*handle);
            let done = write_part_step(backend, step_design, part, handle, &step);
            export_profile(&format!("STEP `{}`", part.name), t0);
            done.map_err(|e| NotStaged::write("write the STEP of", design, part, e, dir))?;
        }
    }
    for (part, handle) in lowered {
        if stl.is_none() && part.laser_kerf_mm.is_none() {
            continue;
        }
        let (_, path) = part_paths(staged, &part.stem);
        // The STL is the PRINT file: turned into the part's print orientation.
        let mesh = turned_to_print(backend, *handle, part.print_up).map_err(|e| NotStaged {
            code: "E0510",
            why: format!(
                "could not turn part `{}` into its print orientation: {} — nothing was written to `{}`",
                part.name,
                e.message,
                dir.display()
            ),
            diags: Vec::new(),
        })?;
        let outline = match part.laser_kerf_mm {
            None => None,
            Some(kerf) => Some(backend.laser_profile(mesh, kerf).map_err(|e| NotStaged {
                code: "E0512",
                why: format!("invalid laser plate `{}`", part.name),
                diags: vec![e
                    .with_code("E0512")
                    .into_diagnostic(design.shapes[part.shape.0].span)],
            })?),
        };
        let before = cut(part, outline)?;
        let Some(options) = stl else {
            continue;
        };
        let t0 = std::time::Instant::now();
        let done = write_print_stl(backend, mesh, &path, part.stl_options(options));
        export_profile(&format!("STL `{}`", part.name), t0);
        let done = done.map_err(|e| NotStaged::write("write the STL of", design, part, e, dir))?;
        written(part, before, mesh != *handle, done)?;
    }
    Ok(())
}

/// The STEP of one part from `handle`.
fn write_part_step(
    backend: &mut impl GeometryBackend,
    step_design: &Design,
    part: &PlannedPart,
    handle: Handle,
    path: &Path,
) -> Result<(), GeometryError> {
    // A union deliverable (an assembled layout) is written as a named, grouped STEP:
    // one sub-assembly per nested union, one named component per member.
    let tree = if part.coil.is_none() {
        datum_core::step_names::named_tree(step_design, part.shape, &part.stem)
    } else {
        None
    };
    match tree {
        Some(tree) => backend.write_step_named(handle, &tree, path),
        None => backend.write_step(handle, path),
    }
}
