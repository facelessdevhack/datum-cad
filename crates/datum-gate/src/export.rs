//! What a per-part export asks between building its parts and writing the first of them.

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use datum_core::diag::SourceMap;
use datum_core::export_files::export_profile;
use datum_core::ir::{Design, ShapeId};
use datum_core::writes::{keep, Inputs};

use crate::gate::{pre_write_gate, Checks};
use crate::{gaps, memory, Undecided};

/// A refused / failed export: what to print and the exit code.
#[derive(Debug)]
pub struct ExportError {
    /// Localized diagnostics to render (may be empty).
    pub diags: Vec<datum_core::Diagnostic>,
    /// The closing `error: …` / `[E05xx] Error: …` line.
    pub message: String,
    /// The process exit code.
    pub code: ExitCode,
}

/// Admit the files `targets` in the folder `dir`, or say why none may be written: one of them is a file of
/// the design (`inputs`), or the design does not pass the [`pre_write_gate`]. Nothing on the disk is touched.
/// What the gate has built is given back to the system: the writes do not use it, and their peak would sit
/// on top of it.
///
/// Returned is what the motions have seen of the `clearance` requirements that are judged after the export.
pub fn admit(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    (dir, targets, inputs): (&Path, &[PathBuf], &Inputs),
    checks: Checks,
    undecided: &Undecided,
) -> Result<Vec<gaps::Way>, ExportError> {
    // Told before the work; the commit asks again.
    keep(inputs, targets, "folder").map_err(|why| ExportError {
        diags: Vec::new(),
        message: format!(
            "[E0510] Error: {why} — nothing was written to `{}`",
            dir.display()
        ),
        code: ExitCode::FAILURE,
    })?;
    // D13 — nothing may be written before the gate admits the design.
    let t0 = Instant::now();
    let gate = pre_write_gate(design, roots, source, checks, undecided, None);
    export_profile(
        "pre-write gate (joint, insertion, spring and circulation proofs)",
        t0,
    );
    #[cfg(feature = "occt")]
    crate::release_check_backend();
    memory::give_back_freed();
    gate.map_err(|code| ExportError {
        diags: Vec::new(),
        message: "error: the design was refused before writing — nothing was written".into(),
        code,
    })
}
