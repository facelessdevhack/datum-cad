//! `datum assembly --bodies DIR`: one STL for each body of the machine, in the machine's place as
//! it is emitted. A body of several parts is the shells of all of them in one file: they meet where
//! they are bonded and are not united. All files or none, like the parts of `datum export`.

use std::path::{Path, PathBuf};

use datum_core::geom::TriMesh;

use crate::machine::Machine;

/// What became of one body.
#[derive(Clone, Debug)]
pub(crate) enum Written {
    File {
        path: PathBuf,
        /// What the triangles enclose (mm³).
        volume: f64,
        triangles: usize,
    },
    /// Not written.
    Left { why: String },
}

/// What the triangles of `mesh` enclose.
fn volume(mesh: &TriMesh) -> f64 {
    let sum: f64 = (mesh.tris.iter())
        .map(|t| {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            a[0] * (b[1] * c[2] - b[2] * c[1])
                + a[1] * (b[2] * c[0] - b[0] * c[2])
                + a[2] * (b[0] * c[1] - b[1] * c[0])
        })
        .sum();
    sum / 6.0
}

/// Write the bodies of `m` into `dir`; one answer for each, in their order. `Err`: nothing was
/// written.
#[cfg(feature = "occt")]
pub(crate) fn write(
    m: &Machine<'_>,
    dir: &Path,
    deflection: f64,
) -> Result<Vec<Written>, crate::part_export::ExportError> {
    let failed = |message: String| crate::part_export::ExportError {
        diags: Vec::new(),
        message: format!(
            "[E0510] Error: {message} — nothing was written to `{}`",
            dir.display()
        ),
        code: std::process::ExitCode::FAILURE,
    };
    crate::with_check_backend(|backend| {
        let lowered = datum_core::geom::lower_with_placements_with_warnings(m.design, backend)
            .map_err(|diags| crate::part_export::ExportError {
                diags,
                message: format!("nothing was written to `{}`", dir.display()),
                code: std::process::ExitCode::FAILURE,
            })?;
        let mut out = Vec::new();
        let mut warnings = Vec::new();
        let mut files: Vec<(String, Vec<u8>)> = Vec::new();
        for body in &m.bodies {
            match mesh_of(m, body, &lowered.placements, backend, deflection).map_err(&failed)? {
                Err(why) => out.push(Written::Left { why }),
                Ok(mesh) => {
                    let (bytes, text) = datum_occt::stl_bytes(&mesh, deflection).map_err(|e| {
                        failed(format!("the STL of `{}`: {}", body.name, e.message))
                    })?;
                    let name = format!("{}.stl", body.stem);
                    let path = dir.join(&name);
                    if let Some(why) = text {
                        warnings.push(crate::stl_warning(&path, why, m.span(body.members[0])));
                    }
                    out.push(Written::File {
                        path,
                        volume: volume(&mesh),
                        triangles: mesh.tris.len(),
                    });
                    files.push((name, bytes));
                }
            }
        }
        // The file an earlier run wrote for a body this one leaves out would pass for it.
        let left: Vec<String> = (m.bodies.iter().zip(&out))
            .filter(|(_, w)| matches!(w, Written::Left { .. }))
            .map(|(b, _)| format!("{}.stl", b.stem))
            .collect();
        let files: Vec<(String, &[u8])> = (files.iter())
            .map(|(name, bytes)| (name.clone(), bytes.as_slice()))
            .collect();
        crate::part_export::write_files(dir, &files, &|name| left.iter().any(|l| l == name))?;
        crate::report::diagnostics(&warnings, m.source);
        Ok(out)
    })
}

/// The triangles of all parts of `body`, or why it is no closed body. `Err`: a part could not be
/// measured.
#[cfg(feature = "occt")]
fn mesh_of(
    m: &Machine<'_>,
    body: &crate::machine::Body,
    placed: &datum_core::geom::Placements,
    backend: &mut datum_occt::OcctBackend,
    deflection: f64,
) -> Result<Result<TriMesh, String>, String> {
    use datum_core::geom::{placement_of, GeometryBackend};
    let mut mesh = TriMesh::default();
    for &member in &body.members {
        let name = m.name(member);
        let shape = m.graph.parts.get(member).map(|p| p.shape);
        let Some(h) = shape.and_then(|s| placement_of(placed, s)) else {
            return Ok(Err(format!("nothing places `{name}`")));
        };
        let error = |e: datum_core::geom::GeometryError| format!("`{name}`: {}", e.message);
        if backend.has_open_surface(h).map_err(error)? {
            return Ok(Err(format!("`{name}` has an open surface")));
        }
        let part = backend.triangulate(h, deflection).map_err(error)?;
        let first = mesh.positions.len() as u32;
        mesh.positions.extend(part.positions);
        mesh.tris
            .extend(part.tris.iter().map(|t| t.map(|i| i + first)));
    }
    Ok(Ok(mesh))
}

#[cfg(not(feature = "occt"))]
pub(crate) fn write(
    _m: &Machine<'_>,
    dir: &Path,
    _deflection: f64,
) -> Result<Vec<Written>, crate::part_export::ExportError> {
    Err(crate::part_export::ExportError {
        diags: Vec::new(),
        message: format!(
            "this `datum` was built without a geometry kernel: nothing was written to `{}`",
            dir.display()
        ),
        code: std::process::ExitCode::from(crate::EXIT_INDETERMINATE),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_triangles_of_a_tetrahedron_enclose_a_sixth() {
        let mesh = TriMesh {
            positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            tris: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
        };
        assert!((volume(&mesh) - 1.0 / 6.0).abs() < 1e-15);
    }
}
