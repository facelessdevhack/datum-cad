//! `datum assembly --bodies DIR`: one STL for each body of the machine, in the machine's place as
//! it is emitted. A body of several parts is the shells of all of them in one file: they meet where
//! they are bonded and are not united. All files or none, like the parts of `datum export`.

use std::path::{Path, PathBuf};

use datum_core::geom::TriMesh;

use crate::machine::Machine;

#[cfg(feature = "occt")]
mod mark;

/// Whose files may be written over.
#[derive(Clone, Debug, Default)]
pub(crate) struct Own {
    /// The way from the folder to the design's file: two designs of one name are two, and a project
    /// that is moved as a whole stays the same.
    design: PathBuf,
    /// The files the design reads.
    reads: Vec<PathBuf>,
}

impl Own {
    pub(crate) fn new(design: &Path, dir: &Path, reads: Vec<PathBuf>) -> Own {
        let (design, dir) = (real(design), real(dir));
        let shared = (design.components().zip(dir.components()))
            .take_while(|(a, b)| a == b)
            .count();
        let up = dir.components().skip(shared).map(|_| "..".as_ref());
        let down = design.components().skip(shared).map(|c| c.as_os_str());
        Own {
            design: up.chain(down).collect(),
            reads,
        }
    }
}

/// `path` without links, also where the end of it does not exist yet.
fn real(path: &Path) -> PathBuf {
    let path = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    let known = path.ancestors().find_map(|up| {
        let end = path.strip_prefix(up).ok()?;
        Some(up.canonicalize().ok()?.join(end))
    });
    known.unwrap_or(path)
}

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

/// What the triangles of `mesh` enclose, seen from one of its corners: far from the origin the
/// digits of a small body would be lost.
fn volume(mesh: &TriMesh) -> f64 {
    let Some(&from) = mesh.positions.first() else {
        return 0.0;
    };
    let sum: f64 = (mesh.tris.iter())
        .map(|t| {
            let [a, b, c] = t.map(|i| {
                let p = mesh.positions[i as usize];
                [0, 1, 2].map(|k| p[k] - from[k])
            });
            a[0] * (b[1] * c[2] - b[2] * c[1])
                + a[1] * (b[2] * c[0] - b[0] * c[2])
                + a[2] * (b[0] * c[1] - b[1] * c[0])
        })
        .sum();
    sum / 6.0
}

/// Write the bodies of `m` into `dir`; one answer for each, in their order. A file there that is not
/// an earlier export's of this design stays, and one in the way refuses all. `Err`: nothing was
/// written.
#[cfg(feature = "occt")]
pub(crate) fn write(
    m: &Machine<'_>,
    (dir, own): (&Path, &Own),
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
        // As the assembled STEP has them.
        let mut placed = lowered.placements;
        let unbent = datum_core::spring_pose::bend_printed_leaves(
            m.design,
            m.graph,
            m.solved,
            &mut placed,
            backend,
        );
        let unbent = unbent.err().map(|d| d.message);
        let mut out = Vec::new();
        let mut warnings = Vec::new();
        let mut files: Vec<(String, Vec<u8>)> = Vec::new();
        for body in &m.bodies {
            let bent = (&placed, unbent.as_deref());
            match mesh_of(m, body, bent, backend, deflection).map_err(&failed)? {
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
                    files.push((name, own.marked(bytes)));
                }
            }
        }
        let in_the_way: Vec<String> = (files.iter())
            .filter_map(|(name, _)| own.keeps(dir, name))
            .collect();
        if !in_the_way.is_empty() {
            let them = in_the_way.join("; ");
            return Err(failed(format!(
                "{them}: move it away or name another folder"
            )));
        }
        // The file an earlier run wrote for a body this one leaves out would pass for it.
        let mut left: Vec<String> = Vec::new();
        for (body, written) in m.bodies.iter().zip(&mut out) {
            if let Written::Left { why } = written {
                let name = format!("{}.stl", body.stem);
                match own.keeps(dir, &name) {
                    None => left.push(name),
                    Some(kept) => *why += &format!(" ({kept}: it stays, and is not this body)"),
                }
            }
        }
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
    (placed, unbent): (&datum_core::geom::Placements, Option<&str>),
    backend: &mut datum_occt::OcctBackend,
    deflection: f64,
) -> Result<Result<TriMesh, String>, String> {
    use datum_core::geom::{placement_of, GeometryBackend};
    let mut mesh = TriMesh::default();
    for &member in &body.members {
        let name = m.name(member);
        let shape = m.graph.parts.get(member).map(|p| p.shape);
        if m.solved.placement(member).is_none() {
            return Ok(Err(format!("nothing places `{name}`")));
        }
        let Some(h) = shape.and_then(|s| placement_of(placed, s)) else {
            return Ok(Err(format!("`{name}` did not build to a solid")));
        };
        let leaf = |s| datum_core::spring_pose::has_printed_leaf(m.design, s);
        if let (true, Some(why)) = (shape.is_some_and(leaf), unbent) {
            return Ok(Err(format!(
                "how the printed leaf of `{name}` stands here is not known: {why}"
            )));
        }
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
    (dir, _): (&Path, &Own),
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

    // Value: protects=the way to the design is the same before and after its folder is made, through a
    // link too, and another one for a design of the same name elsewhere; fails_when=a second run is
    // refused its own files, or two designs share a mark.
    #[test]
    fn a_design_is_known_by_its_way_from_the_folder() {
        let dir = tempfile::tempdir().expect("a directory");
        let at = |p: &str| dir.path().join(p);
        for p in ["one", "two"] {
            std::fs::create_dir(at(p)).expect("a folder");
            std::fs::write(at(p).join("d.datum"), "").expect("write");
        }
        let way = |design: &str, out: &str| Own::new(&at(design), &at(out), Vec::new()).design;
        let before = way("one/d.datum", "out/stl");
        assert_eq!(before, Path::new("../../one/d.datum"));
        std::fs::create_dir_all(at("out/stl")).expect("a folder");
        assert_eq!(way("one/d.datum", "out/stl"), before);
        assert_eq!(way("one/../one/./d.datum", "out/stl"), before);
        assert_ne!(way("two/d.datum", "out/stl"), before);
        assert_eq!(way("one/d.datum", "one"), Path::new("d.datum"));
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(at("out"), at("link")).expect("a link");
            assert_eq!(way("one/d.datum", "link/stl"), before);
        }
    }

    #[test]
    fn the_triangles_of_a_tetrahedron_enclose_a_sixth() {
        let mesh = TriMesh {
            positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            tris: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
        };
        assert!((volume(&mesh) - 1.0 / 6.0).abs() < 1e-15);
        // Far out the same.
        let far = 134_217_728.0;
        let positions = mesh.positions.iter().map(|p| p.map(|x| x + far));
        let mesh = TriMesh {
            positions: positions.collect(),
            ..mesh
        };
        assert!((volume(&mesh) - 1.0 / 6.0).abs() < 1e-15);
    }
}
