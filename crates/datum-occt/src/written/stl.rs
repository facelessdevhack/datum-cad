//! Print files from the same checked, oriented triangulation on both kernels.
//! Keep the original f64 mesh for 3MF, even if the STL uses f32.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};
use std::path::Path;

use datum_core::geom::{
    GeometryBackend, GeometryError, GeometryResult, Handle, StlOptions, TriMesh,
};

use super::{not_written, read_again, triangles_in, unread};
use crate::{message_err, path_str, write_atomically};

/// Result of writing a print STL. A reason means the binary representation lost detail.
pub struct PrintStl {
    pub mesh: TriMesh,
    pub fallback: Option<&'static str>,
}

/// Write a compact STL where possible. Stage and verify the whole file before replacing the destination.
/// The mesh that is returned is the written one, on the bed if it was put there.
pub fn write_print_stl(
    backend: &mut impl GeometryBackend,
    handle: Handle,
    path: &Path,
    options: StlOptions,
) -> GeometryResult<PrintStl> {
    path_str(path)?;
    let deflection = options.deflection;
    let mut mesh = backend
        .triangulate(handle, deflection)
        .map_err(not_written)?;
    let moved = options.on_bed && mesh.stand_on_bed().map_err(not_written)?;
    // Explicit ASCII is the compatibility path. Preserve the kernel's original
    // formatting byte for byte. Automatic fallback uses round-trip decimals.
    if options.ascii && !moved {
        backend.write_stl(handle, path, deflection)?;
        return Ok(PrintStl {
            mesh,
            fallback: None,
        });
    }
    let count = u32::try_from(mesh.tris.len())
        .map_err(|_| not_written(GeometryError::new("too many triangles for binary STL")))?;
    validate(&mesh).map_err(not_written)?;
    let fallback = (!options.ascii)
        .then(|| precision_loss(&mesh, deflection))
        .flatten();
    let as_text = options.ascii || fallback.is_some();
    write_atomically(path, |staged| {
        if options.ascii {
            // The kernel would write the shape where it is drawn.
            datum_kernel::write_stl_of(&mesh.positions, &mesh.tris, path_str(staged)?)
                .map_err(|e| message_err(e.what()))?;
        } else {
            let file = File::create(staged).map_err(write_error)?;
            encode(&mesh, count, as_text, file).map_err(write_error)?;
        }
        let file = read_again(staged)?;
        if as_text {
            let held = triangles_in(file)?;
            if held != mesh.tris.len() {
                return Err(GeometryError::new(format!(
                    "the file would hold {held} of {count} triangles"
                )));
            }
        } else {
            check_binary(file.into_inner(), count)?;
        }
        Ok(())
    })
    .map_err(not_written)?;
    Ok(PrintStl { mesh, fallback })
}

/// What the header of a binary STL of datum begins with; the rest of its 80 bytes is 0.
pub const STL_HEADER: &[u8] = b"datum binary STL";

/// The bytes [`write_print_stl`] would write for `mesh`, and why they are text where they are.
pub fn stl_bytes(
    mesh: &TriMesh,
    deflection: f64,
) -> GeometryResult<(Vec<u8>, Option<&'static str>)> {
    let count = u32::try_from(mesh.tris.len())
        .map_err(|_| GeometryError::new("too many triangles for binary STL"))?;
    validate(mesh)?;
    let fallback = precision_loss(mesh, deflection);
    let mut out = Vec::new();
    encode(mesh, count, fallback.is_some(), &mut out).map_err(write_error)?;
    Ok((out, fallback))
}

fn write_error(e: io::Error) -> GeometryError {
    GeometryError::new(format!("STL write failed: {e}"))
}

fn check_binary(mut file: File, expected: u32) -> GeometryResult<()> {
    let mut header = [0; 84];
    file.read_exact(&mut header).map_err(unread)?;
    let bytes = file.metadata().map_err(unread)?.len();
    if header[80..] != expected.to_le_bytes() || bytes != 84 + 50 * u64::from(expected) {
        return Err(GeometryError::new(format!(
            "the binary STL does not hold exactly {expected} triangles"
        )));
    }
    Ok(())
}

type Point = [f64; 3];

fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

fn length([x, y, z]: Point) -> f64 {
    (x * x + y * y + z * z).sqrt()
}

fn area_vector([a, b, c]: [Point; 3]) -> Point {
    let [x, y, z] = sub(b, a);
    let [u, v, w] = sub(c, a);
    [y * w - z * v, z * u - x * w, x * v - y * u]
}

fn rounded(p: Point) -> Point {
    p.map(|x| f64::from(x as f32))
}

fn validate(mesh: &TriMesh) -> GeometryResult<()> {
    if mesh.tris.is_empty() {
        return Err(GeometryError::new("STL mesh has no triangles"));
    }
    if !mesh.positions.iter().flatten().all(|x| x.is_finite()) {
        return Err(GeometryError::new("STL mesh has a non-finite vertex"));
    }
    if mesh
        .tris
        .iter()
        .flatten()
        .any(|&i| i as usize >= mesh.positions.len())
    {
        return Err(GeometryError::new("STL mesh has an invalid triangle index"));
    }
    Ok(())
}

// Limit motion to half a step of the old 0.0001 mm grid and a tenth of the
// requested deflection. Also protect tiny features even inside that budget.
fn precision_loss(mesh: &TriMesh, deflection: f64) -> Option<&'static str> {
    let limit = 0.00005_f64.min(deflection * 0.1);
    let mut seen = BTreeMap::new();
    for &p in &mesh.positions {
        let q = rounded(p);
        if length(sub(q, p)) > limit {
            return Some("32-bit coordinates would move a vertex beyond the rounding tolerance");
        }
        // Separate faces can share a corner. Signed zero denotes the same place.
        let key = q.map(|x| if x == 0.0 { 0 } else { (x as f32).to_bits() });
        if seen.insert(key, p).is_some_and(|other| other != p) {
            return Some("32-bit coordinates would merge distinct vertices");
        }
    }
    for t in &mesh.tris {
        let p = t.map(|i| mesh.positions[i as usize]);
        let q = p.map(rounded);
        // A 1% relative bound on each edge and the oriented area catches
        // shortened walls, flattened slivers and reversed winding.
        let changed = |a, b| length(sub(a, b)) > 0.01 * length(a);
        if changed(area_vector(p), area_vector(q))
            || [(0, 1), (1, 2), (2, 0)]
                .iter()
                .any(|&(i, j)| changed(sub(p[i], p[j]), sub(q[i], q[j])))
        {
            return Some("32-bit coordinates would distort a triangle");
        }
    }
    None
}

fn encode(mesh: &TriMesh, count: u32, ascii: bool, file: impl Write) -> io::Result<()> {
    let mut out = BufWriter::new(file);
    if ascii {
        writeln!(out, "solid datum")?;
    } else {
        let mut header = [0; 80];
        header[..STL_HEADER.len()].copy_from_slice(STL_HEADER);
        out.write_all(&header)?;
        out.write_all(&count.to_le_bytes())?;
    }
    for t in &mesh.tris {
        let p = t.map(|i| mesh.positions[i as usize]);
        let vertices = if ascii { p } else { p.map(rounded) };
        let normal = area_vector(vertices);
        let size = length(normal);
        let normal = if size > 0.0 {
            normal.map(|x| x / size)
        } else {
            normal
        };
        if ascii {
            // Shortest round-trip decimals preserve the original corners.
            let [x, y, z] = normal;
            writeln!(out, " facet normal {x:e} {y:e} {z:e}\n  outer loop")?;
            for [x, y, z] in vertices {
                writeln!(out, "   vertex {x:e} {y:e} {z:e}")?;
            }
            writeln!(out, "  endloop\n endfacet")?;
        } else {
            for value in normal.into_iter().chain(vertices.into_iter().flatten()) {
                out.write_all(&(value as f32).to_le_bytes())?;
            }
            out.write_all(&[0, 0])?;
        }
    }
    if ascii {
        writeln!(out, "endsolid datum")?;
    }
    out.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_displacements_can_still_destroy_detail() {
        let mesh = |positions: [Point; 3]| TriMesh {
            positions: positions.to_vec(),
            tris: vec![[0, 1, 2]],
        };
        let ok = mesh([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]);
        assert_eq!(precision_loss(&ok, 0.01), None);
        // Rounding near 512 mm moves a corner by less than 0.00005 mm.
        // First the corners coalesce, then they stay distinct but a wall changes thickness.
        for x in [512.00001, 512.00008] {
            let wall = mesh([[512., 0., 0.], [x, 0., 0.], [512., 1., 0.]]);
            assert!(precision_loss(&wall, 0.01).is_some());
        }
        let flat = mesh([[512., 0., 0.], [512., 2., 0.], [512.00001, 1., 0.]]);
        assert!(precision_loss(&flat, 0.01).is_some());
        let fine = mesh([[0., 0., 0.], [1.1, 0., 0.], [0., 1., 0.]]);
        assert!(precision_loss(&fine, 1e-8).is_some());
        assert_eq!(precision_loss(&fine, 0.01), None);
    }

    #[test]
    fn binary_check_rejects_truncation_trailing_bytes_and_wrong_count() {
        let mut file = tempfile::tempfile().unwrap();
        let mesh = TriMesh {
            positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
            tris: vec![[0, 1, 2]],
        };
        encode(&mesh, 1, false, &mut file).unwrap();
        use std::io::Seek;
        for (len, count, valid) in [
            (134, 1, true),
            (134, 2, false),
            (135, 1, false),
            (133, 1, false),
            (83, 1, false),
        ] {
            file.set_len(len).unwrap();
            file.rewind().unwrap();
            assert_eq!(
                check_binary(file.try_clone().unwrap(), count).is_ok(),
                valid
            );
        }
    }
}
