//! Project a slave node onto a quadratic master face.
use super::*;

struct Face {
    nodes: [u32; 6],
    xyz: [Vec3; 6],
}

struct Patch {
    face: usize,
    vertex: [usize; 3],
    normal: Vec3,
    outward: [Vec3; 3],
    adjacent: [Option<usize>; 3],
}

pub(super) struct Surface {
    faces: Vec<Face>,
    patches: Vec<Patch>,
    centres: rstar::RTree<rstar::primitives::GeomWithData<Vec3, usize>>,
    tolerance: f64,
    edge_slop: f64,
}

const PATCHES: [[usize; 3]; 4] = [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]];
const UV: [[f64; 2]; 6] = [
    [0., 0.],
    [1., 0.],
    [0., 1.],
    [0.5, 0.],
    [0.5, 0.5],
    [0., 0.5],
];

impl Surface {
    pub fn new(model: &Model, indices: &[usize], tolerance: f64) -> Self {
        let faces: Vec<_> = indices
            .iter()
            .map(|&i| {
                let nodes = model.facets[i].nodes;
                Face {
                    nodes,
                    xyz: nodes.map(|n| model.mesh.nodes[n as usize]),
                }
            })
            .collect();
        let mut patches = Vec::<Patch>::new();
        let mut centres = Vec::new();
        let mut edges = BTreeMap::<(u32, u32), (usize, usize)>::new();
        let mut mean_altitude = 0.;
        for (f, face) in faces.iter().enumerate() {
            for vertex in PATCHES {
                let x = vertex.map(|v| face.xyz[v]);
                let verts = vertex.map(|v| face.nodes[v]);
                let cross = crate::geom::cross(sub(x[1], x[0]), sub(x[2], x[0]));
                let area2 = norm(cross);
                if area2 <= f64::MIN_POSITIVE {
                    continue;
                }
                let normal = scale(cross, 1. / area2);
                let mut adjacent = [None; 3];
                let mut outward = [[0.; 3]; 3];
                let pi = patches.len();
                for k in 0..3 {
                    let l = (k + 1) % 3;
                    let edge = sub(x[l], x[k]);
                    outward[k] = scale(crate::geom::cross(edge, normal), 1. / norm(edge));
                    let key = (verts[k].min(verts[l]), verts[k].max(verts[l]));
                    if let Some((other, side)) = edges.remove(&key) {
                        adjacent[k] = Some(other);
                        patches[other].adjacent[side] = Some(pi);
                    } else {
                        edges.insert(key, (pi, k));
                    }
                }
                mean_altitude += area2 / norm(sub(x[1], x[0]));
                centres.push(rstar::primitives::GeomWithData::new(
                    scale(add(add(x[0], x[1]), x[2]), 1. / 3.),
                    pi,
                ));
                patches.push(Patch {
                    face: f,
                    vertex,
                    normal,
                    outward,
                    adjacent,
                });
            }
        }
        let edge_slop = mean_altitude / patches.len().max(1) as f64 / 120.0;
        Self {
            faces,
            patches,
            centres: rstar::RTree::bulk_load(centres),
            tolerance,
            edge_slop,
        }
    }

    pub fn project(&self, x: Vec3) -> Option<Hold> {
        let mut current = self.centres.nearest_neighbor(x)?.data;
        let mut visited = Vec::new();
        loop {
            let patch = &self.patches[current];
            let face = &self.faces[patch.face];
            let corners = patch.vertex.map(|i| face.xyz[i]);
            let over = (0..3)
                .map(|k| (dot(sub(x, corners[k]), patch.outward[k]), k))
                .filter(|(dist, _)| *dist > self.edge_slop)
                .max_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, side)) = over {
                let next = patch.adjacent[side]?;
                if visited.last().copied() != Some(next) {
                    if visited.len() >= self.patches.len() || visited.contains(&next) {
                        return None;
                    }
                    visited.push(current);
                    current = next;
                    continue;
                }
            }
            if dot(sub(x, corners[0]), patch.normal).abs() > self.tolerance {
                return None;
            }
            let (_, l) = crate::geom::closest_on_triangle(x, corners[0], corners[1], corners[2]);
            let uv = std::array::from_fn(|j| (0..3).map(|k| l[k] * UV[patch.vertex[k]][j]).sum());
            let (weights, _) = closest_quadratic(&face.xyz, x, uv);
            return Some((face.nodes, weights));
        }
    }
}

fn closest_quadratic(xyz: &[Vec3; 6], p: Vec3, mut uv: [f64; 2]) -> ([f64; 6], f64) {
    let sample = |[r, s]: [f64; 2]| {
        let l = 1. - r - s;
        let w = tri6_weights([l, r, s]);
        let du = [1. - 4. * l, 4. * r - 1., 0., 4. * (l - r), 4. * s, -4. * s];
        let dv = [1. - 4. * l, 0., 4. * s - 1., -4. * r, 4. * r, 4. * (l - s)];
        let vector = |a: [f64; 6]| {
            xyz.iter()
                .zip(a)
                .fold([0.; 3], |sum, (&x, k)| add(sum, scale(x, k)))
        };
        (w, sub(vector(w), p), vector(du), vector(dv))
    };
    for _ in 0..15 {
        let (_, diff, du, dv) = sample(uv);
        let (a, b, c) = (dot(du, du), dot(du, dv), dot(dv, dv));
        let det = a * c - b * b;
        if det <= 1e-14 * a * c {
            break;
        }
        let (e, f) = (-dot(du, diff), -dot(dv, diff));
        let step = [(c * e - b * f) / det, (a * f - b * e) / det];
        if step[0].abs().max(step[1].abs()) < 1e-10 {
            break;
        }
        let dist = dot(diff, diff);
        let mut factor = 1.0;
        let mut improved = false;
        for _ in 0..8 {
            let q = [uv[0] + factor * step[0], uv[1] + factor * step[1], 0.];
            let (on, _) =
                crate::geom::closest_on_triangle(q, [0., 0., 0.], [1., 0., 0.], [0., 1., 0.]);
            let trial = [on[0], on[1]];
            let (_, res, _, _) = sample(trial);
            if dot(res, res) < dist {
                uv = trial;
                improved = true;
                break;
            }
            factor *= 0.5;
        }
        if !improved {
            break;
        }
    }
    let (w, res, _, _) = sample(uv);
    (w, dot(res, res))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curved_face_attachment_uses_its_quadratic_geometry() {
        // x=r, y=s, z=r²+s² is exactly representable by Tri6. A point above
        // its sloping interior must have the same interpolation as its normal foot.
        let xyz = UV.map(|[r, s]| [r, s, r * r + s * s]);
        let (r, s) = (0.23, 0.41);
        let x = [r, s, r * r + s * s];
        let normal = [-2.0 * r, -2.0 * s, 1.0];
        let p = add(x, scale(normal, 0.02 / norm(normal)));
        let (actual, _) = closest_quadratic(&xyz, p, [0.25, 0.45]);
        let expected = tri6_weights([1. - r - s, r, s]);
        for (a, e) in actual.into_iter().zip(expected) {
            assert!((a - e).abs() < 1e-8, "weight {a} expected {e}");
        }
    }

    #[test]
    fn a_point_beyond_the_end_of_the_thread_stays_free() {
        use crate::assembly::tests::{block, bodies};
        // The mating face ends at x = 3 mm; surfaces up to 0.6 mm apart are tied.
        let model = bodies(vec![block([0.0, 0.0, -1.0], [3.0, 4.0, 1.0], [2, 2, 1])]);
        let top = (0..model.facets.len()).filter(|&k| model.facets[k].normal[2] > 0.9);
        let surface = Surface::new(&model, &top.collect::<Vec<_>>(), 0.6);
        for (x, y) in [(2.9, 1.3), (0.4, 3.9), (1.5, 2.0)] {
            let (nodes, weights) = surface
                .project([x, y, 0.1])
                .unwrap_or_else(|| panic!("({x}, {y}) lies on the face and is not tied"));
            let mut foot = [0.0; 3];
            for (n, w) in nodes.into_iter().zip(weights) {
                foot = add(foot, scale(model.mesh.nodes[n as usize], w));
            }
            assert!(norm(sub(foot, [x, y, 0.0])) < 1e-9, "tied to {foot:?}");
        }
        for (x, y) in [(3.2, 1.3), (-0.1, 2.0), (1.5, 4.3)] {
            assert!(
                surface.project([x, y, 0.1]).is_none(),
                "({x}, {y}) lies beyond the face and is tied to its rim: the joint is too stiff"
            );
        }
        assert!(surface.project([1.5, 2.0, 0.7]).is_none(), "too far apart");
    }

    #[test]
    fn a_tied_face_is_glued_where_it_lies_on_the_other_one_and_free_where_it_overhangs() {
        use crate::assembly::tests::{block, bodies, Parts};
        // An 8 x 4 mm face lies 0.1 mm above a 3.7 x 4 mm one; its element edges are at x = 2, 4,
        // the row at 4 mm in reach of the other face (0.6 mm), but not over it.
        let parts = Parts::new(crate::case::LoadCase::new("overhang"));
        let problem = parts.problem(2, InterfaceModel::Tied);
        let mut model = bodies(vec![
            block([0.0, 0.0, -1.0], [3.7, 4.0, 1.0], [2, 2, 1]),
            block([0.0, 0.0, 0.1], [8.0, 4.0, 1.0], [4, 2, 1]),
        ]);
        let no_thread = vec![false; model.facets.len()];
        find_interfaces(&problem, &mut model, &no_thread).unwrap();
        let nodes = &model.mesh.nodes;
        let rows = tie_rows(&model, &problem, &vec![false; nodes.len()]).unwrap();
        let facing: BTreeSet<u32> = model.interfaces[0]
            .slave
            .iter()
            .flat_map(|&k| model.facets[k].nodes)
            .collect();
        let over = |n: &&u32| nodes[**n as usize][0] < 3.7;
        assert!(facing.iter().any(|n| !over(&n)), "no node overhangs");
        let expected: BTreeSet<usize> = facing
            .iter()
            .filter(over)
            .flat_map(|&n| (0..3).map(move |d| 3 * n as usize + d))
            .collect();
        let glued: BTreeSet<usize> = rows.iter().map(|row| row.pivot).collect();
        assert_eq!(
            glued, expected,
            "a node over the other part is loose, or one beside it is glued to it: the joint \
             gets the wrong stiffness"
        );
        // Two faces that shift, stretch and shear together satisfy every row.
        for row in &rows {
            for field in [|_: Vec3| 1.0, |p: Vec3| p[0], |p: Vec3| p[1]] {
                let slip: f64 = row
                    .terms
                    .iter()
                    .map(|&(dof, factor)| factor * field(nodes[dof / 3]))
                    .sum();
                assert!(slip.abs() < 1e-9, "glued to a point {slip} mm away");
                assert!(row.terms.iter().all(|t| t.0 % 3 == row.pivot % 3));
            }
        }
    }
    #[test]
    fn three_parts_tied_round_one_edge_stretch_like_one_piece() {
        use crate::assembly::tests::{block, bodies, plane_x, Parts};
        // Two cubes side by side and a bar along both; the edge at x = 2, y = 2 belongs to all
        // three. Each is tied to the next: a ring. The bar lies `off` mm out of place.
        let pull = 120.0;
        let case = crate::LoadCase::new("pull").fix("end", plane_x(0.0)).force(
            "pull",
            plane_x(4.0),
            [pull, 0.0, 0.0],
        );
        let parts = Parts::new(case);
        let problem = parts.problem(3, InterfaceModel::Tied);
        for off in [0.0, 1e-7, 1e-6] {
            let bar = block([0.0, 2.0, 0.0], [4.0, 2.0, 2.0], [2, 1, 1]);
            let shifted = |p: &Vec3| [p[0] + off * (4.0 - p[0]) * p[0], p[1], p[2]];
            let mut model = bodies(vec![
                block([0.0; 3], [2.0, 2.0, 2.0], [1, 1, 1]),
                block([2.0, 0.0, 0.0], [2.0, 2.0, 2.0], [1, 1, 1]),
                TetMesh {
                    nodes: bar.nodes.iter().map(shifted).collect(),
                    ..bar
                },
            ]);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
            for (body, on) in [(0, 1), (1, 2), (2, 0)] {
                let joins = |i: &Interface| [(i.a, i.b), (i.b, i.a)].contains(&(body, on));
                let at = model.interfaces.iter().position(joins).unwrap();
                let i = &model.interfaces[at];
                let (master, slave) = (i.master.clone(), i.slave.clone());
                let [slave, master] = if i.b == body {
                    [slave, master]
                } else {
                    [master, slave]
                };
                model.interfaces[at].held = tied(&model, &slave, &master, 0.6).unwrap();
            }
            let (mesh, facets) = (&model.mesh, &model.facets);
            let none = &mut crate::NoClassifier;
            let held = crate::case::resolve_with(problem.case, mesh, facets, none, false).unwrap();
            let result = solve(&problem, &model, &held, 2.0, 1).unwrap();
            // Hooke: stress F / A on 2 x 4 mm, stretch F x / (E A).
            let e = parts.material.youngs_modulus;
            for (p, u) in mesh.nodes.iter().zip(&result[0].displacement) {
                let expected = pull * p[0] / (e * 8.0);
                assert!(
                    (u[0] - expected).abs() < 1e-3 * pull * 4.0 / (e * 8.0),
                    "{off} mm off, at x = {}: {} instead of {expected}",
                    p[0],
                    u[0]
                );
            }
        }
    }
}
