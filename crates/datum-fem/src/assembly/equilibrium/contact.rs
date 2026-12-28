//! Small-sliding face contact.
use super::*;
use std::sync::Arc;

pub(super) struct Map {
    pub nodes: Arc<[usize]>,
    columns: Arc<[usize]>,
    weights: Vec<f64>,
}

impl Map {
    fn new(terms: impl IntoIterator<Item = (u32, f64)>) -> Self {
        let mut weights = BTreeMap::new();
        for (n, w) in terms {
            *weights.entry(n as usize).or_insert(0.0) += w;
        }
        let (nodes, weights): (Vec<_>, Vec<_>) =
            weights.into_iter().filter(|(_, w)| w.abs() > 1e-14).unzip();
        Self {
            nodes: nodes.into(),
            weights,
            columns: Arc::default(),
        }
    }

    pub fn prepare(
        &mut self,
        k: &Csr,
        cache: &mut BTreeMap<Arc<[usize]>, Arc<[usize]>>,
    ) -> Result<(), FemError> {
        if let Some(cols) = cache.get(&self.nodes) {
            self.columns = cols.clone();
            return Ok(());
        }
        let mut offsets = Vec::with_capacity(self.nodes.len().pow(2));
        for &n in self.nodes.iter() {
            let row = k.row(3 * n).0;
            for &m in self.nodes.iter() {
                offsets.push(
                    row.binary_search(&(3 * m))
                        .map_err(|_| solver_error("missing contact node in sparse stiffness"))?,
                );
            }
        }
        self.columns = offsets.into();
        cache.insert(self.nodes.clone(), self.columns.clone());
        Ok(())
    }

    pub fn displacement(&self, u: &[f64]) -> Vec3 {
        let mut v = [0.; 3];
        for (&n, &w) in self.nodes.iter().zip(&self.weights) {
            for d in 0..3 {
                v[d] += w * u[3 * n + d];
            }
        }
        v
    }

    pub fn scatter(&self, law: &Interaction, residual: &mut [f64], tangent: Option<&mut Csr>) {
        for (&n, &a) in self.nodes.iter().zip(&self.weights) {
            for i in 0..3 {
                residual[3 * n + i] += a * law.internal[i];
            }
        }
        let Some(k) = tangent else {
            return;
        };
        if law.tangent.iter().flatten().all(|v| *v == 0.) {
            return;
        }
        for ((&n, &a), columns) in self
            .nodes
            .iter()
            .zip(&self.weights)
            .zip(self.columns.chunks_exact(self.nodes.len()))
        {
            let r = 3 * n;
            for (&at, &b) in columns.iter().zip(&self.weights) {
                for i in 0..3 {
                    let ix = k.ptr[r + i] + at;
                    for j in 0..3 {
                        k.val[ix + j] += a * b * law.tangent[i][j];
                    }
                }
            }
        }
    }
}

pub(super) struct Interaction {
    internal: Vec3,
    tangent: [[f64; 3]; 3],
}

impl Interaction {
    pub fn axial(axis: Vec3, force: f64, kn: f64, kt: f64) -> Self {
        Self {
            internal: scale(axis, force),
            tangent: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    (kn - kt) * axis[i] * axis[j] + if i == j { kt } else { 0.0 }
                })
            }),
        }
    }
}

pub(super) struct ContactPoint {
    pub map: Map,
    normal: Vec3,
    initial_gap: f64,
    penalty: f64,
    area: f64,
    friction: f64,
    pub face: (u32, u8),
}

impl ContactPoint {
    pub fn pressure(&self, v: Vec3) -> f64 {
        (-self.penalty * (self.initial_gap + dot(v, self.normal))).max(0.0)
    }

    pub fn response(&self, v: Vec3, history: Vec3) -> (Interaction, Vec3) {
        let dn = dot(v, self.normal);
        let tang = sub(v, scale(self.normal, dn));
        let p = self.pressure(v);
        if self.initial_gap + dn > 1e-12 {
            return (Interaction::axial(self.normal, 0., 0., 0.), tang);
        }
        let kt = self.penalty * STICK_SLOPE_FRACTION;
        let elastic = sub(tang, history);
        let slip = norm(elastic);
        let limit = self.friction * p;
        let sliding = kt * slip > limit && slip > 0.;
        let secant = if sliding {
            limit / slip
        } else if self.friction > 0.0 {
            kt
        } else {
            0.0
        };
        let shear = scale(elastic, secant);
        let mut law = Interaction::axial(
            self.normal,
            -p * self.area,
            self.area * self.penalty,
            self.area * secant,
        );
        law.internal = add(law.internal, scale(shear, self.area));
        if sliding {
            let dir = scale(elastic, 1.0 / slip);
            for i in 0..3 {
                for j in 0..3 {
                    law.tangent[i][j] -= self.area * secant * dir[i] * dir[j];
                }
            }
        }
        (law, sub(tang, scale(shear, 1.0 / kt)))
    }
}

/// Integrate over the intersection of each facing pair.
pub(super) fn points(
    model: &Model,
    problem: &AssemblyProblem<'_>,
    h: f64,
) -> Result<Vec<ContactPoint>, FemError> {
    use fieldcraft_fem::{
        contact::{bounds, Grid},
        mortar,
    };
    let mut points = Vec::new();
    let InterfaceModel::Contact { friction } = problem.interface else {
        return Ok(points);
    };
    let d = problem.contact_distance;
    let coords = &model.mesh.nodes;
    for interface in model.interfaces.iter().filter(|i| !i.tied) {
        let masters: Vec<_> = interface
            .master
            .iter()
            .map(|&k| {
                let f = &model.facets[k];
                let xyz = f.nodes.map(|n| coords[n as usize]);
                (f, xyz, bounds(&xyz, 0.0))
            })
            .collect();
        let grid = Grid::new(
            &masters.iter().map(|m| m.2).collect::<Vec<_>>(),
            masters.len().saturating_mul(8).max(1),
        );
        let e = problem.bodies[interface.a]
            .material
            .youngs_modulus
            .min(problem.bodies[interface.b].material.youngs_modulus);
        let penalty = PENALTY_FACTOR * e / h;
        let mut candidates = Vec::new();
        for (index, &s) in interface.slave.iter().enumerate() {
            if index % 64 == 0 {
                fieldcraft_model::progress::check().map_err(solver_error)?;
            }
            let sf = &model.facets[s];
            let side = model
                .mesh
                .facet_face_number(sf)
                .ok_or_else(|| solver_error("unknown tet face in contact"))?;
            let sx = sf.nodes.map(|n| coords[n as usize]);
            let box_s = bounds(&sx, 2. * d);
            grid.candidates_in(&box_s, &mut candidates);
            for &candidate in &candidates {
                let (mf, mx, box_m) = &masters[candidate as usize];
                if dot(mf.normal, sf.normal) > -OPPOSED_COS
                    || (0..3).any(|k| box_s[0][k] > box_m[1][k] || box_m[0][k] > box_s[1][k])
                {
                    continue;
                }
                let nodes: Arc<[usize]> = sf
                    .nodes
                    .into_iter()
                    .chain(mf.nodes)
                    .map(|n| n as usize)
                    .collect();
                let mut sample = |sw: [f64; 6], mw: [f64; 6], normal: Vec3, gap: f64, area: f64| {
                    if gap.abs() > 2. * d || area <= 1e-14 * sf.area {
                        return;
                    }
                    points.push(ContactPoint {
                        map: Map {
                            nodes: nodes.clone(),
                            weights: sw.into_iter().chain(mw.map(|w| -w)).collect(),
                            columns: Arc::default(),
                        },
                        normal,
                        initial_gap: gap,
                        penalty,
                        friction,
                        area,
                        face: (sf.element + 1, side),
                    });
                };
                if straight(&sx) && straight(mx) {
                    mortar::integrate(&sx[..3], &mx[..3], |p| {
                        let sw = tri6_weights([p.secondary[0], p.secondary[1], p.secondary[2]]);
                        let mw = tri6_weights([p.main[0], p.main[1], p.main[2]]);
                        sample(sw, mw, scale(p.normal, -1.), p.gap(), p.weight);
                    })
                    .ok_or_else(|| solver_error("degenerate triangle in contact integration"))?;
                } else {
                    mortar::integrate_faces(&sx, mx, |p| {
                        let sw = std::array::from_fn(|i| p.secondary[i]);
                        let mw = std::array::from_fn(|i| p.main[i]);
                        sample(sw, mw, scale(p.normal, -1.), p.gap(), p.weight);
                    })
                    .ok_or_else(|| solver_error("degenerate curved face in contact integration"))?;
                }
            }
        }
    }
    Ok(points)
}

fn straight(x: &[Vec3; 6]) -> bool {
    (0..3).all(|i| norm(sub(x[i + 3], scale(add(x[i], x[(i + 1) % 3]), 0.5))) <= 1e-10)
}

pub(super) struct Bolt {
    pub map: Map,
    pub axis_vector: Vec3,
    pub preload: f64,
    pub stiffness: f64,
    pub fastener: usize,
    pub linear: bool,
}

impl Bolt {
    pub fn rest_after_tightening(&self, u: &[f64], rest: f64) -> f64 {
        if self.preload > 0.0 {
            norm(add(self.axis_vector, self.map.displacement(u))) - self.preload / self.stiffness
        } else {
            rest
        }
    }

    pub fn force(&self, u: &[f64], preloading: bool, fraction: f64, rest: f64) -> (f64, Vec3, f64) {
        if self.linear {
            let len = norm(self.axis_vector);
            let axis = scale(self.axis_vector, 1.0 / len);
            let extension = dot(axis, self.map.displacement(u));
            return (self.stiffness * extension, axis, len);
        }
        let delta = add(self.axis_vector, self.map.displacement(u));
        let l = norm(delta);
        let f = if preloading && self.preload > 0. {
            fraction * self.preload
        } else {
            self.stiffness * (l - rest)
        };
        (f, scale(delta, 1. / l), l)
    }
}

fn bearing(model: &Model, facets: &[usize], sign: f64) -> Vec<(u32, f64)> {
    let area: f64 = facets.iter().map(|&k| model.facets[k].area).sum();
    facets
        .iter()
        .flat_map(|&k| {
            let f = &model.facets[k];
            let w = sign * f.area / (3.0 * area);
            f.nodes[3..].iter().map(move |&n| (n, w))
        })
        .collect()
}

pub(super) fn bolts(model: &Model, problem: &AssemblyProblem<'_>) -> Result<Vec<Bolt>, FemError> {
    let mut bolts = Vec::new();
    for (j, (f, p)) in problem.fasteners.iter().zip(&model.fasteners).enumerate() {
        let FastenerKind::Bolt { stiffness, .. } = f.kind else {
            continue;
        };
        let (a, b) = bolt_points(f).ok_or_else(|| solver_error("bolt endpoints missing"))?;
        let map = Map::new(
            bearing(model, &p.zone_a, -1.)
                .into_iter()
                .chain(bearing(model, &p.zone_b, 1.)),
        );
        bolts.push(Bolt {
            map,
            axis_vector: sub(b, a),
            preload: bolt_preload(problem, f),
            stiffness,
            fastener: j,
            linear: matches!(problem.interface, InterfaceModel::Tied),
        });
    }
    Ok(bolts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tied_bolt_transverse_motion_does_not_report_axial_force() {
        let model = Model {
            bodies: vec![],
            mesh: TetMesh {
                nodes: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
                elements: vec![],
            },
            facets: vec![],
            facet_body: vec![],
            interfaces: vec![],
            fasteners: vec![],
        };
        let problem = AssemblyProblem {
            bodies: vec![],
            case: &crate::case::LoadCase::new("transverse"),
            interface: InterfaceModel::Tied,
            bonded: vec![],
            joined: vec![],
            fasteners: vec![],
            contact_distance: 0.3,
        };
        let resolved = ResolvedCase {
            fixed: vec![true, false],
            fixture_facets: vec![],
            nodal_forces: vec![],
            fixtures: vec![],
            forces: vec![],
            selections: vec![],
        };
        let mut system = System::new(&model, &problem, &resolved, 1.0).unwrap();
        system.bolts.push(Bolt {
            map: Map::new([(0, -1.0), (1, 1.0)]),
            axis_vector: [10.0, 0.0, 0.0],
            preload: 0.0,
            stiffness: 100.0,
            fastener: 0,
            linear: true,
        });
        let state = State {
            q: system.reduce.restrict(&[0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
            slip: vec![],
        };
        let stage = StageLoad {
            thermal: 1.0,
            external: 1.0,
            preloading: false,
        };
        let result = system.result(&state, stage, &[10.0], 1).unwrap();
        assert_eq!(result.bolt_force, [Some(0.0)]);
    }

    #[test]
    fn tightening_only_changes_the_rest_length_of_preloaded_bolts() {
        let passive = Bolt {
            map: Map::new([(0, -1.0), (1, 1.0)]),
            axis_vector: [10.0, 0.0, 0.0],
            preload: 0.0,
            stiffness: 100.0,
            fastener: 0,
            linear: false,
        };
        let active = Bolt {
            preload: 30.0,
            fastener: 1,
            map: Map::new([(0, -1.0), (1, 1.0)]),
            ..passive
        };
        let u = [0.0, 0.0, 0.0, 0.125, 0.0, 0.0];
        let rest = norm(passive.axis_vector);
        for (bolt, expected_force) in [(&passive, 12.5), (&active, 30.0)] {
            let tightening_force = bolt.force(&u, true, 1.0, rest).0;
            let rest_after_tightening = bolt.rest_after_tightening(&u, rest);
            let service_force = bolt.force(&u, false, 1.0, rest_after_tightening).0;
            assert_eq!(tightening_force, expected_force);
            assert!(
                (service_force - expected_force).abs() < 1e-10,
                "{service_force} != {expected_force}"
            );
        }
    }

    #[test]
    fn opening_releases_sliding_and_closing_restarts_stick() {
        let p = ContactPoint {
            map: Map::new([(0, 1.0), (1, -1.0)]),
            normal: [0., 0., 1.],
            initial_gap: 0.,
            penalty: 1000.,
            area: 2.,
            friction: 0.3,
            face: (1, 1),
        };
        let (stick, history) = p.response([0.01, 0., -0.01], [0.; 3]);
        assert_eq!(stick.internal, [2., 0., -20.]);
        assert_eq!(history, [0.; 3]);
        let (slid, history) = p.response([0.05, 0., -0.01], history);
        assert_eq!(slid.internal, [6., 0., -20.]);
        assert!((history[0] - 0.02).abs() < 1e-12);
        let (open, history) = p.response([0.08, 0., 0.01], history);
        assert_eq!(open.internal, [0.; 3]);
        let (closed, _) = p.response([0.08, 0., -0.01], history);
        assert_eq!(closed.internal, [0., 0., -20.]);
    }

    #[test]
    fn virtual_work_matches_the_nodal_forces_on_both_faces() {
        let map = Map::new([(1, 0.3), (2, 0.7), (3, -1.0)]);
        let law = Interaction::axial([0., 0., 1.], 7.0, 12.0, 0.0);
        let u = [0., 0., 0., 0., 0., 5., 0., 0., 2., 0., 0., -1.];
        let mut f = [0.; 12];
        map.scatter(&law, &mut f, None);
        let work: f64 = f.iter().zip(u).map(|(f, u)| f * u).sum();
        assert!((work - dot(law.internal, map.displacement(&u))).abs() < 1e-12);
        assert!(f.iter().sum::<f64>().abs() < 1e-12);
    }

    #[test]
    fn a_contact_force_and_its_opposite_cancel_in_force_and_moment() {
        use crate::assembly::tests::{block, bodies, Parts};
        // A 3 x 3 mm face on a 7 x 5 mm one, their meshes unrelated.
        let mut model = bodies(vec![
            block([-2.0, -1.0, -2.0], [7.0, 5.0, 2.0], [3, 2, 1]),
            block([0.0; 3], [3.0, 3.0, 1.0], [2, 2, 1]),
        ]);
        let parts = Parts::new(crate::case::LoadCase::new("press"));
        let problem = parts.problem(2, InterfaceModel::Contact { friction: 0.3 });
        let no_thread = vec![false; model.facets.len()];
        find_interfaces(&problem, &mut model, &no_thread);
        let mut u = vec![0.0; 3 * model.mesh.nodes.len()];
        let upper = model.bodies[1].node_off;
        for (n, p) in model.mesh.nodes.iter().enumerate().skip(upper) {
            u[3 * n] = 0.02 + 0.003 * p[1];
            u[3 * n + 2] = -0.01 - 0.002 * p[0];
        }
        let mut nodal = vec![0.0; u.len()];
        for point in points(&model, &problem, 1.0).unwrap() {
            let (law, _) = point.response(point.map.displacement(&u), [0.0; 3]);
            point.map.scatter(&law, &mut nodal, None);
        }
        let on = |nodes: std::ops::Range<usize>| {
            let mut sum = [[0.0; 3]; 2];
            for n in nodes {
                let f = [nodal[3 * n], nodal[3 * n + 1], nodal[3 * n + 2]];
                sum[0] = add(sum[0], f);
                sum[1] = add(sum[1], crate::geom::cross(model.mesh.nodes[n], f));
            }
            sum
        };
        let (lower, upper) = (on(0..upper), on(upper..model.mesh.nodes.len()));
        for (what, a, b) in [
            ("force", lower[0], upper[0]),
            ("moment", lower[1], upper[1]),
        ] {
            assert!(
                norm(a) > 100.0 && norm(add(a, b)) < 1e-9 * norm(a),
                "a joint makes or swallows a {what}: {a:?} on one part, {b:?} on the other"
            );
        }
    }

    #[test]
    fn the_preload_reported_is_the_force_the_parts_carry_not_the_target() {
        use crate::assembly::tests::{bolted_bars, Parts};
        let parts = Parts::new(crate::case::LoadCase::new("tighten"));
        let (model, bolt) = bolted_bars();
        assert_eq!(bolt.preload, 30.0);
        let mut problem = parts.problem(2, InterfaceModel::Contact { friction: 0.3 });
        problem.fasteners.push(bolt);
        let resolved = ResolvedCase {
            fixed: model
                .mesh
                .nodes
                .iter()
                .map(|p| p[0] % 24.0 == 0.0)
                .collect(),
            fixture_facets: vec![],
            nodal_forces: vec![],
            fixtures: vec![],
            forces: vec![],
            selections: vec![],
        };
        let system = System::new(&model, &problem, &resolved, 1.0).unwrap();
        let stage = StageLoad {
            thermal: 1.0,
            external: 0.0,
            preloading: true,
        };
        for carried in [0.0, 12.0, 30.0] {
            // Both 2 x 2 mm bars stretched by that force: N x / (E A) from their clamped ends.
            let strain = carried / (parts.material.youngs_modulus * 4.0);
            let stretched = |x: f64| strain * if x <= 10.0 { x } else { x - 24.0 };
            let u: Vec<f64> = model
                .mesh
                .nodes
                .iter()
                .flat_map(|p| [stretched(p[0]), 0.0, 0.0])
                .collect();
            let state = State {
                q: system.reduce.restrict(&u),
                slip: vec![],
            };
            let result = system.result(&state, stage, &[4.0], 1).unwrap();
            let reported = result.bolt_force[0].unwrap();
            assert!(
                (reported - carried).abs() < 1e-6,
                "the parts carry {carried} N of a 30 N preload, {reported} N reported"
            );
        }
    }

    #[test]
    fn a_sliding_contact_resists_with_friction_times_pressure_in_every_direction() {
        let (area, friction, penalty) = (2.0, 0.3, 1000.0);
        // A flat joint and one whose normal lies along no axis, each with two directions in it.
        let r = [2.0_f64, 3.0, 6.0].map(|k| k.sqrt().recip());
        let tilted = [[r[1]; 3], [r[0], -r[0], 0.0], [r[2], r[2], -2.0 * r[2]]];
        for [normal, s, t] in [[[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]], tilted] {
            let p = ContactPoint {
                map: Map::new([(0, 1.0), (1, -1.0)]),
                normal,
                initial_gap: 0.,
                penalty,
                area,
                friction,
                face: (1, 1),
            };
            let force = |v: Vec3| p.response(v, [0.0; 3]).0.internal;
            for (depth, degrees) in [(0.01, 0.0_f64), (0.01, 70.0), (0.03, 200.0)] {
                let (sin, cos) = degrees.to_radians().sin_cos();
                let along = add(scale(s, cos), scale(t, sin));
                let v = add(scale(along, 0.5), scale(normal, -depth));
                let f = force(v);
                // Coulomb: the normal force, and friction x normal force along the slip.
                let press = penalty * depth * area;
                let expected = add(scale(normal, -press), scale(along, friction * press));
                assert!(
                    norm(sub(f, expected)) < 1e-9,
                    "slipping at {degrees} degrees on a face with normal {normal:?}: {f:?} N \
                     instead of {expected:?} N"
                );
                // The solver's tangent against differences of the force at constant pressure.
                let tangent = p.response(v, [0.0; 3]).0.tangent;
                for direction in [s, t] {
                    let step = scale(direction, 1e-6);
                    let (more, less) = (force(add(v, step)), force(sub(v, step)));
                    for i in 0..3 {
                        let slope = (more[i] - less[i]) / 2e-6;
                        let used = dot(tangent[i], direction);
                        assert!(
                            (used - slope).abs() < 1e-3,
                            "a sliding joint does not settle: slope {slope}, the solver uses {used}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_post_on_a_plate_is_in_contact_with_its_whole_area_in_either_order() {
        use crate::assembly::tests::{block, bodies, Parts};
        let parts = Parts::new(crate::case::LoadCase::new("press"));
        let problem = parts.problem(2, InterfaceModel::Contact { friction: 0.3 });
        for (width, cells) in [(10.0, 3), (4.0, 2), (2.0, 1), (0.5, 1)] {
            for plate_cells in [2, 5, 13] {
                let plate = block([0.0; 3], [40.0, 40.0, 5.0], [plate_cells, plate_cells, 1]);
                let post = block([13.0, 17.0, 5.0], [width, width, 10.0], [cells, cells, 2]);
                for meshes in [vec![plate.clone(), post.clone()], vec![post, plate]] {
                    let mut model = bodies(meshes);
                    let no_thread = vec![false; model.facets.len()];
                    find_interfaces(&problem, &mut model, &no_thread);
                    let points = points(&model, &problem, 1.0).unwrap();
                    let area: f64 = points.iter().map(|p| p.area).sum();
                    assert!(
                        (area - width * width).abs() < 1e-6,
                        "a post of {width} mm on a plate of {plate_cells} elements: {area} mm²"
                    );
                }
            }
        }
    }
}
