//! Local probes of the directions held by a link, in its first mate frame.
use super::{
    rigid_clusters_where, AssemblyGraph, Design, GeometryBackend, Handle, Kind, Status, Transform,
};
use crate::assembly::{walk_with, world_interface_frame, AssemblyEdge, SolveResult};
use crate::ir::Dof;

#[derive(Clone, Debug)]
pub struct LinkTest {
    pub connector: usize,
    pub status: Status,
    pub what: String,
    pub detail: String,
    pub poses: usize,
    /// Upper bound at the sampled poses, in mm at the outside of the moving body.
    pub play: Option<f64>,
}

const PUSH: f64 = 2.0;

fn located(b: &mut impl GeometryBackend, h: Handle, t: Transform) -> Option<Handle> {
    let (axis, angle) = t.axis_angle()?;
    b.locate(h, axis, angle, t.trans).ok()
}

struct Bodies {
    table: crate::joint_table::JointTable,
    relative: Transform,
    still: Vec<Handle>,
    moving: Vec<Handle>,
}

impl Bodies {
    fn at(
        design: &Design,
        graph: &AssemblyGraph,
        edge: &AssemblyEdge,
        cluster: &[usize],
        handles: &[Option<Handle>],
        pose: &SolveResult,
        backend: &mut impl GeometryBackend,
    ) -> Option<Self> {
        let conn = &design.connectors[edge.connector];
        let first = world_interface_frame(design, graph, pose, conn.a, edge.a)?;
        let second = world_interface_frame(design, graph, pose, conn.b, edge.b)?;
        let frame = Transform {
            trans: second.trans,
            ..first
        }
        .inverse();
        let mut bodies = Self {
            table: conn.kind.table(),
            relative: first.inverse().compose(&second),
            still: Vec::new(),
            moving: Vec::new(),
        };
        if cluster[edge.a] == cluster[edge.b] {
            return None;
        }
        for (i, &id) in cluster.iter().enumerate() {
            let group = if id == cluster[edge.a] {
                &mut bodies.still
            } else if id == cluster[edge.b] {
                &mut bodies.moving
            } else {
                continue;
            };
            group.push(located(
                backend,
                handles[i]?,
                frame.compose(&pose.placement(i)?),
            )?);
        }
        Some(bodies)
    }

    fn radius(&self, backend: &mut impl GeometryBackend, axis: [f64; 3]) -> Option<f64> {
        let mut r = 0.0_f64;
        for &h in &self.moving {
            let mesh = backend.collision_mesh(h)?;
            for v in mesh.triangles(&Transform::IDENTITY).into_iter().flatten() {
                let along = v.iter().zip(axis).map(|(x, a)| x * a).sum::<f64>();
                let d = v
                    .iter()
                    .zip(axis)
                    .map(|(x, a)| (x - along * a).powi(2))
                    .sum::<f64>()
                    .sqrt();
                r = r.max(d + mesh.mesh.deviation);
            }
        }
        (r.is_finite() && r > 0.0).then_some(r)
    }

    fn push(&self, backend: &mut impl GeometryBackend, i: usize, sign: f64) -> Option<f64> {
        let axis = self.table.held_axis(&self.relative, i)?;
        let radius = if i < 3 {
            1.0
        } else {
            self.radius(backend, axis)?
        };
        let mut first = f64::INFINITY;
        let mut unknown = false;
        for &a in &self.still {
            for &b in &self.moving {
                let (status, hit) =
                    crate::insertion::swept_contact(backend, a, (0., PUSH), 1., true, |be, x| {
                        let mut t = Transform::IDENTITY;
                        if i < 3 {
                            t.trans = axis.map(|v| v * sign * x);
                        } else {
                            t = Transform::rotation(axis[0], axis[1], axis[2], sign * x / radius)?;
                        }
                        located(be, b, t)
                    });
                if let Some(distance) = hit {
                    first = first.min(distance);
                } else if status != Status::Pass {
                    unknown = true;
                }
            }
        }
        (first.is_finite() || !unknown).then_some(first)
    }
}

fn samples(design: &Design, graph: &AssemblyGraph) -> Vec<(String, Option<SolveResult>)> {
    let mut drives: Vec<_> = crate::motion_check::drives::motions(design, graph)
        .into_iter()
        .flat_map(|m| m.drives.into_iter().map(|j| (j, 0)))
        .collect();
    drives.extend(
        crate::motion_check::drives::additional_drives(design, graph)
            .into_iter()
            .map(|(j, i, _)| (j, i)),
    );
    let mut out = Vec::new();
    for (j, i) in drives {
        let spec = &design.mech_joints[j];
        let Some((lo, hi)) = spec.limit(i).range else {
            continue;
        };
        let table = spec.kind.table();
        let Some(m) = table.motions().get(i) else {
            continue;
        };
        for k in 0..=32 {
            let x = crate::range_sample::sample(lo, hi, k, 32);
            let q = crate::mechanism::solve_pose(design, graph, &[(j, i, x)]);
            let pose = q.reached().then(|| walk_with(design, graph, &q.coords).0);
            let at = if m.angular() {
                format!("{:.3}°", x.to_degrees())
            } else {
                format!("{x:.3} mm")
            };
            out.push((format!("{} {} at {at}", spec.kind.form(), m.name()), pose));
        }
    }
    if out.is_empty() {
        out.push((
            "drawn pose".into(),
            Some(crate::assembly::solve(design, graph)),
        ));
    }
    out
}

/// One result per held direction, including both senses.
pub fn test_links(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Vec<LinkTest> {
    let edges: Vec<_> = graph.edges.iter().filter(|e| matches!(design.connectors[e.connector].kind,Kind::Motions { joint, .. } if design.mech_joints[joint].assumption.is_none())).collect();
    if edges.is_empty() {
        return Vec::new();
    }
    let mark = backend.arena_mark();
    let poses = samples(design, graph);
    let handles: Vec<_> = graph
        .parts
        .iter()
        .map(|part| {
            crate::geom::lower_shape_to(design, backend, part.shape)
                .ok()
                .map(|v| v.0)
        })
        .collect();
    let mut results = Vec::new();
    for edge in edges {
        let connector = edge.connector;
        let conn = &design.connectors[connector];
        let cluster = rigid_clusters_where(design, graph, |e| e.connector != connector);
        let faces = format!(
            "`{}` / `{}`",
            design.interfaces[conn.a].face.name, design.interfaces[conn.b].face.name
        );
        let held = conn.kind.table().held();
        for (i, d) in Dof::ALL
            .into_iter()
            .enumerate()
            .filter(|(_, d)| held.contains(*d))
        {
            let axis = ["x", "y", "z"][i % 3];
            let way = if i < 3 { "along" } else { "about" };
            let mut r = LinkTest {
                connector,
                what: format!("{faces} {way} {axis} ({})", d.name()),
                status: Status::Pass,
                poses: 0,
                play: None,
                detail: String::new(),
            };
            'poses: for (at, pose) in &poses {
                let start = backend.arena_mark();
                let bodies = pose.as_ref().and_then(|pose| {
                    Bodies::at(design, graph, edge, &cluster, &handles, pose, backend)
                });
                r.poses += 1;
                for sign in [-1., 1.] {
                    let play = bodies.as_ref().and_then(|b| b.push(backend, i, sign));
                    let sense = if sign < 0. { "-" } else { "+" };
                    match play {
                        Some(x) if x.is_finite() => r.play = Some(x.max(r.play.unwrap_or(0.))),
                        Some(_) => {
                            r.status = Status::Fail;
                            r.detail = format!("{sense}{axis} at {at}: went 2 mm and met nothing");
                            break;
                        }
                        None => {
                            r.status = Status::Indeterminate;
                            r.detail = format!("{sense}{axis} at {at}: could not measure the push");
                        }
                    }
                }
                if backend.arena_truncate(start).is_err() && r.status == Status::Pass {
                    r.status = Status::Indeterminate;
                    r.detail = "could not finish the measurement".into();
                }
                if r.status == Status::Fail {
                    break 'poses;
                }
            }
            if r.status == Status::Pass {
                let plural = if r.poses == 1 { "" } else { "s" };
                r.detail = format!(
                    "stops after at most {:.3} mm at {} position{plural}",
                    r.play.unwrap_or(0.),
                    r.poses
                );
            }
            results.push(r);
        }
    }
    if backend.arena_truncate(mark).is_err() {
        for r in results.iter_mut().filter(|r| r.status == Status::Pass) {
            r.status = Status::Indeterminate;
            r.detail = "could not finish the measurement".into();
        }
    }
    results
}
