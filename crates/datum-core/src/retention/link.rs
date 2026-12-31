//! Local probes of the directions held by a link, in its first mate frame.
use super::{
    rigid_clusters_where, AssemblyGraph, Design, GeometryBackend, Handle, Kind, Status, Transform,
};
use crate::assembly::{walk_with, world_interface_frame, AssemblyEdge, SolveResult};
use crate::basis::Basis;
use crate::ir::Dof;

#[derive(Clone, Debug)]
pub struct LinkTest {
    pub basis: Basis,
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

/// A pair of interior points on the same line certifies an upper bound
/// on travel to a stop. A missed ray never certifies a clear interval.
fn on_line(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    still: Handle,
    centre: [f64; 3],
    axis: [f64; 3],
) -> Option<f64> {
    let point = |x: f64| std::array::from_fn(|i| centre[i] + axis[i] * x);
    let [x, y, z] = centre;
    let [a, b, c] = axis;
    let ray = [[x, y, z, a, b, c]];
    let mut work = 0;
    let mut spans = |h| {
        let hits = super::material_hits(backend, h, &ray, &mut work)?.pop()??;
        Some(super::spans_of(&hits))
    };
    let from = spans(moving)?;
    let to = spans(still)?;
    let mut best = PUSH + 1.;
    let mut next = 0;
    for (lo, hi) in from {
        while to.get(next).is_some_and(|&(x, _)| x < hi - 1e-8) {
            next += 1;
        }
        let Some(&(start, end)) = to.get(next) else {
            break;
        };
        let epsilon = 0.0001_f64.min((hi - lo) * 0.25).min((end - start) * 0.25);
        let travel = start - hi + 2. * epsilon;
        if epsilon <= 1e-6 || travel > PUSH || travel >= best {
            continue;
        }
        let mut inside = |h, x| {
            backend
                .classify_points(h, &[point(x)], 1e-7)
                .ok()
                .is_some_and(|v| v == [crate::geom::PointClass::Inside])
        };
        if inside(moving, hi - epsilon) && inside(still, start + epsilon) {
            best = travel;
        }
    }
    (best <= PUSH).then_some(best)
}

/// A swept solid contains the union over the entire interval, including the start.
/// A withdrawal that adds no common material has no new obstruction.
fn starting_contact(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    still: Handle,
    slide: Option<[f64; 3]>,
) -> Option<(Status, Option<f64>)> {
    let uncertain = Some((Status::Indeterminate, None));
    let mut candidate = None;
    if let Some(axis) = slide {
        if let (Some(a), Some(b)) = (
            backend.collision_mesh(moving),
            backend.collision_mesh(still),
        ) {
            let (m, s) = (a.world_box(), b.world_box());
            let margin = a.mesh.deviation + b.mesh.deviation + 1e-6;
            if (0..3).any(|i| {
                m.max[i] + (PUSH * axis[i]).max(0.) + margin < s.min[i]
                    || m.min[i] + (PUSH * axis[i]).min(0.) - margin > s.max[i]
            }) {
                return Some((Status::Pass, None));
            }
            let centre = std::array::from_fn(|i| 0.5 * (m.min[i] + m.max[i]));
            candidate = on_line(backend, moving, still, centre, axis);
            if let Some(hit) = candidate {
                if let crate::collide::Verdict::Apart(gap) =
                    crate::collide::judge(&a, &b, 0., PUSH + 1.)
                {
                    if hit <= gap + 0.009 {
                        return Some((Status::Fail, Some(hit)));
                    }
                }
            }
        }
    }
    let Ok(gap) = backend.separation(moving, still) else {
        return uncertain;
    };
    if !gap.is_finite() || gap < 0. {
        return uncertain;
    }
    if gap > 0. {
        return candidate
            .filter(|hit| *hit <= gap + 0.009)
            .map(|d| (Status::Fail, Some(d)));
    }
    let Ok(start) = backend.common_volume(moving, still) else {
        return uncertain;
    };
    if !start.is_finite() || start < 0. || (start > 0. && start <= 1e-6) {
        return uncertain;
    }
    let Some(axis) = slide else {
        return if start == 0. { None } else { uncertain };
    };
    let mut added = |travel| -> Option<f64> {
        let mark = backend.arena_mark();
        let value = (|| {
            let swept = backend.swept_volume(moving, axis, travel, 0.).ok()?;
            if !backend.swept_mends(swept).is_empty() {
                return None;
            }
            let all = backend.common_volume(swept, still).ok()?;
            (all.is_finite() && all >= start - 1e-9).then_some(all - start)
        })();
        backend.arena_truncate(mark).ok()?;
        value
    };
    if let Some(hit) = candidate.filter(|_| start == 0.) {
        if hit <= 0.005 || added(hit - 0.005) == Some(0.) {
            return Some((Status::Fail, Some(hit)));
        }
    }
    let Some(volume) = added(PUSH) else {
        return uncertain;
    };
    if volume == 0. {
        return Some((Status::Pass, None));
    }
    if start > 0. || volume <= 1e-6 {
        return uncertain;
    }
    // Bisect the swept prefixes, never the isolated end poses. A flush
    // floor adds no volume, even while the slider passes along it.
    let (mut lo, mut hi) = (0., PUSH);
    for _ in 0..9 {
        let mid = 0.5 * (lo + hi);
        match added(mid) {
            Some(v) if v > 1e-8 => hi = mid,
            Some(_) => lo = mid,
            None => return uncertain,
        }
    }
    Some((Status::Fail, Some(hi)))
}

struct Member {
    solids: Vec<Handle>,
    unknown: bool,
}

fn finished(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Vec<Member> {
    let solved = crate::assembly::solve(design, graph);
    let mut members: Vec<_> = graph
        .parts
        .iter()
        .map(|part| {
            let h = crate::geom::lower_shape_to(design, backend, part.shape)
                .ok()
                .map(|v| v.0);
            Member {
                solids: h.into_iter().collect(),
                unknown: h.is_none(),
            }
        })
        .collect();
    if crate::fitted::pieces(design, graph).next().is_none() {
        return members;
    }
    let world: Vec<_> = members
        .iter()
        .enumerate()
        .map(|(i, m)| located(backend, *m.solids.first()?, solved.placement(i)?))
        .collect();
    let at = (graph, &solved);
    let pieces = crate::fitted::placed(design, at, &world, backend);
    let room = crate::fitted::room::Room::with(&pieces, design, at, &world, backend);
    let mut attach = |owner: usize, h: Option<Handle>| {
        let local = h.and_then(|h| located(backend, h, solved.placement(owner)?.inverse()));
        if let Some(h) = local {
            members[owner].solids.push(h);
        } else {
            members[owner].unknown = true;
        }
    };
    for part in pieces.iter().filter(|p| p.fitted.piece.is_panel_nut()) {
        attach(
            part.fitted.goes_with.member(),
            part.solid.as_ref().ok().copied(),
        );
    }
    for body in room.bodies {
        let owner = body.fitted.goes_with.member();
        let solid = match body.places.as_slice() {
            [one] if body.open.is_none() => one.surely,
            _ => None,
        };
        attach(owner, solid);
    }
    members
}

struct Bodies {
    unknown: bool,
    table: crate::joint_table::JointTable,
    relative: Transform,
    still: Vec<(usize, Handle)>,
    moving: Vec<(usize, Handle)>,
}

impl Bodies {
    fn at(
        design: &Design,
        graph: &AssemblyGraph,
        edge: &AssemblyEdge,
        cluster: &[usize],
        handles: &[Member],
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
            unknown: false,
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
            let place = frame.compose(&pose.placement(i)?);
            bodies.unknown |= handles[i].unknown;
            for &h in &handles[i].solids {
                group.push((i, located(backend, h, place)?));
            }
        }
        Some(bodies)
    }

    fn radius(&self, backend: &mut impl GeometryBackend, axis: [f64; 3]) -> Option<f64> {
        let mut r = 0.0_f64;
        for &(_, h) in &self.moving {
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

    fn push(
        &self,
        backend: &mut impl GeometryBackend,
        i: usize,
        sign: f64,
        support: &super::Support,
    ) -> Option<(f64, Basis)> {
        let axis = self.table.held_axis(&self.relative, i)?;
        let radius = if i < 3 {
            1.0
        } else {
            self.radius(backend, axis)?
        };
        let mut first = f64::INFINITY;
        let mut unknown = self.unknown;
        let mut basis = Basis::Assumed;
        for &(ma, a) in &self.still {
            for &(mb, b) in &self.moving {
                let slide = (i < 3).then(|| axis.map(|v| v * sign));
                let (status, hit) = starting_contact(backend, b, a, slide).unwrap_or_else(|| {
                    crate::insertion::swept_contact(backend, a, (0., PUSH), 1., true, |be, x| {
                        let mut t = Transform::IDENTITY;
                        if i < 3 {
                            t.trans = axis.map(|v| v * sign * x);
                        } else {
                            t = Transform::rotation(axis[0], axis[1], axis[2], sign * x / radius)?;
                        }
                        located(be, b, t)
                    })
                });
                if let Some(distance) = hit {
                    let on = support.bodies([ma, mb]);
                    if distance < first || (distance == first && on < basis) {
                        first = distance;
                        basis = on;
                    }
                } else if status != Status::Pass {
                    unknown = true;
                }
            }
        }
        (first.is_finite() || !unknown).then_some((first, basis))
    }
}

type ProbePose = (String, Option<SolveResult>);

fn samples(design: &Design, graph: &AssemblyGraph) -> (Vec<ProbePose>, usize) {
    use crate::motion_check::drives;
    let axes: Vec<_> = drives::motions(design, graph)
        .into_iter()
        .flat_map(|m| m.drives)
        .filter_map(|slot| {
            let m = design.motion_ref(slot);
            Some((m.joint, m.component, design.motion_coordinate(slot).range?))
        })
        .collect();
    let mut out = Vec::new();
    let mut probe = |positions: Vec<(usize, usize, f64)>| {
        let q = crate::mechanism::solve_pose(design, graph, &positions);
        let pose = q.reached().then(|| walk_with(design, graph, &q.coords).0);
        let at = positions
            .iter()
            .map(|&(j, i, x)| {
                let spec = &design.mech_joints[j];
                let table = spec.kind.table();
                let name = table
                    .motions()
                    .get(i)
                    .map_or(spec.kind.form(), |m| m.name());
                let value = if spec.kind.angular(i) {
                    format!("{:.3}°", x.to_degrees())
                } else {
                    format!("{x:.3} mm")
                };
                format!("{} #{j} {name} at {value}", spec.kind.form())
            })
            .collect::<Vec<_>>()
            .join(", ");
        out.push((at, pose));
    };
    if axes.len() > 1 {
        let corners = 1usize.checked_shl(axes.len() as u32).unwrap_or(usize::MAX);
        for k in 0..33 {
            let pose = axes
                .iter()
                .enumerate()
                .map(|(i, &(j, c, (lo, hi)))| {
                    let t = if k < corners {
                        let bit = if k == 0 { 1 } else { ((k - 1) >> (i % 5)) & 1 };
                        if bit == 0 {
                            lo
                        } else {
                            hi
                        }
                    } else {
                        crate::range_sample::sample(
                            lo,
                            hi,
                            1 + ((k - corners) * (2 * i + 1) + i * 7) % 31,
                            32,
                        )
                    };
                    (j, c, t)
                })
                .collect();
            probe(pose);
        }
    }
    for &(j, c, (lo, hi)) in &axes {
        for k in 0..=32 {
            probe(vec![(j, c, crate::range_sample::sample(lo, hi, k, 32))]);
        }
    }
    if axes.is_empty() {
        out.push((
            "drawn pose".into(),
            Some(crate::assembly::solve(design, graph)),
        ));
    } else if axes.len() > 5 {
        // More than 32 corners cannot all fit in the 33 joint poses.
        out.push((
            "not enough positions for every corner of these ranges".into(),
            None,
        ));
    }
    (out, axes.len())
}

/// One result per held direction, including both senses.
pub fn test_links(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Vec<LinkTest> {
    let support = super::RetentionReport::default().support(design, graph);
    test_links_on(design, graph, backend, &support)
}

pub fn test_links_on(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    support: &super::Support,
) -> Vec<LinkTest> {
    let edges: Vec<_> = graph.edges.iter().filter(|e| matches!(design.connectors[e.connector].kind,Kind::Motions { joint, .. } if design.mech_joints[joint].assumption.is_none())).collect();
    if edges.is_empty() {
        return Vec::new();
    }
    let mark = backend.arena_mark();
    let (poses, drives) = samples(design, graph);
    let handles = finished(design, graph, backend);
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
                basis: Basis::Tested.and(support.bodies([edge.a, edge.b])),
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
                    let play = bodies
                        .as_ref()
                        .and_then(|b| b.push(backend, i, sign, support));
                    let sense = if sign < 0. { "-" } else { "+" };
                    match play {
                        Some((x, on)) if x.is_finite() => {
                            r.play = Some(x.max(r.play.unwrap_or(0.)));
                            r.basis = r.basis.and(on);
                        }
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
                if drives > 1 {
                    r.detail
                        .push_str(&format!(" of {drives} drives, not all combinations"));
                }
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
