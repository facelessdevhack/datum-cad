//! What an assembled machine is made of, for whoever reads its report: the bodies that move as
//! one, the joints between them and what can still move.

use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult, Transform};
use crate::drag::Drag;
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::span::Span;

/// The parts that move as one, each body and the bodies among themselves in member order: what
/// is bonded, screwed or locked together ([`crate::retention::rigid_clusters`]), and a part in a
/// form-fit pocket or a dovetail with the one it sits in. (Whether it can get out of there is a
/// question of its own: [`crate::retention`].)
pub fn bodies(design: &Design, graph: &AssemblyGraph) -> Vec<Vec<usize>> {
    let of = crate::retention::connector_clusters(design, graph, |c| {
        crate::retention::is_rigid(c.kind)
            || matches!(
                c.kind,
                ConnectorKind::Nested | ConnectorKind::Dovetail { .. }
            )
    });
    let mut out: Vec<Vec<usize>> = Vec::new();
    let mut at: Vec<Option<usize>> = vec![None; of.len()];
    for (member, &first) in of.iter().enumerate() {
        match at[first] {
            Some(body) => out[body].push(member),
            None => {
                at[first] = Some(out.len());
                out.push(vec![member]);
            }
        }
    }
    out
}

/// One joint of the machine.
#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    /// Index into [`Design::mech_joints`].
    pub joint: usize,
    pub component: usize,
    pub kind: MechKind,
    /// The two members, in the order of the joint's call.
    pub members: [usize; 2],
    /// The interface of each side, as `provide` names it.
    pub interfaces: [String; 2],
    /// A point of the joint in the machine as it is emitted (mm), and the direction it turns about
    /// or travels along: `None` for a path, which has none.
    pub point: Option<[f64; 3]>,
    pub axis: Option<[f64; 3]>,
    /// Its coordinate there (mm or radians), a turn as its range counts it. A `rest` has none.
    pub value: Option<f64>,
    pub span: Span,
}

/// The joints of `graph` in the order of the source, a `rest` too; `solved` is the machine as it
/// is emitted.
pub fn joints(design: &Design, graph: &AssemblyGraph, solved: &SolveResult) -> Vec<Joint> {
    let values = crate::motion_check::standing(design, graph, solved);
    let mut out = Vec::new();
    for e in &graph.edges {
        let Some(c) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(joint) = c.kind.mech_joint() else {
            continue;
        };
        let Some(spec) = design.mech_joints.get(joint) else {
            continue;
        };
        let mut frame = world_interface_frame(design, graph, solved, c.a, e.a);
        let name = |iface: usize| {
            let of = design.interfaces.get(iface);
            of.map_or_else(String::new, |i| i.face.name.clone())
        };
        let table = spec.kind.table();
        for (slot, &way) in design.motion_slots(joint).zip(table.motions()) {
            let component = design.motion_ref(slot).component;
            let value = values
                .get(slot)
                .copied()
                .flatten()
                .filter(|_| !table.support);
            let k = if table.support { 2 } else { way.axis() };
            out.push(Joint {
                joint,
                component,
                kind: spec.kind,
                members: [e.a, e.b],
                interfaces: [name(c.a), name(c.b)],
                point: frame.map(|f| f.trans),
                axis: frame
                    .filter(|_| spec.kind.path().is_none())
                    .map(|f| f.rot.map(|r| r[k])),
                value,
                span: spec.span,
            });
            if component + 1 < table.motions().len() && !table.support {
                frame = frame.zip(value).map(|(f, x)| f.compose(&way.transform(x)));
            }
        }
    }
    out.sort_by_key(|j| j.joint);
    out
}

/// How a machine can move.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Freedom {
    /// The ways to move that do not depend on each other.
    pub degrees: usize,
    /// The joints that still move while every drive stands still, each of its own accord.
    pub free: Vec<usize>,
}

/// What `drives` leave free. By the joints alone: a part that nothing keeps in its guide is a
/// question of its own ([`crate::retention`]), and what springs hold in place counts as free.
pub fn freedom(design: &Design, graph: &AssemblyGraph, drives: &[usize]) -> Freedom {
    Drag::with_every_rest(design, graph).map_or_else(Freedom::default, |drag| {
        let mut free = drag.free_beside(drives);
        free.extend(drag.resting());
        free.sort_unstable();
        free.dedup();
        Freedom {
            degrees: drag.rows().len() + drag.resting().len(),
            free,
        }
    })
}

/// The way from one place of a body to another: turned about an axis through the ORIGIN of the
/// machine's frame, then shifted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Displacement {
    pub shift: [f64; 3],
    /// A unit vector whose last component of at least one half is positive (+Z of a body that did
    /// not turn), so that a flat machine turns about +Z, one way with a plus and the other with a
    /// minus.
    pub axis: [f64; 3],
    /// Radians, right-handed about `axis`, in -π..=π.
    pub angle: f64,
}

impl Displacement {
    /// Of a member that stands at `from` in one pose and at `to` in the other.
    pub fn between(from: &Transform, to: &Transform) -> Displacement {
        let d = to.compose(&from.inverse());
        let r = &d.rot;
        // `2 sin θ` along the axis, and `1 + 2 cos θ`.
        let twist = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
        let sine = length(twist) / 2.0;
        let cosine = (r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0;
        let angle = sine.atan2(cosine);
        let axis = if angle < 1e-12 {
            None
        } else if cosine > -0.5 {
            unit(twist)
        } else {
            // Near half a turn the twist vanishes; `R + Rᵀ` is then `2(1 - cos θ) n nᵀ` with
            // `2 cos θ` on the diagonal.
            let column = |k: usize| -> [f64; 3] {
                std::array::from_fn(|i| r[i][k] + r[k][i] - if i == k { 2.0 * cosine } else { 0.0 })
            };
            (0..3)
                .map(column)
                .max_by(|a, b| length(*a).total_cmp(&length(*b)))
                .and_then(unit)
                .map(|n| {
                    let along: f64 = (0..3).map(|i| n[i] * twist[i]).sum();
                    if along < 0.0 {
                        n.map(|x| -x)
                    } else {
                        n
                    }
                })
        };
        let (axis, angle) = match axis {
            None => ([0.0, 0.0, 1.0], 0.0),
            Some(n)
                if n.iter()
                    .rev()
                    .find(|x| x.abs() >= 0.5)
                    .is_some_and(|x| *x < 0.0) =>
            {
                (n.map(|x| -x), -angle)
            }
            Some(n) => (n, angle),
        };
        Displacement {
            shift: d.trans,
            axis,
            angle,
        }
    }

    /// Where a point of the body gets to.
    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let (n, (s, c)) = (self.axis, self.angle.sin_cos());
        let dot: f64 = (0..3).map(|i| n[i] * p[i]).sum();
        std::array::from_fn(|i| {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let cross = n[j] * p[k] - n[k] * p[j];
            c * p[i] + s * cross + (1.0 - c) * dot * n[i] + self.shift[i]
        })
    }
}

fn length(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let l = length(v);
    (l > 0.0).then(|| v.map(|x| x / l))
}

#[cfg(test)]
mod tests;
