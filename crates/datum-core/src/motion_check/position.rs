//! Where a machine stands when it is measured as built, and the motions such a measurement says
//! nothing about.

use super::{drives, Shown};
use crate::assembly::{build_graph, leaf_members, AssemblyGraph};
use crate::ir::{Design, Metric, ShapeId};

/// The most drives one line names.
const NAMED: usize = 4;

/// The emitted assemblies `roots` (each once) that move, with the drives of each.
fn moving<'d>(
    design: &'d Design,
    roots: &[ShapeId],
) -> Vec<(
    ShapeId,
    std::borrow::Cow<'d, Design>,
    AssemblyGraph,
    Vec<usize>,
)> {
    let mut seen = std::collections::BTreeSet::new();
    roots
        .iter()
        .filter(|r| seen.insert(**r))
        .filter_map(|&root| {
            let scoped = crate::joint::scoped_design(design, Some(root));
            let graph = build_graph(&scoped);
            let mut drives: Vec<usize> = drives::motions(&scoped, &graph)
                .into_iter()
                .flat_map(|m| m.drives)
                .collect();
            drives.sort_unstable();
            (!drives.is_empty()).then_some((root, scoped, graph, drives))
        })
        .collect()
}

fn named(design: &Design, joints: &[usize], say: impl Fn(usize) -> String) -> String {
    let form = |j: usize| design.mech_joints[j].kind.form();
    let mut out: Vec<String> = joints
        .iter()
        .take(NAMED)
        .map(|&j| format!("{} #{j} {}", form(j), say(j)))
        .collect();
    if joints.len() > NAMED {
        out.push(format!("{} more", joints.len() - NAMED));
    }
    out.join(", ")
}

/// The coordinate `v` of joint `k` as the source counts it: a turn is read off its frames within
/// ±180°, the source may go on counting past that.
fn as_declared(design: &Design, k: usize, v: f64) -> f64 {
    let Some(joint) = design.mech_joints.get(k).filter(|j| j.kind.is_angular()) else {
        return v;
    };
    let (lo, hi) = joint.range.unwrap_or((v, v));
    let home = crate::mechanism::pose_value(design, k);
    let home = home.first().copied().unwrap_or(0.0);
    let off = |x: f64| ((x < lo - 1e-9 || x > hi + 1e-9), (x - home).abs());
    (-2..=2)
        .map(|n| v + std::f64::consts::TAU * f64::from(n))
        .min_by(|a, b| {
            let ((a_out, a), (b_out, b)) = (off(*a), off(*b));
            a_out.cmp(&b_out).then(a.total_cmp(&b))
        })
        .unwrap_or(v)
}

/// Every `clearance` / `interference` result between parts of a machine that moves says where the
/// machine stood: `as built, with rail #0 at 0.000mm`. `results`: one for each obligation of the
/// design, in their order.
pub fn say_where_measured(
    design: &Design,
    roots: &[ShapeId],
    results: &mut [crate::discharge::ObligationResult],
) {
    let gap = |m: Metric| matches!(m, Metric::Clearance | Metric::Interference);
    let asked = |o: &crate::ir::Obligation| o.predicate.as_ref().is_some_and(|p| gap(p.metric));
    if !design.obligations.iter().any(asked) || design.mech_joints.iter().all(|j| j.range.is_none())
    {
        return;
    }
    let machines: Vec<_> = moving(design, roots)
        .into_iter()
        .map(|(root, scoped, graph, drives)| {
            let base = crate::mechanism::solve_pose(&scoped, &graph, &[]);
            let (solved, _) = crate::assembly::walk_with(&scoped, &graph, &base.coords);
            let at = crate::mechanism::joint_values(&scoped, &graph, &solved);
            let text = named(&scoped, &drives, |j| {
                match at.get(j).and_then(|v| v.as_ref()?.first().copied()) {
                    Some(v) => format!(
                        "at {}",
                        Shown::of(&scoped, j).text(as_declared(&scoped, j, v))
                    ),
                    None => "at an unknown position".into(),
                }
            });
            (leaf_members(design, root), text)
        })
        .collect();
    for (r, o) in results.iter_mut().zip(&design.obligations) {
        let Some(p) = o.predicate.as_ref().filter(|p| gap(p.metric)) else {
            continue;
        };
        let mut places: Vec<&str> = machines
            .iter()
            .filter(|(members, _)| {
                [p.a, p.b].iter().all(|&s| {
                    leaf_members(design, s)
                        .iter()
                        .all(|leaf| members.contains(leaf))
                })
            })
            .map(|(_, text)| text.as_str())
            .collect();
        places.dedup();
        if !places.is_empty() {
            r.detail
                .push_str(&format!("; as built, with {}", places.join("; and with ")));
        }
    }
}

/// The motions of those emitted assemblies that `unswept` holds for: `rail #0 from 0.000mm to
/// 5.000mm`. `None`: there are none.
pub fn motions_text(
    design: &Design,
    roots: &[ShapeId],
    unswept: impl Fn(&Design, &AssemblyGraph) -> bool,
) -> Option<String> {
    if design.mech_joints.iter().all(|j| j.range.is_none()) {
        return None;
    }
    let mut all: Vec<usize> = moving(design, roots)
        .into_iter()
        .filter(|(_, scoped, graph, _)| unswept(scoped, graph))
        .flat_map(|(_, _, _, drives)| drives)
        .collect();
    all.sort_unstable();
    all.dedup();
    (!all.is_empty()).then(|| {
        named(design, &all, |j| {
            let (lo, hi) = design.mech_joints[j].range.unwrap_or_default();
            let shown = Shown::of(design, j);
            format!("from {} to {}", shown.text(lo), shown.text(hi))
        })
    })
}
