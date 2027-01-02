//! Where a machine stands when it is measured as built, and the motions such a measurement says
//! nothing about.

use super::{drives, Shown};
use crate::assembly::{build_graph, leaf_members, AssemblyGraph};
use crate::ir::{Design, Metric, ShapeId};

/// The most drives one line names.
const NAMED: usize = 4;

/// Whether nothing of `design` moves: no joint has a range, and no gears make a train of free ones.
fn stands(design: &Design) -> bool {
    design.gear_drives.is_empty()
        && design
            .mech_joints
            .iter()
            .all(|j| j.coordinates().all(|c| c.range.is_none()))
}

/// The emitted assemblies `roots` (each once) that move, with the drives of each: joints with a range, and the
/// pivots that lead a train of gears without one.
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
            let frees = crate::mechanism::gears::frees(&scoped, &graph);
            drives.extend(frees.iter().map(|f| f.pivot));
            drives.sort_unstable();
            (!drives.is_empty()).then_some((root, scoped, graph, drives))
        })
        .collect()
}

fn named(design: &Design, joints: &[usize], say: impl Fn(usize) -> String) -> String {
    let mut out: Vec<String> = joints
        .iter()
        .take(NAMED)
        .map(|&j| format!("{} {}", design.motion_name(j), say(j)))
        .collect();
    if joints.len() > NAMED {
        out.push(format!("{} more", joints.len() - NAMED));
    }
    out.join(", ")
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
    let asked = |o: &crate::ir::Obligation| !o.always() && o.measurements().any(|p| gap(p.metric));
    if !design.obligations.iter().any(asked) || stands(design) {
        return;
    }
    let machines: Vec<_> = moving(design, roots)
        .into_iter()
        .map(|(root, scoped, graph, drives)| {
            let base = crate::mechanism::solve_pose(&scoped, &graph, &[]);
            let (solved, _) = crate::assembly::walk_with(&scoped, &graph, &base.coords);
            let at = crate::mechanism::joint_values(&scoped, &graph, &solved);
            let text = named(&scoped, &drives, |j| {
                match scoped.motion_ref(j).value(&at) {
                    Some(v) => format!(
                        "at {}",
                        Shown::of(&scoped, j).text(drives::counted(&scoped, j, v))
                    ),
                    None => "at an unknown position".into(),
                }
            });
            (leaf_members(design, root), text)
        })
        .collect();
    for (r, o) in results.iter_mut().zip(&design.obligations) {
        if !asked(o) {
            continue;
        };
        let mut places: Vec<&str> = machines
            .iter()
            .filter(|(members, _)| {
                o.measurements().filter(|p| gap(p.metric)).any(|p| {
                    [p.a, p.b].iter().all(|&s| {
                        leaf_members(design, s)
                            .iter()
                            .all(|leaf| members.contains(leaf))
                    })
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
/// 5.000mm, pivot #3 all the way round`. `None`: there are none.
pub fn motions_text(
    design: &Design,
    roots: &[ShapeId],
    unswept: impl Fn(&Design, &AssemblyGraph) -> bool,
) -> Option<String> {
    if stands(design) {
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
            let shown = Shown::of(design, j);
            match design.motion_coordinate(j).range {
                Some((lo, hi)) => format!("from {} to {}", shown.text(lo), shown.text(hi)),
                None => "all the way round".into(),
            }
        })
    })
}
