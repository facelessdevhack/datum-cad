//! Connect the rigid path search to assembly states and their existing mates.

use super::bench::{Piece, Workbench};
use super::rigid_path::{self, JointTrial, Solid};
use super::threading::Threading;
use super::{
    BBox, GeometryBackend, Judge, LocatedGeom, PathJoint, RigidPath, RigidWaypoint, Shares,
    Subassembly,
};
use crate::assembly::SolveResult;
use crate::discharge::Status;
use crate::ir::ConnectorKind;
use std::collections::BTreeMap;

pub(super) fn plain(geom: &LocatedGeom<'_>, m: usize) -> bool {
    matches!(geom.motions.get(m), Some(super::JointMotion::Straight))
        && geom.extra.get(m).is_some_and(|x| {
            !x.unbuilt
                && x.carved_self.is_none()
                && x.partners.is_empty()
                && x.press.is_empty()
                && x.locked_by.is_empty()
        })
}

/// The spring and rigid solvers use the same path scene after they have found
/// the moving members and verified any required joint-specific lead.
pub(super) fn solids(
    geom: &LocatedGeom<'_>,
    members: impl IntoIterator<Item = usize>,
) -> Option<Vec<Solid>> {
    members
        .into_iter()
        .map(|m| Some((geom.handles[m], geom.sboxes[m]?)))
        .collect()
}

pub(super) fn remaining<'a>(
    present: &'a [bool],
    except: &'a [usize],
) -> impl Iterator<Item = usize> + 'a {
    present
        .iter()
        .enumerate()
        .filter(|&(m, p)| *p && !except.contains(&m))
        .map(|(m, _)| m)
}

/// Whether the members `group` may leave the state `present` along a path, with what goes along.
pub(super) fn free_to_remove(geom: &LocatedGeom<'_>, present: &[bool], group: &[usize]) -> bool {
    let load = group.iter().flat_map(|&m| geom.along(m, present));
    let moving: Vec<usize> = group.iter().copied().chain(load).collect();
    group
        .iter()
        .all(|&m| plain(geom, m) && !geom.aboard.turns(m, present))
        && !geom.moves_the_place(moving.iter().copied())
        && geom
            .graph
            .edges
            .iter()
            .filter(|e| {
                present[e.a]
                    && present[e.b]
                    && (moving.contains(&e.a) != moving.contains(&e.b))
                    && !geom.unfastened(e, present)
            })
            .all(|e| {
                let c = &geom.design.connectors[e.connector];
                super::both_ways_kind(c.kind)
                    && !matches!(
                        c.kind,
                        ConnectorKind::Screw { .. }
                            | ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                            | ConnectorKind::PanelMount
                    )
                    && crate::assembly::connector_is_located(geom.design, c)
            })
}

fn has_missing_attachment(geom: &LocatedGeom<'_>, present: &[bool], member: usize) -> bool {
    geom.graph.edges.iter().any(|e| {
        geom.design.connectors[e.connector].kind == ConnectorKind::Attach
            && ((e.a == member && !present[e.b]) || (e.b == member && !present[e.a]))
    })
}

/// The parts in the state `present` that are fastened together, but for what only `base` holds
/// together: that is the member that stays.
pub(super) fn components(geom: &LocatedGeom<'_>, present: &[bool], base: usize) -> Vec<Vec<usize>> {
    let mut groups = BTreeMap::<usize, Vec<usize>>::new();
    let mut labels: Vec<_> = (0..present.len()).collect();
    for e in &geom.graph.edges {
        // (What is on the base stays with that, and holds nothing else together.)
        let fastened = geom.fastened(e, present);
        let Some(parts) = fastened.filter(|parts| !parts.contains(&base)) else {
            continue;
        };
        let [a, b] = parts.map(|m| labels[m]);
        if a != b {
            for id in &mut labels {
                if *id == b {
                    *id = a;
                }
            }
        }
    }
    // (What is aboard a part goes along with it.)
    for (m, &here) in present.iter().enumerate() {
        if here && !geom.aboard.goes_along(m) {
            groups.entry(labels[m]).or_default().push(m);
        }
    }
    groups.into_values().collect()
}

/// One step out of the machine: a part, or a group that is put together on the bench first.
pub(super) struct Removal {
    /// The hardware that holds it to what stays, which leaves first: `(item, way)`.
    pub first: Vec<(usize, usize)>,
    pub base: usize,
    /// From the last mounted bench piece to the first, followed by the base separately.
    pub bench: Vec<Piece>,
    /// The base's way out: along this path, or along a `rail_along`'s ([`Removal::threadings`]).
    pub path: Option<RigidPath>,
    /// Of the base, and of the bench pieces that were threaded onto the others.
    pub threadings: Vec<(usize, Threading)>,
    /// The parts a threading leaves behind with nothing that holds them.
    pub left: Vec<usize>,
}

impl Removal {
    /// The group that leaves as one, its base first: `None` for a part alone.
    pub(super) fn group(&self) -> Option<Subassembly> {
        let members = self.bench.iter().rev().filter_map(|p| match p {
            Piece::Member(m, _) => Some(*m),
            Piece::Hardware(..) => None,
        });
        (!self.bench.is_empty()).then(|| Subassembly {
            members: std::iter::once(self.base).chain(members).collect(),
            axis: [0.0; 3],
            ..Default::default()
        })
    }
}

/// Parts that may leave, the hardware that leaves before them (`(item, way)`), and the state without that.
pub(super) type Loosened = (Vec<usize>, Vec<(usize, usize)>, Vec<bool>);

/// How the search for a path with turns ended without one.
#[derive(Clone, PartialEq)]
pub(super) enum NoPath {
    /// None was found, and where only a measurement was missing there may be one: what.
    NotMeasured(String),
    NotSearched,
    NoneFound,
    LimitReached,
    /// A group has a way out, but its parts cannot be put together first.
    NotOnTheBench,
}

/// How many stuck parts and groups are searched for a path with turns.
const MAX_GROUPS: usize = 16;

struct Blocker {
    motion: PathJoint,
    anchor: usize,
    limits: (f64, f64),
}

pub(super) struct RigidAssembly<'a, 'g> {
    pub geom: &'a LocatedGeom<'g>,
    pub solved: &'a SolveResult,
    /// The member that stays whatever leaves: the ground, or the base of a group on the bench.
    pub base: usize,
    /// What is in: the members, then the hardware.
    pub present: &'a [bool],
    /// The members earlier maneuvers moved off their seated poses.
    pub moved: &'a [bool],
    /// Only these parts, and the groups with one of them. `None`: all.
    pub only: Option<&'a [usize]>,
}

impl RigidAssembly<'_, '_> {
    /// The parts, and the parts fastened together, that may leave from their place.
    pub(super) fn groups(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
    ) -> Vec<Loosened> {
        let geom = self.geom;
        let steps = geom.steps(self.present);
        let collide = match steps[..] == [self.base] {
            true => Vec::new(),
            false => geom.colliding(backend, self.present),
        };
        steps
            .into_iter()
            .map(|m| vec![m])
            .chain(
                components(geom, self.present, self.base)
                    .into_iter()
                    .filter(|g| g.len() > 1 && !g.contains(&self.base)),
            )
            .filter(|g| g[..] != [self.base])
            .filter(|g| {
                let only = self.only;
                only.is_none_or(|only| g.iter().any(|m| only.contains(m)))
            })
            .filter(|g| !geom.ends_in_another(&collide, g))
            // A path's offsets are measured from the seated pose.
            .filter(|g| !g.iter().any(|&m| self.moved[m]))
            .filter_map(|g| {
                let (first, present) = self.unfasten(judge, backend, &g)?;
                free_to_remove(geom, &present, &g).then_some((g, first, present))
            })
            .collect()
    }

    /// `group` with what goes along with it (`unit`) out along `path`, after the hardware `first`. `None`: its parts cannot be
    /// put together on the bench.
    pub(super) fn put_together(
        &self,
        backend: &mut impl GeometryBackend,
        (group, unit): (&[usize], &[usize]),
        first: &[(usize, usize)],
        path: RigidPath,
    ) -> Option<Removal> {
        let base = super::group_base(self.geom, group);
        let mut bench = Workbench::new(self.geom, base, unit, Vec::new());
        bench.take_apart(backend).then(|| Removal {
            first: first.to_vec(),
            base,
            bench: bench.off,
            path: Some(path),
            threadings: Vec::new(),
            left: Vec::new(),
        })
    }

    /// The first certified removal, or how the search for one ended.
    pub(super) fn withdraw(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
    ) -> Result<Removal, NoPath> {
        let geom = self.geom;
        let groups = self.groups(judge, backend);
        if groups.is_empty() {
            return Err(NoPath::NotSearched);
        }
        // Each has a work limit of its own: what one spends must not decide, by the order of
        // the parts, whether another is found.
        let slow = crate::mechanism::gears::crossed(geom.design, geom.graph);
        let slow: Vec<_> = slow.iter().map(|w| w.map(|m| geom.handles[m])).collect();
        let budgets: Vec<_> = groups
            .iter()
            .take(MAX_GROUPS)
            .map(|_| {
                rigid_path::Budget::one_of(groups.len().min(MAX_GROUPS)).with_slow(slow.clone())
            })
            .collect();
        let turned: Vec<_> = budgets.iter().map(rigid_path::Budget::same).collect();
        let displaced = self.moved.contains(&true);
        let mut not_on_the_bench = false;
        let unmeasured = Default::default();
        // Try cheap poses first. Add nearby joint coordinates before spending
        // the wider search's budget on any one choice of moving bodies.
        for (count, seed_only) in [
            (0, true),
            (1, true),
            (2, true),
            (0, false),
            (1, false),
            (2, false),
        ] {
            for (((group, first, present), budget), turned) in
                groups.iter().zip(&budgets).zip(&turned)
            {
                if budget.spent() {
                    continue;
                }
                let unit = geom.with_hardware(group, present);
                let Some(moving) = solids(geom, unit.iter().copied()) else {
                    continue;
                };
                let Some(pivot) = rigid_path::center(&moving) else {
                    continue;
                };
                let axes = super::group_axes(geom, group);
                let joints = if count == 0 {
                    Vec::new()
                } else {
                    if displaced {
                        break;
                    }
                    self.joints(group)
                };
                let combinations = match count {
                    0 => vec![vec![]],
                    1 => joints.iter().map(|j| vec![j]).collect(),
                    _ => joints
                        .iter()
                        .enumerate()
                        .flat_map(|(i, a)| {
                            joints[i + 1..]
                                .iter()
                                .filter(move |b| {
                                    !a.motion.members.contains(&b.anchor)
                                        && !b.motion.members.contains(&a.anchor)
                                })
                                .map(move |b| vec![a, b])
                        })
                        .collect(),
                };
                for blockers in combinations {
                    let mut excluded = unit.clone();
                    let joint_solids: Option<Vec<_>> = blockers
                        .iter()
                        .map(|j| {
                            let unit = geom.with_hardware(&j.motion.members, present);
                            let bodies = solids(geom, unit.iter().copied())?;
                            excluded.extend(unit);
                            Some(bodies)
                        })
                        .collect();
                    let Some(joint_solids) = joint_solids else {
                        continue;
                    };
                    let joint_data: Vec<_> = blockers
                        .iter()
                        .zip(&joint_solids)
                        .map(|(j, bodies)| JointTrial {
                            motion: &j.motion,
                            limits: j.limits,
                            bodies,
                        })
                        .collect();
                    let Some(fixed) = solids(geom, remaining(present, &excluded)) else {
                        continue;
                    };
                    let search = rigid_path::Search {
                        moving: &moving,
                        fixed: &fixed,
                        shares: &|m, o| geom.shares_of(m, o),
                        envelopes: &[],
                        joints: &joint_data,
                        pivot,
                        preferred: &axes,
                        budget,
                        turned: (count == 0).then_some(turned),
                        unmeasured: &unmeasured,
                    };
                    let began = std::time::Instant::now();
                    let path = search.find(backend, RigidWaypoint::default(), false, seed_only);
                    if path.is_some() || began.elapsed().as_secs_f64() >= 1.0 {
                        crate::ride_assembly::note(
                            &format!(
                                "  structure: rigid path for {} with {count} moving joints ({})",
                                super::member_list(group),
                                if path.is_some() {
                                    "certified"
                                } else {
                                    "unverified"
                                }
                            ),
                            began,
                        );
                    }
                    let Some(path) = path else {
                        continue;
                    };
                    let removal = self.put_together(backend, (group, &unit), first, path);
                    if let Some(removal) = removal {
                        return Ok(removal);
                    }
                    not_on_the_bench = true;
                }
            }
        }
        Err(if let Some(what) = self::unmeasured(geom, &unmeasured) {
            NoPath::NotMeasured(what)
        } else if not_on_the_bench {
            NoPath::NotOnTheBench
        } else if groups.len() > MAX_GROUPS || budgets.iter().any(|b| b.spent()) {
            NoPath::LimitReached
        } else {
            NoPath::NoneFound
        })
    }

    fn members(&self) -> usize {
        self.geom.graph.parts.len()
    }

    /// The state without the hardware that holds `group` to what stays, taken out as far as it
    /// can leave: `(the hardware out, the state)`. `None`: some of it stays.
    fn unfasten(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        group: &[usize],
    ) -> Option<super::hardware::Unfastened> {
        let geom = self.geom;
        let held = geom.holding(group, self.present);
        super::hardware::take_off(held, self.present, &mut |h, state| {
            judge.first_clear(geom, backend, h, state)
        })
    }

    fn joints(&self, moving: &[usize]) -> Vec<Blocker> {
        let geom = self.geom;
        let joints = crate::mechanism::joint_values(geom.design, geom.graph, self.solved);
        let clusters =
            crate::retention::rigid_clusters_present(geom.design, geom.graph, self.present);
        let clusters = geom.aboard.with_what_is_on_them(clusters);
        let mut seen = Vec::new();
        let mut result = Vec::new();
        let in_place = &self.present[..self.members()];
        for m in remaining(in_place, moving).filter(|&m| clusters[m] != clusters[0]) {
            let cluster = clusters[m];
            if seen.contains(&cluster) {
                continue;
            }
            seen.push(cluster);
            let members: Vec<_> = (1..self.members())
                .filter(|&i| self.present[i] && clusters[i] == cluster)
                .collect();
            let parts = members.iter().filter(|&&i| !geom.aboard.goes_along(i));
            let parts: Vec<usize> = parts.copied().collect();
            if parts.iter().any(|&i| {
                moving.contains(&i)
                    || !plain(geom, i)
                    || has_missing_attachment(geom, self.present, i)
                    || geom.tied_down(&[i], self.present)
                    || geom.moves_the_place([i])
                    || geom.aboard.turns(i, self.present)
            }) {
                continue;
            }
            let mut edges = geom.graph.edges.iter().filter(|e| {
                self.present[e.a]
                    && self.present[e.b]
                    && (members.contains(&e.a) != members.contains(&e.b))
            });
            let Some(e) = edges.next() else {
                continue;
            };
            let anchor = geom.aboard.part(e.a).unwrap_or(e.a);
            if edges.next().is_some() || !members.contains(&e.b) || moving.contains(&anchor) {
                continue;
            }
            let conn = &geom.design.connectors[e.connector];
            let (joint, angular) = match conn.kind {
                ConnectorKind::Pivot { joint } => (joint, true),
                ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } => (joint, false),
                _ => continue,
            };
            let Some(q) = joints
                .get(joint)
                .and_then(|v| v.as_ref())
                .and_then(|v| v.first())
                .copied()
            else {
                continue;
            };
            let Some((lo, hi)) = geom.design.mech_joints.get(joint).and_then(|s| s.range) else {
                continue;
            };
            if lo > q + 1e-8 || hi < q - 1e-8 {
                continue;
            }
            let Some(frame) = crate::assembly::world_interface_frame(
                geom.design,
                geom.graph,
                self.solved,
                conn.a,
                e.a,
            ) else {
                continue;
            };
            let gap = moving
                .iter()
                .flat_map(|&a| {
                    members
                        .iter()
                        .map(move |&b| box_gap(geom.boxes[a], geom.boxes[b]))
                })
                .fold(f64::INFINITY, f64::min);
            result.push((
                gap,
                Blocker {
                    motion: PathJoint {
                        members: parts,
                        connector: e.connector,
                        angular,
                        axis: frame.z_axis(),
                        origin: frame.trans,
                    },
                    limits: ((lo - q).min(0.0), (hi - q).max(0.0)),
                    anchor,
                },
            ));
        }
        // The nearest joints first. What the search already measured must not decide it: the
        // pruned and the exhaustive search know different pairs and have to agree.
        result.sort_by(|a, b| a.0.total_cmp(&b.0));
        result.into_iter().take(3).map(|(_, j)| j).collect()
    }
}

/// What a search could not measure ([`rigid_path::Unmeasured`]), in words.
pub(super) fn unmeasured(geom: &LocatedGeom<'_>, pair: &rigid_path::Unmeasured) -> Option<String> {
    let names = crate::assembly::member_display_names(geom.design, geom.graph);
    let (a, b) = pair.get()?;
    let [a, b] = [a, b].map(|h| {
        let x = geom.whose(h).unwrap_or(usize::MAX);
        super::dismantle::called(geom, &names, x).1
    });
    Some(format!("how far {a} is from {b}"))
}

/// How a piece of hardware that no straight or bent way lets out leaves the state `present`:
/// off its thread along its axis (`(direction, mm)`), then along a path with turns.
pub(super) fn hardware_path(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    present: &[bool],
    unmeasured: &rigid_path::Unmeasured,
) -> Option<(usize, ([f64; 3], f64), RigidPath)> {
    let waiting: Vec<usize> = geom
        .hardware()
        .filter(|&h| present[h] && !geom.by_tool_alone(h))
        .collect();
    let others = |h: usize| {
        let there = geom.with_own_reference(h, present);
        (0..there.len()).filter(move |&o| o != h && there[o])
    };
    // (Its tool comes straight in, so a path helps only where that is free.)
    let within_reach: Vec<usize> = waiting
        .into_iter()
        .filter(|&h| {
            others(h).all(|o| {
                geom.tool_spec(h, o)
                    .is_none_or(|spec| geom.swept(backend, &spec) == Status::Pass)
            })
        })
        .take(MAX_GROUPS)
        .collect();
    for &h in &within_reach {
        // (The last resort for small bodies: an eighth of one full search for all together, each
        // its own share.)
        let budget = rigid_path::Budget::one_of(MAX_GROUPS * within_reach.len());
        let mut leads: Vec<([f64; 3], f64)> = Vec::new();
        for (k, way) in geom.cands[h].iter().enumerate() {
            let Some(lead) = way.pre.filter(|p| !leads.contains(p)) else {
                continue;
            };
            leads.push(lead);
            let mv = geom.mover(backend, h);
            let off = others(h).all(|o| {
                let mut sweeps = geom.pair_specs(&mv, h, k, o).sweeps;
                // (All but the way on from the corner.)
                sweeps.pop();
                sweeps
                    .iter()
                    .all(|spec| geom.swept(backend, spec) == Status::Pass)
            });
            if !off {
                continue;
            }
            let (moving, fixed) = (solids(geom, [h])?, solids(geom, others(h))?);
            let search = rigid_path::Search {
                moving: &moving,
                fixed: &fixed,
                shares: &|_, _| Shares::HARDWARE,
                envelopes: &[],
                joints: &[],
                pivot: rigid_path::center(&moving)?,
                preferred: &[lead.0],
                budget: &budget,
                turned: None,
                unmeasured,
            };
            let start = RigidWaypoint {
                offset: lead.0.map(|d| d * lead.1),
                ..Default::default()
            };
            let on_a_thread = !geom.loose(h, present);
            let mark = backend.arena_mark();
            let found = [true, false]
                .into_iter()
                .find_map(|seed_only| search.find(backend, start, on_a_thread, seed_only));
            backend.arena_truncate(mark).ok()?;
            if let Some(path) = found {
                return Some((h, lead, path));
            }
        }
    }
    None
}

fn box_gap(a: BBox, b: BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]))
        .fold(f64::NEG_INFINITY, f64::max)
}
