//! The poses the source leaves open, told at one joint each ([`unsaid`]): a loop that is drawn
//! apart and can still move is closed somewhere near the drawn pose (`W0776`), and a linkage built
//! past a pose where two ways meet stands on one of them (`W0773`).

use super::*;
use crate::assembly::{member_display_names, AssemblyGraph};

/// A loop closes as it is drawn if no part of it is moved further than this (mm).
const AS_DRAWN_MM: f64 = 1e-3;
/// A direction the loops feel less than this part of the one they feel most is tried for a motion.
const LOOSE: f64 = 1e-5;
/// The least a joint moves (mm) for 1 mm of a free motion that counts as its own.
const TAKES_PART: f64 = 1e-3;
/// A joint is given the position only if it moves this part of what the one that moves most does.
const LEADS: f64 = 0.2;
/// How far the parts are moved to see whether they can (mm).
const TRIED_MM: [f64; 4] = [1.0, -1.0, 0.1, -0.1];
/// The decimals of a position to paste (mm or degrees).
const DECIMALS: i32 = 6;
/// The most names, and the most positions, one warning lists.
const LISTED: usize = 8;

/// Where a joint is on a part of a loop: the part the loop hangs on, the part, the frame on it.
type Spot = (usize, usize, Transform);

/// A joint that closing the loops has moved.
struct Joint {
    joint: usize,
    /// Its coordinate as the machine is built.
    at: f64,
    /// How far it moves (mm on its arm) along each free direction.
    along: DVector<f64>,
}

/// How a loop part stands against where it is drawn: its member, how far the joint of it that moved
/// most did (mm), and what it turned.
type Moved = (usize, f64, f64);

/// `W0776` and `W0773` for the machine of `graph` built in `pose`, each with the joint it stands at.
pub(crate) fn unsaid(
    design: &Design,
    graph: &AssemblyGraph,
    pose: &PoseSolution,
) -> Vec<(usize, Diagnostic)> {
    let mut found: Vec<(usize, Diagnostic)> = two_ways(design, pose).into_iter().collect();
    // Without the force balance it was to have, nobody knows whether forces decide a pose.
    if pose.statics_diagnostic.is_some() || pose.coords.len() != design.mech_joints.len() {
        return found;
    }
    let drawn: Vec<Vec<f64>> = pose.coords.iter().map(|q| vec![0.0; q.len()]).collect();
    let walk = FastWalk::build(design, graph, &drawn);
    let fixed = (design.mech_joints.iter().zip(&drawn))
        .map(|(m, q)| vec![m.at.is_some() && m.kind != MechKind::Rest; q.len()])
        .collect();
    let cuts = walk.cuts.iter().map(|c| c.at.map(|at| (at, at))).collect();
    let q = &pose.coords;
    let whole = Leg::new(design, &walk, fixed, q.clone(), q.clone(), cuts);
    let mut done: Vec<usize> = Vec::new();
    for (k, cut) in walk.cuts.iter().enumerate() {
        if done.contains(&cut.connector) {
            continue;
        }
        let only = (0..walk.cuts.len()).map(|c| c == k).collect();
        let Some(mut loops) = whole.linkage(only) else {
            continue;
        };
        done.extend(loops.walk.cuts.iter().map(|c| c.connector));
        loops.arms = loops.measure_arms(q);
        found.extend(loops.drawn_apart(graph, pose));
    }
    found
}

/// `W0773` at the first joint whose `at` leads the linkage past a pose with two ways, or one it
/// was not followed through.
fn two_ways(design: &Design, pose: &PoseSolution) -> Option<(usize, Diagnostic)> {
    let stop = pose.stop.as_ref()?;
    let (&(joint, _, at), more) = stop.at.split_first()?;
    let spec = design.mech_joints.get(joint)?;
    let there = reported(design, joint, at);
    let way = match stop.why {
        Halt::TwoWays => format!(
            "on the way from the drawn pose to this `at` the linkage comes to a pose it can leave in \
             two ways, with this joint close to {there}"
        ),
        // (`Ends`: closed only within the 1 um that `E0776` allows.)
        Halt::NotShown | Halt::Ends => format!(
            "from the drawn pose the linkage could be followed towards this `at` only until this \
             joint is close to {there}: its way ends there, or runs through a place too narrow to \
             tell, where it may fold over"
        ),
        Halt::OutOfWork => format!(
            "the way from the drawn pose to this `at` is too long to follow: it was followed until \
             this joint is close to {there}"
        ),
        // (Refused with `E0777`.)
        Halt::OutOfRange => return None,
    };
    let mut said = Diagnostic::warning(
        format!(
            "{way}. Nothing in the source says which way the linkage is to stand; datum took the one \
             it stands in now. To say it, draw the parts past that pose already, the way they are to \
             stand"
        ),
        spec.span,
    )
    .with_code("W0773");
    for &(j, _, at) in more.iter().take(LISTED) {
        let text = format!("this joint is close to {} there", reported(design, j, at));
        said = said.with_label(Label::new(design.mech_joints.get(j)?.span, text));
    }
    Some((joint, said))
}

/// `a, b and c`, at most [`LISTED`] of them.
fn listed(names: &[String]) -> String {
    let more = names.len().saturating_sub(LISTED);
    match names {
        _ if more > 0 => format!("{} and {more} more parts", names[..LISTED].join(", ")),
        [all @ .., last] if !all.is_empty() => format!("{} and {last}", all.join(", ")),
        _ => names.concat(),
    }
}

/// A coordinate as the source writes it: a `rail_along`'s along its path, a turn in degrees.
fn in_unit(design: &Design, j: usize, v: f64) -> (f64, &'static str) {
    let v = shown_value(design, j, v);
    match design.mech_joints.get(j) {
        Some(spec) if spec.kind.is_angular() => (v.to_degrees(), "deg"),
        _ => (v, "mm"),
    }
}

/// What ends the call of joint `j` so that it stands at `v`: its position, after a range if it has
/// none.
fn ending(design: &Design, j: usize, v: f64) -> String {
    let spec = &design.mech_joints[j];
    let grid = 10f64.powi(DECIMALS);
    let (v, unit) = in_unit(design, j, standing(spec, v));
    let near = (v * grid).round() / grid;
    let write = |v: f64| {
        let text = format!("{:.1$}", v, DECIMALS as usize);
        format!("{}{unit}", text.trim_end_matches('0').trim_end_matches('.'))
    };
    match spec.range {
        Some((lo, hi)) => {
            let (lo, hi) = (in_unit(design, j, lo).0, in_unit(design, j, hi).0);
            let near = match near {
                n if n < lo => (lo * grid).ceil() / grid,
                n if n > hi => (hi * grid).floor() / grid,
                n => n,
            };
            format!(", {})", write(near + 0.0))
        }
        None => {
            let lo = if near.fract() == 0.0 {
                near - 1.0
            } else {
                near.floor()
            };
            let hi = if near.fract() == 0.0 {
                near + 1.0
            } else {
                near.ceil()
            };
            format!(
                ", {}, {}, {})",
                write(lo + 0.0),
                write(hi + 0.0),
                write(near + 0.0)
            )
        }
    }
}

impl Leg<'_> {
    /// The joints with a position that lead the loops `joints` are in from one pose to another; all
    /// that lead any if none does.
    pub(in crate::mechanism) fn drivers_of(&self, joints: &[usize]) -> Vec<usize> {
        let mut of = vec![false; self.walk.cuts.len()];
        for c in joints.iter().flat_map(|&j| self.felt_by(j)) {
            of[c] = true;
        }
        let leading = |loops: &Leg<'_>| -> Vec<usize> {
            let leads = |&j: &usize| {
                let cut = |(cut, way): (&CutEdge, &Option<(f64, f64)>)| {
                    cut.joint == Some(j) && way.is_some_and(|(from, to)| from != to)
                };
                let tree = self.fixed[j].iter().any(|f| *f) && self.from[j] != self.to[j];
                (tree && !loops.felt_by(j).is_empty())
                    || loops.walk.cuts.iter().zip(&loops.cuts).any(cut)
            };
            (0..self.fixed.len()).filter(leads).collect()
        };
        let of = self.linkage(of).map(|loops| leading(&loops));
        of.filter(|of| !of.is_empty())
            .unwrap_or_else(|| leading(self))
    }

    /// `W0776` for these loops, which move with each other, as they stand in `pose`.
    fn drawn_apart(
        &self,
        graph: &AssemblyGraph,
        pose: &PoseSolution,
    ) -> Option<(usize, Diagnostic)> {
        let (design, q) = (self.design, &pose.coords);
        let placed = |j: usize| {
            let spec = &design.mech_joints[j];
            let cut = || self.walk.cuts.iter().any(|c| c.joint == Some(j));
            spec.at.is_some()
                && spec.kind != MechKind::Rest
                && (cut() || !self.felt_by(j).is_empty())
        };
        if (0..q.len()).any(placed) {
            return None;
        }
        let mut drawn = q.clone();
        for &(j, c) in &self.unknowns {
            drawn[j][c] = 0.0;
        }
        let (was, is) = (self.walk.place(design, &drawn), self.walk.place(design, q));
        let top = self.hangs_on();
        let spots = self.spots(&top);
        let (most, by, turned) = furthest(&spots, &was, &is)?;
        if by <= AS_DRAWN_MM {
            return None;
        }
        let ways = self.free_ways(q)?;
        let joints = self.moved_joints(&ways, q, (&was, &is), pose.neutral.as_deref());
        let (held, whole) = self.held_by(joints, &ways, q, &spots);
        let (&(first, at), more) = held.split_first()?;
        let spec = design.mech_joints.get(first)?;
        let names = member_display_names(design, graph);
        let name = |m: usize| names.get(m).map_or("?", String::as_str);
        let part = |&m: &usize| top[m].is_some() || top.contains(&Some(m));
        let parts: Vec<String> = (0..top.len())
            .filter(part)
            .map(|m| format!("`{}`", name(m)))
            .collect();
        let turned = match turned.to_degrees() {
            t if t < 5e-4 => String::new(),
            t => format!(" (turned by {t:.3}°)"),
        };
        let say = match more.len() {
            _ if !whole => {
                format!("give its joints positions (it moves in more than {LISTED} ways)")
            }
            0 => "give it a position".to_string(),
            n => format!("give it {} positions", n + 1),
        };
        let range = match spec.range {
            Some(_) => "",
            None => " (`lo, hi, at`: the range is to be the one the joint moves in)",
        };
        let mut said = Diagnostic::warning(
            format!(
                "the loop of {} is not closed as it is drawn, and it can move: datum took a pose near \
                 the drawn one that closes it, `{}` moved by {:.3}mm{turned}. Nothing in the source \
                 says that this pose is meant. Draw the loop closed, or {say}: end this call with \
                 `{}`{range}",
                listed(&parts),
                name(most),
                by,
                ending(design, first, at),
            ),
            spec.span,
        )
        .with_code("W0776");
        for &(j, at) in more {
            let text = format!("and this one with `{}`", ending(design, j, at));
            said = said.with_label(Label::new(design.mech_joints.get(j)?.span, text));
        }
        Some((first, said))
    }

    /// By member the one its loop hangs on; `None` outside of the loops, and for that one itself.
    fn hangs_on(&self) -> Vec<Option<usize>> {
        let mut parent = vec![None; self.walk.n];
        for e in &self.walk.tree {
            parent[e.child] = Some(e.parent);
        }
        let mut in_loop = vec![false; self.walk.n];
        for c in &self.walk.cuts {
            // The ways from both sides to the ground, without what they share.
            let mut on = vec![false; self.walk.n];
            for side in [c.member_a, c.member_b] {
                let mut m = side;
                while let Some(up) = parent[m] {
                    on[m] = !on[m];
                    m = up;
                }
            }
            in_loop.iter_mut().zip(on).for_each(|(all, on)| *all |= on);
        }
        let mut top = vec![None; self.walk.n];
        for e in self.walk.tree.iter().filter(|e| in_loop[e.child]) {
            top[e.child] = top[e.parent].or(Some(e.parent));
        }
        top
    }

    /// Where the joints of the loops are on their parts.
    fn spots(&self, top: &[Option<usize>]) -> Vec<Spot> {
        let mut spots = Vec::new();
        let mut on = |member: usize, frame: &Transform| {
            spots.extend(top[member].map(|top| (top, member, *frame)));
        };
        for e in self.walk.tree.iter().filter(|e| top[e.child].is_some()) {
            if let EdgeMotion::Joint { f_from, f_to, .. } = &e.motion {
                on(e.parent, f_from);
                on(e.child, f_to);
            }
        }
        for c in &self.walk.cuts {
            on(c.member_a, &c.f_a);
            on(c.member_b, &c.f_b);
        }
        spots
    }

    /// How fast what `look` reads off the placements around `q` changes for 1 mm of each unknown, a
    /// column each.
    fn slopes(
        &self,
        q: &[Vec<f64>],
        look: impl Fn(&[Option<Transform>]) -> Vec<f64>,
    ) -> DMatrix<f64> {
        let is = self.walk.place(self.design, q);
        let (mut near, mut moving) = (q.to_vec(), is.clone());
        let mut columns: Vec<DVector<f64>> = Vec::new();
        for (&unknown, reach) in self.unknowns.iter().zip(&self.reach) {
            let mut seen = |by: f64| {
                let mut read = Vec::new();
                let nudge = (unknown, reach, by);
                self.walk
                    .nudged(self.design, &mut near, nudge, (&is, &mut moving), |p| {
                        read = look(p)
                    });
                DVector::from_vec(read)
            };
            let change = seen(STEP) - seen(-STEP);
            columns.push(change / (2.0 * STEP * self.scale(unknown)));
        }
        DMatrix::from_columns(&columns)
    }

    /// The directions the unknowns can go in without the loops feeling it, each 1 mm long, as
    /// columns.
    fn free_ways(&self, q: &[Vec<f64>]) -> Option<DMatrix<f64>> {
        let felt = self.derivatives(&self.walk, q, &self.walk.residuals(self.design, q));
        let n = self.unknowns.len();
        let mut even = DMatrix::zeros(felt.nrows().max(n), n);
        for (k, &unknown) in self.unknowns.iter().enumerate() {
            for i in 0..felt.nrows() {
                even[(i, k)] = felt[(i, k)] / self.scale(unknown);
            }
        }
        if !even.iter().all(|v: &f64| v.is_finite()) {
            return None;
        }
        let parts = even.try_svd(false, true, 5.0 * f64::EPSILON, 1_000)?;
        let (rows, values) = (parts.v_t?, parts.singular_values);
        let free = (0..n).filter(|&k| values[k] <= LOOSE * values.amax());
        let free: Vec<DVector<f64>> = free.map(|k| rows.row(k).transpose()).collect();
        (!free.is_empty()).then(|| DMatrix::from_columns(&free))
    }

    /// The joints that can be given a position and that closing the loops has moved, and how each
    /// goes along the `ways`. `neutral`: as in [`PoseSolution::neutral`].
    fn moved_joints(
        &self,
        ways: &DMatrix<f64>,
        q: &[Vec<f64>],
        (was, is): (&[Option<Transform>], &[Option<Transform>]),
        neutral: Option<&[(usize, usize)]>,
    ) -> Vec<Joint> {
        let design = self.design;
        let takes_one = |j: usize| {
            design.mech_joints[j].kind != MechKind::Rest
                && self.walk.couplings.iter().all(|c| c.pivot != j)
        };
        let mut found: Vec<(f64, Joint)> = Vec::new();
        for (k, &(joint, c)) in self.unknowns.iter().enumerate() {
            let free = neutral.is_none_or(|n| n.contains(&(joint, c)));
            if takes_one(joint) && free {
                let at = q[joint][c];
                let along = ways.row(k).transpose();
                let moved = at.abs() * self.scale((joint, c));
                found.push((moved, Joint { joint, at, along }));
            }
        }
        // (Which of the joints that close a loop forces decide, the force balance does not say.)
        for cut in self.walk.cuts.iter().filter(|_| neutral.is_none()) {
            let Some(joint) = cut.joint.filter(|&j| takes_one(j)) else {
                continue;
            };
            let guess = q[joint].first().copied().unwrap_or(0.0);
            let turns = turns(design.mech_joints[joint].kind, 0);
            let way = |from: f64, to: f64| {
                if turns {
                    wrap_angle(to - from)
                } else {
                    to - from
                }
            };
            let read = |p: &[Option<Transform>], near: f64| cut.read(design, joint, p, near);
            let (Some(drawn), Some(at)) = (read(was, guess), read(is, guess)) else {
                continue;
            };
            let unit = self.scale((joint, 0));
            let slopes = self.slopes(q, |p| vec![way(at, read(p, at).unwrap_or(at))]);
            let along = (slopes * ways).row(0).transpose() * unit;
            found.push((way(drawn, at).abs() * unit, Joint { joint, at, along }));
        }
        let most = found.iter().fold(0.0, |m: f64, (moved, _)| m.max(*moved));
        found.retain(|(moved, _)| *moved > TAKES_PART * most);
        found.into_iter().map(|(_, joint)| joint).collect()
    }

    /// The `joints` that keep the loops where they are in `q`, once each has its position: as few
    /// as there are motions that take a joint at `spots` somewhere else (a round pin that turns in
    /// its bores is none). `false`: there are more than [`LISTED`], and this is the first.
    fn held_by(
        &self,
        mut joints: Vec<Joint>,
        ways: &DMatrix<f64>,
        q: &[Vec<f64>],
        spots: &[Spot],
    ) -> (Vec<(usize, f64)>, bool) {
        let mut held: Vec<(usize, f64)> = Vec::new();
        let places = |p: &[Option<Transform>]| {
            let place = |s: &Spot| seen(s, p).map_or([0.0; 3], |t| t.trans);
            spots.iter().flat_map(place).collect::<Vec<f64>>()
        };
        let mut moves = self.slopes(q, places) * ways;
        let motions = |moves: &DMatrix<f64>| {
            let parts = moves
                .clone()
                .try_svd(false, false, 5.0 * f64::EPSILON, 1_000);
            let sizes = parts.map(|p| p.singular_values).unwrap_or_default();
            sizes.iter().filter(|size| **size > TAKES_PART).count()
        };
        let whole = motions(&moves) <= LISTED;
        let without = |moves: &DMatrix<f64>, along: &DVector<f64>| {
            let part = moves * along;
            moves - part * along.transpose()
        };
        joints.sort_by_key(|j| (self.design.mech_joints[j.joint].range.is_none(), j.joint));
        for _ in 0..ways.ncols() {
            let left = motions(&moves);
            let most = joints.iter().fold(0.0, |m: f64, j| m.max(j.along.norm()));
            if left == 0 || most <= TAKES_PART || (!whole && !held.is_empty()) {
                break;
            }
            let leads = |j: &&Joint| j.along.norm() >= LEADS * most;
            let stops = |j: &&Joint| motions(&without(&moves, &j.along.normalize())) < left;
            let mut all = joints.iter().filter(leads);
            let Some(one) = all.clone().find(stops).or_else(|| all.next()) else {
                break;
            };
            // (What is held stands still along this way.)
            let along = one.along.normalize();
            let joint = ((one.joint, one.at), one.along.norm());
            if self.goes_on(q, &held, joint, &(ways * &along), &places) {
                held.push(joint.0);
            }
            moves = without(&moves, &along);
            for j in &mut joints {
                let part = j.along.dot(&along);
                j.along -= &along * part;
            }
        }
        (held, whole)
    }

    /// Whether the loops still close with a joint moved on from `q` in the direction `way`, along
    /// which it goes at `speed`, the joints `held` where they are and something that `places` tells
    /// somewhere else. (Bars in one line give way at first, and are no nearer to moving for it.)
    fn goes_on(
        &self,
        q: &[Vec<f64>],
        held: &[(usize, f64)],
        ((joint, at), speed): ((usize, f64), f64),
        way: &DVector<f64>,
        places: &dyn Fn(&[Option<Transform>]) -> Vec<f64>,
    ) -> bool {
        let gap = largest(&self.walk.residuals(self.design, q));
        let from = places(&self.walk.place(self.design, q));
        let apart = |q: &[Vec<f64>]| {
            let to = places(&self.walk.place(self.design, q));
            (from.iter().zip(to)).fold(0.0, |m: f64, (a, b)| m.max((a - b).abs()))
        };
        TRIED_MM.iter().any(|mm| {
            let by = mm / way.amax();
            let mut there = q.to_vec();
            for (&(j, c), d) in self.unknowns.iter().zip(way.iter()) {
                there[j][c] += by * d / self.scale((j, c));
            }
            let meant = apart(&there);
            let mut fixed = self.fixed.clone();
            let mut all = held.to_vec();
            all.push((joint, at + by * speed / self.scale((joint, 0))));
            for &(j, v) in &all {
                (fixed[j][0], there[j][0]) = (true, v);
            }
            let given = |c: &CutEdge| {
                let given = all.iter().find(|(j, _)| c.joint == Some(*j));
                given.map(|&(_, v)| (v, v))
            };
            let cuts = self.walk.cuts.iter().map(given).collect();
            let to = there.clone();
            let leg = Leg::new(self.design, &self.walk, fixed, to.clone(), to, cuts);
            let walk = leg.at(1.0, &mut there);
            leg.close(&walk, &mut there, HALVED_ITERATIONS);
            let closes = largest(&walk.residuals(self.design, &there)) <= 1.01 * gap + CLOSED_MM;
            closes && apart(&there) > 0.5 * meant.max(TAKES_PART * mm.abs())
        })
    }
}

/// A joint of a loop part, seen from the part the loop hangs on.
fn seen(&(top, member, frame): &Spot, placed: &[Option<Transform>]) -> Option<Transform> {
    let (top, member) = (placed[top]?, placed[member]?);
    Some(top.inverse().compose(&member).compose(&frame))
}

/// The part with the joint that stands furthest in `is` from where it is in `was`.
fn furthest(spots: &[Spot], was: &[Option<Transform>], is: &[Option<Transform>]) -> Option<Moved> {
    let mut most: Option<Moved> = None;
    for spot in spots {
        let (Some(was), Some(is)) = (seen(spot, was), seen(spot, is)) else {
            continue;
        };
        let by = (0..3)
            .map(|i| (is.trans[i] - was.trans[i]).powi(2))
            .sum::<f64>();
        let by = by.sqrt();
        if most.is_none_or(|(_, most, _)| by > most) {
            let turned = was.inverse().compose(&is).axis_angle();
            most = Some((spot.1, by, turned.map_or(0.0, |(_, by)| by.abs())));
        }
    }
    most
}
