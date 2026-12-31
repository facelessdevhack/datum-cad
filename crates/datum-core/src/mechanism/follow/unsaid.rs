//! The poses the source leaves open, told at one joint each ([`unsaid`]): a loop that is drawn
//! apart and can still move is closed somewhere near the drawn pose (`W0776`), and a linkage built
//! past a pose where two ways meet stands on one of them (`W0773`).

use super::*;
use crate::assembly::{member_display_names, AssemblyGraph};
use crate::ir::MotionRef;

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
/// The decimals of a position to paste (mm or degrees): the fewest, and the most where the fewest
/// would push another joint past its stop.
const DECIMALS: (i32, i32) = (6, 12);
/// Two joints of one call need different positions if they stand further apart (mm or degrees).
const SAME: f64 = 1e-3;
/// The most names, and the most positions, one warning lists.
const LISTED: usize = 8;

/// Where a joint is on a part of a loop: the part the loop hangs on, the part, the frame on it.
type Spot = (usize, usize, Transform);

/// A joint that closing the loops has moved.
struct Joint {
    motion: MotionRef,
    /// Its coordinate as the machine is built.
    at: f64,
    /// Closing the loops has not moved it.
    still: bool,
    /// How far it moves (mm on its arm) along each free direction.
    along: DVector<f64>,
}

/// How a loop part stands against where it is drawn: its member, how far the joint of it that moved
/// most did (mm), and what it turned.
type Moved = (usize, f64, f64);

/// `W0776` and `W0773` for the machine of `graph` built in `pose`, each with the joint it stands at.
/// `stands`: by joint the coordinate it has in the emitted machines, `None` if in none.
pub(crate) fn unsaid(
    design: &Design,
    graph: &AssemblyGraph,
    pose: &PoseSolution,
    stands: &[Option<f64>],
) -> Vec<(usize, Diagnostic)> {
    let mut found: Vec<(usize, Diagnostic)> = two_ways(design, pose).into_iter().collect();
    // Without the force balance it was to have, nobody knows whether forces decide a pose.
    if pose.statics_diagnostic.is_some() || pose.coords.len() != design.mech_joints.len() {
        return found;
    }
    let drawn: Vec<Vec<f64>> = pose.coords.iter().map(|q| vec![0.0; q.len()]).collect();
    let walk = FastWalk::build(design, graph, &drawn);
    let fixed = fixed_coordinates(design);
    let q = &pose.coords;
    let whole = Leg::new(design, &walk, fixed, q.clone(), q.clone());
    let felt = whole.felt();
    let mut done: Vec<usize> = Vec::new();
    for (k, cut) in walk.cuts.iter().enumerate() {
        if done.contains(&cut.connector) {
            continue;
        }
        let only = (0..walk.cuts.len()).map(|c| c == k).collect();
        let Some(mut loops) = whole.linkage_of(only, &felt) else {
            continue;
        };
        done.extend(loops.walk.cuts.iter().map(|c| c.connector));
        loops.arms = loops.measure_arms(q);
        found.extend(loops.drawn_apart(graph, pose, stands));
    }
    found
}

/// `W0773` at the first joint whose `at` leads the linkage past a pose with two ways, or one it
/// was not followed through.
fn two_ways(design: &Design, pose: &PoseSolution) -> Option<(usize, Diagnostic)> {
    let stop = pose.stop.as_ref()?;
    let (&(joint, component, at), more) = stop.at.split_first()?;
    let spec = design.mech_joints.get(joint)?;
    let there = reported(design, joint, component, at);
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
    for &(j, c, at) in more.iter().take(LISTED) {
        let text = format!(
            "this joint is close to {} there",
            reported(design, j, c, at)
        );
        said = said.with_label(Label::new(design.mech_joints.get(j)?.span, text));
    }
    Some((MotionRef { joint, component }.slot(design), said))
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
fn in_unit(design: &Design, j: MotionRef, v: f64) -> (f64, &'static str) {
    let v = shown_value(design, j.joint, v);
    match design.mech_joints.get(j.joint) {
        Some(spec) if spec.kind.angular(j.component) => (v.to_degrees(), "deg"),
        _ => (v, "mm"),
    }
}

/// The position of joint `j` at `v` as it is written with `decimals`, inside its range.
fn rounded(design: &Design, j: MotionRef, v: f64, decimals: i32) -> f64 {
    let spec = &design.mech_joints[j.joint];
    let grid = 10f64.powi(decimals);
    let near = (in_unit(design, j, standing_at(spec, j.component, v)).0 * grid).round() / grid;
    match spec.coordinate(j.component).range {
        Some((lo, hi)) => {
            let (lo, hi) = (in_unit(design, j, lo).0, in_unit(design, j, hi).0);
            match near {
                n if n < lo => (lo * grid).ceil() / grid,
                n if n > hi => (hi * grid).floor() / grid,
                n => n,
            }
        }
        None => near,
    }
}

/// A position in the unit of joint `j`, as the source writes it.
fn written(design: &Design, j: MotionRef, v: f64, decimals: i32) -> String {
    let text = format!("{:.1$}", v + 0.0, decimals as usize);
    let unit = in_unit(design, j, 0.0).1;
    format!("{}{unit}", text.trim_end_matches('0').trim_end_matches('.'))
}

/// What ends the call of joint `j` so that it stands at `v`: its position, after a range if it has
/// none.
fn ending(design: &Design, j: MotionRef, v: f64, decimals: i32) -> String {
    let spec = &design.mech_joints[j.joint];
    let near = rounded(design, j, v, decimals);
    let write = |v: f64| written(design, j, v, decimals);
    match spec.coordinate(j.component).range {
        Some(_) => format!(", {})", write(near)),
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
            format!(", {}, {}, {})", write(lo), write(hi), write(near))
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
                let cut = |cut: &CutEdge| {
                    cut.joint == Some(j)
                        && cut
                            .at
                            .iter()
                            .enumerate()
                            .any(|(c, a)| a.is_some() && self.from[j][c] != self.to[j][c])
                };
                let tree = self.fixed[j].iter().any(|f| *f) && self.from[j] != self.to[j];
                (tree && !loops.felt_by(j).is_empty()) || loops.walk.cuts.iter().any(cut)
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
        stands: &[Option<f64>],
    ) -> Option<(usize, Diagnostic)> {
        let (design, q) = (self.design, &pose.coords);
        let placed = |j: usize| {
            let spec = &design.mech_joints[j];
            let cut = || self.walk.cuts.iter().any(|c| c.joint == Some(j));
            spec.drivers().any(|a| a.is_some()) && (cut() || !self.felt_by(j).is_empty())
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
        let joints = self.loose_joints(&ways, q, (&was, &is), pose.neutral.as_deref());
        let (held, whole) = self.held_by(joints, &ways, q, &spots);
        let (&(first, at), more) = held.split_first()?;
        let spec = design.mech_joints.get(first.joint)?;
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
        let digits = self.digits(q, &held);
        let shared = held
            .iter()
            .find_map(|&(j, at)| shared(design, stands, j, at));
        let range = match spec.coordinate(first.component).range {
            Some(_) => "",
            None => " (`lo, hi, at`: the range is to be the one the joint moves in)",
        };
        let stands_at =
            |j: MotionRef, at: f64| written(design, j, rounded(design, j, at, digits), digits);
        let repair = match shared {
            _ if spec.kind.table().motions().len() > 1 => format!(
                "give {} the position {}",
                design.motion_name(first.slot(design)),
                stands_at(first, at)
            ),
            Some(times) => format!(
                "pass the position in as a parameter of the function instead of editing this call, \
                 which makes {times} joints that need different ones (this one stands at {})",
                stands_at(first, at)
            ),
            None => {
                let say = match more.len() {
                    _ if !whole => {
                        format!("give its joints positions (it moves in more than {LISTED} ways)")
                    }
                    0 => "give it a position".to_string(),
                    n => format!("give it {} positions", n + 1),
                };
                format!(
                    "{say}: end this call with `{}`{range}",
                    ending(design, first, at, digits)
                )
            }
        };
        let mut said = Diagnostic::warning(
            format!(
                "the loop of {} is not closed as it is drawn, and it can move: datum took a pose near \
                 the drawn one that closes it, `{}` moved by {:.3}mm{turned}. Nothing in the source \
                 says that this pose is meant. Draw the loop closed, or {repair}",
                listed(&parts),
                name(most),
                by,
            ),
            spec.span,
        )
        .with_code("W0776");
        for &(j, at) in more {
            let text = match shared {
                _ if design.mech_joints[j.joint].kind.table().motions().len() > 1 => format!(
                    "and {} the position {}",
                    design.motion_name(j.slot(design)),
                    stands_at(j, at)
                ),
                Some(_) => format!("and this one stands at {}", stands_at(j, at)),
                None => format!("and this one with `{}`", ending(design, j, at, digits)),
            };
            said = said.with_label(Label::new(design.mech_joints.get(j.joint)?.span, text));
        }
        Some((first.slot(design), said))
    }

    /// The pose next to `q` with the joints of `held` at their positions; `None` if the loops do
    /// not close there to what they do at `q`, or a joint is past a stop.
    fn holding(
        &self,
        q: &[Vec<f64>],
        mut there: Vec<Vec<f64>>,
        held: &[(MotionRef, f64)],
    ) -> Option<Vec<Vec<f64>>> {
        let gap = largest(&self.walk.residuals(self.design, q));
        let mut fixed = self.fixed.clone();
        for &(j, v) in held {
            (fixed[j.joint][j.component], there[j.joint][j.component]) = (true, v);
        }
        let to = there.clone();
        let leg = Leg::new(self.design, &self.walk, fixed, to.clone(), to);
        let walk = leg.at(1.0, &mut there);
        leg.close(&walk, &mut there, HALVED_ITERATIONS);
        let closes = largest(&walk.residuals(self.design, &there)) <= 1.01 * gap + CLOSED_MM;
        (closes && !self.past_a_stop(&there)).then_some(there)
    }

    /// Whether a joint of these loops is outside its range in `q`, as `E0777` measures it.
    fn past_a_stop(&self, q: &[Vec<f64>]) -> bool {
        let mut q = q.to_vec();
        if self.walk.couple(self.design, &mut q).is_none() {
            return true;
        }
        let placed = self.walk.place(self.design, &q);
        let past = |j: usize, c: usize, x: f64| {
            let spec = &self.design.mech_joints[j];
            let x = near_component(spec, c, x);
            (spec.coordinate(c).range).is_some_and(|(lo, hi)| x < lo - 1e-7 || x > hi + 1e-7)
        };
        let tree = self.walk.tree.iter().any(|e| match e.motion {
            EdgeMotion::Joint { joint, .. } => {
                q[joint].iter().enumerate().any(|(i, &x)| past(joint, i, x))
            }
            _ => false,
        });
        tree || self.walk.cuts.iter().any(|c| {
            c.joint.is_some_and(|j| {
                let near = q[j].first().copied().unwrap_or(0.0);
                let read = c.read_all(self.design, j, &placed, near);
                read.is_some_and(|xs| xs.into_iter().enumerate().any(|(i, x)| past(j, i, x)))
            })
        })
    }

    /// The fewest decimals with which the positions `held`, pasted, leave every joint in its range.
    fn digits(&self, q: &[Vec<f64>], held: &[(MotionRef, f64)]) -> i32 {
        let pasted = |&decimals: &i32| {
            let value = |&(j, at): &(MotionRef, f64)| {
                let unit = in_unit(self.design, j, 1.0).0 - in_unit(self.design, j, 0.0).0;
                let by = rounded(self.design, j, at, decimals)
                    - in_unit(
                        self.design,
                        j,
                        standing_at(&self.design.mech_joints[j.joint], j.component, at),
                    )
                    .0;
                (j, at + by / unit)
            };
            let held: Vec<(MotionRef, f64)> = held.iter().map(value).collect();
            self.holding(q, q.to_vec(), &held).is_some()
        };
        (DECIMALS.0..=DECIMALS.1).find(pasted).unwrap_or(DECIMALS.0)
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
                let valid =
                    self.walk
                        .nudged(self.design, &mut near, nudge, (&is, &mut moving), |p| {
                            read = look(p)
                        });
                valid.then(|| DVector::from_vec(read))
            };
            let here = || DVector::from_vec(look(&is));
            let (change, step) = match (seen(STEP), seen(-STEP)) {
                (Some(a), Some(b)) => (a - b, 2.0 * STEP),
                (Some(a), None) => (a - here(), STEP),
                (None, Some(b)) => (here() - b, STEP),
                (None, None) => (DVector::zeros(look(&is).len()), STEP),
            };
            columns.push(change / (step * self.scale(unknown)));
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

    /// The joints that can be given a position, whether closing the loops has moved each, and how
    /// it goes along the `ways`. `neutral`: as in [`PoseSolution::neutral`].
    fn loose_joints(
        &self,
        ways: &DMatrix<f64>,
        q: &[Vec<f64>],
        (was, is): (&[Option<Transform>], &[Option<Transform>]),
        neutral: Option<&[(usize, usize)]>,
    ) -> Vec<Joint> {
        let design = self.design;
        let takes_one = |joint: usize, component: usize| {
            !design.mech_joints[joint].kind.table().support
                && self.walk.coupling(MotionRef { joint, component }).is_none()
        };
        let mut found: Vec<(f64, Joint)> = Vec::new();
        for (k, &(joint, c)) in self.unknowns.iter().enumerate() {
            let free = neutral.is_none_or(|n| n.contains(&(joint, c)));
            if takes_one(joint, c) && free {
                let at = q[joint][c];
                let along = ways.row(k).transpose();
                let moved = at.abs() * self.scale((joint, c));
                let still = false;
                found.push((
                    moved,
                    Joint {
                        motion: MotionRef {
                            joint,
                            component: c,
                        },
                        at,
                        still,
                        along,
                    },
                ));
            }
        }
        // (Which of the joints that close a loop forces decide, the force balance does not say.)
        for cut in self.walk.cuts.iter().filter(|_| neutral.is_none()) {
            let Some(joint) = cut
                .joint
                .filter(|&j| !design.mech_joints[j].kind.table().support)
            else {
                continue;
            };
            let guess = q[joint].first().copied().unwrap_or(0.0);
            let (Some(drawn), Some(at)) = (
                cut.read_all(design, joint, was, guess),
                cut.read_all(design, joint, is, guess),
            ) else {
                continue;
            };
            let delta = |component: usize, x: f64| {
                if design.mech_joints[joint].kind.angular(component) {
                    wrap_angle(x)
                } else {
                    x
                }
            };
            let slopes = self.slopes(q, |p| {
                let read = cut
                    .read_all(design, joint, p, guess)
                    .unwrap_or_else(|| at.clone());
                read.iter()
                    .zip(&at)
                    .enumerate()
                    .map(|(c, (x, y))| delta(c, x - y))
                    .collect()
            }) * ways;
            for (component, (&before, &value)) in drawn.iter().zip(&at).enumerate() {
                if !takes_one(joint, component) {
                    continue;
                }
                let unit = self.scale((joint, component));
                let along = slopes.row(component).transpose() * unit;
                found.push((
                    delta(component, value - before).abs() * unit,
                    Joint {
                        motion: MotionRef { joint, component },
                        at: value,
                        still: false,
                        along,
                    },
                ));
            }
        }
        let most = found.iter().fold(0.0, |m: f64, (moved, _)| m.max(*moved));
        let still = |(moved, mut joint): (f64, Joint)| {
            joint.still = moved <= TAKES_PART * most;
            joint
        };
        found.into_iter().map(still).collect()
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
    ) -> (Vec<(MotionRef, f64)>, bool) {
        let mut held: Vec<(MotionRef, f64)> = Vec::new();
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
        // A joint that was not moved gets a position only where no moved one has a part in a free
        // motion, and that motion is more than the loops sliding as a whole.
        let takes_part = |j: &Joint| !j.still && j.along.norm() > TAKES_PART;
        if joints.iter().any(takes_part) || slide_as_one(&moves) {
            joints.retain(|j| !j.still);
        }
        let without = |moves: &DMatrix<f64>, along: &DVector<f64>| {
            let part = moves * along;
            moves - part * along.transpose()
        };
        joints.sort_by_key(|j| {
            (
                self.design.mech_joints[j.motion.joint]
                    .coordinate(j.motion.component)
                    .range
                    .is_none(),
                j.motion,
            )
        });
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
            let joint = ((one.motion, one.at), one.along.norm());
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
        held: &[(MotionRef, f64)],
        ((joint, at), speed): ((MotionRef, f64), f64),
        way: &DVector<f64>,
        places: &dyn Fn(&[Option<Transform>]) -> Vec<f64>,
    ) -> bool {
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
            let mut all = held.to_vec();
            all.push((
                joint,
                at + by * speed / self.scale((joint.joint, joint.component)),
            ));
            let there = self.holding(q, there, &all);
            there.is_some_and(|there| apart(&there) > 0.5 * meant.max(TAKES_PART * mm.abs()))
        })
    }
}

/// Whether every motion (a column, three rows for each spot) takes all spots the same way.
fn slide_as_one(moves: &DMatrix<f64>) -> bool {
    let like_first = |(i, v): (usize, &f64), first: &[f64]| (v - first[i % 3]).abs() <= TAKES_PART;
    moves.column_iter().all(|motion| {
        let first: Vec<f64> = motion.iter().take(3).copied().collect();
        motion.iter().enumerate().all(|v| like_first(v, &first))
    })
}

/// How many joints of the emitted machines the call of joint `j` makes, if one of them stands
/// elsewhere than at `at`, so that an edit of the call would move it.
fn shared(design: &Design, stands: &[Option<f64>], j: MotionRef, at: f64) -> Option<usize> {
    let call = design.mech_joints[j.joint].span;
    let at = in_unit(
        design,
        j,
        standing_at(&design.mech_joints[j.joint], j.component, at),
    )
    .0;
    let (mut times, mut differ) = (1, false);
    for (other, spec) in design.mech_joints.iter().enumerate() {
        let motion = MotionRef {
            joint: other,
            component: j.component,
        };
        if other == j.joint || spec.span != call {
            continue;
        }
        let Some(v) = stands.get(motion.slot(design)).copied().flatten() else {
            continue;
        };
        times += 1;
        differ |= (in_unit(design, motion, standing_at(spec, j.component, v)).0 - at).abs() > SAME;
    }
    differ.then_some(times)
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

#[test]
fn repair_holds_only_the_selected_turn() {
    use crate::joint_table::{
        Motion::{About, Along},
        Motions,
    };
    let compiled = crate::pipeline::compile(
        r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let a = box(1mm, 2mm, 3mm);
    let b = box(3mm, 2mm, 1mm);
    let p = cylinder(1mm, 1mm, datum_z());
    let s = Seat { d: 1mm };
    rest(provide(a.a,s,p),provide(b.b,s,p));
    emit assembly(a,b);
}
"#,
    );
    let mut d = compiled.design.expect("design");
    let kind = MechKind::Motions(Motions::new(&[Along(0), About(2)]).expect("two motions"));
    d.mech_joints[0].kind = kind;
    d.connectors[0].kind = kind.connector(0);
    let q = vec![vec![2.0, 0.0]];
    let graph = crate::assembly::build_graph(&d);
    let walk = FastWalk::build(&d, &graph, &q);
    let leg = Leg::new(&d, &walk, fixed_coordinates(&d), q.clone(), q.clone());
    let turn = MotionRef {
        joint: 0,
        component: 1,
    };
    let angle = std::f64::consts::FRAC_PI_6;
    let pose = leg
        .holding(&q, q.clone(), &[(turn, angle)])
        .expect("free joint");
    assert_eq!(pose[0], [2.0, angle]);
    assert_eq!(written(&d, turn, rounded(&d, turn, angle, 6), 6), "30deg");
}
