//! What a PATH says of a sweep along it, between the sweep's samples.
//!
//! A sweep reads its poses at samples and at the midpoints between them. A path can show one
//! and the same pose at all of them and still swing the carriage to and fro in between: a ripple
//! whose waves fall in step with the samples, a circle traced again and again. What the poses
//! show is then no bound on the motion. The path itself is: between two coordinates `L` mm apart,
//! over which its frame turns through `Θ` ([`crate::path_frame::Rail::turning`], every bend
//! added up), a point `r` mm from the frame's origin travels at most `L + Θ·r`, wherever the
//! frame comes out ([`PathSweep::between`]). That holds for every pair whose relative motion is
//! the path's own: a member rigid with the track and one rigid with the carriage, and the
//! pinions a `rack_drive` rolls on the way (their turn is bounded by the pitch point's travel over
//! the pitch radius).
//!
//! What hangs on the path through a LOOP (a link from the carriage to a slide), and a spring's
//! seats, has no such bound: it is read off the poses like any linkage, which is sound only while
//! the path does not bend back between two samples ([`PathSweep::unresolved`]); a sweep whose
//! samples leave that open is INDETERMINATE.

use super::rolling::Rolling;
use super::{corner_travel, MOTION_STEP_MM, RESOLVED};
use crate::assembly::{interface_member_frame, AssemblyEdge, AssemblyGraph, Transform};
use crate::geom::BBox;
use crate::ir::{Design, MotionRef};
use crate::mechanism::gears::{gcd, Coupling, Rate};
use crate::mechanism::FastWalk;
use crate::path_rail::PathRailSpec;

/// How much more (relative) than [`crate::path_frame::Rail::turning`] a path is taken to turn: far
/// above what its stations can miss.
pub(crate) const TURN_SLACK: f64 = 1.01;
/// The turn (rad) of a pinion between two poses from which they no longer show it.
const SPIN_SEEN: f64 = 1.0;
/// The most intervals [`off_phase`] looks into.
const OFF_PHASE: usize = 16;

/// How two members move past each other between two coordinates, by the path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PathTravel {
    /// No point of the moving one that meets the other anywhere on the way travels further past it
    /// (mm) — nor does any other point of it, where the other does not turn on a pinion's axis.
    pub travel: f64,
    /// At most how much of that the two end poses cannot show (mm): bends the path undoes on the
    /// way, turns of a pinion too far to be told from their ends.
    pub hidden: f64,
}

/// A stretch of the driven path between two coordinates ([`PathSweep::span`]).
#[derive(Clone, Copy, Debug)]
pub(super) struct Span {
    from_to: [f64; 2],
    /// Its length (mm).
    run: f64,
    /// How far the path is taken to turn over it, and how much of that its ends do not show (rad).
    turning: f64,
    back: f64,
    /// The path frame's origin at its ends, in the path's coordinates.
    ends: Option<[[f64; 3]; 2]>,
}

/// Which part of a sweep along a path a member belongs to.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Side {
    /// Rigid with the track, with the carriage.
    Track,
    Carriage,
    /// Turned by the racks of the path: `by` are the pivots from the track or the carriage outward to it, each with
    /// what turns it and its axis (the `+Z` of a frame, world, build pose).
    Turned {
        by: Vec<(Coupling, Transform)>,
        on_track: bool,
    },
    /// Anything else: only the poses tell how it moves.
    Loose,
}

/// A member's part in the path's motion.
#[derive(Clone, Debug)]
struct Rider {
    on_track: bool,
    /// The pivots between the track or the carriage and it, in this order. (Where no path is driven every
    /// rider counts as on the track: the body that all chains start from.)
    spins: Vec<Spin>,
    /// The axis of each, the `+Z` of a frame (world, build pose).
    axes: Vec<Transform>,
    /// The points that bound it, on the track's side in the path's coordinates, on the
    /// carriage's from the path frame's origin; every point of it lies within `grow` of their hull.
    points: Vec<[f64; 3]>,
    grow: f64,
}

/// How far a pivot may turn on a stretch of the drive: `run` rad for every mm (or rad) that this one goes and
/// `bend` rad for every rad that the frame of its path turns.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Spin {
    motion: MotionRef,
    /// The farthest that any point it carries gets from its axis, whatever the pivots further out do (mm).
    arm: f64,
    /// For translation, the full stroke (mm). The rates then count mm instead of radians.
    stroke: Option<f64>,
    rate: Rate,
    /// Several racks turn it: it may turn back on a bend, which its ends do not show.
    mixed: bool,
    /// How many turns the body it carries makes about its axis for one of the pivot that is driven, exactly: a fraction
    /// with nothing left to divide by.
    turns: Option<(i128, i128)>,
}

impl Spin {
    fn of(motion: MotionRef, rate: Rate, mixed: bool) -> Spin {
        Spin {
            motion,
            arm: 0.0,
            stroke: None,
            rate,
            mixed,
            turns: None,
        }
    }

    /// How far it goes at most on `span` of the drive.
    fn over(&self, span: &Span) -> f64 {
        if span.turning.is_finite() {
            self.rate.over(span.run, span.turning)
        } else {
            f64::INFINITY
        }
    }

    fn exactly(self, turns: (i128, i128)) -> Spin {
        Spin {
            turns: Some(turns),
            ..self
        }
    }

    /// The same pivot where its second part carries its first one.
    fn back(self) -> Spin {
        Spin {
            turns: self.turns.map(|(turns, of)| (-turns, of)),
            ..self
        }
    }
}

/// How far a body gets from the pivots it hangs on, followed from the innermost one outward.
#[derive(Default)]
struct Reach {
    axis: Option<Transform>,
    /// Its farthest point from that axis, and from the origin of its frame (mm).
    radius: f64,
    reach: f64,
}

impl Reach {
    /// The next pivot, its axis the `+Z` of `axis`: what the inner ones carry keeps its distances from the inner
    /// axis, and that axis its own from this one. Returns the farthest distance from this axis.
    fn extend(&mut self, axis: Transform, vertices: &[[f64; 3]; 8]) -> f64 {
        let own = axis.inverse();
        let radial = |p: [f64; 3]| {
            let [x, y, _] = own.apply(p);
            x.hypot(y)
        };
        if let Some(inner) = self.axis {
            let [x, y, _] = own.apply_dir(inner.z_axis());
            self.radius += radial(inner.trans) + x.hypot(y) * self.reach;
            self.reach += norm(sub(inner.trans, axis.trans));
        } else {
            for &p in vertices {
                self.radius = self.radius.max(radial(p));
                self.reach = self.reach.max(norm(sub(p, axis.trans)));
            }
        }
        self.axis = Some(axis);
        self.radius
    }
}

/// What a sweep drives, a `rail_along` or (without one) a pivot that turns others, and how each member rides on it.
struct Driven<'a> {
    curves: Option<super::coupled::Curves<'a>>,
    rail: Option<&'a PathRailSpec>,
    riders: Vec<Option<Rider>>,
    paths: Vec<Following<'a>>,
    /// The farthest point of anything off the track's body from the frame's origin, at the
    /// build pose.
    reach: f64,
}

/// A carriage on a curved path, driven by a rack or a prescribed motion.
struct Following<'a> {
    design: &'a Design,
    rail: &'a PathRailSpec,
    by: Coupling,
    driver: MotionRef,
    base: Vec<Vec<f64>>,
}

impl Following<'_> {
    fn across(
        &self,
        span: &Span,
        curves: Option<&super::coupled::Curves>,
        run: f64,
    ) -> (f64, f64, f64) {
        if let Some(curves) = curves.filter(|c| c.excursion(self.by.follower).is_some()) {
            let Some(values) = curves.positions(self.by.follower, span.from_to) else {
                let turn = self
                    .rail
                    .frames
                    .0
                    .turn_radius()
                    .map_or(f64::INFINITY, |radius| TURN_SLACK * run / radius);
                return (run, turn, turn);
            };
            return values
                .windows(2)
                .fold((0., 0., 0.), |(run, turn, back), w| {
                    let (u, t, b) = self.segment(w[0], w[1]);
                    (run + u, turn + t, back + b)
                });
        }
        let [Some(a), Some(b)] = span
            .from_to
            .map(|v| self.by.at(self.design, &self.base, Some((self.driver, v))))
        else {
            return (f64::INFINITY, f64::INFINITY, f64::INFINITY);
        };
        self.segment(a, b)
    }

    fn segment(&self, a: f64, b: f64) -> (f64, f64, f64) {
        let (s, t) = (self.rail.shown(a), self.rail.shown(b));
        let turn = self.rail.frames.0.turning(s, t);
        (
            (b - a).abs(),
            turn.map_or(f64::INFINITY, |t| t * TURN_SLACK),
            bends_back(self.rail, a, b),
        )
    }
}

/// Another `rail_along` the sweep may move along with its driver (through a loop).
struct Dependent<'a> {
    joint: usize,
    rail: &'a PathRailSpec,
    edge: AssemblyEdge,
    f_track: Transform,
    f_carriage: Transform,
    reach: f64,
    /// Its coordinate at the build pose, when it can be read.
    start: Option<f64>,
}

/// What the paths of a design say of one sweep (see the module docs).
#[derive(Default)]
pub(super) struct PathSweep<'a> {
    driven: Option<Driven<'a>>,
    dependents: Vec<Dependent<'a>>,
    /// Some member's motion has no bound from the path.
    pub loose: bool,
    /// Its samples leave open how a path runs between them ([`PathSweep::unresolved`]).
    pub open: bool,
    /// The driven path's frames could not be read.
    unread: bool,
    unbounded: Option<String>,
    /// It drives gears: a pair gets samples for every turn that they make ([`PathSweep::turns`]).
    pub geared: bool,
    /// Which rigid body each member is of (its lowest member; empty: not asked).
    body: Vec<usize>,
    tied: Tied,
    /// The motions that need not run evenly between two samples: a `couple` by a table or a function, and what a
    /// train passes it on to.
    bent: std::collections::BTreeSet<MotionRef>,
}

/// Train joints whose motion between samples cannot be bounded.
#[derive(Default)]
struct Tied {
    joints: Vec<usize>,
    /// The first carriage for which the train gives no bound.
    carriage: Option<(usize, &'static str)>,
    /// Per joint which members hang on it.
    below: Vec<Vec<bool>>,
    /// One of them closes or moves a loop: everything in motion may move with it.
    all: bool,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|k| a[k] - b[k])
}

fn norm(a: [f64; 3]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn corners(b: &BBox) -> [[f64; 3]; 8] {
    std::array::from_fn(|c| {
        std::array::from_fn(|k| if c >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    })
}

/// The bends of `rail` between coordinates `u0` and `u1` that its two frames there do not show
/// (rad): how far it turns more than the angle between them. Infinite where it cannot be read.
fn bends_back(rail: &PathRailSpec, u0: f64, u1: f64) -> f64 {
    let (s0, s1) = (rail.shown(u0), rail.shown(u1));
    match (rail.frames.0.turning(s0, s1), rail.frames.0.angle(s0, s1)) {
        (Some(turning), Some(angle)) => (turning - angle).max(0.0),
        _ => f64::INFINITY,
    }
}

impl Rider {
    /// How many pivots, from the innermost one on, both hang on: these move neither past the other.
    fn common(&self, other: &Rider) -> usize {
        let both = self.spins.iter().zip(&other.spins);
        both.take_while(|(a, b)| self.on_track == other.on_track && a.motion == b.motion)
            .count()
    }

    /// After how many turns of the driven pivot every pivot between the two has made whole turns, the fewest. `None`: that
    /// is not known, or none of them turns.
    fn period(&self, other: &Rider) -> Option<(i128, i128)> {
        let common = self.common(other);
        let mut out: Option<(i128, i128)> = None;
        for spin in self.spins[common..].iter().chain(&other.spins[common..]) {
            let (turns, of) = spin.turns?;
            if turns == 0 {
                continue;
            }
            // It comes back after `of / turns`, and what comes back after `p / q` and after that comes back after the least
            // common multiple of the numbers above the line over the greatest common divisor of those below it.
            let (p, q) = out.unwrap_or((of, turns));
            let above = (p / gcd(p, of)).checked_mul(of)?;
            out = Some((above, gcd(q, turns)));
        }
        out
    }

    /// The farthest any point of it is from the path frame's origin on the stretch `span`.
    fn reach(&self, span: &Span) -> f64 {
        let far = |o: [f64; 3]| {
            self.points
                .iter()
                .map(|p| norm(sub(*p, o)))
                .fold(0.0, f64::max)
        };
        self.grow
            + match (self.on_track, span.ends) {
                (false, _) => far([0.0; 3]),
                // Seen from the track the frame's origin runs along the path: no farther from
                // it, anywhere between, than half the way past the farther of its two ends.
                (true, Some([a, b])) => far(a).max(far(b)) + 0.5 * span.run,
                (true, None) => f64::INFINITY,
            }
    }
}

/// How far (mm) a turn of `turn` rad carries a point `reach` mm out: none when nothing turns,
/// however far out that is.
fn swing(turn: f64, reach: f64) -> f64 {
    if turn <= 0.0 {
        0.0
    } else if turn.is_finite() && reach.is_finite() {
        turn * reach
    } else {
        f64::INFINITY
    }
}

/// The body a member hangs on (whether it is the track's) and the pivots from there to it, with their axes.
type Chain = (bool, Vec<(Spin, Transform)>);

impl<'a> Driven<'a> {
    /// The `rail_along` (`joint`) with its track's and its carriage's mate frames `(wa, wb)` and the
    /// members' boxes, all in the world at the build pose; `sides` says how each member moves.
    fn new(
        design: &Design,
        (joint, rail): (usize, &'a PathRailSpec),
        (wa, wb): (Transform, Transform),
        boxes: &[Option<BBox>],
        sides: &[Side],
    ) -> Driven<'a> {
        // (Another path that rolls one of its racks moves in a way nobody knows.)
        let still = |m: MotionRef| path_rail(design, m.joint).is_none();
        let spin = |(c, axis): &(Coupling, Transform)| {
            let rate = c.rate(design, joint.into(), &still)?;
            Some((Spin::of(c.follower, rate, c.racks.len() > 1), *axis))
        };
        let chain = |side: &Side| match side {
            Side::Track => Some((true, Vec::new())),
            Side::Carriage => Some((false, Vec::new())),
            Side::Turned { by, on_track } => {
                let spins: Option<Vec<_>> = by.iter().map(spin).collect();
                Some((*on_track, spins?))
            }
            Side::Loose => None,
        };
        let chains: Vec<Option<Chain>> = sides.iter().map(chain).collect();
        Driven::on(Some((rail, wa, wb)), boxes, &chains)
    }

    /// `path`: the driven one with its two mate frames. `chains`: per member the body it hangs on and the
    /// pivots from there to it, each with its axis (world, build pose); `None`: nobody knows how it moves.
    fn on(
        path: Option<(&'a PathRailSpec, Transform, Transform)>,
        boxes: &[Option<BBox>],
        chains: &[Option<Chain>],
    ) -> Driven<'a> {
        // World points of the build pose in the path's coordinates.
        let to_path = path.map(|(rail, wa, _)| rail.home_frame.compose(&wa.inverse()));
        let origin = path.map_or([0.0; 3], |(_, _, wb)| wb.trans);
        let place = |on_track: bool, p: [f64; 3]| match (on_track, &to_path) {
            (true, Some(to_path)) => to_path.apply(p),
            _ => sub(p, origin),
        };
        let rider = |(chain, b): (&Option<Chain>, &Option<BBox>)| {
            let (on_track, chain) = chain.as_ref()?;
            let vertices = corners(b.as_ref()?);
            let mut reach = Reach::default();
            let mut spins: Vec<Spin> = (chain.iter().rev())
                .map(|(spin, axis)| {
                    let mut arm = reach.extend(*axis, &vertices);
                    if let Some(stroke) = spin.stroke {
                        reach.reach += stroke;
                        reach.radius = reach.reach;
                        arm = reach.reach;
                    }
                    Spin { arm, ..*spin }
                })
                .collect();
            spins.reverse();
            Some(Rider {
                on_track: *on_track,
                spins,
                axes: chain.iter().map(|(_, axis)| *axis).collect(),
                points: match reach.axis {
                    Some(axis) => vec![place(*on_track, axis.trans)],
                    None => vertices.iter().map(|&p| place(*on_track, p)).collect(),
                },
                grow: reach.reach,
            })
        };
        let off_track = |chain: &Option<Chain>| !matches!(chain, Some((true, _)));
        let reach = (chains.iter().zip(boxes))
            .filter(|(chain, _)| off_track(chain))
            .filter_map(|(_, b)| b.as_ref())
            .flat_map(corners)
            .map(|p| norm(sub(p, origin)))
            .fold(0.0, f64::max);
        Driven {
            curves: None,
            rail: path.map(|p| p.0),
            riders: chains.iter().zip(boxes).map(rider).collect(),
            paths: Vec::new(),
            reach,
        }
    }

    /// How far `m` goes past `other` on `span`. Only a point of `m` that is in `other` at some pose between counts: bodies
    /// whose gaps at the ends cover its way never meet, and what two of them share grows by such points alone. Set the
    /// joints between the two from that pose to an end one after the other, the one next to `other` first. Each finds the
    /// point as far from its axis as it was when it met: no farther than any point of `m` gets, and, since it was in
    /// `other` too, no farther than any of these. So EITHER arm will do for a joint, however often it turns: here that of
    /// the body which the joint carries (for `other` with the way so far on top, more than is needed). For a point that
    /// meets nothing it is no bound: seen from a turning body a far one goes round on its whole circle.
    fn between(&self, m: &Rider, other: &Rider, span: &Span) -> PathTravel {
        let mut out = PathTravel {
            travel: 0.0,
            hidden: 0.0,
        };
        let common = m.common(other);
        if m.on_track != other.on_track {
            let reach = m.reach(span);
            out.travel = span.run + swing(span.turning, reach);
            out.hidden = swing(span.back, reach);
        }
        for (r, met) in [(m, false), (other, true)] {
            for spin in &r.spins[common..] {
                // (`bend`: how much of the turn its two ends do not show.)
                let (turn, bend) = (self.curves.as_ref())
                    .and_then(|curves| curves.travel(spin.motion, span.from_to))
                    .unwrap_or_else(|| (spin.over(span), 0.0));
                if !turn.is_finite() {
                    return PathTravel {
                        travel: f64::INFINITY,
                        hidden: f64::INFINITY,
                    };
                }
                let arm = if met { spin.arm + out.travel } else { spin.arm };
                if spin.stroke.is_some() {
                    out.hidden += bend;
                    if let Some(path) = self.paths.iter().find(|p| p.by.follower == spin.motion) {
                        let (run, turning, back) = path.across(span, self.curves.as_ref(), turn);
                        out.travel += run + swing(turning, arm + run);
                        out.hidden += swing(back, arm + run);
                    } else {
                        out.travel += turn;
                        if spin.mixed && span.turning > 0.0 {
                            out.hidden += turn;
                        }
                    }
                    continue;
                }
                let swung = swing(turn, arm);
                out.travel += swung;
                if turn > SPIN_SEEN || (spin.mixed && span.turning > 0.0) {
                    out.hidden += swung;
                } else {
                    out.hidden += swing(bend, arm);
                }
            }
        }
        out
    }
}

pub(super) use crate::path_rail::of_joint as path_rail;

/// Whether the members of edge `e` are joined by the other edges too: a joint on a loop.
fn on_a_loop(graph: &AssemblyGraph, e: usize) -> bool {
    let (from, to) = (graph.edges[e].a, graph.edges[e].b);
    let mut seen = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if m == to {
            return true;
        }
        if std::mem::replace(&mut seen[m], true) {
            continue;
        }
        for (_, o) in graph.edges.iter().enumerate().filter(|&(k, _)| k != e) {
            if o.a == m {
                stack.push(o.b);
            } else if o.b == m {
                stack.push(o.a);
            }
        }
    }
    false
}

/// What a sweep of joint `j` turns through trains of gears and racks.
pub(super) struct Turned {
    pub(super) driver: MotionRef,
    pub(super) walk: FastWalk,
    /// Per motion, a coordinate the sweep does not touch.
    still: Vec<Vec<bool>>,
}

impl Turned {
    /// `set`, `held`, `settled`: see [`PathSweep::of_mechanism`].
    pub(super) fn of(
        design: &Design,
        graph: &AssemblyGraph,
        (driver, set): (impl Into<MotionRef>, &[usize]),
        held: &dyn Fn(usize) -> bool,
        settled: bool,
    ) -> Turned {
        let driver = driver.into();
        let j = driver.joint;
        let walk = FastWalk::led_by(design, graph, &crate::mechanism::drawn(design), set);
        let joints = 0..design.mech_joints.len();
        let felt: Vec<Vec<usize>> = joints.clone().map(|k| walk.felt_by(k)).collect();
        // The loops that the drive moves, directly or through another one: only their joints move with it.
        let closes = |c: &crate::mechanism::CutEdge| c.joint == Some(j);
        let mut moved: Vec<bool> = walk.cuts.iter().map(closes).collect();
        felt[j].iter().for_each(|&c| moved[c] = true);
        for _ in 0..=moved.len() {
            for (k, felt) in felt.iter().enumerate() {
                if k != j && !held(k) && felt.iter().any(|&c| moved[c]) {
                    felt.iter().for_each(|&c| moved[c] = true);
                }
            }
        }
        let closed = |k: usize| {
            let mut cuts = walk.cuts.iter().zip(&moved);
            cuts.any(|(c, moved)| *moved && c.joint == Some(k))
        };
        let mut still: Vec<Vec<bool>> = joints
            .map(|k| {
                let fixed = held(k) || !settled && !closed(k) && !felt[k].iter().any(|&c| moved[c]);
                design.mech_joints[k]
                    .coordinates()
                    .enumerate()
                    .map(|(component, spec)| {
                        let m = MotionRef {
                            joint: k,
                            component,
                        };
                        m != driver && (fixed || spec.at.is_some() || set.contains(&m.slot(design)))
                    })
                    .collect()
            })
            .collect();
        for c in &walk.couplings {
            let fixed = c.sources().all(|s| s.get(&still) == Some(&true));
            if let Some(value) = c.follower.get_mut(&mut still) {
                *value = fixed;
            }
        }
        Turned {
            driver,
            walk,
            still,
        }
    }

    fn is_still(&self, k: usize) -> bool {
        self.still
            .get(k)
            .is_some_and(|row| row.iter().all(|&fixed| fixed))
    }

    pub(super) fn fixed(&self, motion: MotionRef) -> bool {
        motion.get(&self.still) == Some(&true)
    }

    /// Whether the drive turns another pivot through gears or racks.
    fn turns_others(&self) -> bool {
        self.walk.couplings.iter().any(|c| c.follows(self.driver))
    }

    /// How far pivot `k` turns with the drive. `None`: no bound.
    fn spin(&self, design: &Design, k: usize) -> Option<Spin> {
        let joint = design.mech_joints.get(k)?;
        if joint.kind.table().axial_travel() {
            let travel = joint.kind.motion(k, crate::joint_table::Motion::Along(2))?;
            if k == self.driver.joint && path_rail(design, k).is_some() {
                return None;
            }
            let mut spin = if k == self.driver.joint {
                Spin::of(travel, Rate::ONE, false)
            } else {
                let c = self.walk.coupling(travel)?;
                let r = c.inverse?;
                if path_rail(design, k).is_some()
                    && c.racks.iter().filter(|r| r.rail == self.driver).count() > 1
                {
                    return None;
                }
                let radius = design.rack_drives.get(r.drive)?.pitch_radius();
                let Rate { run, bend } = c.rate(design, self.driver, &|s| self.fixed(s))?;
                let rate = Rate {
                    run: run * radius,
                    bend: bend * radius,
                };
                Spin::of(travel, rate, c.racks.len() > 1)
            };
            let (lo, hi) = joint.coordinate(travel.component).range?;
            spin.stroke = Some(hi - lo);
            return Some(spin);
        }
        if !joint.kind.table().axial_turn() {
            return None;
        }
        let turn = joint.kind.motion(k, crate::joint_table::Motion::About(2))?;
        if k == self.driver.joint {
            return Some(Spin::of(turn, Rate::ONE, false).exactly((1, 1)));
        }
        if self.is_still(k) {
            return Some(Spin::of(turn, Rate::default(), false).exactly((0, 1)));
        }
        let c = self.walk.coupling(turn)?;
        let rate = c.rate(design, self.driver, &|s| self.fixed(s))?;
        let spin = Spin::of(turn, rate, c.racks.len() > 1);
        Some(match design.mech_joints[self.driver.joint].kind {
            kind if kind.table().axial_turn() => Spin {
                turns: c.turns_with(self.driver),
                ..spin
            },
            _ => spin,
        })
    }

    /// The pivots of trains that a loop turns through a pivot or a rack.
    /// `curves`: what the drive does to joints that a `couple` ties. `bounded`: whether the sweep knows how the two sides of
    /// a joint move past each other.
    fn tied(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        curves: Option<&super::coupled::Curves>,
        bounded: impl Fn(usize) -> bool,
    ) -> Tied {
        let mut tied = Tied::default();
        let edge = |k: usize| {
            let turned = |e: &crate::mechanism::TreeEdge| matches!(e.motion, crate::mechanism::EdgeMotion::Joint { joint, .. } if joint == k);
            self.walk.tree.iter().position(turned)
        };
        let is_on_a_loop = |k: usize| {
            let at = edge(k).map(|i| self.walk.tree[i].connector);
            let at = graph.edges.iter().position(|e| Some(e.connector) == at);
            at.is_none_or(|e| on_a_loop(graph, e))
        };
        for c in &self.walk.couplings {
            let j = c.follower.joint;
            if c.inverse.is_some() && !self.is_still(j) && !bounded(j) {
                tied.carriage
                    .get_or_insert((j, design.mech_joints[j].kind.form()));
                tied.joints.push(j);
            }
            // (A curve runs from the drive alone. Without a place among the riders it bounds nothing.)
            let traced = curves.is_some_and(|curves| curves.excursion(c.follower).is_some());
            if traced && bounded(j) {
                continue;
            }
            let moved = |s: &usize| *s != self.driver.joint && !self.is_still(*s);
            if c.racks.iter().any(|r| moved(&r.rail.joint)) {
                tied.joints.push(j);
            }
            if c.of.is_empty() {
                continue;
            }
            let by: Vec<usize> = c.sources().map(|m| m.joint).filter(moved).collect();
            if by.is_empty() {
                continue;
            }
            let pivots = c.of.iter().map(|s| s.0.joint).filter(|s| by.contains(s));
            let mut all: Vec<usize> = std::iter::once(c.follower.joint).chain(pivots).collect();
            let on: Vec<usize> = all.iter().copied().filter(|&k| is_on_a_loop(k)).collect();
            if let [own] = on[..] {
                all.retain(|&k| k != own);
            }
            tied.joints.extend(all);
        }
        tied.joints.sort_unstable();
        tied.joints.dedup();
        for &k in &tied.joints {
            match edge(k) {
                Some(e) => tied.below.push(self.walk.below(e)),
                None => tied.all = true,
            }
            tied.all |= is_on_a_loop(k);
        }
        tied
    }
}

/// Whether a pinion rolls on a straight rack beside a `rail` or `slide`.
fn rolls_beside(graph: &AssemblyGraph) -> bool {
    crate::path_rail::seat::tied(graph).any(|(_, t)| !t.on_path)
}

/// How fast the train that `driver` drives turns a pivot at most, its own among them. Zero without gears and without racks
/// beside a plain rail.
pub(super) fn fastest(design: &Design, graph: &AssemblyGraph, driver: MotionRef) -> Rate {
    if graph.gears.is_empty() && !rolls_beside(graph) {
        return Rate::default();
    }
    let walk = FastWalk::led_by(
        design,
        graph,
        &crate::mechanism::drawn(design),
        &[driver.slot(design)],
    );
    walk.fastest(design, driver)
}

impl<'a> PathSweep<'a> {
    /// The sweep of joint `j` as the SOLVER poses it: the joints `held` stay at their
    /// coordinate, and of the others only one on a loop can move with `j` (or any, where the
    /// poses are `settled` on springs), and the pivot of a `rack_drive`. `base` and `boxes`: the
    /// members' placements and world boxes at the build pose. `set`: the joints whose coordinate the sweep
    /// gives, `j` among them.
    pub(super) fn of_mechanism(
        design: &'a Design,
        graph: &AssemblyGraph,
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        coords: &[Vec<f64>],
        (driver, set): (impl Into<MotionRef>, &[usize]),
        held: &dyn Fn(usize) -> bool,
        settled: bool,
    ) -> PathSweep<'a> {
        let joint = |e: &AssemblyEdge| design.connectors.get(e.connector)?.kind.mech_joint();
        // (Every other design's sweeps have nothing to ask a path or a train.)
        let is_path = |e: &AssemblyEdge| joint(e).is_some_and(|k| path_rail(design, k).is_some());
        if design.couples.is_empty()
            && graph.gears.is_empty()
            && !rolls_beside(graph)
            && !graph.edges.iter().any(is_path)
        {
            return PathSweep::default();
        }
        let train = Turned::of(design, graph, (driver, set), held, settled);
        let loops = |k: usize, e: usize| !held(k) && (settled || on_a_loop(graph, e));
        PathSweep::of_train(design, graph, (base, boxes), coords, &train, &loops)
    }

    /// [`PathSweep::of_mechanism`] with what the drive turns known. `loops`: whether joint `k` of edge `e` moves
    /// with a loop, or may.
    fn of_train(
        design: &'a Design,
        graph: &AssemblyGraph,
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        coords: &[Vec<f64>],
        train: &Turned,
        loops: &dyn Fn(usize, usize) -> bool,
    ) -> PathSweep<'a> {
        let joint = |e: &AssemblyEdge| design.connectors.get(e.connector)?.kind.mech_joint();
        let j = train.driver.joint;
        let n = graph.parts.len();
        let mut steps = Vec::new();
        let moves: Vec<bool> = graph
            .edges
            .iter()
            .enumerate()
            .map(|(i, e)| {
                joint(e).is_some_and(|k| {
                    // A slide on a loop may spin even where its travel is given, by a train or by a `couple`.
                    if design.mech_joints[k].kind.table().spin && on_a_loop(graph, i) {
                        return true;
                    }
                    let moving = k == j
                        || crate::path_rail::seat::is_rolled(graph, k)
                        || !train.is_still(k)
                        || loops(k, i);
                    if moving {
                        steps.push((e, k));
                    }
                    moving
                })
            })
            .collect();
        // The bodies: members joined by edges that do not move.
        let mut body: Vec<usize> = (0..n).collect();
        for _ in 0..n {
            let mut changed = false;
            for (e, _) in graph.edges.iter().zip(&moves).filter(|(_, m)| !**m) {
                let (Some(&a), Some(&b)) = (body.get(e.a), body.get(e.b)) else {
                    continue;
                };
                if a != b {
                    let low = a.min(b);
                    body[e.a] = low;
                    body[e.b] = low;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let world = |iface: usize, m: usize| -> Option<Transform> {
            let f = interface_member_frame(design, iface, graph.parts.get(m)?.shape).ok()??;
            Some(base.get(m).copied().flatten()?.compose(&f))
        };
        let edge_of = |k| graph.joint_edge(design, k);
        let frames = |e: &AssemblyEdge| {
            let c = design.connectors.get(e.connector)?;
            Some((world(c.a, e.a)?, world(c.b, e.b)?))
        };
        let mut out = PathSweep::default();
        let driven = path_rail(design, j).zip(edge_of(j)).and_then(|(rail, e)| {
            let (track, carriage) = (body[e.a], body[e.b]);
            if track == carriage {
                return None;
            }
            Some((rail, frames(e)?, [(track, true), (carriage, false)]))
        });
        // (The couplings stand in the order of what they depend on.)
        for c in &train.walk.couplings {
            let by_law = c.prescribed.is_some_and(|(i, _)| {
                !matches!(
                    design.couples[i].law,
                    crate::mechanism::couple::Law::Ratio(_)
                )
            });
            let racked = c
                .racks
                .iter()
                .chain(&c.inverse)
                .any(|r| out.bent.iter().any(|m| m.joint == r.rail.joint));
            if by_law || racked || c.sources().any(|m| out.bent.contains(&m)) {
                out.bent.insert(c.follower);
            }
        }
        // The pivots whose turn the drive bounds, and every body that hangs on such ones only.
        let prescribed = train
            .walk
            .couplings
            .iter()
            .any(|c| c.prescribed.is_some() && !train.fixed(c.follower));
        let curves = if prescribed {
            let limits = design.motion_coordinate(train.driver.slot(design)).range;
            match limits
                .and_then(|range| super::coupled::Curves::of(design, train, range, coords).ok())
            {
                Some(curves) => Some(curves),
                None => {
                    out.unbounded =
                        Some("the coupled motion between samples cannot be bounded".into());
                    None
                }
            }
        } else {
            None
        };
        // The one motion of joint `k`, where a curve says how far the drive alone takes it.
        let traced = |k: usize| {
            let table = design.mech_joints[k].kind.table();
            let &[way] = table.motions() else {
                return None;
            };
            let m = design.mech_joints[k].kind.motion(k, way)?;
            Some((m, curves.as_ref()?.excursion(m)?))
        };
        let spins: Vec<(usize, usize, Spin, Transform)> = steps
            .into_iter()
            .filter_map(|(e, k)| {
                let own = train.spin(design, k);
                let spin = if let Some((m, travel)) = traced(k) {
                    let kind = design.mech_joints[k].kind;
                    if !kind.table().axial_turn()
                        && !kind.table().straight_travel()
                        && (kind.path().is_none() || k == j)
                    {
                        return None;
                    }
                    let mut spin = Spin::of(m, Rate::default(), false);
                    if kind.angular(m.component) {
                        // (Teeth alone between the drive and it: its turns are known as without a `couple`.)
                        spin.turns = own.and_then(|own| own.turns);
                    } else {
                        spin.stroke = Some(travel);
                    }
                    spin
                } else {
                    own?
                };
                let (a, b) = frames(e)?;
                let axis = if spin.stroke.is_some() { b } else { a };
                Some((body[e.a], body[e.b], spin, axis))
            })
            .collect();
        let turning = edge_of(j).filter(|_| prescribed || train.turns_others());
        let roots = match (&driven, turning) {
            (Some((_, _, roots)), _) => roots.to_vec(),
            (None, Some(e)) => vec![(body[e.a], true)],
            (None, None) => Vec::new(),
        };
        let mut chains: Vec<Option<Chain>> = vec![None; n];
        for &(root, on_track) in &roots {
            chains[root] = Some((on_track, Vec::new()));
        }
        for _ in 0..n {
            let mut grown = false;
            for &(a, b, spin, axis) in &spins {
                let (from, to, spin) = match (&chains[a], &chains[b]) {
                    (Some(_), None) => (a, b, spin),
                    (None, Some(_)) => (b, a, spin.back()),
                    _ => continue,
                };
                let mut chain = chains[from].clone();
                if let Some((_, chain)) = &mut chain {
                    chain.push((spin, axis));
                }
                chains[to] = chain;
                grown = true;
            }
            if !grown {
                break;
            }
        }
        let chains: Vec<Option<Chain>> = body.iter().map(|&b| chains[b].clone()).collect();
        out.loose = roots.is_empty() || chains.contains(&None);
        out.driven = (!roots.is_empty()).then(|| {
            let path = driven.map(|(rail, (wa, wb), _)| (rail, wa, wb));
            let mut out = Driven::on(path, boxes, &chains);
            out.curves = curves;
            for c in &train.walk.couplings {
                let traced = out
                    .curves
                    .as_ref()
                    .is_some_and(|curves| curves.excursion(c.follower).is_some());
                if !traced && (c.inverse.is_none() || !c.follows(train.driver)) {
                    continue;
                }
                if let Some(rail) = path_rail(design, c.follower.joint) {
                    out.paths.push(Following {
                        design,
                        rail,
                        by: c.clone(),
                        driver: train.driver,
                        base: crate::mechanism::full_coords(design, coords),
                    });
                }
            }
            out
        });
        if prescribed && out.loose {
            out.unbounded = Some("a loop or path moves with a coupled joint and its travel between samples cannot be bounded".into());
        }
        out.loose |= out.unbounded.is_some();
        out.geared = path_rail(design, j).is_none() || !graph.gears.is_empty();
        let tied = train.tied(
            design,
            graph,
            out.driven.as_ref().and_then(|d| d.curves.as_ref()),
            |k| edge_of(k).is_some_and(|e| out.bounds(e.a, e.b)),
        );
        out.tied = tied;
        out.unread = out.driven.is_none() && path_rail(design, j).is_some();
        for (e, moves) in graph.edges.iter().zip(&moves) {
            let Some((k, rail)) = joint(e)
                .filter(|&k| k != j && *moves)
                .and_then(|k| Some((k, path_rail(design, k)?)))
            else {
                continue;
            };
            let Some(c) = design.connectors.get(e.connector) else {
                continue;
            };
            let frame = |iface: usize, m: usize| {
                interface_member_frame(design, iface, graph.parts.get(m)?.shape).ok()?
            };
            let (Some(f_track), Some(f_carriage), Some((_, wb))) =
                (frame(c.a, e.a), frame(c.b, e.b), frames(e))
            else {
                continue;
            };
            let mut dependent = Dependent {
                joint: k,
                rail,
                edge: *e,
                f_track,
                f_carriage,
                reach: (0..n)
                    .filter(|&m| body[m] != body[e.a])
                    .filter_map(|m| boxes.get(m)?.as_ref())
                    .flat_map(corners)
                    .map(|p| norm(sub(p, wb.trans)))
                    .fold(0.0, f64::max),
                start: None,
            };
            // Its coordinate at the build pose: the solver's own, or (a joint that closes the
            // loop has none) as far along as the driver, or anywhere on its range.
            let of = |m: MotionRef| m.get(coords).copied().unwrap_or(0.0);
            dependent.start = [of(k.into()), of(train.driver)]
                .into_iter()
                .chain(crate::path_rail::range_grid(design, k))
                .find_map(|guess| dependent.coordinate(base, guess));
            out.dependents.push(dependent);
        }
        out.body = body;
        out
    }

    /// The run of a part along a path while everything else stands still: `sides` says which
    /// members do, `frames` the two mate frames at the build pose.
    pub(super) fn of_run(
        design: &Design,
        rail: (usize, &'a PathRailSpec),
        frames: (Transform, Transform),
        boxes: &[Option<BBox>],
        sides: &[Side],
    ) -> PathSweep<'a> {
        let driven = Driven::new(design, rail, frames, boxes, sides);
        PathSweep {
            loose: (sides.iter().zip(&driven.riders)).any(|(side, rider)| match side {
                Side::Loose => true,
                Side::Turned { .. } => rider.is_none(),
                _ => false,
            }),
            driven: Some(driven),
            dependents: Vec::new(),
            ..PathSweep::default()
        }
    }

    /// The stretch of the driven path between coordinates `u0` and `u1`.
    pub(super) fn span(&self, u0: f64, u1: f64) -> Option<Span> {
        let Some(rail) = self.driven.as_ref()?.rail else {
            return Some(Span {
                from_to: [u0, u1],
                run: (u1 - u0).abs(),
                turning: 0.0,
                back: 0.0,
                ends: None,
            });
        };
        let (s0, s1) = (rail.shown(u0), rail.shown(u1));
        Some(Span {
            from_to: [u0, u1],
            run: (u1 - u0).abs(),
            turning: rail
                .frames
                .0
                .turning(s0, s1)
                .map_or(f64::INFINITY, |t| t * TURN_SLACK),
            back: bends_back(rail, u0, u1),
            ends: rail
                .frame(s0)
                .zip(rail.frame(s1))
                .map(|(a, b)| [a.trans, b.trans]),
        })
    }

    /// How member `m` moves past `other` on the stretch `span` of the driven path; `None` where the
    /// path does not bound it.
    pub(super) fn between(
        &self,
        m: usize,
        other: usize,
        span: Option<&Span>,
    ) -> Option<PathTravel> {
        let (driven, span) = self.driven.as_ref().zip(span)?;
        let rider = |m: usize| driven.riders.get(m)?.as_ref();
        Some(driven.between(rider(m)?, rider(other)?, span))
    }

    /// After how far (rad) of the driven pivot `m` and `other` stand to each other as they did, wherever they begin: every
    /// pivot between them has made whole turns then. `None`: not known, or nothing between them turns.
    pub(super) fn period(&self, m: usize, other: usize) -> Option<f64> {
        let driven = self
            .driven
            .as_ref()
            .filter(|d| d.rail.is_none() && d.curves.is_none())?;
        let rider = |m: usize| driven.riders.get(m)?.as_ref();
        let (turns, of) = rider(m)?.period(rider(other)?)?;
        Some(turns as f64 / of as f64 * std::f64::consts::TAU)
    }

    /// How `m` turns past `other` where all pivots between them turn at constant rates about two lines, or about one.
    pub(super) fn rolling(&self, m: usize, other: usize) -> Option<Rolling> {
        let driven = self.driven.as_ref().filter(|d| d.rail.is_none())?;
        let rider = |m: usize| driven.riders.get(m)?.as_ref();
        let (m, other) = (rider(m)?, rider(other)?);
        let common = m.common(other);
        let of = |r: &Rider, sign: f64| -> Option<Vec<(Transform, f64)>> {
            let turns = r.spins[common..].iter().zip(&r.axes[common..]);
            let turns =
                turns.map(|(s, axis)| s.turns.map(|(t, of)| (*axis, sign * t as f64 / of as f64)));
            turns.collect()
        };
        // From `m` inward, then outward to `other`: each the turn of what is on `m`'s side past what is on the other's.
        let mut way = of(m, 1.0)?;
        way.reverse();
        way.extend(of(other, -1.0)?);
        Rolling::of(&way)
    }

    /// How many turns the fastest pivot between `m` and `other` makes at most while the driven coordinate goes from `u0` to
    /// `u1` (`0`: not known).
    pub(super) fn turns(&self, m: usize, other: usize, [u0, u1]: [f64; 2]) -> f64 {
        let fastest = || {
            let (driven, span) = self.driven.as_ref().zip(self.span(u0, u1))?;
            let rider = |m: usize| driven.riders.get(m)?.as_ref();
            let (m, other) = (rider(m)?, rider(other)?);
            let common = m.common(other);
            let spins = m.spins[common..].iter().chain(&other.spins[common..]);
            let travel = |s: &Spin| {
                driven
                    .curves
                    .as_ref()
                    .and_then(|curves| curves.travel(s.motion, span.from_to))
                    .map_or_else(|| s.over(&span), |(run, _)| run)
            };
            Some(
                spins
                    .filter(|s| s.stroke.is_none())
                    .map(travel)
                    .fold(0.0, f64::max),
            )
        };
        fastest().unwrap_or(0.0) / std::f64::consts::TAU
    }

    /// Whether the path bounds how `m` and `other` move past each other ([`PathSweep::between`]).
    pub(super) fn bounds(&self, m: usize, other: usize) -> bool {
        self.driven.as_ref().is_some_and(|d| {
            [m, other]
                .iter()
                .all(|&m| d.riders.get(m).is_some_and(Option::is_some))
        })
    }

    pub(super) fn nonlinear(&self) -> bool {
        self.driven
            .as_ref()
            .and_then(|d| d.curves.as_ref())
            .is_some_and(|c| c.nonlinear())
    }

    /// Whether `m` and `other` may move past each other between samples that do not show it: the
    /// samples leave a path [`PathSweep::open`], and only the poses tell of the two.
    pub(super) fn may_move(&self, m: usize, other: usize) -> bool {
        self.is_tied(m, other)
            || self.open && !self.bounds(m, other) && self.body.get(m) != self.body.get(other)
    }

    /// Whether the motion of `m` past `other` can turn back or change its pace between two samples: a bent motion
    /// is between them, or the chain of one of the two is not known while there is a bent motion.
    pub(super) fn bends(&self, m: usize, other: usize) -> bool {
        if self.bent.is_empty() || self.body.get(m) == self.body.get(other) {
            return false;
        }
        let rider = |i: usize| self.driven.as_ref()?.riders.get(i)?.as_ref();
        let (Some(a), Some(b)) = (rider(m), rider(other)) else {
            return true;
        };
        let common = a.common(b);
        let mut between = a.spins[common..].iter().chain(&b.spins[common..]);
        between.any(|spin| self.bent.contains(&spin.motion))
    }

    /// Whether a train joint between `m` and `other` has no bound ([`Tied`]).
    pub(super) fn is_tied(&self, m: usize, other: usize) -> bool {
        let hangs = |on: &Vec<bool>| on.get(m) != on.get(other);
        !self.tied.joints.is_empty()
            && !self.bounds(m, other)
            && (self.tied.all && self.body.get(m) != self.body.get(other)
                || self.tied.below.iter().any(hangs))
    }

    /// Why no pair that [`PathSweep::is_tied`] is certified, if there is one.
    pub(super) fn tied(&self) -> Option<String> {
        if let Some((j, form)) = self.tied.carriage {
            return Some(format!(
                "the train drives `{form}` #{j}, but its travel between samples is not bounded. The carriage may reverse between two poses"
            ));
        }
        let joint = self.tied.joints.first()?;
        Some(format!(
            "pivot #{joint} turns with gears that a loop of the mechanism drives, and how far a loop turns them \
             between two samples is not bounded; left indeterminate, not reported clear. Drive the train by one \
             of its own pivots or racks (`at`) to have it bounded"
        ))
    }

    /// How far (mm) what rides the driven path may swing between two samples `seen` mm apart
    /// without their poses showing it; `0` where that is no more than the samples resolve
    /// anyway ([`MOTION_STEP_MM`], [`RESOLVED`] of what is seen).
    pub(super) fn unseen(&self, u0: f64, u1: f64, seen: f64) -> f64 {
        let Some(d) = &self.driven else { return 0.0 };
        let track = (d.rail).map_or(0.0, |rail| unseen(rail, d.reach, u0, u1, seen));
        let Some(curves) = d.curves.as_ref().filter(|c| c.nonlinear()) else {
            return track;
        };
        d.riders
            .iter()
            .flatten()
            .flat_map(|r| &r.spins)
            .filter_map(|s| {
                let (_, bend) = curves.travel(s.motion, [u0, u1])?;
                Some(if s.stroke.is_some() {
                    bend
                } else {
                    swing(bend, s.arm)
                })
            })
            .fold(track, f64::max)
    }

    /// Why the samples `qs` with the members' placements `poses` leave open how a path runs
    /// between two of them, if they do (see the module docs).
    pub(super) fn unresolved(
        &self,
        qs: &[f64],
        poses: &[Option<&Vec<Option<Transform>>>],
        boxes: &[Option<BBox>],
    ) -> Option<String> {
        if let Some(why) = &self.unbounded {
            return Some(why.clone());
        }
        let seen = |i: usize| -> f64 {
            let (Some(Some(a)), Some(Some(b))) = (poses.get(i), poses.get(i + 1)) else {
                return 0.0;
            };
            boxes
                .iter()
                .enumerate()
                .filter_map(|(m, lb)| {
                    let at = |p: &Vec<Option<Transform>>| p.get(m).copied().flatten();
                    Some(corner_travel(lb.as_ref()?, &at(a)?, &at(b)?))
                })
                .fold(0.0, f64::max)
        };
        if self.unread {
            return Some(
                "the path between the samples could not be read; left indeterminate, not \
                 reported clear"
                    .into(),
            );
        }
        let why = |rail: &PathRailSpec, u0: f64, u1: f64| {
            format!(
                "the path bends to and fro between the samples at s = {:.4}mm and {:.4}mm (it turns \
                 {:.2}° further than the two poses show), and what a loop or a spring ties to it \
                 is not bounded there; left indeterminate, not reported clear",
                rail.shown(u0),
                rail.shown(u1),
                bends_back(rail, u0, u1).to_degrees()
            )
        };
        if let Some((d, rail)) = self.driven.as_ref().and_then(|d| Some((d, d.rail?))) {
            for (i, w) in qs.windows(2).enumerate() {
                if unseen(rail, d.reach, w[0], w[1], seen(i)) > 0.0 {
                    return Some(why(rail, w[0], w[1]));
                }
            }
        }
        for d in &self.dependents {
            let unread = || {
                Some(format!(
                    "how far the carriage of rail_along #{} travels with it could not be read, so \
                     its path between the samples is not bounded; left indeterminate, not \
                     reported clear",
                    d.joint
                ))
            };
            let Some(start) = d.start else {
                return unread();
            };
            // From the sample nearest the build pose outward, each read from its neighbour's.
            let mut u: Vec<Option<f64>> = vec![None; qs.len()];
            let anchor = (0..qs.len())
                .filter(|&i| poses.get(i).is_some_and(Option::is_some))
                .filter_map(|i| Some((i, d.coordinate(poses[i]?, start)?)))
                .min_by(|a, b| (a.1 - start).abs().total_cmp(&(b.1 - start).abs()));
            let Some((anchor, at)) = anchor else {
                return unread();
            };
            u[anchor] = Some(at);
            for order in [
                (anchor + 1..qs.len()).collect::<Vec<_>>(),
                (0..anchor).rev().collect(),
            ] {
                let mut last = at;
                for i in order {
                    let Some(Some(p)) = poses.get(i) else {
                        continue;
                    };
                    let Some(x) = d.coordinate(p, last) else {
                        return unread();
                    };
                    u[i] = Some(x);
                    last = x;
                }
            }
            for (i, w) in u.windows(2).enumerate() {
                if let [Some(a), Some(b)] = *w {
                    if unseen(d.rail, d.reach, a, b, seen(i)) > 0.0 {
                        return Some(why(d.rail, a, b));
                    }
                }
            }
        }
        None
    }
}

/// [`PathSweep::unseen`] of one path and what reaches `reach` mm from its frame.
fn unseen(rail: &PathRailSpec, reach: f64, u0: f64, u1: f64, seen: f64) -> f64 {
    let hidden = swing(bends_back(rail, u0, u1), reach);
    if hidden > MOTION_STEP_MM.max(RESOLVED * seen) {
        hidden
    } else {
        0.0
    }
}

impl Dependent<'_> {
    /// Its coordinate in the pose `p`, near `guess`; `None` where the carriage's frame does not
    /// lie on the path there.
    fn coordinate(&self, p: &[Option<Transform>], guess: f64) -> Option<f64> {
        let at = |m: usize| p.get(m).copied().flatten();
        let track = at(self.edge.a)?.compose(&self.f_track);
        let e = track
            .inverse()
            .compose(&at(self.edge.b)?.compose(&self.f_carriage));
        self.rail.coordinate_on(&e, [guess])
    }
}

/// Coordinates of `rail` between samples `qs` where its frame is furthest from what the
/// neighbouring samples show, in the (at most [`OFF_PHASE`]) intervals it bends back in: a joint
/// that moves with the path only between the samples is caught moving there.
pub(super) fn off_phase(rail: &PathRailSpec, qs: &[f64]) -> Vec<f64> {
    let angle = |a: f64, b: f64| {
        rail.frames
            .0
            .angle(rail.shown(a), rail.shown(b))
            .unwrap_or(0.0)
    };
    let mut found: Vec<(f64, f64)> = qs
        .windows(2)
        .filter(|w| bends_back(rail, w[0], w[1]) > 1e-6)
        .filter_map(|w| {
            (1..9)
                .map(|k| {
                    let q = w[0] + (w[1] - w[0]) * f64::from(k) / 9.0;
                    (angle(w[0], q) + angle(q, w[1]), q)
                })
                .max_by(|a, b| a.0.total_cmp(&b.0))
        })
        .collect();
    found.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.total_cmp(&b.1)));
    found.truncate(OFF_PHASE);
    found.into_iter().map(|(_, q)| q).collect()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::assembly::build_graph;
    use crate::position::tests::Random;

    // Value: protects=a body on pivots that hang on each other gets no farther from the outermost axis than its arm says;
    // fails_when=how far an inner axis is off the next one, how it leans to it, or how far the body is along it is left
    // out; why_new=each could be left out without a test failing; seam=Reach
    #[test]
    fn no_point_gets_farther_from_an_axis_than_its_arm() {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let at = Transform::translation;
        let lying = Transform::rotation(0.0, 1.0, 0.0, FRAC_PI_2).expect("a turn");
        // A cube of 2 mm round `c`; the axes from the innermost one outward.
        let cube = |c: [f64; 3]| {
            let side = |k: usize, i: usize| c[i] + if k >> i & 1 == 1 { 1.0 } else { -1.0 };
            std::array::from_fn(|k| std::array::from_fn(|i| side(k, i)))
        };
        let cases = [
            (
                "beside",
                vec![at(30.0, 0.0, 0.0), Transform::IDENTITY],
                [30.0, 0.0, 0.0],
            ),
            (
                "along a lying axis",
                vec![lying, Transform::IDENTITY],
                [40.0, 0.0, 0.0],
            ),
            (
                "on an axis far along a lying one",
                vec![
                    at(40.0, 0.0, 0.0).compose(&lying),
                    lying,
                    Transform::IDENTITY,
                ],
                [40.0, 0.0, 0.0],
            ),
            (
                "all at once",
                vec![at(9.0, 4.0, 2.0).compose(&lying), at(-3.0, 8.0, 1.0), lying],
                [12.0, 5.0, 6.0],
            ),
        ];
        for (name, axes, body) in cases {
            let corners: [[f64; 3]; 8] = cube(body);
            let mut reach = Reach::default();
            let arms: Vec<f64> = axes.iter().map(|a| reach.extend(*a, &corners)).collect();
            // Every pivot turned by itself, the inner ones first.
            let turn = |axis: &Transform, k: usize| {
                let by = Transform::rotation(0.0, 0.0, 1.0, TAU * k as f64 / 24.0).expect("a turn");
                axis.compose(&by).compose(&axis.inverse())
            };
            let mut points = corners.to_vec();
            for (axis, arm) in axes.iter().zip(arms) {
                let off = |p: &[f64; 3]| {
                    let [x, y, _] = axis.inverse().apply(*p);
                    x.hypot(y)
                };
                let farthest = points.iter().map(off).fold(0.0, f64::max);
                assert!(farthest <= arm + 1e-9, "{name}: {farthest} past {arm}");
                let turned = (0..24).flat_map(|k| {
                    let turn = turn(axis, k);
                    points
                        .iter()
                        .map(move |p| turn.apply(*p))
                        .collect::<Vec<_>>()
                });
                points = turned.collect();
            }
        }
    }

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        r.design.expect("a design")
    }

    /// Every member's placement at `overrides`, and the solver's coordinates.
    fn posed(
        d: &Design,
        g: &AssemblyGraph,
        overrides: &[crate::mechanism::CoordOverride],
    ) -> (Vec<Option<Transform>>, Vec<Vec<f64>>) {
        let sol = crate::mechanism::solve_pose(d, g, overrides);
        assert!(sol.converged, "{overrides:?}");
        let (p, _) = crate::assembly::walk_with(d, g, &sol.coords);
        (p.placements, sol.coords)
    }

    fn block(lo: [f64; 3], hi: [f64; 3]) -> Option<BBox> {
        Some(BBox { min: lo, max: hi })
    }

    // Value: protects=every turn between two samples counts, on the arm of the body that the pivot carries, whichever of the
    // two is held still; fails_when=turns that end where they began are lost, or the arm is that of the far body: nothing is
    // certified then beside a thin part that turns fast; seam=Driven::between
    #[test]
    fn a_fast_turn_counts_on_the_arm_of_the_body_that_turns() {
        let boxes = [
            block([1000., 0., 0.], [1000., 0., 0.]),
            block([-1., -1., 0.], [1., 1., 2000.]),
        ];
        let axis = (
            Spin::of(1.into(), Rate { run: 32., bend: 0. }, false),
            Transform::IDENTITY,
        );
        let chains = [Some((true, vec![])), Some((true, vec![axis]))];
        let path = PathSweep {
            driven: Some(Driven::on(None, &boxes, &chains)),
            ..PathSweep::default()
        };
        // 32 × 22.5° = two turns of a 2 mm square, whose corners are √2 mm from its axis. Seen from it the far point goes
        // 4000π mm, but it meets nothing there: the two stay 998.6 mm apart.
        let span = path.span(0., 22.5_f64.to_radians());
        for (a, b) in [(0, 1), (1, 0)] {
            let bound = path.between(a, b, span.as_ref()).expect("bounded");
            let corner = 4.0 * std::f64::consts::PI * 2.0_f64.sqrt();
            assert!((bound.travel - corner).abs() < 1e-6, "{bound:?}");
            assert!(bound.hidden >= corner - 1e-6, "{bound:?}");
        }
    }

    // Value: protects=what meets at some pose was no farther apart at any other one than the bound of the way between the two
    // says, on random trains of pivots and slides with turns in plenty, whichever of the two bodies is held still; fails_when=a
    // joint, its arm or the way past the inner ones is left out of the sum; seam=Driven::between; no_claim=points that meet
    // nothing (the far one goes a longer way past a turning body: `longer` counts that)
    #[test]
    fn what_meets_on_two_trains_came_no_farther_than_the_bound() {
        let dice = &mut Random(0x5eed_a121);
        let (mut longer, mut closest) = (0, 0.0_f64);
        for round in 0..4000 {
            let mut joint = |k: usize| {
                let size = 10f64.powf(dice.between(-1.0, 3.0));
                let [x, y, z, a, b, c] = [0; 6].map(|_| dice.between(-1.0, 1.0));
                let turned = Transform::rotation(a, b, c + 1e-3, dice.between(0.0, 6.0));
                let at = Transform::translation(x * size, y * size, z * size);
                let axis = at.compose(&turned.expect("an axis"));
                let fast = 10f64.powf(dice.between(-2.0, 1.5));
                let rate = Rate {
                    run: fast,
                    bend: 0.0,
                };
                let mut spin = Spin::of(k.into(), rate, false);
                spin.stroke = (dice.between(0.0, 1.0) < 0.3).then_some(2.0 * fast);
                (spin, axis, fast * dice.sign())
            };
            // Some that both hang on, then those of each.
            let shared: Vec<_> = (0..round % 2).map(&mut joint).collect();
            let mut train = |from: usize, n: usize| -> Vec<_> {
                shared
                    .iter()
                    .copied()
                    .chain((from..from + n).map(&mut joint))
                    .collect()
            };
            let trains = [train(10, round / 2 % 3), train(20, round / 6 % 3)];
            let posed = |train: &[(Spin, Transform, f64)], u: f64| {
                train
                    .iter()
                    .fold(Transform::IDENTITY, |pose, (spin, axis, by)| {
                        let own = match spin.stroke {
                            Some(_) => Transform::translation(0.0, 0.0, by * u),
                            None => Transform::rotation(0.0, 0.0, 1.0, by * u).expect("an axis"),
                        };
                        pose.compose(&axis.compose(&own).compose(&axis.inverse()))
                    })
            };
            let [from, to] = [0; 2].map(|_| dice.between(-1.0, 1.0));
            let mut point =
                || [0; 3].map(|_| dice.between(-1.0, 1.0) * 10f64.powi(round as i32 % 4));
            let (own, far) = (point(), point());
            // Seen from the second body, where the first one's point is.
            let past = |p: [f64; 3], u: f64| {
                let seen = posed(&trains[1], u)
                    .inverse()
                    .compose(&posed(&trains[0], u));
                seen.apply(p)
            };
            let met = past(own, from);
            let bounds = |theirs: [f64; 3]| {
                let boxes = [block(own, own), block(theirs, theirs)];
                let chain = |t: &Vec<(Spin, Transform, f64)>| {
                    Some((
                        true,
                        t.iter().map(|(spin, axis, _)| (*spin, *axis)).collect(),
                    ))
                };
                let path = PathSweep {
                    driven: Some(Driven::on(
                        None,
                        &boxes,
                        &[chain(&trains[0]), chain(&trains[1])],
                    )),
                    ..PathSweep::default()
                };
                let span = path.span(from, to);
                [(0, 1), (1, 0)]
                    .map(|(a, b)| path.between(a, b, span.as_ref()).expect("bounded").travel)
            };
            let way = norm(sub(past(own, to), met));
            for bound in bounds(met) {
                let rounding = 1e-9 * (1.0 + norm(met) + bound);
                assert!(way <= bound + rounding, "{round}: {way} > {bound}");
                if way > 1e-3
                    && trains
                        .iter()
                        .flatten()
                        .all(|(spin, ..)| spin.stroke.is_none())
                {
                    closest = closest.max(way / bound);
                }
            }
            // Any two: their distance changes by no more, though the way of the one past the other may be longer.
            let apart = |u: f64| norm(sub(past(own, u), far));
            for bound in bounds(far) {
                let change = (apart(to) - apart(from)).abs();
                let rounding = 1e-9 * (1.0 + norm(met) + norm(far) + bound);
                assert!(change <= bound + rounding, "{round}: {change} > {bound}");
                longer += usize::from(way > bound + rounding);
            }
        }
        assert!(longer > 100 && closest > 0.9, "{longer}, {closest}");
    }

    /// The machine of `tests/path_rail_review_fixes.rs`: a carriage (#1) on a climbing S of the
    /// track (#0), a pinion (#2) on it rolled by the track's rack, which a flag (#3) is glued to;
    /// `ORDER` the parts, the first one the ground.
    pub(crate) const MACHINE: &str = r#"
struct Seat { d: Length }
fn smooth(t: Dimensionless) -> Dimensionless { return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t); }
fn marker(x: Length, y: Length) -> Solid {
    return move(rotate(cylinder(0.1mm, 0.1mm, datum_z()), 1, 0, 0, -90deg), x, y, 0mm);
}
fn main() {
    process fdm;
    let path = point_path([(100.0mm * i / 20, 20.0mm * smooth(i / 20), 10.0mm * smooth(i / 20)) for i in 0..21], (0, 0, 1));
    let st = rolling_stations(path, (8.0mm, 6.0mm, 0mm), 3.14159265358979mm, 5.0mm, 95.0mm);
    let rack = rack_along(path, 1.0mm, 20deg, 4.0mm, (8.0mm, 6.0mm), (-1, 0), 5.0mm, 95.0mm);
    let track = fuse(sweep(polygon_profile([(-12.0mm, -3.0mm), (12.0mm, -3.0mm), (12.0mm, 10.0mm), (10.0mm, 10.0mm), (10.0mm, 0.0mm), (-12.0mm, 0.0mm)]), path), rack);
    let home = st[8];
    let carriage = on_path(move(box(10.0mm, 3.0mm, 10.0mm), -5.0mm, 0.5mm, -5.0mm), path, home);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, 20.0mm, 80.0mm);
    let gear = move(rotate(rotate(spur_gear(1.0mm, 10, 20deg, 4.0mm), 0, 0, 1, 18deg), 1, 0, 0, -90deg), 2.75mm, 4.0mm, 0mm);
    let pinion = on_path(gear, path, home);
    let seat = on_path(marker(2.75mm, 4.0mm), path, home);
    pivot(provide(carriage.post, Seat { d: 1mm }, seat), provide(pinion.bore, Seat { d: 1.2mm }, seat));
    rack_drive(rack, pinion);
    let flag = on_path(move(box(1mm, 1mm, 9mm), 2.25mm, 8.0mm, 0mm), path, home);
    let top = on_path(marker(2.75mm, 8.0mm), path, home);
    glue(provide(pinion.top, Seat { d: 1mm }, top), provide(flag.foot, Seat { d: 1mm }, top));
    let demo = assembly(ORDER);
    emit demo;
}
"#;

    /// Asserts that no corner of a member, and no point of it that meets a corner of the other one, travels further
    /// past another member over the poses `at(u(0..=steps))` than `bound` says.
    fn no_point_outruns(
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        poses: &[Vec<Option<Transform>>],
        bound: &dyn Fn(usize, usize) -> Option<PathTravel>,
        turns: &dyn Fn(usize) -> bool,
        what: &str,
    ) -> usize {
        let mut pairs = 0;
        for m in 0..boxes.len() {
            for other in (0..boxes.len()).filter(|&o| o != m) {
                let t = bound(m, other).expect("bounded");
                let rel: Vec<Transform> = (poses.iter())
                    .map(|p| super::super::relative(base, p, other, m).expect("placed"))
                    .collect();
                let own = boxes[m].expect("a box");
                let inside =
                    |p: &[f64; 3]| (0..3).all(|k| own.min[k] <= p[k] && p[k] <= own.max[k]);
                let theirs = corners(&boxes[other].expect("a box"));
                let far = (rel.iter().step_by(4))
                    .flat_map(|t| theirs.map(|c| t.inverse().apply(c)))
                    .filter(inside)
                    .chain(corners(&own).into_iter().filter(|_| !turns(other)))
                    .map(|c| {
                        let steps = rel.windows(2);
                        steps
                            .map(|w| norm(sub(w[0].apply(c), w[1].apply(c))))
                            .sum::<f64>()
                    })
                    .fold(0.0, f64::max);
                pairs += 1;
                assert!(
                    far <= t.travel + 1e-6,
                    "{what}: #{m} past #{other}: {far} > {t:?}"
                );
            }
        }
        pairs
    }

    // Value: protects=the bound of gears on gears on a CURVED path, whatever the ratios (they add up, cancel on the
    // straight, or leave one pinion out); fails_when=the lever of a pitch point, a sign or an arm of a chain is left
    // out; why_new=chains of pivots are new; seam=PathSweep::between; no_claim=where the ratios come from (they are
    // written in by hand here)
    #[test]
    fn a_chain_of_gears_on_a_curve_travels_no_further_than_its_bound() {
        let d = design_of(include_str!("../../tests/fixtures/twin_curved.datum"));
        let g = build_graph(&d);
        let walk = FastWalk::build(&d, &g, &crate::mechanism::drawn(&d));
        // Joints: 0 the carriage, 1 and 2 the pinions on it, 3 the carrier on the left pinion, 4 the planet on it.
        let rolls = |k: usize| {
            walk.couplings
                .iter()
                .find(|c| c.follower.joint == k)
                .expect("a pinion")
                .racks[0]
        };
        let base = walk.place(&d, &crate::mechanism::drawn(&d));
        // About the home station, s = 20 mm on the circle of 60 mm.
        let turn = 20.0_f64 / 60.0;
        let p = [60.0 * turn.sin(), 60.0 * (1.0 - turn.cos()), 0.7];
        let b = |lo: [f64; 3], hi: [f64; 3]| {
            let at = |c: [f64; 3]| std::array::from_fn(|k| p[k] + c[k]);
            block(at(lo), at(hi))
        };
        let boxes = [
            b([-20., -20., 0.], [60., 60., 20.]),
            b([-5., -2., 0.], [5., 2., 2.]),
            b([-6., -6., 4.], [6., 6., 8.]),
            b([-11., -11., 14.], [11., 11., 18.]),
            b([0., 0., 21.], [3., 5., 25.]),
            b([2., 0., 26.], [4., 2., 30.]),
        ];
        const STEPS: usize = 240;
        let mut pairs = 0;
        for of in [
            [[-0.5, 0.5], [0.75, -0.75]],
            [[-0.5, 1.0], [1.3, -0.4]],
            [[1.0, -2.0], [-0.75, 1.5]],
            [[-1.0, 0.0], [0.0, 1.0]],
        ] {
            let mut walk = walk.clone();
            for (pivot, by) in [3, 4].into_iter().zip(of) {
                let racks = [1, 2].into_iter().zip(by).filter(|(_, by)| *by != 0.0);
                let racks = racks.map(|(k, by)| crate::mechanism::gears::Rolled {
                    by: rolls(k).by * by,
                    ..rolls(k)
                });
                let racks = racks.collect();
                walk.couplings.push(Coupling {
                    prescribed: None,
                    inverse: None,
                    follower: pivot.into(),
                    of: Vec::new(),
                    racks,
                    whole: Vec::new(),
                });
            }
            let mut still = vec![true; d.mech_joints.len()];
            still[0] = false;
            (1..5).for_each(|k| still[k] = false);
            let train = Turned {
                driver: 0.into(),
                walk: walk.clone(),
                still: still.into_iter().map(|v| vec![v]).collect(),
            };
            let path = PathSweep::of_train(
                &d,
                &g,
                (&base, &boxes),
                &crate::mechanism::drawn(&d),
                &train,
                &|_, _| false,
            );
            assert!(!path.loose);
            for k in 0..16 {
                let u = |i: usize| 80.0 * (k as f64 + i as f64 / STEPS as f64) / 16.0;
                let mut q = crate::mechanism::drawn(&d);
                let poses: Vec<_> = (0..=STEPS)
                    .map(|i| {
                        q[0][0] = u(i);
                        walk.place(&d, &q)
                    })
                    .collect();
                let span = path.span(u(0), u(STEPS));
                pairs += no_point_outruns(
                    (&base, &boxes),
                    &poses,
                    &|m, other| path.between(m, other, span.as_ref()),
                    &|m| m >= 2,
                    &format!("{of:?} {k}"),
                );
            }
        }
        assert_eq!(pairs, 1920);
    }

    // Value: protects=a pair behind gears that a rack drives gets samples for the turns that these make; fails_when=they count
    // as none, or a bend of the path is left out; why_new=only trains on a driven pivot got them, found by a second reader;
    // seam=PathSweep::turns
    #[test]
    fn gears_that_a_rack_drives_make_no_more_turns_than_is_told() {
        let d = design_of(include_str!("../../tests/fixtures/twin_curved.datum"));
        let g = build_graph(&d);
        let mut walk = FastWalk::build(&d, &g, &crate::mechanism::drawn(&d));
        let pinion = walk.coupling(1);
        let rolled = pinion.expect("a pinion").racks[0];
        // The carrier (joint 3) turns 40 times as far as the pinion that it hangs on.
        walk.couplings.push(Coupling {
            prescribed: None,
            inverse: None,
            follower: 3.into(),
            of: Vec::new(),
            racks: vec![crate::mechanism::gears::Rolled {
                by: 40.0 * rolled.by,
                ..rolled
            }],
            whole: Vec::new(),
        });
        let mut still = vec![true; d.mech_joints.len()];
        (0..4).for_each(|k| still[k] = false);
        let base = walk.place(&d, &crate::mechanism::drawn(&d));
        let boxes = vec![block([-1.0; 3], [1.0; 3]); g.parts.len()];
        let train = Turned {
            driver: 0.into(),
            walk: walk.clone(),
            still: still.into_iter().map(|v| vec![v]).collect(),
        };
        let drawn = crate::mechanism::drawn(&d);
        let path = PathSweep::of_train(&d, &g, (&base, &boxes), &drawn, &train, &|_, _| false);
        let at = |s: f64| {
            let mut q = crate::mechanism::drawn(&d);
            q[0][0] = s;
            let of = walk.coupling(3);
            of.expect("a carrier").value(&d, &q).expect("a pose").abs()
        };
        for [from, to] in [[0.0, 80.0], [10.0, 30.0]] {
            // (The path turns one way only.)
            let made = (at(to) - at(from)).abs() / std::f64::consts::TAU;
            let told = path.turns(0, 4, [from, to]);
            assert!(
                made > 20.0 && told >= made && told < 1.5 * made,
                "{told}, {made}"
            );
            // The track and the carriage have none between them.
            assert_eq!(path.turns(0, 1, [from, to]), 0.0);
        }
        let with = |geared: bool| {
            let mut path =
                PathSweep::of_train(&d, &g, (&base, &boxes), &drawn, &train, &|_, _| false);
            path.geared = geared;
            crate::motion_check::samples_for(&path, [0, 4], &[0.0, 80.0])
                / crate::motion_check::SUBDIVISION_BUDGET
        };
        // (A pinion alone gets what it got before there were gears.)
        assert_eq!([with(true), with(false)], [24, 1]);
    }

    // Value: protects=the bound of a train that a crank drives, no path anywhere: a gear that turns sixteen times as
    // far as the crank travels its whole way round, though each sample shows it at one pose; fails_when=the pair is
    // read off the poses; why_new=only paths gave bounds; seam=PathSweep::between
    #[test]
    fn a_crank_bounds_the_gears_it_turns_between_samples_that_show_nothing() {
        let d = design_of(&crate::mechanism::gears::tests::wheels(
            &[
                ("a", 160, 0.0, 0.0, ", 0deg, 360deg"),
                ("b", 10, 18.0, 85.05, ""),
            ],
            "    gear_drive(a, b);",
        ));
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = [
            block([-100.0, -50.0, -5.0], [200.0, 50.0, 40.0]),
            block([-81.0, -81.0, 10.0], [81.0, 81.0, 16.0]),
            block([79.05, -6.0, 10.0], [91.05, 6.0, 16.0]),
        ];
        let path = PathSweep::of_mechanism(
            &d,
            &g,
            (&base, &boxes),
            &coords,
            (0, &[0]),
            &|_| false,
            false,
        );
        assert!(!path.loose && path.tied().is_none());
        let eighth = std::f64::consts::TAU / 16.0;
        let (a, b) = (
            posed(&d, &g, &[(0, 0, eighth)]).0,
            posed(&d, &g, &[(0, 0, 2.0 * eighth)]).0,
        );
        let shown = travel_of(&boxes[2], &base, (&a, &b));
        assert!(shown < 1e-6, "the poses show {shown}");
        let span = path.span(eighth, 2.0 * eighth);
        let travel = path.between(2, 0, span.as_ref()).expect("bounded");
        // Once round on its corners, 6 mm by 6 mm from the axis.
        let round = std::f64::consts::TAU * 72_f64.sqrt();
        assert!(
            (travel.travel - round).abs() < 1e-6 && travel.hidden >= round - 1e-6,
            "{travel:?}"
        );
        // So the samples are taken closer: sixteen turns, an eighth of one between two.
        let (qs, why) = super::super::geared_samples(&d, &g, 0, vec![0.0, std::f64::consts::TAU]);
        assert_eq!((qs.len(), why), (129, None));
        for (m, other, steps) in [(2, 1, 60), (1, 2, 60), (0, 2, 60)] {
            let poses: Vec<_> = (0..=steps)
                .map(|i| posed(&d, &g, &[(0, 0, eighth * f64::from(i) / f64::from(steps))]).0)
                .collect();
            let span = path.span(0.0, eighth);
            let of = [boxes[m.min(other)], boxes[m.max(other)]];
            let base = [base[m.min(other)], base[m.max(other)]];
            let poses: Vec<_> = poses
                .iter()
                .map(|p| vec![p[m.min(other)], p[m.max(other)]])
                .collect();
            let bound = |a: usize, b: usize| {
                path.between(
                    [m.min(other), m.max(other)][a],
                    [m.min(other), m.max(other)][b],
                    span.as_ref(),
                )
            };
            no_point_outruns((&base, &of), &poses, &bound, &|_| true, "crank");
        }
    }

    // Value: protects=the bound and the period of a pair whose pivots do not lie along each other: a worm that is carried round
    // its wheel and turns forty times on the way; fails_when=an arm, a ratio or the lean of the shafts is left out; why_new=all
    // other trains here have parallel shafts; seam=PathSweep::between, PathSweep::period
    #[test]
    fn a_worm_that_walks_round_its_wheel_travels_no_further_than_its_bound() {
        use std::f64::consts::TAU;
        // The worm along Z, the wheel along -Y 25.715 mm beside it: its shaft is the ground's, an arm on it carries the worm.
        let d = design_of(
            r#"
struct Seat { d: Length }
fn pin() -> Solid { return move(cylinder(4mm, 60mm, datum_z()), 0mm, 0mm, -30mm); }
fn aside(s: Solid) -> Solid { return move(rotate(s, 1, 0, 0, 90deg), 25.715026mm, 0mm, 0mm); }
fn main() {
    process fdm;
    let wheel = aside(move(rotate(helical_gear(1mm, 40, 20deg, 4mm, 5deg, 0.05mm), 0, 0, 1, -0.083deg), 0mm, 0mm, -2mm));
    let ground = fuse(wheel, aside(pin()));
    let worm = move(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0mm, 0mm, -8mm);
    let turned = cut(worm, pin());
    let bar = move(box(34mm, 4mm, 10mm), -3mm, -14mm, -5mm);
    let arm = fuse(cut(bar, aside(move(cylinder(4.6mm, 60mm, datum_z()), 0mm, 0mm, -30mm))), pin());
    pivot(provide(ground.axle, Seat { d: 4mm }, aside(pin())), provide(arm.bore, Seat { d: 4.6mm }, aside(pin())), 0deg, 90deg);
    pivot(provide(arm.pin, Seat { d: 4mm }, pin()), provide(turned.bore, Seat { d: 4.6mm }, pin()));
    gear_drive(wheel, worm);
    emit assembly(ground, arm, turned);
}
"#,
        );
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = [
            block([4.7, -30.0, -21.0], [46.8, 30.0, 21.0]),
            block([-3.0, -14.0, -30.0], [31.0, 2.0, 30.0]),
            // (With a flag that reaches out at the upper end.)
            block([-6.8, -6.8, -8.0], [12.0, 6.8, 14.0]),
        ];
        // One start passes one of the 40 teeth in a turn.
        let quarter = TAU / 160.0;
        let turned = posed(&d, &g, &[(0, 0, quarter)]).1[1][0];
        assert!((turned.abs() - TAU / 4.0).abs() < 1e-6, "{turned}");
        let drive = (0, &[0][..]);
        let none = |_: usize| false;
        let path = PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, drive, &none, false);
        assert!(!path.loose && path.tied().is_none());
        // Seen from the arm the worm stands again after one of its turns, seen from the wheel after 40.
        for (m, other, turns) in [
            (2, 1, 1.0 / 40.0),
            (1, 2, 1.0 / 40.0),
            (2, 0, 1.0),
            (1, 0, 1.0),
        ] {
            let period = path.period(m, other).expect("a period");
            assert!(
                (period - turns * TAU).abs() < 1e-9,
                "#{m} past #{other}: {period}"
            );
        }
        let at = |u: f64| posed(&d, &g, &[(0, 0, u)]).0;
        for pair in [(2, 1), (2, 0), (1, 0)] {
            super::super::rolling::tests::is_foretold(&path, &base, &at, pair);
        }
        for end in [quarter, 4.0 * quarter, 40.0 * quarter] {
            let poses: Vec<_> = (0..=400)
                .map(|i| posed(&d, &g, &[(0, 0, end * f64::from(i) / 400.0)]).0)
                .collect();
            let span = path.span(0.0, end);
            let bound = |a: usize, b: usize| path.between(a, b, span.as_ref());
            assert_eq!(
                no_point_outruns((&base, &boxes), &poses, &bound, &|k| k != 1, "walk"),
                6
            );
            // Not many times what it needs: the farthest corner of the worm goes round 40 times on its 18.4 mm, and with the arm.
            let told = bound(2, 0).expect("bounded").travel;
            let least = end * 40.0 * 12.0_f64.hypot(6.8);
            assert!(told >= least && told < 1.3 * least, "{told} for {least}");
        }
    }

    // Value: protects=a gear that turns with a linkage is never certified on its samples, one that a crank turns is
    // bounded and the linkage behind it read as ever; fails_when=a follower of a joint that a loop moves counts as
    // bounded or as standing still; why_new=new; seam=PathSweep::tied; no_claim=how far the linkage itself turns
    #[test]
    fn gears_that_a_loop_turns_have_no_bound() {
        let of = |gear: &str, slide: &str| {
            let src = r#"
struct Seat { d: Length }
fn pin(x: Length) -> Solid { return move(cylinder(6mm, 30mm, datum_z()), x, 0mm, 0mm); }
fn cog(spin: Angle, x: Length) -> Solid {
    return move(cut(rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, spin), move(cylinder(6.6mm, 20mm, datum_z()), 0mm, 0mm, -5mm)), x, 0mm, 10mm);
}
fn main() {
    process fdm;
    let plate = fuse(move(box(200mm, 60mm, 5mm), -50mm, -30mm, -5mm), pin(0mm), pin(-24.1mm));
    let stud = move(cylinder(3mm, 10mm, datum_z()), 0mm, 8mm, 16mm);
    let crank = fuse(cog(0deg, 0mm), stud);
    let other = cog(7.5deg, -24.1mm);
    let end = move(cylinder(3mm, 10mm, datum_z()), 60mm, 0mm, 16mm);
    let rod = fuse(move(box(60mm, 4mm, 3mm), 0mm, 3mm, 20mm), move(cylinder(6mm, 3mm, datum_z()), 60mm, 0mm, 20mm));
    let block = fuse(move(box(10mm, 10mm, 4mm), 55mm, -5mm, 8mm), end);
    let fit = Seat { d: 3mm };
    let hole = Seat { d: 3.6mm };
    let way = move(rotate(cylinder(3mm, 5mm, datum_z()), 0, 1, 0, 90deg), 55mm, 0mm, 10mm);
    pivot(provide(plate.a, fit, pin(0mm)), provide(crank.bore, hole, pin(0mm)));
    pivot(provide(plate.b, fit, pin(-24.1mm)), provide(other.bore, hole, pin(-24.1mm))GEAR);
    pivot(provide(crank.stud, fit, stud), provide(rod.a, hole, stud));
    pivot(provide(block.end, fit, end), provide(rod.b, hole, end));
    rail(provide(plate.way, fit, way), provide(block.way, hole, way)SLIDE);
    gear_drive(crank, other);
    emit assembly(plate, crank, other, rod, block);
}
"#;
            design_of(&src.replace("GEAR", gear).replace("SLIDE", slide))
        };
        let boxes = [
            block([-50.0, -30.0, -5.0], [150.0, 30.0, 30.0]),
            block([-13.0, -13.0, 10.0], [13.0, 13.0, 26.0]),
            block([-37.1, -13.0, 10.0], [-11.1, 13.0, 16.0]),
            block([-3.0, -3.0, 20.0], [63.0, 11.0, 23.0]),
            block([55.0, -5.0, 8.0], [65.0, 5.0, 26.0]),
        ];
        let sweep = |d: &Design, j: usize| {
            let g = build_graph(d);
            let (base, coords) = posed(d, &g, &[]);
            let at = (&base[..], &boxes[..]);
            let path = PathSweep::of_mechanism(d, &g, at, &coords, (j, &[j]), &|_| false, false);
            let of = |m: usize, other: usize| (path.bounds(m, other), path.is_tied(m, other));
            (path.tied(), of(1, 0), of(2, 0), of(1, 2), of(3, 0))
        };
        // The slide drives: the crank is the linkage's own, the other gear turns with it.
        let (why, crank, other, both, rod) = sweep(&of("", ", -2mm, 2mm"), 4);
        assert!(why.expect("no bound").contains("pivot #1"));
        assert_eq!((crank, rod), ((false, false), (false, false)));
        assert_eq!((other, both), ((false, true), (false, true)));
        // The other gear drives: both gears are bounded, the rod is a linkage as any other.
        let (why, crank, other, both, rod) = sweep(&of(", -30deg, 30deg", ", -20mm, 20mm"), 1);
        assert_eq!(why, None);
        assert_eq!(
            (crank, other, both, rod),
            ((true, false), (true, false), (true, false), (false, false))
        );
    }

    /// A finger on a gear that turns 32 times while its crank turns once, and a post in its way, both 1 mm thick:
    /// the distance worked out instead of measured.
    struct Finger<'a> {
        at: &'a dyn Fn(f64) -> Transform,
        /// What the gears say of the travel between two samples; `None`: the poses alone.
        bound: Option<&'a dyn Fn(f64, f64) -> PathTravel>,
        axis: [f64; 2],
    }

    impl super::super::Sampler for Finger<'_> {
        fn pose(&mut self, qs: &[f64]) -> Vec<super::super::Pt> {
            let pt = |&q: &f64| super::super::Pt {
                q,
                rel: Some((self.at)(q)),
                world: [Some(Transform::IDENTITY), Some((self.at)(q))],
                probe: super::super::Probe::Unmeasured,
            };
            qs.iter().map(pt).collect()
        }

        fn measure(&mut self, pts: &mut [super::super::Pt]) {
            for p in pts {
                // The post stands 8 mm from the axis, 100 degrees on from the finger, which reaches 10 mm out.
                let rel = p.rel.expect("a pose");
                let along = (0..=1000).map(|i| {
                    let x = 0.01 * f64::from(i);
                    let at = rel.apply([self.axis[0] + x, self.axis[1], 0.0]);
                    let (s, c) = 100.0_f64.to_radians().sin_cos();
                    (at[0] - self.axis[0] - 8.0 * c).hypot(at[1] - self.axis[1] - 8.0 * s)
                });
                let gap = along.fold(f64::INFINITY, f64::min) - 1.0;
                p.probe = match gap > 0.0 {
                    true => super::super::Probe::apart(gap, Some(gap)),
                    false => super::super::Probe::Collide(1.0),
                };
            }
        }

        fn near_area(&mut self, _: &super::super::Pt, _: f64) -> Option<f64> {
            None
        }

        fn along(&self, a: &super::super::Pt, b: &super::super::Pt) -> Option<PathTravel> {
            Some((self.bound?)(a.q, b.q))
        }
    }

    // Value: protects=a gear that stands the same at every sample AND half way between them, and hits something on
    // the way round, is found; fails_when=the certification has no word of the gears: it then certifies the pair,
    // which is shown here as well; why_new=new; seam=certify with PathSweep::between; no_claim=the kernel
    #[test]
    fn a_finger_that_every_sample_shows_at_one_place_is_found_hitting_a_post() {
        let axis = [165.05, 0.0];
        let d = design_of(&crate::mechanism::gears::tests::wheels(
            &[
                ("a", 320, 0.0, 0.0, ", 0deg, 360deg"),
                ("b", 10, 18.0, axis[0], ""),
            ],
            "    gear_drive(a, b);",
        ));
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let own = BBox {
            min: [axis[0] - 6.0, -6.0, 10.0],
            max: [axis[0] + 10.0, 6.0, 16.0],
        };
        let boxes = [
            block([-170.0, -170.0, -5.0], [200.0, 170.0, 40.0]),
            block([-161.0, -161.0, 10.0], [161.0, 161.0, 16.0]),
            Some(own),
        ];
        let at = (&base[..], &boxes[..]);
        let path = PathSweep::of_mechanism(&d, &g, at, &coords, (0, &[0]), &|_| false, false);
        let rel = |q: f64| {
            let p = posed(&d, &g, &[(0, 0, q)]).0;
            super::super::relative(&base, &p, 0, 2).expect("placed")
        };
        let bound = |a: f64, b: f64| {
            path.between(2, 0, path.span(a, b).as_ref())
                .expect("bounded")
        };
        let judge = |bound: Option<&dyn Fn(f64, f64) -> PathTravel>| {
            use super::super::Sampler;
            let mut finger = Finger {
                at: &rel,
                bound,
                axis,
            };
            let qs: Vec<f64> = (0..=16)
                .map(|i| std::f64::consts::TAU * f64::from(i) / 16.0)
                .collect();
            let mut pts = finger.pose(&qs);
            finger.measure(&mut pts);
            let lb = [boxes[0], boxes[2]];
            super::super::certify(&pts, &own, lb, 4_000, 0.01, &mut finger)
        };
        let blind = judge(None);
        assert!(
            blind.collision.is_none() && blind.uncertified.is_none(),
            "{blind:?}"
        );
        assert!(judge(Some(&bound)).collision.is_some());
    }

    use crate as datum_core;
    include!("../../tests/fixtures/jaw_bound.rs");

    #[test]
    fn a_peg_on_the_second_jaw_hits_between_samples() {
        let d = design_of(include_str!("../../../../examples/rack_gripper.datum"));
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = vec![block([-30.0; 3], [30.0; 3]); g.parts.len()];
        // Consecutive samples 0 and 1/64 rad move the jaw 6/64 mm. The post
        // is at a quarter of that step. Two 0.018 mm tabs clear the midpoint too.
        let path = PathSweep::of_mechanism(
            &d,
            &g,
            (&base, &boxes),
            &coords,
            (0, &[0]),
            &|_| false,
            false,
        );
        let gap = |q| {
            let at = posed(&d, &g, &[(0, 0, q)]).0;
            let peg = at[3].expect("jaw").apply([0.0, -18.5, 5.0]);
            (peg[0] - 0.0234375).abs() - 0.018
        };
        let end = 1.0 / 64.0;
        assert!(gap(0.0) > 0.0 && gap(end) > 0.0 && gap(end / 2.0) > 0.0);
        assert!(gap(end / 4.0) < 0.0);
        let step = path.span(0.0, end);
        let bound = path.between(3, 0, step.as_ref()).expect("jaw travel");
        check_jaw_bound(&d, &g);
        assert!(gap(0.0) + gap(end) < bound.travel);
        assert!(path.period(3, 0).is_none());
    }

    /// How far a corner of `b` moves between two poses of the last member.
    fn travel_of(
        b: &Option<BBox>,
        base: &[Option<Transform>],
        (p, q): (&[Option<Transform>], &[Option<Transform>]),
    ) -> f64 {
        let last = base.len() - 1;
        let of =
            |p: &[Option<Transform>]| super::super::relative(base, p, 0, last).expect("placed");
        corner_travel(&b.expect("a box"), &of(p), &of(q))
    }

    /// Boxes where the parts of [`MACHINE`] are about, the kernel's place taken.
    pub(crate) fn machine_boxes() -> [Option<BBox>; 4] {
        [
            block([-10.0, -15.0, -5.0], [110.0, 35.0, 20.0]),
            block([20.0, -5.0, 0.0], [40.0, 15.0, 8.0]),
            block([20.0, -5.0, 4.0], [40.0, 15.0, 12.0]),
            block([25.0, -5.0, 8.0], [45.0, 8.0, 12.0]),
        ]
    }

    /// Asserts that no point of a member travels further past another one than `path` says, over
    /// twelve stretches of `[lo, hi]` posed by `at`. `turns`: the members on the pinion.
    fn holds(
        path: &PathSweep,
        (base, boxes): (&[Option<Transform>], &[Option<BBox>]),
        at: &dyn Fn(f64) -> Vec<Option<Transform>>,
        (lo, hi): (f64, f64),
        turns: &dyn Fn(usize) -> bool,
        what: &str,
    ) {
        const STEPS: usize = 60;
        for k in 0..12 {
            let u = |i: usize| lo + (hi - lo) * (k as f64 + i as f64 / STEPS as f64) / 12.0;
            let poses: Vec<_> = (0..=STEPS).map(|i| at(u(i))).collect();
            let span = path.span(u(0), u(STEPS));
            for m in 0..4 {
                for other in (0..4).filter(|&o| o != m) {
                    let t = path.between(m, other, span.as_ref()).expect("bounded");
                    let rel: Vec<Transform> = poses
                        .iter()
                        .map(|p| super::super::relative(base, p, other, m).expect("placed"))
                        .collect();
                    // Its corners, and its points that meet a corner of the other one on
                    // the way (only these, past a pinion that turns under them).
                    let own = boxes[m].expect("a box");
                    let inside =
                        |p: &[f64; 3]| (0..3).all(|k| own.min[k] <= p[k] && p[k] <= own.max[k]);
                    let theirs = corners(&boxes[other].expect("a box"));
                    let turns_under = turns(other) && !turns(m);
                    let travelled = rel
                        .iter()
                        .step_by(6)
                        .flat_map(|t| theirs.map(|c| t.inverse().apply(c)))
                        .filter(inside)
                        .chain(corners(&own).into_iter().filter(|_| !turns_under))
                        .map(|c| {
                            rel.windows(2)
                                .map(|w| norm(sub(w[0].apply(c), w[1].apply(c))))
                                .sum::<f64>()
                        })
                        .fold(0.0, f64::max);
                    assert!(
                        travelled <= t.travel + 1e-6,
                        "{what}: #{m} past #{other}: {travelled} > {t:?}"
                    );
                    assert!(
                        turns_under || t.travel <= 4.0 * travelled + 1e-6,
                        "{what}: #{m} past #{other}: {t:?} for {travelled}"
                    );
                }
            }
        }
    }

    /// [`holds`] of a run along the path of [`MACHINE`]'s `rail_along`.
    pub(crate) fn a_run_is_bounded(
        design: &Design,
        run: &super::super::Leaving,
        range: (f64, f64),
        what: &str,
    ) {
        let boxes = machine_boxes();
        let rail = path_rail(design, 0).expect("the path");
        let path = PathSweep::of_run(design, (0, rail), run.frames, &boxes, run.sides);
        assert!(!path.loose);
        let at = |u: f64| (run.pose)(u).expect("a pose");
        holds(&path, (run.base, &boxes), &at, range, &|m| m >= 2, what);
    }

    /// The same of a run whose pinions turn gears: member `m` has the box `boxes[m]`, `turns` says which ones turn.
    pub(crate) fn a_geared_run_is_bounded(
        design: &Design,
        run: &super::super::Leaving,
        boxes: &[Option<BBox>],
        (lo, hi): (f64, f64),
        turns: &dyn Fn(usize) -> bool,
        what: &str,
    ) {
        const STEPS: usize = 120;
        let rail = path_rail(design, 0).expect("the path");
        let path = PathSweep::of_run(design, (0, rail), run.frames, boxes, run.sides);
        assert!(!path.loose, "{what}");
        for k in 0..12 {
            let u = |i: usize| lo + (hi - lo) * (k as f64 + i as f64 / STEPS as f64) / 12.0;
            let poses: Vec<_> = (0..=STEPS)
                .map(|i| (run.pose)(u(i)).expect("a pose"))
                .collect();
            let span = path.span(u(0), u(STEPS));
            let bound = |m: usize, other: usize| path.between(m, other, span.as_ref());
            no_point_outruns((run.base, boxes), &poses, &bound, turns, what);
        }
    }

    #[test]
    fn no_point_travels_further_than_its_path_says() {
        // Value: protects=the bound a certified interval rests on: no point of a member moves
        // further past another one between two driver values than the path says, whichever of the
        // two is the track's, the carriage's or on the pinion it rolls, and whichever the solver
        // moves; fails_when=a turn, an arm or the pinion's own spin is left out, or the reach is
        // taken from the wrong frame; why_new=the bound was read off the poses; seam=
        // PathSweep::between; no_claim=the turning itself (path_frame's tests)
        for (order, names) in [
            ("track, carriage, pinion, flag", [0, 1, 2, 3]),
            ("carriage, track, pinion, flag", [1, 0, 2, 3]),
        ] {
            let d = design_of(&MACHINE.replace("ORDER", order));
            let g = build_graph(&d);
            let (base, coords) = posed(&d, &g, &[]);
            let all = machine_boxes();
            let boxes: Vec<Option<BBox>> = names.iter().map(|&k: &usize| all[k]).collect();
            let held = |k: usize| d.mech_joints[k].at.is_some();
            let path =
                PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, (0, &[0]), &held, false);
            assert!(!path.loose && path.dependents.is_empty());
            let (lo, hi) = d.mech_joints[0].range.expect("a range");
            let at = |u: f64| posed(&d, &g, &[(0, 0, u)]).0;
            let turns = |m: usize| names[m] >= 2;
            holds(&path, (&base, &boxes), &at, (lo, hi), &turns, order);
        }
    }

    /// 768 mm of 2 mm waves whose heading swings 11.1 degrees either way: a block with an arm
    /// 100 mm ahead (#1), a link (#2) from the arm's tip to a slide (#3) that runs along the
    /// line. `LINK` leaves the link out or puts it in.
    const TOWED: &str = r#"
struct Seat { d: Length }
fn at(i: Count) -> (Length, Length, Length) {
    return (0.25mm * i, 0.062449917mm * cos(i * 45deg), 0mm);
}
fn main() {
    process fdm;
    let path = point_path([at(i) for i in 0..3073], (0, 0, 1));
    let track = move(box(900mm, 10mm, 5mm), 0mm, -5mm, -30mm);
    let carriage = on_path(fuse(move(box(4mm, 4mm, 4mm), -2mm, -2mm, -2mm), move(box(4mm, 4mm, 100mm), -2mm, -2mm, 0mm)), path, 0mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 0mm, path_length(path));
    let link = move(box(58mm, 4mm, 2mm), 94mm, -2mm, 3mm);
    let slider = move(box(6mm, 6mm, 4mm), 145mm, -3mm, -2mm);
    let tip = move(cylinder(1mm, 1mm, datum_z()), 98mm, 0mm, 3mm);
    let end = move(cylinder(1mm, 1mm, datum_z()), 148mm, 0mm, 3mm);
    pivot(provide(carriage.tip, Seat { d: 1mm }, tip), provide(link.tip, Seat { d: 1.2mm }, tip));
    pivot(provide(slider.end, Seat { d: 1mm }, end), provide(link.end, Seat { d: 1.2mm }, end));
    let way = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 148mm, 0mm, 0mm);
    slide(provide(track.way, Seat { d: 1mm }, way), provide(slider.way, Seat { d: 1.2mm }, way), -5mm, 800mm);
    let demo = assembly(track, carriage, link, slider);
    emit demo;
}
"#;

    #[test]
    fn what_a_loop_ties_to_a_path_is_not_read_off_samples_in_step_with_its_waves() {
        // Value: protects=a part the path moves through a loop, which only the poses tell of, is
        // never certified on samples that all see the path at one phase of its waves; fails_when=
        // such a sweep is taken as resolved (the link that swings 19 mm in every wave stands
        // straight at each of them), or every sweep with a loop is called unresolved, its samples
        // close enough or not; why_new=the samples along a path were only spread by its turning;
        // seam=PathSweep::unresolved
        let d = design_of(TOWED);
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = [
            block([0.0, -5.0, -30.0], [900.0, 5.0, -25.0]),
            block([-2.0, -2.0, -2.0], [100.0, 2.0, 2.0]),
            block([94.0, -2.0, 3.0], [152.0, 2.0, 5.0]),
            block([145.0, -3.0, -2.0], [151.0, 3.0, 2.0]),
        ];
        let held = |_: usize| false;
        let path =
            PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, (0, &[0]), &held, false);
        assert!(path.loose);
        assert!(path.bounds(0, 1) && !path.bounds(0, 2) && !path.bounds(0, 3));
        let at = |qs: &[f64]| {
            let poses: Vec<_> = qs.iter().map(|&q| posed(&d, &g, &[(0, 0, q)]).0).collect();
            path.unresolved(qs, &poses.iter().map(Some).collect::<Vec<_>>(), &boxes)
        };
        let wave = d.path_rails[0].length() / 384.0;
        // A wave apart, on the crests: nothing swings.
        let crests: Vec<f64> = (0..5).map(|i| wave * f64::from(i)).collect();
        let why = at(&crests).expect("not resolved");
        assert!(why.contains("bends to and fro"), "{why}");
        // The same stretch in steps that show every wave.
        let fine: Vec<f64> = (0..=256).map(|i| wave * f64::from(i) / 64.0).collect();
        assert_eq!(at(&fine), None);
        // And what the joints that move with it are looked for at: a pose off the crests.
        let rail = &d.path_rails[0];
        let off = off_phase(rail, &crests);
        assert_eq!(off.len(), 4, "{off:?}");
        for u in off {
            let turned = rail.frames.0.angle(rail.shown(0.0), rail.shown(u)).unwrap();
            assert!(turned > 0.1, "{u}: {turned}");
        }
        // The slide driven, the carriage towed along the path by the link: the path is no
        // driver's own then, and the same waves are read off where the carriage sits on it.
        let path =
            PathSweep::of_mechanism(&d, &g, (&base, &boxes), &coords, (3, &[3]), &held, false);
        assert!(path.loose && path.driven.is_none() && path.dependents.len() == 1);
        let at = |us: &[f64]| {
            let poses: Vec<_> = us.iter().map(|&u| posed(&d, &g, &[(0, 0, u)]).0).collect();
            path.unresolved(us, &poses.iter().map(Some).collect::<Vec<_>>(), &boxes)
        };
        let why = at(&crests).expect("not resolved");
        assert!(why.contains("bends to and fro"), "{why}");
        assert_eq!(at(&fine), None);
    }

    const BESIDE: &str = "
struct Seat { d: Length }
fn main() { process fdm; emit machine(); }
fn machine() -> Part {
    let path = point_path([(i * 10mm, 0mm, 0mm) for i in 0..11], (0, 0, 1));
    let base = rack_along(path, 1mm, 20deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 95mm);
    let at = 5mm + 8 * 3.14159265358979mm;
    let sled = move(box(10mm, 6mm, 3mm), at, 0mm, 0mm);
    let pinion = move(spur_gear(1mm, 10, 20deg, 4mm), at, 2.85mm, 4mm);
    let pin = move(cylinder(2mm, 1mm, datum_z()), at, 2.85mm, 4mm);
    let hole = move(cylinder(2.4mm, 1mm, datum_z()), at, 2.85mm, 4mm);
    let mark = rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    rail(provide(base.bar, Seat { d: 4mm }, mark), provide(sled.bore, Seat { d: 4.6mm }, mark), -15mm, 15mm);
    pivot(provide(sled.post, Seat { d: 2mm }, pin), provide(pinion.hub, Seat { d: 2.4mm }, hole));
    rack_drive(base, pinion);
    return assembly(base, sled, pinion);
}";

    // Value: protects=the sweep of a plain rail takes samples for the pinion that it rolls; fails_when=a long rail with a
    // small pinion is sampled as if nothing turned; why_new=only a machine with a `gear_drive` was asked; seam=fastest
    #[test]
    fn a_pinion_beside_a_plain_rail_counts_as_a_gear_of_its_sweep() {
        let d = crate::motion_check::tests::design_of(BESIDE);
        let graph = crate::assembly::build_graph(&d);
        // (One mm of way is one mm of its pitch circle, 5 mm from the axis, and a straight way turns no frame.)
        let run = fastest(&d, &graph, 0.into()).run;
        assert!((run - 0.2).abs() < 1e-12, "{run}");
    }

    #[test]
    fn a_rack_driven_by_a_loop_leaves_its_pinion_open() {
        let src = BESIDE.replace(
            "return assembly(base, sled, pinion);",
            "
            let crank = box(2mm, 3mm, 1mm);
            let rod = box(10mm, 3mm, 1mm);
            let zero = cylinder(1mm, 1mm, datum_z());
            let tip = move(zero, 1.5mm, 0mm, 0mm);
            let end = move(zero, 11.5mm, 0mm, 0mm);
            let fit = Seat { d: 1mm };
            let bore = Seat { d: 1.6mm };
            pivot(provide(base.h, fit, zero), provide(crank.a, bore, zero), -1rad, 1rad, 0rad);
            pivot(provide(crank.b, fit, tip), provide(rod.a, bore, tip));
            pivot(provide(sled.h, fit, end), provide(rod.b, bore, end));
            return assembly(base, sled, pinion, crank, rod);",
        );
        let d = design_of(&src);
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = vec![block([-100.; 3], [100.; 3]); g.parts.len()];
        // Radius 5 mm. A rack stroke of 0.00842 mm gives 0.001684 rad,
        // beyond the 0.00673 / 5 rad seen without the reversal.
        let path = PathSweep::of_mechanism(
            &d,
            &g,
            (&base, &boxes),
            &coords,
            (2, &[2]),
            &|_| false,
            false,
        );
        assert!(path.is_tied(2, 0) && path.tied().is_some());
    }

    #[test]
    fn a_slide_on_a_loop_has_no_pure_translation_bound() {
        let src = BESIDE.replace("rail(provide", "slide(provide").replace(
            "    rack_drive(base, pinion);",
            "    let second = move(mark, 0mm, -20mm, 0mm);
    slide(provide(base.other, Seat { d: 4mm }, second), provide(sled.other, Seat { d: 4.6mm }, second), -15mm, 15mm);
    rack_drive(base, pinion);",
        );
        let d = design_of(&src);
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = vec![block([-10.0; 3], [10.0; 3]); g.parts.len()];
        for driver in [0, 1] {
            let path = PathSweep::of_mechanism(
                &d,
                &g,
                (&base, &boxes),
                &coords,
                (driver, &[driver]),
                &|k| k == driver,
                false,
            );
            assert!(!path.bounds(1, 0), "slide #{driver}");
            assert!(path.between(1, 0, path.span(0.0, 1.0).as_ref()).is_none());
        }
    }

    include!("../../tests/fixtures/two_rack_follower.rs");

    #[test]
    fn a_curved_follower_of_two_racks_has_no_bound_for_its_flag_either() {
        let d = design_of(&two_rack_follower());
        let g = build_graph(&d);
        let (base, coords) = posed(&d, &g, &[]);
        let boxes = vec![block([-30.0; 3], [30.0; 3]); g.parts.len()];
        let train = Turned::of(&d, &g, (0, &[0]), &|_| false, false);
        let follower = train.walk.coupling(6).expect("output rail");
        assert_eq!(
            follower.racks.iter().filter(|r| r.rail == 0.into()).count(),
            2
        );
        let path = PathSweep::of_train(&d, &g, (&base, &boxes), &coords, &train, &|_, _| false);
        for m in [7, 8] {
            assert!(!path.bounds(m, 0));
            assert!(path.may_move(m, 0) && path.is_tied(m, 0), "member {m}");
        }
        assert!(!path.is_tied(7, 8) && !path.is_tied(0, 1));
        assert!(path.tied().expect("unbounded").contains("rail_along"));
    }
}
