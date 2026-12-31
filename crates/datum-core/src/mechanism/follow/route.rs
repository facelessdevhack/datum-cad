//! The way of one driver over its whole range, walked ONCE for all the poses asked for on it: a
//! pose far along a path that turns hundreds of times needs more jumps than one pose may take.
//! The marks on it depend on the design, the held joints and the range only, never on the poses
//! asked for: a pose is the same in any order and on any thread.

use std::sync::OnceLock;

use super::*;

/// The most work one side of the way may take: [`WORK`] is one pose's.
const WALK: usize = 100_000;

/// The poses of a driver over its range, every other override held.
pub struct Route {
    motion: crate::ir::MotionRef,
    held: Vec<CoordOverride>,
    ends: (f64, f64),
    /// Towards the lower and the upper end, from the built pose on.
    marks: [OnceLock<Vec<Mark>>; 2],
}

/// The value of the driver and every coordinate at a place the linkage was followed to.
type Mark = (f64, Vec<Vec<f64>>);

impl Route {
    /// Coordinate 0 of `joint` from `ends.0` to `ends.1`.
    pub fn new(joint: usize, held: Vec<CoordOverride>, ends: (f64, f64)) -> Route {
        Self::for_motion(
            crate::ir::MotionRef {
                joint,
                component: 0,
            },
            held,
            ends,
        )
    }

    pub fn for_motion(
        motion: crate::ir::MotionRef,
        held: Vec<CoordOverride>,
        ends: (f64, f64),
    ) -> Route {
        Route {
            motion,
            held,
            ends,
            marks: [OnceLock::new(), OnceLock::new()],
        }
    }

    /// What is asked for with the driver at `v`.
    pub(crate) fn overrides(&self, v: f64) -> Vec<CoordOverride> {
        let mut all = self.held.clone();
        all.push(self.motion.at(v));
        all
    }

    /// The last mark on the way from the built value `from` to `v` (past the range: at its end).
    /// `leg`: the motion of the
    /// driver from the built pose to a value.
    pub(in crate::mechanism) fn mark<'a>(
        &self,
        (from, v): (f64, f64),
        start: &[Vec<f64>],
        leg: impl Fn(f64) -> Leg<'a>,
    ) -> Option<Mark> {
        let up = v >= from;
        let end = if up { self.ends.1 } else { self.ends.0 };
        let marks = self.marks[usize::from(up)].get_or_init(|| {
            let mut marks = Vec::new();
            let mut work = Work(WALK);
            let whole = leg(end);
            if let Begin::At(loops, here) = whole.begin(start, &mut work) {
                let mut mark = |p: &Place| marks.push((from + (end - from) * p.s, p.q.clone()));
                // (Where it ends, each pose past it finds out for itself.)
                let _ = loops.run_on(*here, &mut work, &mut mark);
            }
            marks
        });
        let before = marks.partition_point(|(at, _)| (at - from).abs() <= (v - from).abs());
        marks.get(before.checked_sub(1)?).cloned()
    }
}
