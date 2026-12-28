//! What is there where no jump is sure any more, however short: the ways that lead on, the one
//! the ranges of the joints leave ([`Leg::run_on`]), and whether the loops close at all where the
//! drivers are to go ([`Leg::why_stuck`]).

use super::*;

/// How far past a pose it is stuck in the drivers are moved to see what is there (mm).
const PROBE_MM: f64 = 2e-2;
/// The most directions out of such a pose that are tried.
const MOST_WEAK: usize = 4;
/// Two poses closer than this (mm), [`PROBE_MM`] past the one it is stuck in, are one way.
const ONE_WAY_MM: f64 = 0.1 * PROBE_MM;
/// A joint is out of its range past this (rad or mm), as the motion check has it.
const RANGE_SLACK: f64 = 1e-6;
/// The most work it may take to find out why a linkage is stuck: every way on is walked to
/// its end before the design is told that it does not close.
const SEARCH: usize = 2 * WORK;
/// How far joints are turned (rad) to look for a pose that lies far from the known ones.
const TURNED: [f64; 4] = [0.5, -0.5, 1.5, -1.5];

/// Where a way ended, and the closed poses just past it.
pub(super) enum Ended {
    Stuck(Place, Vec<Place>),
    Spent(f64),
}

impl Leg<'_> {
    /// [`Leg::run`], and on where the linkage can go two ways and the range of a joint forbids
    /// one of them.
    pub(super) fn run_on(
        &self,
        mut here: Place,
        work: &mut Work,
        passed: &mut dyn FnMut(&Place),
    ) -> Result<(Place, bool), Ended> {
        loop {
            let stuck = match self.run(here, work, passed) {
                Ok(done) => return Ok(done),
                Err(Halted::Spent(s)) => return Err(Ended::Spent(s)),
                Err(Halted::Stuck(stuck)) => stuck,
            };
            let ways = self.ways_on(&stuck, work);
            let open: Vec<&Place> = ways.iter().filter(|w| self.in_range(w)).collect();
            // (Two are all there are only where the linkage gives way in one direction.)
            here = match open[..] {
                [way] if ways.len() == 2 && self.gives_way_once(&stuck, way) => way.clone(),
                _ => return Err(Ended::Stuck(stuck, ways)),
            };
            passed(&here);
        }
    }

    /// The closed poses just past the pose `here`.
    fn ways_on(&self, here: &Place, work: &mut Work) -> Vec<Place> {
        let past = (here.s + PROBE_MM / self.shift(1.0)).min(1.0);
        let arms = self.unknowns.iter().map(|&u| self.scale(u));
        let (short, long) = arms.fold((f64::INFINITY, 1.0), |(lo, hi): (f64, f64), a| {
            (lo.min(a), hi.max(a))
        });
        // A joint leaves a dead centre by the root of what its driver moves.
        let root = |arm: f64| (2.0 * PROBE_MM * arm).sqrt();
        let mut starts = vec![here.q.clone()];
        for v in here.weak.iter().take(MOST_WEAK) {
            for size in [PROBE_MM, root(short), root(long)] {
                starts.extend([size, -size].map(|by| self.moved(here, v, by)));
            }
        }
        let mut ways: Vec<Place> = Vec::new();
        for start in starts {
            let Some(there) = self.solved(start, past, HALVED_ITERATIONS, work) else {
                continue;
            };
            let near = there.closed() && self.apart(here, &there) <= 4.0 * root(long);
            if near && ways.iter().all(|w| self.apart(w, &there) > ONE_WAY_MM) {
                ways.push(there);
            }
        }
        ways
    }

    /// The pose `here` with the unknowns moved `by` along `way`.
    fn moved(&self, here: &Place, way: &DVector<f64>, by: f64) -> Vec<Vec<f64>> {
        let mut q = here.q.clone();
        for (&(j, c), d) in self.unknowns.iter().zip(way.iter()) {
            q[j][c] += d * by;
        }
        q
    }

    /// Whether every joint the loops move is in its range.
    fn in_range(&self, pose: &Place) -> bool {
        let holds = |j: usize, x: f64| {
            let spec = &self.design.mech_joints[j];
            let x = standing(spec, x);
            spec.range
                .is_none_or(|(lo, hi)| x >= lo - RANGE_SLACK && x <= hi + RANGE_SLACK)
        };
        let placed = self.walk.place(self.design, &pose.q);
        let mut cuts = self.walk.cuts.iter().zip(&self.cuts);
        let mut unknowns = self.unknowns.iter();
        unknowns.all(|&(j, c)| {
            self.design.mech_joints[j].kind == MechKind::Rest || holds(j, pose.q[j][c])
        }) && cuts.all(|(cut, driver)| match cut.joint {
            Some(j) if driver.is_none() && self.design.mech_joints[j].kind != MechKind::Rest => {
                let read = cut.read(self.design, j, &placed, 0.0);
                read.is_none_or(|x| holds(j, x))
            }
            _ => true,
        })
    }

    /// Whether the loops stopped to feel exactly one direction in `stuck` that they feel in the
    /// pose `past` it: there two ways meet, and never more.
    fn gives_way_once(&self, stuck: &Place, past: &Place) -> bool {
        let now = (past.stand).sees(&stuck.stand, 0, stuck.jacobian.clone());
        let mut left = &past.inverse * now;
        for (mut row, size) in left.row_iter_mut().zip(past.columns.iter()) {
            row *= *size;
        }
        for (mut column, size) in left.column_iter_mut().zip(past.columns.iter()) {
            column /= *size;
        }
        let Some(parts) = left.try_svd(false, false, 5.0 * f64::EPSILON, 1_000) else {
            return false;
        };
        let lost = parts.singular_values.iter().filter(|v| **v < 0.3);
        lost.count() == 1
    }

    /// Why the linkage is not followed past `here`, from where `ways` lead on: whether there is
    /// a closed pose at all where the drivers are to go. `even`: whether the equal jumps from
    /// the start end in one.
    pub(super) fn why_stuck(
        &self,
        here: &Place,
        mut ways: Vec<Place>,
        even: impl FnOnce(&mut Work) -> bool,
    ) -> Halt {
        let mut work = Work(SEARCH);
        let there = match ways.len() {
            0 | 1 => Halt::NotShown,
            _ => Halt::TwoWays,
        };
        if even(&mut work) {
            return there;
        }
        let mut starts: Vec<_> = ways.iter().map(|w| w.q.clone()).collect();
        starts.push(here.q.clone());
        for v in here.weak.iter().take(2) {
            let angles = self.unknowns.iter().zip(v.iter());
            let angles = angles.filter(|(&(j, c), _)| turns(self.design.mech_joints[j].kind, c));
            let most = angles.fold(0.0, |m: f64, (_, d)| m.max(d.abs()));
            if most > 0.0 {
                starts.extend(TURNED.map(|by| self.moved(here, v, by / most)));
            }
        }
        for start in starts {
            let end = self.solved(start, 1.0, MAX_ITERATIONS, &mut work);
            if end.is_some_and(|end| end.closed()) {
                return there;
            }
        }
        // None is found at once: where the ways lead.
        while let Some(way) = ways.pop() {
            match self.run_on(way, &mut work, &mut |_| {}) {
                Ok(_) => return there,
                Err(Ended::Spent(_)) => return Halt::OutOfWork,
                Err(Ended::Stuck(_, more)) => ways.extend(more),
            }
        }
        Halt::Ends
    }
}
