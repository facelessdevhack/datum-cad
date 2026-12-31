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
/// A joint stands differently on two ways if it does by this part of what the one that differs most
/// does.
const PARTING: f64 = 0.1;
/// A joint is out of its range past this (rad or mm), as the motion check has it.
const RANGE_SLACK: f64 = 1e-6;
/// The most work it may take to find out why a linkage is stuck: every way on is walked to
/// its end before the design is told that it does not close.
const SEARCH: usize = 2 * WORK;
/// How far joints are turned (rad) to look for a pose that lies far from the known ones.
const TURNED: [f64; 4] = [0.5, -0.5, 1.5, -1.5];

/// Where a way ended, and the closed poses just past it.
pub(super) enum Ended {
    Stuck(Box<Place>, Vec<Place>),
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
            let open: Vec<&Place> = (ways.iter())
                .filter(|w| self.beyond(w).is_empty())
                .collect();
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

    /// The joints that stand differently in `ways`; with less than two of them, those that go
    /// where the loops of `here` hold least.
    pub(super) fn parting(&self, here: &Place, ways: &[Place]) -> Vec<usize> {
        let apart: Vec<f64> = (self.unknowns.iter().enumerate())
            .map(|(k, &(j, c))| {
                let at = ways.iter().map(|w| w.q[j][c]);
                let (lo, hi) = at.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                    (lo.min(v), hi.max(v))
                });
                let by = match (ways.len(), here.weak.first()) {
                    (0 | 1, weak) => weak.map_or(0.0, |weak| weak[k].abs()),
                    _ => hi - lo,
                };
                by * self.scale((j, c))
            })
            .collect();
        let most = apart.iter().copied().fold(0.0, f64::max);
        let far = |k: &usize| most > 0.0 && apart[*k] >= PARTING * most;
        let mut found: Vec<usize> = (0..apart.len())
            .filter(far)
            .map(|k| self.unknowns[k].0)
            .collect();
        found.dedup();
        found
    }

    /// The pose `here` with the unknowns moved `by` along `way`.
    fn moved(&self, here: &Place, way: &DVector<f64>, by: f64) -> Vec<Vec<f64>> {
        let mut q = here.q.clone();
        for (&(j, c), d) in self.unknowns.iter().zip(way.iter()) {
            q[j][c] += d * by;
        }
        q
    }

    /// The joints the loops move that are out of their range in `pose`, and what they reach.
    fn beyond(&self, pose: &Place) -> Vec<(usize, f64)> {
        let mut found: Vec<(usize, f64)> = Vec::new();
        let mut look = |j: usize, c: usize, x: f64| {
            let spec = &self.design.mech_joints[j];
            let x = standing_at(spec, c, x);
            let out = spec
                .coordinate(c)
                .range
                .is_some_and(|(lo, hi)| !(x >= lo - RANGE_SLACK && x <= hi + RANGE_SLACK));
            if out && !spec.kind.table().support {
                found.push((
                    crate::ir::MotionRef {
                        joint: j,
                        component: c,
                    }
                    .slot(self.design),
                    x,
                ));
            }
        };
        for &(j, c) in &self.unknowns {
            look(j, c, pose.q[j][c]);
        }
        let placed = self.walk.place(self.design, &pose.q);
        for cut in &self.walk.cuts {
            let Some(j) = cut.joint else { continue };
            if let Some(xs) = cut.read_all(self.design, j, &placed, 0.0) {
                for (i, x) in xs.into_iter().enumerate() {
                    if cut.at.get(i).is_some_and(Option::is_none) {
                        look(j, i, x);
                    }
                }
            }
        }
        found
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
    /// a closed pose at all where the drivers are to go, one with every joint in its range, and
    /// if there are none but others, the joints that are out of it. `even`: the pose the equal
    /// jumps from the start end in, if the loops close there.
    pub(super) fn why_stuck(
        &self,
        here: &Place,
        mut ways: Vec<Place>,
        even: impl FnOnce(&mut Work) -> Option<Vec<Vec<f64>>>,
    ) -> (Halt, Vec<(usize, f64)>) {
        let mut work = Work(SEARCH);
        let there = match ways.len() {
            0 | 1 => Halt::NotShown,
            _ => Halt::TwoWays,
        };
        // Whether `end` is a pose the linkage may stand in; the first that is not is kept.
        let mut beyond = Vec::new();
        let mut may_stand = |end: &Place| {
            let out = match end.closed() {
                true => self.beyond(end),
                false => return false,
            };
            if beyond.is_empty() {
                beyond.clone_from(&out);
            }
            out.is_empty()
        };
        let even = even(&mut work).and_then(|q| self.place(1.0, q));
        if even.is_some_and(|end| may_stand(&end)) {
            return (there, Vec::new());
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
            if end.is_some_and(|end| may_stand(&end)) {
                return (there, Vec::new());
            }
        }
        // None is found at once: where the ways lead.
        while let Some(way) = ways.pop() {
            match self.run_on(way, &mut work, &mut |_| {}) {
                Ok((end, _)) if may_stand(&end) => return (there, Vec::new()),
                Ok(_) => {}
                Err(Ended::Spent(_)) => return (Halt::OutOfWork, Vec::new()),
                Err(Ended::Stuck(_, more)) => ways.extend(more),
            }
        }
        match beyond.is_empty() {
            true => (Halt::Ends, beyond),
            false => (Halt::OutOfRange, beyond),
        }
    }
}
