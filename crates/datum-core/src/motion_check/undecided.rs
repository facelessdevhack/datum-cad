//! The samples of a sweep the linkage could not be FOLLOWED to ([`crate::mechanism::Stop`]):
//! which of them are a failure and which are not decided.

use crate::mechanism::{Halt, Stop};

/// Neighbouring samples whose pose is not decided for one and the same reason: no failure, and
/// never a pass. Driver values.
#[derive(Clone, Debug, PartialEq)]
pub struct Undecided {
    pub from: f64,
    pub to: f64,
    pub samples: usize,
    pub why: Halt,
    /// Where the driver stood when the linkage could not be followed any further.
    pub at: f64,
}

impl Undecided {
    /// What the report says, `unit` writing a driver value.
    pub fn text(&self, unit: impl Fn(f64) -> String) -> String {
        let which = if self.samples == 1 {
            format!("the pose at driver {} is not decided", unit(self.from))
        } else {
            let (from, to) = (unit(self.from), unit(self.to));
            format!(
                "the poses from driver {from} to {to} ({} samples) are not decided",
                self.samples
            )
        };
        let at = unit(self.at);
        let why = match self.why {
            Halt::TwoWays => format!(
                "close to {at} the linkage can go two ways and nothing in the design says which one it \
                 takes: end the range before it, or add a part that leads the linkage through"
            ),
            Halt::NotShown => format!(
                "the loops close there, but the linkage could be followed to {at} only: its way ends \
                 there or runs through a place too narrow to tell"
            ),
            Halt::OutOfWork | Halt::Ends | Halt::OutOfRange => format!(
                "following the linkage there took more work than one pose may, it got to {at}"
            ),
        };
        format!("{which}: {why}")
    }
}

/// The samples `unsolved` of the samples `all` of a sweep of joint `joint`, sorted: those that are
/// failures (no closed pose is found there), those that take a joint out of its range (what it
/// reaches where it leaves it first, into `beyond`, as [`super::Sweep::out_of_range`]), and the
/// undecided ones. `stop` says what stopped a sample.
pub(super) fn sorted_out(
    motion: impl Into<crate::ir::MotionRef>,
    (all, unsolved): (&[f64], &[f64]),
    beyond: &mut Vec<(usize, f64, f64)>,
    stop: impl Fn(f64) -> Option<Stop> + Sync,
) -> (Vec<f64>, Vec<Undecided>) {
    use rayon::prelude::*;
    let motion = motion.into();
    let stops: Vec<Option<Stop>> = unsolved.par_iter().map(|&q| stop(q)).collect();
    let (mut failed, mut undecided) = (Vec::new(), Vec::<Undecided>::new());
    let place = |q: f64| all.iter().position(|&x| x == q);
    let next = |a: f64, b: f64| place(a).map(|k| k + 1) == place(b);
    for (&q, stop) in unsolved.iter().zip(stops) {
        let Some(Stop {
            why,
            at,
            beyond: out,
        }) = stop.filter(|s| s.why != Halt::Ends)
        else {
            failed.push(q);
            continue;
        };
        if why == Halt::OutOfRange {
            for (joint, reaches) in out {
                match beyond.iter_mut().find(|b| b.0 == joint) {
                    Some(first) if first.1 <= q => {}
                    Some(first) => *first = (joint, q, reaches),
                    None => beyond.push((joint, q, reaches)),
                }
            }
            continue;
        }
        let driver = at
            .iter()
            .find(|&&(j, c, _)| (j, c) == (motion.joint, motion.component));
        let at = driver.map_or(q, |&(_, _, v)| v);
        match undecided.last_mut() {
            // The place is found anew for every sample, to within the solver's shortest jump.
            Some(u)
                if u.why == why
                    && next(u.to, q)
                    && (why == Halt::OutOfWork || (u.at - at).abs() <= SAME_PLACE) =>
            {
                u.to = q;
                u.samples += 1;
            }
            _ => undecided.push(Undecided {
                from: q,
                to: q,
                samples: 1,
                why,
                at,
            }),
        }
    }
    beyond.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
    (failed, undecided)
}

/// Two samples that stop this near to each other (mm or rad) stop at the same place.
const SAME_PLACE: f64 = 1e-2;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::discharge::Status;

    #[test]
    fn only_loops_shown_not_to_close_are_a_failure() {
        // Value: protects=samples past a pose with two ways, or out of work, are never a failure and
        // never a pass, and are told as one stretch; fails_when=they are counted with the loops that
        // do not close, or dropped; why_new=every sample without a pose was a failure;
        // seam=Sweep::status
        let stop = |q: f64| {
            let mut beyond = Vec::new();
            let (why, at) = match q {
                q if q < 1.0 => return None,
                q if q < 2.0 => (Halt::Ends, 1.0),
                q if q < 4.0 => (Halt::TwoWays, 2.0 + 1e-6 * q),
                q if q < 9.0 => (Halt::OutOfWork, 4.0 + 0.1 * q),
                q => {
                    beyond = vec![(5, 0.1 * q), (2, q)];
                    (Halt::OutOfRange, 8.5)
                }
            };
            let at = vec![(7, 0, 0.0), (3, 0, at)];
            Some(Stop { why, at, beyond })
        };
        let unsolved = [0.5, 1.5, 2.5, 3.0, 3.5, 5.0, 6.0, 8.0, 9.0, 10.0];
        // At 7 there is a pose: what is undecided on either side of it is told apart.
        let all = [0.5, 1.0, 1.5, 2.5, 3.0, 3.5, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0];
        // Joint 5 was seen out of its range at a later sample, joint 4 at the first one.
        let mut beyond = vec![(4, 0.7, 1.0), (5, 9.5, 1.0)];
        let (failed, undecided) = sorted_out(3, (&all, &unsolved), &mut beyond, stop);
        assert_eq!(failed, [0.5, 1.5]);
        assert_eq!(beyond, [(4, 0.7, 1.0), (2, 9.0, 9.0), (5, 9.0, 0.9)]);
        let told: Vec<_> = undecided
            .iter()
            .map(|u| (u.from, u.to, u.samples))
            .collect();
        assert_eq!(told, [(2.5, 3.5, 3), (5.0, 6.0, 2), (8.0, 8.0, 1)]);
        let text = undecided[0].text(|v| format!("{v:.2}mm"));
        assert!(
            text.contains("from driver 2.50mm to 3.50mm (3 samples)"),
            "{text}"
        );
        assert!(
            text.contains("close to 2.00mm the linkage can go two ways"),
            "{text}"
        );
        let mut sweep = crate::motion_check::Sweep {
            component: 0,
            joint: 3,
            lo: 0.0,
            hi: 6.0,
            moved_with: vec![3],
            samples: 7,
            pairs: Vec::new(),
            gaps: Vec::new(),
            fitted_gaps: Vec::new(),
            out_of_range: Vec::new(),
            partly: Vec::new(),
            unsolved: Vec::new(),
            unsettled: Vec::new(),
            undecided,
            poses: Vec::new(),
            travels: Vec::new(),
            others_apart: false,
            springs: Vec::new(),
            statics: Vec::new(),
            spring_diagnostics: Vec::new(),
        };
        assert_eq!(sweep.status(), Status::Indeterminate);
        sweep.unsettled = vec![(1.0, "no rest".into())];
        assert_eq!(sweep.status(), Status::Fail);
        sweep.unsettled.clear();
        sweep.unsolved = failed;
        assert_eq!(sweep.status(), Status::Fail);
    }
}
