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
            Halt::OutOfWork | Halt::Ends => format!(
                "following the linkage there took more work than one pose may, it got to {at}"
            ),
        };
        format!("{which}: {why}")
    }
}

/// The samples `unsolved` of a sweep of joint `joint`, sorted: those that are failures (the
/// loops do not close there), and the undecided ones. `stop` says what stopped a sample.
pub(super) fn sorted_out(
    joint: usize,
    unsolved: &[f64],
    stop: impl Fn(f64) -> Option<Stop> + Sync,
) -> (Vec<f64>, Vec<Undecided>) {
    use rayon::prelude::*;
    let stops: Vec<Option<Stop>> = unsolved.par_iter().map(|&q| stop(q)).collect();
    let (mut failed, mut undecided) = (Vec::new(), Vec::<Undecided>::new());
    for (&q, stop) in unsolved.iter().zip(stops) {
        let Some(Stop { why, at }) = stop.filter(|s| s.why != Halt::Ends) else {
            failed.push(q);
            continue;
        };
        let driver = at.iter().find(|&&(j, c, _)| (j, c) == (joint, 0));
        let at = driver.map_or(q, |&(_, _, v)| v);
        match undecided.last_mut() {
            // The place is found anew for every sample, to within the solver's shortest jump.
            Some(u) if u.why == why && why == Halt::TwoWays && (u.at - at).abs() <= SAME_PLACE => {
                u.to = q;
                u.samples += 1;
            }
            Some(u) if u.why == why && why == Halt::OutOfWork => {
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
    (failed, undecided)
}

/// Two samples that stop this near to each other (mm or rad) stop at the same place.
const SAME_PLACE: f64 = 1e-2;
