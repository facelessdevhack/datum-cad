//! The poses the source leaves open ([`unsaid`]): a linkage built past a pose where two ways meet
//! stands on one of them (`W0773`).

use super::*;

/// The most joints one warning lists.
const LISTED: usize = 8;

/// `W0773` for the machine built in `pose`, with the joint it stands at.
pub(crate) fn unsaid(design: &Design, pose: &PoseSolution) -> Vec<(usize, Diagnostic)> {
    two_ways(design, pose).into_iter().collect()
}

/// `W0773` at the first joint whose `at` leads the linkage past a pose with two ways.
fn two_ways(design: &Design, pose: &PoseSolution) -> Option<(usize, Diagnostic)> {
    let stop = pose.stop.as_ref().filter(|s| s.why == Halt::TwoWays)?;
    let (&(joint, _, at), more) = stop.at.split_first()?;
    let spec = design.mech_joints.get(joint)?;
    let mut said = Diagnostic::warning(
        format!(
            "on the way from the drawn pose to this `at` the linkage comes to a pose it can leave in \
             two ways, with this joint close to {}, and nothing in the source says which one is \
             meant. datum took the one it stands in now. To say it, draw the parts past that pose \
             already, the way they are to stand",
            reported(design, joint, at)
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

impl Leg<'_> {
    /// The joints with a position that lead the loops `joints` are in from one pose to another.
    pub(in crate::mechanism) fn drivers_of(&self, joints: &[usize]) -> Vec<usize> {
        let mut of = vec![false; self.walk.cuts.len()];
        for c in joints.iter().flat_map(|&j| self.felt_by(j)) {
            of[c] = true;
        }
        let Some(loops) = self.linkage(of) else {
            return Vec::new();
        };
        let leads = |j: usize| {
            let cut = |(cut, way): (&CutEdge, &Option<(f64, f64)>)| {
                cut.joint == Some(j) && way.is_some_and(|(from, to)| from != to)
            };
            let tree = self.fixed[j].iter().any(|f| *f) && self.from[j] != self.to[j];
            (tree && !loops.felt_by(j).is_empty())
                || loops.walk.cuts.iter().zip(&loops.cuts).any(cut)
        };
        (0..self.fixed.len()).filter(|&j| leads(j)).collect()
    }
}
