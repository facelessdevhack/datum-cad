//! Two parts that turn past each other about two lines, or about one: what two gears in mesh do, a gear and what carries
//! it, a planet and its ring.
//!
//! The train of the drive says how fast each pivot between them turns and the design where its axis is, so their pose to
//! each other is known at every moment between two samples, not only at these. [`Rolling::apart`] asks of the two poses
//! at the ends whether they are where the train puts them: a motion that is not this one proves nothing.

use super::{corner_travel, PairMeshes};
use crate::assembly::Transform;
use crate::collide::turning::{least_gap, Turning};
use crate::collide::{cross, dot, scale, sub};
use crate::geom::BBox;

/// Two axes no farther (mm, and as directions) apart than this are one.
const ONE_AXIS: f64 = 1e-9;
/// No point of a part (mm) may be farther than this from where the train puts it.
const OFF_MM: f64 = 1e-6;

/// How one part turns past another one: about a line that stays put in itself, then about one that stays put in the other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Rolling {
    /// Its own line at the build pose (world), and how far (rad per rad of the drive) it turns about it past the body that
    /// carries both lines.
    own: Turning,
    /// The same of the other one.
    others: Turning,
}

impl Rolling {
    /// `way`: the pivots between the two, from the moving one to the other: the axis (the `+Z` of a frame, world, build
    /// pose) and how fast what is on the moving one's side turns past what is on the other's. `None`: nothing turns, or
    /// about more than two lines.
    pub(super) fn of(way: &[(Transform, f64)]) -> Option<Rolling> {
        let mut lines: Vec<Turning> = Vec::new();
        for (axis, rate) in way.iter().filter(|(_, rate)| *rate != 0.0) {
            let (at, z) = (axis.trans, axis.z_axis());
            let by = scale(z, *rate);
            let is_same = |last: &Turning| {
                let off = [cross(z, last.by), cross(sub(last.at, at), z)];
                off.iter().all(|v| dot(*v, *v).sqrt() <= ONE_AXIS)
            };
            match lines.last_mut().filter(|last| is_same(last)) {
                Some(last) => last.by = std::array::from_fn(|k| last.by[k] + by[k]),
                None => lines.push(Turning { at, by }),
            }
            // (Two that cancel out are none: what is on either side of them may be on one line.)
            lines.retain(|l| dot(l.by, l.by).sqrt() > ONE_AXIS);
        }
        let still = Turning {
            at: [0.0; 3],
            by: [0.0; 3],
        };
        match lines[..] {
            [own] => Some(Rolling { own, others: still }),
            [own, last] => Some(Rolling {
                own,
                others: Turning {
                    by: scale(last.by, -1.0),
                    ..last
                },
            }),
            _ => None,
        }
    }

    /// How the moving part, at the pose `at`, and the other one turn from there on, seen from the body between them.
    fn turning(&self, at: &Transform) -> [Turning; 2] {
        let own = Turning {
            at: at.apply(self.own.at),
            by: at.apply_dir(self.own.by),
        };
        [own, self.others]
    }

    /// The pose of the moving part, now at the pose `at`, after `by` rad of the drive.
    fn after(&self, at: &Transform, by: f64) -> Transform {
        let [on, back] = self.turning(at).map(|t| t.after(by));
        back.inverse().compose(&on).compose(at)
    }

    /// A lower bound (mm) of the gap between the two bodies while the drive goes from the pose `ends[0]` of the moving one
    /// to `ends[1]`, `way` rad on, by way of `middle`; not above `enough`. `None`: it is not shown that they keep apart.
    pub(super) fn apart(
        &self,
        (meshes, mbox): (&PairMeshes, &BBox),
        (ends, middle): ([&Transform; 2], &Transform),
        way: f64,
        enough: f64,
    ) -> Option<f64> {
        // (A mesh of the solids alone does not stand for the whole body.)
        if meshes.within.is_some() || way.is_nan() || way <= 0.0 {
            return None;
        }
        let half = 0.5 * way;
        for (end, by) in ends.into_iter().zip([-half, half]) {
            let off = corner_travel(mbox, &self.after(middle, by), end);
            // (Not a number: not where it is said to be.)
            if off.is_nan() || off > OFF_MM {
                return None;
            }
        }
        let bodies = (&meshes.moving.moved(middle), &meshes.still);
        least_gap(
            bodies,
            self.turning(middle),
            half,
            (2.0 * OFF_MM, enough + 2.0 * OFF_MM),
        )
        .map(|gap| gap - 2.0 * OFF_MM)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::motion_check::along::PathSweep;
    use crate::motion_check::relative;

    /// That the poses of `m` past `other` (`posed`: the solver's, by the drive) are where [`Rolling::after`] puts them, a
    /// good way on and back.
    pub(in crate::motion_check) fn is_foretold(
        path: &PathSweep,
        base: &[Option<Transform>],
        posed: &dyn Fn(f64) -> Vec<Option<Transform>>,
        (m, other): (usize, usize),
    ) {
        let cube = BBox {
            min: [-9.0; 3],
            max: [9.0; 3],
        };
        for (m, other) in [(m, other), (other, m)] {
            let rolling = path.rolling(m, other).expect("two lines");
            let past = |u: f64| relative(base, &posed(u), other, m).expect("placed");
            for (from, by) in [(0.0, 0.4), (0.3, 0.9), (1.1, -0.7)] {
                let told = rolling.after(&past(from), by);
                let off = corner_travel(&cube, &told, &past(from + by));
                assert!(
                    off < 1e-9,
                    "{m} past {other} from {from} by {by}: {off} mm off"
                );
                // (The other way round it is somewhere else: the poses do tell.)
                let back = corner_travel(&cube, &rolling.after(&past(from), -by), &past(from + by));
                assert!(back > 0.1, "{m} past {other}: {back}");
            }
        }
    }

    // Value: protects=two pivots on one axis count as one, what cancels out is none and three lines are too many;
    // fails_when=a line between is lost: a body would be taken to turn about two lines when it turns about three;
    // why_new=new; seam=Rolling::of
    #[test]
    fn only_two_lines_are_two_lines() {
        let at = |x: f64| Transform::translation(x, 0.0, 0.0);
        let over = Transform::rotation(1.0, 0.0, 0.0, std::f64::consts::PI).expect("an axis");
        let by = |way: &[(Transform, f64)]| Rolling::of(way).map(|r| [r.own.by[2], r.others.by[2]]);
        assert_eq!(by(&[(at(0.0), 2.0), (at(0.0), 1.0)]), Some([3.0, 0.0]));
        assert_eq!(
            by(&[(at(0.0), 2.0), (over, 0.5), (at(9.0), 1.0)]),
            Some([1.5, -1.0])
        );
        assert_eq!(
            by(&[(at(0.0), 2.0), (at(5.0), 0.0), (at(9.0), 1.0)]),
            Some([2.0, -1.0])
        );
        assert_eq!(by(&[(at(0.0), 2.0), (at(5.0), 1.0), (at(9.0), 1.0)]), None);
        // Between two pivots on one axis one that turns nothing, or two that undo each other.
        let undone = [
            (at(0.0), 1.0),
            (at(5.0), 1.0),
            (at(5.0), -1.0),
            (at(0.0), 1.0),
        ];
        assert_eq!(by(&undone), Some([2.0, 0.0]));
        assert_eq!(by(&[(at(0.0), 1.0), (at(0.0), -1.0)]), None);
        assert_eq!(by(&[]), None);
    }
}
