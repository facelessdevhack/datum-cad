//! The free pivots that lead a train of gears: how far each is swept.

use super::drives::{at_samples, Drive, Posing};
use crate::mechanism::gears::Free;

/// How many turns the fastest gear of a train may make while a free one is swept. (Each takes as many samples as
/// another sweep has: about a second for two gears of 20 teeth.)
pub(super) const MOST_TURNS: i128 = 24;

/// `free` taken from where it stands through the turns after which its train stands as before, or why that is
/// not done.
pub(super) fn drive(
    posing: &Posing<'_>,
    ranged: &[usize],
    base_values: &[Option<Vec<f64>>],
    free: &Free,
) -> Result<Drive, String> {
    let from = (base_values.get(free.pivot))
        .and_then(|v| v.as_ref()?.first().copied())
        .unwrap_or(0.0);
    let how_far = match free.turns {
        Some((turns, fastest)) if fastest <= MOST_TURNS => {
            let to = from + turns as f64 * std::f64::consts::TAU;
            let mut drive = at_samples(posing, ranged, base_values, free.pivot, (from, to));
            drive.laps = usize::try_from(fastest).unwrap_or(1).max(1);
            return Ok(drive);
        }
        Some((turns, fastest)) => format!(
            "only after {turns} turns of it do all gears stand as they did, and in these the fastest one turns \
             {fastest} times (at most {MOST_TURNS} are swept)"
        ),
        None => "the turns after which all gears stand as they did are too many to count".into(),
    };
    Err(format!(
        "pivot #{} turns a train of gears and has no range: {how_far}, so what the parts on the gears run into is \
         not known; left indeterminate, not reported clear. {}",
        free.pivot, WRITE_A_RANGE
    ))
}

/// What a sweep of a pivot without a range asks for where it does not pass.
pub const WRITE_A_RANGE: &str =
    "Give that pivot the range it really turns through: `pivot(a, b, lo, hi)`, at most a full turn";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mechanism::gears::{frees, tests::wheels};

    // Value: protects=samples that show a pivot turning where it makes whole turns between even ones; fails_when=only what
    // it turns is counted and that is slower; why_new=a range has one turn at most, this has more; seam=drive
    #[test]
    fn the_drive_itself_turns_an_eighth_between_samples_at_most() {
        // 12 teeth on 36: three turns of the drive are one of the other gear.
        let of = [("a", 12, 0.0, 0.0, ""), ("b", 36, 5.0, 24.1, "")];
        let design = crate::motion_check::tests::design_of(&wheels(&of, "    gear_drive(a, b);"));
        let graph = crate::assembly::build_graph(&design);
        let base = crate::assembly::solve(&design, &graph);
        let geared = crate::mechanism::geared_pivots(&design, &graph);
        let posing = Posing {
            design: &design,
            actual: &design,
            graph: &graph,
            base: &base,
            finished: None,
            geared: &geared,
        };
        let values = crate::mechanism::values_of(&design, &graph, &base, &geared);
        let free = &frees(&design, &graph)[0];
        let drive = super::drive(&posing, &[], &values, free).expect("a way");
        assert!((drive.range.1 - 3.0 * std::f64::consts::TAU).abs() < 1e-9);
        let most = drive.qs.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
        assert!(most < std::f64::consts::FRAC_PI_4 + 1e-9, "{most}");
        assert_eq!((drive.moved_with, drive.laps), (vec![0], 3));
    }
}
