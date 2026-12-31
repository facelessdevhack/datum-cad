//! Pairs that stand to each other as before after a part of the range.
//!
//! Where only pivots that a train of gears turns at constant rates stand between two parts, their pose to each other comes
//! back once every one of these pivots has made whole turns. How long that takes follows from the whole numbers of the train
//! ([`PathSweep::period`]), not from what the samples show. What the two do over one such stretch is then all that they
//! ever do, so their samples are spent on the first one of the range: a shaft that turns a thousand times is looked at over
//! the few turns of it that differ.

use super::along::{PathSweep, Span};
use super::{MAX_SAMPLES, MOTION_STEP_MM};
use crate::assembly::Transform;

type Pose = Vec<Option<Transform>>;

/// The samples of a pair that has some of its own.
pub(super) struct Own {
    pub qs: Vec<f64>,
    /// Every member's placement at each of them, and halfway between each two.
    pub poses: Vec<Pose>,
    pub mids: Vec<Pose>,
    pub spans: Vec<Option<Span>>,
}

impl Own {
    /// Those of members `m` and `other` for a sweep with the samples `qs`; `None` where they need all of the range.
    pub(super) fn of(
        path: &PathSweep,
        (m, other): (usize, usize),
        qs: &[f64],
        pose_at: &mut dyn FnMut(f64) -> Option<Pose>,
    ) -> Option<Own> {
        let (lo, hi) = (*qs.first()?, *qs.last()?);
        let end = lo + path.period(m, other)?;
        if end.is_nan() || end >= hi {
            return None;
        }
        let way = path.between(m, other, path.span(lo, end).as_ref())?.travel;
        let pieces = (way / MOTION_STEP_MM).ceil();
        let pieces = pieces.clamp(16.0, (MAX_SAMPLES - 1) as f64) as usize;
        let at = |i: usize| crate::range_sample::sample(lo, end, i, pieces);
        let qs: Vec<f64> = (0..=pieces).map(at).collect();
        let mut posed = |qs: &mut dyn Iterator<Item = f64>| -> Option<Vec<Pose>> {
            qs.map(&mut *pose_at).collect()
        };
        Some(Own {
            poses: posed(&mut qs.iter().copied())?,
            mids: posed(&mut qs.windows(2).map(|w| 0.5 * (w[0] + w[1])))?,
            spans: qs.windows(2).map(|w| path.span(w[0], w[1])).collect(),
            qs,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::BBox;
    use crate::mechanism::gears::tests::wheels;
    use crate::motion_check::rolling::tests::is_foretold;
    use std::f64::consts::TAU;

    /// 24 teeth on the plate (part 0) that stand still, a carrier (part 1, the drive) round them, a planet of 18 on it (part 2).
    const PLANET: &str = "struct Seat { d: Length }\nfn main() {\n    process fdm;\n    let z = datum_z();\n    \
        let sun = spur_gear(1mm, 24, 20deg, 4mm);\n    \
        let plate = fuse(sun, move(cylinder(5mm, 12mm, z), 0mm, 0mm, 0mm));\n    \
        let far = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);\n    let top = move(cylinder(5mm, 3mm, z), 0mm, 0mm, 6mm);\n    \
        let carrier = cut(fuse(move(box(35mm, 6mm, 3mm), -5mm, -3mm, 6mm), move(cylinder(5mm, 7mm, z), 21.1mm, 0mm, 0mm)), \
            move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm));\n    \
        let teeth = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);\n    \
        let planet = cut(teeth, move(cylinder(5.6mm, 20mm, z), 21.1mm, 0mm, -5mm));\n    \
        pivot(provide(plate.top, Seat { d: 5mm }, top), provide(carrier.bore, Seat { d: 5.6mm }, top), 0deg, 360deg);\n    \
        pivot(provide(carrier.pin, Seat { d: 5mm }, far), provide(planet.bore, Seat { d: 5.6mm }, far));\n    \
        gear_drive(sun, teeth);\n    emit assembly(plate, carrier, planet);\n}\n";

    /// Two members and the turns of the drive after which they stand as before.
    type Turns = (usize, usize, f64);

    // Value: protects=two parts are looked at until they stand to each other as before, no shorter, and are taken to turn past
    // each other as they do; fails_when=a pivot between them is left out, one that both hang on is counted, one is taken for
    // its opposite, or the numbers are taken for something else than turns; why_new=new; seam=PathSweep::period,
    // PathSweep::rolling
    #[test]
    fn two_parts_stand_as_before_after_their_period_and_not_sooner() {
        // 30 teeth turn 20 by 3/2 and those turn 45 by 2/3 of the first; the planet makes 24/18 turns on its carrier for one
        // of this one. Turns of the drive (pivot 0) after which both of a pair have made whole ones:
        let of = [
            ("a", 30, 0.0, 0.0, ", 0deg, 360deg"),
            ("b", 20, 9.0, 25.1, ""),
            ("c", 45, 4.0, 57.7, ""),
        ];
        let train = wheels(&of, "    gear_drive(a, b);\n    gear_drive(b, c);");
        // The same with the pin on the part that is carried, so with that one named first.
        let backwards = PLANET.replace(
            "provide(carrier.pin, Seat { d: 5mm }, far), provide(planet.bore, Seat { d: 5.6mm }, far)",
            "provide(planet.pin, Seat { d: 5mm }, far), provide(carrier.hole, Seat { d: 5.6mm }, far)",
        );
        assert_ne!(backwards, PLANET);
        let cases: [(&str, &[Turns]); 3] = [
            (
                &train,
                &[
                    (0, 1, 1.0),
                    (0, 2, 2.0 / 3.0),
                    (0, 3, 1.5),
                    (1, 2, 2.0),
                    (1, 3, 3.0),
                    (2, 3, 6.0),
                ],
            ),
            (PLANET, &[(0, 1, 1.0), (1, 2, 0.75), (0, 2, 3.0)]),
            (&backwards, &[(0, 1, 1.0), (1, 2, 0.75), (0, 2, 3.0)]),
        ];
        for (source, pairs) in cases {
            let design = crate::motion_check::tests::design_of(source);
            let graph = crate::assembly::build_graph(&design);
            let posed = |u: f64| {
                let sol = crate::mechanism::solve_pose(&design, &graph, &[(0, 0, u)]);
                assert!(sol.converged);
                let solved = crate::assembly::walk_with(&design, &graph, &sol.coords).0;
                (solved.placements, sol.coords)
            };
            let (base, coords) = posed(0.0);
            let cube = BBox {
                min: [-9.0; 3],
                max: [9.0; 3],
            };
            let boxes = vec![Some(cube); base.len()];
            let at = (&base[..], &boxes[..]);
            let path =
                PathSweep::of_mechanism(&design, &graph, at, &coords, (0, &[0]), &|_| false, false);
            for &(m, other, turns) in pairs {
                let period = path.period(m, other).expect("a period");
                assert!(
                    (period - turns * TAU).abs() < 1e-9,
                    "{m}, {other}: {period}"
                );
                assert_eq!(path.period(other, m), Some(period));
                let past =
                    |u: f64| super::super::relative(&base, &posed(u).0, m, other).expect("placed");
                let from = past(0.3);
                let off = |k: u32| {
                    super::super::corner_travel(
                        &cube,
                        &from,
                        &past(0.3 + period * f64::from(k) / 12.0),
                    )
                };
                assert!(off(12) < 1e-6, "{m}, {other}: {}", off(12));
                assert!((1..12).all(|k| off(k) > 0.1), "{m}, {other}: sooner");
                is_foretold(&path, &base, &|u| posed(u).0, (m, other));
            }
        }
    }
}
