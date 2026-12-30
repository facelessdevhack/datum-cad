//! A rigid body slid straight along an axis past another that stands still, certified BETWEEN the
//! samples as a motion sweep is ([`super::check_pairs`]): a thin flange that crosses a thin cap
//! within one step is found, and a pair is clear only where it is shown to be.

use super::{check_pairs, Bodies, PairMotion, PathSweep, Shown, MAX_SAMPLES, MOTION_STEP_MM};
use crate::assembly::Transform;
use crate::geom::{BBox, GeometryBackend, Handle};

/// How many samples may be added for one pair: a slide is one of many questions about what holds a part, and one that
/// grazes a wall all along the way would take minutes.
const SAMPLES: usize = 500;

/// Every pair of a part of `moving` and one of `still`, with `moving` slid from `s0` to `s1` mm
/// along the unit `d` from where it is built. A pair whose boxes stay apart is not listed. A
/// pair's `at` is how far the body has slid.
pub(crate) fn slide_pairs(
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    (moving, still): (&[usize], &[usize]),
    d: [f64; 3],
    (s0, s1): (f64, f64),
    names: &[String],
) -> Vec<PairMotion> {
    let n = handles.len();
    let mut moves = vec![false; n];
    for &m in moving {
        moves[m] = true;
    }
    let home = vec![Some(Transform::IDENTITY); n];
    let at = |s: f64| -> Vec<Option<Transform>> {
        let slid = Transform::translation(d[0] * s, d[1] * s, d[2] * s);
        moves
            .iter()
            .map(|&m| Some(if m { slid } else { Transform::IDENTITY }))
            .collect()
    };
    // (Not finite: one step, and no pair of it is certified.)
    let steps = ((s1 - s0) / MOTION_STEP_MM).ceil().max(1.0) as usize;
    let steps = steps.min(MAX_SAMPLES - 1);
    let qs: Vec<f64> = (0..=steps)
        .map(|k| crate::range_sample::sample(s0, s1, k, steps))
        .collect();
    let poses: Vec<Vec<Option<Transform>>> = qs.iter().map(|&s| at(s)).collect();
    check_pairs(
        backend,
        handles,
        bboxes,
        bboxes,
        &home,
        &poses.iter().collect::<Vec<_>>(),
        &qs,
        names,
        &Bodies {
            samples: SAMPLES,
            ..Bodies::of_members(n)
        },
        &[],
        &mut |s| Some(at(s)),
        &PathSweep::default(),
        // (How far it has slid, in mm.)
        Shown::default(),
        &|a, b| {
            let (a, b) = if moves[a] { (a, b) } else { (b, a) };
            moves[a] && still.contains(&b)
        },
        // (No gaps are told of a slide.)
        None,
    )
}
