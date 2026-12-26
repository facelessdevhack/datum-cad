//! Lofts whose walls cross are refused, and sound ones are proved to be so.

use crate::context::{empty_ctx, OcctCtx, UniquePtr};

/// A loft through `sections` that stand 20 mm apart.
fn loft(c: &mut UniquePtr<OcctCtx>, sections: &[usize]) -> Result<f64, String> {
    let raised = sections.iter().enumerate().map(|(k, h)| {
        c.pin_mut()
            .translate(*h, 0.0, 0.0, 20.0 * k as f64)
            .unwrap()
    });
    let raised: Vec<usize> = raised.collect();
    let solid = c
        .pin_mut()
        .loft(&raised, false)
        .map_err(|e| e.what().to_string())?;
    Ok(c.volume(solid).unwrap())
}

fn polygon(c: &mut UniquePtr<OcctCtx>, corners: &[[f64; 2]]) -> usize {
    c.pin_mut().profile(&corners.concat()).unwrap()
}

/// The two designs of issue #284: a trapezoid and an L, each with its half turn.
#[test]
fn a_loft_whose_walls_cross_is_refused() {
    let trapezoid = [[-20.0, -5.0], [20.0, -5.0], [5.0, 5.0], [-5.0, 5.0]];
    let l = [
        [0.0, 0.0],
        [30.0, 0.0],
        [30.0, 10.0],
        [10.0, 10.0],
        [10.0, 30.0],
        [0.0, 30.0],
    ];
    for (corners, what) in [
        (&trapezoid[..], "turn inside out"),
        (&l[..], "run through each other"),
    ] {
        let mut c = empty_ctx();
        let half_turn: Vec<[f64; 2]> = corners.iter().map(|p| p.map(|x| -x)).collect();
        let sections = [polygon(&mut c, corners), polygon(&mut c, &half_turn)];
        let told = loft(&mut c, &sections).unwrap_err();
        assert!(
            told.contains(what) && told.contains("between sections 1 and 2"),
            "{told}"
        );
    }
}

/// Sound lofts of every kind of wall: planes, cones, splines, and straight ones between a circle and a square.
#[test]
fn a_sound_loft_is_built() {
    let mut c = empty_ctx();
    let square = polygon(
        &mut c,
        &[[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]],
    );
    let small = polygon(
        &mut c,
        &[[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]],
    );
    let [round, wide] = [4.0, 8.0].map(|r| c.pin_mut().profile_ellipse(r, r).unwrap());
    let long = c.pin_mut().profile_ellipse(12.0, 5.0).unwrap();
    let spline = c
        .pin_mut()
        .profile_spline(&[9.0, 0.0, 3.0, 4.0, -8.0, 5.0, -4.0, -6.0])
        .unwrap();
    for sections in [
        vec![square, small],
        vec![round, wide],
        vec![square, round],
        vec![round, long],
        vec![spline, round],
        vec![square, small, square],
        vec![round, wide, long],
        vec![square, round, small, wide],
        vec![spline, long, spline],
    ] {
        let volume = loft(&mut c, &sections).unwrap_or_else(|why| panic!("{sections:?}: {why}"));
        println!("{sections:?} {volume:.3}");
    }
}

/// A gear is made of 64 layers at most. One that turns by half a turn in each has no body between them.
#[test]
fn a_gear_that_turns_by_half_a_turn_in_each_layer_is_refused() {
    let square = [-10.0, -10.0, 10.0, -10.0, 10.0, 10.0, -10.0, 10.0];
    let gear = |twist: f64| {
        empty_ctx()
            .pin_mut()
            .gear_prism(&square, 10.0, twist)
            .is_ok()
    };
    assert!(!gear(64.0 * std::f64::consts::PI) && gear(0.5));
}
