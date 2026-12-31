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

/// A gear has a layer for every 0.12 rad that it turns, and is never drawn with fewer: 5120 layers are the most.
///
/// By hand: half way up a layer that turns by `a` every point of the outline is `cos(a / 2)` times as far out, and Simpson's
/// rule is exact for the volume.
#[test]
fn a_gear_has_all_the_layers_that_its_turn_needs_or_is_refused() {
    let square = [-10.0, -10.0, 10.0, -10.0, 10.0, 10.0, -10.0, 10.0];
    let mut c = empty_ctx();
    let mut gear = |twist: f64| {
        let mut c = c.pin_mut();
        let made = c.gear_prism(&square, 10.0, twist)?;
        c.volume(made)
    };
    for (twist, layers) in [(0.5, 5.0), (64.0 * std::f64::consts::PI, 1676.0)] {
        let middle = 400.0 * f64::cos(0.5 * twist / layers).powi(2);
        let right = 10.0 / 6.0 * (2.0 * 400.0 + 4.0 * middle);
        let got = gear(twist).unwrap();
        assert!(
            (got - right).abs() < 1e-6 * right,
            "{twist}: {got}, right is {right}"
        );
    }
    assert!(gear(5121.0 * 0.12).is_err());
}
