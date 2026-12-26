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

/// TIMING, to be replaced: rings of 200 points, turned.
#[test]
#[ignore]
fn how_long_a_ring_of_200_points_takes() {
    for (count, turn, wave) in [
        (2, 0.3, 0.0),
        (2, 0.3, 0.2),
        (3, 0.3, 0.2),
        (6, 0.2, 0.2),
        (3, 1.2, 0.2),
    ] {
        let mut c = empty_ctx();
        let sections: Vec<usize> = (0..count)
            .map(|k| {
                let corners: Vec<[f64; 2]> = (0..200)
                    .map(|i| {
                        let a = i as f64 * std::f64::consts::TAU / 200.0;
                        let r = 20.0 * (1.0 + wave * (9.0 * a).cos());
                        let a = a + turn * k as f64;
                        [r * a.cos(), r * a.sin()]
                    })
                    .collect();
                polygon(&mut c, &corners)
            })
            .collect();
        let start = std::time::Instant::now();
        let told = loft(&mut c, &sections);
        println!(
            "LOFT {count} {turn} {wave}: {told:?} {:?} in all",
            start.elapsed()
        );
    }
}
