//! How far two bodies are apart: exactly 0 where they touch or cross, and the gap where there is one, however small.
#![cfg(feature = "kernel")]

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// A box, a rod, a plate, a cone, a ball and a ring, all around the origin.
fn bodies(c: &mut UniquePtr<OcctCtx>) -> Vec<(&'static str, usize)> {
    let mut c = c.pin_mut();
    vec![
        ("box", c.as_mut().box3(20.0, 14.0, 9.0).unwrap()),
        ("plate", c.as_mut().box3(5.0, 40.0, 3.0).unwrap()),
        ("rod", c.as_mut().cylinder(8.0, 30.0).unwrap()),
        ("cone", c.as_mut().cone(10.0, 4.0, 20.0).unwrap()),
        ("ball", c.as_mut().sphere(12.0).unwrap()),
        (
            "ring",
            c.as_mut()
                .revolve(12.0, 5.0, std::f64::consts::TAU)
                .unwrap(),
        ),
    ]
}

/// `h` turned by `angle` about a slanted axis and moved to `at`.
fn placed(c: &mut UniquePtr<OcctCtx>, h: usize, angle: f64, [x, y, z]: [f64; 3]) -> usize {
    let turned = c.pin_mut().rotate(h, 0.48, -0.6, 0.64, angle).unwrap();
    c.pin_mut().translate(turned, x, y, z).unwrap()
}

/// From the origin to three metres off, where the last digit of a coordinate is 4.5e-13 mm.
const PLACES: [[f64; 3]; 3] = [[0.0; 3], [110.0, -130.0, 300.0], [1100.0, -1300.0, 3000.0]];

#[test]
fn bodies_that_cross_are_exactly_nothing_apart() {
    let mut c = ctx();
    let bodies = bodies(&mut c);
    let mut crossing = 0;
    for (i, &(one, a)) in bodies.iter().enumerate() {
        for &(other, b) in &bodies[i + 1..] {
            for (k, [x, y, z]) in (0..12).zip(PLACES.into_iter().cycle()) {
                let turn = 0.37 + 0.61 * f64::from(k);
                let a = placed(&mut c, a, 17.3 * turn, [x, y, z]);
                let b = placed(&mut c, b, 31.7 * turn, [x + 1.1, y + 0.7, z - 0.9]);
                if c.common_volume(a, b).unwrap() < 1e-3 {
                    continue;
                }
                crossing += 1;
                let apart = c.pin_mut().separation(a, b).unwrap();
                assert_eq!(apart, 0.0, "{one} and {other}, turn {k}");
                assert_eq!(
                    c.pin_mut().distance(a, b).unwrap(),
                    0.0,
                    "{one} and {other}, turn {k}"
                );
            }
        }
    }
    assert!(crossing > 150, "{crossing} pairs cross");
}

#[test]
fn the_smallest_gap_is_told() {
    const GAP: f64 = 1e-9;
    let mut c = ctx();
    let floor = c.pin_mut().box3(20.0, 14.0, 9.0).unwrap();
    let block = c.pin_mut().box3(5.0, 6.0, 3.0).unwrap();
    let ball = c.pin_mut().sphere(12.0).unwrap();
    // (A ball stands around the origin.)
    for (what, body, lift) in [("block", block, 9.0), ("ball", ball, 15.0)] {
        for (k, at) in (0..6).zip(PLACES.into_iter().cycle()) {
            let turn = 0.37 + 0.61 * f64::from(k);
            let low = placed(&mut c, floor, turn, at);
            for gap in [0.0, GAP] {
                let above = c.pin_mut().translate(body, 7.0, 5.0, lift + gap).unwrap();
                let above = placed(&mut c, above, turn, at);
                let apart = c.pin_mut().separation(low, above).unwrap();
                // (Bodies that touch are nothing apart; of a gap the last digits are lost.)
                let off = if gap == 0.0 { 0.0 } else { 1e-11 };
                assert!(
                    (apart - gap).abs() <= off,
                    "{what}, turn {k}, gap {gap}: {apart}"
                );
            }
        }
    }
}
