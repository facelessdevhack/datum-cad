//! The closed formulas behind the joint proofs, against the same geometry sampled or integrated.

use datum_core::joint::{
    ball_pose, flatted_width, joint_sites, prove_analytic, receiver_clear_height, retention_margin,
    ring_segment, size_tolerance, snap_numbers_with, AnalyticProof, JointKind, JointRange,
    JointSpec, JointStyle,
};
use std::f64::consts::{FRAC_PI_2, TAU};

fn joint(builder: &str, [receiver, mover]: [&str; 2]) -> (JointSpec, AnalyticProof) {
    let source = format!(
        "fn main() {{
            process fdm;
            let j = {builder};
            let r = move(j.{receiver}, 0mm, 0mm, j.receiver_bottom);
            let a = fuse(move(box(90mm, 90mm, 4mm), -45mm, -45mm, -4mm), r);
            let m = move(j.{mover}, 0mm, 0mm, j.receiver_bottom);
            let b = fuse(move(box(90mm, 90mm, 4mm), -45mm, -45mm, j.receiver_bottom + j.mover_top), m);
            joint(r, m);
            a.material = pla;
            emit assembly(a, b);
        }}"
    );
    let compiled = datum_core::pipeline::compile(&source);
    let design = compiled
        .design
        .unwrap_or_else(|| panic!("{builder}: {:?}", compiled.diagnostics));
    let graph = datum_core::assembly::build_graph(&design);
    let proof = prove_analytic(&design.joints[0], &joint_sites(&design, &graph)[0]);
    (design.joints[0].clone(), proof)
}

fn ball(args: &str) -> (JointSpec, AnalyticProof) {
    joint(&format!("ball_joint({args})"), ["socket", "ball"])
}

/// `0..=1` in `n` steps.
fn steps(n: usize) -> impl Iterator<Item = f64> + Clone {
    (0..=n).map(move |k| k as f64 / n as f64)
}

#[test]
fn a_finger_bends_like_the_sum_of_the_pieces_of_its_section() {
    for (ri, ro, th) in [(5.0, 6.0, 0.3), (5.0, 9.0, 0.7), (2.0, 6.0, 1.5)] {
        let n = 400;
        let mut pieces = Vec::new();
        for i in 0..n {
            let r = ri + (ro - ri) * (i as f64 + 0.5) / n as f64;
            for k in 0..n {
                let at = th * (2.0 * (k as f64 + 0.5) / n as f64 - 1.0);
                pieces.push((r * at.cos(), r));
            }
        }
        let share: f64 = pieces.iter().map(|p| p.1).sum();
        let area = th * (ro * ro - ri * ri);
        let middle = pieces.iter().map(|(x, a)| x * a / share).sum::<f64>();
        let moment = area
            * pieces
                .iter()
                .map(|(x, a)| (x - middle).powi(2) * a / share)
                .sum::<f64>();
        let farthest = (ro - middle).max(middle - ri * th.cos());
        let (i, c) = ring_segment(ri, ro, th);
        assert!(
            (i / moment - 1.0).abs() < 1e-4 && (c / farthest - 1.0).abs() < 1e-4,
            "a section {ri}..{ro}, ±{th} rad: ({i}, {c}), summed up ({moment}, {farthest}): every strain and \
             force of a snap finger is wrong by that"
        );
    }
}

#[test]
fn the_width_of_a_flatted_ball_is_that_of_its_points() {
    let (d, w) = (10.0, 7.0);
    let r: f64 = d / 2.0;
    for turned in steps(18).map(|t| t * FRAC_PI_2) {
        let normal = [turned.cos(), turned.sin(), 0.0];
        let across = [-turned.sin(), turned.cos(), 0.0];
        let mut half = 0.0_f64;
        for h in steps(100).map(|t| w * (t - 0.5)) {
            let round = (r * r - h * h).sqrt();
            for a in steps(360).map(|t| t * TAU) {
                half = half.max(h * normal[0] + round * a.cos() * across[0]);
            }
        }
        let told = flatted_width(d, w, normal, [1.0, 0.0, 0.0]);
        assert!(
            (told - 2.0 * half).abs() < 2e-3,
            "flats turned by {turned} rad: {told} mm, its points {} mm: a keyed joint is said to hold with a \
             width it does not have",
            2.0 * half
        );
    }
}

#[test]
fn above_the_clear_height_nothing_meets_the_receiver() {
    let turned = |a: f64| [0.0, -a.sin(), a.cos()];
    let cases = [
        ball("10mm, 20deg, 30deg, keyed"),
        ball("10mm, 20deg, 360deg, snap, pla"),
        ball("12mm, 15deg, 45deg, snap_locked, pla"),
        joint(
            "hinge_joint(8mm, 12mm, -30deg, 60deg, keyed)",
            ["barrel", "pin"],
        ),
        joint(
            "hinge_joint(10mm, 12mm, -30deg, 100deg, snap, pla)",
            ["barrel", "pin"],
        ),
    ];
    for (spec, _) in cases {
        let (dm, label) = (spec.dims, spec.label());
        let r = dm.receiver_width / 2.0;
        let mut rims = vec![(1.0, dm.lip_top), (1.0, -dm.receiver_bottom)];
        if let Some(lock) = spec.lock() {
            rims.push((lock.dims.r_outer / r, lock.dims.z_collar[2]));
        }
        let (up, rim): (Vec<[f64; 3]>, Vec<[f64; 2]>) = match spec.range {
            JointRange::Ball { tilt, .. } => (
                steps(40)
                    .flat_map(|t| steps(72).map(move |k| (t * tilt, k * TAU)))
                    .map(|(phi, psi)| ball_pose(phi, psi, 0.0).map(|row| row[2]))
                    .collect(),
                steps(72)
                    .map(|k| [r * (k * TAU).cos(), r * (k * TAU).sin()])
                    .collect(),
            ),
            JointRange::Hinge { lo, hi } => (
                steps(720).map(|t| turned(lo + t * (hi - lo))).collect(),
                vec![[0.0, r], [0.0, -r]],
            ),
        };
        let highest = (up.iter())
            .flat_map(|n| rim.iter().map(move |p| (n, p)))
            .flat_map(|(n, p)| {
                (rims.iter()).map(move |(wide, z)| wide * (p[0] * n[0] + p[1] * n[1]) + z * n[2])
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let clear = receiver_clear_height(&spec);
        assert!(
            clear >= highest - 1e-9 && clear < highest + 0.1,
            "{label}: the receiver's rim comes up to {highest} mm, clear is said to be {clear} mm: what is \
             above it is never checked against the receiver"
        );
        assert!(
            spec.kind == JointKind::Hinge || dm.mover_top >= clear,
            "{label}: the mover's part starts at {} mm, below the clear height {clear} mm",
            dm.mover_top
        );
    }
}

#[test]
fn retention_is_looked_at_as_far_as_the_neck_can_tilt_in_any_direction() {
    for args in [
        "6mm, 0deg, 45deg, keyed",
        "6mm, 10deg, 30deg, keyed",
        "10mm, 0deg, 60deg, keyed",
        "10mm, 20deg, 30deg, keyed",
        "40mm, 0deg, 66deg, keyed",
        "40mm, 0deg, 69deg, keyed",
        "10mm, 20deg, 360deg, snap, pla",
    ] {
        let (spec, proof) = ball(args);
        let (dm, tol) = (spec.dims, size_tolerance(&spec.sizing));
        let (z, neck) = (dm.lip_top - tol / 2.0, (dm.neck_d - tol) / 2.0);
        let wide = (dm.opening + tol) / 2.0;
        let passes = |phi: f64, psi: f64| {
            let turn = ball_pose(phi, psi, 0.0);
            steps(120).all(|k| {
                let (s, c) = (k * TAU).sin_cos();
                let foot = turn.map(|row| neck * (row[0] * c + row[1] * s));
                let up = (z - foot[2]) / turn[2][2];
                let [x, y] = [0, 1].map(|i| foot[i] + up * turn[i][2]);
                match spec.style {
                    JointStyle::Keyed => x.abs() <= wide && y.abs() <= (dm.length + tol) / 2.0,
                    JointStyle::Snap { .. } => x.hypot(y) <= wide,
                }
            })
        };
        let stops: Vec<(f64, f64)> = steps(180)
            .map(|t| t * FRAC_PI_2)
            .map(|psi| {
                let (mut free, mut met) = (0.0, 1.55);
                for _ in 0..30 {
                    let mid = (free + met) / 2.0;
                    if passes(mid, psi) {
                        free = mid;
                    } else {
                        met = mid;
                    }
                }
                (free, psi)
            })
            .collect();
        let (farthest, toward) =
            (stops.iter().copied()).fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a });
        let reach = proof.reach.expect("a ball has a stop");
        assert!(
            (reach.stop - farthest).abs() < 5e-3,
            "ball_joint({args}): the neck tilts by {:.1}° toward {:.0}°, retention is looked at up to {:.1}°",
            farthest.to_degrees(),
            toward.to_degrees(),
            reach.stop.to_degrees()
        );
        let JointRange::Ball { twist, .. } = spec.range else {
            unreachable!()
        };
        if spec.style != JointStyle::Keyed {
            continue;
        }
        let least = (stops.iter())
            .flat_map(|&(stop, psi)| steps(60).map(move |t| (t * stop, psi)))
            .flat_map(|(phi, psi)| {
                steps(20).map(move |t| ball_pose(phi, psi, twist * (2.0 * t - 1.0)))
            })
            .map(|turn| turn.map(|row| row[1]))
            .map(|flats| flatted_width(dm.d - tol, dm.flats - tol, flats, [1.0, 0.0, 0.0]))
            .fold(f64::INFINITY, f64::min);
        let held = least >= dm.opening + tol + retention_margin(&spec.sizing) - 1e-6;
        let told = reach.escape.as_deref();
        assert!(
            if held { told.is_none() } else { told.is_some_and(|e| e.starts_with("comes apart when")) },
            "ball_joint({args}): the slot is {:.3} mm wide, the ball at least {least:.3} mm in the sampled poses that \
             its neck can reach; datum says: {told:?}",
            dm.opening + tol
        );
    }
}

#[test]
fn a_stiffer_filament_scales_the_force_and_not_the_strain() {
    let (spec, _) = ball("10mm, 20deg, 360deg, snap, pla");
    let [soft, stiff] =
        [1000.0, 3000.0].map(|e| snap_numbers_with(&spec.dims, spec.kind, 0.2, 0.2, e));
    assert!(
        (stiff.insertion / soft.insertion - 3.0).abs() < 1e-9
            && (stiff.pullout / soft.pullout - 3.0).abs() < 1e-9
            && (stiff.strain / soft.strain - 1.0).abs() < 1e-9,
        "{soft:?} at 1000 MPa, {stiff:?} at 3000 MPa: `size_fingers` scales the one by the modulus and leaves \
         the other"
    );
}
