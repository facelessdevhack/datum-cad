use super::*;
use crate::gear::AnyGear;
use crate::gear_drive::Gear;
use crate::ir::ShapeId;
use crate::span::Span;

fn drive(teeth: [u32; 2], angles: [f64; 2], module: f64, width: f64) -> GearDrive {
    let gears = [0, 1].map(|i| {
        let bevel = BevelGear {
            teeth: teeth[i],
            cone_angle: angles[i].to_radians(),
            pressure_angle: 20f64.to_radians(),
            module,
            width,
            backlash: [0.08, 0.12][i] * module,
        };
        Gear::new(ShapeId(i), ShapeId(i), AnyGear::Bevel(bevel))
    });
    GearDrive {
        gears,
        span: Span::new(0, 0),
    }
}

fn frames(shafts: f64, phase: f64) -> [Transform; 2] {
    let turn = Transform::rotation(0.0, 0.0, 1.0, phase.to_radians()).expect("turn");
    let tilt = Transform::rotation(0.0, 1.0, 0.0, shafts.to_radians()).expect("shaft");
    [Transform::IDENTITY, tilt.compose(&turn)]
}

// Value: protects=the calculated gaps against the kernel readings and the contact path for both flanks;
// fails_when=backlash is applied at the small end or the flank runs off its mate; why_new=bevel drive; seam=geometry
#[test]
fn play_matches_the_kernel_at_the_toe() {
    // Measured in datum-occt/tests/gear_shapes.rs. The common pitch generator has length R = m z / (2 sin δ).
    for (a, b, shafts, cone, module, width, gap) in [
        (18, 18, 90.0, 45.0, 1.0, 4.0, 0.0644),
        (14, 28, 90.0, 26.565051177, 2.0, 8.0, 0.1399),
        (17, 23, 60.0, 25.050389317, 1.0, 5.0, 0.0706),
        (17, 30, 100.0, 31.756024405, 1.0, 5.0, 0.0649),
    ] {
        let drive = drive([a, b], [cone, shafts - cone], module, width);
        let pair = drive.bevel_pair().expect("two bevel gears");
        let frames = frames(
            shafts,
            if b % 2 == 0 {
                180.0 / f64::from(b)
            } else {
                0.0
            },
        );
        let [toe, heel] = pair.play_at_ends(&frames);
        assert!(
            (0.5 * toe * 20f64.to_radians().cos() - gap).abs() < 0.0002,
            "{a}:{b} toe {toe}"
        );
        assert!((heel - 0.2 * module).abs() < 1e-8);
        let flanks = drive.gears.each_ref().map(Flanks::drawn);
        let hold = pair.hold(&frames, [&flanks[0], &flanks[1]], None);
        assert!(matches!(hold, Ok(Hold::Whole { .. })), "{a}:{b} {hold:?}");
    }
}

// Value: protects=both axial places affect play and the actual common width; fails_when=one shaft is ignored;
// why_new=bevel drive; seam=geometry
#[test]
fn axial_setting() {
    let drive = drive([18, 18], [45.0; 2], 1.0, 1.0);
    let pair = drive.bevel_pair().expect("two bevel gears");
    for i in [0, 1] {
        let mut frames = frames(90.0, 10.0);
        // Outward by 0.0005 adds 2 h sin 45 tan 20 and loses backlash * h cos 45 / (9 sqrt 2).
        let h = 0.0005;
        frames[i].trans = scale(frames[i].z_axis(), h);
        let want = 0.2 + 2.0_f64.sqrt() * h * 20f64.to_radians().tan() - [0.08, 0.12][i] * h / 18.0;
        assert!((pair.play_at_ends(&frames)[1] - want).abs() < 1e-10);
        assert_eq!(pair.misfit(&frames), None, "half a micron of end float");
    }
}

// Value: protects=only proven tooth contact limits a pivot's turn; fails_when=a sector with a gap or
// a pair free to separate on its pins limits the angle; why_new=bevel drive; seam=retention
#[test]
fn retained_only_in_proven_contact() {
    let drive = drive([18; 2], [45.0; 2], 1.0, 4.0);
    let pair = drive.bevel_pair().expect("two bevel gears");
    let frames = frames(90.0, 10.0);
    let [mut a, b] = drive.gears.each_ref().map(Flanks::drawn);
    let fixed = (0.0, [[0.0; 2]; 2]);
    assert!(pair.off_held(&frames, [&a, &b], None, fixed).is_some());
    let free = (0.0, [[0.0, 5.0], [0.0; 2]]);
    assert_eq!(pair.off_held(&frames, [&a, &b], None, free), None);
    a.kinds.push(Vec::new());
    a.of[0] = [1, 1];
    assert_eq!(pair.off_held(&frames, [&a, &b], None, fixed), None);
}

// Value: protects=the faces have to reach the same sphere; fails_when=two tooth-end planes
// count as the same radius; why_new=very narrow unequal gears; seam=finished flanks
#[test]
fn faces_have_to_share_a_sphere() {
    // At one end of the contact arc the planes give distances 15.676..15.681
    // and 15.683..15.688 mm (plane height divided by cos of incidence).
    let drive = drive([14, 28], [26.565051177, 63.434948823], 1.0, 0.005);
    let pair = drive.bevel_pair().expect("two bevel gears");
    let [a, b] = drive.gears.each_ref().map(Flanks::drawn);
    let held = pair.hold(&frames(90.0, 180.0 / 28.0), [&a, &b], None);
    assert!(!matches!(held, Ok(Hold::Whole { .. })), "{held:?}");
}

// Value: protects=a bevel pair whose teeth let go of each other is refused though a spur pair may lag there;
// fails_when=the bridged lag of spur gears counts as contact for cones; why_new=lag came after bevel gears;
// seam=finished flanks
#[test]
fn bevel_teeth_do_not_lag_over_a_gap() {
    let drive = drive([18; 2], [45.0; 2], 1.0, 4.0);
    let pair = drive.bevel_pair().expect("two bevel gears");
    let frames = frames(90.0, 10.0);
    let drawn = drive.gears.each_ref().map(Flanks::drawn);
    // Tips turned down by `cut` mm at both gears, until the pair is not whole any more.
    let turned = |cut: f64| {
        let mut flanks = drawn.clone();
        for of in &mut flanks {
            for kind in &mut of.kinds {
                let tip = kind.iter().map(|s| s.r[1]).fold(0.0, f64::max) - cut;
                kind.retain_mut(|s| {
                    s.r[1] = s.r[1].min(tip);
                    s.r[0] < s.r[1]
                });
            }
        }
        pair.hold(&frames, [&flanks[0], &flanks[1]], None)
    };
    let (mut whole, mut not) = (0.0, 1.0);
    for _ in 0..30 {
        let mid = 0.5 * (whole + not);
        match turned(mid) {
            Ok(Hold::Whole { lag, .. }) => {
                assert_eq!(lag, 0.0, "cut {mid}");
                whole = mid;
            }
            _ => not = mid,
        }
    }
    // Just past the last whole one: the teeth are blocked for their ratio, not said to be a little uneven.
    let past = turned(not + 1e-4);
    assert!(
        matches!(&past, Ok(Hold::Blocked(why)) if why.contains("at least 1 is needed")),
        "{not} {past:?}"
    );
}
