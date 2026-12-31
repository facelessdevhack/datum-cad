use super::*;
use crate::ir::{PathId, ShapeId};
use crate::path_frame::Rail;
use crate::path_rail::{LocusCache, RailFrames};
use std::sync::Arc;

/// A rack of module 1 with teeth all along `rail`, its teeth towards the path's `dir`, and a pinion of `teeth` teeth `off` mm
/// farther from the pitch line than the pitch circles.
fn ratio_on(rail: Rail, dir: f64, teeth: u32, off: f64) -> Held {
    let length = rail.length();
    let locus = rail.rolling([0.0; 3], 0.0, length).unwrap();
    let first = 2.0;
    let count = ((length - 4.0) / PI).floor();
    let drive = RackDrive {
        rack_on: ShapeId(0),
        gear_on: ShapeId(1),
        path: PathId(0),
        frames: RailFrames(Arc::new(rail)),
        rack: ShapeId(0),
        gear: ShapeId(1),
        module: 1.0,
        pressure_angle: 20f64.to_radians(),
        rack_width: 4.0,
        pitch_point: (0.0, 0.0),
        pitch_z: 0.0,
        dir: (dir, 0.0),
        rack_s0: first,
        rack_s1: first + count * PI,
        rack_backlash: 0.0,
        teeth,
        gear_width: 4.0,
        gear_backlash: 0.0,
        locus: LocusCache(Arc::new(locus)),
        span: crate::span::Span::new(0, 0),
    };
    let laid = Laid::of(&drive).unwrap();
    // Its axis along the path's +Y, a gap towards the rack at the middle of a tooth.
    let home = laid.stations[laid.stations.len() / 2];
    let away = [dir, 0.0, 0.0];
    let axis = [0.0, 1.0, 0.0];
    let turn = PI - PI / f64::from(teeth);
    let (sin, cos) = turn.sin_cos();
    let across = cross(axis, away);
    let x = add(scale(away, cos), scale(across, sin));
    let y = cross(axis, x);
    let local = Transform {
        rot: std::array::from_fn(|k| [x[k], y[k], axis[k]]),
        trans: [dir * (0.5 * f64::from(teeth) + off), -2.0, 0.0],
    };
    let sits = DriveGeometry {
        sign: 1.0,
        offset: off,
        along: 0.0,
        axis_tilt: 0.0,
        pivot_tilt: 0.0,
        pivot_off: 0.0,
        face_overlap: 4.0,
        phase: 0.0,
        backlash: 2.0 * off * 20f64.to_radians().tan(),
        s: home,
    };
    let gear = Gear {
        shape: ShapeId(1),
        operand: ShapeId(1),
        form: drive.pinion(),
    };
    let (pinion, rack) = (Flanks::drawn(&gear), laid.whole());
    let mesh = Mesh {
        drive: &drive,
        laid: &laid,
        gear,
        local,
        home,
        sits,
    };
    mesh.held([home - 2.0 * PI, home + 2.0 * PI], &pinion, &rack)
}

// Value: protects=how long a pair of teeth touches on a bend; fails_when=the rack is taken for a straight one, hollow and
// round bends are mixed up, or the involute touches in a wrong place; why_new=the rack of a bent path; seam=Mesh::held
#[test]
fn teeth_round_a_bend_touch_as_long_as_the_outlines_do() {
    // From `bent.py`: the involute as points, turned until one meets the flat flank, no formula in common. (It leaves out up
    // to 0.02 at the base circle.) A straight rack by hand: 1.264.
    let all = [
        (1e5, 6e-4, 10, 0.15, 1.264, 1.264),
        (40.0, 1.2, 12, 0.3, 1.545, 1.195),
        (60.0, 1.2, 20, 0.2, 1.79, 1.415),
    ];
    for (radius, angle, teeth, off, hollow, round) in all {
        // (An arc bends to its frame's +X.)
        for (dir, want) in [(1.0, hollow), (-1.0, round)] {
            match ratio_on(Rail::arc(radius, angle).unwrap(), dir, teeth, off) {
                Held::Whole { ratio } => {
                    assert!(
                        (ratio - want).abs() < 0.03,
                        "{teeth} {dir}: {ratio}, not {want}"
                    )
                }
                held => panic!("{teeth} {dir}: {held:?}"),
            }
        }
    }
}
