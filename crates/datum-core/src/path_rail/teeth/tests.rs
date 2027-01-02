use super::*;
use crate::gear::AnyGear;
use crate::ir::{PathId, ShapeId};
use crate::path_frame::Rail;
use crate::path_rail::{LocusCache, RailFrames};
use std::sync::Arc;

/// A rack of module 1 with teeth all along `rail`, its teeth towards the path's `dir`, and a pinion of `teeth` teeth `off` mm
/// farther from the pitch line than the pitch circles.
fn ratio_on(rail: Rail, dir: f64, teeth: u32, off: f64) -> Held {
    held_on(rail, dir, teeth, off, f64::INFINITY, |_| {})
}

/// The same with the pinion's tips turned to the radius `tip` and the rack as `change` leaves it.
fn held_on(
    rail: Rail,
    dir: f64,
    teeth: u32,
    off: f64,
    tip: f64,
    change: impl Fn(&mut RackFlanks),
) -> Held {
    on_a_rack(rail, dir, teeth, off, |mesh| {
        let (mut pinion, mut rack) = (Flanks::drawn(&mesh.gear), mesh.laid.whole());
        let end = &mut pinion.kinds[0][0].r[1];
        *end = end.min(tip);
        change(&mut rack);
        let way = [mesh.home - 2.0 * PI, mesh.home + 2.0 * PI];
        mesh.held(way, (&pinion, [0.0; 2]), &rack, AS_DRAWN)
    })
}

/// Shows such a rack with its pinion, which stands on the middle one of its teeth, to `see`.
pub(crate) fn on_a_rack<T>(
    rail: Rail,
    dir: f64,
    teeth: u32,
    off: f64,
    see: impl FnOnce(Mesh) -> T,
) -> T {
    on_a_rack_beside(rail, 0.0, dir, (teeth, off), see)
}

/// The same with the pitch line of the rack `beside` mm along `+X` from the path.
fn on_a_rack_beside<T>(
    rail: Rail,
    beside: f64,
    dir: f64,
    (teeth, off): (u32, f64),
    see: impl FnOnce(Mesh) -> T,
) -> T {
    let length = rail.length();
    let locus = rail.rolling([beside, 0.0, 0.0], 0.0, length).unwrap();
    let first = 2.0;
    let whole = |mm: f64| (mm / PI + 1e-9).floor();
    let last = match rail.is_closed() {
        true => first + (whole(length) - 1.0) * PI,
        // (As long on the pitch line, which runs evenly beside an arc.)
        false => {
            first + whole((length - 4.0) * locus.length() / length) * PI * length / locus.length()
        }
    };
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
        pitch_point: (beside, 0.0),
        pitch_z: 0.0,
        dir: (dir, 0.0),
        rack_s0: first,
        rack_s1: last,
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
        trans: [beside + dir * (0.5 * f64::from(teeth) + off), -2.0, 0.0],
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
    let gear = Gear::new(ShapeId(1), ShapeId(1), AnyGear::Round(drive.pinion()));
    see(Mesh {
        drive: &drive,
        laid,
        gear,
        local,
        home,
        sits,
    })
}

// Value: protects=how long a pair of teeth touches on a bend; fails_when=the rack is taken for a straight one, hollow and
// round bends are mixed up, or the involute touches in a wrong place; why_new=the rack of a bent path; seam=Mesh::held
#[test]
fn teeth_round_a_bend_touch_as_long_as_the_outlines_do() {
    // Sweep the centre (X,Y) around the bend and intersect the line of action
    // t = X sin α + (Y + π/4) cos α with both surviving flank intervals.
    // From `bent.py`: the involute as points, turned until one meets the flat flank, no formula in common. (It leaves out up
    // to 0.02 at the base circle.) With 10 teeth, (3.7315 − 0.5057) / 2.9521 = 1.093.
    let all = [
        (1e5, 6e-4, 10, 0.15, 1.093, 1.093),
        (40.0, 1.2, 12, 0.3, 1.5254, 1.0960),
        (60.0, 1.2, 20, 0.2, 1.79, 1.415),
    ];
    for (radius, angle, teeth, off, hollow, round) in all {
        // (An arc bends to its frame's +X.)
        for (dir, want) in [(1.0, hollow), (-1.0, round)] {
            match ratio_on(Rail::arc(radius, angle).unwrap(), dir, teeth, off) {
                Held::Whole { ratio, .. } => {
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

// Value: protects=the flanks of a rack on a bend are asked for up to the tips that it has; fails_when=they end where those of a
// straight rack do; why_new=on a hollow bend the upper end of a flank was not seen; seam=Laid
// By hand: the tips lie on a circle 1 mm inside the bend (outside of a round one), and the flank meets it at the height v with
// (R - v)^2 + x^2 = (R - 1)^2, x = pi / 4 + v tan 20 deg.
#[test]
fn the_flanks_of_a_rack_on_a_bend_go_up_to_its_tips() {
    for (radius, dir, want) in [
        (40.0, 1.0, 1.0171),
        (40.0, -1.0, 0.984),
        (20.0, 1.0, 1.0356),
        (20.0, -1.0, 0.9691),
    ] {
        let rail = Rail::arc(radius, 45.0 / radius).unwrap();
        on_a_rack(rail, dir, 10, 0.2, |mesh| {
            // Both walls of each gap, from the roots to 1.2 mm above the pitch line, less what is above `want`.
            let mut track = TriMesh {
                positions: Vec::new(),
                tris: Vec::new(),
            };
            for gap in (0..=mesh.laid.count()).map(|k| mesh.laid.gap(k)) {
                for side in [1.0, -1.0] {
                    let first = track.positions.len() as u32;
                    let at = |v: f64, z: f64| {
                        gap.apply([side * (PI / 4.0 + v * 20f64.to_radians().tan()), v, z])
                    };
                    let corners = [
                        at(-1.25, -2.0),
                        at(want, -2.0),
                        at(want, 2.0),
                        at(-1.25, 2.0),
                    ];
                    track.positions.extend(corners);
                    // (The material lies beside the gap.)
                    let tris = match side > 0.0 {
                        true => [[0, 2, 1], [0, 3, 2]],
                        false => [[0, 1, 2], [0, 2, 3]],
                    };
                    track
                        .tris
                        .extend(tris.map(|t: [u32; 3]| t.map(|i| first + i)));
                }
            }
            let read = mesh.laid.finished(&[&track], &Transform::IDENTITY);
            for flanks in [&read, &mesh.laid.whole()] {
                // (Those at the ends of the path lie half beyond it.)
                for flank in flanks[1..flanks.len() - 1].iter().flatten() {
                    let tip = flank.iter().map(|s| s.r[1]).fold(0.0, f64::max);
                    assert!(
                        (tip - want).abs() < 5e-4,
                        "{radius} {dir}: {tip}, not {want}"
                    );
                }
            }
        });
    }
}

/// A straight rack.
fn straight() -> Rail {
    Rail::arc(1e5, 6e-4).unwrap()
}

// Value: protects=low tips of a pinion pass on a rack where their edges push on with little lag, told as the outlines have it;
// fails_when=a pair of flanks is asked for at every moment, or the lag of an edge on a plane or of the rack's edge on the
// involute is wrong; why_new=a rack drive that works was refused; seam=Mesh::held
// Expected: `lag.py`, by trying: the pinion's outline as points against a gear of 2 million teeth, with the axis 0.004 mm
// farther, where it is most; the pinions of few teeth from `rack.py`, each point of the outline turned onto the rack and the
// rack's tip onto the outline, closed forms. The rack's tips come below the base circle there.
#[test]
fn on_a_rack_the_edges_of_the_tips_push_on() {
    // At 40,001 angles across one pitch, maximize y + x tan α over
    // the surviving involute clipped at the rack tip. Subtract the nominal
    // rack travel and take the largest lag over the pitch.
    let mut wrong = Vec::new();
    for (teeth, off, tip, lag) in [
        (29, 0.5, 14.9, Some(0.00089)),
        (29, 0.5, 14.7, Some(0.00418)),
        (10, 0.4, 5.4, Some(0.00263)),
        (10, 0.5, 5.3, Some(0.01534)),
        (10, 0.15, 5.3, Some(0.00353)),
        (10, 0.15, 5.2, Some(0.00410)),
        (10, 0.15, 5.1, Some(0.00413)),
        (10, 0.5, 5.2, None),
        (8, 0.15, 4.2, Some(0.01082)),
        (8, 0.15, 4.05, Some(0.01593)),
        (8, 0.15, 4.0, None),
        (9, 0.3, 4.65, Some(0.0137)),
        (10, 0.15, 5.0, Some(0.01147)),
        (10, 0.15, 4.95, Some(0.01684)),
        (12, 0.15, 6.0, Some(0.00664)),
        (12, 0.3, 6.0, Some(0.01731)),
        (14, 0.15, 7.0, Some(0.00439)),
        (14, 0.3, 7.0, Some(0.01275)),
        (17, 0.3, 8.5, Some(0.009)),
    ] {
        for dir in [1.0, -1.0] {
            let held = held_on(straight(), dir, teeth, off, tip, |_| {});
            let right = match (lag, &held) {
                (
                    Some(lag),
                    Held::Whole {
                        ratio, lag: got, ..
                    },
                ) => *ratio < 1.0 && (got - lag).abs() < 1.5e-4,
                (None, Held::Loose(_)) => true,
                _ => false,
            };
            if !right {
                wrong.push(format!("{teeth} {tip} {off}: {held:?}, not {lag:?}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

// Value: protects=a sliver of the rack's flanks that ends low is no tip that the pinion's comes end on; fails_when=the end of
// each piece of a flank counts as a tip; why_new=the tips of a rack on a bend are not level, and a drive that works was refused;
// seam=Mesh::held
#[test]
fn a_low_sliver_of_a_flank_is_no_tip() {
    let sliver = |rack: &mut RackFlanks| {
        for flank in rack.iter_mut().flatten() {
            let low = |z| Strip {
                r: [-1.25, 0.14],
                z,
            };
            let high = |z| Strip { r: [0.14, 1.0], z };
            *flank = vec![low(vec![[-2.0, 2.0]]), high(vec![[-1.9, 2.0]])];
        }
    };
    match held_on(straight(), 1.0, 29, 0.5, 14.9, sliver) {
        Held::Whole { lag, .. } => assert!((lag - 0.00089).abs() < 1.5e-4, "{lag}"),
        held => panic!("{held:?}"),
    }
}

// Value: protects=an edge pushes on up to the next tooth of the rack only; fails_when=only the lag is asked; why_new=60 teeth
// lag by 0.001 mm over a missing tooth of a rack, no more than low tips do; seam=Mesh::held
#[test]
fn a_tooth_that_a_rack_lacks_is_a_gap_however_little_the_pinion_lags() {
    let without = |z: Option<[f64; 2]>| {
        move |rack: &mut RackFlanks| {
            let middle = rack.len() / 2;
            for flank in &mut rack[middle] {
                match z {
                    Some(z) => flank[0].z = vec![z],
                    None => flank.clear(),
                }
            }
        }
    };
    for z in [None, Some([-0.1, 0.1])] {
        let got = held_on(straight(), 1.0, 60, 0.1, 31.0, without(z));
        assert!(matches!(got, Held::Loose(_)), "{z:?}: {got:?}");
    }
    let got = held_on(straight(), 1.0, 60, 0.1, 31.0, without(Some([-1.0, 1.0])));
    assert!(matches!(got, Held::Whole { lag: 0.0, .. }), "{got:?}");
}

// Value: protects=an edge pushes on up to a pair of teeth that touches there or later; fails_when=one that has let go before counts
// as the next one; why_new=only that the next pair touches at some place was kept; seam=Mesh::touches
#[test]
fn a_pair_of_teeth_that_has_let_go_takes_over_no_more() {
    on_a_rack(straight(), 1.0, 29, 0.5, |mesh| {
        let mut pinion = Flanks::drawn(&mesh.gear);
        pinion.kinds[0][0].r[1] = 14.9;
        let read = Read::of(&pinion, &mesh.laid.whole());
        let mut pushed = 0;
        for k in 0..64 {
            let s = mesh.home + PI * f64::from(k) / 64.0;
            let place = mesh.place(s, 0.0).unwrap();
            for side in [0, 1] {
                // All teeth touch between these two places.
                let touch = |from: f64, to: f64| {
                    let z = vec![[0.0, 4.0]];
                    let of = (0..mesh.laid.count() as i64).map(|k| {
                        let z = z.clone();
                        (k, Flanked { from, to, z })
                    });
                    let flanked = of.collect();
                    let edges = Edges {
                        lag: 0.02,
                        flanked: &flanked,
                    };
                    let touches = mesh.touches(&place, side, &read, Some(edges), |_, _, _| {});
                    touches.len()
                };
                let flat = mesh.touches(&place, side, &read, None, |_, _, _| {});
                let any = touch(s - 1.0, s + 1.0);
                assert_eq!(touch(s + 1e-6, s - 1e-6), flat.len());
                assert_eq!(
                    touch(s - 1.0, s - 1e-6) + touch(s + 1e-6, s + 1.0),
                    any + flat.len()
                );
                pushed += usize::from(any > flat.len());
            }
        }
        assert!(pushed > 16, "{pushed}");
    });
}

// Value: protects=how unevenly a bent rack turns its pinion is told; fails_when=the first pair that meets is not the one that
// turns it, or a straight rack is said to be uneven; why_new=nobody said it; seam=Mesh::held
// Expected: `bent_lag.py`, by trying: the outline of the pinion as points, turned until one meets a flat flank or the edge of a
// tooth of the rack, at 400 places of a tooth pitch.
#[test]
fn a_bent_rack_says_how_unevenly_it_turns_the_pinion() {
    for (radius, dir, teeth, off, tip, all) in [
        (1e5, 1.0, 29, 0.5, 15.5, 0.0),
        (40.0, 1.0, 12, 0.3, 7.0, 0.0161),
        (40.0, -1.0, 12, 0.3, 7.0, 0.04573),
        (100.0, 1.0, 29, 0.5, 15.5, 0.0075),
        (100.0, -1.0, 29, 0.5, 15.5, 0.022),
        (100.0, 1.0, 29, 0.5, 14.9, 0.0147),
        (100.0, -1.0, 29, 0.5, 14.9, 0.022),
    ] {
        let rail = Rail::arc(radius, 60.0 / radius).unwrap();
        match held_on(rail, dir, teeth, off, tip, |_| {}) {
            Held::Whole { lag, uneven, .. } => {
                // (An edge that touches a little before the flanks evens it out again: that is not taken off.)
                let got = lag + uneven;
                let near = all <= got && got < 2.4 * all + 0.0005;
                assert!(near, "{radius} {dir} {tip}: {uneven} + {lag}, not {all}");
            }
            held => panic!("{radius} {dir} {tip}: {held:?}"),
        }
    }
}

// Value: protects=a pinion that is out of its rack is not held by it, however short the way on a guide far outside of the rack is;
// fails_when=a stretch without contact is followed along the guide, on which the rack is shorter; why_new=rack at 30 mm, guide at
// 90 mm: half a pitch of the guide is a sixth of one of the rack; seam=Mesh::held
// By hand: nothing touches, so the stretch is the way and half a tooth pitch at both ends of it, on the pitch line.
#[test]
fn a_stretch_without_contact_is_followed_half_a_pitch_on_the_pitch_line() {
    for (radius, beside) in [(90.0, 60.0), (90.0, 0.0), (30.0, -60.0)] {
        let rail = Rail::arc(radius, 1.5).unwrap();
        on_a_rack_beside(rail, beside, 1.0, (12, 0.3), |mesh| {
            let rolls = (radius - beside) / radius;
            let way = [mesh.home - 0.1 / rolls, mesh.home + 0.1 / rolls];
            let ask = Ask {
                beyond: 0.5 * PI,
                ..AS_DRAWN
            };
            let out = Flanks::drawn(&mesh.gear).lasting([4.5, 4.5]);
            match mesh.held(way, (&out, [0.0; 2]), &mesh.laid.whole(), ask) {
                Held::Loose(loose) => {
                    let want = PI + 0.2;
                    assert!(
                        (loose.longest - want).abs() < 0.01,
                        "{radius} {beside}: {loose:?}"
                    );
                }
                held => panic!("{radius} {beside}: {held:?}"),
            }
        });
    }
}
