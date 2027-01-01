use super::*;
use crate::assembly::Transform;
use crate::gear_drive::flanks::Flanks;
use crate::geom::TriMesh;
use crate::path_frame::Rail;
use crate::path_rail::teeth::tests::on_a_rack;
use std::f64::consts::PI;

/// The walls over some lines, each from `z[0]` to `z[1]` of the frame that a corner of it is in.
fn walls(lines: &[Vec<(Transform, [f64; 2])>], z: [f64; 2]) -> TriMesh {
    let mut out = TriMesh {
        positions: Vec::new(),
        tris: Vec::new(),
    };
    for [p, q] in lines.iter().flat_map(|line| line.array_windows()) {
        let first = out.positions.len() as u32;
        let corners = [(p, z[0]), (q, z[0]), (q, z[1]), (p, z[1])];
        let corners = corners.map(|((at, p), z)| at.apply([p[0], p[1], z]));
        out.positions.extend(corners);
        out.tris
            .extend([[0, 1, 2], [0, 2, 3]].map(|t| t.map(|i| first + i)));
    }
    out
}

/// What the teeth of module 1 do over 2 pitches either way. A pinion of `teeth` teeth
/// `off` mm from the pitch line, a rack 4 mm wide with a ledge in each gap that stands out of both flanks by `ledge` mm up to
/// 0.5 mm below the pitch line.
fn rolled(rail: Rail, dir: f64, pinion: (u32, f64), ledge: f64) -> Result<Passing, &'static str> {
    rolled_past(rail, dir, pinion, [-2.0, 2.0], |_| [ledge, -0.5], None)
}

/// The same over the `way` in pitches from the middle tooth. `ledge`: how far the one in each gap, counted from the gap before that
/// tooth, stands out, and up to where. `high`: a tooth of the pinion, and how much higher than the others it is.
fn rolled_past(
    rail: Rail,
    dir: f64,
    (teeth, off): (u32, f64),
    way: [f64; 2],
    ledge: impl Fn(i64) -> [f64; 2],
    high: Option<(u32, f64)>,
) -> Result<Passing, &'static str> {
    seen(rail, dir, (teeth, off), (ledge, high), |rack| {
        let way = way.map(|k| rack.mesh.home + k * PI);
        Ok(passing(rack, way)?.0)
    })
}

/// Shows such a rack with its pinion to `see`.
fn seen<T>(
    rail: Rail,
    dir: f64,
    (teeth, off): (u32, f64),
    (ledge, high): (impl Fn(i64) -> [f64; 2], Option<(u32, f64)>),
    see: impl FnOnce(&Finished) -> T,
) -> T {
    on_a_rack(rail, dir, teeth, off, |mesh| {
        let lean = 20f64.to_radians().tan();
        let side = |v: f64| PI / 4.0 + v * lean;
        // Each tooth from the gap before it, over its tip, to the gap behind it.
        let tooth = |k: usize| {
            let middle = mesh.laid.count() / 2;
            let half = |gap: usize, on: f64| {
                let [ledge, top] = ledge(gap as i64 - middle as i64);
                let gap = mesh.laid.gap(gap);
                let mut line = vec![[on * (side(-1.25) - ledge), -1.25]];
                if ledge > 0.0 {
                    line.push([on * (side(top) - ledge), top]);
                    line.push([on * side(top), top]);
                }
                line.push([on * side(1.0), 1.0]);
                line.into_iter().map(|p| (gap, p)).collect::<Vec<_>>()
            };
            let mut line = half(k, 1.0);
            line.extend(half(k + 1, -1.0).into_iter().rev());
            line
        };
        let lines: Vec<_> = (0..mesh.laid.count()).map(tooth).collect();
        let track = walls(&lines, [-2.0, 2.0]);
        let tip = mesh.gear.radii().addendum;
        let raised = |&(x, y): &(f64, f64)| {
            let tooth = (y.atan2(x) / (2.0 * PI / f64::from(teeth))).round() as i64;
            let more = high.filter(|h| tooth.rem_euclid(i64::from(teeth)) == i64::from(h.0));
            let by = match more {
                Some((_, more)) if x.hypot(y) > tip - 1e-6 => 1.0 + more / tip,
                _ => 1.0,
            };
            (by * x, by * y)
        };
        let cog: Vec<(f64, f64)> = mesh.gear.outline().iter().map(raised).collect();
        let cog = cog.iter().chain(&cog[..1]);
        let cog = cog.map(|p| (Transform::IDENTITY, [p.0, p.1])).collect();
        let cog = walls(&[cog], [0.0, 4.0]);
        let (pinion, rack) = (Flanks::drawn(&mesh.gear), mesh.laid.whole());
        let teeth = Finished {
            rack,
            pinion,
            track: (vec![&track], Transform::IDENTITY),
            cog: (&cog, Transform::IDENTITY),
            unread: None,
            mesh,
        };
        see(&teeth)
    })
}

fn straight() -> Rail {
    Rail::arc(1e5, 6e-4).unwrap()
}

// Value: protects=how far the tips of a rack push a pinion of few teeth ahead is told; fails_when=the rack's teeth stand at
// other places of the wheel that it is, or the pinion's; why_new=nobody rolled a rack on its pinion; seam=Rolled::passes
// Expected: `rack.py`: the rack's tip turned onto the outline of the pinion, closed forms.
#[test]
fn the_tips_of_a_rack_touch_a_pinion_of_few_teeth_early() {
    for (teeth, off, want) in [
        (8, 0.15, 0.0303),
        (9, 0.15, 0.0195),
        (10, 0.15, 0.0119),
        (10, 0.1, 0.0168),
        (12, 0.15, 0.0032),
        (29, 0.5, 0.0),
    ] {
        for dir in [1.0, -1.0] {
            match rolled(straight(), dir, (teeth, off), 0.0) {
                // (The flats of the pinion lie up to 0.002 mm inside its flank.)
                Ok(Passing::Free { early, bent: 0.0 }) if (early - want).abs() < 0.0025 => {}
                other => panic!("{teeth} at {off}, {dir}: {other:?}, not {want}"),
            }
        }
    }
}

// Value: protects=a rack on a bend is rolled on its pinion as a wheel of that bend, a ring where it is hollow; fails_when=the bend is
// taken the other way round, or its teeth in the wrong order; why_new=as above; seam=Rolled::passes
// Expected: `bent_lag.py`, by trying: the outline of the pinion as points, turned until one meets a flat flank or the edge of a
// tooth of the rack, at 200 places of a tooth pitch: half of the play less the least turn.
#[test]
fn on_a_bend_the_teeth_touch_as_early_as_the_outlines_do() {
    for (radius, dir, teeth, off, want) in [
        (40.0, 1.0, 12, 0.3, 0.0038),
        (40.0, -1.0, 12, 0.3, 0.0642),
        (100.0, 1.0, 29, 0.5, 0.0041),
        (100.0, -1.0, 29, 0.5, 0.0243),
        (25.0, 1.0, 20, 0.3, 0.0089),
    ] {
        let rail = Rail::arc(radius, 60.0 / radius).unwrap();
        match rolled(rail, dir, (teeth, off), 0.0) {
            Ok(Passing::Free { early: 0.0, bent }) if (bent - want).abs() < 0.0025 => {}
            other => panic!("{teeth} round {radius}, {dir}: {other:?}, not {want}"),
        }
    }
}

// Value: protects=teeth that go into each other with the play in equal parts are blocked; fails_when=the play is not that of
// the distance; why_new=as above; seam=Rolled::passes
// Expected: `rack.py`: half of the play less how far ahead the rack's tips push, -0.0179 mm for 8 teeth at 0.05 mm.
#[test]
fn a_pinion_of_few_teeth_too_near_to_its_rack_is_blocked() {
    for (teeth, off) in [(8, 0.05), (8, 0.0), (10, 0.0)] {
        let got = rolled(straight(), 1.0, (teeth, off), 0.0);
        let full = matches!(
            got,
            Ok(Passing::Blocked {
                rolls: Rolls::Full { .. },
                ..
            })
        );
        assert!(full, "{teeth} at {off}: {got:?}");
    }
}

// Value: protects=what a tip comes on end on where one part pushes the other jams the drive; fails_when=only the middle of the
// play is asked, or the wrong end of it; why_new=the sweep turns the pinion in the middle of its play; seam=Rolled::passes
// By hand: half of the play is 0.0546 mm, so a ledge of 0.045 mm is passed in the middle and stands in the way at the end.
#[test]
fn a_ledge_on_the_flanks_stops_the_tips_where_they_push() {
    let on = |ledge: f64| rolled(straight(), 1.0, (10, 0.15), ledge);
    match on(0.045) {
        Ok(Passing::Blocked {
            rolls: Rolls::Stuck { off },
            ..
        }) => {
            assert!((off - 0.045).abs() < 0.004, "{off}")
        }
        other => panic!("{other:?}"),
    }
    assert!(matches!(on(0.001), Ok(Passing::Free { .. })));
}

// Value: protects=the teeth of a rack stand along the wheel that it is in their own order, whichever way it bends; fails_when=they
// follow each other the other way round, so that what is wrong with a tooth is looked for on the wrong side of the pinion;
// why_new=on whole teeth nobody sees it; seam=Rolled::rack_outline
#[test]
fn what_stands_on_one_tooth_is_met_where_that_tooth_is() {
    let arc = || Rail::arc(40.0, 1.5).unwrap();
    for (name, rail, dir) in [
        ("straight", straight as fn() -> Rail, 1.0),
        ("straight, looking back", straight, -1.0),
        ("hollow", arc, 1.0),
        ("round", arc, -1.0),
    ] {
        // The pinion goes four pitches ahead; the ledge is three gaps ahead or three behind. (Round a bend the flat teeth hold
        // the tips up to 0.06 mm off the flanks: a ledge of 0.1 mm stands out farther than that.)
        for (at, jams) in [(3, true), (-3, false)] {
            let on = |gap: i64| [if gap == at { 0.1 } else { 0.0 }, -0.5];
            let got = rolled_past(rail(), dir, (12, 0.3), [0.0, 4.0], on, None);
            assert_eq!(
                matches!(got, Ok(Passing::Blocked { .. })),
                jams,
                "{name}, {at}: {got:?}"
            );
        }
        // A gap of the pinion faces the rack at the start, between its teeth 0 and 1 (the rack is half a tooth past its `+X`). It
        // turns against its own `+Z` where the teeth of the rack look along `+X`: after 3.5 pitches tooth 4 faces the rack, else
        // tooth 9.
        for tooth in [4, 9] {
            let got = rolled_past(
                rail(),
                dir,
                (12, 0.3),
                [0.0, 4.0],
                |_| [0.0; 2],
                Some((tooth, 0.9)),
            );
            assert_eq!(
                matches!(got, Ok(Passing::Blocked { .. })),
                (tooth == 4) == (dir > 0.0),
                "{name}, tooth {tooth}: {got:?}"
            );
        }
        // Where it hardly moves, the tooth one and a half pitches ahead already comes to the tips of the rack.
        let ahead = if dir > 0.0 { 2 } else { 11 };
        let got = rolled_past(
            rail(),
            dir,
            (12, 0.3),
            [0.0, 0.2],
            |_| [0.0; 2],
            Some((ahead, 0.9)),
        );
        assert!(
            matches!(got, Ok(Passing::Blocked { .. })),
            "{name}, tooth {ahead}: {got:?}"
        );
    }
}

// Value: protects=a pinion on a rack round a circle is asked with the teeth that it brings on every lap, and not again when they
// come round; fails_when=a lap counts as the first one again; why_new=62 teeth on 12: each lap brings other pairs; seam=stretches
// By hand: 62 teeth are 5 turns of 12 teeth and 2 more, so 6 laps have other pairs and the seventh has those of the first.
#[test]
fn a_pinion_on_a_circle_meets_each_gap_with_other_teeth_on_the_next_laps() {
    for (radius, teeth, pairs) in [(31.0, 12, 6), (30.0, 12, 1), (31.0, 31, 1), (31.0, 13, 13)] {
        let rail = Rail::arc(radius, 2.0 * PI).unwrap();
        seen(rail, -1.0, (teeth, 0.3), (|_| [0.0; 2], None), |rack| {
            let lap = 2.0 * PI * radius;
            let all = stretches(rack, &bends(rack), [0.0, 40.0 * lap]).unwrap();
            let whole = |s: &&Stretch| (s.rolled[1] - s.rolled[0] - lap).abs() < 1e-6;
            // (The circle may be more than one stretch.)
            let laps: Vec<f64> = all.iter().map(|s| s.lap).collect();
            let teeth_on = |x: f64| (x / PI).round() as i64 % i64::from(teeth);
            let met: std::collections::BTreeSet<i64> = laps.iter().map(|x| teeth_on(*x)).collect();
            assert_eq!(met.len(), pairs, "{radius} {teeth}: {laps:?}");
            assert!(all.iter().filter(whole).count() <= pairs, "{laps:?}");
        });
    }
}
