//! Single linkages at the places that are hard to follow, and linkages of very unlike bars.

use super::*;

/// How a request for `by` of joint `j` ended: `None` is reached.
fn why(source: &str, j: usize, by: f64) -> (Option<Halt>, PoseSolution) {
    let d = design_of(source);
    let found = solved(&d, &build_graph(&d), (j, 0, by)).0;
    (found.stop.as_ref().map(|s| s.why), found)
}

/// A slide along x through `[x, y]` between the base and `part`.
fn slide_x(part: &str, [x, y]: P, range: &str) -> String {
    format!(
        "    let way = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), {x:.12}mm, {y:.12}mm, 9mm);\n\
         \x20   slide(provide(base.way, Seat {{ d: 1mm }}, way), \
         provide({part}.way, Seat {{ d: 1.2mm }}, way){range});\n"
    )
}

#[test]
fn a_pose_behind_a_gap_is_not_reached() {
    // Value: protects=two closed poses with an open loop between them are never joined, neither
    // where a guide cuts the circle of a pin twice nor where a path leaves a straight guide and
    // comes back; fails_when=the loops are looked at at the ends of a jump alone, the gap being one
    // the unknowns cannot change; why_new=both read as reached; seam=Leg::sure
    let (x, y) = (10.0, 300f64.sqrt());
    let guided = pivot("base", "crank", "o", "")
        + &slide_x("rocker", [0.0, y], ", -100mm, 100mm")
        + &pivot("rocker", "crank", "a", "");
    let source = machine(
        &[("o", [0.0; 2]), ("a", [x, y])],
        &guided,
        "base, crank, rocker",
    );
    let third = std::f64::consts::FRAC_PI_3;
    assert_eq!(why(&source, 0, third).0, Some(Halt::NotShown));
    assert_eq!(why(&source, 0, 0.5 * third).0, Some(Halt::Ends));
    assert_eq!(why(&source, 0, 1e-9).0, None);

    // Four arcs of 0.2 rad, out of the line and back into it, in the first eighth of the way.
    let bent = |angle: &str| {
        let arc = |to: &str| format!("path_turn(10mm, {to}{angle})");
        let arcs = [arc(""), arc("-"), arc("-"), arc("")].join(", ");
        let joints = format!(
            "    let way_path = segment_path((0mm, 0mm, 0mm), 0deg, [{arcs}, path_line(80mm)]);\n\
             \x20   let on = on_path(cylinder(0.5mm, 0.5mm, datum_z()), way_path, 0mm);\n\
             \x20   rail_along(base, provide(crank.on, Seat {{ d: 4mm }}, on), way_path, 0mm, 64mm);\n"
        ) + &slide_x("rocker", [0.0; 2], ", -100mm, 100mm")
            + &pivot("rocker", "crank", "o", "");
        machine(&[("o", [0.0; 2])], &joints, "base, crank, rocker")
    };
    assert_eq!(
        why(&bent("11.459155902616466deg"), 0, 64.0).0,
        Some(Halt::NotShown)
    );
}

#[test]
fn a_position_no_way_reaches_is_a_failure_and_one_that_closes_never_is() {
    // Value: protects=where no way out of a dead centre reaches a stroke it fails, and where the
    // loops close there it is never called an end; fails_when=the poses just past the place it is
    // stuck in are asked instead of the one that was asked for; why_new=a stroke 20 mm too long was
    // undecided, a long input crank on short links an end; seam=Leg::why_stuck
    let straight = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 0.0,
        side: 1.0,
    };
    let source = straight.source();
    for (by, right) in [
        (-10.0, Halt::TwoWays),
        (-50.0, Halt::Ends),
        (-160.0, Halt::Ends),
    ] {
        assert_eq!(why(&source, 3, by).0, Some(right), "{by}");
    }
    // The input pin at 1000 mm, the links of 10 and 20 mm beyond it in one line.
    let joints = pivot("base", "crank", "o", "")
        + &pivot("base", "rocker", "q", "")
        + &pivot("crank", "rod", "a", "")
        + &pivot("rocker", "rod", "b", "");
    let pins = [
        ("o", [0.0; 2]),
        ("q", [1000.0, 30.0]),
        ("a", [1000.0, 0.0]),
        ("b", [1000.0, 10.0]),
    ];
    let source = machine(&pins, &joints, "base, crank, rod, rocker");
    for by in [1e-4, 1e-3, 1e-2] {
        assert_eq!(why(&source, 0, by).0, Some(Halt::TwoWays), "{by}");
    }
    assert_eq!(why(&source, 0, -1e-3).0, Some(Halt::Ends));
}

#[test]
fn a_range_of_a_joint_says_which_way_a_linkage_goes() {
    // Value: protects=out of a dead centre the linkage goes the way the range of a passive joint
    // leaves, whichever joint closes the loop and either way round, and a range that leaves both
    // decides nothing; fails_when=the ranges are asked only after a pose is found; why_new=an
    // ordinary guided toggle was undecided; seam=Leg::run_on
    let l = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 0.0,
        side: 1.0,
    };
    let x = 67.0;
    let (angle, _) = l.angle(x, 1.0);
    for (range, turned) in [
        ("0deg, 30deg", Some((false, 1.0))),
        ("-30deg, 0deg", Some((false, -1.0))),
        ("0deg, 30deg", Some((true, -1.0))),
        ("-30deg, 30deg", None),
    ] {
        let range = format!(", {range}");
        let (base, crank) = match turned {
            Some((true, _)) => ("crank", "base"),
            _ => ("base", "crank"),
        };
        for order in [[0, 1, 2, 3], [3, 1, 2, 0], [3, 0, 1, 2]] {
            let parts = [
                pivot(base, crank, "o", &range),
                pivot("crank", "rod", "a", ""),
                pivot("rod", "rocker", "b", ""),
                slide_x("rocker", [70.0, 0.0], ", -3mm, 0mm"),
            ];
            let joints: String = order.iter().map(|&k| parts[k].clone()).collect();
            let pins = [("o", [0.0; 2]), ("a", [20.0, 0.0]), ("b", [70.0, 0.0])];
            let source = machine(&pins, &joints, "base, crank, rod, rocker");
            let slide = order.iter().position(|&k| k == 3).expect("the slide");
            let d = design_of(&source);
            let (found, placed) = solved(&d, &build_graph(&d), (slide, 0, -3.0));
            match turned {
                Some((_, sign)) => {
                    let off = off(&placed[1], sign * angle, [20.0, 0.0], l.pin(sign * angle));
                    assert!(
                        found.reached() && off < 1e-4,
                        "{range} {order:?} {off} {found:?}"
                    );
                }
                None => {
                    assert_eq!(found.stop.map(|s| s.why), Some(Halt::TwoWays), "{order:?}");
                }
            }
        }
    }
}

#[test]
fn a_range_that_forbids_every_way_is_a_failure() {
    // Value: protects=where the loops close at a driver value only with a joint out of its range the
    // design fails and the joint is named with what it reaches, whichever joint closes the loop;
    // fails_when=both ways out of a dead centre being forbidden reads as two that are open;
    // why_new=a crank held to 5 degrees at a stroke that needs 27 was undecided; seam=Leg::why_stuck
    let l = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 0.0,
        side: 1.0,
    };
    let (angle, _) = l.angle(67.0, 1.0);
    let parts = |crank: &str, rod: &str| {
        [
            pivot("base", "crank", "o", crank),
            pivot("crank", "rod", "a", rod),
            pivot("rod", "rocker", "b", ""),
            slide_x("rocker", [70.0, 0.0], ", -3mm, 0mm"),
        ]
    };
    for (crank, rod, named) in [
        (", -5deg, 5deg", "", Some(0)),
        ("", ", -5deg, 5deg", Some(1)),
        // One way is forbidden by one joint, the other by another.
        (", -5deg, 60deg", ", -5deg, 60deg", Some(1)),
        // 30 degrees either way are enough: two ways again.
        (", -30deg, 30deg", "", None),
    ] {
        for order in [[0, 1, 2, 3], [3, 1, 2, 0], [3, 0, 1, 2], [2, 3, 0, 1]] {
            let parts = parts(crank, rod);
            let joints: String = order.iter().map(|&k| parts[k].clone()).collect();
            let pins = [("o", [0.0; 2]), ("a", [20.0, 0.0]), ("b", [70.0, 0.0])];
            let source = machine(&pins, &joints, "base, crank, rod, rocker");
            let at = |k: usize| order.iter().position(|&o| o == k).expect("a joint");
            let stop = why(&source, at(3), -3.0)
                .1
                .stop
                .expect("no pose to stand in");
            let Some(named) = named else {
                assert_eq!(stop.why, Halt::TwoWays, "{order:?}");
                continue;
            };
            assert_eq!(stop.why, Halt::OutOfRange, "{crank}{rod} {order:?}");
            // The rod turns against the crank by the angle at the slider as well.
            let rest = (20.0 * angle.sin() / 50.0).asin();
            let turned = [angle, angle + rest];
            for &(j, reaches) in &stop.beyond {
                let k = order[j];
                assert!(
                    k < 2 && (reaches.abs() - turned[k]).abs() < 1e-6,
                    "{crank}{rod} {order:?} {stop:?}"
                );
            }
            let names = |k: usize| stop.beyond.iter().any(|b| b.0 == at(k));
            assert!(names(named) || (!rod.is_empty() && names(0)), "{stop:?}");
        }
    }
}

#[test]
fn a_spring_on_a_linkage_that_was_not_followed_is_not_decided() {
    // Value: protects=a force balance asked for where the linkage could not be followed for want of
    // work says that it is not decided (W0830), and where the loops do not close that there is none
    // (E0842); fails_when=the pose the solver was left in, its loops open, is read before the reason
    // it was left there; why_new=both were E0842; seam=spring_statics::Model::settle
    let sprung = |crank: &str, x: f64, slide: &str| {
        let (near, far) = (x + 4.0, x + 36.0);
        format!(
            "{crank}{}{}",
            pivot("crank", "rod", "a", ""),
            pivot("rod", "rocker", "b", "")
        ) + &slide_x("rocker", [x, 0.0], slide)
            + &format!(
                "    let near = move(way, {near:.12}mm, 0mm, 0mm);\n\
                 \x20   let far = move(way, {far:.12}mm, 0mm, 0mm);\n\
                 \x20   spring(provide(rocker.coil, Seat {{ d: 18mm }}, near), \
                 provide(base.coil, Seat {{ d: 18mm }}, far), \
                 compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));\n"
            )
    };
    let told = |a: P, x: f64, joints: &str, to: CoordOverride| {
        let pins = [("a", a), ("b", [x, 0.0])];
        let d = design_of(&machine(&pins, joints, "base, crank, rod, rocker"));
        let g = build_graph(&d);
        let settled = crate::spring_statics::solve(&d, &g, &[to]);
        let closed = solve_pose(&d, &g, &[to]).converged;
        (settled.err().and_then(|e| e.code), closed)
    };
    // A crank that is carried round and round.
    let round = "    let round = segment_path((2mm, 0mm, 0mm), 90deg, \
                 [path_turn(2mm, 360deg) for i in 0..64]);\n\
                 \x20   let on = on_path(cylinder(0.5mm, 0.5mm, datum_z()), round, 0mm);\n\
                 \x20   rail_along(base, provide(crank.on, Seat { d: 4mm }, on), round, \
                 0mm, 800mm, 0mm);\n";
    let joints = sprung(round, 22.0, ", -5mm, 1mm");
    let far = [274.13, 435.38, 532.13, 677.26].map(|s| told([2.0, 0.0], 22.0, &joints, (0, 0, s)));
    let not_decided = far.iter().all(|(code, _)| code.as_deref() == Some("W0830"));
    assert!(
        not_decided && far.iter().any(|(_, closed)| !closed),
        "{far:?}"
    );
    // The slider drawn out further than the links reach.
    let pins = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 0.7,
        side: 1.0,
    };
    let x = pins.slider(pins.drawn).0;
    let ground = "    let o = move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 0mm);\n".to_string()
        + &pivot("base", "crank", "o", "");
    let joints = sprung(&ground, x, ", -5mm, 20mm, 0mm");
    let (code, closed) = told(pins.pin(pins.drawn), x, &joints, (3, 0, 72.0 - x));
    assert!(
        code.as_deref() == Some("E0842") && !closed,
        "{code:?} {closed}"
    );
}

#[test]
fn a_full_turn_starts_where_the_design_says() {
    // Value: protects=a pivot with a range of a whole turn starts at its `at` or where it is drawn,
    // not at the other end of the range, whichever way round it is written and whether it closes
    // the loop or not; fails_when=the start is wrapped to the middle of the range; why_new=10
    // degrees were driven as 350 the other way, through an end of the linkage; seam=start of a leg
    let l = FourBar {
        ground: 40.0,
        crank: 30.0,
        rod: 40.0,
        rocker: 20.0,
        drawn: 1.6,
        side: 1.0,
    };
    let by = 22.5f64.to_radians();
    for (ends, sign) in [("0deg, 360deg", 1.0), ("-360deg, 0deg", -1.0)] {
        for at in ["", ", 0deg"] {
            let crank = match sign {
                1.0 => pivot("base", "crank", "o", &format!(", {ends}{at}")),
                _ => pivot("crank", "base", "o", &format!(", {ends}{at}")),
            };
            let plain = pivot("base", "crank", "o", "");
            let source = l.source();
            assert!(source.contains(&plain));
            let first = source.replace(&plain, &crank);
            let last = source
                .replace(&plain, "")
                .replace("    let m =", &format!("{crank}    let m ="));
            for (source, j) in [(first, 0), (last, 3)] {
                let d = design_of(&source);
                let (found, placed) = solved(&d, &build_graph(&d), (j, 0, sign * by));
                let (a0, r0) = l.pose(l.drawn);
                let (a, r) = l.pose(l.drawn + by);
                let off = off(&placed[2], r - r0, a0, a);
                assert!(
                    found.reached() && off < 1e-6,
                    "{ends}{at} {j}: {off} {found:?}"
                );
            }
        }
    }
}

/// `l` with its joints in the order `order` and written the other way round where `turned`:
/// the crank pivot's index and the sign of its angle.
fn written(l: &FourBar, order: [usize; 4], turned: [bool; 4], range: &str) -> (String, usize, f64) {
    let ranges = [range, "", "", ""].map(str::to_string);
    let source = written_with(l, order, turned, ranges);
    let j = order.iter().position(|&k| k == 0).unwrap_or(0);
    (source, j, if turned[0] { -1.0 } else { 1.0 })
}

/// The same with the ranges of the crank, the rocker, and the rod on either, as they are written.
pub(super) fn written_with(
    l: &FourBar,
    order: [usize; 4],
    turned: [bool; 4],
    ranges: [String; 4],
) -> String {
    let (pin, rod) = l.pose(l.drawn);
    let far = [pin[0] + l.rod * rod.cos(), pin[1] + l.rod * rod.sin()];
    let joints = [
        ("base", "crank", "o"),
        ("base", "rocker", "q"),
        ("crank", "rod", "a"),
        ("rocker", "rod", "b"),
    ];
    let line = |k: usize| {
        let (a, b, pin) = joints[k];
        match turned[k] {
            true => pivot(b, a, pin, &ranges[k]),
            false => pivot(a, b, pin, &ranges[k]),
        }
    };
    let lines: String = order.iter().map(|&k| line(k)).collect();
    let pins = [
        ("o", [0.0; 2]),
        ("q", [l.ground, 0.0]),
        ("a", pin),
        ("b", far),
    ];
    machine(&pins, &lines, "base, crank, rod, rocker")
}

pub(super) fn mixed(random: &mut Random) -> ([usize; 4], [bool; 4]) {
    let mut order = [0, 1, 2, 3];
    for k in (1..4).rev() {
        order.swap(k, (random.between(0.0, k as f64 + 1.0) as usize).min(k));
    }
    (order, [0; 4].map(|_| random.sign() > 0.0))
}

#[test]
fn a_long_bar_hides_no_short_one() {
    // Value: protects=cranks of a tenth of a millimetre on rods of metres are followed as any
    // others, and past their flat pose they are not decided, whatever joint closes the loop;
    // fails_when=one arm weighs every joint, so that what the short bars do counts for nothing;
    // why_new=a crossed parallelogram read as reached, a regular linkage as undecided;
    // seam=Leg::place
    let flat = FourBar {
        ground: 1000.0,
        crank: 0.1,
        rod: 1000.0,
        rocker: 0.1,
        drawn: -3.5f64.to_radians(),
        side: 1.0,
    };
    let line = FourBar {
        side: -flat.pose(flat.drawn).1.signum(),
        ..flat
    };
    let plain = FourBar {
        ground: 8000.0,
        crank: 0.08,
        rod: 8000.0,
        rocker: 0.1,
        drawn: std::f64::consts::FRAC_PI_2,
        side: 1.0,
    };
    let mut random = Random(0x5eed_0011);
    for _ in 0..rounds(6) {
        let (order, turned) = mixed(&mut random);
        let parallel = [flat, line]
            .into_iter()
            .find(|l| l.pose(l.drawn).1.abs() < 1e-9);
        let (source, j, sign) = written(&parallel.expect("the parallel one"), order, turned, "");
        assert_eq!(
            why(&source, j, sign * 8f64.to_radians()).0,
            Some(Halt::TwoWays),
            "{order:?} {turned:?}"
        );
        let (source, j, sign) = written(&plain, order, turned, "");
        let d = design_of(&source);
        let mut tally = Tally::default();
        drive_by(
            &plain,
            &d,
            &build_graph(&d),
            (j, sign),
            -std::f64::consts::FRAC_PI_2,
            &mut tally,
        );
        assert_eq!(tally.right, 1, "{order:?} {turned:?} {tally:?}");
    }
}

#[test]
fn bars_of_one_length_that_whip_round_are_no_end() {
    // Value: protects=where four bars are equal to a few micrometres the crank's pin passes the
    // second ground pin and the rod turns round in next to no travel: the linkage closes all along
    // and is never called an end; fails_when=only poses close to the one it is stuck in are looked
    // for; why_new=2 of 180,000 near parallelograms were a failure; seam=Leg::why_stuck
    let near = FourBar {
        ground: 47.70202110683009,
        crank: 47.70038048863923,
        rod: 47.7018090265749,
        rocker: 47.70038048863923,
        drawn: 0.5279277749801647,
        side: 1.0,
    };
    let same = FourBar {
        ground: 47.7,
        crank: 47.7,
        rod: 47.7,
        rocker: 47.7,
        ..near
    };
    let mut tally = Tally::default();
    for l in [
        near,
        FourBar { side: -1.0, ..near },
        same,
        FourBar { side: -1.0, ..same },
    ] {
        let d = design_of(&l.source());
        let g = build_graph(&d);
        for by in [-20.0f64, 100.0, -60.0, -152.6, -170.0] {
            drive(&l, &d, &g, by.to_radians(), &mut tally);
        }
    }
    assert_eq!((tally.ends, tally.behind), (0, 0), "{tally:?}");
    tally.checked("one length", 8);
}

#[test]
fn linkages_of_any_bars_are_followed() {
    // Value: protects=bars from 0.05 to 10,000 mm in one linkage, its joints in any order and
    // either way round, a full turn of the crank as its range: never on the other branch, never an
    // end where it closes, never undecided where it does not; fails_when=a tolerance of the
    // follower is a length of ordinary machines; why_new=both readings of the follower found such
    // designs; seam=Leg::follow
    let mut random = Random(0x5eed_0012);
    let made = rounds(30);
    let mut tally = Tally::default();
    let mut tried = 0;
    while tried < made {
        let size = |random: &mut Random| 10f64.powf(random.between(-1.3, 4.0));
        // Two pairs of like bars, or any four that can meet.
        let (long, short) = (size(&mut random), size(&mut random));
        let (long, short) = (long.max(short), long.min(short));
        let near = random.between(-1.0, 1.0) * 2.0 * short;
        let other = (short * random.between(0.3, 3.0)).max(0.05);
        let bars = match random.between(0.0, 3.0) as usize {
            0 => [long, short, (long + near).max(0.05), other],
            1 => [short, long, other, (long + near).max(0.05)],
            _ => [short, (long + near).max(0.05), long, other],
        };
        let [ground, crank, rod, rocker] = bars;
        let l = FourBar {
            ground,
            crank,
            rod,
            rocker,
            drawn: random.between(-3.1, 3.1),
            side: random.sign(),
        };
        if l.margin(l.drawn, l.drawn) < 0.01 {
            continue;
        }
        tried += 1;
        let (order, turned) = mixed(&mut random);
        let range = ["", ", -180deg, 180deg", ", 0deg, 360deg", ", -360deg, 0deg"];
        let k = random.between(0.0, 4.0) as usize;
        let (source, j, sign) = written(&l, order, turned, range[k]);
        let d = design_of(&source);
        let g = build_graph(&d);
        let (lo, hi) = [(-3.1, 3.1), (-3.14, 3.14), (0.0, 6.28), (-6.28, 0.0)][k];
        for _ in 0..4 {
            drive_by(
                &l,
                &d,
                &g,
                (j, sign),
                sign * random.between(lo, hi),
                &mut tally,
            );
        }
    }
    tally.checked("any bars", made);
}
