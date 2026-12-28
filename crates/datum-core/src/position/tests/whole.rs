//! `backtrack`, and all three words on random linkages, against closed formulas.

use super::words::{ask, verdicts, with_sides};
use super::*;
use crate::discharge::Status::{Fail, Indeterminate, Pass};

/// The linkage of `l` with its driven pivot from `lo` to `hi`, the places `start` (base) and `c`
/// (member 2) at `p`, `end` a little on in the direction `line`, and what is asked.
fn told(l: &dyn Truth, (lo, hi): (f64, f64), p: P, line: P, more: &str) -> String {
    let sides = "provide(crank.o_b, Seat { d: 1.2mm }, o)";
    let src = l.source();
    assert!(src.contains(sides), "{src}");
    let to = [p[0] + 30.0 * line[0], p[1] + 30.0 * line[1]];
    let mark = |name: &str, [x, y]: P| {
        format!(
            "    let {name}_m = move(cylinder(1mm, 1mm, datum_z()), {x:.12}mm, {y:.12}mm, 0mm);\n"
        )
    };
    let places = mark("p", p)
        + &mark("t", to)
        + "    let start = provide(base.start, Seat { d: 1mm }, p_m);\n    \
           let end = provide(base.end, Seat { d: 1mm }, t_m);\n    \
           let c = provide(rod.c, Seat { d: 1mm }, p_m);\n";
    let ranged = format!(
        "{sides}, {:.14}deg, {:.14}deg, 0deg",
        lo.to_degrees(),
        hi.to_degrees()
    );
    src.replace(sides, &ranged).replace(
        "    let m = assembly",
        &format!("{places}{more}    let m = assembly"),
    )
}

/// The most that `x` drops from an earlier to a later one, and the same read backwards.
fn drops(x: &[f64]) -> [f64; 2] {
    let of = |x: &mut dyn Iterator<Item = f64>| {
        let (mut top, mut most) = (f64::NEG_INFINITY, 0.0_f64);
        for x in x {
            top = top.max(x);
            most = most.max(top - x);
        }
        most
    };
    [of(&mut x.iter().copied()), of(&mut x.iter().rev().copied())]
}

// Value: protects=the way back of a slider that runs over its dead centre (80 mm less where it
// starts), in both senses of the line, and none where it runs one way; fails_when=a turn back in
// the middle is missed, or a drive that runs the other way fails.
#[test]
fn a_slider_that_turns_back_is_seen() {
    let crank = |drawn: f64| SliderCrank {
        crank: 20.0,
        rod: 60.0,
        off: 0.0,
        drawn,
        side: 1.0,
        by_slider: false,
        keyed: true,
    };
    let x = |a: f64| 20.0 * a.cos() + (3600.0 - (20.0 * a.sin()).powi(2)).sqrt();
    let back = 80.0 - x(-30.0_f64.to_radians());
    let l = crank(0.5);
    let on = [x(0.5), 0.0];
    let turn = |a: f64| a.to_radians() - 0.5;
    for line in [[1.0, 0.0], [-1.0, 0.0]] {
        let more = ask(&format!(
            "backtrack(start, end, c) <= {:.6}mm",
            back + 0.001
        )) + &ask(&format!(
            "backtrack(start, end, c) <= {:.6}mm",
            back - 0.001
        )) + &ask("0mm >= backtrack(start, end, c)");
        let v = verdicts(&told(&l, (turn(-30.0), turn(100.0)), on, line, &more));
        let got: Vec<_> = v.iter().map(|v| v.status).collect();
        assert_eq!(got, [Pass, Fail, Fail], "{v:#?}");
        let seen = v[1].measured.expect("mm");
        assert!((seen - back).abs() < 0.001, "{seen} {back}");
        let more = ask("backtrack(start, end, c) <= 0mm");
        let v = verdicts(&told(&l, (turn(0.0), turn(100.0)), on, line, &more));
        assert_eq!(v[0].status, Pass, "{v:#?}");
        assert!(v[0].detail.contains("never goes back"), "{v:#?}");
    }
    // Straight across the line the slider does not move, so it goes no way at all.
    let more = ask("backtrack(start, end, c) <= 5mm");
    let v = verdicts(&told(&l, (turn(0.0), turn(100.0)), on, [0.0, 1.0], &more));
    assert_eq!(v[0].status, Indeterminate, "{v:#?}");
}

// Value: protects=a crank that nothing connects does not go one way, two drives leave it open, and
// a line is two places on one part that lie apart; fails_when=what stands still passes, or a line
// on a moving part is taken.
#[test]
fn a_way_needs_a_drive_and_a_line() {
    let knob = "    let e = move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm - 30mm, 0mm);\n    \
                let knob = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 9mm);\n    \
                let e_on = provide(knob.on, Seat { d: 1mm }, c);\n"
        .to_string();
    let elsewhere = joint("pivot", "base", "knob", "e", ", 0deg, 90deg");
    let carried = joint("pivot", "plate", "knob", "c", ", 0deg, 90deg").replace(".c_", ".k_");
    let stuck =
        "    glue(provide(base.g, Seat { d: 1mm }, e), provide(knob.g, Seat { d: 1mm }, e));\n";
    let far = "    let far = provide(base.far, Seat { d: 1mm }, o);\n";
    for (joints, asks, want) in [
        (
            elsewhere.as_str(),
            "backtrack(far, start, c_on) <= 0mm",
            Pass,
        ),
        (
            elsewhere.as_str(),
            "backtrack(start, far, c_on) <= 0mm",
            Pass,
        ),
        (stuck, "backtrack(far, start, e_on) <= 1mm", Indeterminate),
        (
            carried.as_str(),
            "backtrack(far, start, e_on) <= 100mm",
            Indeterminate,
        ),
    ] {
        let src = with_sides(80.0, &(knob.clone() + joints + far + &ask(asks)))
            .replace("crank, plate, rocker)", "crank, plate, rocker, knob)");
        let v = verdicts(&src);
        assert_eq!(v[0].status, want, "{asks}: {v:#?}");
    }
    for asks in [
        "backtrack(start, start, c_on) <= 0mm",
        "backtrack(start, c_on, c_on) <= 0mm",
    ] {
        let r = crate::pipeline::compile(&with_sides(80.0, &ask(asks)));
        let hit = |d: &crate::diag::Diagnostic| {
            d.code.as_deref() == Some("E0787") && d.message.contains("give no direction")
        };
        assert!(
            r.diagnostics.iter().any(hit),
            "{asks}: {:#?}",
            r.diagnostics
        );
    }
}

// Value: protects=limits a little beyond the worst value of random linkages pass, a little short of
// it never; fails_when=a word measures something else than the plane formula, passes what is
// broken or cannot decide ordinary linkages.
#[test]
fn random_linkages_are_judged_by_their_worst() {
    const BY: f64 = 0.05;
    let mut random = Random(0x5851_f42d_4c95_7f2d);
    let (mut asked, mut open) = (0, Vec::new());
    for k in 0..rounds(12) {
        let (l, range): (Box<dyn Truth>, _) = loop {
            let l: Box<dyn Truth> = if k % 2 == 0 {
                Box::new(random_four_bar(&mut random, 1.0))
            } else {
                Box::new(SliderCrank {
                    crank: random.between(5.0, 60.0),
                    rod: random.between(10.0, 150.0),
                    off: random.between(-30.0, 30.0),
                    drawn: random.between(-3.1, 3.1),
                    side: random.sign(),
                    by_slider: false,
                    keyed: true,
                })
            };
            let range = (random.between(-1.2, 0.0), random.between(0.0, 1.2));
            // Not up to where it is stretched out: there the drive ends.
            let wide = |i: i32| range.0 - 0.03 + (range.1 - range.0 + 0.06) * f64::from(i) / 999.0;
            if (0..1000).all(|i| l.coupler(wide(i)).is_some()) {
                break (l, range);
            }
        };
        let (_, _, pin) = l.coupler(0.0).expect("as drawn");
        let p = [
            pin[0] + random.between(-60.0, 60.0),
            pin[1] + random.between(-60.0, 60.0),
        ];
        let a = random.between(-PI, PI);
        let line = [a.cos(), a.sin()];
        let (mut far, mut turned, mut along) = (0.0_f64, 0.0_f64, Vec::new());
        for i in 0..=4000 {
            let t = range.0 + (range.1 - range.0) * f64::from(i) / 4000.0;
            let ([x, y], turn, _) = l.coupler(t).expect("a pose");
            let (s, c) = turn.sin_cos();
            let [u, v] = [p[0] - pin[0], p[1] - pin[1]];
            let d = [x + c * u - s * v - p[0], y + s * u + c * v - p[1]];
            far = far.max(d[0].hypot(d[1]));
            turned = turned.max(unwound(turn, 0.0).abs());
            along.push(d[0] * line[0] + d[1] * line[1]);
        }
        let back = drops(&along).into_iter().fold(f64::INFINITY, f64::min);
        let mut more = String::new();
        let mut want = Vec::new();
        for (word, worst, unit) in [
            ("point_distance(start, c)", far, "mm"),
            ("frame_angle(start, c)", turned.to_degrees(), "deg"),
            ("backtrack(start, end, c)", back, "mm"),
        ] {
            for (limit, kept) in [(worst + BY, true), (worst - BY, false)] {
                if limit > 0.0 {
                    more += &ask(&format!("{word} <= {limit:.9}{unit}"));
                    want.push((word, limit, kept));
                }
            }
        }
        let src = told(l.as_ref(), range, p, line, &more);
        for (v, (word, limit, kept)) in verdicts(&src).iter().zip(want) {
            asked += 1;
            let wrong = if kept { Fail } else { Pass };
            assert_ne!(
                v.status, wrong,
                "{word} {limit}: {v:?}\n{l:?} {range:?}\n{src}"
            );
            if v.status == Indeterminate {
                open.push(format!("{word} {limit}: {}\n    {l:?} {range:?}", v.detail));
            }
        }
    }
    println!("{asked} asked, {} open\n{}", open.len(), open.join("\n"));
    assert!(
        open.len() * 100 <= asked,
        "{} of {asked}: {open:#?}",
        open.len()
    );
}
