//! The words on whole machines: a carrier on two cranks, a gripper, slides, several assemblies.

use super::words::{ask, verdicts};
use super::*;
use crate::discharge::Status::{Fail, Indeterminate, Pass};
use crate::discharge::{ObligationResult, Status};

/// The driven crank (mm). Between the two stations its pin goes 90 mm.
const CRANK: f64 = 49.5;
/// The crank stands at the first station here (rad), at the second as far on the other side of
/// upright.
fn home() -> f64 {
    PI / 2.0 + (45.0 / CRANK).asin()
}

/// A platform on two cranks whose pins on the ground are 80 mm apart, the second one `low` below
/// the first. Its length is what the first station asks for; the platform's pins are `gap` apart.
#[derive(Clone, Copy, Debug)]
struct Carrier {
    low: f64,
    gap: f64,
    /// The first crank as drawn (rad).
    drawn: f64,
}

impl Carrier {
    fn rocker(&self) -> f64 {
        let pin = [CRANK * home().cos(), CRANK * home().sin()];
        pin[0].hypot(pin[1] + self.low)
    }

    /// The second pin of the platform with the first at `a`, and how far the platform is turned.
    fn far(&self, a: P) -> (P, f64) {
        let q = [40.0, -self.low];
        let (dx, dy) = (q[0] - a[0], q[1] - a[1]);
        let d = dx.hypot(dy);
        let r = self.rocker();
        let along = (d * d + self.gap * self.gap - r * r) / (2.0 * d);
        let up = (self.gap * self.gap - along * along).sqrt();
        let foot = [a[0] + along * dx / d, a[1] + along * dy / d];
        let b = [foot[0] - up * dy / d, foot[1] + up * dx / d];
        (b, (b[1] - a[1]).atan2(b[0] - a[0]))
    }

    fn pin(angle: f64) -> P {
        [-40.0 + CRANK * angle.cos(), CRANK * angle.sin()]
    }

    /// Where the middle of the platform is, seen from where it belongs with a right platform, and
    /// how it is turned.
    fn off(&self, angle: f64) -> (P, f64) {
        let (_, turn) = self.far(Carrier::pin(angle));
        ([40.0 * turn.cos() - 40.0, 40.0 * turn.sin()], turn)
    }

    /// `start` and `end` are the stations, `c_on` the middle of the platform. The crank turns from
    /// the first station down to the second and 2.5° farther on both sides; `(one, two, HOME)` and
    /// `(one, two, END)` name them.
    fn source(&self, more: &str) -> String {
        let a = Carrier::pin(self.drawn);
        // (The platform is drawn level: a gap that is not 80 mm is closed by the solver.)
        let (b, _) = Carrier { gap: 80.0, ..*self }.far(a);
        let first = Carrier::pin(home());
        let marks = [
            ("o", [-40.0, 0.0], None),
            ("q", [40.0, -self.low], None),
            ("a", a, None),
            ("b", b, None),
            ("far", [a[0] + self.gap, a[1]], None),
            ("c", [a[0] + 40.0, a[1]], None),
            ("s", [first[0] + 40.0, first[1]], None),
            ("e", [first[0] + 130.0, first[1]], None),
        ];
        let spare = 2.5_f64.to_radians();
        let deg = |angle: f64| format!("{:.12}deg", (angle - self.drawn).to_degrees());
        let (first, last) = (home(), PI - home());
        let more = more.replace("HOME", &deg(first)).replace("END", &deg(last));
        let joints = format!(
            "    let one = provide(base.o_a, Seat {{ d: 1mm }}, o);\n    \
             let two = provide(crank.o_b, Seat {{ d: 1.2mm }}, o);\n    \
             pivot(one, two, {}, {});\n",
            deg(last - spare),
            deg(first + spare)
        ) + &joint("pivot", "base", "rocker", "q", "")
            + &joint("pivot", "crank", "plate", "a", "")
            + "    pivot(provide(rocker.b_a, Seat { d: 1mm }, b), \
               provide(plate.b_b, Seat { d: 1.2mm }, far));\n    \
               let c_on = provide(plate.c_on, Seat { d: 1mm }, c);\n    \
               let start = provide(base.start, Seat { d: 1mm }, s);\n    \
               let end = provide(base.end, Seat { d: 1mm }, e);\n";
        machine(&marks, &(joints + &more), "base, crank, plate, rocker")
    }
}

fn stations() -> String {
    ask("point_distance(start, c_on, (one, two, HOME)) <= 0.05mm")
        + &ask("point_distance(end, c_on, (one, two, END)) <= 0.05mm")
        + &ask("frame_angle(start, c_on) <= 0.05deg")
        + &ask("backtrack(start, end, c_on) <= 0mm")
}

fn status(found: &[ObligationResult]) -> Vec<Status> {
    found.iter().map(|v| v.status).collect()
}

/// The three numbers of the offset that a failure names.
fn offset(v: &ObligationResult) -> [f64; 3] {
    let (_, rest) = v.detail.split_once("stands (").expect("an offset");
    let (inside, _) = rest.split_once(")mm").expect("an offset");
    let of: Vec<f64> = inside.split(", ").map(|x| x.parse().unwrap()).collect();
    [of[0], of[1], of[2]]
}

// Value: protects=the four requirements of a carrier hold for the right machine, and with a link
// 1 mm short they fail with the numbers and the offset of the plane formula, whichever pose the
// machine is drawn in; fails_when=a number depends on the drawing, or an offset points elsewhere.
#[test]
fn a_carrier_is_judged_alike_however_it_is_drawn() {
    let drawn = [home(), PI / 2.0, PI - home()];
    for drawn in drawn {
        let right = Carrier {
            low: 0.0,
            gap: 80.0,
            drawn,
        };
        let found = verdicts(&right.source(&stations()));
        assert_eq!(status(&found), [Pass; 4], "{found:#?}");
        let short = Carrier { gap: 79.0, ..right };
        let found = verdicts(&short.source(&stations()));
        assert_eq!(status(&found), [Fail, Fail, Fail, Pass], "{found:#?}");
        for (v, angle) in found.iter().zip([home(), PI - home()]) {
            let (off, _) = short.off(angle);
            let far = off[0].hypot(off[1]);
            assert!((v.measured.unwrap() - far).abs() < BAND.0, "{far} {v:?}");
            let [x, y, z] = offset(v);
            let near = |x: f64, y: f64| (x - y).abs() < 1e-4;
            assert!(
                near(x, off[0]) && near(y, off[1]) && near(z, 0.0),
                "{off:?} {v:?}"
            );
        }
    }
}

// Value: protects=machines whose loop closes badly as drawn (a link up to 1 mm too long or too short, a
// bearing up to 1 mm off), drawn anywhere on their way, by the plane formula; fails_when=the first
// pose is not found, or is another one than that beside the drawing.
#[test]
fn a_loop_that_is_drawn_open_is_closed_first() {
    let mut random = Random(0x2545_f491_4f6c_dd1d);
    let (mut asked, mut open) = (0, Vec::new());
    for _ in 0..rounds(25) {
        let l = Carrier {
            low: random.between(-1.0, 1.0),
            gap: random.between(79.0, 81.0),
            drawn: random.between(PI - home(), home()),
        };
        let mut more = String::new();
        let mut want = Vec::new();
        for (place, to, angle) in [("start", "HOME", home()), ("end", "END", PI - home())] {
            let (off, turn) = l.off(angle);
            for (word, value, unit) in [
                ("point_distance", off[0].hypot(off[1]), "mm"),
                ("frame_angle", turn.abs().to_degrees(), "deg"),
            ] {
                for (by, kept) in [(0.001, true), (-0.001, false)] {
                    let limit = value + by;
                    if limit > 0.0 {
                        more += &ask(&format!(
                            "{word}({place}, c_on, (one, two, {to})) <= {limit:.9}{unit}"
                        ));
                        want.push(kept);
                    }
                }
            }
        }
        for (v, kept) in verdicts(&l.source(&more)).iter().zip(want) {
            asked += 1;
            assert_ne!(v.status, if kept { Fail } else { Pass }, "{l:?}: {v:?}");
            if v.status == Indeterminate {
                open.push(format!("{l:?}: {}", v.detail));
            }
        }
    }
    println!("{asked} asked, {} open", open.len());
    assert!(open.is_empty(), "{} of {asked}: {open:#?}", open.len());
}

// Value: protects=a platform that is right at both stations and turned between them;
// fails_when=only the ends or the drawing are looked at.
#[test]
fn a_platform_that_turns_between_its_stations_is_seen() {
    let l = Carrier {
        low: 1.0,
        gap: 80.0,
        drawn: home(),
    };
    assert!((l.rocker() - 49.924875).abs() < 1e-6);
    let (_, worst) = l.off(PI / 2.0);
    assert!((worst.to_degrees().abs() - 0.412).abs() < 0.001, "{worst}");
    let near = |by: f64| {
        ask(&format!(
            "frame_angle(start, c_on) <= {}deg",
            worst.abs().to_degrees() + by
        ))
    };
    let found = verdicts(&l.source(&(stations() + &near(0.01) + &near(-0.01))));
    assert_eq!(
        status(&found),
        [Pass, Pass, Fail, Pass, Pass, Fail],
        "{found:#?}"
    );
    let seen = found[2].measured.unwrap();
    assert!(
        seen <= worst.abs() + 1e-6 && seen > 0.9 * worst.abs(),
        "{found:#?}"
    );
}

// Value: protects=the work for an ordinary machine; fails_when=the turn of a platform takes more
// positions than a report can wait for.
#[test]
fn a_carrier_takes_few_positions() {
    let l = Carrier {
        low: 0.0,
        gap: 80.0,
        drawn: home(),
    };
    let design = design_of(&l.source(""));
    let graph = crate::assembly::build_graph(&design);
    let range = design.mech_joints[0].range.unwrap();
    let mut way = Way::prove(&design, &graph, (0, range), &[], 4000).unwrap();
    let limit = 0.05_f64.to_radians();
    let found = way
        .angle(&at(0, 0.0, 0.0), &at(2, 0.0, 0.0), range, |e| {
            e.greatest.bound <= limit
        })
        .unwrap();
    assert!(found.greatest.bound <= limit, "{found:?}");
    assert!(way.solved() <= 1000, "{}", way.solved());
}

/// Two jaws on rails, each driven by a slot in the driver: 20 mm to its side on 25 mm of the
/// driver, with a slot that leads `right` mm to the side instead for one of them.
fn gripper(right: f64, at: &str, more: &str) -> String {
    let along = |x: f64, y: f64| y.atan2(x);
    let slot = |x: f64| x.hypot(25.0);
    let side = |s: &str, to: f64, turn: f64| {
        format!(
            "    rail(provide(base.way_{s}, Seat {{ d: 1mm }}, way_{s}), \
             provide(jaw_{s}.body, Seat {{ d: 1.2mm }}, way_{s}), 0mm, 30mm);\n    \
             rail(provide(driver.slot_{s}, Seat {{ d: 1mm }}, slot_{s}), \
             provide(jaw_{s}.pin, Seat {{ d: 1.2mm }}, slot_{s}), 0mm, {:.12}mm);\n    \
             let tip_{s} = provide(jaw_{s}.tip, Seat {{ d: 1mm }}, move(rotate(cylinder(1mm, 1mm, \
             datum_z()), 0, 0, 1, {turn}deg), 0mm, 0mm, 5mm));\n",
            slot(to)
        )
    };
    let marks = [
        ("way", [0.0; 2], Some(along(0.0, 1.0))),
        ("way_r", [0.0; 2], Some(along(1.0, 0.0))),
        ("way_l", [0.0; 2], Some(along(-1.0, 0.0))),
        ("slot_r", [30.0, 0.0], Some(along(right, -25.0))),
        ("slot_l", [-30.0, 0.0], Some(along(-20.0, -25.0))),
    ];
    let joints = format!(
        "    let from = provide(base.way, Seat {{ d: 1mm }}, way);\n    \
         let body = provide(driver.body, Seat {{ d: 1.2mm }}, way);\n    \
         rail(from, body, 0mm, 25mm{at});\n"
    ) + &side("r", right, 0.0)
        + &side("l", 20.0, 0.0)
        + more;
    machine(&marks, &joints, "base, driver, jaw_r, jaw_l")
}

/// Each jaw's tip against where it belongs, at every quarter of the stroke, and how it is turned.
fn jaws() -> String {
    let mut more =
        String::from("    for k in 0..5 {\n        let at = (from, body, 25mm * k / 4);\n");
    for (s, sign) in [("r", ""), ("l", "0mm - ")] {
        more += &format!(
            "        obligation(point_distance(provide(base.path_{s}, Seat {{ d: 1mm }}, \
             move(cylinder(1mm, 1mm, datum_z()), {sign}5mm * k, 0mm, 5mm)), tip_{s}, at) <= \
             0.05mm, fdm);\n"
        );
    }
    more += "    }\n    let square = provide(base.square, Seat { d: 1mm }, \
             move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 5mm));\n";
    more + &ask("frame_angle(square, tip_r) <= 0.05deg")
        + &ask("frame_angle(square, tip_l) <= 0.05deg")
}

// Value: protects=jaws that go in step with their driver pass at every quarter, a slot that leads
// 1 mm too far fails its own jaw by as much as it is off there; fails_when=the other jaw is
// blamed, or a stated position is not the driver's own coordinate.
#[test]
fn a_gripper_with_one_wrong_slot_fails_on_that_side() {
    let found = verdicts(&gripper(20.0, ", 0mm", &jaws()));
    assert_eq!(status(&found), [Pass; 12], "{found:#?}");
    let found = verdicts(&gripper(21.0, ", 0mm", &jaws()));
    for (i, v) in found.iter().enumerate() {
        let k = i / 2;
        let wrong = i < 10 && i % 2 == 0 && k > 0;
        assert_eq!(v.status, if wrong { Fail } else { Pass }, "{v:#?}");
        if wrong {
            let off = 0.25 * k as f64;
            assert!((v.measured.unwrap() - off).abs() < BAND.0, "{v:?}");
            assert!((offset(v)[0] - off).abs() < 1e-4, "{v:?}");
            assert!(v.detail.contains("from `base.path_r`"), "{v:?}");
        }
    }
}

fn errors(src: &str) -> Vec<String> {
    let of = |d: crate::diag::Diagnostic| {
        Some(format!("{}: {}", d.code?, d.message)).filter(|c| c.starts_with('E'))
    };
    crate::pipeline::compile(src)
        .diagnostics
        .into_iter()
        .filter_map(of)
        .collect()
}

// Value: protects=a position is stated for the joint that drives, and for one that has a range;
// fails_when=a joint that is taken along is held at a place of its own.
#[test]
fn a_stated_position_is_that_of_the_drive() {
    let more = "    let jaw = provide(jaw_r.mine, Seat { d: 1mm }, way_r);\n".to_string()
        + "    let bed = provide(base.mine, Seat { d: 1mm }, way_r);\n"
        + "    rail(bed, jaw, 0mm, 30mm);\n"
        + &ask("point_distance(from, tip_r, (bed, jaw, 3mm)) <= 9mm");
    let own = "    rail(provide(base.way_r, Seat { d: 1mm }, way_r), \
               provide(jaw_r.body, Seat { d: 1.2mm }, way_r), 0mm, 30mm);\n";
    let src = gripper(20.0, ", 0mm", &more);
    assert!(src.contains(own), "{src}");
    let told = errors(&src.replace(own, ""));
    assert!(told.len() == 1 && told[0].starts_with("E0788"), "{told:#?}");
    assert!(
        told[0].contains("follows rail #0 (`way` / `body`)"),
        "{told:#?}"
    );

    for (kind, value, says) in [
        ("rest", "3mm", "a part that rests is not driven"),
        ("pivot", "3deg", "a full turn: `0deg, 360deg`"),
    ] {
        let marks = [("o", [0.0; 2], None)];
        let joints = format!(
            "    let one = provide(base.o_a, Seat {{ d: 1mm }}, o);\n    \
             let two = provide(knob.o_b, Seat {{ d: 1.2mm }}, o);\n    {kind}(one, two);\n"
        ) + &ask(&format!(
            "point_distance(one, two, (one, two, {value})) <= 9mm"
        ));
        let told = errors(&machine(&marks, &joints, "base, knob"));
        assert!(
            told.iter()
                .any(|t| t.starts_with("E0788") && t.contains(says)),
            "{told:#?}"
        );
    }
}

/// A head on two slides, one on the other, along x and y, up to 50 mm each.
fn table(more: &str) -> String {
    let marks = [
        ("x", [0.0; 2], Some(0.0)),
        ("y", [0.0; 2], Some(PI / 2.0)),
        ("c", [0.0; 2], None),
    ];
    let slide = |a: &str, b: &str, m: &str| {
        format!(
            "    let {m}_a = provide({a}.{m}_a, Seat {{ d: 1mm }}, {m});\n    \
             let {m}_b = provide({b}.{m}_b, Seat {{ d: 1.2mm }}, {m});\n    \
             rail({m}_a, {m}_b, 0mm, 50mm);\n"
        )
    };
    let joints = slide("base", "sled", "x")
        + &slide("sled", "head", "y")
        + "    let from = provide(base.from, Seat { d: 1mm }, c);\n    \
           let on = provide(head.on, Seat { d: 1mm }, c);\n"
        + more;
    machine(&marks, &joints, "base, sled, head")
}

// Value: protects=two drives that both move a part leave it open and are both named, one that is
// broken anyway fails, and with one or both stated it is decided by the plane formula;
// fails_when=the order in the source picks a drive, or a stated one is swept.
#[test]
fn two_drives_are_open_until_one_is_stated() {
    let far = |x: f64, y: f64| x.hypot(y);
    let by = |v: f64, by: f64| format!("<= {:.9}mm", v + by);
    let (one, both) = (far(10.0, 50.0), far(10.0, 20.0));
    let at = "(x_a, x_b, 10mm)";
    let more = ask("point_distance(from, on) <= 100mm")
        + &ask("point_distance(from, on) <= 40mm")
        + &ask(&format!(
            "point_distance(from, on, {at}) {}",
            by(one, 0.001)
        ))
        + &ask(&format!(
            "point_distance(from, on, {at}) {}",
            by(one, -0.001)
        ))
        + &ask(&format!(
            "point_distance(from, on, {at}, (y_a, y_b, 20mm)) {}",
            by(both, 2e-5)
        ))
        + &ask(&format!(
            "point_distance(from, on, (y_a, y_b, 20mm), {at}) {}",
            by(both, -2e-5)
        ))
        + &ask("frame_angle(from, on) <= 0.05deg");
    let found = verdicts(&table(&more));
    let want = [Indeterminate, Fail, Pass, Fail, Pass, Fail, Indeterminate];
    assert_eq!(status(&found), want, "{found:#?}");
    let says = &found[0].detail;
    assert!(
        says.contains("rail #0") && says.contains("rail #1"),
        "{says}"
    );
}

// Value: protects=a part that only rests is not held; fails_when=it counts as standing as drawn.
#[test]
fn a_part_that_rests_is_open() {
    let marks = [("o", [0.0; 2], None), ("c", [9.0, 0.0], None)];
    let joints = joint("rest", "base", "lid", "o", "")
        + "    let want = provide(base.want, Seat { d: 1mm }, c);\n    \
           let on = provide(lid.on, Seat { d: 1mm }, c);\n"
        + &ask("point_distance(want, on) <= 0.05mm")
        + &ask("frame_angle(want, on) <= 0.05deg");
    let found = verdicts(&machine(&marks, &joints, "base, lid"));
    assert_eq!(status(&found), [Indeterminate; 2], "{found:#?}");
    assert!(
        found.iter().all(|v| v.detail.contains("rest #0")),
        "{found:#?}"
    );
}

// Value: protects=a parallelogram may go on as one or as a crossed one where all its links lie on
// one line; fails_when=it is followed through there and passes.
#[test]
fn a_parallelogram_is_open_where_it_lies_flat() {
    let l = Carrier {
        low: 0.0,
        gap: 80.0,
        drawn: PI / 2.0,
    };
    let spare = |deg: f64| (PI - home() - PI / 2.0).to_degrees() - deg;
    let src = l.source(&ask("frame_angle(start, c_on) <= 0.05deg"));
    let was = format!("{:.12}deg", spare(2.5));
    assert!(src.contains(&was), "{src}");
    for (to, want) in [(-85.0, Pass), (-100.0, Indeterminate)] {
        let found = verdicts(&src.replace(&was, &format!("{to:.1}deg")));
        assert_eq!(status(&found), [want], "{found:#?}");
    }
}

// Value: protects=a requirement is judged in the assembly that holds its places, and one machine
// that is broken fails beside one that is right; fails_when=another emitted assembly changes a
// verdict or passes for it.
#[test]
fn each_assembly_is_judged_by_itself() {
    let l = Carrier {
        low: 0.0,
        gap: 80.0,
        drawn: home(),
    };
    let src = l.source(&stations());
    let other = "    let tray = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 20mm);\n    \
                 let lid = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 21mm);\n    \
                 glue(provide(tray.g, Seat { d: 1mm }, o), provide(lid.g, Seat { d: 1mm }, o));\n    \
                 emit assembly(tray, lid);\n";
    for two in [
        src.replace("    emit m;\n", &format!("    emit m;\n{other}")),
        src.replace("    emit m;\n", &format!("{other}    emit m;\n")),
    ] {
        let found = verdicts(&two);
        assert_eq!(status(&found), [Pass; 4], "{found:#?}");
        assert!(found[0].detail.contains("not in emit #"), "{found:#?}");
    }
    let build = |gap: f64, name: &str| {
        let body = Carrier { gap, ..l }.source(&stations());
        let body = body.split_once("process fdm;\n").unwrap().1;
        format!(
            "fn {name}() -> Part {{\n{}",
            body.replace("    emit m;\n", "    return m;\n")
        )
    };
    let both = format!(
        "struct Seat {{ d: Length }}\n{}{}fn main() {{\n    process fdm;\n    emit right();\n    \
         emit short();\n}}\n",
        build(80.0, "right"),
        build(79.0, "short")
    );
    let found = verdicts(&both);
    let want = [Pass, Pass, Pass, Pass, Fail, Fail, Fail, Pass];
    assert_eq!(status(&found), want, "{found:#?}");
}

// Value: protects=markers that are turned against each other from the start are told as that;
// fails_when=the machine is blamed for them, or a machine that turns is told it was drawn so.
#[test]
fn markers_that_are_drawn_turned_are_told() {
    let l = Carrier {
        low: 0.0,
        gap: 80.0,
        drawn: home(),
    };
    let turned = "    let flat = provide(base.flat, Seat { d: 1mm }, \
                  rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, 180deg));\n"
        .to_string();
    let more = turned
        + &ask("frame_angle(flat, c_on) <= 0.05deg")
        + &ask("frame_angle(flat, start) <= 0.05deg");
    let found = verdicts(&l.source(&more));
    assert_eq!(status(&found), [Fail; 2], "{found:#?}");
    let hint = "They are 180.0000° apart as drawn: check how the two markers are turned";
    assert!(found.iter().all(|v| v.detail.contains(hint)), "{found:#?}");
    let found = verdicts(&Carrier { gap: 79.0, ..l }.source(&stations()));
    assert!(!found[2].detail.contains("as drawn"), "{found:#?}");
}

// Value: protects=a line whose end is farther out than is measured is told as that;
// fails_when=its two places are called one.
#[test]
fn a_line_that_starts_too_far_out_is_told() {
    let l = Carrier {
        low: 0.0,
        gap: 80.0,
        drawn: home(),
    };
    let far = |x: &str| {
        format!("    let out = provide(base.out, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), {x}, 0mm, 0mm));\n")
            + &ask("backtrack(start, out, c_on) <= 0mm")
    };
    assert_eq!(status(&verdicts(&l.source(&far("99000mm")))), [Pass]);
    let told = errors(&l.source(&far("100001mm")));
    assert!(told.len() == 1 && told[0].starts_with("E0787"), "{told:#?}");
    assert!(told[0].contains("more than 100 m"), "{told:#?}");
}
