//! What a compile says about a pose that the source leaves open, against the closed formulas.

use super::*;
use crate::diag::Diagnostic;

/// Built past a pose that two ways lead on from (`W0773`).
const TWO_WAYS: &str = "W0773";

fn compiled(source: &str) -> (Design, Vec<Diagnostic>) {
    let r = crate::pipeline::compile(source);
    assert!(r.accepted(), "{:#?}\n{source}", r.diagnostics);
    let said = (r.diagnostics.into_iter()).filter(|d| d.code.as_deref() == Some(TWO_WAYS));
    (r.design.expect("a design"), said.collect())
}

/// Where the parts of the last assembly stand.
fn placed(d: &Design) -> Vec<Transform> {
    let solved = crate::assembly::solve(d, &build_graph(d));
    solved.placements.into_iter().flatten().collect()
}

/// The number after `before` in `text`.
fn number(text: &str, before: &str) -> f64 {
    let at = text
        .find(before)
        .unwrap_or_else(|| panic!("no `{before}` in {text}"))
        + before.len();
    let rest = &text[at..];
    let end = rest.find(|c: char| !(c.is_ascii_digit() || "-.".contains(c)));
    rest[..end.unwrap_or(rest.len())].parse().expect("a number")
}

/// A pivot whose two locators stand where their part has them, either way round.
fn pivot_of((a, pin_a): (&str, &str), (b, pin_b): (&str, &str), swap: bool, range: &str) -> String {
    let side = |part: &str, pin: &str, d: &str| {
        format!("provide({part}.{pin}, Seat {{ d: {d}mm }}, {pin})")
    };
    let ((a, pin_a), (b, pin_b)) = match swap {
        true => ((b, pin_b), (a, pin_a)),
        false => ((a, pin_a), (b, pin_b)),
    };
    format!(
        "    pivot({}, {}{range});\n",
        side(a, pin_a, "1"),
        side(b, pin_b, "1.2")
    )
}

/// A four-bar linkage whose rocker is drawn with its pin `by` away from the rod's.
#[derive(Clone, Copy, Debug)]
struct Apart {
    drawn: FourBar,
    by: P,
}

impl Apart {
    fn pins(&self) -> (P, P) {
        let (a, rod) = self.drawn.pose(self.drawn.drawn);
        let far = [
            a[0] + self.drawn.rod * rod.cos(),
            a[1] + self.drawn.rod * rod.sin(),
        ];
        (a, far)
    }

    fn rocker_pin(&self) -> P {
        let (_, b) = self.pins();
        [b[0] + self.by[0], b[1] + self.by[1]]
    }

    /// The joints in the order `order`, each with what `range` gives it.
    fn source(
        &self,
        order: [usize; 4],
        swap: [bool; 4],
        range: impl Fn(usize) -> String,
        more: &str,
    ) -> String {
        let (a, b) = self.pins();
        let held = [
            (("base", "o"), ("crank", "o")),
            (("base", "q"), ("rocker", "q")),
            (("crank", "a"), ("rod", "a")),
            (("rocker", "c"), ("rod", "b")),
        ];
        let joints: String = order
            .iter()
            .map(|&k| pivot_of(held[k].0, held[k].1, swap[k], &range(k)))
            .collect();
        let pins = [
            ("o", [0.0; 2]),
            ("q", [self.drawn.ground, 0.0]),
            ("a", a),
            ("b", b),
            ("c", self.rocker_pin()),
        ];
        machine(&pins, &(joints + more), "base, crank, rod, rocker")
    }
}

/// A linkage whose bars all come to lie in one line at the crank angle `flat` (0 or a half turn).
fn with_a_flat_pose(random: &mut Random, parallel: bool) -> (FourBar, f64) {
    loop {
        let (ground, crank) = (random.between(20.0, 100.0), random.between(10.0, 80.0));
        let rod = if parallel {
            ground
        } else {
            random.between(20.0, 120.0)
        };
        let (rocker, flat) = match parallel || random.sign() > 0.0 {
            true => (crank + rod - ground, 0.0),
            false => (ground + crank - rod, std::f64::consts::PI),
        };
        let drawn = flat + random.between(0.2, 2.6) * random.sign();
        let l = FourBar {
            ground,
            crank,
            rod,
            rocker,
            drawn,
            side: random.sign(),
        };
        let unlike = !parallel && ((ground - rod).abs() < 5.0 || (ground - crank).abs() < 5.0);
        if rocker < 10.0 || unlike || l.margin(drawn, drawn) < 0.02 {
            continue;
        }
        // Drawn as a parallelogram: the rod lies along the ground.
        let line = (-crank * drawn.sin()).atan2(ground - crank * drawn.cos());
        return match parallel {
            true => (
                FourBar {
                    side: -line.signum(),
                    ..l
                },
                flat,
            ),
            false => (l, flat),
        };
    }
}

fn with_at(l: &FourBar, at: f64) -> String {
    let (lo, hi) = (at.to_degrees() - 1.0, at.to_degrees() + 1.0);
    let range = format!(", {lo:.9}deg, {hi:.9}deg, {:.9}deg", at.to_degrees());
    let l = Apart {
        drawn: *l,
        by: [0.0; 2],
    };
    l.source(
        [0, 1, 2, 3],
        [false; 4],
        |k| if k == 0 { range.clone() } else { String::new() },
        "",
    )
}

#[test]
fn a_linkage_built_past_its_flat_pose_is_told_and_one_built_before_it_is_not() {
    // Value: protects=built past the pose with all bars in one line a linkage can stand one of two
    // ways, which is said at the joint with the position, with the value there; built before it, or
    // drawn past it, nothing is said; fails_when=the built pose is one the solver happened to land
    // on and nobody reads that; why_new=the sibling of issue 302; seam=PoseSolution::stop
    let mut random = Random(0x5eed_0773);
    let mut wrong = Vec::new();
    let mut tried = 0;
    for round in 0..rounds(12) {
        let (l, flat) = with_a_flat_pose(&mut random, round % 2 == 0);
        let side = (l.drawn - flat).signum();
        // Both ends close, and nothing but the flat pose lies between them.
        let to = |side: f64, random: &mut Random| flat + side * random.between(0.1, 2.6);
        let (before, past) = (to(side, &mut random), to(-side, &mut random));
        if l.margin(before, before) < 0.02 || l.margin(past, past) < 0.02 {
            continue;
        }
        tried += 1;
        let (_, said) = compiled(&with_at(&l, before - l.drawn));
        if !said.is_empty() {
            wrong.push(format!("before it: {said:?} {l:?}"));
        }
        let source = with_at(&l, past - l.drawn);
        let (d, said) = compiled(&source);
        match &said[..] {
            [one] if one.code.as_deref() == Some(TWO_WAYS) => {
                let parts = number(&one.message, "with this joint close to ");
                let call = &source[one.span.start..one.span.end];
                if (parts - (flat - l.drawn).to_degrees()).abs() > 0.02 || !call.contains("base.o")
                {
                    wrong.push(format!("at {parts} {call}: {} {l:?}", one.message));
                }
            }
            _ => wrong.push(format!("past it: {said:?} {l:?}")),
        }
        // Drawn past it already, on either of the two ways: each gives its own pose.
        let stands = placed(&d);
        let mut poses = Vec::new();
        for way in [1.0, -1.0] {
            let there = FourBar {
                drawn: past - 0.05 * side,
                side: way,
                ..l
            };
            if there.margin(there.drawn, there.drawn) < 0.02 {
                continue;
            }
            let (d, said) = compiled(&with_at(&there, past - there.drawn));
            if !said.is_empty() {
                wrong.push(format!("drawn past it: {said:?} {there:?}"));
            }
            let ([a0, a1], [r0, r1]) = (
                [l.drawn, there.drawn],
                [l, there].map(|l| l.pose(l.drawn).1),
            );
            let rod = placed(&d)[2].rot;
            poses.push((rod[1][0].atan2(rod[0][0]) + r1 - r0, a1 - a0));
        }
        if let [(one, _), (other, _)] = poses[..] {
            let rod = stands[2].rot[1][0].atan2(stands[2].rot[0][0]);
            let apart = |a: f64, b: f64| wrap_angle(a - b).abs();
            if apart(one, other) < 1e-3 || apart(one, rod).min(apart(other, rod)) > 1e-4 {
                wrong.push(format!("the ways {one} and {other}, built {rod}: {l:?}"));
            }
        }
    }
    eprintln!("flat poses: {tried} tried, {} wrong", wrong.len());
    assert!(
        wrong.is_empty(),
        "{} wrong: {:#?}",
        wrong.len(),
        &wrong[..wrong.len().min(6)]
    );
    assert!(tried > rounds(12) / 3);
}

#[test]
fn of_two_linkages_in_one_machine_the_one_that_is_open_is_told_of() {
    // Value: protects=the warnings stand at a joint of the linkage they are about, though the other
    // has a position as well; fails_when=all loops
    // of a machine count as one, or the first `at` of the source is blamed; why_new=both are solved
    // as one system; seam=Leg::drivers_of
    let bars = [
        ("base", "o", "crank"),
        ("base", "q", "rocker"),
        ("crank", "a", "rod"),
        ("rocker", "b", "rod"),
        ("base", "s", "rod2"),
        ("base", "t", "third"),
        ("rod2", "u", "rocker2"),
        ("third", "v", "rocker2"),
    ];
    // Two parallelograms of 50 and 30 mm, 0.2 rad above their flat poses; `apart`: the cranks' far
    // pins of both are that much too far away.
    let source = |turns: [f64; 2], apart: f64| {
        let far = [30.0 * 0.2f64.cos(), 30.0 * 0.2f64.sin()];
        let pins = [
            ("o", [0.0; 2]),
            ("q", [50.0, 0.0]),
            ("a", far),
            ("b", [50.0 + far[0], far[1]]),
            ("s", [0.0, 90.0]),
            ("t", [50.0, 90.0]),
            ("u", [far[0], 90.0 + far[1]]),
            ("v", [50.0 + far[0], 90.0 + far[1]]),
        ];
        let moved = pins.map(|(name, [x, y])| {
            let name = format!("{name}_");
            format!(
                "    let {name} = move(cylinder(1mm, 1mm, datum_z()), {:.9}mm, {y:.9}mm, 0mm);\n",
                x + apart
            )
        });
        let joints: String = (bars.iter())
            .map(|&(a, pin, b)| {
                let range = match pin {
                    "o" | "s" if turns != [0.0; 2] => {
                        let at = turns[usize::from(pin == "s")];
                        format!(", -60deg, 60deg, {at}deg")
                    }
                    _ => String::new(),
                };
                let other = if pin == "b" || pin == "v" {
                    format!("{pin}_")
                } else {
                    pin.to_string()
                };
                pivot_of((a, pin), (b, &other), false, &range)
            })
            .collect();
        machine(
            &pins,
            &(moved.concat() + &joints),
            "base, crank, rod, rocker, rod2, rocker2, third",
        )
    };
    let told = |source: &str| -> Vec<String> {
        let (_, said) = compiled(source);
        let at = |d: &Diagnostic| {
            let call = &source[d.span.start..d.span.end];
            let pin = call.split(['.', ',']).nth(1).unwrap_or_default();
            format!("{} {pin}", d.code.as_deref().unwrap_or_default())
        };
        said.iter().map(at).collect()
    };
    // Flat is 11.459 degrees down.
    assert_eq!(told(&source([-5.0, -30.0], 0.0)), ["W0773 s"]);
    assert_eq!(told(&source([-30.0, -5.0], 0.0)), ["W0773 o"]);
    assert_eq!(told(&source([-5.0, -5.0], 0.0)), [""; 0]);
}
