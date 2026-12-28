//! What a compile says about a pose that the source leaves open, against the closed formulas.

use super::*;
use crate::diag::{Diagnostic, Severity};

/// A drawn apart loop, closed near the drawn pose (`W0776`).
const APART: &str = "W0776";
/// Built past a pose that two ways lead on from (`W0773`).
const TWO_WAYS: &str = "W0773";

fn compiled(source: &str) -> (Design, Vec<Diagnostic>) {
    let r = crate::pipeline::compile(source);
    assert!(r.accepted(), "{:#?}\n{source}", r.diagnostics);
    let said = r.diagnostics.into_iter().filter(|d| {
        let code = d.code.as_deref();
        code == Some(APART) || code == Some(TWO_WAYS)
    });
    (r.design.expect("a design"), said.collect())
}

/// Where the parts of the last assembly stand.
fn placed(d: &Design) -> Vec<Transform> {
    let solved = crate::assembly::solve(d, &build_graph(d));
    solved.placements.into_iter().flatten().collect()
}

/// How far apart two poses put a part (mm, a turn on an arm of 100 mm).
fn between(a: &[Transform], b: &[Transform]) -> f64 {
    assert_eq!(a.len(), b.len());
    let one = |(a, b): (&Transform, &Transform)| {
        let moved = (0..3).map(|i| (a.trans[i] - b.trans[i]).abs());
        let turned = (0..9).map(|k| 100.0 * (a.rot[k / 3][k % 3] - b.rot[k / 3][k % 3]).abs());
        moved.chain(turned).fold(0.0, f64::max)
    };
    a.iter().zip(b).map(one).fold(0.0, f64::max)
}

/// The end of a call that `text` gives to write.
fn repair(text: &str) -> &str {
    let from = text.find("with `").expect("a repair") + 6;
    &text[from..from + text[from..].find('`').expect("its end")]
}

/// `source` with every repair of `said` written in, as an author does it.
fn repaired(source: &str, said: &Diagnostic) -> String {
    let mut all = vec![(said.span, repair(&said.message))];
    all.extend(said.labels.iter().map(|l| (l.span, repair(&l.message))));
    all.sort_by_key(|(span, _)| std::cmp::Reverse(span.end));
    let mut out = source.to_string();
    for (span, end) in all {
        assert_eq!(&source[span.end - 1..span.end], ")");
        out.replace_range(span.end - 1..span.end, end);
    }
    out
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

const ISSUE: &str = r#"struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 45mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1));
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

#[test]
fn a_loop_drawn_apart_is_told_with_a_position_to_paste() {
    // Value: protects=a linkage that is drawn wrong stands where the source does not say, and one
    // warning says so at a joint of it, with the part that moved most, by how much, and the
    // position that keeps this pose; fails_when=the loop solver closes it without a word;
    // why_new=issue 302; seam=unsaid::diagnostics
    let (d, said) = compiled(ISSUE);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert_eq!(one.code.as_deref(), Some(APART));
    assert_eq!(one.severity, Severity::Warning);
    let call = &ISSUE[one.span.start..one.span.end];
    assert!(call.starts_with("pivot(provide(base.pin1"), "{call}");
    // Of the issue: the cranks are turned by 1.45 and 8.12 degrees.
    assert!(one.message.contains("`k2`"), "{}", one.message);
    assert!(
        (number(&one.message, "turned by ").abs() - 8.12).abs() < 0.005,
        "{}",
        one.message
    );
    assert!(
        repair(&one.message).starts_with(", 1deg, 2deg, 1.4"),
        "{}",
        one.message
    );
    assert!(one.labels.is_empty());

    let source = repaired(ISSUE, one);
    let (there, said) = compiled(&source);
    assert!(said.is_empty(), "{said:#?}");
    assert!(between(&placed(&d), &placed(&there)) < 1e-4);
    // Nothing to say of one that is drawn closed.
    let right = ISSUE.replace("45mm, 0mm, -0.5mm", "40mm, 0mm, -0.5mm");
    assert_eq!(compiled(&right).1, []);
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

/// Where a linkage stands: the pins of the crank and of the rod.
type Pins = (P, P);

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

fn length(a: P) -> f64 {
    a[0].hypot(a[1])
}

impl Apart {
    fn pins(&self) -> Pins {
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

    /// The linkage these bars are.
    fn closed(&self) -> FourBar {
        let q = [self.drawn.ground, 0.0];
        FourBar {
            rocker: length(sub(self.rocker_pin(), q)),
            ..self.drawn
        }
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

    /// The furthest a pin of a part is from where it is drawn with the crank turned by `turn`,
    /// and how far the parts at `placed` are from that pose. As it is drawn the rod is on the pin
    /// of the crank, or on that of the rocker (`on_rocker`): of the one that the joints name first.
    fn moved(&self, turn: f64, on_rocker: bool, placed: &[Transform]) -> (f64, f64) {
        let l = self.closed();
        let (a, b) = self.pins();
        let c = self.rocker_pin();
        let q = [l.ground, 0.0];
        let (to_a, rod) = l.pose(l.drawn + turn);
        let to_b = [to_a[0] + l.rod * rod.cos(), to_a[1] + l.rod * rod.sin()];
        let angle = |v: P| v[1].atan2(v[0]);
        let rod_turn = rod - angle(sub(b, a));
        let rocker_turn = angle(sub(to_b, q)) - angle(sub(c, q));
        let off = off(&placed[1], turn, a, to_a)
            .max(super::off(&placed[2], rod_turn, a, to_a))
            .max(super::off(&placed[3], rocker_turn, c, to_b));
        let rod_pins = match on_rocker {
            true => ([a[0] + self.by[0], a[1] + self.by[1]], c),
            false => (a, b),
        };
        let moved = [
            sub(to_a, a),
            sub(to_b, c),
            sub(to_a, rod_pins.0),
            sub(to_b, rod_pins.1),
        ]
        .map(length);
        (moved.into_iter().fold(0.0, f64::max), off)
    }
}

fn shuffled(random: &mut Random) -> [usize; 4] {
    let mut order = [0, 1, 2, 3];
    for k in (1..4).rev() {
        let other = random.between(0.0, (k + 1) as f64) as usize;
        order.swap(k, other.min(k));
    }
    order
}

#[test]
fn a_random_linkage_is_told_exactly_where_it_is_drawn_apart_and_free() {
    // Value: protects=whether a four-bar linkage is told of agrees with two circles cut with each
    // other: moved by more than 1 um, no position, no force; the position it gives keeps the pose;
    // fails_when=a wrong drawing passes in silence, or a right one, a placed one or a loaded one is
    // told of; why_new=issue 302 asks for exactly this line; seam=unsaid::diagnostics
    let mut random = Random(0x5eed_0302);
    let (mut told, mut right, mut placed_by_at, mut loaded) = (0, 0, 0, 0);
    let mut wrong: Vec<String> = Vec::new();
    for round in 0..rounds(24) {
        let l = random_four_bar(&mut random);
        // A third is drawn right, the rest wrong by 0.0005 to 5 mm.
        let by = match round % 3 {
            0 => 0.0,
            _ => 10f64.powf(random.between(-3.3, 0.7)),
        };
        let way = random.between(-3.1, 3.1);
        let l = Apart {
            drawn: l,
            by: [by * way.cos(), by * way.sin()],
        };
        let bars = l.closed();
        // One that closes near the drawn pose, however the crank gives way.
        let near = 4.0 * by / bars.crank;
        if [-near, 0.0, near]
            .iter()
            .any(|t| bars.margin(l.drawn.drawn + t, l.drawn.drawn + t) < 0.05)
        {
            continue;
        }
        let (order, swap) = (shuffled(&mut random), [(); 4].map(|_| random.sign() > 0.0));
        let ranged = random.between(0.0, 5.0) as usize;
        let range = |at: Option<usize>| {
            move |k: usize| match k {
                k if at == Some(k) => ", -20deg, 20deg, 0.5deg".to_string(),
                k if ranged == k => ", -90deg, 90deg".to_string(),
                _ => String::new(),
            }
        };
        let what = format!("{l:?} {order:?} {swap:?} range at {ranged}");
        let source = l.source(order, swap, range(None), "");
        let (d, said) = compiled(&source);
        let stands = placed(&d);
        let turn = stands[1].rot[1][0].atan2(stands[1].rot[0][0]);
        let place = |k: usize| order.iter().position(|&o| o == k);
        let (moved, off) = l.moved(turn, place(1) < place(0), &stands);
        assert!(off < 1e-3, "the pose is {off} off: {what}");
        // On the line itself a test cannot tell, a hair beside it it can.
        if (moved - 1e-3).abs() < 1e-6 {
            continue;
        }
        match (&said[..], moved > 1e-3) {
            ([], false) => right += 1,
            ([one], true) if one.code.as_deref() == Some(APART) && one.labels.is_empty() => {
                told += 1;
                let says = number(&one.message, "moved by ");
                if (says - moved).abs() > 6e-4 {
                    wrong.push(format!("says {says}, moved {moved}: {what}"));
                }
                let (there, said) = compiled(&repaired(&source, one));
                let off = between(&stands, &placed(&there));
                if !said.is_empty() || off > 1e-3 {
                    wrong.push(format!(
                        "repaired is {off} off, {said:?}: {}\n{what}",
                        one.message
                    ));
                }
            }
            _ => wrong.push(format!("moved {moved}, {said:?}: {what}")),
        }
        // A position at any joint of it, and a force that settles it.
        let at = random.between(0.0, 4.0) as usize;
        let source = l.source(order, swap, range(Some(at.min(3))), "");
        match compiled_or_open(&source) {
            Some(said) if said.is_empty() => placed_by_at += 1,
            Some(said) => wrong.push(format!("placed, {said:?}: {what}")),
            None => {}
        }
        let (a, _) = l.pins();
        let along = [a[0] / bars.crank, a[1] / bars.crank];
        let load = format!(
            "    load(provide(crank.pull, Seat {{ d: 1mm }}, a), ({:.6}N, {:.6}N, 0N));\n",
            10.0 * along[0],
            10.0 * along[1]
        );
        match compiled_or_open(&l.source(order, swap, range(None), &load)) {
            Some(said) if said.is_empty() => loaded += 1,
            Some(said) => wrong.push(format!("loaded, {said:?}: {what}")),
            None => {}
        }
    }
    eprintln!(
        "told {told}, right as drawn {right}, placed {placed_by_at}, loaded {loaded}, wrong {}",
        wrong.len()
    );
    assert!(
        wrong.is_empty(),
        "{} wrong: {:#?}",
        wrong.len(),
        &wrong[..wrong.len().min(6)]
    );
    let least = rounds(24) / 8;
    assert!(told > least && right > least && placed_by_at > least && loaded > least);
}

/// What is said of a machine, `None` where it is refused.
fn compiled_or_open(source: &str) -> Option<Vec<Diagnostic>> {
    crate::pipeline::compile(source)
        .accepted()
        .then(|| compiled(source).1)
}

/// Linkages whose bars all come to lie in one line.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Flat {
    Parallel,
    /// A parallelogram with four bars of one length, or by up to 1 mm: on each other in that pose.
    Alike,
    Unlike,
}

/// Such a linkage, and the crank angle it is flat at (0 or a half turn).
fn with_a_flat_pose(random: &mut Random, kind: Flat) -> (FourBar, f64) {
    loop {
        let ground = random.between(20.0, 100.0);
        let crank = match kind {
            Flat::Alike if random.sign() > 0.0 => ground,
            Flat::Alike => ground + 10f64.powf(random.between(-9.0, 0.0)) * random.sign(),
            _ => random.between(10.0, 80.0),
        };
        let rod = match kind {
            Flat::Unlike => random.between(20.0, 120.0),
            _ => ground,
        };
        let (rocker, flat) = match kind != Flat::Unlike || random.sign() > 0.0 {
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
        if rocker < 10.0 || l.margin(drawn, drawn) < 0.02 {
            continue;
        }
        // Drawn as a parallelogram: the rod lies along the ground.
        let line = (-crank * drawn.sin()).atan2(ground - crank * drawn.cos());
        return match kind {
            Flat::Unlike => (l, flat),
            _ => {
                let side = -line.signum();
                (FourBar { side, ..l }, flat)
            }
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
    // ways, which is said at the joint with the position, with the value there, also where bars of
    // one length come to lie on each other; built before it, or drawn past it, nothing is said; fails_when=the built pose is one the solver happened to land
    // on and nobody reads that; why_new=the sibling of issue 302; seam=PoseSolution::stop
    let mut random = Random(0x5eed_0773);
    let mut wrong = Vec::new();
    let mut tried = 0;
    for round in 0..rounds(12) {
        let kind = [Flat::Parallel, Flat::Alike, Flat::Unlike][round % 3];
        let (l, flat) = with_a_flat_pose(&mut random, kind);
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
                let parts = number(&one.message, "close to ");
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
fn a_linkage_is_told_of_only_where_its_way_to_the_position_is_not_one() {
    // Value: protects=a linkage with a position anywhere its bars reach without a doubt has nothing
    // to say, and one whose bars would have to come apart on the way is told of; fails_when=a long
    // way counts as a doubtful one, or a pose behind a gap as reached; why_new=the pose behind a gap
    // was taken in silence; seam=Leg::parting
    let mut random = Random(0x5eed_0428);
    let (mut free, mut behind, mut wrong) = (0, 0, Vec::new());
    for _ in 0..rounds(40) {
        let l = random_four_bar(&mut random);
        let by = random.between(*l.turning().start(), *l.turning().end());
        let (way, end) = (
            l.margin(l.drawn, l.drawn + by),
            l.margin(l.drawn + by, l.drawn + by),
        );
        let Some(said) = compiled_or_open(&with_at(&l, by)) else {
            assert!(way < 1e-6, "refused: {l:?} by {by}");
            continue;
        };
        match (way, &said[..]) {
            (0.01.., []) => free += 1,
            (..-0.01, [one]) if one.code.as_deref() == Some(TWO_WAYS) => behind += 1,
            (-0.01..0.01, _) => {}
            _ => wrong.push(format!("way {way} end {end} {said:?} {l:?} by {by}")),
        }
    }
    eprintln!(
        "a position: {free} reached, {behind} behind a gap, {} wrong",
        wrong.len()
    );
    assert!(
        wrong.is_empty(),
        "{} wrong: {:#?}",
        wrong.len(),
        &wrong[..wrong.len().min(6)]
    );
    assert!(free > rounds(40) / 8 && behind > 0);
}

/// A crank `o`-`a` whose pin carries two bars to `p` on the base, drawn apart by 0.3 mm at their
/// joint, and what `held` holds it with.
fn two_bars_on_a_crank(held: &str, parts: &str) -> String {
    let joints = pivot("base", "crank", "o", "")
        + held
        + &pivot_of(("crank", "a"), ("rod2", "a"), false, "")
        + &pivot("base", "rocker2", "p", "")
        + &pivot_of(("rod2", "d"), ("rocker2", "e"), false, "");
    let pins = [
        ("o", [0.0; 2]),
        ("a", [30.0, 0.0]),
        ("q", [50.0, 0.0]),
        ("r", [40.0, 0.0]),
        ("b", [70.0, 0.0]),
        ("p", [60.0, 40.0]),
        ("d", [30.0, 40.0]),
        ("e", [30.3, 40.0]),
    ];
    machine(&pins, &joints, parts)
}

#[test]
fn bars_in_one_line_move_only_where_they_do() {
    // Value: protects=a loop that closes where its equations lose rank is told of if it moves
    // there, and not for the lost rank alone; fails_when=the rank decides: a rigid frame with two
    // bars in one line reads as movable, or a parallelogram in its flat pose as rigid;
    // why_new=the decision to issue 302; seam=Leg::goes_on
    let (d, said) = compiled(&two_bars_on_a_crank("", "base, crank, rod2, rocker2"));
    assert_eq!(said.len(), 1, "{said:#?}");
    assert!(
        placed(&d)[3].trans[1].abs() > 1e-3,
        "the bars are moved to close"
    );

    // The crank and a rod of 20 mm in one line between two pins 50 mm apart.
    let rod = pivot("crank", "rod", "a", "") + &pivot("base", "rod", "q", "");
    let (d, said) = compiled(&two_bars_on_a_crank(
        &rod,
        "base, crank, rod, rod2, rocker2",
    ));
    assert!(placed(&d)[1].rot[1][0].abs() < 1e-3, "the frame stands");
    assert!(
        placed(&d)[4].trans[1].abs() > 1e-3,
        "the bars are moved to close"
    );
    assert_eq!(said, []);

    // The crank with a parallelogram, all its bars in one line: it can turn.
    let bars = pivot("crank", "rod", "a", "")
        + &pivot("rod", "third", "b", "")
        + &pivot("base", "third", "r", "");
    let (_, said) = compiled(&two_bars_on_a_crank(
        &bars,
        "base, crank, rod, rod2, rocker2, third",
    ));
    assert_eq!(said.len(), 1, "{said:#?}");
}

#[test]
fn a_free_motion_that_closing_the_loop_does_not_use_is_not_told_of() {
    // Value: protects=a part set down on a support, one on a round guide, and a frame that is moved
    // to close and can only slide as a whole along its pins have nothing for the author to say;
    // fails_when=the free motions of the whole machine are counted; why_new=the decision to issue
    // 302; seam=unsaid::diagnostics
    let l = Apart {
        drawn: FourBar {
            ground: 60.0,
            crank: 30.0,
            rod: 50.0,
            rocker: 40.0,
            drawn: 1.0,
            side: 1.0,
        },
        by: [0.2, 0.0],
    };
    let ([a, b], c) = (<[P; 2]>::from(l.pins()), l.rocker_pin());
    let pins = [
        ("o", [0.0; 2]),
        ("q", [60.0, 0.0]),
        ("a", a),
        ("b", b),
        ("c", c),
        ("s", [80.0, 50.0]),
    ];
    // The linkage held by a third loop: the rocker's pin on a bar to the base as well.
    let frame = pivot("base", "crank", "o", "")
        + &pivot("crank", "rod", "a", "")
        + &pivot_of(("base", "q"), ("rocker", "q"), false, "")
        + &pivot_of(("rod", "b"), ("rocker", "c"), false, "")
        + &pivot("base", "rod2", "s", "")
        + &pivot_of(("rod2", "b"), ("rod", "b"), false, "").replace("rod.b", "rod.b2");
    // What stands beside it, free in every way it may be.
    let beside = "    rest(provide(base.table, Seat { d: 1mm }, s), provide(third.foot, Seat { d: 1mm }, s));\n";
    let guide = "    slide(provide(base.table, Seat { d: 1mm }, s), provide(third.foot, Seat { d: 1.2mm }, s), -5mm, 5mm);\n";
    for more in ["", beside, guide] {
        let parts = "base, crank, rod, rocker, rod2".to_string()
            + if more.is_empty() { "" } else { ", third" };
        let (d, said) = compiled(&machine(&pins, &(frame.clone() + more), &parts));
        assert!(
            placed(&d)[3].trans[1].abs() > 1e-3,
            "the frame is moved to close"
        );
        assert_eq!(said, [], "{more}");
    }
    // The frame between two rails along its pins: it slides along them as a whole.
    let lifted = rail(("base", "o"), ("third", "o"), "")
        + &rail(("base", "q"), ("rocker2", "q"), "")
        + &pivot("third", "crank", "o", "")
        + &pivot("crank", "rod", "a", "")
        + &pivot("rocker2", "rocker", "q", "")
        + &pivot_of(("rod", "b"), ("rocker", "c"), false, "")
        + &pivot("rocker2", "rod2", "s", "")
        + &pivot_of(("rod2", "b"), ("rod", "b"), false, "").replace("rod.b", "rod.b2");
    let parts = "base, crank, rod, rocker, rod2, rocker2, third";
    let (d, said) = compiled(&machine(&pins, &lifted, parts));
    assert!(
        placed(&d)[1].rot[1][0].abs() > 1e-4,
        "the frame is moved to close"
    );
    assert_eq!(said, []);
}

#[test]
fn a_round_pin_that_turns_in_its_bores_is_no_motion_and_no_place_for_a_position() {
    // Value: protects=with a pin of its own at a joint, the turn of that pin does not make a frame
    // movable, and the position goes to a joint that places the parts; fails_when=every free
    // coordinate counts: a rigid frame is told of, or the repair holds the pin and leaves the
    // linkage; why_new=the free motions were counted by the joints; seam=Leg::held_by
    let l = Apart {
        drawn: FourBar {
            ground: 60.0,
            crank: 30.0,
            rod: 50.0,
            rocker: 40.0,
            drawn: 1.0,
            side: 1.0,
        },
        by: [0.2, 0.1],
    };
    let (a, b) = l.pins();
    let pins = [
        ("o", [0.0; 2]),
        ("q", [60.0, 0.0]),
        ("a", a),
        ("b", b),
        ("c", l.rocker_pin()),
    ];
    // The pin `third` turns in the base and in the crank.
    let on_pin = pivot("base", "third", "o", "")
        + &pivot("third", "crank", "o", "").replace("third.o_a", "third.o_c");
    let rest = pivot("base", "rocker", "q", "")
        + &pivot("crank", "rod", "a", "")
        + &pivot_of(("rod", "b"), ("rocker", "c"), false, "");
    let source = machine(
        &pins,
        &(on_pin.clone() + &rest),
        "base, crank, rod, rocker, third",
    );
    let (d, said) = compiled(&source);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert!(one.labels.is_empty(), "{one:#?}");
    assert!(
        source[one.span.start..].starts_with("pivot(provide(base.q_a"),
        "{one:?}"
    );
    let (there, said) = compiled(&repaired(&source, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d)[1..4], &placed(&there)[1..4]) < 1e-4);

    // Crank and rocker on one pin between them, no rod: a triangle.
    let frame = on_pin
        + &pivot("base", "rocker", "q", "")
        + &pivot_of(("crank", "b"), ("rocker", "c"), false, "");
    let (d, said) = compiled(&machine(&pins, &frame, "base, crank, rocker, third"));
    assert!(placed(&d)[1].rot[1][0].abs() > 1e-4, "it is moved to close");
    assert_eq!(said, []);

    // Every joint on a pin of its own: a linkage needs the pin held in both its parts, and bars in
    // one line that only seem to give way are still a frame.
    let free = every_joint_on_a_pin(&two_bars_on_a_crank("", "base, crank, rod2, rocker2"));
    let (d, said) = compiled(&free);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    let (there, said) = compiled(&repaired(&free, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d)[..4], &placed(&there)[..4]) < 1e-3);
    let rod = pivot("crank", "rod", "a", "") + &pivot("base", "rod", "q", "");
    let frame = two_bars_on_a_crank(&rod, "base, crank, rod, rod2, rocker2");
    let (d, said) = compiled(&every_joint_on_a_pin(&frame));
    assert!(placed(&d)[1].rot[1][0].abs() < 1e-3, "the frame stands");
    assert_eq!(said, []);
}

/// `source` with a round part between the two parts of every pivot, which turns in both.
fn every_joint_on_a_pin(source: &str) -> String {
    let (mut out, mut names) = (String::new(), String::new());
    for (k, line) in source.lines().enumerate() {
        if let Some((a, b)) = (line.trim().strip_prefix("pivot("))
            .and_then(|l| l.strip_suffix(");"))
            .and_then(|l| l.split_once("), "))
        {
            let on = a.rsplit(", ").next().expect("a locator");
            out += &format!("    let pin{k} = move(box(4mm, 4mm, 1mm), 0mm, 0mm, {k}mm);\n");
            out += &format!("    pivot({a}), provide(pin{k}.out, Seat {{ d: 1.2mm }}, {on}));\n");
            out += &format!("    pivot(provide(pin{k}.in_, Seat {{ d: 1mm }}, {on}), {b});\n");
            names += &format!(", pin{k}");
        } else if line.contains("= assembly(") {
            out += &line.replace(");", &format!("{names});\n"));
        } else {
            out += &format!("{line}\n");
        }
    }
    out
}

#[test]
fn a_loop_with_a_guide_is_told_of_at_the_guide_and_one_with_two_motions_at_two_joints() {
    // Value: protects=a joint that has its range takes a position alone, so it is asked before a
    // pivot that turns freely; a loop with two motions needs two positions, and with both of them
    // the pose is the same; fails_when=the repair does not compile, or half a position is given for
    // a whole one; why_new=the text is to be pasted; seam=unsaid::diagnostics
    let l = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 1.0,
        side: 1.0,
    };
    // The slider's pin 0.4 mm too far.
    let source = l.source().replace(
        &pivot("rod", "rocker", "b", ""),
        &pivot_of(("rod", "b"), ("rocker", "c"), false, ""),
    );
    let (x, _) = l.slider(1.0);
    let pin = format!(
        "    let c = move(cylinder(1mm, 1mm, datum_z()), {:.12}mm, 0mm, 0mm);\n",
        x + 0.4
    );
    let source = source.replace("    let base =", &(pin + "    let base ="));
    let (d, said) = compiled(&source);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert!(source[one.span.start..].starts_with("slide("), "{one:?}");
    let end = repair(&one.message);
    assert!(
        end.ends_with("mm)") && end.matches(',').count() == 1,
        "{end}"
    );
    let (there, said) = compiled(&repaired(&source, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d), &placed(&there)) < 1e-4);

    // Five bars: base, two cranks, two rods.
    let pins = [
        ("o", [0.0; 2]),
        ("q", [60.0, 0.0]),
        ("a", [-10.0, 25.0]),
        ("b", [72.0, 22.0]),
        ("c", [28.0, 50.0]),
        ("e", [29.0, 50.5]),
    ];
    let joints = pivot("base", "crank", "o", "")
        + &pivot("base", "rocker", "q", "")
        + &pivot("crank", "rod", "a", "")
        + &pivot("rocker", "rod2", "b", "")
        + &pivot_of(("rod", "c"), ("rod2", "e"), false, "");
    let source = machine(&pins, &joints, "base, crank, rod, rocker, rod2");
    let (d, said) = compiled(&source);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert_eq!(one.labels.len(), 1, "{one:#?}");
    let (there, said) = compiled(&repaired(&source, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d), &placed(&there)) < 1e-4);
}

#[test]
fn of_two_linkages_in_one_machine_the_one_that_is_open_is_told_of() {
    // Value: protects=the warnings stand at a joint of the linkage they are about, though the other
    // has a position as well, and two linkages drawn apart are two warnings; fails_when=all loops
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
    assert_eq!(told(&source([0.0; 2], 0.2)), ["W0776 o", "W0776 s"]);
}

#[test]
fn a_linkage_in_two_deliverables_is_told_of_once() {
    // Value: protects=one linkage, one warning, however many emitted assemblies hold it, and none
    // for a machine that is built and not emitted; fails_when=every graph that is solved says it
    // again; why_new=check solves one graph for each deliverable; seam=pipeline::run_semantic_phases
    let stand = "    let stand = box(200mm, 200mm, 5mm);\n    \
                 rest(provide(stand.top, Pin { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 50mm, 50mm, 5mm)),\n         \
                 provide(base.foot, Pin { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, -3mm)));\n";
    let two = ISSUE.replace(
        "    emit linkage;\n",
        &format!("{stand}    let whole = assembly(stand, base, k1, k2, koppel);\n    emit linkage;\n    emit whole;\n"),
    );
    let (_, said) = compiled(&two);
    assert_eq!(said.len(), 1, "{said:#?}");
}

#[test]
fn a_force_beside_a_loop_does_not_place_it() {
    // Value: protects=a force that settles another part of the machine says nothing about a loop it
    // does not reach, which is told of as without it; fails_when=one load anywhere silences every
    // loop; why_new=the force balance settles whole machines; seam=PoseSolution::neutral
    let way = |name: &str, turn: &str, x: f64| {
        format!(
            "    let {name} = move(rotate(cylinder(1mm, 1mm, datum_z()), {turn}), {x}mm, 0mm, 0mm);\n"
        )
    };
    let rail = |a: &str, on_a: &str, b: &str, on_b: &str| {
        format!(
            "    rail(provide({a}.{on_a}, Seat {{ d: 1mm }}, {on_a}), \
             provide({b}.{on_b}, Seat {{ d: 1mm }}, {on_b}), -9mm, 9mm);\n"
        )
    };
    // Three rails in one plane, along x, y and between: a wedge that is drawn 0.3 mm apart.
    let joints = way("east", "0, 1, 0, 90deg", 0.0)
        + &way("north", "1, 0, 0, -90deg", 0.0)
        + &way("slope", "1, 1, 0, 90deg", 0.0)
        + &way("beside", "1, 1, 0, 90deg", 0.3)
        + &rail("base", "east", "crank", "east")
        + &rail("base", "north", "rocker", "north")
        + &rail("crank", "slope", "rocker", "beside");
    let load = |part: &str, pin: &str| {
        format!("    load(provide({part}.pull, Seat {{ d: 1mm }}, {pin}), (0N, 10N, 0N));\n")
    };
    let arm = pivot("base", "third", "s", "") + &load("third", "t");
    let pins = [("s", [90.0, 0.0]), ("t", [90.0, 20.0])];
    let source = |more: &str, parts: &str| machine(&pins, &(joints.clone() + more), parts);
    let (d, alone) = compiled(&source("", "base, crank, rocker"));
    assert_eq!(alone.len(), 1, "{:?}", placed(&d));
    let (loaded, said) = compiled(&source(&arm, "base, crank, rocker, third"));
    assert_eq!(said.len(), 1, "{said:#?}");
    assert_eq!(repair(&said[0].message), repair(&alone[0].message));
    assert!(between(&placed(&d), &placed(&loaded)[..3]) < 1e-6);
}

/// A round locator `name` at `[x, 0, z]`, its axis turned by `turn` from +Z.
fn way(name: &str, turn: &str, x: f64, z: f64) -> String {
    let pin = "cylinder(1mm, 1mm, datum_z())";
    let pin = match turn {
        "" => pin.to_string(),
        turn => format!("rotate({pin}, {turn})"),
    };
    format!("    let {name} = move({pin}, {x}mm, 0mm, {z}mm);\n")
}

/// A keyed rail between two locators, with 9 mm either way unless `range` says other.
fn rail((a, on_a): (&str, &str), (b, on_b): (&str, &str), range: &str) -> String {
    let range = if range.is_empty() { "-9mm, 9mm" } else { range };
    format!(
        "    rail(provide({a}.{on_a}, Seat {{ d: 1mm }}, {on_a}), \
         provide({b}.{on_b}, Seat {{ d: 1mm }}, {on_b}), {range});\n"
    )
}

/// Guides along +Z from the base to `crank` and `rocker`, joined by one along +X whose seat on
/// `rocker` is `apart` mm too high: `crank - rocker = apart` closes it.
fn two_guides(apart: f64, crank: &str, rocker: &str) -> String {
    let locators = way("left", "", 0.0, 0.0)
        + &way("right", "", 20.0, 0.0)
        + &way("east", "0, 1, 0, 90deg", 0.0, 0.0)
        + &way("high", "0, 1, 0, 90deg", 0.0, apart);
    locators
        + &rail(("base", "left"), ("crank", "left"), crank)
        + &rail(("base", "right"), ("rocker", "right"), rocker)
        + &rail(("crank", "east"), ("rocker", "high"), "")
}

#[test]
fn a_loop_whose_only_free_joints_stayed_where_they_are_drawn_is_told_of() {
    // Value: protects=a loop that is drawn apart and can move is told of though closing it moved
    // none of the joints that are free; fails_when=only joints that were moved can get the
    // position; why_new=second model, point 1; seam=Leg::held_by
    let locators = way("east", "0, 1, 0, 90deg", 0.0, 0.0)
        + &way("up", "", 20.0, 0.0)
        + &way("top", "", 0.0, 0.0)
        + &way("aside", "", 0.3, 0.0);
    let joints = locators
        + &rail(("base", "east"), ("crank", "east"), "")
        + &rail(("base", "up"), ("rocker", "up"), "")
        + &rail(("crank", "top"), ("rocker", "aside"), "");
    let source = machine(&[], &joints, "base, crank, rocker");
    let (d, said) = compiled(&source);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert_eq!(repair(&one.message), ", 0mm)", "{}", one.message);
    assert!(source[one.span.start..].starts_with("rail(provide(base.up"));
    let (there, said) = compiled(&repaired(&source, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d), &placed(&there)) < 1e-4);
}

#[test]
fn a_loop_that_two_stops_lock_is_not_told_of() {
    // Value: protects=a loop that no joint can move without one passing its stop has one pose and
    // nothing to say; fails_when=the tried motion closes the loop with a joint outside its range;
    // why_new=second model, point 2; seam=Leg::goes_on
    let source = machine(
        &[],
        &two_guides(0.3, "-9mm, 0.15mm", "-0.15mm, 9mm"),
        "base, crank, rocker",
    );
    assert_eq!(compiled(&source).1, []);
    // With 1 mm of room it moves, and is told of.
    let source = machine(
        &[],
        &two_guides(0.3, "-9mm, 1.15mm", "-0.15mm, 9mm"),
        "base, crank, rocker",
    );
    assert_eq!(compiled(&source).1.len(), 1);
}

#[test]
fn a_pasted_position_has_the_digits_that_keep_the_other_joints_in_their_ranges() {
    // Value: protects=the position to paste gives the pose without an error where another joint
    // stands at the very end of its range; fails_when=six decimals round it past the stop;
    // why_new=second model, point 3; seam=Leg::drawn_apart
    let source = machine(
        &[],
        &two_guides(0.3000008, "", "-0.1500005mm, 9mm"),
        "base, crank, rocker",
    );
    let (d, said) = compiled(&source);
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    assert_eq!(repair(&one.message), ", 0.1500004mm)");
    let pasted = crate::pipeline::compile(&repaired(&source, one));
    assert!(pasted.accepted(), "{:#?}", pasted.diagnostics);
    let (there, said) = compiled(&repaired(&source, one));
    assert_eq!(said, []);
    assert!(between(&placed(&d), &placed(&there)) < 1e-4);
}

#[test]
fn a_call_that_makes_joints_with_different_positions_is_not_given_one() {
    // Value: protects=the text does not tell to edit a call in a function where the edit would move
    // another joint the same call makes; fails_when=the end of the call is given to paste;
    // why_new=second model, point 4; seam=Leg::drawn_apart
    let source = |second: f64| {
        let body = two_guides(0.0, "", "").replace(
            "let high = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 0mm, 0mm);",
            "let high = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 0mm, apart);",
        );
        let parts: String = ["base", "crank", "rocker"]
            .iter()
            .map(|n| format!("    let {n} = box(4mm, 4mm, 1mm);\n"))
            .collect();
        format!(
            "struct Seat {{ d: Length }}\nfn guides(apart: Length) -> Part {{\n{parts}{body}    \
             return assembly(base, crank, rocker);\n}}\nfn main() {{\n    process fdm;\n    \
             emit guides(0.3mm);\n    emit guides({second}mm);\n}}\n"
        )
    };
    let (_, said) = compiled(&source(0.0));
    let [one] = &said[..] else {
        panic!("{said:#?}")
    };
    let text = &one.message;
    assert!(!text.contains("end this call with"), "{text}");
    assert!(text.contains("which makes 2 joints"), "{text}");
    assert!(text.contains("parameter of the function"), "{text}");
    assert!(text.contains("0.15mm"), "{text}");
    // Two that need the same position get it from the one edit.
    let (_, said) = compiled(&source(0.3));
    assert!(!said.is_empty());
    assert!(said
        .iter()
        .all(|d| d.message.contains("end this call with")));
}

#[test]
fn what_the_loops_feel_is_worked_out_once_for_all_of_them() {
    // Value: protects=the work of looking at many independent loops grows with their number as the
    // joints do, not as joints times loops; fails_when=each loop asks every joint again;
    // why_new=second model, point 5; seam=Leg::linkage_of
    let loops = 20;
    let mut source = String::from("struct Seat { d: Length }\nfn main() {\n    process fdm;\n");
    let mut parts = vec!["base".to_string()];
    source += "    let base = box(4mm, 4mm, 1mm);\n";
    for i in 0..loops {
        let x = 20.0 * f64::from(i);
        let [e, n, s, a, b] = ["e", "n", "s", "a", "b"].map(|name| format!("{name}{i}"));
        source += &way(&e, "0, 1, 0, 90deg", x, 0.0);
        source += &way(&n, "1, 0, 0, -90deg", x, 0.0);
        source += &way(&s, "1, 1, 0, 90deg", x, 0.0);
        source +=
            &format!("    let {a} = box(4mm, 4mm, 1mm);\n    let {b} = box(4mm, 4mm, 1mm);\n");
        source += &rail(("base", &e), (&a, &e), "");
        source += &rail(("base", &n), (&b, &n), "");
        source += &rail((&a, &s), (&b, &s), "");
        parts.extend([a, b]);
    }
    source += &format!(
        "    let m = assembly({});\n    emit m;\n}}\n",
        parts.join(", ")
    );
    FELT_BY.with(|n| n.set(0));
    assert_eq!(compiled(&source).1, []);
    let asked = FELT_BY.with(std::cell::Cell::get);
    // Two joints of each loop have a part that they move; a few askings each is what it takes.
    assert!(asked <= 8 * 2 * loops as usize, "{asked}");
}
