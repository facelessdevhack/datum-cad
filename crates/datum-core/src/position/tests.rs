//! The proven places against closed formulas: the true pose is never outside of what is proven,
//! whatever the linkage looks like, and what is called shown is so.

use super::*;
use crate::assembly::build_graph;
use std::f64::consts::{PI, TAU};

type P = [f64; 2];

fn design_of(src: &str) -> Design {
    let r = crate::pipeline::compile(src);
    assert!(r.accepted(), "{:#?}\n{src}", r.diagnostics);
    r.design.expect("a design")
}

struct Random(u64);

impl Random {
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        lo + (hi - lo) * (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn sign(&mut self) -> f64 {
        if self.between(0.0, 1.0) < 0.5 {
            1.0
        } else {
            -1.0
        }
    }
}

/// How many random linkages of a kind are tried (more: `DATUM_LINKAGES=1000`).
fn rounds(few: usize) -> usize {
    let more = std::env::var("DATUM_LINKAGES").ok();
    more.and_then(|n| n.parse().ok()).unwrap_or(few)
}

/// Markers of a machine as it is drawn: a name, a place in the plane, and the turn of its Z (rad,
/// `None`: straight up).
type Mark = (&'static str, P, Option<f64>);

/// A machine of small boxes named as in `parts`, held by `joints` at `marks`.
fn machine(marks: &[Mark], joints: &str, parts: &str) -> String {
    let mark = |(name, [x, y], lies): &Mark| {
        let body = match lies {
            None => "cylinder(1mm, 1mm, datum_z())".to_string(),
            Some(a) => format!(
                "rotate(cylinder(1mm, 1mm, datum_z()), {:.17}, {:.17}, 0, 90deg)",
                -a.sin(),
                a.cos()
            ),
        };
        format!("    let {name} = move({body}, {x:.12}mm, {y:.12}mm, 0mm);\n")
    };
    let marks: String = marks.iter().map(mark).collect();
    let bodies: String = (parts.split(", ").enumerate())
        .map(|(k, n)| format!("    let {n} = move(box(4mm, 4mm, 1mm), 0mm, 0mm, {k}mm);\n"))
        .collect();
    format!(
        "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n{marks}{bodies}{joints}\
         \x20   let m = assembly({parts});\n    emit m;\n}}\n"
    )
}

/// `kind(a, b)` at marker `at`, with what comes behind the two sides.
fn joint(kind: &str, a: &str, b: &str, at: &str, more: &str) -> String {
    format!(
        "    {kind}(provide({a}.{at}_a, Seat {{ d: 1mm }}, {at}), \
         provide({b}.{at}_b, Seat {{ d: 1.2mm }}, {at}){more});\n"
    )
}

/// A linkage with a closed formula: where its undriven joints stand and how its members lie.
trait Truth: std::fmt::Debug {
    fn source(&self) -> String;
    /// The joint that is driven.
    fn drive(&self) -> usize;
    /// The coordinate of every joint with the drive at `t`, turns not unwound; `None`: no pose.
    fn joints(&self, t: f64) -> Option<Vec<f64>>;
    /// The place and turn of member 2, which no pivot holds to the ground, moved from as drawn.
    fn coupler(&self, t: f64) -> Option<(P, f64, P)>;
}

#[derive(Clone, Copy, Debug)]
struct FourBar {
    ground: f64,
    crank: f64,
    rod: f64,
    rocker: f64,
    drawn: f64,
    side: f64,
}

impl FourBar {
    /// The rod's and the rocker's direction with the crank at the angle `a`.
    fn pose(&self, a: f64) -> Option<(P, f64, f64)> {
        let pin = [self.crank * a.cos(), self.crank * a.sin()];
        let to = [self.ground - pin[0], -pin[1]];
        let line = to[0].hypot(to[1]);
        let cos = (self.rod.powi(2) + line.powi(2) - self.rocker.powi(2)) / (2.0 * self.rod * line);
        if cos.abs() > 1.0 {
            return None;
        }
        let rod = to[1].atan2(to[0]) + self.side * cos.acos();
        let far = [pin[0] + self.rod * rod.cos(), pin[1] + self.rod * rod.sin()];
        Some((pin, rod, far[1].atan2(far[0] - self.ground)))
    }
}

impl Truth for FourBar {
    fn source(&self) -> String {
        let (pin, rod, _) = self.pose(self.drawn).expect("a pose as drawn");
        let far = [pin[0] + self.rod * rod.cos(), pin[1] + self.rod * rod.sin()];
        let marks = [
            ("o", [0.0; 2], None),
            ("q", [self.ground, 0.0], None),
            ("a", pin, None),
            ("b", far, None),
        ];
        let joints = joint("pivot", "base", "crank", "o", "")
            + &joint("pivot", "base", "rocker", "q", "")
            + &joint("pivot", "crank", "rod", "a", "")
            + &joint("pivot", "rocker", "rod", "b", "");
        machine(&marks, &joints, "base, crank, rod, rocker")
    }

    fn drive(&self) -> usize {
        0
    }

    fn joints(&self, t: f64) -> Option<Vec<f64>> {
        let (_, rod0, rocker0) = self.pose(self.drawn)?;
        let (_, rod, rocker) = self.pose(self.drawn + t)?;
        let (rod, rocker) = (rod - rod0, rocker - rocker0);
        Some(vec![t, rocker, rod - t, rod - rocker])
    }

    fn coupler(&self, t: f64) -> Option<(P, f64, P)> {
        let (pin0, rod0, _) = self.pose(self.drawn)?;
        let (pin, rod, _) = self.pose(self.drawn + t)?;
        Some((pin, rod - rod0, pin0))
    }
}

/// A crank, a rod and a slider on the line `y = off`, driven by the crank or by the slider.
#[derive(Clone, Copy, Debug)]
struct SliderCrank {
    crank: f64,
    rod: f64,
    off: f64,
    drawn: f64,
    side: f64,
    by_slider: bool,
    keyed: bool,
}

impl SliderCrank {
    fn slider(&self, a: f64) -> Option<f64> {
        let rise = self.off - self.crank * a.sin();
        let run = self.rod.powi(2) - rise.powi(2);
        (run >= 0.0).then(|| self.crank * a.cos() + self.side * run.sqrt())
    }

    /// The crank angle with the slider at `x`, on the side of the line to the slider's pin that it
    /// is drawn on.
    fn turned(&self, x: f64) -> Option<f64> {
        let line = x.hypot(self.off);
        let cos =
            (self.crank.powi(2) + line.powi(2) - self.rod.powi(2)) / (2.0 * self.crank * line);
        let to = self.off.atan2(x);
        let x0 = self.slider(self.drawn)?;
        let bent = (self.drawn - self.off.atan2(x0)).sin().signum();
        (cos.abs() <= 1.0).then(|| to + bent * cos.acos())
    }

    /// Crank angle, slider and rod direction with the drive at `t`.
    fn pose(&self, t: f64) -> Option<(f64, f64, f64)> {
        let (a, x) = if self.by_slider {
            let x = self.slider(self.drawn)? + t;
            (self.turned(x)?, x)
        } else {
            let a = self.drawn + t;
            (a, self.slider(a)?)
        };
        let rod = (self.off - self.crank * a.sin()).atan2(x - self.crank * a.cos());
        Some((a, x, rod))
    }
}

impl Truth for SliderCrank {
    fn source(&self) -> String {
        let (a, x, _) = self.pose(0.0).expect("a pose as drawn");
        let pin = [self.crank * a.cos(), self.crank * a.sin()];
        let marks = [
            ("o", [0.0; 2], None),
            ("a", pin, None),
            ("b", [x, self.off], None),
            ("s", [x, self.off], Some(0.0)),
        ];
        let kind = if self.keyed { "rail" } else { "slide" };
        let joints = joint("pivot", "base", "crank", "o", "")
            + &joint(kind, "base", "block", "s", ", -9999mm, 9999mm")
            + &joint("pivot", "crank", "rod", "a", "")
            + &joint("pivot", "block", "rod", "b", "");
        machine(&marks, &joints, "base, crank, rod, block")
    }

    fn drive(&self) -> usize {
        usize::from(self.by_slider)
    }

    fn joints(&self, t: f64) -> Option<Vec<f64>> {
        let (a0, x0, rod0) = self.pose(0.0)?;
        let (a, x, rod) = self.pose(t)?;
        Some(vec![a - a0, x - x0, rod - rod0 - (a - a0), rod - rod0])
    }

    fn coupler(&self, t: f64) -> Option<(P, f64, P)> {
        let (a0, _, rod0) = self.pose(0.0)?;
        let (a, _, rod) = self.pose(t)?;
        let pin = |a: f64| [self.crank * a.cos(), self.crank * a.sin()];
        Some((pin(a), rod - rod0, pin(a0)))
    }
}

/// The turn next to `near` that is `x` but for whole turns.
fn unwound(x: f64, near: f64) -> f64 {
    x + TAU * ((near - x) / TAU).round()
}

#[derive(Default, Debug)]
struct Tally {
    ways: usize,
    whole: usize,
    turned_back: usize,
    undecided: Vec<(Why, f64)>,
    tight: usize,
    solved: Vec<usize>,
    seconds: f64,
    others: [f64; 3],
    outside: Vec<String>,
}

impl Tally {
    fn wrong(&mut self, l: &dyn Truth, what: String) {
        self.outside.push(format!("{what}: {l:?}"));
    }

    fn checked(mut self, what: &str) -> Tally {
        self.solved.sort_unstable();
        let (n, s) = (self.solved.len(), &self.solved);
        let least = (self.undecided.iter()).fold((0, 0, 0), |(c, l, o), (w, _)| match w {
            Why::Close => (c + 1, l, o),
            Why::Loose(_) => (c, l + 1, o),
            _ => (c, l, o + 1),
        });
        eprintln!(
            "{what}: {} ways, whole {}, turned back {}, undecided {} (close, loose, other: \
             {least:?}), tight {} of {n}, solved median {} most {}, outside {}, proving took {:.3} s {:?}",
            self.ways,
            self.whole,
            self.turned_back,
            self.undecided.len(),
            self.tight,
            s.get(n / 2).copied().unwrap_or(0),
            s.last().copied().unwrap_or(0),
            self.outside.len(),
            self.seconds,
            self.others
        );
        assert!(
            self.outside.is_empty(),
            "{} outside: {:#?}",
            self.outside.len(),
            &self.outside[..self.outside.len().min(5)]
        );
        self
    }
}

const NEAR: f64 = 1e-9;

/// Prove the way of `l` over `range` and hold everything that is proven against the formula.
fn hold(l: &dyn Truth, range: (f64, f64), tally: &mut Tally, random: &mut Random) {
    let clock = std::time::Instant::now();
    let design = design_of(&l.source());
    let graph = build_graph(&design);
    tally.others[0] += clock.elapsed().as_secs_f64();
    tally.ways += 1;
    let clock = std::time::Instant::now();
    let way = Way::prove(&design, &graph, (l.drive(), range), &[], &[(0, 2)], 20_000);
    tally.seconds += clock.elapsed().as_secs_f64();
    let mut way = match way {
        Ok(way) => way,
        Err(stop) => {
            tally.undecided.push((stop.why, 0.0));
            return;
        }
    };
    let t = way.machine.size();
    // Every joint on every piece, unwound from the drawn pose on.
    for up in [false, true] {
        let mut last = vec![0.0; 4];
        let list: Vec<&Piece> = if up {
            way.pieces.iter().filter(|p| p.b.t() > 0.0).collect()
        } else {
            (way.pieces.iter().rev()).filter(|p| p.a.t() < 0.0).collect()
        };
        for p in list {
            for k in 0..=10 {
                let k = if up { k } else { 10 - k };
                let x = f64::from(k) / 10.0;
                let on = |i: usize| p.a.z[i] + x * (p.b.z[i] - p.a.z[i]);
                if p.by != t {
                    continue;
                }
                let Some(truth) = l.joints(on(t)) else {
                    tally.wrong(l, format!("no pose at {}", on(t)));
                    return;
                };
                for i in 0..t {
                    let j = way.machine.unknown(i).expect("an unknown").joint;
                    // A slide's turn comes behind its travel, or alone where that is driven.
                    let before = i.checked_sub(1).and_then(|i| way.machine.unknown(i));
                    if j == l.drive() || before.map(|u| u.joint) == Some(j) {
                        if on(i).abs() > p.off[i] {
                            tally.wrong(l, format!("joint {j} turns by {}", on(i)));
                        }
                        continue;
                    }
                    let turns = design.mech_joints[j].kind.is_angular();
                    let want = if turns { unwound(truth[j], last[j]) } else { truth[j] };
                    last[j] = want;
                    let off = (want - on(i)).abs();
                    // What the formula itself rounds, and the drawing in 12 digits.
                    if off > p.off[i] + NEAR {
                        let why = format!("joint {j} at {}: {off:e} > {:e}", on(t), p.off[i]);
                        tally.wrong(l, why);
                        return;
                    }
                }
            }
        }
    }
    if way.solved() > 1500 && std::env::var("DATUM_LINKAGES").is_ok() {
        eprintln!("{} solved: {l:?} {range:?}", way.solved());
    }
    let (lo, hi) = way.covers().expect("a way");
    for (stop, end, to) in [(way.low, lo, range.0), (way.high, hi, range.1)] {
        let Some(stop) = stop else {
            tally.whole += 1;
            if end != to {
                tally.wrong(l, format!("whole, but {end} is not {to}"));
            }
            continue;
        };
        if !stop.shown {
            tally.undecided.push((stop.why, stop.after));
            if std::env::var("DATUM_LINKAGES").is_ok() {
                eprintln!("{stop:?} of {to}, {} pieces: {l:?}", way.pieces.len());
            }
            continue;
        }
        tally.turned_back += 1;
        let past = stop.before + (to - end).signum() * 1e-6;
        if stop.why != Why::TurnsBack || l.joints(past).is_some() || (stop.before - end).abs() > 1e-4
        {
            tally.wrong(l, format!("{stop:?} is no end"));
        }
    }
    // Two places: distance and angle over a part of the way, against the formula.
    let at = |random: &mut Random| -> P { [random.between(-60.0, 60.0), random.between(-60.0, 60.0)] };
    let (g, m) = (at(random), at(random));
    let place = |member: usize, [x, y]: P| Place {
        member,
        frame: Transform::translation(x, y, 0.0),
    };
    let mut window = (random.between(lo, hi), random.between(lo, hi));
    if window.0 > window.1 {
        window = (window.1, window.0);
    }
    if hi - lo < 1e-3 {
        return;
    }
    let (a, b) = (place(0, g), place(2, m));
    let good = |e: &Extent| {
        e.least.seen - e.least.bound <= 0.05 && e.greatest.bound - e.greatest.seen <= 0.05
    };
    let near = |e: &Extent| {
        let far = 0.05_f64.to_radians();
        e.least.seen - e.least.bound <= far && e.greatest.bound - e.greatest.seen <= far
    };
    let distance = way.distance(&a, &b, window, good).expect("a distance");
    let angle = way.angle(&a, &b, window, near).expect("an angle");
    tally.others[1] += clock.elapsed().as_secs_f64();
    tally.tight += usize::from(good(&distance) && near(&angle));
    tally.solved.push(way.solved());
    let line = [random.between(-1.0, 1.0), random.between(-1.0, 1.0), 0.0];
    let known = |t: &Travel| t.back.1 - t.back.0 <= 0.05 && t.on.1 - t.on.0 <= 0.05;
    let travel = way.travel(&a, &b, line, window, known);
    let travel = travel.expect("a travel");
    tally.others[2] += clock.elapsed().as_secs_f64();
    let size = line[0].hypot(line[1]);
    let (mut most, mut least, mut back, mut on) = (f64::MIN, f64::MAX, 0.0_f64, 0.0_f64);
    for k in 0..=400 {
        let t = window.0 + (window.1 - window.0) * f64::from(k) / 400.0;
        let Some((pin, turn, pin0)) = l.coupler(t) else {
            tally.wrong(l, format!("no pose at {t}"));
            return;
        };
        let (s, c) = turn.sin_cos();
        let arm = [m[0] - pin0[0], m[1] - pin0[1]];
        let to = [
            pin[0] + c * arm[0] - s * arm[1] - g[0],
            pin[1] + s * arm[0] + c * arm[1] - g[1],
        ];
        let d = to[0].hypot(to[1]);
        let turned = unwound(turn, 0.0).abs();
        if d < distance.least.bound - NEAR || d > distance.greatest.bound + NEAR {
            tally.wrong(l, format!("distance {d} at {t}: {distance:?}"));
        }
        if turned < angle.least.bound - NEAR || turned > angle.greatest.bound + NEAR {
            tally.wrong(l, format!("angle {turned} at {t}: {angle:?}"));
        }
        let x = (to[0] * line[0] + to[1] * line[1]) / size;
        (most, least) = (most.max(x), least.min(x));
        (back, on) = (back.max(most - x), on.max(x - least));
    }
    if back > travel.back.1 + NEAR || on > travel.on.1 + NEAR {
        tally.wrong(l, format!("back {back}, on {on}: {travel:?}"));
    }
    // 400 looks miss little of a smooth way.
    if back < travel.back.0 - 0.05 || on < travel.on.0 - 0.05 {
        tally.wrong(l, format!("seen {travel:?}, but back {back}, on {on}"));
    }
}

fn random_four_bar(random: &mut Random, small: f64) -> FourBar {
    loop {
        let l = FourBar {
            ground: random.between(20.0, 100.0),
            crank: random.between(5.0, 100.0) * small,
            rod: random.between(20.0, 120.0),
            rocker: random.between(20.0, 120.0) * small,
            drawn: random.between(-3.1, 3.1),
            side: random.sign(),
        };
        if l.pose(l.drawn).is_some() {
            return l;
        }
    }
}

#[test]
fn a_four_bar_is_where_the_formula_says() {
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    let mut tally = Tally::default();
    for _ in 0..rounds(40) {
        let l = random_four_bar(&mut random, 1.0);
        let range = (random.between(-PI, 0.0), random.between(0.0, PI));
        hold(&l, range, &mut tally, &mut random);
    }
    tally.checked("four-bar");
}

#[test]
fn a_slider_crank_is_where_the_formula_says() {
    let mut random = Random(0x2545_f491_4f6c_dd1d);
    let mut tally = Tally::default();
    for k in 0..rounds(40) {
        let l = loop {
            let l = SliderCrank {
                crank: random.between(5.0, 60.0),
                rod: random.between(10.0, 150.0),
                off: random.between(-30.0, 30.0),
                drawn: random.between(-3.1, 3.1),
                side: random.sign(),
                by_slider: k % 2 == 1,
                keyed: random.sign() > 0.0,
            };
            if l.pose(0.0).is_some() {
                break l;
            }
        };
        let far = if l.by_slider { l.crank } else { PI };
        let range = (random.between(-far, 0.0), random.between(0.0, far));
        hold(&l, range, &mut tally, &mut random);
    }
    tally.checked("slider-crank");
}

#[test]
fn debug_machines() {
    let read = |f: &str| std::fs::read_to_string(format!("{}/tmp/agent-usable/ev/{f}", std::env::var("HOME").unwrap())).unwrap();
    let carrier = design_of(&read("open/carry-datum/transfer.datum"));
    let gripper = design_of(&read("quality/grip-datum/gripper.datum"));
    let deg = 1f64.to_radians();
    let place = |member, x, y, z| Place { member, frame: Transform::translation(x, y, z) };
    for (d, range, pairs) in [
        (&carrier, (-2.5 * deg, 133.26 * deg), vec![(place(0, -45.0, 0.0, 32.0), place(3, -45.0, 0.0, 32.0))]),
        (&gripper, (0.0, 25.0), vec![(place(0, 10.0, 0.0, 24.0), place(3, 10.0, 0.0, 24.0)), (place(0, -10.0, 0.0, 24.0), place(2, -10.0, 0.0, 24.0))]),
    ] {
        let graph = build_graph(d);
        for (a, b) in pairs {
            let clock = std::time::Instant::now();
            let mut way = Way::prove(d, &graph, (0, range), &[], &[(a.member, b.member)], 20_000).unwrap_or_else(|s| panic!("{s:?}"));
            let t0 = clock.elapsed();
            eprintln!("way {:?} {:?} {:?} gap {:e} solved {} pieces {} unknowns {} equations {} in {t0:?}", way.covers(), way.low, way.high, way.gap(), way.solved(), way.pieces.len(), way.machine.size(), way.machine.equations());
            let loads: Vec<String> = way.pieces.iter().step_by(12).map(|p| format!("{:.2}/{:.4}", p.load, p.b.t() - p.a.t())).collect();
            eprintln!("{loads:?}");
            let f = 0.05 * deg;
            let angle = way.angle(&a, &b, range, |e| e.greatest.bound - e.greatest.seen <= f);
            eprintln!("angle {angle:?} solved {} in {:?}", way.solved(), clock.elapsed());
            let distance = way.distance(&a, &b, range, |e| e.greatest.bound - e.greatest.seen <= 0.05 && e.least.seen - e.least.bound <= 0.05);
            eprintln!("distance {distance:?} solved {} in {:?}", way.solved(), clock.elapsed());
            let end = way.distance(&a, &b, (range.1, range.1), |_| false);
            eprintln!("at the end {end:?} solved {}", way.solved());
            let line = if a.frame.trans[0] < 0.0 && b.member == 2 { [-1.0, 0.0, 0.0] } else { [1.0, 0.0, 0.0] };
            let travel = way.travel(&a, &b, line, range, |t| t.back.1 <= 0.0);
            eprintln!("travel {travel:?} solved {} in {:?}", way.solved(), clock.elapsed());
        }
    }
}
