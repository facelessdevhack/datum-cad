//! The proven places against closed formulas: the true pose is never outside of what is proven,
//! whatever the linkage looks like, and what is called shown is so.

use super::*;
use crate::assembly::build_graph;
use std::f64::consts::{PI, TAU};

mod edges;
mod holds;
mod machines;
mod spatial;
mod stated;
mod whole;
mod words;

type P = [f64; 2];

fn design_of(src: &str) -> Design {
    let r = crate::pipeline::compile(src);
    assert!(r.accepted(), "{:#?}\n{src}", r.diagnostics);
    r.design.expect("a design")
}

pub(crate) struct Random(pub(crate) u64);

impl Random {
    pub(crate) fn between(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        lo + (hi - lo) * (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    pub(crate) fn sign(&mut self) -> f64 {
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
    let way = Way::prove(&design, &graph, (l.drive(), range), &[], 20_000);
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
        let mut last = [0.0; 4];
        let list: Vec<&Piece> = if up {
            way.pieces.iter().filter(|p| p.b.t() > 0.0).collect()
        } else {
            (way.pieces.iter().rev())
                .filter(|p| p.a.t() < 0.0)
                .collect()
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
                for (i, &wide) in p.off.iter().enumerate().take(t) {
                    let j = way.machine.unknown(i).expect("an unknown").joint;
                    // A slide's turn comes behind its travel, or alone where that is driven.
                    let before = i.checked_sub(1).and_then(|i| way.machine.unknown(i));
                    if j == l.drive() || before.map(|u| u.joint) == Some(j) {
                        if on(i).abs() > wide {
                            tally.wrong(l, format!("joint {j} turns by {}", on(i)));
                        }
                        continue;
                    }
                    let turns = design.mech_joints[j].kind.is_angular();
                    let want = if turns {
                        unwound(truth[j], last[j])
                    } else {
                        truth[j]
                    };
                    last[j] = want;
                    let off = (want - on(i)).abs();
                    // What the formula itself rounds, and the drawing in 12 digits.
                    if off > wide + NEAR {
                        let why = format!("joint {j} at {}: {off:e} > {wide:e}", on(t));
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
    // Drawn at the very end of its way, between two ends.
    let Some((lo, hi)) = way.covers() else {
        for stop in [way.low, way.high].map(|s| s.expect("an end")) {
            tally.turned_back += usize::from(stop.shown);
            if !stop.shown {
                tally.undecided.push((stop.why, 0.0));
            }
        }
        return;
    };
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
        if stop.why != Why::TurnsBack
            || l.joints(past).is_some()
            || (stop.before - end).abs() > 1e-4
        {
            tally.wrong(l, format!("{stop:?} is no end"));
        }
    }
    // Two places: distance and angle over a part of the way, against the formula.
    let at =
        |random: &mut Random| -> P { [random.between(-60.0, 60.0), random.between(-60.0, 60.0)] };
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
    let distance = match way.distance(&a, &b, window, good) {
        Ok(distance) => distance,
        // The window ends where the drive turns back.
        Err(why) => {
            tally.undecided.push((why, window.0));
            return;
        }
    };
    let angle = way.angle(&a, &b, window, near).expect("an angle");
    tally.others[1] += clock.elapsed().as_secs_f64();
    tally.tight += usize::from(good(&distance) && near(&angle));
    tally.solved.push(way.solved());
    let (s, c) = random.between(-PI, PI).sin_cos();
    let line = [c, s, 0.0];
    let known = |t: &Travel| t.back.1 - t.back.0 <= 0.05 && t.on.1 - t.on.0 <= 0.05;
    let travel = way.travel(&a, &b, line, window, known);
    let travel = travel.expect("a travel");
    tally.others[2] += clock.elapsed().as_secs_f64();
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
        let x = to[0] * line[0] + to[1] * line[1];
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

// Value: protects=the true pose, distance, angle and travel of random four-bars are inside of what is proven, and an end that is shown is one; fails_when=an enclosure misses the formula, the other branch is taken or an end is made up; why_new=no proof between solved positions existed; seam=none; no_claim=how tight the bounds are is only printed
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

// Value: protects=the same for slider-cranks driven by either end, on a keyed and on a round slide whose turn is an unknown; fails_when=as for the four-bar, or a travel is taken for a turn; why_new=as for the four-bar; seam=none; no_claim=as for the four-bar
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

/// Bars and blocks by the pins they share: `(kind, a, b, marker, what comes behind)`.
fn linkage(marks: &[Mark], joints: &[(&str, &str, &str, &str, &str)], parts: &str) -> Design {
    let joints: String = (joints.iter())
        .map(|(kind, a, b, at, more)| joint(kind, a, b, at, more))
        .collect();
    design_of(&machine(marks, &joints, parts))
}

fn prove<'a>(
    d: &'a Design,
    drive: (usize, (f64, f64)),
    held: &[(usize, f64)],
) -> Result<Way<'a>, Stop> {
    Way::prove(d, &build_graph(d), drive, held, 4000)
}

fn at(member: usize, x: f64, y: f64) -> Place {
    Place {
        member,
        frame: Transform::translation(x, y, 0.0),
    }
}

const DEG: f64 = PI / 180.0;

// Value: protects=a crank pin on a straight guide closes at both ends of its way and is up to 11.7 mm open in between: the way stops where it opens, shown; fails_when=the equation left over is assumed to hold or only looked at in the solved positions; why_new=two attempts passed this machine; seam=none; no_claim=nothing about a gap below 1 um
#[test]
fn a_loop_that_is_open_between_two_closed_poses_is_not_passed() {
    for (crank, from, by) in [(20.0, 60.0 * DEG, 60.0 * DEG), (30.0, -0.4, 0.8)] {
        let pin = [crank * from.cos(), crank * from.sin()];
        let marks = [
            ("o", [0.0; 2], None),
            ("a", pin, None),
            ("s", pin, Some(0.0)),
        ];
        for sides in [("block", "crank"), ("crank", "block")] {
            let joints = [
                ("pivot", "base", "crank", "o", ""),
                ("rail", "base", "block", "s", ", -99mm, 99mm"),
                ("pivot", sides.0, sides.1, "a", ""),
            ];
            let d = linkage(&marks, &joints, "base, crank, block");
            let way = prove(&d, (0, (0.0, by)), &[]).expect("closed as drawn");
            let stop = way.high.expect("an end");
            assert!(matches!(stop.why, Why::Open(_)) && stop.shown, "{stop:?}");
            assert!(stop.before < 2e-3, "{stop:?}");
        }
    }
}

// Value: protects=where two ways meet or part the proof ends undecided, for equal bars, for bars of 0.1 and 1000 mm and at a stretched pose, and a range that bars one of them decides; fails_when=a way across the flat pose is called the only one, or the ranged slider-crank is given up; why_new=a small singular value was dropped here before; seam=none; no_claim=does not follow both ways
#[test]
fn two_ways_are_never_taken_for_one() {
    for (long, short, from) in [(40.0, 30.0, -20.0), (1000.0, 0.1, -3.5), (40.0, 30.0, 0.0)] {
        let l = FourBar {
            ground: long,
            crank: short,
            rod: long,
            rocker: short,
            drawn: from * DEG,
            side: -1.0,
        };
        let d = design_of(&l.source());
        match prove(&d, (0, (0.0, 30.0 * DEG)), &[]) {
            Ok(way) => {
                let stop = way.high.expect("an end");
                let undecided = matches!(stop.why, Why::Close | Why::OutOfWork);
                assert!(undecided && !stop.shown, "{l:?}: {stop:?}");
                assert!(stop.after < -l.drawn, "{stop:?}");
            }
            Err(stop) => assert!(from == 0.0 && !stop.shown, "{l:?}: {stop:?}"),
        }
    }
    // Stretched out, driven by the slider; the crank's range leaves one elbow.
    let stretched = |crank: &str, slide: f64| {
        let marks = [
            ("o", [0.0; 2], None),
            ("a", [20.0, 0.0], None),
            ("b", [70.0, 0.0], None),
            ("s", [70.0, 0.0], Some(0.0)),
        ];
        let joints = [
            ("rail", "base", "block", "s", ", -200mm, 9mm"),
            ("pivot", "base", "crank", "o", crank),
            ("pivot", "crank", "rod", "a", ""),
            ("pivot", "block", "rod", "b", ""),
        ];
        let d = linkage(&marks, &joints, "base, crank, rod, block");
        let way = prove(&d, (0, (slide, 1.0)), &[]).expect("closed as drawn");
        (way.low, way.high, way.covers())
    };
    let (low, high, _) = stretched("", -160.0);
    let (low, high) = (low.expect("an end"), high.expect("an end"));
    assert!(low.why == Why::TwoWays && !low.shown, "{low:?}");
    assert!(high.why == Why::TurnsBack && high.shown && high.before < 1e-3);
    let (low, _, covers) = stretched(", 0deg, 30deg", -3.0);
    assert_eq!((low, covers.map(|c| c.0)), (None, Some(-3.0)));
    // At 30 degrees the slider has gone 3.6897 mm.
    let (low, ..) = stretched(", 0deg, 30deg", -5.0);
    let low = low.expect("an end");
    let gone = 70.0 - (20.0 * (30.0 * DEG).cos() + (2500.0_f64 - 100.0).sqrt());
    assert!(matches!(low.why, Why::PastRange(1)) && low.shown, "{low:?}");
    assert!(
        -low.after <= gone + 1e-6 && -low.before >= gone - 1e-6 && -low.before <= gone + 1e-4,
        "{low:?}"
    );
    // A toggle of 10 and 20 mm on an arm of 1000 mm.
    let marks = [
        ("o", [0.0; 2], None),
        ("a", [1000.0, 0.0], None),
        ("b", [1000.0, 10.0], None),
        ("q", [1000.0, 30.0], None),
    ];
    let joints = [
        ("pivot", "base", "crank", "o", ""),
        ("pivot", "crank", "rod", "a", ""),
        ("pivot", "rod", "rocker", "b", ""),
        ("pivot", "base", "rocker", "q", ""),
    ];
    let d = linkage(&marks, &joints, "base, crank, rod, rocker");
    let way = prove(&d, (0, (-1e-4, 1e-4)), &[]).expect("closed as drawn");
    let (low, high) = (way.low.expect("an end"), way.high.expect("an end"));
    assert!(
        low.why == Why::TurnsBack && low.shown && !high.shown,
        "{low:?} {high:?}"
    );
}

// Value: protects=bars of very different length, several full turns, and a range whose far end is the pose as drawn a turn on are followed the way the drive goes; fails_when=a small arm is dropped, or an angle is wrapped; why_new=each of the three failed in a solver that follows by samples; seam=none; no_claim=none
#[test]
fn small_bars_and_full_turns_are_followed() {
    let (mut tally, mut random) = (Tally::default(), Random(77));
    let l = |ground, crank, rod, rocker, drawn, side| FourBar {
        ground,
        crank,
        rod,
        rocker,
        drawn,
        side,
    };
    let small = l(8000.0, 0.08, 8000.0, 0.1, PI / 2.0, 1.0);
    hold(&small, (-PI / 2.0, 0.0), &mut tally, &mut random);
    let turning = l(50.0, 10.0, 45.0, 30.0, 0.3, 1.0);
    hold(&turning, (-TAU, 2.0 * TAU), &mut tally, &mut random);
    assert_eq!(tally.whole, 4, "{tally:?}");
    let folded = SliderCrank {
        crank: 30.0,
        rod: 20.0,
        off: 0.0,
        drawn: 0.0,
        side: 1.0,
        by_slider: false,
        keyed: true,
    };
    hold(&folded, (0.0, TAU), &mut tally, &mut random);
    assert_eq!((tally.whole, tally.turned_back), (5, 1), "{tally:?}");
    tally.checked("small bars and full turns");
}

/// Three equal cranks under one bar, the last `more` longer: one equation more than it takes.
fn three_cranks(more: f64) -> Design {
    let a = 60.0 * DEG;
    let pin = |x: f64, r: f64| [x + r * a.cos(), r * a.sin()];
    let marks = [
        ("o", [0.0; 2], None),
        ("p", [30.0, 0.0], None),
        ("q", [80.0, 0.0], None),
        ("a", pin(0.0, 50.0), None),
        ("b", pin(30.0, 50.0), None),
        ("c", pin(80.0, 50.0 + more), None),
    ];
    let joints = [
        ("pivot", "base", "crank", "o", ""),
        ("pivot", "base", "second", "p", ""),
        ("pivot", "base", "third", "q", ""),
        ("pivot", "crank", "bar", "a", ""),
        ("pivot", "second", "bar", "b", ""),
        ("pivot", "third", "bar", "c", ""),
    ];
    linkage(&marks, &joints, "base, crank, bar, second, third")
}

// Value: protects=an equation more than unknowns is shown to hold all along where it does and the way ends where it does not, with a bar 0.1 mm too long; fails_when=the rows left over are not measured, or a machine with a third equal crank is refused; why_new=a least-squares step sees neither; seam=none; no_claim=the gap is bounded to 1 um, not to 0
#[test]
fn one_equation_more_than_unknowns_is_checked() {
    let d = three_cranks(0.0);
    let mut way = prove(&d, (0, (0.0, 1.0)), &[]).expect("closed as drawn");
    assert_eq!((way.low, way.high), (None, None));
    let good = |e: &Extent| e.greatest.bound <= 0.05 * DEG;
    let turned = way.angle(&at(0, 0.0, 0.0), &at(2, 0.0, 0.0), (0.0, 1.0), good);
    assert!(good(&turned.expect("an angle")));
    let d = three_cranks(0.1);
    let stop = prove(&d, (0, (0.0, 1.0)), &[])
        .expect("closed as drawn")
        .high;
    assert!(
        stop.is_some_and(|s| matches!(s.why, Why::Open(_))),
        "{stop:?}"
    );
}

// Value: protects=what no loop decides is named and never given a place: a five-bar with one drive, a pin that can spin between two bars, a part on a free pivot; what such a joint does not move is still decided; fails_when=a least-norm step stands in for a decision, or a free pin makes the whole machine undecided; why_new=equal ranks were taken for one way; seam=none; no_claim=slides without ends are not looked at
#[test]
fn what_is_free_is_named() {
    let marks = [
        ("o", [0.0; 2], None),
        ("a", [0.0, 20.0], None),
        ("b", [30.0, 45.0], None),
        ("c", [60.0, 25.0], None),
        ("q", [60.0, 0.0], None),
    ];
    let joints = [
        ("pivot", "base", "crank", "o", ""),
        ("pivot", "crank", "rod", "a", ""),
        ("pivot", "rod", "bar", "b", ""),
        ("pivot", "bar", "rocker", "c", ""),
        ("pivot", "base", "rocker", "q", ""),
    ];
    let d = linkage(&marks, &joints, "base, crank, rod, bar, rocker");
    let stop = prove(&d, (0, (0.0, 0.1)), &[]).map(|_| ());
    assert!(
        matches!(stop, Err(s) if matches!(s.why, Why::Loose(_)) && !s.shown),
        "{stop:?}"
    );
    let marks = [
        ("o", [0.0; 2], None),
        ("a", [0.0, 20.0], None),
        ("c", [60.0, 25.0], None),
        ("q", [60.0, 0.0], None),
        ("k", [-50.0, 0.0], None),
    ];
    let joints = [
        ("pivot", "base", "crank", "o", ""),
        ("pivot", "crank", "pin", "a", ""),
        ("pivot", "pin", "rod", "a", ""),
        ("pivot", "rocker", "rod", "c", ""),
        ("pivot", "base", "rocker", "q", ""),
        ("pivot", "base", "knob", "k", ""),
    ];
    let source = {
        let joints: String = (joints.iter().enumerate())
            .map(|(k, (kind, a, b, at, more))| {
                joint(kind, a, b, at, more)
                    .replace("_a,", &format!("_a{k},"))
                    .replace("_b,", &format!("_b{k},"))
            })
            .collect();
        machine(&marks, &joints, "base, crank, pin, rod, rocker, knob")
    };
    let d = design_of(&source);
    let graph = build_graph(&d);
    let way = Way::prove(&d, &graph, (0, (0.0, 0.5)), &[], 4000);
    let mut way = way.expect("a way");
    assert_eq!((way.low, way.high), (None, None));
    let (whole, any) = ((0.0, 0.5), |_: &Extent| true);
    let o = at(0, 0.0, 0.0);
    let on_pin = way
        .distance(&o, &at(2, 0.0, 20.0), whole, |e| e.greatest.bound < 20.0001)
        .expect("on its line");
    assert!((on_pin.greatest.bound - 20.0).abs() < 1e-4, "{on_pin:?}");
    let beside = way.distance(&o, &at(2, 1.0, 20.0), whole, any);
    assert!(matches!(beside, Err(Why::Loose(_))), "{beside:?}");
    let turned = way.angle(&o, &at(2, 0.0, 20.0), whole, any);
    assert!(matches!(turned, Err(Why::Loose(_))), "{turned:?}");
    assert!(way.angle(&o, &at(3, 0.0, 20.0), whole, any).is_ok());
    assert!(way.distance(&o, &at(5, -50.0, 0.0), whole, any).is_ok());
    let knob = way.distance(&o, &at(5, -50.0, 1.0), whole, any);
    assert_eq!(knob, Err(Why::Loose(5)));
}

// Value: protects=the other drives stand where they are held, reached from the drawing, and the way starts there; fails_when=a held drive is left at 0 or its loop is not followed to its value; why_new=as above; seam=none; no_claim=one held drive only
#[test]
fn other_drives_are_held() {
    let marks = [("s", [0.0; 2], Some(0.0)), ("o", [10.0, 0.0], None)];
    let joints = [
        ("rail", "base", "stage", "s", ", 0mm, 9mm"),
        ("pivot", "stage", "arm", "o", ", 0deg, 90deg"),
    ];
    let d = linkage(&marks, &joints, "base, stage, arm");
    let mut way = prove(&d, (1, (0.0, PI / 2.0)), &[(0, 5.0)]).expect("a way");
    let end = way.distance(
        &at(0, 0.0, 0.0),
        &at(2, 30.0, 0.0),
        (PI / 2.0, PI / 2.0),
        |_| true,
    );
    let (end, want) = (end.expect("a distance"), 15.0_f64.hypot(20.0));
    assert!((end.greatest.seen - want).abs() < 2e-5 && (end.least.bound - want).abs() < 2e-5);
}

// Value: protects=a carriage on a curved path is never given a place, whatever is driven; fails_when=a path is taken for a straight rail; why_new=a follower that leaves and comes back between samples passed before; seam=none; no_claim=no bound for paths exists
#[test]
fn a_path_is_not_treated() {
    let d = design_of(include_str!("../../../../examples/path_rail_drive.datum"));
    let graph = build_graph(&d);
    let j = (d.mech_joints.iter())
        .position(|m| matches!(m.kind, crate::ir::MechKind::PathRail { .. }))
        .expect("a path");
    let edge = (graph.edges.iter())
        .find(|e| d.connectors[e.connector].kind.mech_joint() == Some(j))
        .expect("its edge");
    for drive in 0..d.mech_joints.len() {
        // A path in no loop does not hold up the others, but nothing is said of what it carries.
        match Way::prove(&d, &graph, (drive, (0.0, 1.0)), &[], 99) {
            Err(s) => assert!(s.why == Why::Untreated(j) && !s.shown, "{s:?}"),
            Ok(mut way) => {
                let told = way.distance(
                    &at(edge.a, 0.0, 0.0),
                    &at(edge.b, 0.0, 0.0),
                    (0.0, 1.0),
                    |_| true,
                );
                assert!(drive != j && told == Err(Why::Untreated(j)), "{told:?}");
            }
        }
    }
}
