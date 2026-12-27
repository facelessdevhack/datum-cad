//! Linkages solved by the compiler against their closed formulas: from any pose they are drawn
//! in, at any driver value, the pose is the one they get to without being taken apart.

use super::*;
use crate::assembly::{build_graph, walk_with, AssemblyGraph};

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

/// A machine whose pins stand at `pins` as it is drawn, the parts held by `joints`.
fn machine(pins: &[(&str, P)], joints: &str, parts: &str) -> String {
    let pin = |(name, [x, y]): &(&str, P)| {
        format!(
            "    let {name} = move(cylinder(1mm, 1mm, datum_z()), {x:.12}mm, {y:.12}mm, 0mm);\n"
        )
    };
    let pins: String = pins.iter().map(pin).collect();
    let names = ["base", "crank", "rod", "rocker"];
    let bodies: String = (names.iter().enumerate())
        .filter(|(_, n)| parts.contains(*n))
        .map(|(k, n)| format!("    let {n} = move(box(4mm, 4mm, 1mm), 0mm, 0mm, {k}mm);\n"))
        .collect();
    format!(
        "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n{pins}{bodies}{joints}\
         \x20   let m = assembly({parts});\n    emit m;\n}}\n"
    )
}

fn pivot(a: &str, b: &str, pin: &str, range: &str) -> String {
    format!(
        "    pivot(provide({a}.{pin}_a, Seat {{ d: 1mm }}, {pin}), \
         provide({b}.{pin}_b, Seat {{ d: 1.2mm }}, {pin}){range});\n"
    )
}

/// A four-bar linkage: ground pins `O` and `[ground, 0]`, crank, rod and rocker, drawn with the
/// crank at `drawn` (rad) and the rod on `side` of the line from the crank's pin to the second
/// ground pin.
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
    /// The cosine of the angle between the rod and that line; past ±1 there is no pose.
    fn cosine(&self, angle: f64) -> f64 {
        let to = [
            self.ground - self.crank * angle.cos(),
            self.crank * angle.sin(),
        ];
        let line = to[0].hypot(to[1]);
        (self.rod.powi(2) + line.powi(2) - self.rocker.powi(2)) / (2.0 * self.rod * line)
    }

    /// The crank's pin and the direction of the rod at the crank angle `angle`.
    fn pose(&self, angle: f64) -> (P, f64) {
        let pin = [self.crank * angle.cos(), self.crank * angle.sin()];
        let line = (-pin[1]).atan2(self.ground - pin[0]);
        let open = self.cosine(angle).clamp(-1.0, 1.0).acos();
        (pin, line + self.side * open)
    }

    /// How near the rod and the rocker come to lying in one line between two crank angles: the
    /// least of `1 - |cosine|`, below 0 where the linkage does not close. The line from the
    /// crank's pin is longest and shortest at whole half turns, and nothing else is extreme.
    fn margin(&self, a: f64, b: f64) -> f64 {
        let half = std::f64::consts::PI;
        let (lo, hi) = (a.min(b), a.max(b));
        let ends = (-3..=3)
            .map(|k| f64::from(k) * half)
            .filter(|x| (lo..=hi).contains(x));
        // Where the line is √|rod² − rocker²| long the cosine itself is extreme.
        let still = (self.rod.powi(2) - self.rocker.powi(2)).max(0.0).sqrt();
        let at = (self.ground.powi(2) + self.crank.powi(2) - still.powi(2))
            / (2.0 * self.ground * self.crank);
        let inner = (at.abs() <= 1.0).then(|| at.acos()).into_iter();
        let inner = inner.flat_map(|x| {
            (-2..=2).flat_map(move |k| {
                let turn = f64::from(k) * std::f64::consts::TAU;
                [turn + x, turn - x]
            })
        });
        let inner: Vec<f64> = inner.filter(|x| (lo..=hi).contains(x)).collect();
        ends.chain(inner)
            .chain([a, b])
            .map(|x| 1.0 - self.cosine(x).abs())
            .fold(f64::INFINITY, f64::min)
    }

    fn source(&self) -> String {
        let (pin, rod) = self.pose(self.drawn);
        let far = [pin[0] + self.rod * rod.cos(), pin[1] + self.rod * rod.sin()];
        let joints = pivot("base", "crank", "o", "")
            + &pivot("base", "rocker", "q", "")
            + &pivot("crank", "rod", "a", "")
            + &pivot("rocker", "rod", "b", "");
        let pins = [
            ("o", [0.0; 2]),
            ("q", [self.ground, 0.0]),
            ("a", pin),
            ("b", far),
        ];
        machine(&pins, &joints, "base, crank, rod, rocker")
    }

    fn turning(&self) -> std::ops::RangeInclusive<f64> {
        let half = std::f64::consts::PI;
        -half - self.drawn..=half - self.drawn
    }
}

/// How far (mm) member `m` is from where it is drawn turned by `turn` and `pin` moved to `to`,
/// looked at on an arm of 100 mm.
fn off(at: &Transform, turn: f64, pin: P, to: P) -> f64 {
    let (s, c) = turn.sin_cos();
    let moved = at.apply([pin[0], pin[1], 0.0]);
    let place = (moved[0] - to[0])
        .hypot(moved[1] - to[1])
        .max(moved[2].abs());
    let turned = (at.rot[0][0] - c).hypot(at.rot[1][0] - s);
    place.max(100.0 * turned)
}

fn solved(d: &Design, g: &AssemblyGraph, to: CoordOverride) -> (PoseSolution, Vec<Transform>) {
    let found = solve_pose(d, g, &[to]);
    let (placed, _) = walk_with(d, g, &found.coords);
    (found, placed.placements.into_iter().flatten().collect())
}

/// What following linkages gave, against the truth: the `margin` of the way (as
/// [`FourBar::margin`]) and how far the pose is off the right one.
#[derive(Default, Debug)]
struct Tally {
    right: usize,
    ends: usize,
    open: usize,
    wrong: Vec<String>,
}

impl Tally {
    fn add(&mut self, found: &PoseSolution, margin: f64, off: f64, what: impl Fn() -> String) {
        let why = found.stop.as_ref().map(|s| s.why);
        match why {
            // Never a pose of the other branch, never one past an end.
            None if found.converged && margin > -1e-9 && off < 1e-4 => self.right += 1,
            // An end is one: not on a way that is open all along.
            Some(Halt::Ends) if margin < 1e-9 => self.ends += 1,
            // What is not decided has two poses that come close to each other on the way.
            Some(Halt::TwoWays | Halt::OutOfWork) if margin.abs() < 1e-4 => self.open += 1,
            _ => self.wrong.push(format!(
                "{why:?} converged {} margin {margin:.3e} off {off:.3e} {}",
                found.converged,
                what()
            )),
        }
    }

    fn checked(self, what: &str, right: usize) {
        let (n, few) = (
            self.wrong.len(),
            self.wrong.iter().take(8).collect::<Vec<_>>(),
        );
        eprintln!(
            "{what}: right {} ends {} undecided {} wrong {n}",
            self.right, self.ends, self.open
        );
        assert!(few.is_empty(), "{n} wrong: {few:#?}");
        assert!(
            self.right >= right,
            "too few to say anything: {}",
            self.right
        );
    }
}

fn drive(l: &FourBar, d: &Design, g: &AssemblyGraph, by: f64, tally: &mut Tally) {
    let (found, placed) = solved(d, g, (0, 0, by));
    let (a0, r0) = l.pose(l.drawn);
    let (a, r) = l.pose(l.drawn + by);
    let off = off(&placed[2], r - r0, a0, a).max(off(&placed[1], by, a0, a));
    tally.add(&found, l.margin(l.drawn, l.drawn + by), off, || {
        format!("{l:?} by {:.6}° stop {:?}", by.to_degrees(), found.stop)
    });
}

fn random_four_bar(random: &mut Random) -> FourBar {
    loop {
        let l = FourBar {
            ground: random.between(20.0, 100.0),
            crank: random.between(5.0, 100.0),
            rod: random.between(20.0, 120.0),
            rocker: random.between(20.0, 120.0),
            drawn: random.between(-3.1, 3.1),
            side: random.sign(),
        };
        if l.margin(l.drawn, l.drawn) > 0.01 {
            return l;
        }
    }
}

/// Every one of `linkages` to six random crank angles.
fn four_bars(linkages: impl Iterator<Item = FourBar>, random: &mut Random) -> Tally {
    let mut tally = Tally::default();
    for l in linkages {
        let d = design_of(&l.source());
        let g = build_graph(&d);
        for _ in 0..6 {
            let by = random.between(*l.turning().start(), *l.turning().end());
            drive(&l, &d, &g, by, &mut tally);
        }
    }
    tally
}

#[test]
fn a_four_bar_linkage_stays_on_the_branch_it_is_drawn_on() {
    // Value: protects=a swept linkage is solved on the branch it is drawn on, from any drawn pose
    // to any crank angle, and a way that closes is never called an end; fails_when=a jump of the
    // drivers lands on the crossed pose, or past an end on the pose beyond; why_new=a carrier
    // swept 130 degrees from one end changed branch between two samples; seam=Leg::follow
    let mut random = Random(0x5eed_0001);
    let made = rounds(10);
    let linkages: Vec<_> = (0..made).map(|_| random_four_bar(&mut random)).collect();
    four_bars(linkages.into_iter(), &mut random).checked("four-bar", 2 * made);
}

#[test]
fn a_parallelogram_past_its_flat_pose_is_not_decided_and_a_near_one_is_never_wrong() {
    // Value: protects=past the pose with all bars in one line a parallelogram can go on or fold
    // over, so no pose there passes; one whose bars differ by a little more than nothing is
    // followed truly or left undecided; fails_when=the solver jumps over the flat pose and the
    // sweep passes on the way it happened to land on; why_new=eight even jumps never saw the flat
    // pose; seam=Leg::why_stuck
    let mut random = Random(0x5eed_0002);
    let made = rounds(8);
    let bars = |random: &mut Random, more: f64| {
        let (ground, crank) = (random.between(20.0, 100.0), random.between(10.0, 80.0));
        let drawn = random.between(0.3, 2.8) * random.sign();
        // Drawn as a parallelogram: the rod lies along the ground.
        let line = (-crank * drawn.sin()).atan2(ground - crank * drawn.cos());
        let side = -line.signum();
        let rod = ground + more;
        FourBar {
            ground,
            crank,
            rod,
            rocker: crank,
            drawn,
            side,
        }
    };
    let linkages: Vec<_> = (0..made).map(|_| bars(&mut random, 0.0)).collect();
    let mut flat = Tally::default();
    for l in linkages {
        let d = design_of(&l.source());
        let g = build_graph(&d);
        for _ in 0..4 {
            // Up to 2 degrees before the flat pose on its side, or past it.
            let near = random.between(0.035, 3.1) * l.drawn.signum();
            drive(&l, &d, &g, near - l.drawn, &mut flat);
            assert_eq!(flat.ends + flat.open, 0, "{l:?}: {flat:?}");
            let mut past = Tally::default();
            drive(
                &l,
                &d,
                &g,
                -random.between(0.035, 3.1) * l.drawn.signum() - l.drawn,
                &mut past,
            );
            assert_eq!(past.open, 1, "{l:?}: {past:?}");
        }
        // In the flat pose itself both ways are one place.
        let (found, placed) = solved(&d, &g, (0, 0, -l.drawn));
        let (a0, _) = l.pose(l.drawn);
        let off = off(&placed[1], -l.drawn, a0, [l.crank, 0.0]);
        assert!(found.reached() && off < 1e-3, "{off} {found:?}");
    }
    flat.checked("parallelogram", 4 * made);
    let near: Vec<_> = (0..made)
        .map(|_| {
            let size = 10f64.powf(random.between(-13.0, 0.0));
            let sign = random.sign();
            bars(&mut random, size * sign)
        })
        .filter(|l| l.margin(l.drawn, l.drawn) > 1e-3)
        .collect();
    four_bars(near.into_iter(), &mut random).checked("near parallelogram", 1);
}

#[test]
fn a_four_bar_linkage_of_a_high_ratio_is_followed() {
    // Value: protects=a small crank on long bars, and one whose bars come within a hair of one
    // line, end in bounded work on the right pose; fails_when=near such a pose the jumps run out
    // of work or skip to the other one; why_new=the plan names it; seam=Leg::sure
    let mut random = Random(0x5eed_0003);
    let made = rounds(8);
    let linkages: Vec<_> = (0..made)
        .map(|_| {
            let (ground, crank) = (random.between(50.0, 400.0), random.between(1.0, 20.0));
            let rod = random.between(50.0, 400.0);
            // At its longest the line leaves this much of the two bars.
            let spare = 10f64.powf(random.between(-4.0, 1.0));
            FourBar {
                ground,
                crank,
                rod,
                rocker: (ground + crank + spare - rod).abs() + 1.0,
                drawn: random.between(-3.0, 3.0),
                side: random.sign(),
            }
        })
        .filter(|l| l.margin(l.drawn, l.drawn) > 1e-3)
        .collect();
    four_bars(linkages.into_iter(), &mut random).checked("high ratio", made);
}

/// A slider-crank: the crank's ground pin in the origin, the slider `aside` of it, moving along x.
#[derive(Clone, Copy, Debug)]
struct SliderCrank {
    crank: f64,
    rod: f64,
    aside: f64,
    drawn: f64,
    side: f64,
}

impl SliderCrank {
    fn pin(&self, angle: f64) -> P {
        [self.crank * angle.cos(), self.crank * angle.sin()]
    }

    /// Where the slider's pin is, and what is left of the rod across the way.
    fn slider(&self, angle: f64) -> (f64, f64) {
        let [x, y] = self.pin(angle);
        let across = (self.aside - y) / self.rod;
        let along = (1.0 - across * across).max(0.0).sqrt();
        (x + self.side * self.rod * along, 1.0 - across.abs())
    }

    /// The crank angle with the slider at `x`, on the side of the dead centres it is drawn on,
    /// and how near the crank and the rod are to one line.
    fn angle(&self, x: f64, elbow: f64) -> (f64, f64) {
        let line = x.hypot(self.aside);
        let cosine =
            (self.crank.powi(2) + line.powi(2) - self.rod.powi(2)) / (2.0 * self.crank * line);
        let open = cosine.clamp(-1.0, 1.0).acos();
        (self.aside.atan2(x) + elbow * open, 1.0 - cosine.abs())
    }

    fn source(&self) -> String {
        let (x, _) = self.slider(self.drawn);
        let joints = pivot("base", "crank", "o", "")
            + &pivot("crank", "rod", "a", "")
            + &pivot("rod", "rocker", "b", "")
            + "    let way = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 0mm, 9mm);\n\
               \x20   slide(provide(base.way, Seat { d: 1mm }, way), \
               provide(rocker.way, Seat { d: 1.2mm }, way), -300mm, 300mm);\n";
        let pins = [
            ("o", [0.0; 2]),
            ("a", self.pin(self.drawn)),
            ("b", [x, self.aside]),
        ];
        machine(&pins, &joints, "base, crank, rod, rocker")
    }
}

#[test]
fn a_slider_crank_is_followed_from_either_end() {
    // Value: protects=a slider-crank driven by its crank or by its slider is on the drawn side of
    // its dead centres, ends where the rod does not reach any more, and stands in a dead centre
    // when it is sent there; fails_when=a jump past a dead centre lands on the other side, or the
    // end pose of a toggle is called undecided; why_new=the slider drives through poses the crank
    // never does; seam=Leg::follow
    let mut random = Random(0x5eed_0004);
    let made = rounds(10);
    let mut tally = Tally::default();
    let half = std::f64::consts::PI;
    for _ in 0..made {
        let l = SliderCrank {
            crank: random.between(5.0, 60.0),
            rod: random.between(20.0, 150.0),
            aside: random.between(-20.0, 20.0),
            drawn: random.between(-3.0, 3.0),
            side: random.sign(),
        };
        let ((x0, spare), a0) = (l.slider(l.drawn), l.pin(l.drawn));
        let elbow = [1.0, -1.0].into_iter().find(|&e| {
            let (angle, _) = l.angle(x0, e);
            wrap_angle(angle - l.drawn).abs() < 1e-6
        });
        let (Some(elbow), true) = (elbow, spare > 0.01 && l.angle(x0, 1.0).1 > 0.01) else {
            continue;
        };
        let d = design_of(&l.source());
        let g = build_graph(&d);
        for _ in 0..4 {
            // The crank drives: across the way it is furthest at the quarter turns.
            let by = random.between(-half, half);
            let (from, to) = (l.drawn.min(l.drawn + by), l.drawn.max(l.drawn + by));
            let quarters = (-4..=4).map(|k| (f64::from(k) + 0.5) * half);
            let margin = (quarters
                .filter(|q| (from..=to).contains(q))
                .chain([from, to]))
            .map(|q| l.slider(q).1)
            .fold(f64::INFINITY, f64::min);
            let (found, placed) = solved(&d, &g, (0, 0, by));
            let (x, _) = l.slider(l.drawn + by);
            let at = off(&placed[3], 0.0, [x0, l.aside], [x, l.aside]);
            let at = at.max(off(&placed[1], by, a0, l.pin(l.drawn + by)));
            tally.add(&found, margin, at, || format!("{l:?} crank by {by}"));
            // The slider drives.
            let by = random.between(-1.2, 1.2) * l.crank;
            let x = x0 + by;
            let crossed = (x0 * x < 0.0).then_some(0.0);
            let margin = (crossed.into_iter().chain([x0, x]))
                .map(|x| l.angle(x, elbow).1)
                .fold(f64::INFINITY, f64::min);
            let (found, placed) = solved(&d, &g, (3, 0, by));
            let (angle, _) = l.angle(x, elbow);
            let at = off(&placed[1], angle - l.drawn, a0, l.pin(angle));
            tally.add(&found, margin, at, || format!("{l:?} slider by {by}"));
        }
        // To the outer dead centre, crank and rod in one line.
        if l.crank + l.rod > l.aside.abs() + 1.0 && (l.rod - l.crank).abs() > l.aside.abs() {
            let out = ((l.crank + l.rod).powi(2) - l.aside.powi(2)).sqrt() * x0.signum();
            let (found, placed) = solved(&d, &g, (3, 0, out - x0));
            let angle = l.aside.atan2(out);
            let at = off(&placed[1], angle - l.drawn, a0, l.pin(angle));
            assert!(found.reached() && at < 0.05, "{l:?}: {at} {found:?}");
            let past = solved(&d, &g, (3, 0, out + 0.5 * out.signum() - x0)).0;
            assert_eq!(past.stop.map(|s| s.why), Some(Halt::Ends), "{l:?}");
        }
    }
    tally.checked("slider-crank", 3 * made);
}

#[test]
fn a_linkage_drawn_in_a_dead_centre_can_go_two_ways() {
    // Value: protects=driven out of the pose it is drawn in, a linkage with two ways from there is
    // not decided, and one with none ends; fails_when=the solver's own first step picks a way, or
    // its standstill in the dead centre is called a failure; why_new=no jump is sure from there,
    // however short; seam=Leg::why_stuck
    let l = SliderCrank {
        crank: 20.0,
        rod: 50.0,
        aside: 0.0,
        drawn: 0.0,
        side: 1.0,
    };
    let d = design_of(&l.source());
    let g = build_graph(&d);
    let why = |to| solved(&d, &g, to).0.stop.map(|s| s.why);
    assert_eq!(why((3, 0, -10.0)), Some(Halt::TwoWays));
    assert_eq!(why((3, 0, 10.0)), Some(Halt::Ends));
    // The crank leads it out of the same pose one way only.
    assert_eq!(why((0, 0, 1.0)), None);
    let flat = FourBar {
        ground: 40.0,
        crank: 30.0,
        rod: 40.0,
        rocker: 30.0,
        drawn: 0.0,
        side: 1.0,
    };
    let d = design_of(&flat.source());
    assert_eq!(
        solved(&d, &build_graph(&d), (0, 0, 0.5))
            .0
            .stop
            .map(|s| s.why),
        Some(Halt::TwoWays)
    );
}
