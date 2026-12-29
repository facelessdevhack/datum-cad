//! Right answers pass and wrong ones do not, for pairs of which one lies in the other, or that share nothing, because they
//! were placed so.

use std::f64::consts::{PI, SQRT_2, TAU};
use std::ops::Range;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

use crate::context::{empty_ctx, OcctCtx, UniquePtr};
use crate::history::FaceHist;
use crate::integral::Integral;
use crate::pairs::require_shared;
use occt_bop::Operation::{Common, Cut, Fuse};

use super::*;

/// The splitmix64 numbers.
pub(crate) struct Random(pub u64);

impl Random {
    pub(crate) fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub(crate) fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    pub(crate) fn from(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn way(&mut self) -> [f64; 3] {
        [0; 3].map(|_| self.from(-1.0, 1.0))
    }
}

/// A shape about the Z axis from z = 0 to `height`, and from the axis as far as `half`: a circle if it is `round`, else
/// a square.
struct Body {
    name: &'static str,
    h: usize,
    half: f64,
    height: f64,
    round: bool,
}

struct Shop(UniquePtr<OcctCtx>);

impl Shop {
    fn new() -> Shop {
        Shop(empty_ctx())
    }
    fn at(&mut self, h: usize, [x, y, z]: [f64; 3]) -> usize {
        self.0.pin_mut().translate(h, x, y, z).unwrap()
    }
    fn cube(&mut self, half: f64, height: f64) -> usize {
        let h = self.0.pin_mut().box3(2.0 * half, 2.0 * half, height);
        self.at(h.unwrap(), [-half, -half, 0.0])
    }
    fn pin(&mut self, half: f64, height: f64) -> usize {
        self.0.pin_mut().cylinder(2.0 * half, height).unwrap()
    }
    fn ball(&mut self, radius: f64) -> usize {
        self.0.pin_mut().sphere(2.0 * radius).unwrap()
    }
    fn cut(&mut self, a: usize, b: usize) -> usize {
        self.0.pin_mut().cut(a, b).unwrap()
    }
    /// A torus about the origin.
    fn ring(&mut self, radius: f64, tube: f64) -> usize {
        let mut c = self.0.pin_mut();
        let circle = c.profile_ellipse(tube, tube).unwrap();
        c.revolve_profile(circle, -radius, 0.0, 0.0, 1.0, TAU)
            .unwrap()
    }
    /// A wire around the Z axis that begins at (`radius`, 0, 0).
    fn spring(&mut self, radius: f64, wire: f64, pitch: f64, turns: f64) -> usize {
        let mut c = self.0.pin_mut();
        let circle = c.profile_ellipse(wire, wire).unwrap();
        let h = c.sweep(circle, 1, radius, 0.0, pitch, turns, &[]).unwrap();
        self.at(h, [radius, 0.0, 0.0])
    }
    /// A pin of the radius `core` with a thread of about 2 mm of pitch around it.
    fn screw(&mut self, core: f64, depth: f64, height: f64) -> usize {
        let mut c = self.0.pin_mut();
        let v = c.profile(&[-0.1, -0.7, depth, 0.0, -0.1, 0.7]).unwrap();
        let turns = (height - 1.6) / 2.0;
        let ridge = c.sweep(v, 1, core, 0.0, 2.0, turns, &[]).unwrap();
        let ridge = c.translate(ridge, core, 0.0, 0.8).unwrap();
        let pin = c.cylinder(2.0 * core, height).unwrap();
        c.fuse(pin, ridge).unwrap()
    }
    /// A square of the side 2 `below` at z = 0 up to one of 2 `above`.
    fn loft(&mut self, below: f64, above: f64, height: f64) -> usize {
        let square = |h: f64| [-h, -h, h, -h, h, h, -h, h];
        let mut c = self.0.pin_mut();
        let first = c.profile(&square(below)).unwrap();
        let last = c.profile(&square(above)).unwrap();
        let last = c.translate(last, 0.0, 0.0, height).unwrap();
        c.loft(&[first, last], true).unwrap()
    }
    /// A box of 192 triangles.
    fn mesh(&mut self, half: f64, height: f64) -> usize {
        let mut bytes = vec![0u8; 80];
        bytes.extend(192u32.to_le_bytes());
        let corner = |bytes: &mut Vec<u8>, side: usize, u: usize, v: usize| {
            let (axis, high) = (side / 2, side % 2 == 1);
            let mut p = [0.0f64; 3];
            // (Seen from outside, u and v turn to the left on every side.)
            let (one, two) = if high { (1, 2) } else { (2, 1) };
            p[axis] = if high { 1.0 } else { 0.0 };
            p[(axis + one) % 3] = u as f64 / 4.0;
            p[(axis + two) % 3] = v as f64 / 4.0;
            for (k, x) in p.into_iter().enumerate() {
                let x = if k == 2 {
                    height * x
                } else {
                    half * (2.0 * x - 1.0)
                };
                bytes.extend((x as f32).to_le_bytes());
            }
        };
        for side in 0..6 {
            for (u, v) in (0..16).map(|k| (k / 4, k % 4)) {
                for three in [[(0, 0), (1, 0), (1, 1)], [(0, 0), (1, 1), (0, 1)]] {
                    bytes.extend([0u8; 12]);
                    for (du, dv) in three {
                        corner(&mut bytes, side, u + du, v + dv);
                    }
                    bytes.extend([0u8; 2]);
                }
            }
        }
        let faces = crate::stl::read(&bytes).unwrap();
        let pieces = self.0.operands.pieces(&self.0.operands.of(&faces).unwrap());
        let pieces = pieces.unwrap();
        assert_eq!(pieces.len(), 1);
        let solid = pieces[0].solid("a test").unwrap().shape.clone();
        self.0.pin_mut().push(solid, FaceHist::Unknown).unwrap()
    }
    /// A box with a hollow of the walls' thickness `wall`.
    fn hollow(&mut self, half: f64, height: f64, wall: f64) -> usize {
        let whole = self.cube(half, height);
        let inner = self.cube(half - wall, height - 2.0 * wall);
        let inner = self.at(inner, [0.0, 0.0, wall]);
        self.cut(whole, inner)
    }
    fn tube(&mut self, half: f64, hole: f64, height: f64) -> usize {
        let whole = self.pin(half, height);
        let hole = self.pin(hole, height + 2.0);
        let hole = self.at(hole, [0.0, 0.0, -1.0]);
        self.cut(whole, hole)
    }
    /// A body of any kind, no farther from the axis than `half` and no higher than `height`.
    fn any(&mut self, r: &mut Random, half: f64, height: f64, round: bool) -> Body {
        let sized = |name, h, half, height, round| Body {
            name,
            h,
            half,
            height,
            round,
        };
        let small = half.min(0.5 * height);
        match if round { r.below(7) } else { r.below(11) } {
            0 => sized("cylinder", self.pin(half, height), half, height, true),
            1 => {
                let h = self.0.pin_mut().cone(half, 0.4 * half, height).unwrap();
                sized("cone", h, half, height, true)
            }
            2 => {
                let h = self.ball(small);
                let h = self.at(h, [0.0, 0.0, small]);
                sized("ball", h, small, 2.0 * small, true)
            }
            3 => {
                let tube = 0.4 * small;
                let h = self.ring(half - tube, tube);
                let h = self.at(h, [0.0, 0.0, tube]);
                sized("ring", h, half, 2.0 * tube, true)
            }
            4 => {
                let wire = 0.15 * small;
                let turns = 2.5;
                let pitch = (height - 2.0 * wire) / turns;
                let wire = wire.min(0.4 * pitch);
                let h = self.spring(half - wire, wire, (height - 2.0 * wire) / turns, turns);
                let h = self.at(h, [0.0, 0.0, wire]);
                // (The sweep is off by up to 0.00003 mm.)
                sized("spring", h, half + 1e-4, height, true)
            }
            5 => {
                let h = self.tube(half, r.from(0.5, 0.97) * half, height);
                sized("tube", h, half, height, true)
            }
            6 if height > 4.0 && half > 1.5 => {
                let h = self.screw(half - 1.0, 1.0, height);
                sized("screw", h, half, height, true)
            }
            7 => sized("mesh", self.mesh(half, height), half, height, false),
            8 => {
                let h = self.hollow(half, height, r.from(0.02, 0.3) * small);
                sized("hollow", h, half, height, false)
            }
            9 => sized(
                "loft",
                self.loft(half, 0.5 * half, height),
                half,
                height,
                false,
            ),
            6 if round => sized("pin", self.pin(half, height), half, height, true),
            _ => sized("box", self.cube(half, height), half, height, false),
        }
    }
    fn volume(&self, h: usize) -> f64 {
        self.0.measured_volume(h).unwrap().value
    }
    /// What the checks say of a boolean of `parts` with the volume `value`.
    fn boolean(
        &self,
        kind: Operation,
        parts: &[usize],
        value: f64,
    ) -> std::result::Result<(), String> {
        let shapes: Vec<Shape> = parts
            .iter()
            .map(|&h| self.0.at(h).unwrap().clone())
            .collect();
        let held = self
            .0
            .require_volume(kind, parts, &shapes, Integral { value, error: 0.0 });
        held.map_err(|e| e.told("test"))
    }
    /// What the check of a measurement says when a boolean finds that two solids share `value`.
    fn measured(&self, a: usize, b: usize, value: f64) -> std::result::Result<(), String> {
        let (a, b) = (self.0.operand(a).unwrap(), self.0.operand(b).unwrap());
        let held = require_shared(&a, &b, Integral { value, error: 0.0 });
        held.map_err(|e| e.told("test"))
    }
    /// All that is said of `small` and `large` when one is `inside` of the other, or they share nothing.
    fn all_said(
        &self,
        small: usize,
        large: usize,
        inside: bool,
    ) -> Vec<std::result::Result<(), String>> {
        let (v, w) = (self.volume(small), self.volume(large));
        let shared = if inside { v } else { 0.0 };
        vec![
            self.boolean(Common, &[small, large], shared),
            self.boolean(Common, &[large, small], shared),
            self.boolean(Cut, &[small, large], v - shared),
            self.boolean(Cut, &[large, small], w - shared),
            self.boolean(Fuse, &[small, large], v + w - shared),
            self.boolean(Fuse, &[large, small], v + w - shared),
            self.measured(small, large, shared),
        ]
    }
}

/// How far a body is from the next wall: it touches it as often as not.
fn play(r: &mut Random) -> f64 {
    match r.below(4) {
        0 | 1 => 0.0,
        2 => r.from(0.0, 0.01),
        _ => r.from(0.0, 3.0),
    }
}

/// A body, and another that has all of it inside.
fn inside(s: &mut Shop, r: &mut Random) -> (Body, usize, &'static str) {
    let (half, height) = (r.from(2.0, 10.0), r.from(5.0, 20.0));
    let host = r.below(10);
    let mut one = s.any(r, half, height, matches!(host, 1 | 5));
    let (a, b, c) = (play(r), play(r), play(r));
    let (half, height) = (one.half, one.height);
    // How far it is from the middle to its farthest corner.
    let corner = if one.round { half } else { SQRT_2 * half };
    let (host, name) = match host {
        0 => {
            let h = s.cube(half + r.from(0.0, 20.0) + a, height + b + c);
            let (h, aside) = (h, r.from(0.0, 1.0));
            // (Into a corner of it.)
            let room = s.volume(h) / (height + b + c);
            let room = 0.5 * room.sqrt() - half - a;
            (s.at(h, [room, aside * room, -b]), "box")
        }
        1 => {
            let h = s.pin(half + a, height + b + c);
            (s.at(h, [0.0, 0.0, -b]), "cylinder about it")
        }
        2 => {
            // Off its axis, along a line of its wall.
            let more = r.from(1.0, 30.0);
            let far = if one.round { 1.0 } else { SQRT_2 };
            let h = s.pin(far * half + more + a, height + b + c);
            (s.at(h, [more, 0.0, -b]), "cylinder beside it")
        }
        3 => {
            let h = s.ball(corner.hypot(0.5 * height) + a);
            (s.at(h, [0.0, 0.0, 0.5 * height]), "ball")
        }
        4 => {
            // In the bottom of a box with a hollow.
            let wall = height + b + c;
            let h = s.hollow(half + a + wall + 5.0, 2.0 * wall + 10.0, wall);
            (s.at(h, [0.0, 0.0, -b]), "wall of a hollow box")
        }
        5 => {
            let (low, high) = (half + a, half + a + r.from(1.0, 9.0));
            let h = s.0.pin_mut().cone(high, low, height + b + c).unwrap();
            (s.at(h, [0.0, 0.0, -b]), "cone")
        }
        6 => {
            let h = s.loft(half + a + 4.0, half + a, height + b + c);
            (s.at(h, [0.0, 0.0, -b]), "loft")
        }
        7 => {
            let h = s.mesh(half + a + 0.01, height + b + c + 0.02);
            (s.at(h, [0.0, 0.0, -b - 0.01]), "mesh")
        }
        8 => {
            // A ball in the wire of a spring, or in a ring.
            let wire = r.from(0.3, 3.0);
            one = Body {
                name: "ball",
                h: s.ball(wire),
                half: wire,
                height: 0.0,
                round: true,
            };
            let radius = r.from(2.0, 6.0) * wire;
            let host = wire + a.min(0.4 * wire);
            if r.below(2) == 0 {
                let h = s.ring(radius, host);
                (s.at(h, [radius, 0.0, 0.0]), "ring")
            } else {
                // (The middle of the wire is at (cos, sin) of the turn; the ends are half a turn away.)
                let pitch = r.from(3.2, 6.0) * wire;
                let turn = r.from(0.3, 1.7);
                let (sin, cos) = (turn * TAU).sin_cos();
                let h = s.spring(radius, host, pitch, 2.0);
                let to = [-radius * cos, -radius * sin, -pitch * turn];
                (s.at(h, to), "wire of a spring")
            }
        }
        _ => {
            let far = corner + a + 0.001;
            let h = s.screw(far, 0.8, (height + b + c + 0.002).max(4.0));
            (s.at(h, [0.0, 0.0, -b - 0.001]), "screw")
        }
    };
    (one, host, name)
}

/// A body, and another that shares nothing with it.
fn outside(s: &mut Shop, r: &mut Random) -> (Body, usize, &'static str) {
    let (half, height) = (r.from(2.0, 10.0), r.from(5.0, 20.0));
    let place = r.below(8);
    let one = s.any(r, half, height, matches!(place, 3..=5));
    let (a, b, c) = (play(r), play(r), play(r));
    let (half, height) = (one.half, one.height);
    let (width, length) = (r.from(2.0, 20.0), r.from(3.0, 30.0));
    let (h, name) = match place {
        0 | 1 => {
            let other = s.any(r, width, length, false);
            (s.at(other.h, [half + other.half + a, 0.0, 0.0]), "beside")
        }
        2 => {
            let other = s.any(r, width, length, false);
            (s.at(other.h, [0.0, 0.0, height + a]), "above")
        }
        3 => {
            // The one that fits into the hole of a ring.
            let long = r.from(0.2, 1.5) * height;
            let h = s.tube(half + a + r.from(0.2, 9.0), half + a, long);
            let to = r.from(0.0, 1.0) * (height - long);
            (s.at(h, [0.0, 0.0, to]), "hole of a tube")
        }
        4 => {
            let tube = r.from(0.5, 6.0);
            let h = s.ring(half + a + tube, tube);
            (s.at(h, [0.0, 0.0, r.from(0.0, height)]), "hole of a ring")
        }
        5 => {
            // (The sweep is off by up to 0.00003 mm.)
            let wire = r.from(0.2, 1.0);
            let h = s.spring(half + a + wire + 1e-4, wire, r.from(2.5, 5.0) * wire, 2.5);
            (s.at(h, [0.0, 0.0, r.from(-2.0, 1.0)]), "spring around it")
        }
        6 => {
            let wall = r.from(0.05, 5.0);
            // (Its hollow is as high as the body, and as wide.)
            let whole = s.cube(half + a + wall, height + b + c + 2.0 * wall);
            let inner = s.cube(half + a, height + b + c);
            let inner = s.at(inner, [0.0, 0.0, wall]);
            let h = s.cut(whole, inner);
            (s.at(h, [0.0, 0.0, -b - wall]), "hollow of a box")
        }
        _ => {
            let corner = if one.round { half } else { SQRT_2 * half };
            let room = corner.hypot(0.5 * height) + a;
            let (whole, inner) = (s.ball(room + r.from(0.05, 5.0)), s.ball(room));
            let h = s.cut(whole, inner);
            (s.at(h, [0.0, 0.0, 0.5 * height]), "hollow of a ball")
        }
    };
    (one, h, name)
}

/// The two in another place together, and the one of them shifted by up to 1e-8 mm.
fn placed(s: &mut Shop, r: &mut Random, one: usize, other: usize) -> [usize; 2] {
    let shift = [0.0, 1e-9, 1e-8][r.below(3)] / 1.8;
    let [x, y, z] = r.way().map(|w| shift * w);
    let mut two = [s.at(one, [x, y, z]), other];
    if r.below(2) == 0 {
        let ([ax, ay, az], [x, y, z]) = (r.way(), r.way().map(|w| 100.0 * w));
        let angle = r.from(-PI, PI);
        two = two.map(|h| s.0.pin_mut().locate(h, ax, ay, az, angle, x, y, z).unwrap());
    }
    let volumes = two.map(|h| s.volume(h));
    if volumes[0] > volumes[1] {
        two.swap(0, 1);
    }
    two
}

/// Pairs with these seeds: what is right passes, and what is wrong does not.
fn pairs(seeds: Range<u64>, within: bool) {
    // (On all cores: a pair takes 0.1 s.)
    let next = AtomicU64::new(seeds.start);
    let one_by_one = || loop {
        let seed = next.fetch_add(1, Relaxed);
        if seed >= seeds.end {
            break;
        }
        pair(seed, within);
    };
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    std::thread::scope(|scope| (0..threads).for_each(|_| drop(scope.spawn(one_by_one))));
}

fn pair(seed: u64, within: bool) {
    let (s, r) = (&mut Shop::new(), &mut Random(seed));
    let (one, other, name) = match within {
        true => inside(s, r),
        false => outside(s, r),
    };
    let [small, large] = placed(s, r, one.h, other);
    for (right, answers) in [
        (true, s.all_said(small, large, within)),
        (false, s.all_said(small, large, !within)),
    ] {
        for (k, said) in answers.into_iter().enumerate() {
            let what = format!("pair {seed}, a {} and a {name}, answer {k}", one.name);
            assert_eq!(said.is_ok(), right, "{what}: {said:?}");
        }
    }
}

#[test]
fn what_lies_in_another_is_told_from_what_does_not() {
    pairs(0..60, true);
    pairs(0..60, false);
}

/// `cargo test --release -p datum-kernel --lib second_look -- --ignored`
#[test]
#[ignore = "takes minutes of computing time"]
fn a_thousand_pairs_of_each_kind() {
    pairs(0..1000, true);
    pairs(0..1000, false);
}

/// The message of a boolean that is not to be believed.
#[track_caller]
fn is_wrong(said: std::result::Result<(), String>, what: &str) {
    let why = said.expect_err(what);
    assert!(why.contains("E0417") && why.contains("point"), "{why}");
}

/// Two shapes that share nothing, said to lie one in the other, and two of which one lies in the other, said to share
/// nothing.
#[test]
fn a_wrong_answer_is_told_whatever_the_operands_are() {
    let s = &mut Shop::new();
    // A ball that just fits the hole of a ring; a pin that fits a tube with a wall of 0.05 mm, which is the smaller one.
    let (ball, ring) = (s.ball(3.0), s.ring(8.0, 5.0));
    let (pin, foil) = (s.pin(9.95, 10.0), s.tube(10.0, 9.95, 20.0));
    // A pin in the hollow of a box, and one that fills the wall of it from side to side.
    let hollow = s.hollow(20.0, 40.0, 4.0);
    let within = s.pin(5.0, 32.0);
    let within = s.at(within, [0.0, 0.0, 4.0]);
    let walled = s.pin(3.0, 4.0);
    // Three pins, all in a plate, all beside it, and one of them beside it.
    let plate = s.cube(30.0, 5.0);
    let small = s.pin(2.0, 5.0);
    let mut three = |far: [f64; 3]| {
        let pins = [-10.0, 0.0, 10.0].into_iter().zip(far);
        let pins: Vec<usize> = pins.map(|(x, y)| s.at(small, [x, y, 0.0])).collect();
        s.0.pin_mut().compound(&pins).unwrap()
    };
    let (all_in, all_out) = (three([0.0; 3]), three([32.0; 3]));
    let (one_in, one_out) = (three([32.0, 0.0, 32.0]), three([0.0, 32.0, 0.0]));
    for (a, b, inside) in [
        (ball, ring, false),
        (foil, pin, false),
        (within, hollow, false),
        (walled, hollow, true),
        (all_in, plate, true),
        (all_out, plate, false),
    ] {
        let answers = s.all_said(a, b, inside);
        let of_solids = a != all_in && a != all_out;
        for (k, said) in answers
            .into_iter()
            .enumerate()
            .take(if of_solids { 7 } else { 6 })
        {
            assert_eq!(said, Ok(()), "{a} and {b}, answer {k}");
        }
    }
    for (a, b, inside) in [
        (ball, ring, true),
        (foil, pin, true),
        (within, hollow, true),
        (walled, hollow, false),
        (all_in, plate, false),
        (all_out, plate, true),
        (one_in, plate, false),
        (one_out, plate, true),
    ] {
        for (k, said) in s.all_said(a, b, inside).into_iter().enumerate().take(6) {
            is_wrong(said, &format!("{a} and {b}, answer {k}"));
        }
    }
    // Asked how much they share: an error, and no fault of a solid.
    for (a, b, inside) in [
        (ball, ring, true),
        (foil, pin, true),
        (walled, hollow, false),
    ] {
        let said = s.all_said(a, b, inside).pop();
        let why = said.unwrap().unwrap_err();
        assert!(
            !why.contains("E0417") && why.contains("the boolean says that they share"),
            "{why}"
        );
    }
}

#[test]
fn a_wrong_answer_of_many_operands_is_told() {
    let s = &mut Shop::new();
    let plate = s.cube(30.0, 5.0);
    let pin = s.pin(2.0, 5.0);
    let [left, right, beside] = [-10.0, 10.0, 32.0].map(|x| s.at(pin, [x, 0.0, 0.0]));
    let (v, p) = (s.volume(plate), s.volume(pin));
    // Two in the plate and one beside it, and all in it.
    for (kind, parts, right, wrong) in [
        (Cut, [plate, left, right, pin], v - 3.0 * p, v),
        (Fuse, [left, plate, right, pin], v, v + 3.0 * p),
        (Cut, [plate, left, right, beside], v - 2.0 * p, v - 3.0 * p),
        (Fuse, [left, plate, right, beside], v + p, v),
        (Cut, [beside, plate, left, right], p, 0.0),
        (Cut, [left, beside, pin, plate], 0.0, p),
    ] {
        assert_eq!(s.boolean(kind, &parts, right), Ok(()), "{kind:?}");
        is_wrong(s.boolean(kind, &parts, wrong), "a wrong answer");
    }
}

/// The result of an earlier boolean is no single solid. Where it shares so little with another that no point lies in
/// both, their faces still cross.
#[test]
fn a_thin_overlap_of_earlier_results_is_told() {
    let s = &mut Shop::new();
    let (cube, pin) = (s.cube(5.0, 10.0), s.pin(2.0, 10.0));
    let away = s.at(pin, [30.0, 0.0, 0.0]);
    // A compound of one solid, and one of two.
    let made = s.cut(cube, away);
    let two = s.0.pin_mut().compound(&[made, away]).unwrap();
    let touching = s.at(cube, [10.0, 1.0, 1.0]);
    let into = s.at(cube, [9.99, 1.0, 1.0]);
    let w = s.volume(cube);
    for one in [made, two] {
        let v = s.volume(one);
        for (other, wrong) in [(touching, false), (into, true)] {
            for said in [
                s.boolean(Common, &[one, other], 0.0),
                s.boolean(Cut, &[one, other], v),
                s.boolean(Fuse, &[one, other], v + w),
            ] {
                if wrong {
                    let why = said.expect_err("nothing shared");
                    assert!(why.contains("E0417") && why.contains("cross at"), "{why}");
                } else {
                    assert_eq!(said, Ok(()));
                }
            }
        }
    }
}

/// The points of a foil are all so near to its walls that nobody can tell. That is no error.
#[test]
fn a_solid_without_a_point_that_tells_passes() {
    let s = &mut Shop::new();
    let (foil, block) = (s.cube(5.0, 0.0015), s.cube(5.0, 5.0));
    let on_top = s.at(foil, [0.0, 0.0, 5.0]);
    for said in s.all_said(on_top, block, true) {
        assert_eq!(said, Ok(()));
    }
}

/// The points of a shape are found by whoever asks first.
#[test]
fn every_thread_is_told_the_same() {
    let told = |threads: usize| {
        let s = &mut Shop::new();
        let (spring, pin) = (s.spring(6.0, 1.0, 4.0, 3.0), s.pin(5.0, 12.0));
        let s = &*s;
        let ask = || s.all_said(spring, pin, true);
        std::thread::scope(|scope| {
            let all: Vec<_> = (0..threads).map(|_| scope.spawn(ask)).collect();
            all.into_iter()
                .map(|one| one.join().unwrap())
                .collect::<Vec<_>>()
        })
    };
    let alone = told(1).remove(0);
    assert!(alone.iter().all(|said| said.is_err()), "{alone:?}");
    for _ in 0..3 {
        for other in told(8) {
            assert_eq!(other, alone);
        }
    }
}
