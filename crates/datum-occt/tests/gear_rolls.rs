//! What two gears carry with them, close by each other or into each other, somewhere between two poses: judged against
//! where rectangles and circles are when they turn at the ratio of the teeth.

use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion, MotionReport, Nearest};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

type P = [f64; 2];

/// 24 teeth on 18.
const FAR: f64 = 21.1;
const RATIO: f64 = 24.0 / 18.0;

fn motion_of(source: &str) -> MotionReport {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let m = check_motion(&design, &graph, &mut OcctBackend::new());
    assert_eq!((m.sweeps.len(), m.error.clone()), (1, None));
    m
}

/// A finger 2 mm wide from `from` on, `long` mm at the angle `at`.
fn finger(from: P, long: f64, at: f64) -> [P; 4] {
    let (s, c) = at.sin_cos();
    [[0.0, -1.0], [long, -1.0], [long, 1.0], [0.0, 1.0]]
        .map(|[x, y]| [from[0] + c * x - s * y, from[1] + s * x + c * y])
}

/// How far `p` is from the finger; 0 inside.
fn off(p: P, finger: &[P; 4]) -> f64 {
    let (mut least, mut inside) = (f64::INFINITY, true);
    for k in 0..4 {
        let (a, b) = (finger[k], finger[(k + 1) % 4]);
        let (along, to) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
        let t = (along[0] * to[0] + along[1] * to[1]) / (along[0] * along[0] + along[1] * along[1]);
        let t = t.clamp(0.0, 1.0);
        least = least.min((to[0] - t * along[0]).hypot(to[1] - t * along[1]));
        inside &= along[0] * to[1] - along[1] * to[0] >= 0.0;
    }
    if inside {
        0.0
    } else {
        least
    }
}

/// How far two fingers are from each other: the nearest points of two that do not cross are a corner of one of them.
fn between(a: &[P; 4], b: &[P; 4]) -> f64 {
    let of = |a: &[P; 4], b: &[P; 4]| a.iter().map(|p| off(*p, b)).fold(f64::INFINITY, f64::min);
    // (Two that cross with no corner of the one in the other come through poses where one is.)
    of(a, b).min(of(b, a))
}

/// The next of a row of numbers that look like chance, in `lo..hi`.
fn random(seed: &mut u64, lo: f64, hi: f64) -> f64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    lo + (hi - lo) * ((*seed >> 11) as f64 / (1u64 << 53) as f64)
}

const WORDS: &str = "struct Seat { d: Length }\n\
    fn round(d: Length, x: Length, y: Length, from: Length, to: Length) -> Solid { return move(cylinder(d, to - from, datum_z()), x, y, from); }\n\
    fn cog(n: Count, spin: Angle, x: Length) -> Solid { return move(rotate(spur_gear(1mm, n, 20deg, 4mm), 0, 0, 1, spin), x, 0mm, 0mm); }\n\
    fn finger(long: Length, at: Angle, x: Length, from: Length) -> Solid {\n    \
        return move(rotate(move(box(long, 2mm, 2mm), 0mm, -1mm, 0mm), 0, 0, 1, at), x, 0mm, from);\n}\n";

/// Two gears on a plate, each with a finger above both.
fn pair(first: (f64, f64), second: (f64, f64)) -> String {
    let of = |(long, at): (f64, f64), x: &str| format!("finger({long:.6}mm, {at:.6}deg, {x}, 5mm)");
    let (first, second) = (of(first, "0mm"), of(second, "21.1mm"));
    format!(
        "{WORDS}fn main() {{\n    process fdm;\n    \
         let plate = fuse(move(box(80mm, 50mm, 3mm), -25mm, -25mm, -4mm), round(3mm, 0mm, 0mm, -2mm, 4mm), round(3mm, 21.1mm, 0mm, -2mm, 4mm));\n    \
         let a = cut(fuse(cog(24, 0deg, 0mm), round(7mm, 0mm, 0mm, 3mm, 6mm), {first}), round(3.6mm, 0mm, 0mm, -9mm, 50mm));\n    \
         let b = cut(fuse(cog(18, 10deg, 21.1mm), round(7mm, 21.1mm, 0mm, 3mm, 6mm), {second}), round(3.6mm, 21.1mm, 0mm, -9mm, 50mm));\n    \
         let (pin, bore) = (Seat {{ d: 3mm }}, Seat {{ d: 3.6mm }});\n    \
         pivot(provide(plate.a, pin, round(3mm, 0mm, 0mm, 0mm, 4mm)), provide(a.bore, bore, round(3mm, 0mm, 0mm, 0mm, 4mm)), 0deg, 45deg);\n    \
         pivot(provide(plate.b, pin, round(3mm, 21.1mm, 0mm, 0mm, 4mm)), provide(b.bore, bore, round(3mm, 21.1mm, 0mm, 0mm, 4mm)));\n    \
         gear_drive(a, b);\n    emit assembly(plate, a, b);\n}}\n"
    )
}

/// A gear that a carrier takes round one that stands still, with a finger below both, and a post (2 mm thick) on the ground.
fn planet(finger: (f64, f64), post: P) -> String {
    let (long, at) = finger;
    format!(
        "{WORDS}fn main() {{\n    process fdm;\n    \
         let post = round(2mm, {:.6}mm, {:.6}mm, -7mm, -1.5mm);\n    \
         let sun = cog(24, 0deg, 0mm);\n    \
         let ground = fuse(sun, round(5mm, 0mm, 0mm, -7mm, 12mm), move(box(90mm, 90mm, 3mm), -45mm, -45mm, -9mm), post);\n    \
         let arm = move(box(34mm, 6mm, 3mm), -5mm, -3mm, 6mm);\n    \
         let carrier = cut(fuse(arm, round(5mm, 21.1mm, 0mm, -1mm, 7mm)), round(5.6mm, 0mm, 0mm, -5mm, 20mm));\n    \
         let teeth = cog(18, 10deg, 21.1mm);\n    \
         let below = fuse(round(8mm, 21.1mm, 0mm, -4mm, 1mm), finger({long:.6}mm, {at:.6}deg, 21.1mm, -4mm));\n    \
         let turned = cut(fuse(teeth, below), round(5.6mm, 21.1mm, 0mm, -5mm, 20mm));\n    \
         let (pin, bore) = (Seat {{ d: 5mm }}, Seat {{ d: 5.6mm }});\n    \
         let (top, out) = (round(5mm, 0mm, 0mm, 6mm, 9mm), round(5mm, 21.1mm, 0mm, 0mm, 4mm));\n    \
         pivot(provide(ground.top, pin, top), provide(carrier.bore, bore, top), 0deg, 45deg);\n    \
         pivot(provide(carrier.pin, pin, out), provide(turned.bore, bore, out));\n    \
         gear_drive(sun, teeth);\n    emit assembly(ground, carrier, turned);\n}}\n",
        post[0], post[1]
    )
}

/// The smallest of `gap` over the range of the drive.
fn least(gap: &dyn Fn(f64) -> f64) -> f64 {
    let steps = 900;
    let turn = |k: f64| k / f64::from(steps) * std::f64::consts::FRAC_PI_4;
    let all = (0..=steps).map(|k| (gap(turn(f64::from(k))), f64::from(k)));
    let (_, near) = all.fold((f64::INFINITY, 0.0), |a, b| if b.0 < a.0 { b } else { a });
    let close = (-200..=200).map(|k| near + f64::from(k) / 200.0);
    let close = close.filter(|k| (0.0..=f64::from(steps)).contains(k));
    close.map(|k| gap(turn(k))).fold(f64::INFINITY, f64::min)
}

/// The length between `lo` and `hi` that comes as near as `gap`; `None`: none does.
fn as_near_as(gap: f64, near: &dyn Fn(f64) -> f64, [mut lo, mut hi]: [f64; 2]) -> Option<f64> {
    if near(lo) < gap || near(hi) > gap {
        return None;
    }
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        *(if near(mid) > gap { &mut lo } else { &mut hi }) = mid;
    }
    Some(lo)
}

/// What the pair `both` of the machine carries comes as near as `gap` (mm; its teeth may be nearer), and nothing touches.
fn passes(source: &str, both: (usize, usize), gap: f64) {
    let m = motion_of(source);
    let bad = m.sweeps[0]
        .pairs
        .iter()
        .filter(|p| p.status != Status::Pass || !p.certified);
    let bad: Vec<_> = bad.collect();
    assert!(bad.is_empty(), "{gap}: {bad:?}\n{source}");
    let told = m.sweeps[0]
        .gaps
        .iter()
        .find(|g| (g.a, g.b) == both)
        .expect("a gap");
    let Nearest::Seen { least, .. } = told.nearest else {
        panic!("{told:?}");
    };
    assert!(least <= gap + 1e-4, "{told:?} for {gap}\n{source}");
}

/// Only the pair `both` of the machine collides.
fn hits(source: &str, both: (usize, usize)) {
    let m = motion_of(source);
    let bad = m.sweeps[0]
        .pairs
        .iter()
        .filter(|p| p.status != Status::Pass);
    let bad: Vec<_> = bad.map(|p| ((p.a, p.b), p.status)).collect();
    assert_eq!(bad, [(both, Status::Fail)], "{source}");
}

// Value: protects=parts that turn past each other about two lines are told clear when they are, by a few hundredths of a
// millimetre too, and into each other when they are, wherever on the way that is; fails_when=the bound of the gap
// between two poses is too small, a line or a sense of turning is wrong; why_new=the bound is new; seam=check_motion against
// rectangles and circles worked out by hand
#[test]
fn what_gears_carry_past_each_other_is_judged_by_where_it_is() {
    let mut seed = 0x2026_1231_u64;
    let (mut near, mut into) = (0, 0);
    while near < 3 {
        let r = &mut seed;
        let (long, at) = (
            random(r, 9.0, 13.0),
            [random(r, 0.0, 360.0), random(r, 0.0, 360.0)],
        );
        let of = |other: f64, q: f64| {
            let a = finger([0.0, 0.0], long, at[0].to_radians() + q);
            between(
                &a,
                &finger([FAR, 0.0], other, at[1].to_radians() - RATIO * q),
            )
        };
        let as_long = |gap: f64| as_near_as(gap, &|other| least(&|q| of(other, q)), [5.0, 16.0]);
        let gap = [0.02, 0.06, 0.2][near % 3];
        let (Some(short), Some(meets)) = (as_long(gap), as_long(1e-6)) else {
            continue;
        };
        passes(&pair((long, at[0]), (short, at[1])), (1, 2), gap);
        near += 1;
        if near % 3 == 0 {
            hits(&pair((long, at[0]), (meets + 0.3, at[1])), (1, 2));
            into += 1;
        }
    }
    while near < 6 {
        let r = &mut seed;
        let (at, way) = (random(r, 0.0, 360.0), random(r, 0.0, std::f64::consts::TAU));
        // (Within the way of the hub, 8 mm round its axis, or beyond it.)
        let far = match near % 2 == 0 {
            true => random(r, 10.0, 15.5),
            false => random(r, 26.7, 32.0),
        };
        let post = [far * way.cos(), far * way.sin()];
        // (The teeth roll on those that stand still: seen from the ground the gear turns by 1 + 24/18.)
        let of = |long: f64, q: f64| {
            let from = [FAR * q.cos(), FAR * q.sin()];
            (off(
                post,
                &finger(from, long, at.to_radians() + (1.0 + RATIO) * q),
            ) - 1.0)
                .max(0.0)
        };
        let as_long = |gap: f64| as_near_as(gap, &|long| least(&|q| of(long, q)), [6.0, 14.0]);
        let gap = [0.02, 0.06, 0.2][near % 3];
        let (Some(short), Some(meets)) = (as_long(gap), as_long(1e-6)) else {
            continue;
        };
        passes(&planet((short, at), post), (0, 2), gap);
        near += 1;
        if near % 3 == 0 {
            hits(&planet((meets + 0.3, at), post), (0, 2));
            into += 1;
        }
    }
    assert_eq!(into, 2);
}

// Value: protects=the smallest gaps of a machine are told the same however many threads look for them; fails_when=what one
// search measures, or how much it may, hangs on another one; why_new=they ran one after the other; seam=check_motion
#[test]
fn the_gaps_are_the_same_on_one_thread_and_on_many() {
    let source = planet((9.0, 70.0), [0.0, 30.0]);
    let on = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build();
        let m = pool.expect("threads").install(|| motion_of(&source));
        let gaps = m.sweeps[0].gaps.clone();
        assert!(
            gaps.iter()
                .filter(|g| matches!(g.nearest, Nearest::Seen { .. }))
                .count()
                > 1,
            "{gaps:?}"
        );
        gaps
    };
    let alone = on(1);
    assert_eq!(alone, on(8));
}
