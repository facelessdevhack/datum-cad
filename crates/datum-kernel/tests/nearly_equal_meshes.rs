//! What two bodies in nearly the same place share, one or both of them made of triangles: the work is bounded, and where
//! nobody can tell the volume it is told between which two it lies.

use datum_kernel::{
    import_stl, new_ctx, set_shared_work_limit, set_work_limit, Digests, OcctCtx, UniquePtr,
};
use std::f64::consts::{PI, TAU};
use std::fmt::Write;
use std::sync::{Mutex, MutexGuard, PoisonError};

/// The limits of work belong to the whole program: one test after the other, and each begins with those of the kernel.
fn limits() -> MutexGuard<'static, ()> {
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());
    let turn = ONE_AT_A_TIME.lock();
    set_work_limit(1_000_000_000, 1_000_000);
    set_shared_work_limit(2_000_000_000);
    turn.unwrap_or_else(PoisonError::into_inner)
}

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

type Triangle = [[f64; 3]; 3];

/// The triangles between `u` times `v` points of a surface, which is closed in the first direction and, if `round`, in the
/// second one.
fn triangles(
    u: usize,
    v: usize,
    round: bool,
    at: impl Fn(f64, usize) -> [f64; 3],
) -> Vec<Triangle> {
    let point = |i: usize, j: usize| {
        at(
            TAU * (i % u) as f64 / u as f64,
            if round { j % v } else { j },
        )
    };
    let mut out = Vec::new();
    for i in 0..u {
        for j in 0..if round { v } else { v - 1 } {
            let [a, b, c, d] = [
                point(i, j),
                point(i + 1, j),
                point(i + 1, j + 1),
                point(i, j + 1),
            ];
            out.extend(
                [[a, b, c], [a, c, d]]
                    .into_iter()
                    .filter(|[a, b, c]| a != b && b != c && a != c),
            );
        }
    }
    out
}

/// A ring around Z with `u` times `v` corners on a torus of these radii, turned about Z.
fn ring(big: f64, small: f64, u: usize, v: usize, turn: f64) -> Vec<Triangle> {
    triangles(u, v, true, |angle, j| {
        let (sin, cos) = (angle + turn).sin_cos();
        let (up, out) = (TAU * j as f64 / v as f64).sin_cos();
        let far = big + small * out;
        [far * cos, far * sin, small * up]
    })
}

fn volume(mesh: &[Triangle]) -> f64 {
    let det = |[a, b, c]: &Triangle| {
        a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    mesh.iter().map(det).sum::<f64>() / 6.0
}

/// The mesh as the arena has it when it comes from a file.
fn read(c: &mut UniquePtr<OcctCtx>, name: &str, mesh: &[Triangle]) -> usize {
    let mut text = "solid x\n".to_string();
    for t in mesh {
        text.push_str("facet normal 0 0 0\nouter loop\n");
        for [x, y, z] in t {
            writeln!(text, "vertex {x:.17e} {y:.17e} {z:.17e}").unwrap();
        }
        text.push_str("endloop\nendfacet\n");
    }
    text.push_str("endsolid x\n");
    let path = std::env::temp_dir().join(format!("nearly_equal_{}_{name}.stl", std::process::id()));
    std::fs::write(&path, text).unwrap();
    let made = import_stl(c.pin_mut(), path.to_str().unwrap())
        .unwrap()
        .handle;
    std::fs::remove_file(&path).unwrap();
    made
}

/// The two volumes of a message `BETWEEN:<low>:<high>:<why>`, and why.
fn between(told: &str) -> (f64, f64, &str) {
    let mut parts = told
        .strip_prefix("BETWEEN:")
        .unwrap_or_else(|| panic!("{told}"))
        .splitn(3, ':');
    let mut number = || parts.next().unwrap().parse::<f64>().unwrap();
    (number(), number(), parts.next().unwrap())
}

#[test]
fn what_nearly_equal_bodies_share() {
    let _turn = limits();
    let mut c = ctx();

    // (#181) A mesh and the same one turned by a hair: corners that lie side by side were joined, then those beside them, and
    // so on, a whole intersection of all lines each time.
    let mesh = ring(20.0, 5.0, 52, 19, 0.0);
    let right = volume(&mesh);
    let still = read(&mut c, "still", &mesh);
    for turn in [5e-5, 5e-6, 5e-7] {
        let turned = read(&mut c, "turned", &ring(20.0, 5.0, 52, 19, turn));
        // (Such a pair takes 15 to 35 million steps.)
        set_work_limit(100_000_000, 0);
        let shared = c
            .common_volume(still, turned)
            .unwrap_or_else(|e| panic!("turned by {turn:e}: {}", e.what()));
        // No point moves by more than 25 mm times the angle, and the surface has less than 4000 mm2.
        assert!(
            shared <= right + 1e-6 && shared >= right - 1e5 * turn - 1e-6,
            "turned by {turn:e}: {shared} of {right}"
        );
    }

    // (#206) A bar of 12000 triangles on a post.
    let bar = triangles(1000, 8, false, |angle, j| {
        let far = if j == 0 || j == 7 { 0.0 } else { 4.0 };
        let along = [0.0, 0.0, 12.0, 24.0, 36.0, 48.0, 60.0, 60.0][j];
        [along - 30.0, far * angle.cos(), far * angle.sin()]
    });
    let bar = read(&mut c, "bar", &bar);
    let post = c.pin_mut().cylinder(12.0, 40.0).unwrap();
    let post = c.pin_mut().translate(post, 0.0, 0.0, -20.0).unwrap();
    set_work_limit(100_000_000, 0);
    let shared = c.common_volume(bar, post).unwrap();
    // Two round bars that cross at right angles: the integral over y = 4 sin(t) of their widths there. (The mesh lies
    // within the bar by some millionths of its volume.)
    let steps = 400;
    let slice = |k: i32| {
        let (sin, cos) = (PI * ((f64::from(k) + 0.5) / f64::from(steps) - 0.5)).sin_cos();
        64.0 * cos * cos * (36.0 - 16.0 * sin * sin).sqrt() * PI / f64::from(steps)
    };
    let right: f64 = (0..steps).map(slice).sum();
    assert!((shared / right - 1.0).abs() < 1e-4, "{shared} of {right}");
    set_work_limit(1_000_000_000, 1_000_000);

    // (#238) A mesh in the body it was made from. What that takes is bounded, and then it is told what is certain.
    let ball = c.pin_mut().sphere(24.0).unwrap();
    let mesh = triangles(40, 21, false, |angle, j| {
        let (sin, cos) = (PI * j as f64 / 20.0).sin_cos();
        // (All corners at a pole are one.)
        let sin = if j % 20 == 0 { 0.0 } else { sin };
        [
            12.0 * sin * angle.cos(),
            12.0 * sin * angle.sin(),
            -12.0 * cos,
        ]
    });
    let right = volume(&mesh);
    let inside = read(&mut c, "inside", &mesh);
    set_shared_work_limit(1_000_000);
    let told = c.common_volume(inside, ball).unwrap_err();
    let (low, high, why) = between(told.what());
    assert!(why.contains("E0519"), "{why}");
    assert!(
        low > 0.5 * right && low < right && high >= right - 1e-6 && high < 1.001 * right,
        "{low} to {high}, {right}"
    );
    // The list of overlaps in a group has them as well.
    let group = c.pin_mut().compound(&[inside, ball]).unwrap();
    let pair = c.pin_mut().interference_within(group).unwrap();
    assert!(
        (pair[0] - pair[1] - low).abs() < 1e-6 && (pair[0] + pair[1] - high).abs() < 1e-6,
        "{pair:?}"
    );
    let mut unknown = Vec::new();
    let pair = c.volume_overlaps(group, &mut unknown).unwrap();
    assert!(
        (pair[0] - pair[1] - low).abs() < 1e-6 && unknown[0].contains("E0519"),
        "{pair:?} {unknown:?}"
    );

    // The boolean may use up all the work of its operation: what is certain is told all the same, also of the pairs that
    // come after it.
    let away = [inside, ball].map(|h| c.pin_mut().translate(h, 100.0, 0.0, 0.0).unwrap());
    let two = [[inside, away[0]], [ball, away[1]]].map(|of| c.pin_mut().compound(&of).unwrap());
    let four = c.pin_mut().compound(&two).unwrap();
    set_shared_work_limit(2_000_000_000);
    set_work_limit(1_000_000, 0);
    let told = c.common_volume(inside, ball).unwrap_err();
    assert_eq!(between(told.what()).0, low, "{}", told.what());
    assert_eq!(between(told.what()).1, high, "{}", told.what());
    let told = c.common_volume(two[0], two[1]).unwrap_err();
    let (least, most, why) = between(told.what());
    assert!(
        why.contains("E0519") && least == low && (most - 2.0 * high).abs() < 1e-6,
        "{}",
        told.what()
    );
    let pairs = c.pin_mut().interference_within(four).unwrap();
    // (By pair eleven numbers, two volumes and two paths of two solids with their lengths.)
    let of = |pairs: &[f64], k: usize| {
        [
            pairs[19 * k] - pairs[19 * k + 1],
            pairs[19 * k] + pairs[19 * k + 1],
        ]
    };
    assert_eq!(pairs.len(), 38, "{pairs:?}");
    let mut unknown = Vec::new();
    let added_up = c.volume_overlaps(four, &mut unknown).unwrap();
    assert_eq!(unknown.len(), 2, "{unknown:?}");
    for k in 0..2 {
        assert!(
            unknown[k].contains("E0519") && unknown[k].contains("after 1 million"),
            "{unknown:?}"
        );
        for [least, most] in [of(&pairs, k), of(&added_up, k)] {
            assert!(
                (least - low).abs() < 1e-6 && (most - high).abs() < 1e-6,
                "{least} to {most}"
            );
        }
    }

    // In a batch each pair has its own limit, whichever thread asks for it.
    let (one, other) = ([inside, away[0]], [ball, away[1]]);
    for threads in [1, 2, 4] {
        let (mut codes, mut errors) = (Vec::new(), Vec::new());
        c.pin_mut()
            .exact_pairs(
                &one,
                &other,
                &[0, 0],
                1e-3,
                threads,
                &mut codes,
                &mut errors,
            )
            .unwrap_or_else(|e| panic!("{threads} threads: {}", e.what()));
        // (By pair nothing of the first question and the words of the second one.)
        for told in [&errors[1], &errors[3]] {
            let (least, most, _) = between(told);
            assert!(
                (least - low).abs() < 1e-6 && (most - high).abs() < 1e-6,
                "{told}"
            );
        }
    }

    // (#129) However many faces they have, what an operation may do ends: at five times what the smallest one may do.
    set_work_limit(200_000, 1_000_000);
    let told = c.pin_mut().intersect(inside, ball).unwrap_err();
    assert!(told.what().contains("after 1 million"), "{}", told.what());
}

/// A large block and thousands of small ones in a hall, one of them on its wall, where only a boolean could tell what the
/// two share, and none may run: each small one is less than half of the last digit of the sum.
#[test]
fn a_range_holds_what_many_small_ones_add_to_a_large_one() {
    let _turn = limits();
    let mut c = ctx();
    let side = 0.03125;
    let mut blocks = vec![c.pin_mut().box3(1e4, 1e4, 1e4).unwrap()];
    let small = c.pin_mut().box3(side, side, side).unwrap();
    for k in 0..4096_u32 {
        let at = [k % 64, k / 64].map(|k| 1.0 + f64::from(k));
        blocks.push(c.pin_mut().translate(small, at[0], at[1], -1.0).unwrap());
    }
    blocks.push(c.pin_mut().translate(small, 1.0, 1.0, -10.0).unwrap());
    let blocks = c.pin_mut().compound(&blocks).unwrap();
    let hall = c.pin_mut().box3(10020.0, 10020.0, 10020.0).unwrap();
    let hall = c.pin_mut().translate(hall, -10.0, -10.0, -10.0).unwrap();
    set_shared_work_limit(0);
    let told = c.common_volume(blocks, hall).unwrap_err();
    let (low, high, _) = between(told.what());
    // (The large one is a whole number, and so is that times 32768 of the others: this subtraction is exact.)
    let small_ones = 4097.0 * side * side * side;
    // Nor is the range wider than the 1e-11 of the volume that any sum of the kernel may be off by.
    assert!(low <= 1e12 && 1e12 - low < 11.0, "{low}");
    assert!(high - 1e12 >= small_ones && high - 1e12 < 11.0, "{high}");
}

/// Two plates in one place, too thin for a ball: they may share nothing, and never more than one of them.
#[test]
fn a_group_that_may_share_nothing_has_its_range() {
    let _turn = limits();
    let mut c = ctx();
    let plate = c.pin_mut().box3(10.0, 10.0, 0.001).unwrap();
    let other = c.pin_mut().translate(plate, 0.0, 0.0, 0.0).unwrap();
    let group = c.pin_mut().compound(&[plate, other]).unwrap();
    set_shared_work_limit(0);
    let told = c.pin_mut().interference_within(group).unwrap_err();
    let (low, high, why) = between(told.what());
    assert!(why.contains("E0519"), "{why}");
    assert!(
        low == 0.0 && (0.1..0.1001).contains(&high),
        "{low} to {high}"
    );
}
