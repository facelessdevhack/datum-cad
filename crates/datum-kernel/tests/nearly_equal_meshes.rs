//! What two bodies in nearly the same place share, one or both of them made of triangles: the work is bounded, and where
//! nobody can tell the volume it is told between which two it lies.

use datum_kernel::{
    import_stl, new_ctx, set_shared_work_limit, set_work_limit, Digests, OcctCtx, UniquePtr,
};
use std::f64::consts::{PI, TAU};
use std::fmt::Write;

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

/// One test, because the limits of work belong to the whole program.
#[test]
fn what_nearly_equal_bodies_share() {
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
}
