//! Two rings that cross, the middle of one as high as the top of the other (#281). Its outermost and its innermost circle
//! touch the other ring there. What the two share is summed up from slices, and the triangles are closed.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

/// A ring round an upright axis: how far its section is from the axis, the radius of that, and where its middle is.
type Ring = (f64, f64, [f64; 3]);

fn made(c: &mut UniquePtr<OcctCtx>, (far, r, at): Ring) -> usize {
    let halves = [
        [r, 0.0, 1.0, 0.0, r, 0.0, 0.0],
        [-r, 0.0, 1.0, 0.0, -r, 0.0, 0.0],
    ];
    let circle = c.pin_mut().profile_outline(halves.as_flattened()).unwrap();
    let ring = c
        .pin_mut()
        .revolve_profile(circle, -far, 0.0, 0.0, 1.0, TAU)
        .unwrap();
    c.pin_mut().translate(ring, at[0], at[1], at[2]).unwrap()
}

/// Where the line along X at `y` and `z` is inside of a ring.
fn slice((far, r, at): Ring, y: f64, z: f64) -> [[f64; 2]; 2] {
    let half = (r * r - (z - at[2]).powi(2)).max(0.0).sqrt();
    let x = |r: f64| (r * r - (y - at[1]).powi(2)).max(0.0).sqrt();
    let (inner, outer) = (x(far - half), x(far + half));
    [
        [at[0] - outer, at[0] - inner],
        [at[0] + inner, at[0] + outer],
    ]
}

fn shared(a: Ring, b: Ring) -> f64 {
    let (n, m) = (400, 4000);
    let (low, high) = (b.2[2] - b.1, b.2[2] + b.1);
    let (dz, reach) = ((high - low) / f64::from(n), b.0 + b.1);
    let dy = 2.0 * reach / f64::from(m);
    let mut sum = 0.0;
    for i in 0..n {
        for j in 0..m {
            let z = low + (f64::from(i) + 0.5) * dz;
            let y = b.2[1] - reach + (f64::from(j) + 0.5) * dy;
            for p in slice(a, y, z) {
                for q in slice(b, y, z) {
                    sum += (p[1].min(q[1]) - p[0].max(q[0])).max(0.0);
                }
            }
        }
    }
    sum * dz * dy
}

/// The volume inside of the triangles. They have to be closed.
fn inside(positions: &[f64], indices: &[u32]) -> f64 {
    let at = |i: u32| -> [f64; 3] { std::array::from_fn(|k| positions[3 * i as usize + k]) };
    let mut sides: BTreeMap<[[u64; 3]; 2], i32> = BTreeMap::new();
    let mut volume = 0.0;
    for t in indices.chunks_exact(3) {
        let [a, b, c] = [at(t[0]), at(t[1]), at(t[2])];
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0]))
            / 6.0;
        for (p, q) in [(a, b), (b, c), (c, a)] {
            let (p, q) = (p.map(f64::to_bits), q.map(f64::to_bits));
            if p != q {
                *sides.entry([p.min(q), p.max(q)]).or_default() += if p < q { 1 } else { -1 };
            }
        }
    }
    assert!(sides.values().all(|&n| n == 0), "the triangles are open");
    volume
}

#[test]
fn rings_that_touch_each_other_where_they_cross_are_built_and_have_closed_triangles() {
    let pairs: [(Ring, Ring); 2] = [
        // The design of the issue. An arc of 0.0015 mm that lies on both was drawn 3.4 mm beside one of them.
        ((15.0, 3.0, [0.0; 3]), (10.0, 2.0, [3.0; 3])),
        // Holes of a face touch its outline. In the parameters of the face they crossed it by 5e-11.
        ((18.5, 1.5, [0.0; 3]), (18.0, 4.0, [18.0, 22.5, 1.5])),
    ];
    for (a, b) in pairs {
        let common = shared(a, b);
        let [va, vb] = [a, b].map(|(far, r, _)| 2.0 * PI * PI * far * r * r);
        let mut c = new_ctx(Digests {
            mesh_key: |_, _| false,
            face_key: |_| [0; 32],
        });
        let (x, y) = (made(&mut c, a), made(&mut c, b));
        let bodies = [
            ("fuse", c.pin_mut().fuse(x, y), va + vb - common),
            ("cut", c.pin_mut().cut(x, y), va - common),
            ("common", c.pin_mut().intersect(x, y), common),
        ];
        for (what, body, right) in bodies {
            let what = format!("{what} of {a:?} and {b:?}");
            let body = body.unwrap_or_else(|e| panic!("{what}: {}", e.what()));
            let volume = c.volume(body).unwrap();
            let off = (volume - right).abs();
            assert!(off < 1e-3 * common, "{what}: {volume}, right is {right}");
            assert!(
                c.volume_error(body).unwrap() < 1e-6,
                "{what}: measured loosely"
            );
            let area = c.pin_mut().surface_area(body).unwrap();
            let (mut positions, mut indices) = (Vec::new(), Vec::new());
            c.pin_mut()
                .triangulate(body, 0.01, &mut positions, &mut indices)
                .unwrap_or_else(|e| panic!("{what}: {}", e.what()));
            let off = (inside(&positions, &indices) - volume).abs();
            assert!(
                off < 0.01 * area,
                "{what}: the triangles are off by {off} mm3"
            );
        }
    }
}
