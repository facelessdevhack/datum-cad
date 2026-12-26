//! Bodies that touch themselves along a circle, along a line and in a point: their STL is closed, and is the same body
//! when it is read back.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use datum_kernel::{import_stl, new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// Numbers that look random, the same ones each time.
struct Numbers(u64);

impl Numbers {
    fn between(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        low + (high - low) * ((self.0 >> 33) as f64 / (1_u64 << 31) as f64)
    }
}

/// A ring round the Z axis: a circle of radius `r` about the point at `far` from the axis, and at `up`.
fn ring(c: &mut UniquePtr<OcctCtx>, far: f64, r: f64, up: f64) -> usize {
    let circle = c.pin_mut().profile_ellipse(r, r).unwrap();
    let ring = c
        .pin_mut()
        .revolve_profile(circle, -far, 0.0, 0.0, 1.0, TAU)
        .unwrap();
    c.pin_mut().translate(ring, 0.0, 0.0, up).unwrap()
}

/// Cuts from `body` the `tool` moved to x, y.
fn cut(c: &mut UniquePtr<OcctCtx>, body: usize, tool: usize, x: f64, y: f64) -> usize {
    let tool = c.pin_mut().translate(tool, x, y, 0.0).unwrap();
    c.pin_mut().cut(body, tool).unwrap()
}

/// The area that two circles of the radii `a` and `b` share, `off` apart.
fn shared(a: f64, b: f64, off: f64) -> f64 {
    if off <= (a - b).abs() {
        return PI * a.min(b).powi(2);
    }
    let part = |a: f64, b: f64| {
        let x = (off * off + a * a - b * b) / (2.0 * off);
        a * a * (x / a).acos() - x * (a * a - x * x).sqrt()
    };
    part(a, b) + part(b, a)
}

/// One of ten kinds of a body that touches itself, and its volume.
fn body(c: &mut UniquePtr<OcctCtx>, kind: usize, n: &mut Numbers) -> (usize, f64) {
    let (r, far) = (n.between(0.8, 3.0), n.between(4.0, 9.0));
    let up = n.between(1.0, 3.0);
    let ball = 4.0 / 3.0 * PI * r.powi(3);
    let hollow = 2.0 * PI * PI * far * r * r;
    let (wide, high) = (2.0 * (far + r + up), 2.0 * r + up);
    let disc = PI / 4.0 * wide * wide * high;
    let (x, y) = (n.between(-0.5, 0.5) * up, n.between(-0.5, 0.5) * up);
    let long = n.between(5.0, 30.0);
    match kind {
        // Along a circle: a ring in a disc that reaches to its bottom, to bottom and top, and to its wall.
        0 => {
            let (disc_, ring) = (
                c.pin_mut().cylinder(wide, high).unwrap(),
                ring(c, far, r, r),
            );
            (cut(c, disc_, ring, x, y), disc - hollow)
        }
        // There it reaches to the rim as well: the hole in the wall ends in two points as sharp as a needle, and what is
        // left of the bottom beside it too.
        1 => {
            let half = 0.5 * wide;
            let off = half - far;
            let turned = n.between(0.0, TAU);
            let whole = c.pin_mut().cylinder(wide, high).unwrap();
            let ring = ring(c, far, r, r);
            let h = cut(c, whole, ring, off * turned.cos(), off * turned.sin());
            // Slices between the bottom and the top of the ring, close together at both.
            const SLICES: usize = 4000;
            let step = PI / SLICES as f64;
            let gone = (0..SLICES).map(|k| (k as f64 + 0.5) * step).map(|t| {
                let w = r * t.sin();
                (shared(half, far + w, off) - shared(half, far - w, off)) * w * step
            });
            (h, disc - gone.sum::<f64>())
        }
        2 => {
            let disc_ = c.pin_mut().cylinder(wide, 2.0 * r).unwrap();
            let ring = ring(c, far, r, r);
            (
                cut(c, disc_, ring, x, y),
                PI / 4.0 * wide * wide * 2.0 * r - hollow,
            )
        }
        3 => {
            let disc_ = c.pin_mut().cylinder(2.0 * (far + r), high).unwrap();
            let ring = ring(c, far, r, 0.5 * high);
            (
                cut(c, disc_, ring, 0.0, 0.0),
                PI * (far + r).powi(2) * high - hollow,
            )
        }
        // Along a line: a hole that reaches to the side of a plate, two holes that touch, and two boxes on one edge.
        4 => {
            let plate = c.pin_mut().box3(wide, 2.0 * wide, long).unwrap();
            let hole = c.pin_mut().cylinder(2.0 * r, long).unwrap();
            (
                cut(c, plate, hole, r, wide + x),
                wide * 2.0 * wide * long - PI * r * r * long,
            )
        }
        5 => {
            let plate = c.pin_mut().box3(4.0 * wide, wide, long).unwrap();
            let hole = c.pin_mut().cylinder(2.0 * r, long).unwrap();
            let one = cut(c, plate, hole, wide, 0.5 * wide);
            let hole = c.pin_mut().cylinder(2.0 * up, long).unwrap();
            let both = cut(c, one, hole, wide + r + up, 0.5 * wide);
            (
                both,
                4.0 * wide * wide * long - PI * (r * r + up * up) * long,
            )
        }
        6 => {
            let a = c.pin_mut().box3(far, r, long).unwrap();
            let b = c.pin_mut().box3(up, far, long).unwrap();
            let b = c.pin_mut().translate(b, far, r, 0.0).unwrap();
            (c.pin_mut().fuse(a, b).unwrap(), far * (r + up) * long)
        }
        // In a point: a ball that reaches to the top of a plate, a cone with its tip there, and two balls in it that touch.
        7 => {
            let plate = c.pin_mut().box3(wide, wide, high).unwrap();
            let hole = c.pin_mut().sphere(2.0 * r).unwrap();
            let hole = c.pin_mut().translate(hole, 0.0, 0.0, high - r).unwrap();
            (
                cut(c, plate, hole, 0.5 * wide, 0.5 * wide + y),
                wide * wide * high - ball,
            )
        }
        8 => {
            let plate = c.pin_mut().box3(wide, wide, high).unwrap();
            let hole = c.pin_mut().cone(r, 0.0, high).unwrap();
            (
                cut(c, plate, hole, 0.5 * wide, 0.5 * wide + y),
                wide * wide * high - PI / 3.0 * r * r * high,
            )
        }
        _ => {
            let plate = c.pin_mut().box3(2.0 * wide, wide, high).unwrap();
            let hole = c.pin_mut().sphere(2.0 * r).unwrap();
            let hole = c.pin_mut().translate(hole, 0.0, 0.0, 0.5 * high).unwrap();
            let one = cut(c, plate, hole, 0.5 * wide, 0.5 * wide);
            (
                cut(c, one, hole, 0.5 * wide + 2.0 * r, 0.5 * wide),
                2.0 * wide * wide * high - 2.0 * ball,
            )
        }
    }
}

/// How many sides of triangles in the text of an STL file have none beside them, by the digits that are written.
fn open_sides(text: &str) -> usize {
    let corners: Vec<&str> = text
        .lines()
        .filter_map(|l| l.trim().strip_prefix("vertex"))
        .collect();
    let mut sides: BTreeMap<(&str, &str), i32> = BTreeMap::new();
    for &[p, q, r] in corners.as_chunks().0 {
        for (a, b) in [(p, q), (q, r), (r, p)] {
            *sides.entry((a.min(b), a.max(b))).or_default() += (a < b) as i32 - (b < a) as i32;
        }
    }
    sides.values().filter(|n| **n != 0).count()
}

#[test]
fn a_body_that_touches_itself_has_a_closed_mesh() {
    const WITHIN: f64 = 0.02;
    let mut n = Numbers(87);
    let (mut wrong, mut refused) = (Vec::new(), 0);
    for k in 0..30 {
        let mut c = ctx();
        let (mut h, volume) = body(&mut c, k % 10, &mut n);
        // Every second one stands slanted, so that no coordinate is a round number.

        if k >= 20 {
            h = c
                .pin_mut()
                .rotate(h, 0.48, -0.6, 0.64, n.between(0.1, 3.0))
                .unwrap();
            h = c
                .pin_mut()
                .translate(h, n.between(-90.0, 90.0), 7.0, 300.0)
                .unwrap();
        }
        let exact = c.volume(h).unwrap();
        let path = std::env::temp_dir().join(format!("touching-{}-{k}.stl", std::process::id()));
        let path = path.to_str().unwrap();
        let written = c.write_stl(h, path, WITHIN);
        let mut told = format!("{k}: volume {volume:.4}, of the body {exact:.4}");
        let mut good = (exact - volume).abs() < 1e-5 * volume;
        match written {
            // The mesher, as OpenCASCADE's, can leave a hole at a needle. Then there is no file.
            Err(e) if k % 10 == 1 && e.what().contains("would not be closed") => refused += 1,
            Err(e) => (told, good) = (format!("{told}, {}", e.what()), false),
            Ok(_) => {
                let open = open_sides(&std::fs::read_to_string(path).unwrap());
                let read = import_stl(c.pin_mut(), path).unwrap().handle;
                let area = c.pin_mut().surface_area(h).unwrap();
                let told_of = c.pin_mut().survey(read).unwrap();
                // The last nine: open shells, loose faces, their free and unbalanced edges, whether they run through
                // themselves, and four errors.
                let left_out = &told_of[told_of.len() - 9..told_of.len() - 4];
                good &= open == 0 && left_out.iter().all(|x| *x == 0.0);
                good &= (told_of[0] - volume).abs() <= WITHIN * area;
                told += &format!(
                    ", {open} open sides, read back {:.4}, left out {left_out:?}",
                    told_of[0]
                );
                std::fs::remove_file(path).unwrap();
            }
        }
        if !good {
            wrong.push(told);
        }
    }
    assert!(refused <= 1, "{refused} of 3 needles are refused");
    assert!(
        wrong.is_empty(),
        "{} of 30:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// A cylinder that stands against a flat wall and shares a part of its height with it: the line of contact begins at an
/// edge of the wall and ends at the rim of the cylinder. They share no volume.
#[test]
fn a_cylinder_and_a_wall_that_is_not_as_high_are_two_bodies() {
    let mut n = Numbers(132);
    for turn in 0..24 {
        let mut c = ctx();
        let (d, h) = (n.between(2.0, 8.0), n.between(4.0, 9.0));
        let (wide, deep, high) = (
            n.between(5.0, 12.0),
            n.between(5.0, 12.0),
            n.between(8.0, 12.0),
        );
        // The bevel all round the wall, or none.
        let bevel = [0.0, n.between(0.3, 2.0)][turn % 2];
        let up = n.between(-0.9, 0.9) * h - [0.0, high][turn / 2 % 2];
        let up = if up < 0.0 && up + high > h {
            0.4 * h
        } else {
            up
        };
        let cylinder = c.pin_mut().cylinder(d, h).unwrap();
        let (y, z) = (deep, high);
        let outline = [
            [bevel, 0.0],
            [y - bevel, 0.0],
            [y, bevel],
            [y, z - bevel],
            [y - bevel, z],
            [bevel, z],
            [0.0, z - bevel],
            [0.0, bevel],
        ];
        let points: Vec<f64> = match bevel > 0.0 {
            true => outline.concat(),
            false => [[0.0, 0.0], [y, 0.0], [y, z], [0.0, z]].concat(),
        };
        // Drawn in y and z, and put up along x.
        let wall = c.pin_mut().profile(&points).unwrap();
        let wall = c.pin_mut().extrude(wall, wide).unwrap();
        let third = TAU / 3.0;
        let wall = c.pin_mut().rotate(wall, 1.0, 1.0, 1.0, third).unwrap();
        let wall = c
            .pin_mut()
            .translate(wall, -0.4 * wide, d / 2.0, up)
            .unwrap();
        let right = PI / 4.0 * d * d * h + wide * (y * z - 2.0 * bevel * bevel);
        for (a, b) in [(cylinder, wall), (wall, cylinder)] {
            let both = c
                .pin_mut()
                .fuse(a, b)
                .unwrap_or_else(|e| panic!("{turn}: {e:?}"));
            let volume = c.volume(both).unwrap();
            assert!(
                (volume - right).abs() < 1e-6 * right,
                "{turn}: {volume} is not {right}"
            );
        }
    }
}
