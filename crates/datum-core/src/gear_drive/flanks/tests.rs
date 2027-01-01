use super::*;
use crate::gear::{AnyGear, GearTeeth};
use crate::ir::ShapeId;
use std::f64::consts::PI;

fn gear(teeth: u32, backlash: f64) -> Gear {
    Gear {
        shape: ShapeId(0),
        operand: ShapeId(0),
        form: GearTeeth {
            module: 1.0,
            teeth,
            pressure_angle: 20f64.to_radians(),
            width: 4.0,
            helix_angle: 0.0,
            backlash,
            ring: false,
        },
        worm: None,
        bevel: None,
    }
}

/// The side faces of the drawn gear, each between the heights that `z` gives for the edge `(tooth, radius at its
/// ends)`, two triangles for each, looking out.
fn sides(of: &Gear, z: impl Fn(usize, [f64; 2]) -> [f64; 2]) -> TriMesh {
    let outline = of.outline();
    let of_tooth = outline.len() / of.teeth as usize;
    let mut mesh = TriMesh {
        positions: Vec::new(),
        tris: Vec::new(),
    };
    for (k, p) in outline.iter().enumerate() {
        let q = &outline[(k + 1) % outline.len()];
        let [lo, hi] = z(k / of_tooth, [p.0.hypot(p.1), q.0.hypot(q.1)]);
        let first = mesh.positions.len() as u32;
        mesh.positions.extend([
            [p.0, p.1, lo],
            [q.0, q.1, lo],
            [q.0, q.1, hi],
            [p.0, p.1, hi],
        ]);
        mesh.tris
            .extend([[first, first + 1, first + 2], [first, first + 2, first + 3]]);
    }
    mesh
}

#[test]
fn a_whole_gear_has_one_kind_of_flank_from_the_rack_tangency_to_the_tip() {
    for of in [gear(18, 0.0), gear(18, 0.2), gear(60, 0.0)] {
        // On the base tangent the cutting line ends at pitch minus h / sin α.
        let z = f64::from(of.teeth);
        let (s, c) = 20f64.to_radians().sin_cos();
        let h = 1.25 - 0.38 * (1.0 - s);
        let from = (0.5 * z * c).hypot(0.5 * z * s - h / s);
        let stand = Transform::translation(3.0, -2.0, 7.0)
            .compose(&Transform::rotation(1.0, 2.0, 0.5, 0.7).expect("an axis"));
        let mut mesh = sides(&of, |_, _| [0.0, 4.0]);
        for p in &mut mesh.positions {
            *p = stand.apply(*p);
        }
        let got = Flanks::of(&of, &mesh, &stand);
        assert_eq!(got.of, vec![[0, 0]; of.teeth as usize]);
        let [flank] = &got.kinds[..] else {
            panic!("{:?}", got.kinds);
        };
        let [strip] = &flank[..] else {
            panic!("{flank:?}");
        };
        assert!((strip.r[0] - from).abs() < 1e-6, "{strip:?}, {from}");
        assert!((strip.r[1] - (0.5 * z + 1.0)).abs() < 1e-6, "{strip:?}");
        assert_eq!(strip.z, [[0.0, 4.0]]);
        assert_eq!(got.of, Flanks::drawn(&of).of);
    }
}

// Value: protects=a face that lies on a drawn flank and looks into the tooth is no flank; fails_when=only the place of
// a face is asked; why_new=new; seam=Flanks::of
#[test]
fn a_face_that_looks_the_other_way_is_no_flank() {
    let of = gear(18, 0.0);
    let mut mesh = sides(&of, |_, _| [0.0, 4.0]);
    mesh.tris.iter_mut().for_each(|t| t.swap(1, 2));
    assert_eq!(
        Flanks::of(&of, &mesh, &Transform::IDENTITY).kinds,
        [Flank::new()]
    );
}

#[test]
fn what_is_taken_from_one_flank_is_told_of_that_flank() {
    let of = gear(18, 0.0);
    // Tooth 5, behind (its side that comes first in the outline): nothing below 1.5 mm outside the pitch circle.
    let outline = of.outline();
    let of_tooth = outline.len() / 18;
    let mesh = {
        let mut mesh = sides(&of, |_, _| [0.0, 4.0]);
        for k in 5 * of_tooth..5 * of_tooth + of_tooth / 2 {
            for corner in 0..2 {
                let p = &mut mesh.positions[4 * k + corner];
                if p[0].hypot(p[1]) >= 9.0 {
                    p[2] = 1.5;
                }
            }
        }
        mesh
    };
    let got = Flanks::of(&of, &mesh, &Transform::IDENTITY);
    for (tooth, sides) in got.of.iter().enumerate() {
        let ahead = &got.kinds[sides[0]];
        assert_eq!(ahead[0].z, [[0.0, 4.0]], "tooth {tooth} ahead");
        let behind = got.kinds[sides[1]].last().expect("a strip");
        let want = if tooth == 5 { [1.5, 4.0] } else { [0.0, 4.0] };
        let there = behind.z[0];
        assert!(
            (there[0] - want[0]).abs() < 1e-6 && there[1] == want[1],
            "tooth {tooth}: {behind:?}"
        );
    }
}

// Value: protects=a strip never holds what a slanting cut took; fails_when=a piece that is there in part counts as
// whole; why_new=new; seam=strips
#[test]
fn a_slanting_cut_leaves_less_than_is_there_and_not_much_less() {
    // Of the rectangle 1 mm by 4 mm the triangle below its diagonal is there.
    let piece: Piece = [[9.0, 0.0], [10.0, 0.0], [9.0, 4.0]];
    let got = strips(&[piece], [[9.0, 10.0], [0.0, 4.0]]);
    let mut area = 0.0;
    for strip in &got {
        assert_eq!(strip.z.len(), 1, "{strip:?}");
        let top = strip.z[0][1];
        assert!(top <= 4.0 * (10.0 - strip.r[1]) + 0.01, "{strip:?}");
        area += (strip.r[1] - strip.r[0]) * top;
    }
    assert!(area > 1.7 && area < 2.0, "{area}");
}

// Value: protects=a hole in a long flank is seen however small a part of the flank it is; fails_when=what may be missing
// grows with the whole flank; why_new=a groove across the whole face of a narrow mate was not seen; seam=none
#[test]
fn a_small_groove_in_a_long_flank_is_not_overlooked() {
    // 1.6 mm by 40 mm without 0.18 mm by 0.3 mm: 0.08 % of it.
    let (r, z) = ([9.4, 11.0], [0.0, 40.0]);
    let (gone_r, gone_z) = ([9.99, 10.17], [10.0, 10.3]);
    let rect = |r: [f64; 2], z: [f64; 2]| -> [Piece; 2] {
        [
            [[r[0], z[0]], [r[1], z[0]], [r[1], z[1]]],
            [[r[0], z[0]], [r[1], z[1]], [r[0], z[1]]],
        ]
    };
    let left = [
        rect([r[0], gone_r[0]], z),
        rect([gone_r[1], r[1]], z),
        rect(gone_r, [z[0], gone_z[0]]),
        rect(gone_r, [gone_z[1], z[1]]),
    ];
    let got = strips(&left.concat(), [r, z]);
    let in_it = got.iter().filter(|s| s.r[0] < 10.16 && s.r[1] > 10.0);
    for s in in_it.clone() {
        assert_eq!(s.z, [[0.0, 10.0], [10.3, 40.0]], "{got:?}");
    }
    assert_eq!(in_it.count(), 1, "{got:?}");
}

/// A gear of 20 teeth whose teeth turn by `twist` (rad) over its 8.8 mm.
fn leaning(twist: f64) -> Gear {
    let mut of = gear(20, 0.0);
    of.form.width = 8.8;
    of.form.helix_angle = (twist * 10.0 / 8.8).atan();
    of
}

#[test]
fn the_screw_keeps_the_same_tip_after_facing() {
    // At 0.4 mm and 4.4 mm, turn the vertices of a 0.4 mm thick
    // slice about Z. The radius is 20/2 + 1 at either end.
    let of = leaning(0.2399);
    for foot in [0.0, 4.0] {
        let mut mesh = sides(&of, |_, _| [foot, foot + 0.4]);
        for p in &mut mesh.positions {
            let (s, c) = (0.2399 * p[2] / 8.8).sin_cos();
            *p = [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
        }
        let got = Flanks::of(&of, &mesh, &Transform::IDENTITY);
        for f in got.kinds {
            let last = f.last().expect("tip");
            assert!((last.r[1] - 11.0).abs() < 1e-8);
            assert_eq!(last.z, [[foot, foot + 0.4]]);
        }
    }
}

#[test]
fn fine_steps_in_a_flank_are_not_counted_twice() {
    let steps = (0..15).map(|k| Strip {
        r: [
            10.224 + 0.008 * f64::from(k),
            10.224 + 0.008 * f64::from(k + 1),
        ],
        z: vec![[0.0, if k % 2 == 0 { 0.65 } else { 0.75 }]],
    });
    let mut flank: Flank = vec![Strip {
        r: [9.5, 10.224],
        z: vec![[0.0, 1.1]],
    }];
    flank.extend(steps);
    let got = by_height(&flank, [], |_, r| r);
    // Side by side, and without a gap.
    assert!(
        got.array_windows().all(|[a, b]| a.r[1] == b.r[0]),
        "{got:?}"
    );
    for strip in &got {
        let there: f64 = strip.z.iter().map(|z| z[1] - z[0]).sum();
        let most = if strip.r[1] > 10.23 { 0.75 } else { 1.1 };
        assert!(there <= most + 1e-9, "{strip:?}");
    }
    // Nothing is lost inside: 0.65 mm are there from the first to the last step.
    let to = got.last().expect("a strip").r[1];
    assert!((to - 10.344).abs() < 1e-9, "{got:?}");
    let mut inside = got.iter().filter(|s| s.r[0] >= 9.5 && s.r[1] < 10.33);
    assert!(
        inside.all(|s| s.z[0][0] <= 0.0 && s.z[0][1] >= 0.65),
        "{got:?}"
    );
}

/// Rectangles in `(r, z)`, each as two triangles with corners of its own.
fn tiles(of: &[[[f64; 2]; 2]]) -> Vec<Piece> {
    let two = |[[a, b], [lo, hi]]: &[[f64; 2]; 2]| {
        [
            [[*a, *lo], [*b, *lo], [*b, *hi]],
            [[*a, *lo], [*b, *hi], [*a, *hi]],
        ]
    };
    of.iter().flat_map(two).collect()
}

// Value: protects=what of the threads of a worm is there ends where its triangles end, and a seam between two faces is no end;
// fails_when=a slit is passed over, a seam cuts the flank, or a slanted end counts at a height where only part of a strip is
// there; why_new=threads are read by their ends, not by areas; seam=tiled
#[test]
fn a_thread_is_there_as_far_as_its_triangles_go() {
    let whole = [[4.0, 6.0], [0.0, 10.0]];
    let strip = |r: [f64; 2], z: Vec<[f64; 2]>| Strip { r, z };
    let seam = tiles(&[[[4.0, 6.0], [0.0, 3.0]], [[4.0, 6.0], [3.00002, 10.0]]]);
    assert_eq!(tiled(&seam, whole), [strip([4.0, 6.0], vec![[0.0, 10.0]])]);
    // (The one face has a corner in the middle of the seam, the other one none.)
    let corner = tiles(&[
        [[4.0, 6.0], [0.0, 3.0]],
        [[4.0, 5.0], [3.0, 10.0]],
        [[5.0, 6.0], [3.0, 10.0]],
    ]);
    assert_eq!(
        tiled(&corner, whole),
        [strip([4.0, 6.0], vec![[0.0, 10.0]])]
    );
    assert_eq!(tiled(&[], whole), []);
    // A slit of 0.01 mm all across, and a groove 1 mm wide down to the radius 5.
    let slit = tiles(&[
        [[4.0, 6.0], [0.0, 3.0]],
        [[4.0, 5.0], [3.01, 10.0]],
        [[5.0, 6.0], [3.01, 7.0]],
        [[5.0, 6.0], [8.0, 10.0]],
    ]);
    let want = [
        strip([4.0, 5.0], vec![[0.0, 3.0], [3.01, 10.0]]),
        strip([5.0, 6.0], vec![[0.0, 3.0], [3.01, 7.0], [8.0, 10.0]]),
    ];
    assert_eq!(tiled(&slit, whole), want);
    // Cut off on a slant from (4, 10) to (6, 6): at a radius r all below 18 - 2 r is there, and no strip says more.
    let slant = [
        [[4.0, 0.0], [6.0, 0.0], [6.0, 6.0]],
        [[4.0, 0.0], [6.0, 6.0], [4.0, 10.0]],
    ];
    let read = tiled(&slant, whole);
    assert_eq!(
        (read[0].r[0], read.last().expect("strips").r[1]),
        (4.0, 6.0)
    );
    for s in &read {
        let [z] = s.z[..] else { panic!("{s:?}") };
        let (least, most) = (18.0 - 2.0 * s.r[1], 18.0 - 2.0 * s.r[0]);
        assert_eq!(z[0], 0.0);
        assert!(
            z[1] <= least + 2.1e-4 && z[1] > least - 0.01 && most - least < 0.26,
            "{s:?}"
        );
    }
}

// Value: protects=a flat that is cut across a thread is not its flank, though its corners lie on it; fails_when=only the corners are asked;
// why_new=found by a second reader; seam=threads. The corners (radius, height in mm) are those of the flat, which lies 0.12 mm inside of the
// thread in the middle. At the midpoint of the first and last vertices, substitution in the helical involute
// gives 0.00729 mm off with the end at 1.40 mm, 0.00216 mm with it at 1.36 mm.
#[test]
fn a_flat_on_a_thread_is_not_its_flank() {
    let worm = Worm {
        module: 1.0,
        starts: 1,
        pressure_angle: 20f64.to_radians(),
        length: 3.2,
        lead_angle: 5f64.to_radians(),
        backlash: 0.05,
    };
    let gear = Gear::new(ShapeId(0), ShapeId(0), AnyGear::Worm(worm));
    // On the flank behind the thread: half of the thread is `(π/2 - 0.05) / 2` mm high at the pitch radius, and by the involute of
    // the base circle more inside of it. One turn is π mm.
    let across = (20f64.to_radians().tan() / 5f64.to_radians().tan()).atan();
    let pitch = 0.5 / 5f64.to_radians().tan();
    let inv = |a: f64| a.tan() - a;
    let on = |[r, z]: [f64; 2]| {
        let half =
            (PI / 2.0 - 0.05) / 2.0 + 0.5 * (inv(across) - inv((pitch * across.cos() / r).acos()));
        let angle = 2.0 * z - 2.0 * half;
        [r * angle.cos(), r * angle.sin(), z]
    };
    let read = |corners: [[f64; 2]; 3]| {
        let positions = corners.map(on).to_vec();
        [[0u32, 1, 2], [0, 2, 1]].map(|tri| {
            let mesh = TriMesh {
                positions: positions.clone(),
                tris: vec![tri],
            };
            let flanks = Flanks::of(&gear, &mesh, &Transform::IDENTITY);
            flanks.kinds.iter().any(|k| !k.is_empty())
        })
    };
    let small = |end| [[5.56, 1.32], [5.62, 1.35], [5.58, end]];
    assert!(
        read(small(1.36)).contains(&true),
        "the flank itself is read"
    );
    assert_eq!(read(small(1.40)), [false; 2]);
    assert_eq!(read([[5.56, 1.32], [6.10, 1.76], [5.75, 2.13]]), [false; 2]);
}

#[test]
fn a_flat_joining_two_bevel_generators_is_not_an_involute() {
    // Miter gear, pitch radius 10, cone distance 10 sqrt(2). Roll a
    // great circle off the base cone and intersect each generator with
    // the two end planes, x + z = sqrt(2) times the cone distance.
    let pitch = PI / 4.0;
    let base = (pitch.sin() * 20f64.to_radians().cos()).asin();
    let distance = 10.0 / pitch.sin();
    let tip = pitch + (1.0 / distance).atan();
    let phi = |t: f64| {
        (t.cos() / base.cos()).min(1.0).acos() / base.sin() - (base.tan() / t.tan()).min(1.0).acos()
    };
    let gear = Gear::new(
        ShapeId(0),
        ShapeId(0),
        AnyGear::Bevel(crate::gear::bevel::BevelGear {
            module: 1.0,
            teeth: 20,
            pressure_angle: 20f64.to_radians(),
            width: 4.0,
            cone_angle: pitch,
            backlash: 0.0,
        }),
    );
    let read = |part: f64| {
        let ray = |t: f64, z: f64| {
            let angle = PI / 40.0 + phi(pitch) - phi(t);
            let unit = [t.sin() * angle.cos(), t.sin() * angle.sin(), t.cos()];
            unit.map(|v| v * (distance - z) / (unit[0] * pitch.sin() + unit[2] * pitch.cos()))
        };
        let to = base + part * (tip - base);
        let mesh = TriMesh {
            positions: vec![ray(base, 0.0), ray(to, 0.0), ray(to, 4.0), ray(base, 4.0)],
            tris: vec![[0, 1, 2], [0, 2, 3]],
        };
        let got = Flanks::of(&gear, &mesh, &Transform::IDENTITY);
        !got.kinds[got.of[0][0]].is_empty()
    };
    // Substituting each chord midpoint in the spherical involute:
    // about 0.0031, 0.050 and 0.102 mm off along the normal.
    assert_eq!([read(0.10), read(0.63), read(1.0)], [true, false, false]);
}

#[test]
fn involute_chords_are_limited_by_the_finished_mesh_deviation() {
    // At 20 and 26 degrees on a radius-10 pitch involute the
    // midpoint of the chord is 0.00762 mm inside along the base
    // tangent. At 20 and 24 degrees it is only 0.00313 mm inside.
    let pressure = 20_f64.to_radians();
    let inv = |a: f64| a.tan() - a;
    for helix in [0.0, 20_f64.to_radians(), -20_f64.to_radians()] {
        let mut of = gear(20, 0.0);
        of.form.helix_angle = helix;
        let on = |angle: f64, z: f64| {
            let r = 10.0 * pressure.cos() / angle.cos();
            let t = PI / 40.0 + inv(pressure) - inv(angle) + z * helix.tan() / 10.0;
            [r * t.cos(), r * t.sin(), z]
        };
        let read = |end: f64| {
            let a = end.to_radians();
            let mesh = TriMesh {
                positions: vec![
                    on(pressure, 0.0),
                    on(a, 0.0),
                    on(a, 0.04),
                    on(pressure, 0.04),
                ],
                tris: vec![[0, 2, 1], [0, 3, 2]],
            };
            let got = Flanks::of(&of, &mesh, &Transform::IDENTITY);
            !got.kinds[got.of[0][0]].is_empty()
        };
        assert_eq!([read(24.0), read(26.0)], [true, false], "{helix}");
    }
}
