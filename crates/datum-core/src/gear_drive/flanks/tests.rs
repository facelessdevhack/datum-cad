use super::*;
use crate::gear::GearTeeth;
use crate::ir::ShapeId;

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
fn a_whole_gear_has_one_kind_of_flank_from_the_base_circle_to_the_tip() {
    for of in [gear(18, 0.0), gear(18, 0.2), gear(60, 0.0)] {
        // Module 1, 20 deg: the flank begins at the base circle or, in a large gear, at the root.
        let z = f64::from(of.teeth);
        let from = (0.5 * z * 20f64.to_radians().cos()).max(0.5 * z - 1.25);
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
