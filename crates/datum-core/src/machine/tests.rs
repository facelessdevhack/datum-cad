use super::*;
use crate::assembly::{build_graph, solve};
use crate::mechanism::rot_z_transform;
use crate::motion_check::tests::design_of;

/// A turn by `angle` about the unit vector `n`, as Rodrigues' formula has it.
fn turn(n: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    let cross = [[0.0, -n[2], n[1]], [n[2], 0.0, -n[0]], [-n[1], n[0], 0.0]];
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let one = if i == j { 1.0 } else { 0.0 };
            c * one + s * cross[i][j] + (1.0 - c) * n[i] * n[j]
        })
    })
}

// Value: protects=a displacement takes every point of a body from one place to the other, also next to no turn and next to half a turn, about an axis whose sign does not jump; fails_when=the axis is read from the vanishing part of the matrix, or angle and axis disagree in sign; seam=none.
#[test]
fn a_displacement_takes_the_points_of_a_body_along() {
    let mut seed = 7u64;
    let mut random = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64 * 2.0 - 1.0
    };
    let pi = std::f64::consts::PI;
    let near = [0.0, 1e-9, 1e-6, 1e-3, pi - 1e-3, pi - 1e-7, pi - 1e-10, pi];
    for round in 0..4000 {
        let mut place = |angle: f64| {
            let n = unit([random(), random(), random()]).unwrap_or([1.0, 0.0, 0.0]);
            let trans = [random(), random(), random()].map(|x| 200.0 * x);
            Transform {
                rot: turn(n, angle),
                trans,
            }
        };
        let from = place(1.0);
        let way = place(match round % 2 {
            0 => near[round / 2 % near.len()],
            _ => (round as f64 * 0.37) % pi,
        });
        let to = way.compose(&from);
        let d = Displacement::between(&from, &to);
        assert!((length(d.axis) - 1.0).abs() < 1e-12 && d.angle.abs() <= pi + 1e-12);
        let leading = d.axis.iter().rev().find(|x| x.abs() >= 0.5);
        assert!(leading.is_some_and(|x| *x > 0.0), "{d:?}");
        for _ in 0..3 {
            let p = [random(), random(), random()].map(|x| 200.0 * x);
            let (at, told) = (to.apply(p), d.apply(from.apply(p)));
            let off = length(std::array::from_fn(|i| at[i] - told[i]));
            assert!(off < 1e-6, "{off} mm off in round {round}: {d:?}");
        }
    }
    // A flat machine: both ways about +Z.
    for angle in [-3.0, -0.5, 0.0, 0.5, 3.0] {
        let d = Displacement::between(&Transform::IDENTITY, &rot_z_transform(angle));
        assert_eq!(d.axis, [0.0, 0.0, 1.0]);
        assert!((d.angle - angle).abs() < 1e-12, "{angle}: {d:?}");
    }
}

/// A crank on a base with a pin in its rim that is glued in, a slider, a rod between them, and a
/// wheel that turns on the rod's end for itself.
const CRANK: &str = "struct Axle { d: Length }
struct Way { d: Length }
struct Seat { d: Length }
fn rod(x: Length, y: Length) -> Solid { return move(cylinder(4mm, 6mm, datum_z()), x, y, 0mm); }
fn along(x: Length) -> Solid { return move(rotate(cylinder(4mm, 6mm, datum_z()), 0, 1, 0, 90deg), x, 0mm, 0mm); }
fn machine() -> Part {
    let base = box(10mm, 10mm, 4mm);
    let crank = move(box(20mm, 4mm, 4mm), 0mm, 0mm, 10mm);
    let pin = move(cylinder(4mm, 20mm, datum_z()), 20mm, 0mm, 0mm);
    let rod_part = move(box(50mm, 4mm, 4mm), 20mm, 0mm, 20mm);
    let slider = move(box(8mm, 8mm, 8mm), 70mm, 0mm, 30mm);
    let wheel = move(cylinder(20mm, 4mm, datum_z()), 70mm, 0mm, 50mm);
    pivot(provide(base.axle, Axle { d: 4mm }, rod(0mm, 0mm)), provide(crank.bore, Axle { d: 4.2mm }, rod(0mm, 0mm)), 0deg, 90deg);
    glue(provide(crank.seat, Seat { d: 4mm }, rod(20mm, 0mm)), provide(pin.foot, Seat { d: 4mm }, rod(20mm, 0mm)));
    pivot(provide(pin.top, Axle { d: 4mm }, rod(20mm, 0mm)), provide(rod_part.big, Axle { d: 4.2mm }, rod(20mm, 0mm)));
    pivot(provide(slider.pin, Axle { d: 4mm }, rod(70mm, 0mm)), provide(rod_part.small, Axle { d: 4.2mm }, rod(70mm, 0mm)));
    slide(provide(base.way, Way { d: 4mm }, along(70mm)), provide(slider.way, Way { d: 4.2mm }, along(70mm)), 0mm - 45mm, 5mm);
    pivot(provide(slider.axle, Axle { d: 4mm }, rod(70mm, 0mm)), provide(wheel.hub, Axle { d: 4.2mm }, rod(70mm, 0mm)));
    return assembly(base, crank, pin, rod_part, slider, wheel);
}
fn main() { process fdm; emit machine(); }";

// Value: protects=glued parts are one body and jointed ones are not, a joint is told with its interfaces, a point and the direction it turns about, and what the drive leaves free is the one wheel nothing turns; fails_when=a joint that only follows the crank counts as free, or a free one is not found; seam=none.
#[test]
fn a_crank_slider_with_a_loose_wheel_has_two_ways_to_move() {
    let design = design_of(CRANK);
    let graph = build_graph(&design);
    assert_eq!(
        bodies(&design, &graph),
        [vec![0], vec![1, 2], vec![3], vec![4], vec![5]]
    );
    let all = joints(&design, &graph, &solve(&design, &graph));
    assert_eq!(all.len(), 5);
    assert_eq!(all[1].members, [2, 3]);
    assert_eq!(all[1].interfaces, ["top", "big"]);
    let near = |a: Option<[f64; 3]>, b: [f64; 3]| {
        a.is_some_and(|a| length(std::array::from_fn(|i| a[i] - b[i])) < 1e-9)
    };
    assert!(near(all[1].axis, [0.0, 0.0, 1.0]), "{:?}", all[1]);
    assert!(near(all[1].point, [20.0, 0.0, 0.0]), "{:?}", all[1]);
    assert!(near(all[3].axis, [1.0, 0.0, 0.0]), "{:?}", all[3]);

    // Whichever joint of the loop is held, only the wheel is left.
    for held in 0..4 {
        let found = freedom(&design, &graph, &[held]);
        assert_eq!((found.degrees, found.free), (2, vec![4]), "holding {held}");
    }
    let found = freedom(&design, &graph, &[]);
    assert_eq!(found.free.len(), 2, "{found:?}");
    assert!(freedom(&design, &graph, &[0, 4]).free.is_empty());
}
