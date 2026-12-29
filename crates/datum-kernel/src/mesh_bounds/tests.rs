//! Faces with triangles made by hand: what is proven of them is held against distances that are measured or known.

use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::{ConicalSurface, CylindricalSurface, SphericalSurface, ToroidalSurface};
use occt_gp::Ax3;
use occt_topo::{Builder, Shape};

use super::*;
use crate::context::{empty_ctx, private_copy};
use crate::meshed::mesh_coarsely;
use crate::meshes::{hold, COLLISION_LIMIT};

const TAU: f64 = std::f64::consts::TAU;
const RADIUS: f64 = 20.0;
const HEIGHT: f64 = 10.0;

/// A pin with triangles.
fn pin() -> Shape {
    let mut ctx = empty_ctx();
    let ctx = ctx.pin_mut().get_mut();
    let pin = ctx.cylinder(2.0 * RADIUS, HEIGHT).unwrap();
    let own = private_copy(ctx.shape(pin).unwrap()).unwrap();
    mesh_coarsely(&own, 0.005).unwrap();
    own
}

fn edges(of: &Shape) -> impl Iterator<Item = Edge> + '_ {
    Explorer::find(of, ShapeEnum::Edge).map(Edge::from_shape_unchecked)
}

/// The wall of `pin`.
fn wall(pin: &Shape) -> MeshedFace {
    let is_round = |face: &MeshedFace| {
        let surface = face.surface.as_ref().unwrap();
        matches!(&**surface, Surface::Cylinder(_))
    };
    let mut all = MeshedFace::all(pin).unwrap().into_iter();
    all.find(is_round).unwrap()
}

fn count(face: &MeshedFace) -> usize {
    face.mesh.read().triangles.len()
}

#[test]
fn the_tolerance_of_an_edge_is_not_that_of_a_face_that_fits_it() {
    let pin = pin();
    for edge in edges(&pin) {
        Builder.update_edge_tol(&edge, 0.012).unwrap();
    }
    let wall = wall(&pin);
    let before = count(&wall);
    let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
    // The middle of a side is nearest to the axis.
    let mesh = wall.mesh.read();
    let middle = |(a, b): Side| (mesh.nodes[a - 1].xyz() + mesh.nodes[b - 1].xyz()) * 0.5;
    let off = (mesh.triangles.iter().flat_map(|&t| sides_of(t)))
        .map(middle)
        .map(|p| RADIUS - p.x().hypot(p.y()))
        .fold(0.0, f64::max);
    assert!(off > 1e-3 && bound >= off, "{off} {bound}");
    assert!(bound <= COLLISION_LIMIT, "{bound}");
    assert!(count(&wall) <= 4 * before, "{before} -> {}", count(&wall));
}

/// The upper edge of the wall, and at which `v` it ends there.
fn top(wall: &MeshedFace) -> (Edge, f64) {
    let is_top = |e: &Edge| {
        let (curve, first, last) = tool::curve_transformed(e).unwrap();
        let z = |t: f64| curve.as_ref().unwrap().d0(t).unwrap().z();
        z(first).min(z(last)) > HEIGHT - 1e-9
    };
    let edge = edges(&wall.face).find(is_top).unwrap();
    let (known, first, ..) = tool::curve_on_surface(&edge, &wall.face);
    let level = known.unwrap().d0(first).unwrap().y();
    (edge, level)
}

/// A line in the parameters through `poles`.
fn spline(poles: Vec<Pnt2d>, knots: &[f64], mults: &[i32]) -> HCurve2d {
    let line = BSplineCurve2d::new(poles, knots.to_vec(), mults.to_vec(), mults[0] - 1, false);
    HCurve2d::new(Curve2d::BSpline(line.unwrap()))
}

/// Puts the end of the wall on its upper edge along `line`.
fn end_wall(wall: &MeshedFace, line: HCurve2d) {
    let (surface, here) = tool::surface(&wall.face);
    Builder
        .update_edge_pcurve(&top(wall).0, Some(line), surface.as_ref(), &here, 0.03)
        .unwrap();
}

#[test]
fn a_face_that_reaches_beyond_its_triangles_is_as_far_off() {
    for by in [0.006, -0.006, 0.02, -0.02] {
        let pin = pin();
        let wall = wall(&pin);
        // The wall ends at HEIGHT + `by` in the middle of the edge.
        let level = top(&wall).1;
        let poles = vec![
            Pnt2d::new(0.0, level),
            Pnt2d::new(0.5 * TAU, level + 2.0 * by),
            Pnt2d::new(TAU, level),
        ];
        end_wall(&wall, spline(poles, &[0.0, TAU], &[3, 3]));
        let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
        assert!(bound >= f64::abs(by), "{by}: {bound}");
        assert_eq!(
            bound <= COLLISION_LIMIT,
            f64::abs(by) < 0.01,
            "{by}: {bound}"
        );
    }
}

#[test]
fn a_line_that_ends_a_rounding_error_before_its_edge_is_known_all_the_same() {
    let pin = pin();
    let wall = wall(&pin);
    let level = top(&wall).1;
    let straight = vec![Pnt2d::new(0.0, level), Pnt2d::new(TAU, level)];
    end_wall(&wall, spline(straight, &[0.0, TAU - 2e-15], &[2, 2]));
    let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
    assert!(bound <= COLLISION_LIMIT, "{bound}");
}

#[test]
fn what_a_line_does_behind_its_last_knot_counts() {
    let pin = pin();
    let wall = wall(&pin);
    // The last span is 2^-44 long, and the edge ends 60 spans behind it. In between the line rises by 0.0225 mm.
    let (h, level) = (2.0_f64.powi(-44), top(&wall).1);
    let last = TAU - 60.0 * h;
    // By 0.000025 x (60 - x) with x from -1 to 0 over the last span, and from 0 to 60 behind it.
    let rise = |a: f64, b: f64| 0.000025 * (30.0 * (a + b) - a * b);
    let poles = vec![
        Pnt2d::new(0.0, level),
        Pnt2d::new(0.5 * (last - h), level + 0.5 * rise(-1.0, -1.0)),
        Pnt2d::new(last - h, level + rise(-1.0, -1.0)),
        Pnt2d::new(last - 0.5 * h, level + rise(-1.0, 0.0)),
        Pnt2d::new(last, level),
    ];
    let line = spline(poles, &[0.0, last - h, last], &[3, 2, 3]);
    let top_of = line.d0(last + 30.0 * h).unwrap().y();
    assert!((top_of - level - 0.0225).abs() < 1e-3, "{}", top_of - level);
    assert!((line.d0(TAU).unwrap().y() - level).abs() < 1e-9);
    end_wall(&wall, line);
    let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
    assert!(bound >= 0.0225, "{bound}");
}

#[test]
fn what_a_line_does_behind_the_last_corner_on_it_counts() {
    let pin = pin();
    let wall = wall(&pin);
    let (edge, level) = top(&wall);
    // A rise by 0.02 mm between the last parameter of the corners and the end of the edge.
    let poles = [
        (0.0, 0.0),
        (TAU - 7e-10, 0.0),
        (TAU - 4e-10, 0.02),
        (TAU, 0.0),
    ];
    let knots = poles.map(|(u, _)| u);
    let line = poles.map(|(u, by)| Pnt2d::new(u, level + by)).to_vec();
    end_wall(&wall, spline(line, &knots, &[2, 1, 1, 2]));
    let here = Location::default();
    let nodes = tool::polygon_on_triangulation(&edge, Some(&wall.mesh), &here).unwrap();
    let mut nodes = (*nodes).clone();
    *nodes.parameters.last_mut().unwrap() = TAU - 8e-10;
    (Builder.update_edge_polygon_on_triangulation(
        &edge,
        Some(nodes.into()),
        Some(&wall.mesh),
        &here,
    ))
    .unwrap();
    let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
    assert!(bound >= 0.02, "{bound}");
}

#[test]
fn what_no_split_brings_nearer_is_not_split() {
    let pin = pin();
    let wall = wall(&pin);
    let before = count(&wall);
    {
        let mut mesh = wall.mesh.write();
        let p = mesh.nodes[0].xyz();
        // 0.03 mm farther from the axis.
        let out = 1.0 + 0.03 / RADIUS;
        mesh.nodes[0] = Pnt::new(p.x() * out, p.y() * out, p.z());
    }
    let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
    assert!(bound >= 0.03 - 1e-9, "{bound}");
    assert_eq!(count(&wall), before);
}

#[test]
fn triangles_with_a_hole_prove_nothing_in_the_parameters() {
    let pin = pin();
    for edge in edges(&pin) {
        Builder.update_edge_tol(&edge, 0.012).unwrap();
    }
    let wall = wall(&pin);
    wall.mesh.write().triangles.pop();
    assert!(hold(&wall, COLLISION_LIMIT).unwrap().unwrap() > COLLISION_LIMIT);
}

/// A sheet with hills, five poles by five, over 0..2 by 0..3.
fn hills() -> Surface {
    let pole = |i: usize, j: usize| {
        let high = [0.0, 3.0, -2.0, 1.5, 0.5][(2 * i + 3 * j) % 5];
        Pnt::new(4.0 * i as f64, 3.0 * j as f64 + 0.3 * high, high)
    };
    let poles: Vec<Pnt> = (0..25).map(|n| pole(n / 5, n % 5)).collect();
    let (us, vs, mults) = ([0.0, 0.7, 2.0], [0.0, 1.0, 3.0], [4, 1, 4]);
    let sheet =
        BSplineSurface::new(&poles, 5, &us, &vs, &mults, &mults, 3, 3, false, false).unwrap();
    Surface::BSpline(sheet)
}

#[test]
fn the_derivatives_are_within_their_bounds() {
    let at = Ax3::default();
    let all = [
        Surface::Cylinder(CylindricalSurface::new(at, 7.0).unwrap()),
        Surface::Cone(ConicalSurface::new(at, 0.4, 2.0).unwrap()),
        Surface::Sphere(SphericalSurface::new(at, 5.0).unwrap()),
        Surface::Torus(ToroidalSurface::new(at, 9.0, 2.0).unwrap()),
        hills(),
    ];
    for surface in all {
        let surface = HSurface::new(surface);
        let bends = Bends::of(&surface, 0.1, 0.1).unwrap().unwrap();
        for (low, high) in [
            // Beyond the sheet by a little at both ends.
            ((-1e-4, -1e-4), (0.2, 0.3)),
            ((1.7, 2.6), (2.0001, 3.0001)),
            ((0.3, 0.5), (1.4, 2.5)),
        ] {
            let most = bends.over(low, high).unwrap();
            for (i, j) in (0..=20).flat_map(|i| (0..=20).map(move |j| (i, j))) {
                let part = |low: f64, high: f64, k: i32| low + (high - low) * f64::from(k) / 20.0;
                let d = (surface.d2(part(low.0, high.0, i), part(low.1, high.1, j))).unwrap();
                for (d, most) in [d.d2u, d.d2uv, d.d2v, d.d1u, d.d1v].iter().zip(most) {
                    assert!(d.magnitude() <= most + 1e-9, "{surface:?}: {d:?} {most}");
                }
            }
        }
    }
    // Nothing is known far beyond the end.
    let sheet = HSurface::new(hills());
    let bends = Bends::of(&sheet, 0.1, 0.1).unwrap().unwrap();
    assert!(bends.over((-0.1, 0.0), (0.2, 0.3)).is_none());
}
