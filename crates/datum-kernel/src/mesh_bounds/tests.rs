//! Faces with triangles made by hand: what is proven of them is held against distances that are measured or known.

use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::{
    BSplineCurve, ConicalSurface, CylindricalSurface, SphericalSurface, ToroidalSurface,
};
use occt_gp::{Ax3, Pnt};
use occt_topo::poly::HTriangulation;
use occt_topo::{Builder, Shape};

use super::*;
use crate::context::{empty_ctx, private_copy};
use crate::mesh_samples::to_triangle;
use crate::meshed::{mesh_coarsely, sides_of};
use crate::meshes::{hold, FaceMesh, COLLISION_LIMIT};
use crate::second_look::tests::Random;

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

/// A side of a face: its line in the parameters from `first` to `last`, and the corners of triangles on it with their
/// parameters.
struct Rim {
    line: HCurve2d,
    first: f64,
    last: f64,
    nodes: Vec<usize>,
    at: Vec<f64>,
}

/// The face of `surface` within `rims`, with `triangles` between the points at `places`. With a `tolerance` the rims have
/// curves in space, which are straight.
fn face_of(
    surface: &HSurface,
    places: &[Pnt2d],
    triangles: Vec<[usize; 3]>,
    rims: &[Rim],
    tolerance: Option<f64>,
) -> MeshedFace {
    let there = |p: &Pnt2d| surface.d0(p.x(), p.y()).unwrap();
    let nodes = places.iter().map(there).collect();
    let mesh = Triangulation::from_nodes_uv(nodes, places.to_vec(), triangles);
    let mesh = HTriangulation::new(mesh);
    let face = Builder.make_face(Some(surface.clone()), 1e-7);
    let (wire, here) = (Builder.make_wire(), Location::default());
    for rim in rims {
        let curve = tolerance.map(|_| {
            let ends = [rim.first, rim.last].map(|t| there(&rim.line.d0(t).unwrap()));
            let (knots, mults) = (vec![rim.first, rim.last], vec![2, 2]);
            let curve = BSplineCurve::new(ends.to_vec(), knots, mults, 1, false).unwrap();
            HCurve::new(Curve::BSpline(curve))
        });
        let tolerance = tolerance.unwrap_or(1e-7);
        let edge = Builder.make_edge(curve, tolerance);
        let line = Some(rim.line.clone());
        (Builder.update_edge_pcurve(&edge, line, Some(surface), &here, tolerance)).unwrap();
        Builder.range(&edge, rim.first, rim.last, false).unwrap();
        let on = PolygonOnTriangulation {
            nodes: rim.nodes.clone(),
            parameters: rim.at.clone(),
            deflection: 0.0,
        };
        let on = Some(on.into());
        (Builder.update_edge_polygon_on_triangulation(&edge, on, Some(&mesh), &here)).unwrap();
        Builder.add(&wire, &edge).unwrap();
    }
    Builder.add(&face, &wire).unwrap();
    (Builder.update_face_triangulation(&face, Some(mesh), true)).unwrap();
    MeshedFace::of(&face).unwrap().unwrap()
}

/// How far the farthest of `points` is from the triangles.
fn farthest(face: &MeshedFace, points: impl Iterator<Item = XYZ>) -> f64 {
    let mesh = face.mesh.read();
    let corners = |t: &[usize; 3]| t.map(|n| mesh.nodes[n - 1].xyz());
    let all: Vec<[XYZ; 3]> = mesh.triangles.iter().map(corners).collect();
    let nearest = |p| {
        let each = all.iter().map(|c| to_triangle(p, c));
        each.fold(f64::INFINITY, f64::min)
    };
    points.map(nearest).fold(0.0, f64::max)
}

/// A roof over the diamond with the corners (-10, 0), (`top`, -20), (10, 0), (`top`, 20): as high along x = `us` as `highs`
/// says, straight between them. Its two triangles meet along y = 0.
fn roof(us: &[f64], highs: &[f64], top: f64, tolerance: Option<f64>) -> MeshedFace {
    let vs = [-20.0, 20.0];
    let poles: Vec<Pnt> = (us.iter().zip(highs))
        .flat_map(|(&x, &z)| vs.map(|y| Pnt::new(x, y, z)))
        .collect();
    let mut mults = vec![1; us.len()];
    (mults[0], mults[us.len() - 1]) = (2, 2);
    let sheet = BSplineSurface::new(&poles, 2, us, &vs, &mults, &[2, 2], 1, 1, false, false);
    let surface = HSurface::new(Surface::BSpline(sheet.unwrap()));
    let places = [(-10.0, 0.0), (top, -20.0), (10.0, 0.0), (top, 20.0)];
    let places = places.map(|(u, v)| Pnt2d::new(u, v));
    let rims = [0, 1, 2, 3].map(|k| Rim {
        line: spline(vec![places[k], places[(k + 1) % 4]], &[0.0, 1.0], &[2, 2]),
        first: 0.0,
        last: 1.0,
        nodes: vec![k + 1, (k + 1) % 4 + 1],
        at: vec![0.0, 1.0],
    });
    let triangles = vec![[1, 2, 3], [1, 3, 4]];
    face_of(&surface, &places, triangles, &rims, tolerance)
}

/// Points of a line along y, 20 long.
fn along_y(x: f64, z: f64) -> impl Iterator<Item = XYZ> {
    (-20..=20).map(move |y| XYZ::new(x, 0.5 * f64::from(y), z))
}

#[test]
fn a_crease_of_the_surface_between_the_corners_of_a_triangle_counts() {
    for (ridge, tolerance) in [(0.0, 1e-7), (3.0, 1e-7), (0.0, 0.05), (3.0, 0.05)] {
        for limit in [1.0, COLLISION_LIMIT] {
            let roof = roof(
                &[-10.0, ridge, 10.0],
                &[0.0, 0.08, 0.0],
                ridge,
                Some(tolerance),
            );
            let bound = hold(&roof, limit).unwrap().unwrap();
            let far = farthest(&roof, along_y(ridge, 0.08));
            assert!(limit < 1.0 || far > 0.079, "{far}");
            assert!(bound >= far, "{ridge} {tolerance}: {bound} {far}");
            assert!(bound <= limit, "{ridge} {tolerance}: {bound}");
        }
    }
}

#[test]
fn a_ridge_between_the_places_that_are_measured_counts() {
    // 0.1 mm wide.
    for high in [0.02, 0.2, 3.0] {
        let highs = [0.0, 0.0, high, 0.0, 0.0];
        let roof = roof(&[-10.0, 1.95, 2.0, 2.05, 10.0], &highs, 5.0, None);
        let measured = roof.strayed().unwrap();
        assert!(measured.iter().all(|&off| off < 1e-9), "{measured:?}");
        let told = FaceMesh::of(&roof).unwrap().off;
        let far = farthest(&roof, along_y(2.0, high));
        assert!(told >= far, "{high}: {told} {far}");
    }
}

/// The knots of a spline over 0..1, and how often each is there. Every second one inside is a crease.
fn knots(r: &mut Random, degree: usize) -> (Vec<f64>, Vec<i32>) {
    let mut knots: Vec<f64> = (0..r.below(3)).map(|_| r.from(0.1, 0.9)).collect();
    knots.extend([0.0, 1.0]);
    knots.sort_unstable_by(f64::total_cmp);
    let mut mults: Vec<i32> = (knots.iter())
        .map(|_| [degree, 1 + r.below(degree)][r.below(2)] as i32)
        .collect();
    let last = mults.len() - 1;
    (mults[0], mults[last]) = (degree as i32 + 1, degree as i32 + 1);
    (knots, mults)
}

/// Where the poles of a spline are when it runs evenly.
fn even(knots: &[f64], mults: &[i32], degree: usize) -> Vec<f64> {
    let each = knots.iter().zip(mults);
    let all: Vec<f64> = each
        .flat_map(|(&t, &n)| std::iter::repeat_n(t, n as usize))
        .collect();
    let count = all.len() - degree - 1;
    let middle = |k: usize| all[k + 1..=k + degree].iter().sum::<f64>() / degree as f64;
    (0..count).map(middle).collect()
}

/// A sheet with creases and hills over the parameters from `start` on, `size` long each way.
fn random_sheet(r: &mut Random, (start, size): (f64, f64)) -> HSurface {
    let (p, q) = (1 + r.below(3), 1 + r.below(3));
    let ((us, mu), (vs, mv)) = (knots(r, p), knots(r, q));
    let high = 10_f64.powf(r.from(-3.0, 0.5));
    let (xs, ys) = (even(&us, &mu, p), even(&vs, &mv, q));
    let poles: Vec<Pnt> = (xs.iter())
        .flat_map(|&x| ys.iter().map(move |&y| (x, y)))
        .map(|(x, y)| Pnt::new(30.0 * x, 20.0 * y, r.from(-high, high)))
        .collect();
    let at = |knots: &[f64]| knots.iter().map(|t| start + size * t).collect::<Vec<_>>();
    let (us, vs) = (at(&us), at(&vs));
    let (p, q) = (p as i32, q as i32);
    let sheet = BSplineSurface::new(&poles, ys.len(), &us, &vs, &mu, &mv, p, q, false, false);
    HSurface::new(Surface::BSpline(sheet.unwrap()))
}

/// A line from `a` to `b` that strays up to `off` aside. Its last span is short, and the edge ends beside its last knot.
fn random_line(r: &mut Random, a: Pnt2d, b: Pnt2d, off: f64) -> (HCurve2d, Vec<f64>, f64) {
    let degree = 1 + r.below(3);
    let (mut knots, mut mults) = knots(r, degree);
    let short = 2_f64.powi(-4 - r.below(42) as i32);
    let last = knots.len() - 1;
    knots.insert(last, 1.0 - short);
    mults.insert(last, 1 + r.below(degree) as i32);
    let end = 1.0 + short * [0.0, r.from(-1.0, 0.0), r.from(0.0, 0.01)][r.below(3)];
    let along = even(&knots, &mults, degree);
    let count = along.len();
    let pole = |(k, t): (usize, f64)| {
        let aside = if k == 0 || k + 1 == count {
            0.0
        } else {
            r.from(-off, off)
        };
        let (x, y) = (b.x() - a.x(), b.y() - a.y());
        Pnt2d::new(a.x() + t * x - aside * y, a.y() + t * y + aside * x)
    };
    let poles = along.into_iter().enumerate().map(pole).collect();
    (spline(poles, &knots, &mults), knots, end)
}

#[test]
fn no_random_face_is_farther_from_its_triangles_than_told() {
    let (mut known, mut close) = (0, 0);
    for seed in 0..400 {
        let r = &mut Random(seed);
        // (Far from 0 the parameters are known less well.)
        let over = [(0.0, 1.0), (-3.0, 1e-3), (1e6, 1e-6)][r.below(3)];
        let surface = random_sheet(r, over);
        let count = 3 + r.below(4);
        let hub = Pnt2d::new(over.0 + 0.5 * over.1, over.0 + 0.5 * over.1);
        let corners: Vec<Pnt2d> = (0..count)
            .map(|k| {
                let (turn, far) = (TAU * k as f64 / count as f64, over.1 * r.from(0.3, 0.48));
                Pnt2d::new(hub.x() + far * turn.cos(), hub.y() + far * turn.sin())
            })
            .collect();
        let off = 10_f64.powf(r.from(-7.0, -1.3));
        let mut places = corners.clone();
        let mut there = Vec::new();
        let mut rims: Vec<Rim> = Vec::new();
        for (k, &corner) in corners.iter().enumerate() {
            let (line, knots, last) = random_line(r, corner, corners[(k + 1) % count], off);
            let mut at: Vec<f64> = (0..r.below(6)).map(|_| r.from(0.01, 0.9)).collect();
            at.sort_unstable_by(f64::total_cmp);
            let on: Vec<Pnt2d> = at.iter().map(|&t| line.d0(t).unwrap()).collect();
            let inner = places.len() + 1..=places.len() + at.len();
            let nodes = std::iter::once(k + 1).chain(inner);
            let nodes = nodes.chain([(k + 1) % count + 1]).collect();
            places.extend(on);
            // Many points of the line: some of each span as far as the end of the edge.
            let mut ends: Vec<f64> = knots.into_iter().filter(|&t| t < last).collect();
            ends.push(last);
            for span in ends.windows(2) {
                let part = |k: i32| span[0] + (span[1] - span[0]) * f64::from(k) / 16.0;
                there.extend((0..=16).map(|k| line.d0(part(k)).unwrap()));
            }
            // The outer parameters are noted beside the ends of the edge.
            at.insert(0, r.from(-1e-9, 1e-9));
            at.push(last - r.from(-1e-9, 1e-9));
            rims.push(Rim {
                line,
                first: 0.0,
                last,
                nodes,
                at,
            });
        }
        places.push(hub);
        let around = rims.iter().flat_map(|rim| rim.nodes.windows(2));
        let triangles = around.map(|two| [places.len(), two[0], two[1]]).collect();
        let face = face_of(&surface, &places, triangles, &rims, None);
        let limit = [COLLISION_LIMIT, 0.2][r.below(2)];
        let Some(bound) = hold(&face, limit).unwrap() else {
            continue;
        };
        // The points of the lines, and those on the way there from the middle.
        let ways = there.iter().flat_map(|p| {
            [1.0, 0.95, 0.7, 0.45, 0.2].map(|part| {
                let (u, v) = (
                    hub.x() + part * (p.x() - hub.x()),
                    hub.y() + part * (p.y() - hub.y()),
                );
                surface.d0(u, v).unwrap().xyz()
            })
        });
        let far = farthest(&face, ways);
        assert!(bound >= far, "{seed}: {bound} {far}");
        known += 1;
        close += i32::from(far > 0.5 * bound);
    }
    assert!(known > 350 && close > 40, "{known} {close}");
}

/// A sheet with hills, five poles by five, over 0..2 by 0..3. Its first patch is `narrow` by `u`.
fn hills(narrow: f64) -> Surface {
    let pole = |i: usize, j: usize| {
        let high = [0.0, 3.0, -2.0, 1.5, 0.5][(2 * i + 3 * j) % 5];
        Pnt::new(4.0 * i as f64, 3.0 * j as f64 + 0.3 * high, high)
    };
    let poles: Vec<Pnt> = (0..25).map(|n| pole(n / 5, n % 5)).collect();
    let (us, vs, mults) = ([0.0, narrow, 2.0], [0.0, 1.0, 3.0], [4, 1, 4]);
    let sheet =
        BSplineSurface::new(&poles, 5, &us, &vs, &mults, &mults, 3, 3, false, false).unwrap();
    Surface::BSpline(sheet)
}

/// A tube that goes round by `u` and begins again behind 4.
fn tube() -> Surface {
    let around = [(5.0, 0.0), (9.0, 3.0), (0.0, 5.0), (-3.0, 3.0)];
    let around = around.into_iter().chain([(-5.0, 0.0), (-3.0, -3.0)]);
    let around = around.chain([(0.0, -5.0), (3.0, -4.0)]);
    let poles: Vec<Pnt> = around
        .flat_map(|(x, y)| [0.0, 6.0].map(|z| Pnt::new(x, y, z)))
        .collect();
    let us = [0.0, 1.0, 2.0, 3.0, 4.0];
    let (mu, mv) = ([2; 5], [2, 2]);
    let tube = BSplineSurface::new(&poles, 2, &us, &[0.0, 1.0], &mu, &mv, 2, 1, true, false);
    Surface::BSpline(tube.unwrap())
}

#[test]
fn the_derivatives_are_within_their_bounds() {
    let at = Ax3::default();
    let around = [((0.1, 0.2), (0.4, 0.9)), ((0.3, 0.5), (1.4, 2.5))];
    // Beyond the sheet by a little at both ends.
    let on_hills = [
        ((-1e-4, -1e-4), (0.2, 0.3)),
        ((1.7, 2.6), (2.0001, 3.0001)),
        ((0.3, 0.5), (1.4, 2.5)),
    ];
    type Part = ((f64, f64), (f64, f64));
    let all: [(Surface, &[Part]); 6] = [
        (
            CylindricalSurface::new(at, 7.0)
                .map(Surface::Cylinder)
                .unwrap(),
            &around,
        ),
        (
            ConicalSurface::new(at, 0.4, 2.0)
                .map(Surface::Cone)
                .unwrap(),
            &around,
        ),
        (
            SphericalSurface::new(at, 5.0).map(Surface::Sphere).unwrap(),
            &around,
        ),
        (
            ToroidalSurface::new(at, 9.0, 2.0)
                .map(Surface::Torus)
                .unwrap(),
            &around,
        ),
        (hills(0.7), &on_hills),
        // Beyond a narrow patch by a hundredth of it.
        (hills(1e-7), &[((-9e-10, 0.5), (0.5e-7, 0.6))]),
    ];
    for (surface, places) in all {
        let surface = HSurface::new(surface);
        let bends = Bends::of(&surface, 0.1, 0.1).unwrap().unwrap();
        for &(low, high) in places {
            let most = bends.over(low, high).unwrap().bend;
            for (i, j) in (0..=20).flat_map(|i| (0..=20).map(move |j| (i, j))) {
                let part = |low: f64, high: f64, k: i32| low + (high - low) * f64::from(k) / 20.0;
                let d = (surface.d2(part(low.0, high.0, i), part(low.1, high.1, j))).unwrap();
                let all = [d.d2u, d.d2uv, d.d2v, d.d1u, d.d1v];
                for (d, most) in all.iter().zip(most) {
                    let room = 1e-9 + 1e-9 * most;
                    assert!(d.magnitude() <= most + room, "{surface:?}: {d:?} {most}");
                }
            }
        }
    }
    // Nothing is known of a surface that begins again, of one that ends between its knots, nor far beyond the end.
    let tube = HSurface::new(tube());
    assert!(Bends::of(&tube, 0.1, 0.1).unwrap().is_none());
    let poles: Vec<Pnt> = (0..8)
        .map(|n| Pnt::new(f64::from(n / 2), f64::from(n % 2), 0.0))
        .collect();
    let (us, mu) = ([0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0], [1; 7]);
    let loose = BSplineSurface::new(
        &poles,
        2,
        &us,
        &[0.0, 1.0],
        &mu,
        &[2, 2],
        2,
        1,
        false,
        false,
    );
    let loose = HSurface::new(Surface::BSpline(loose.unwrap()));
    assert!(Bends::of(&loose, 0.1, 0.1).unwrap().is_none());
    let sheet = HSurface::new(hills(0.7));
    let bends = Bends::of(&sheet, 0.1, 0.1).unwrap().unwrap();
    assert!(bends.over((-0.1, 0.0), (0.2, 0.3)).is_none());
}
