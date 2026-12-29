//! How far a face and its triangles can be apart, proven.
//!
//! The mesher measures its triangles at a few points and tells the distance between points of the same parameters. On a
//! patch whose parameters run askew that is no distance between surface and triangles but one along the surface. What is
//! here comes from the geometry alone, both ways: from every point of the face to its triangles and back.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface,
};
use occt_geomfill::geomlib::planar_surface;
use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::poly::{PolygonOnTriangulation, Triangulation};
use occt_topo::{Edge, Explorer, Location, ShapeEnum, Vertex};

use crate::error::{Answer, Failure};
use crate::meshed::{sides_along, sides_of, MeshedFace, Side};

/// A plane face and its triangles, by direction (mm).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Flat {
    /// Both lie within so much of one plane.
    pub normal: f64,
    /// The outline of the face is so close to that of the triangles, in the plane.
    pub inplane: f64,
}

/// A patch whose poles leave one plane by more than this (mm) is not taken for a plane.
const PLANE: f64 = 1e-3;

/// `None` where the face is not shown to be plane, or its triangles do not cover it once.
///
/// The surface is a plane, or a spline that lies within the hull of its poles. All triangles look to the same side of the
/// plane, so they cover what their outline encloses, once: the lines of the edges. A point of the face outside of that lies
/// between a line and its edge.
pub(crate) fn flat(face: &MeshedFace) -> Answer<Option<Flat>> {
    let Some(surface) = face.surface.as_ref().map(untrimmed) else {
        return Ok(None);
    };
    let poles = match &**surface {
        Surface::Plane(_) => &[][..],
        Surface::BSpline(s) => s.poles(),
        Surface::Bezier(s) => s.poles(),
        _ => return Ok(None),
    };
    let Some(plane) = planar_surface(surface, PLANE)? else {
        return Ok(None);
    };
    let (origin, normal) = (plane.location().xyz(), plane.axis().direction().xyz());
    let off = |p: XYZ| (p - origin).dot(normal).abs();
    let poles = poles.iter().map(|p| off(p.xyz())).fold(0.0, f64::max);
    if poles.is_nan() || poles > PLANE {
        return Ok(None);
    }
    let mesh = face.mesh.read();
    let mut side = 0.0;
    for t in &mesh.triangles {
        work::tick();
        let [a, b, c] = t.map(|n| mesh.nodes[n - 1].xyz());
        let across = (b - a).crossed(c - a);
        let (size, along) = (across.modulus(), across.dot(normal));
        // (None may be folded over, nor without area.)
        let is_flat = size > 1e-300 && along.abs() >= 0.9 * size && along * side >= 0.0;
        if !is_flat {
            return Ok(None);
        }
        side = along;
    }
    let nodes = mesh.nodes.iter().map(|p| off(p.xyz())).fold(0.0, f64::max);
    let inplane = match outline(face, &mesh)? {
        Some(proven) => proven,
        None => match outline_measured(face, &mesh)? {
            Some(measured) => measured,
            None => return Ok(None),
        },
    };
    let found = Flat {
        normal: poles + nodes,
        inplane,
    };
    Ok((found.normal + found.inplane).is_finite().then_some(found))
}

/// The largest tolerance of a face, of its edges and of its vertices.
pub(crate) fn tolerance(face: &MeshedFace) -> f64 {
    let edges = Explorer::find(&face.face, ShapeEnum::Edge)
        .map(|e| tool::tolerance_edge(&Edge::from_shape_unchecked(e)));
    let vertices = Explorer::find(&face.face, ShapeEnum::Vertex)
        .map(|v| tool::tolerance_vertex(&Vertex::from_shape_unchecked(v)));
    edges
        .chain(vertices)
        .fold(tool::tolerance_face(&face.face), f64::max)
}

fn untrimmed(mut surface: &HSurface) -> &HSurface {
    while let Surface::RectangularTrimmed(t) = &**surface {
        work::tick();
        surface = t.basis_surface();
    }
    surface
}

// ---- the outline ---------------------------------------------------------------------------------------

/// The edges of a face that have a curve, each with its line on the triangles.
fn lines(
    face: &MeshedFace,
) -> impl Iterator<Item = (Edge, Option<std::sync::Arc<PolygonOnTriangulation>>)> + '_ {
    Explorer::find(&face.face, ShapeEnum::Edge)
        .map(Edge::from_shape_unchecked)
        .filter(|e| !tool::degenerated(e))
        .map(|e| {
            let here = Location::default();
            let line = tool::polygon_on_triangulation(&e, Some(&face.mesh), &here)
                .filter(|line| line.parameters.len() == line.nodes.len() && line.nodes.len() > 1);
            (e, line)
        })
}

/// How far the edges of a face and their lines can be apart, with the tolerance of the edges. `None` where that is not
/// known: no line, no curve, or one whose chords prove nothing.
///
/// Over each chord the curve is shown never to turn back along it. So its points match those of the chord one by one, and
/// each lies as far from its own as from the line through the chord, at most.
fn outline(face: &MeshedFace, mesh: &Triangulation) -> Answer<Option<f64>> {
    let mut worst = 0.0_f64;
    for (edge, line) in lines(face) {
        work::tick();
        let (Some(line), Some(curve)) = (line, tool::curve_transformed(&edge)?.0) else {
            return Ok(None);
        };
        let corners: Vec<XYZ> = line
            .nodes
            .iter()
            .map(|&n| mesh.nodes[n - 1].xyz())
            .collect();
        let Some(off) = off_the_chords(&curve, &line.parameters, &corners)? else {
            return Ok(None);
        };
        worst = worst.max(off + tool::tolerance_edge(&edge));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// How far `curve` is from the line of `corners`, which it passes at `places`.
fn off_the_chords(curve: &HCurve, places: &[f64], corners: &[XYZ]) -> Answer<Option<f64>> {
    let mut curve = curve;
    while let Curve::Trimmed(t) = &**curve {
        work::tick();
        curve = t.basis_curve();
    }
    let on: Vec<XYZ> = (places.iter())
        .map(|&t| Ok(curve.d0(t)?.xyz()))
        .collect::<Answer<_>>()?;
    // How far each piece of the curve can be from the chord of its own ends; the rest is what those are off.
    let own: Vec<f64> = match &**curve {
        Curve::Line(_) => vec![0.0; places.len() - 1],
        Curve::Circle(c) => {
            let turns: Vec<f64> = places.windows(2).map(|t| (t[1] - t[0]).abs()).collect();
            if turns.iter().any(|&turn| turn >= std::f64::consts::PI) {
                return Ok(None);
            }
            let sagitta = |turn: &f64| c.radius() * (1.0 - (0.5 * turn).cos());
            turns.iter().map(sagitta).collect()
        }
        Curve::BSpline(_) | Curve::Bezier(_) => {
            let spline = curve_to_bspline_curve(curve, ParameterisationType::TgtThetaOver2)?;
            match hulls(spline, places, &on)? {
                Some(own) => own,
                None => return Ok(None),
            }
        }
        _ => return Ok(None),
    };
    let ends = |k: usize| (on[k] - corners[k]).modulus();
    let off = (own.iter().enumerate()).map(|(k, own)| own + ends(k).max(ends(k + 1)));
    // (The rounding of what is computed here.)
    Ok(Some(off.fold(0.0, f64::max) + 1e-9))
}

/// By piece of a spline between two of `places`, how far its poles are from the chord between its ends `on` the curve. The
/// piece lies within the hull of its poles. `None` where they turn back along the chord: then the curve may do so too.
fn hulls(mut spline: BSplineCurve, places: &[f64], on: &[XYZ]) -> Answer<Option<Vec<f64>>> {
    /// Each piece is cut into so many first: the poles of a short one are close to it.
    const CUTS: usize = 4;
    if spline.is_rational() || spline.is_periodic() {
        return Ok(None);
    }
    let forward = places[0] < places[1];
    let mut cuts: Vec<f64> = places
        .windows(2)
        .flat_map(|t| (0..CUTS).map(|k| t[0] + (t[1] - t[0]) * k as f64 / CUTS as f64))
        .chain([places[places.len() - 1]])
        .chain(spline.knots().iter().copied())
        .collect();
    cuts.sort_unstable_by(f64::total_cmp);
    cuts.dedup();
    let (first, last) = (spline.knots()[0], spline.knots()[spline.knots().len() - 1]);
    let (from, to) = (
        places[0].min(places[places.len() - 1]),
        places[0].max(places[places.len() - 1]),
    );
    let inside = |t: &f64| first <= *t && *t <= last;
    if !inside(&from) || !inside(&to) {
        return Ok(None);
    }
    cuts.retain(|&t| first < t && t < last);
    let degree = spline.degree();
    spline.insert_knots(&cuts, &vec![degree; cuts.len()], 0.0, false)?;
    // (A knot next to another one may have been taken for it.)
    let knots = spline.knots();
    let nearest = |t: f64| {
        let k = knots.partition_point(|&knot| knot < t);
        if k > 0 && (k == knots.len() || t - knots[k - 1] < knots[k] - t) {
            k - 1
        } else {
            k
        }
    };
    let (degree, poles) = (degree as usize, spline.poles());
    if poles.len() != degree * (knots.len() - 1) + 1 {
        return Ok(None);
    }
    let mut out = Vec::with_capacity(places.len() - 1);
    for (t, ends) in places.windows(2).zip(on.windows(2)) {
        work::tick();
        let (low, high) = (nearest(t[0].min(t[1])), nearest(t[0].max(t[1])));
        let piece = &poles[degree * low..=degree * high];
        let along = ends[1] - ends[0];
        let length = along.modulus();
        if length <= 1e-9 || (t[0] < t[1]) != forward {
            return Ok(None);
        }
        let along = along * (1.0 / length);
        let across = |p: XYZ| (p - ends[0]).cross_magnitude(along);
        out.push(piece.iter().map(|p| across(p.xyz())).fold(0.0, f64::max));
        let way = if forward { along } else { -along };
        if piece
            .windows(2)
            .any(|p| (p[1].xyz() - p[0].xyz()).dot(way) < 0.0)
        {
            return Ok(None);
        }
    }
    Ok(Some(out))
}

/// The same measured, at three points over each chord, with what the mesher says of the edge on top.
fn outline_measured(face: &MeshedFace, mesh: &Triangulation) -> Answer<Option<f64>> {
    let mut worst = 0.0_f64;
    for (edge, line) in lines(face) {
        work::tick();
        let Some(line) = line else {
            return Ok(None);
        };
        let curve = BRepAdaptorCurve::new(&edge)?;
        let mut off = line.deflection;
        for (n, t) in line.nodes.windows(2).zip(line.parameters.windows(2)) {
            work::tick();
            let (a, b) = (mesh.nodes[n[0] - 1].xyz(), mesh.nodes[n[1] - 1].xyz());
            for part in [0.25, 0.5, 0.75] {
                let p = curve.d0(t[0] + part * (t[1] - t[0]))?.xyz();
                off = off.max((nearest_on(a, b, p) - p).modulus());
            }
        }
        worst = worst.max(off + tool::tolerance_edge(&edge));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// The point between `a` and `b` that is nearest to `p`.
fn nearest_on(a: XYZ, b: XYZ, p: XYZ) -> XYZ {
    let along = b - a;
    let size = along.square_modulus();
    let t = if size > 0.0 {
        (along.dot(p - a) / size).clamp(0.0, 1.0)
    } else {
        0.5
    };
    a + along * t
}

// ---- the outline in the parameters ---------------------------------------------------------------------
//
// A face is its surface over a region of the parameters, whose outline are the lines that its edges have there. The corners
// of its triangles have parameters too. Where a side of a triangle and the piece of the line that belongs to it are matched
// point by point, all that lies between them is on the way from a point to its match. So no point of the face is farther
// from one that has a triangle than the surface moves on such a way, nor back. The curves of the edges in space and their
// tolerances are not in this: they tell how two faces fit together.

/// The parameters of the corners of the triangles, and how far the face and its triangles can reach beyond one another
/// there (mm). `None` where that is not known.
///
/// Where the lines of two edges do not meet, the mesher took the end of one for the corner between them. Here it is the one
/// whose point is nearer to the corner.
fn outline_in_parameters(
    face: &MeshedFace,
    mesh: &Triangulation,
    surface: &HSurface,
    bends: &Bends,
) -> Answer<Option<(Vec<Pnt2d>, f64)>> {
    let mut all = Vec::new();
    for (edge, line) in lines(face) {
        let (Some(line), Some(curve)) = (line, line_on_surface(face, mesh, &edge)?) else {
            return Ok(None);
        };
        let (_, first, last, _) = tool::curve_on_surface(&edge, &face.face);
        let ends = [
            line.parameters[0],
            line.parameters[line.parameters.len() - 1],
        ];
        let room = occt_gp::precision::p_confusion();
        if (ends[0].min(ends[1]) - first).abs() > room || (ends[0].max(ends[1]) - last).abs() > room
        {
            return Ok(None);
        }
        all.push((line, untrimmed_line(curve)));
    }
    let mut places = mesh.uv_nodes.clone();
    for (line, curve) in &all {
        for (&n, &t) in line.nodes.iter().zip(&line.parameters) {
            work::tick();
            let (here, there) = (places[n - 1], curve.d0(t)?);
            let node = mesh.nodes[n - 1].xyz();
            let off =
                |p: Pnt2d| Ok::<_, Failure>((surface.d0(p.x(), p.y())?.xyz() - node).modulus());
            if off(there)? < off(here)? {
                places[n - 1] = there;
            }
        }
    }
    if !is_covered_once(&all, mesh, &places) {
        return Ok(None);
    }
    let Some(Beside { low, high, .. }) = between_the_lines(&all, &places, (1.0, 1.0))? else {
        return Ok(None);
    };
    let Some([.., by_u, by_v]) = bends.over(low, high) else {
        return Ok(None);
    };
    // (A step of the parameters by (x, y) moves the surface by `by_u |x| + by_v |y|` at most.)
    let beside = between_the_lines(&all, &places, (by_u, by_v))?;
    Ok(beside.map(|beside| (places, beside.apart)))
}

/// The line of `edge` in the parameters that belongs to its nodes. An edge has two on a seam, and which of the two the
/// mesher took first does not tell: the pairs that fit do.
fn line_on_surface(
    face: &MeshedFace,
    mesh: &Triangulation,
    edge: &Edge,
) -> Answer<Option<HCurve2d>> {
    let back = edge.reversed();
    let of = |edge: &Edge| tool::curve_on_surface(edge, &face.face).0;
    let (Some(own), Some(other)) = (of(edge), of(&back)) else {
        return Ok(None);
    };
    if std::sync::Arc::ptr_eq(&own, &other) {
        return Ok(Some(own));
    }
    let here = Location::default();
    let nodes = |edge: &Edge| tool::polygon_on_triangulation(edge, Some(&face.mesh), &here);
    let (Some(first), Some(second)) = (nodes(edge), nodes(&back)) else {
        return Ok(None);
    };
    let misfit = |line: &PolygonOnTriangulation, curve: &HCurve2d| -> Answer<f64> {
        let mut out = 0.0;
        for (&n, &t) in line.nodes.iter().zip(&line.parameters) {
            work::tick();
            out += curve.d0(t)?.distance(&mesh.uv_nodes[n - 1]);
        }
        Ok(out)
    };
    let straight = misfit(&first, &own)? + misfit(&second, &other)?;
    let crossed = misfit(&first, &other)? + misfit(&second, &own)?;
    Ok(Some(if crossed < straight { other } else { own }))
}

type Line = (std::sync::Arc<PolygonOnTriangulation>, HCurve2d);

/// Whether the triangles have `all` lines of the edges for their outline, and none is folded over: so they cover what these
/// enclose in the parameters, once.
fn is_covered_once(all: &[Line], mesh: &Triangulation, places: &[Pnt2d]) -> bool {
    work::ticks(mesh.triangles.len());
    let mut on_edges: Vec<Side> = (all.iter())
        .flat_map(|(line, _)| sides_along(&line.nodes))
        .collect();
    on_edges.sort_unstable();
    let mut sides: Vec<Side> = mesh.triangles.iter().flat_map(|&t| sides_of(t)).collect();
    sides.sort_unstable();
    let ends = sides.chunk_by(|a, b| a == b).filter(|of| of.len() == 1);
    let turn = |t: &[usize; 3]| {
        let [a, b, c] = t.map(|n| places[n - 1]);
        (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x())
    };
    let turns = || mesh.triangles.iter().map(turn);
    ends.flatten().eq(&on_edges) && (turns().all(|t| t >= 0.0) || turns().all(|t| t <= 0.0))
}

/// The lines of the edges and the sides of the triangles beside them.
struct Beside {
    /// The largest sum of the steps by `u` and by `v` from a point to its match.
    apart: f64,
    /// From where to where both reach.
    low: (f64, f64),
    high: (f64, f64),
}

/// `scale`: how much `u` and `v` are stretched. `None` for a line whose chords prove nothing.
fn between_the_lines(all: &[Line], places: &[Pnt2d], scale: (f64, f64)) -> Answer<Option<Beside>> {
    let stretched = |p: Pnt2d| XYZ::new(p.x() * scale.0, p.y() * scale.1, 0.0);
    let mut out = Beside {
        apart: 0.0,
        low: (f64::INFINITY, f64::INFINITY),
        high: (f64::NEG_INFINITY, f64::NEG_INFINITY),
    };
    for (line, curve) in all {
        work::tick();
        let at = within(curve, &line.parameters);
        let on: Vec<XYZ> = (at.iter())
            .map(|&t| Ok(stretched(curve.d0(t)?)))
            .collect::<Answer<_>>()?;
        // How far the pieces of the line can be from the chords between their ends.
        let own = match &**curve {
            Curve2d::Line(_) => 0.0,
            Curve2d::BSpline(s) if !s.is_rational() && !s.is_periodic() => {
                let poles = s.poles().into_iter().map(|p| Pnt::from_xyz(stretched(p)));
                let (knots, mults) = (s.knots().to_vec(), s.multiplicities().to_vec());
                let lifted = BSplineCurve::new(poles.collect(), knots, mults, s.degree(), false)?;
                match hulls(lifted, &at, &on)? {
                    Some(own) => own.into_iter().fold(0.0, f64::max),
                    None => return Ok(None),
                }
            }
            _ => return Ok(None),
        };
        for (&n, &p) in line.nodes.iter().zip(&on) {
            work::tick();
            let node = stretched(places[n - 1]);
            let end = (node.x() - p.x()).abs() + (node.y() - p.y()).abs();
            // (The rounding of what is computed here.)
            let apart = own * std::f64::consts::SQRT_2 + end + 1e-9;
            out.apart = out.apart.max(apart);
            for p in [node, p] {
                out.low = (out.low.0.min(p.x() - own), out.low.1.min(p.y() - own));
                out.high = (out.high.0.max(p.x() + own), out.high.1.max(p.y() + own));
            }
        }
    }
    Ok(out.apart.is_finite().then_some(out))
}

/// The `places` on a spline, those at its end that the rounding put beside it.
fn within(curve: &Curve2d, places: &[f64]) -> Vec<f64> {
    let Curve2d::BSpline(s) = curve else {
        return places.to_vec();
    };
    let (first, last) = (s.knots()[0], s.knots()[s.knots().len() - 1]);
    let room = 1e-12 * first.abs().max(last.abs());
    let inside = |t: f64| Some(t.clamp(first, last)).filter(|end| (end - t).abs() <= room);
    places.iter().map(|&t| inside(t).unwrap_or(t)).collect()
}

fn untrimmed_line(mut curve: HCurve2d) -> HCurve2d {
    while let Curve2d::Trimmed(t) = &*curve {
        work::tick();
        curve = t.basis_curve().clone();
    }
    curve
}

// ---- curved faces --------------------------------------------------------------------------------------

/// How large the derivatives of a surface can be over a part of its parameters: by `u` twice, by both, by `v` twice, and
/// the first ones by `u` and by `v`.
type Bend = [f64; 5];

/// Bounds of the derivatives of a surface.
pub(crate) enum Bends {
    /// A torus, a sphere or a cylinder: the same everywhere.
    Even(Bend),
    /// A cone: the radius at `v = 0`, and by how much it grows with `v`.
    Cone(f64, f64),
    Spline(Net),
}

/// A spline cut into patches of one polynomial each. The derivatives of a patch are such polynomials again, and within the
/// hull of their poles, which are differences of its own.
pub(crate) struct Net {
    /// Where the patches meet.
    u: Vec<f64>,
    v: Vec<f64>,
    /// By patch, those of the next `v` first.
    bends: Vec<Bend>,
    /// By `u` and by `v` the degree; `None` where the surface goes round and begins again.
    degree: [Option<i32>; 2],
}

/// A face has at most so many patches.
const PATCHES: usize = 16384;
/// A span is cut into at most so many.
const CUTS: usize = 64;

impl Bends {
    /// Of a surface under triangles that are about `du` and `dv` wide. `None` where nothing is proven: for splines with
    /// weights, and for the kinds that are not listed here.
    pub(crate) fn of(surface: &HSurface, du: f64, dv: f64) -> Answer<Option<Bends>> {
        Ok(Some(match &**untrimmed(surface) {
            Surface::Cylinder(s) => Bends::Even([s.radius(), 0.0, 0.0, s.radius(), 1.0]),
            Surface::Cone(s) => Bends::Cone(s.ref_radius(), s.semi_angle().sin()),
            Surface::Sphere(s) => Bends::Even([s.radius(); 5]),
            Surface::Torus(s) => {
                let (major, minor) = (s.major_radius(), s.minor_radius());
                Bends::Even([major + minor, minor, minor, major + minor, minor])
            }
            Surface::BSpline(s) if !s.is_u_rational() && !s.is_v_rational() => {
                return Ok(Net::of(s, du, dv)?.map(Bends::Spline));
            }
            _ => return Ok(None),
        }))
    }

    /// Over the parameters from `low` to `high`.
    fn over(&self, low: (f64, f64), high: (f64, f64)) -> Option<Bend> {
        match self {
            Bends::Even(bend) => Some(*bend),
            Bends::Cone(radius, growth) => {
                let at = |v: f64| (radius + v * growth).abs();
                let widest = at(low.1).max(at(high.1));
                Some([widest, growth.abs(), 0.0, widest, 1.0])
            }
            Bends::Spline(net) => {
                let (us, more_u) = patches(&net.u, low.0, high.0, net.degree[0])?;
                let (vs, more_v) = patches(&net.v, low.1, high.1, net.degree[1])?;
                let mut most = [0.0_f64; 5];
                for i in us {
                    work::tick();
                    for bend in &net.bends[i * (net.v.len() - 1)..][vs.clone()] {
                        work::tick();
                        most = std::array::from_fn(|k| most[k].max(bend[k]));
                    }
                }
                Some(most.map(|most| most * more_u * more_v))
            }
        }
    }
}

/// A line that was found by projection ends beside the end of the surface now and then: by no more than this much of the
/// patch there.
const BEYOND: f64 = 0.01;

/// The patches between `from` and `to`, and how many times larger than in them the derivatives can be. That is 1 but where
/// it reaches beyond the end of the surface, whose last polynomial goes on there. `None` where it reaches too far.
///
/// Of a polynomial of degree `n` with poles up to `P`, the value at `-e` is at most `P (1 + 2 e)^n`: the sum of its
/// Bernstein polynomials without their signs.
fn patches(
    ends: &[f64],
    from: f64,
    to: f64,
    degree: Option<i32>,
) -> Option<(std::ops::Range<usize>, f64)> {
    let room = occt_gp::precision::p_confusion();
    let last = ends.len() - 2;
    let mut more = 1.0;
    if !(from >= ends[0] - room && to <= ends[last + 1] + room) {
        let before = (ends[0] - from) / (ends[1] - ends[0]);
        let after = (to - ends[last + 1]) / (ends[last + 1] - ends[last]);
        let beyond = before.max(after);
        if beyond.is_nan() || beyond > BEYOND {
            return None;
        }
        more = (1.0 + 2.0 * beyond).powi(degree?);
    }
    let first = ends.partition_point(|&t| t <= from).clamp(1, last + 1) - 1;
    // (What ends where a patch does needs only the one before.)
    let end = ends.partition_point(|&t| t < to).clamp(first + 1, last + 1);
    Some((first..end, more))
}

impl Net {
    fn of(s: &BSplineSurface, du: f64, dv: f64) -> Answer<Option<Net>> {
        let mut s = s.clone();
        let degree = [
            (!s.is_u_periodic()).then(|| s.u_degree()),
            (!s.is_v_periodic()).then(|| s.v_degree()),
        ];
        if s.is_u_periodic() {
            s.set_u_not_periodic();
        }
        if s.is_v_periodic() {
            s.set_v_not_periodic();
        }
        let mut cuts = CUTS;
        let (u, v) = loop {
            let (u, v) = (cut(s.u_knots(), du, cuts), cut(s.v_knots(), dv, cuts));
            if u.len() * v.len() <= PATCHES || cuts == 1 {
                break (u, v);
            }
            cuts /= 2;
        };
        let (p, q) = (s.u_degree(), s.v_degree());
        let inner = |ends: &[f64]| ends[1..ends.len() - 1].to_vec();
        // (No knot to add is a mistake to the kernel.)
        if u.len() > 2 {
            s.insert_u_knots(&inner(&u), &vec![p; u.len() - 2], 0.0, false)?;
        }
        if v.len() > 2 {
            s.insert_v_knots(&inner(&v), &vec![q; v.len() - 2], 0.0, false)?;
        }
        let (p, q) = (p as usize, q as usize);
        let wide = q * (v.len() - 1) + 1;
        // (A knot next to another one may have been taken for it.)
        if s.poles().len() != wide * (p * (u.len() - 1) + 1) {
            return Ok(None);
        }
        let pole = |i: usize, j: usize| s.poles()[i * wide + j].xyz();
        let mut bends = Vec::with_capacity((u.len() - 1) * (v.len() - 1));
        for (i, du) in u.windows(2).map(|t| t[1] - t[0]).enumerate() {
            work::tick();
            for (j, dv) in v.windows(2).map(|t| t[1] - t[0]).enumerate() {
                work::tick();
                let at = |a: usize, b: usize| pole(i * p + a, j * q + b);
                let mut most = [0.0_f64; 5];
                let mut see = |k: usize, d: XYZ| most[k] = most[k].max(d.square_modulus());
                for a in 0..=p {
                    work::tick();
                    for b in 0..=q {
                        work::tick();
                        if a + 2 <= p {
                            see(0, at(a + 2, b) - at(a + 1, b) * 2.0 + at(a, b));
                        }
                        if a < p && b < q {
                            see(1, at(a + 1, b + 1) - at(a + 1, b) - at(a, b + 1) + at(a, b));
                        }
                        if b + 2 <= q {
                            see(2, at(a, b + 2) - at(a, b + 1) * 2.0 + at(a, b));
                        }
                        if a < p {
                            see(3, at(a + 1, b) - at(a, b));
                        }
                        if b < q {
                            see(4, at(a, b + 1) - at(a, b));
                        }
                    }
                }
                let (p, q) = (p as f64, q as f64);
                bends.push([
                    most[0].sqrt() * p * (p - 1.0) / (du * du),
                    most[1].sqrt() * p * q / (du * dv),
                    most[2].sqrt() * q * (q - 1.0) / (dv * dv),
                    most[3].sqrt() * p / du,
                    most[4].sqrt() * q / dv,
                ]);
            }
        }
        Ok(Some(Net {
            u,
            v,
            bends,
            degree,
        }))
    }
}

/// The knots, and between them as many places as make pieces of about `size`, `most` for each span.
fn cut(knots: &[f64], size: f64, most: usize) -> Vec<f64> {
    let mut out = vec![knots[0]];
    for span in knots.windows(2) {
        work::tick();
        let long = span[1] - span[0];
        let finest = long / (1e3 * occt_gp::precision::p_confusion());
        let pieces = (long / size).ceil().min(finest).clamp(1.0, most as f64) as usize;
        out.extend((1..pieces).map(|k| span[0] + long * k as f64 / pieces as f64));
        out.push(span[1]);
    }
    out
}

/// A corner of a triangle, or of a piece of one: the parameters of a point of the surface, a point of the triangle, and
/// how far the two are apart.
#[derive(Clone, Copy)]
struct Corner {
    at: (f64, f64),
    on: XYZ,
    off: f64,
}

fn corner(surface: &HSurface, at: (f64, f64), on: impl Fn(XYZ) -> XYZ) -> Answer<Corner> {
    let there = surface.d0(at.0, at.1)?.xyz();
    let on = on(there);
    let off = (there - on).modulus();
    Ok(Corner { at, on, off })
}

/// What is needed to bound how far a curved face is from its triangles.
pub(crate) struct Curved<'a> {
    face: &'a MeshedFace,
    surface: &'a HSurface,
    bends: Bends,
    /// The corners of the triangles.
    corners: Vec<Corner>,
    /// How far the outline of the face is from that of the triangles, with the tolerance of the face.
    around: f64,
    /// What `bounds` tells of the worst triangle at least, however often the triangles are split: their corners stay.
    pub least: f64,
}

/// A piece of a triangle is halved at most so often.
const DEPTH: u32 = 6;

impl<'a> Curved<'a> {
    /// `None` where nothing is proven for this face.
    ///
    /// The outline is measured on the edges first. An edge has a tolerance for the worst of its faces, and counts with it for
    /// all of them. Where that alone is beyond `limit` (mm), the outline is measured in the parameters of this face.
    pub(crate) fn of(face: &'a MeshedFace, limit: f64) -> Answer<Option<Curved<'a>>> {
        let mesh = face.mesh.read();
        let (Some(surface), true) = (&face.surface, mesh.has_uv_nodes()) else {
            return Ok(None);
        };
        // The middle one of the widths of all triangles.
        let width = |of: fn(&Pnt2d) -> f64| {
            let wide = |t: &[usize; 3]| {
                let [a, b, c] = t.map(|n| of(&mesh.uv_nodes[n - 1]));
                a.max(b).max(c) - a.min(b).min(c)
            };
            let mut all: Vec<f64> = mesh.triangles.iter().map(wide).collect();
            let middle = all.len() / 2;
            *all.select_nth_unstable_by(middle, f64::total_cmp).1
        };
        let Some(bends) = Bends::of(surface, width(Pnt2d::x), width(Pnt2d::y))? else {
            return Ok(None);
        };
        let with = |places: &[Pnt2d], around: f64| {
            let corners: Vec<Corner> = (mesh.nodes.iter().zip(places))
                .map(|(p, uv)| corner(surface, (uv.x(), uv.y()), |_| p.xyz()))
                .collect::<Answer<_>>()?;
            let least = around + corners.iter().map(|c| c.off).fold(0.0, f64::max);
            Ok::<_, Failure>((least, corners, around))
        };
        let own = tool::tolerance_face(&face.face);
        let mut best = match outline(face, &mesh)? {
            Some(around) => Some(with(&mesh.uv_nodes, around + own)?),
            None => None,
        };
        if best.as_ref().is_none_or(|(least, ..)| *least > limit) {
            if let Some((places, around)) = outline_in_parameters(face, &mesh, surface, &bends)? {
                let other = with(&places, around + own)?;
                if best.as_ref().is_none_or(|(least, ..)| other.0 < *least) {
                    best = Some(other);
                }
            }
        }
        Ok(best.map(|(least, corners, around)| Curved {
            face,
            surface,
            bends,
            corners,
            around,
            least,
        }))
    }

    /// By triangle, how far it and the surface over its parameters are apart at most, both ways, with what the edges are
    /// off on top. Each is looked at no closer than it takes to see that it is well within `limit` (mm).
    ///
    /// Let `S` be the surface, `w` a point of the parameter triangle with the weights `k_i` of its corners `w_i`, and `M`
    /// the point of the triangle with the same weights. By Taylor about `w`, `S(w_i) = S(w) + S'(w) (w_i - w) + R_i`, and
    /// the sum of `k_i (w_i - w)` is 0. So `|S(w) - M|` is at most the sum of `k_i |R_i|` and what the corners are off. With
    /// the bounds A, B and C of the second derivatives, `|R_i| <= (A du_i^2 + 2 B |du_i dv_i| + C dv_i^2) / 2`. The sum of
    /// `k_i du_i^2` is the variance of three numbers within a width `du`, at most `du^2 / 4`, and with Cauchy-Schwarz that of
    /// `k_i |du_i dv_i|` is at most `du dv / 4`.
    ///
    /// Where that is too much, the triangle of the parameters is divided into four at the middles of its sides, and the flat
    /// one at the points of its sides that are nearest to the surface there. The four pieces of each cover it.
    pub(crate) fn bounds(&self, limit: f64) -> Answer<Option<Vec<f64>>> {
        let mesh = self.face.mesh.read();
        let mut out = Vec::with_capacity(mesh.triangles.len());
        for t in &mesh.triangles {
            work::tick();
            let room = limit - self.around;
            let Some(off) = self.piece(t.map(|n| self.corners[n - 1]), room, DEPTH)? else {
                return Ok(None);
            };
            out.push(off + self.around);
        }
        Ok(Some(out))
    }

    fn piece(&self, t: [Corner; 3], room: f64, depth: u32) -> Answer<Option<f64>> {
        let [a, b, c] = t;
        let least = |x: f64, y: f64, z: f64| x.min(y).min(z);
        let most = |x: f64, y: f64, z: f64| x.max(y).max(z);
        let low = (least(a.at.0, b.at.0, c.at.0), least(a.at.1, b.at.1, c.at.1));
        let high = (most(a.at.0, b.at.0, c.at.0), most(a.at.1, b.at.1, c.at.1));
        let Some([uu, uv, vv, ..]) = self.bends.over(low, high) else {
            return Ok(None);
        };
        let (du, dv) = (high.0 - low.0, high.1 - low.1);
        let bent = 0.125 * (uu * du * du + 2.0 * uv * du * dv + vv * dv * dv);
        let off = most(a.off, b.off, c.off);
        let own = off + bent;
        if !own.is_finite() {
            return Ok(None);
        }
        // Near enough, no better by looking closer, or beyond the limit whatever the pieces say.
        if own <= 0.25 * room || bent <= off || off > room || depth == 0 {
            return Ok(Some(own));
        }
        let between = |x: Corner, y: Corner| {
            let at = (0.5 * (x.at.0 + y.at.0), 0.5 * (x.at.1 + y.at.1));
            corner(self.surface, at, |p| nearest_on(x.on, y.on, p))
        };
        let (ab, bc, ca) = (between(a, b)?, between(b, c)?, between(c, a)?);
        let mut worst = 0.0_f64;
        for piece in [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]] {
            match self.piece(piece, room, depth - 1)? {
                Some(off) => worst = worst.max(off),
                None => return Ok(None),
            }
        }
        Ok(Some(worst.min(own)))
    }
}

#[cfg(test)]
mod tests {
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

    /// Puts the end of the wall on its upper edge along a spline with the poles `line`, over 0..`last`.
    fn end_wall(wall: &MeshedFace, line: impl Fn(f64) -> Vec<Pnt2d>, last: f64) {
        let is_top = |e: &Edge| {
            let (curve, first, last) = tool::curve_transformed(e).unwrap();
            let z = |t: f64| curve.as_ref().unwrap().d0(t).unwrap().z();
            z(first).min(z(last)) > HEIGHT - 1e-9
        };
        let edge = edges(&wall.face).find(is_top).unwrap();
        let (known, first, ..) = tool::curve_on_surface(&edge, &wall.face);
        let poles = line(known.unwrap().d0(first).unwrap().y());
        let degree = poles.len() as i32 - 1;
        let (knots, mults) = (vec![0.0, last], vec![degree + 1; 2]);
        let line = BSplineCurve2d::new(poles, knots, mults, degree, false).unwrap();
        let line = HCurve2d::new(Curve2d::BSpline(line));
        let (surface, here) = tool::surface(&wall.face);
        Builder
            .update_edge_pcurve(&edge, Some(line), surface.as_ref(), &here, 0.03)
            .unwrap();
    }

    #[test]
    fn a_face_that_reaches_beyond_its_triangles_is_as_far_off() {
        for by in [0.006, -0.006, 0.02, -0.02] {
            let pin = pin();
            let wall = wall(&pin);
            // The wall ends at HEIGHT + `by` in the middle of the edge.
            let bent = |level: f64| {
                vec![
                    Pnt2d::new(0.0, level),
                    Pnt2d::new(0.5 * TAU, level + 2.0 * by),
                    Pnt2d::new(TAU, level),
                ]
            };
            end_wall(&wall, bent, TAU);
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
        let straight = |level: f64| vec![Pnt2d::new(0.0, level), Pnt2d::new(TAU, level)];
        end_wall(&wall, straight, TAU - 2e-15);
        let bound = hold(&wall, COLLISION_LIMIT).unwrap().unwrap();
        assert!(bound <= COLLISION_LIMIT, "{bound}");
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
                    let part =
                        |low: f64, high: f64, k: i32| low + (high - low) * f64::from(k) / 20.0;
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
}
