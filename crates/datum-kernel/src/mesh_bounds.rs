//! How far a face and its triangles can be apart, proven.
//!
//! The mesher measures its triangles at a few points and tells the distance between points of the same parameters. On a
//! patch whose parameters run askew that is no distance between surface and triangles but one along the surface. What is
//! here comes from the geometry alone, both ways: from every point of the face to its triangles and back.

pub(crate) mod bevel;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineSurface, Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_geomfill::geomlib::planar_surface;
use occt_gp::{Pnt2d, XYZ};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::poly::{PolygonOnTriangulation, Triangulation};
use occt_topo::{Edge, Explorer, Location, ShapeEnum, Vertex};

use crate::error::{Answer, Failure};
use crate::meshed::{sides_along, MeshedFace, Side};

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

pub(crate) fn untrimmed(mut surface: &HSurface) -> &HSurface {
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
/// Over each chord the points of the curve are matched with those of the chord one by one.
pub(crate) fn outline(face: &MeshedFace, mesh: &Triangulation) -> Answer<Option<f64>> {
    outline_for(face, mesh, false)
}

fn outline_for(face: &MeshedFace, mesh: &Triangulation, conics: bool) -> Answer<Option<f64>> {
    let mut worst = 0.0_f64;
    for (edge, line) in lines(face) {
        work::tick();
        let (curve, first, last) = tool::curve_transformed(&edge)?;
        let (Some(line), Some(curve)) = (line, curve) else {
            return Ok(None);
        };
        let corners: Vec<XYZ> = line
            .nodes
            .iter()
            .map(|&n| mesh.nodes[n - 1].xyz())
            .collect();
        let Some(off) = chords(
            &curve,
            &from_end_to_end(&line, first, last),
            &corners,
            conics,
        )?
        else {
            return Ok(None);
        };
        worst = worst.max(off + tool::tolerance_edge(&edge));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// The parameters of an edge from `first` to `last` at the corners of the triangles on it. The outer ones are its ends,
/// whatever the mesher noted there: how far these are from the corners counts, and so does all that lies between them.
fn from_end_to_end(line: &PolygonOnTriangulation, first: f64, last: f64) -> Vec<f64> {
    let mut out = line.parameters.clone();
    if let [start, .., end] = &mut out[..] {
        (*start, *end) = if start <= end {
            (first, last)
        } else {
            (last, first)
        };
    }
    out
}

/// Maximum deviation from a chord subtending `turn` radians (at most π).
pub(crate) fn sagitta(radius: f64, turn: f64) -> f64 {
    radius * (1.0 - (0.5 * turn).cos())
}

/// How far `curve` is from the line of `corners`, which it passes at `places`.
pub(crate) fn off_the_chords(
    curve: &HCurve,
    places: &[f64],
    corners: &[XYZ],
) -> Answer<Option<f64>> {
    chords(curve, places, corners, false)
}

fn chords(curve: &HCurve, places: &[f64], corners: &[XYZ], conics: bool) -> Answer<Option<f64>> {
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
            turns
                .into_iter()
                .map(|turn| sagitta(c.radius(), turn))
                .collect()
        }
        // A conical tip cut across its axis. Linear interpolation
        // misses by at most max |C''| times the squared step over 8.
        Curve::Hyperbola(c) if conics => places
            .windows(2)
            .map(|p| {
                let t = p[0].abs().max(p[1].abs());
                let d2 = (c.major_radius() * t.cosh()).hypot(c.minor_radius() * t.sinh());
                (p[1] - p[0]).powi(2) * d2 / 8.0
            })
            .collect(),
        Curve::Ellipse(c) if conics => places
            .windows(2)
            .map(|p| (p[1] - p[0]).powi(2) * c.major_radius() / 8.0)
            .collect(),
        Curve::BSpline(_) | Curve::Bezier(_) => {
            let spline = curve_to_bspline_curve(curve, ParameterisationType::TgtThetaOver2)?;
            if spline.is_rational() || spline.is_periodic() {
                return Ok(None);
            }
            let spline = Spans {
                knots: spline.knot_sequence(),
                poles: spline.poles().iter().map(|p| p.xyz()).collect(),
                degree: spline.degree() as usize,
            };
            match hulls(&spline, places, &on) {
                // (By a rounding error the poles of a straight line turn back, too.)
                Some(own) if own.iter().all(|own| own.back <= 1e-9) => {
                    own.iter().map(Stray::most).collect()
                }
                _ => return Ok(None),
            }
        }
        _ => return Ok(None),
    };
    let ends = |k: usize| (on[k] - corners[k]).modulus();
    let off = (own.iter().enumerate()).map(|(k, own)| own + ends(k).max(ends(k + 1)));
    // (The rounding of what is computed here.)
    Ok(Some(off.fold(0.0, f64::max) + 1e-9))
}

/// A spline without weights that does not begin again, by the polynomials of its spans.
struct Spans<'a> {
    /// Each as often as it counts.
    knots: &'a [f64],
    poles: Vec<XYZ>,
    degree: usize,
}

impl Spans<'_> {
    /// The poles of the pieces from `from` to `to`, each piece of one polynomial, with `cuts` pieces at least. Behind its
    /// ends the last polynomial goes on, as the kernel has it; `None` where that is more than `BEYOND`.
    fn over(&self, from: f64, to: f64, cuts: usize) -> Option<Vec<Vec<XYZ>>> {
        let (degree, count) = (self.degree, self.poles.len());
        let inner = &self.knots[degree + 1..count];
        let first = inner.partition_point(|&t| t <= from);
        let mut ends: Vec<f64> = (1..cuts)
            .map(|k| from + (to - from) * k as f64 / cuts as f64)
            .filter(|&t| from < t && t < to)
            .chain(inner[first..].iter().copied().take_while(|&t| t < to))
            .chain([from, to])
            .collect();
        ends.sort_unstable_by(f64::total_cmp);
        ends.dedup();
        let mut out = Vec::with_capacity(ends.len());
        for ends in ends.windows(2) {
            work::ticks(degree * degree);
            let span = degree + inner.partition_point(|&t| t <= ends[0]);
            let (start, end) = (self.knots[span], self.knots[span + 1]);
            let beyond = (start - ends[0]).max(ends[1] - end);
            // (A span without width has no polynomial.)
            if end <= start || beyond > BEYOND * (end - start) {
                return None;
            }
            out.push(
                (0..=degree)
                    .map(|k| self.blossom(span, ends[0], ends[1], k))
                    .collect(),
            );
        }
        Some(out)
    }

    /// The blossom of the polynomial of `span` at `to` as often as `count` says, else at `from`: pole number `count` of
    /// the piece between the two.
    fn blossom(&self, span: usize, from: f64, to: f64, count: usize) -> XYZ {
        let first = span - self.degree;
        let mut poles = self.poles[first..=span].to_vec();
        for round in 1..=self.degree {
            let t = if round <= count { to } else { from };
            for k in (round..=self.degree).rev() {
                let low = self.knots[first + k];
                let high = self.knots[span + 1 + k - round];
                let part = (t - low) / (high - low);
                poles[k] = poles[k - 1] * (1.0 - part) + poles[k] * part;
            }
        }
        poles[self.degree]
    }
}

/// How far the points of a curve can be from those of the chord between its ends, matched one by one.
struct Stray {
    /// From the line through the chord.
    across: f64,
    /// Along it. A point is matched with the one beside the farthest that the curve came along the chord so far. That is
    /// itself where the curve never turns back, and else no farther from it than all its ways back together.
    back: f64,
}

impl Stray {
    fn most(&self) -> f64 {
        self.across + self.back
    }
}

/// By piece of a spline between two of `places`, how far it strays from the chord between its ends `on` the curve. `None`
/// where that is not known. The piece lies within the hull of its poles, and turns back no more than these do.
fn hulls(spline: &Spans, places: &[f64], on: &[XYZ]) -> Option<Vec<Stray>> {
    /// Each piece is cut into so many first: the poles of a short one are close to it.
    const CUTS: usize = 4;
    let forward = places[0] < places[1];
    let mut out = Vec::with_capacity(places.len() - 1);
    for (t, ends) in places.windows(2).zip(on.windows(2)) {
        work::tick();
        let along = ends[1] - ends[0];
        let length = along.modulus();
        if length.is_nan() || length <= 1e-9 || (t[0] < t[1]) != forward {
            return None;
        }
        let along = along * (1.0 / length);
        let way = if forward { along } else { -along };
        let (mut across, mut back) = (0.0_f64, 0.0);
        for piece in spline.over(t[0].min(t[1]), t[0].max(t[1]), CUTS)? {
            for &p in &piece {
                across = across.max((p - ends[0]).cross_magnitude(along));
            }
            for step in piece.windows(2) {
                back += (step[0] - step[1]).dot(way).max(0.0);
            }
        }
        out.push(Stray { across, back });
    }
    Some(out)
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
        let (first, last) = tool::range(&edge);
        let places = from_end_to_end(&line, first, last);
        let mut off = line.deflection;
        for (n, t) in line.nodes.windows(2).zip(places.windows(2)) {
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
        all.push(Line {
            places: from_end_to_end(&line, first, last),
            nodes: line.nodes.clone(),
            curve: untrimmed_line(curve),
        });
    }
    let mut places = mesh.uv_nodes.clone();
    for line in &all {
        for (&n, &t) in line.nodes.iter().zip(&line.places) {
            work::tick();
            let (here, there) = (places[n - 1], line.curve.d0(t)?);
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
    let Some(over) = bends.over(low, high) else {
        return Ok(None);
    };
    let [.., by_u, by_v] = over.bend;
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

/// The line of an edge in the parameters.
struct Line {
    curve: HCurve2d,
    /// The corners of triangles on it, and their parameters.
    nodes: Vec<usize>,
    places: Vec<f64>,
}

/// Whether the triangles have `all` lines of the edges for their outline, and none is folded over: so they cover what these
/// enclose in the parameters, once.
fn is_covered_once(all: &[Line], mesh: &Triangulation, places: &[Pnt2d]) -> bool {
    work::ticks(mesh.triangles.len());
    let mut on_edges: Vec<Side> = (all.iter())
        .flat_map(|line| sides_along(&line.nodes))
        .collect();
    on_edges.sort_unstable();
    // As they run round the triangles: two that share one run along it in opposite directions.
    let mut sides: Vec<Side> = (mesh.triangles.iter())
        .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)])
        .collect();
    sides.sort_unstable();
    let mut ends: Vec<Side> = (sides.iter())
        .filter(|&&(a, b)| sides.binary_search(&(b, a)).is_err())
        .map(|&(a, b)| (a.min(b), a.max(b)))
        .collect();
    ends.sort_unstable();
    let turn = |t: &[usize; 3]| {
        let [a, b, c] = t.map(|n| places[n - 1]);
        (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x())
    };
    let turns = || mesh.triangles.iter().map(turn);
    ends == on_edges
        && sides.windows(2).all(|two| two[0] != two[1])
        && (turns().all(|t| t >= 0.0) || turns().all(|t| t <= 0.0))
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
    for line in all {
        work::tick();
        let on: Vec<XYZ> = (line.places.iter())
            .map(|&t| Ok(stretched(line.curve.d0(t)?)))
            .collect::<Answer<_>>()?;
        // How far the pieces of the line can be from the chords between their ends.
        let own = match &*line.curve {
            Curve2d::Line(_) => 0.0,
            Curve2d::BSpline(s) if !s.is_rational() && !s.is_periodic() => {
                let spline = Spans {
                    knots: s.knot_sequence(),
                    poles: s.poles().into_iter().map(stretched).collect(),
                    degree: s.degree() as usize,
                };
                match hulls(&spline, &line.places, &on) {
                    Some(own) => own.iter().map(Stray::most).fold(0.0, f64::max),
                    None => return Ok(None),
                }
            }
            _ => return Ok(None),
        };
        for (&n, &p) in line.nodes.iter().zip(&on) {
            work::tick();
            let node = stretched(places[n - 1]);
            let end = (node.x() - p.x()).abs() + (node.y() - p.y()).abs();
            out.apart = out.apart.max(own * std::f64::consts::SQRT_2 + end);
            for p in [node, p] {
                out.low = (out.low.0.min(p.x() - own), out.low.1.min(p.y() - own));
                out.high = (out.high.0.max(p.x() + own), out.high.1.max(p.y() + own));
            }
        }
    }
    let farthest = |low: f64, high: f64| low.abs().max(high.abs());
    let size = farthest(out.low.0, out.high.0) + farthest(out.low.1, out.high.1);
    out.apart += 1e-9 + ROUNDING * size;
    Ok(out.apart.is_finite().then_some(out))
}

/// By how much of its size a parameter, and what is computed of it, can be off.
const ROUNDING: f64 = 64.0 * f64::EPSILON;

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
    /// By `u` and by `v`.
    degree: [i32; 2],
    /// Across lines of one `u`, and of one `v`.
    creases: [Vec<Crease>; 2],
}

/// A line across which the first derivative jumps: at a knot that is there as often as the degree says.
struct Crease {
    /// At which of the places where patches meet.
    end: usize,
    /// By how much, by patch along the line.
    jumps: Vec<f64>,
}

/// What is known of a surface over a part of its parameters.
#[derive(Clone, Copy, Debug)]
struct Over {
    bend: Bend,
    /// How far the creases there bring the surface from a triangle at most (mm).
    creased: f64,
    /// The one that brings it farthest: by which parameter (0 or 1), and where.
    sharpest: Option<(usize, f64)>,
}

/// A face has at most so many patches.
const PATCHES: usize = 16384;
/// A span is cut into at most so many.
const CUTS: usize = 64;

impl Bends {
    /// Of a surface under triangles that are about `du` and `dv` wide. `None` where nothing is proven: for splines that have
    /// weights or begin again behind their end, and for the kinds that are not listed here.
    pub(crate) fn of(surface: &HSurface, du: f64, dv: f64) -> Answer<Option<Bends>> {
        Ok(Some(match &**untrimmed(surface) {
            Surface::Cylinder(s) => Bends::Even([s.radius(), 0.0, 0.0, s.radius(), 1.0]),
            Surface::Cone(s) => Bends::Cone(s.ref_radius(), s.semi_angle().sin()),
            Surface::Sphere(s) => Bends::Even([s.radius(); 5]),
            Surface::Torus(s) => {
                let (major, minor) = (s.major_radius(), s.minor_radius());
                Bends::Even([major + minor, minor, minor, major + minor, minor])
            }
            Surface::BSpline(s)
                if !(s.is_u_rational() || s.is_v_rational())
                    && !(s.is_u_periodic() || s.is_v_periodic()) =>
            {
                return Ok(Net::of(s, du, dv)?.map(Bends::Spline));
            }
            _ => return Ok(None),
        }))
    }

    /// Over the parameters from `low` to `high`.
    fn over(&self, low: (f64, f64), high: (f64, f64)) -> Option<Over> {
        let smooth = |bend: Bend| Over {
            bend,
            creased: 0.0,
            sharpest: None,
        };
        match self {
            Bends::Even(bend) => Some(smooth(*bend)),
            Bends::Cone(radius, growth) => {
                let at = |v: f64| (radius + v * growth).abs();
                let widest = at(low.1).max(at(high.1));
                Some(smooth([widest, growth.abs(), 0.0, widest, 1.0]))
            }
            Bends::Spline(net) => {
                let (us, more_u) = patches(&net.u, low.0, high.0, net.degree[0])?;
                let (vs, more_v) = patches(&net.v, low.1, high.1, net.degree[1])?;
                let more = more_u * more_v;
                let mut most = [0.0_f64; 5];
                for i in us.clone() {
                    work::tick();
                    for bend in &net.bends[i * (net.v.len() - 1)..][vs.clone()] {
                        work::tick();
                        most = std::array::from_fn(|k| most[k].max(bend[k]));
                    }
                }
                let mut out = smooth(most.map(|most| most * more));
                let mut sharpest = 0.0;
                for (by, ends, low, high, across, along) in [
                    (0, &net.u, low.0, high.0, &us, &vs),
                    (1, &net.v, low.1, high.1, &vs, &us),
                ] {
                    let creases = &net.creases[by];
                    let first = creases.partition_point(|crease| crease.end <= across.start);
                    for crease in creases[first..].iter().take_while(|c| c.end < across.end) {
                        work::ticks(along.len());
                        let at = ends[crease.end];
                        let jump = crease.jumps[along.clone()]
                            .iter()
                            .fold(0.0, |a, b| b.max(a));
                        let creased = jump * more * (at - low) * (high - at) / (high - low);
                        out.creased += creased;
                        if creased > sharpest {
                            sharpest = creased;
                            out.sharpest = Some((by, at));
                        }
                    }
                }
                Some(out)
            }
        }
    }
}

/// An edge ends beside the end of its line now and then, and a line that was found by projection beside that of the surface:
/// by no more than this much of the last span or patch.
const BEYOND: f64 = 0.01;

/// The patches between `from` and `to`, and how many times larger than in them the derivatives can be. That is 1 but where
/// it reaches beyond the end of the surface, whose last polynomial goes on there. `None` where it reaches too far.
///
/// Of a polynomial of degree `n` with poles up to `P`, the value at `-e` is at most `P (1 + 2 e)^n`: the sum of its
/// Bernstein polynomials without their signs.
fn patches(ends: &[f64], from: f64, to: f64, degree: i32) -> Option<(std::ops::Range<usize>, f64)> {
    let last = ends.len() - 2;
    let mut more = 1.0;
    if !(from >= ends[0] && to <= ends[last + 1]) {
        let before = (ends[0] - from) / (ends[1] - ends[0]);
        let after = (to - ends[last + 1]) / (ends[last + 1] - ends[last]);
        let beyond = before.max(after);
        if beyond.is_nan() || beyond > BEYOND {
            return None;
        }
        more = (1.0 + 2.0 * beyond).powi(degree);
    }
    let first = ends.partition_point(|&t| t <= from).clamp(1, last + 1) - 1;
    // (What ends where a patch does needs only the one before.)
    let end = ends.partition_point(|&t| t < to).clamp(first + 1, last + 1);
    Some((first..end, more))
}

impl Net {
    fn of(s: &BSplineSurface, du: f64, dv: f64) -> Answer<Option<Net>> {
        let mut s = s.clone();
        let degree = [s.u_degree(), s.v_degree()];
        // (With fewer knots at an end the surface ends somewhere between its knots.)
        let is_whole = |mults: &[i32], degree| {
            let ends = [mults[0], mults[mults.len() - 1]];
            ends.iter().all(|&end| end == degree + 1)
        };
        if !(is_whole(s.u_multiplicities(), degree[0]) && is_whole(s.v_multiplicities(), degree[1]))
        {
            return Ok(None);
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
        let sharp = [
            sharp_ends(s.u_knots(), s.u_multiplicities(), p, &u),
            sharp_ends(s.v_knots(), s.v_multiplicities(), q, &v),
        ];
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
        let [sharp_u, sharp_v] = sharp;
        let creases = [
            creases(&u, sharp_u, p, (v.len() - 1, q), &pole),
            creases(&v, sharp_v, q, (u.len() - 1, p), &|j, i| pole(i, j)),
        ];
        Ok(Some(Net {
            u,
            v,
            bends,
            degree,
            creases,
        }))
    }
}

/// Which of the `ends` of the patches are knots at which the first derivative of a spline can jump.
fn sharp_ends(knots: &[f64], mults: &[i32], degree: i32, ends: &[f64]) -> Vec<usize> {
    let inner = 1..knots.len() - 1;
    work::ticks(knots.len());
    (inner.filter(|&k| mults[k] >= degree))
        .map(|k| ends.partition_point(|&end| end < knots[k]))
        .collect()
}

/// The creases at the ends `sharp`. A pole has its number across and along them, `along` is the number of patches there and
/// their degree. The jump is a polynomial again, whose poles are the differences between the slopes on both sides.
fn creases(
    ends: &[f64],
    sharp: Vec<usize>,
    degree: usize,
    along: (usize, usize),
    pole: &dyn Fn(usize, usize) -> XYZ,
) -> Vec<Crease> {
    let jumps = |end: usize| {
        let at = end * degree;
        let slope = |k: usize, step: XYZ| step * (degree as f64 / (ends[k + 1] - ends[k]));
        let jump = |j: usize| {
            slope(end, pole(at + 1, j) - pole(at, j))
                - slope(end - 1, pole(at, j) - pole(at - 1, j))
        };
        let most = |patch: usize| {
            work::ticks(along.1);
            let poles = patch * along.1..=(patch + 1) * along.1;
            poles.map(|j| jump(j).modulus()).fold(0.0, f64::max)
        };
        (0..along.0).map(most).collect()
    };
    (sharp.into_iter())
        .map(|end| Crease {
            end,
            jumps: jumps(end),
        })
        .collect()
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

/// The middle one of the widths of all triangles by a parameter.
fn width(mesh: &Triangulation, of: fn(&Pnt2d) -> f64) -> f64 {
    let wide = |t: &[usize; 3]| {
        let [a, b, c] = t.map(|n| of(&mesh.uv_nodes[n - 1]));
        a.max(b).max(c) - a.min(b).min(c)
    };
    let mut all: Vec<f64> = mesh.triangles.iter().map(wide).collect();
    let middle = all.len() / 2;
    *all.select_nth_unstable_by(middle, f64::total_cmp).1
}

/// From where to where three points of the parameters reach.
fn around([a, b, c]: [(f64, f64); 3]) -> ((f64, f64), (f64, f64)) {
    let least = |x: f64, y: f64, z: f64| x.min(y).min(z);
    let most = |x: f64, y: f64, z: f64| x.max(y).max(z);
    (
        (least(a.0, b.0, c.0), least(a.1, b.1, c.1)),
        (most(a.0, b.0, c.0), most(a.1, b.1, c.1)),
    )
}

/// How far the creases of a surface bring it from the triangles that they run through, at most (mm). What is measured at
/// some points of a triangle tells nothing of a fold between them. 0 for a surface with weights: nothing is known of its
/// creases, nor are they looked for.
pub(crate) fn creased(face: &MeshedFace) -> Answer<f64> {
    let mesh = face.mesh.read();
    let (Some(surface), true) = (&face.surface, mesh.has_uv_nodes()) else {
        return Ok(0.0);
    };
    let Surface::BSpline(s) = &**untrimmed(surface) else {
        return Ok(0.0);
    };
    let is_sharp = |mults: &[i32], degree| mults[1..mults.len() - 1].iter().any(|&m| m >= degree);
    if !is_sharp(s.u_multiplicities(), s.u_degree())
        && !is_sharp(s.v_multiplicities(), s.v_degree())
    {
        return Ok(0.0);
    }
    if s.is_u_rational() || s.is_v_rational() {
        return Ok(0.0);
    }
    let Some(bends) = Bends::of(surface, width(&mesh, Pnt2d::x), width(&mesh, Pnt2d::y))? else {
        return Ok(f64::INFINITY);
    };
    let mut worst = 0.0_f64;
    for t in &mesh.triangles {
        work::tick();
        let (low, high) = around(t.map(|n| (mesh.uv_nodes[n - 1].x(), mesh.uv_nodes[n - 1].y())));
        let over = bends.over(low, high);
        worst = worst.max(over.map_or(f64::INFINITY, |over| over.creased));
    }
    Ok(worst)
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
    // (`max` passes over what is no number.)
    let off = if off.is_nan() { f64::INFINITY } else { off };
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
        let Some(bends) = Bends::of(surface, width(&mesh, Pnt2d::x), width(&mesh, Pnt2d::y))?
        else {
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
    /// Across a crease the first derivative jumps, by `J` at most, and `R_i` has `J` times the way of `w_i` behind it on
    /// top. With the crease `a` from the one end of the width and `b` from the other, the sum of `k_i` times these ways is
    /// largest where `w` is on it and the corners at the ends: `a b / (a + b)`.
    ///
    /// Where that is too much, the triangle of the parameters is divided into four at the middles of its sides, and the flat
    /// one at the points of its sides that are nearest to the surface there. The four pieces of each cover it. Where most of
    /// it is a crease, both are divided along that.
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
        let (low, high) = around([a.at, b.at, c.at]);
        let Some(over) = self.bends.over(low, high) else {
            return Ok(None);
        };
        let [uu, uv, vv, by_u, by_v] = over.bend;
        let (du, dv) = (high.0 - low.0, high.1 - low.1);
        let smooth = 0.125 * (uu * du * du + 2.0 * uv * du * dv + vv * dv * dv);
        // (The parameters where it is divided are rounded.)
        let farthest = (low.0.abs().max(high.0.abs()), low.1.abs().max(high.1.abs()));
        let rounding = ROUNDING * (by_u * farthest.0 + by_v * farthest.1);
        let bent = smooth + over.creased + rounding;
        let off = a.off.max(b.off).max(c.off);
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
        let pieces = match over.sharpest.filter(|_| over.creased > smooth) {
            Some((by, at)) => self.divided_along(t, by, at)?,
            None => {
                let (ab, bc, ca) = (between(a, b)?, between(b, c)?, between(c, a)?);
                vec![[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
            }
        };
        let mut worst = 0.0_f64;
        for piece in pieces {
            match self.piece(piece, room, depth - 1)? {
                Some(off) => worst = worst.max(off),
                None => return Ok(None),
            }
        }
        Ok(Some(worst.min(own)))
    }

    /// The pieces of a triangle that has corners on both sides of the line where `u` (`by` 0) or `v` (1) is `at`.
    fn divided_along(&self, t: [Corner; 3], by: usize, at: f64) -> Answer<Vec<[Corner; 3]>> {
        let side = |x: &Corner| [x.at.0, x.at.1][by] - at;
        let is_below = t.iter().filter(|x| side(x) < 0.0).count() == 1;
        // The corner that is alone on its side.
        let alone = (t.iter())
            .position(|x| {
                if is_below {
                    side(x) < 0.0
                } else {
                    side(x) > 0.0
                }
            })
            .unwrap_or(0);
        let [a, b, c] = [0, 1, 2].map(|k| t[(alone + k) % 3]);
        let across = |x: Corner| {
            if side(&x) == 0.0 {
                return Ok(x);
            }
            let part = side(&a) / (side(&a) - side(&x));
            let mut place = [
                a.at.0 + part * (x.at.0 - a.at.0),
                a.at.1 + part * (x.at.1 - a.at.1),
            ];
            place[by] = at;
            corner(self.surface, place.into(), |p| nearest_on(a.on, x.on, p))
        };
        let (ab, ac) = (across(b)?, across(c)?);
        let mut out = vec![[a, ab, ac]];
        if side(&b) != 0.0 {
            out.push([ab, b, c]);
        }
        if side(&c) != 0.0 {
            out.push([ab, c, ac]);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests;
