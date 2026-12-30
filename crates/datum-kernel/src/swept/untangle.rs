//! A grown solid whose faces run through each other, cut where they do: at the inner edges, in creases tighter than the
//! distance and in grooves narrower than twice that. Which faces that takes `tangle.rs` says; only these are cut, and only
//! against each other. Of the pieces those stay that lie at the distance from the part: the rest is nearer.

use std::f64::consts::TAU;
use std::sync::Arc;

use occt_bop::bopalgo::Builder as Cut;
use occt_bop::tools::make_connexity_blocks_compounds;
use occt_bopds::boptools::AlgoTools3D;
use occt_brepbuilder::MakeVertex;
use occt_brepbuilder2::reshape::ReShape;
use occt_brepextrema::nearest::{nearest, Body};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface};
use occt_gp::{Dir, Dir2d, Pnt, Pnt2d, Trsf, Vec2d, Vec3};
use occt_inttools::Context;
use occt_mesh::{IncrementalMesh, Parameters};
use occt_shapefix::ShapeFixEdge;
use occt_topo::brep::tool;
use occt_topo::topods::Iterator as Children;
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum,
    Vertex,
};

use super::assemble::spline_2d;
use super::each;
use super::fit::step_towards;
use super::grower::{near, Grower, Meeting};
use super::outward::even;
use super::settle::loosest;
use super::tangle::{groups, tangle, Tangle};
use crate::brep::is_valid;
use crate::context::private_copy;
use crate::error::{fail, Answer};

const B: Builder = Builder;
/// How the faces are cut, one way after the other: how far apart (mm) two places are taken as one, and whether the cut fails
/// where the kernel cannot tell how two faces cross, or whether all pieces are there. Where two roundings touch before they
/// cross it can miss how they do, and a hair settles that. And what it cannot tell may not matter: whether the pieces close
/// says if they are right.
const ATTEMPTS: [(f64, bool); 4] = [(0.0, true), (0.0, false), (2e-6, true), (2e-6, false)];
/// mm that an edge of the result may be from its faces, if none was looser before. Valid is also what is loose enough.
const LOOSE: f64 = 1e-3;
/// mm. A place this much nearer to the part than the distance lies inside the grown part, or as much more as the common
/// borders of its faces stray.
const INSIDE: f64 = 5e-6;
/// mm between the two edges of a face without width, at most.
const WIDTH: f64 = 1e-6;

/// An edge that is not so many times as long as its corners are wide is none.
const SPECK: f64 = 1.5;
/// In the parameters of a face: two ends of edges at one corner farther apart leave a gap in its outline.
const GAP: f64 = 1e-4;

const NOT_CUT: &str = "its faces cannot be cut along a sharp inner edge or a crease";
const NOT_CLOSED: &str = "its faces do not close beside a sharp inner edge or a crease";

/// Whether a piece of a grown face is part of the surface of the grown part.
enum Own {
    /// Seen from outside.
    Is(Shape),
    IsNot,
    /// It is a splinter, without a place inside.
    Unknown,
}

impl Grower {
    pub fn untangled(&self, tangled: &Shape, tangle: &Tangle) -> Answer<Shape> {
        // What two faces leave loose that meet half way, at next to no angle, the cut cannot make tighter. Where a third one
        // crosses them there the corner is as far from that again.
        let loose = LOOSE.max(2.0 * loosest(tangled));
        if tangle.pairs.is_empty() {
            // What is left are faces that fold over inside the grown part, or in themselves. Nothing of that is seen.
            return Ok(tangled.clone());
        }
        let part = Body::new(&self.solid)?;
        let mut why = None;
        for attempt in ATTEMPTS {
            // An error of the kernel is no more than one attempt that does not come out.
            let cut = self.cut(tangled, tangle, &part, attempt);
            match cut.and_then(|done| checked(done, loose)) {
                Ok(done) => return Ok(done),
                // The last one says where the pieces do not close.
                Err(e) => why = Some(e),
            }
        }
        match why {
            Some(why) => Err(why),
            None => fail!("{NOT_CUT}"),
        }
    }

    pub fn tangle(&self, faces: &[Shape]) -> Answer<Tangle> {
        let mut inner = Vec::new();
        for e in self.edges.iter().filter(|e| e.meeting == Meeting::Inner) {
            for v in e.ends {
                let to = |way: &Vec3| self.points[v].translated(&(*way * self.by));
                inner.extend(self.corners[v].away.iter().map(to));
            }
        }
        tangle(self, faces, &inner)
    }

    /// Cuts faces against each other, and leaves out the pieces inside. `attempt`: see [`ATTEMPTS`].
    fn cut(
        &self,
        tangled: &Shape,
        tangle: &Tangle,
        part: &Body,
        (near, strictly): (f64, bool),
    ) -> Answer<Shape> {
        // The cut widens edges and corners: the next attempt begins with a fresh one.
        let tangled = private_copy(tangled)?;
        let faces: Vec<Shape> = Explorer::find(&tangled, ShapeEnum::Face).collect();
        let mut crossing: Vec<usize> = (tangle.pairs.iter()).flat_map(|(a, b)| [*a, *b]).collect();
        crossing.sort_unstable();
        crossing.dedup();
        let mut arguments = Vec::new();
        for group in groups(&faces, &crossing, &tangle.pairs) {
            let all: Shape = B.make_compound().into();
            for f in group {
                B.add(&all, &faces[f])?;
            }
            arguments.push(all);
        }
        let mut cut = if strictly { Cut::new() } else { Cut::as_occt() };
        cut.set_arguments(arguments);
        cut.set_run_parallel(true);
        cut.set_fuzzy_value(near);
        cut.perform();
        if cut.has_errors() {
            let why = cut.report().errors().iter().find_map(|e| e.why.as_deref());
            fail!(
                "{NOT_CUT}: {}",
                why.unwrap_or("the kernel does not say why")
            );
        }
        // A face that is not cut is all of it there, but for what folds over inside it, or nothing of it is.
        let whole = each(faces.len(), |i| match tangle.places.get(i) {
            Some(Some((p, _))) if crossing.binary_search(&i).is_err() => self.is_outside(part, p),
            _ => Ok(false),
        });
        let mut kept = Vec::new();
        for (whole, f) in whole.into_iter().zip(&faces) {
            kept.extend(whole?.then(|| f.clone()));
        }
        let (mut seen, mut pieces) = (IndexedMapOfShape::new(), Vec::new());
        for i in &crossing {
            let f = &faces[*i];
            let made = cut.modified(f);
            let whole = made.is_empty() && !cut.is_deleted(f);
            for piece in made.iter().chain(whole.then_some(f)) {
                if !seen.contains(piece) {
                    seen.add(piece);
                    pieces.push((Face::from_shape_unchecked(piece.clone()), tangle.places[*i]));
                }
            }
        }
        let own = each(pieces.len(), |i| {
            self.own_piece(&pieces[i].0, pieces[i].1, part)
        });
        let mut unknown = Vec::new();
        for (own, (piece, _)) in own.into_iter().zip(pieces) {
            match own? {
                Own::Is(piece) => kept.push(piece),
                Own::IsNot => {}
                Own::Unknown => unknown.push(piece.into()),
            }
        }
        with_splinters(&mut kept, unknown);
        closed(kept)
    }

    pub fn is_outside(&self, part: &Body, p: &Pnt) -> Answer<bool> {
        Ok(foot(part, p)?.0 >= self.by - self.stray - INSIDE)
    }

    /// The piece, seen from outside, if it is at the distance from the part. `farthest` is the place of its face that lies
    /// farthest from it, with its parameters: a piece that folds over in itself is inside at some places.
    fn own_piece(&self, piece: &Face, farthest: Option<(Pnt, Pnt2d)>, part: &Body) -> Answer<Own> {
        let Some(any) = within(piece)? else {
            // A face without width stays for now: [`closed`] takes it out, see [`without_lenses`].
            return Ok(if lens(piece)?.is_some() {
                Own::Is(piece.clone().into())
            } else {
                Own::Unknown
            });
        };
        let mut place = self.is_outside(part, &any.0)?.then_some(any);
        if let (None, Some((p, q))) = (&place, farthest) {
            let is_it =
                self.is_outside(part, &p)? && Context::new().is_point_in_face_2d(piece, &q)?;
            if let (true, Some(surface)) = (is_it, tool::surface_transformed(piece)?) {
                let n = AlgoTools3D::get_normal_to_surface(&surface, q.x(), q.y());
                place = n.map(|n| (p, n));
            }
        }
        let Some((p, n)) = place else {
            return Ok(Own::IsNot);
        };
        let (_, from) = foot(part, &p)?;
        let is_out = Vec3::from_points(&from, &p).dot(&Vec3::from_dir(&n)) > 0.0;
        let way = if is_out {
            Orientation::Forward
        } else {
            Orientation::Reversed
        };
        Ok(Own::Is(piece.oriented(way).into()))
    }
}

/// How far (mm) a place is from the part, and the part's place nearest to it.
pub(super) fn foot(part: &Body, p: &Pnt) -> Answer<(f64, Pnt)> {
    let place = Body::new(&MakeVertex::new(p).into())?;
    match nearest(part, &place, &Trsf::default())? {
        Some(nearest) => Ok((nearest.distance, nearest.points[0])),
        None => fail!("the part has no faces"),
    }
}

/// Adds the splinters that the other pieces leave a place for: all their edges have a face on one side only.
fn with_splinters(kept: &mut Vec<Shape>, splinters: Vec<Shape>) {
    if splinters.is_empty() {
        return;
    }
    let (mut edges, mut uses) = (IndexedMapOfShape::new(), Vec::new());
    for e in kept.iter().flat_map(edges_of) {
        occt_parallel::tick();
        let k = edges.add(&e) - 1;
        uses.resize(edges.extent(), 0);
        uses[k] += 1;
    }
    for splinter in splinters {
        let mut of_it = edges_of(&splinter).filter(|e| !tool::degenerated(e));
        if of_it.all(|e| {
            edges
                .find_index(&e)
                .checked_sub(1)
                .is_some_and(|k| uses[k] == 1)
        }) {
            kept.push(splinter);
        }
    }
}

/// The cut solid, if no edge or corner is farther than `loose` (mm) from its faces, and it is valid.
fn checked(done: Shape, loose: f64) -> Answer<Shape> {
    let far = loosest(&done);
    if far > loose {
        fail!("{NOT_CUT}: a corner of it would be {far:.4} mm from its faces");
    }
    if !is_valid(&done)? {
        fail!("{NOT_CUT}: the pieces are no valid solid");
    }
    Ok(done)
}

/// A place well inside a face, and the direction of its surface there. For a splinter the kernel may not find one: then the
/// middle of its largest triangle.
fn within(face: &Face) -> Answer<Option<(Pnt, Dir)>> {
    let Some(surface) = tool::surface_transformed(face)? else {
        return Ok(None);
    };
    let found = AlgoTools3D::point_in_face(face, &mut Context::new())
        .ok()
        .flatten();
    let found = match found {
        Some(found) => Some(found),
        None => largest_middle(face, &surface)?,
    };
    Ok(found.and_then(|(p, q)| {
        Some((
            p,
            AlgoTools3D::get_normal_to_surface(&surface, q.x(), q.y())?,
        ))
    }))
}

fn largest_middle(face: &Face, surface: &HSurface) -> Answer<Option<(Pnt, Pnt2d)>> {
    let own = face.empty_copied();
    for wire in Explorer::find(face, ShapeEnum::Wire) {
        B.add(&own, &wire)?;
    }
    let own = private_copy(&own)?;
    let finely = Parameters {
        deflection: 0.01,
        angle: 0.1,
        ..Parameters::default()
    };
    IncrementalMesh::perform(&own, finely)?;
    let (Some(mesh), _) = tool::triangulation(&Face::from_shape_unchecked(own)) else {
        return Ok(None);
    };
    let mesh = mesh.read();
    let (mut most, mut out) = (0.0, None);
    for i in 1..=mesh.nb_triangles() {
        occt_parallel::tick();
        let Some([a, b, c]) = mesh.triangle(i) else {
            continue;
        };
        let (Some(p), Some(q), Some(r)) = (mesh.node(a), mesh.node(b), mesh.node(c)) else {
            continue;
        };
        let area = Vec3::from_points(&p, &q)
            .crossed(&Vec3::from_points(&p, &r))
            .magnitude();
        let (Some(a), Some(b), Some(c)) = (mesh.uv_node(a), mesh.uv_node(b), mesh.uv_node(c))
        else {
            continue;
        };
        if area > most {
            most = area;
            out = Some(Pnt2d::new(
                (a.x() + b.x() + c.x()) / 3.0,
                (a.y() + b.y() + c.y()) / 3.0,
            ));
        }
    }
    Ok(match out {
        Some(q) => Some((surface.d0(q.x(), q.y())?, q)),
        None => None,
    })
}

fn edges_of(s: &Shape) -> impl Iterator<Item = Edge> {
    Explorer::find(s, ShapeEnum::Edge).map(Edge::from_shape_unchecked)
}

/// The two edges of a face that is all length and no width, which cutting can leave behind.
fn lens(face: &Shape) -> Answer<Option<[Edge; 2]>> {
    let Ok(edges) = <[Edge; 2]>::try_from(edges_of(face).collect::<Vec<_>>()) else {
        return Ok(None);
    };
    if edges[0].is_same(&edges[1]) || edges.iter().any(tool::degenerated) {
        return Ok(None);
    }
    let points = |e: &Edge, steps: u32| -> Answer<Vec<Pnt>> {
        let (Some(c), from, to) = tool::curve_transformed(e)? else {
            return Ok(Vec::new());
        };
        let at = |i| Ok(c.d0(from + (to - from) * f64::from(i) / f64::from(steps))?);
        (0..=steps).map(at).collect()
    };
    let (few, many) = (points(&edges[0], 16)?, points(&edges[1], 256)?);
    let (Some(first), Some(last)) = (many.first(), many.last()) else {
        return Ok(None);
    };
    let step = first.distance(last) / 256.0;
    let is_beside = |p: &Pnt| many.iter().any(|q| p.distance(q) <= WIDTH + step);
    let is_lens = few.len() > 2 && few[1..few.len() - 1].iter().all(is_beside);
    Ok(is_lens.then_some(edges))
}

/// The faces without those that have no width: their neighbours on either side meet in one of the two edges.
fn without_lenses(mut faces: Vec<Shape>) -> Answer<Vec<Shape>> {
    let mut i = 0;
    while i < faces.len() {
        occt_parallel::tick();
        i += 1;
        let Some([stays, goes]) = lens(&faces[i - 1])? else {
            continue;
        };
        let (a, b) = (
            top_exp::vertices(&stays, false),
            top_exp::vertices(&goes, false),
        );
        let with = a.0.is_same(&b.0) && a.1.is_same(&b.1);
        if !with && !(a.0.is_same(&b.1) && a.1.is_same(&b.0)) {
            continue;
        }
        i -= 1;
        faces.remove(i);
        for f in &mut faces {
            if edges_of(f).any(|e| e.is_same(&goes)) {
                *f = with_other_edge(f, &goes, &stays, with)?;
                B.update_edge_tol(&stays, WIDTH * 1.1)?;
                for v in [&a.0, &a.1] {
                    if tool::tolerance_vertex(v) < WIDTH * 1.1 {
                        B.update_vertex_tol(v, WIDTH * 1.1)?;
                    }
                }
            }
        }
    }
    Ok(faces)
}

/// The face with the edge `new` in the place of `old`, which runs `with` it or against it.
fn with_other_edge(face: &Shape, old: &Edge, new: &Edge, with: bool) -> Answer<Shape> {
    let flat = face.oriented(Orientation::Forward);
    let out = Face::from_shape_unchecked(flat.empty_copied());
    for wire in Explorer::find(&flat, ShapeEnum::Wire) {
        let was = wire.oriented(Orientation::Forward);
        let own = was.empty_copied();
        let (mut edges, mut same) = (0, 0);
        for mut edge in Children::of(&was) {
            if edge.is_same(old) {
                let way = edge.orientation();
                edge = new.oriented(if with { way } else { way.reverse() }).into();
            }
            edges += 1;
            same += usize::from(edge.is_same(new));
            B.add(&own, &edge)?;
        }
        if edges == 2 && same == 2 {
            continue; // it was a hole of the same shape
        }
        own.set_closed(true);
        B.add(&out, &own.oriented(wire.orientation()))?;
    }
    ShapeFixEdge::new().fix_add_pcurve_face(
        &new.oriented(Orientation::Forward),
        &out,
        false,
        WIDTH,
    )?;
    Ok(out.oriented(face.orientation()).into())
}

/// The rounding of an edge that bends more tightly than the distance narrows to a single point in the middle of its surface.
/// Where a piece of it ends there, its outline has a gap in the parameters: an edge without length closes it.
fn with_closed_outline(face: &Shape) -> Answer<Shape> {
    let flat = Face::from_shape_unchecked(face.oriented(Orientation::Forward));
    let Some(surface) = tool::surface_transformed(&flat)? else {
        return Ok(face.clone());
    };
    let out = flat.empty_copied();
    let mut closed_any = false;
    for wire in Explorer::find(&flat, ShapeEnum::Wire) {
        let was = wire.oriented(Orientation::Forward);
        let own = was.empty_copied();
        let (mut begins, mut ends) = (Vec::new(), Vec::new());
        for edge in Children::of(&was) {
            B.add(&own, &edge)?;
            let edge = Edge::from_shape_unchecked(edge);
            let (Some(line), from, to, _) = tool::curve_on_surface(&edge, &flat) else {
                continue;
            };
            let (a, b) = top_exp::vertices(&edge, false);
            let (first, last) = ((a, line.d0(from)?), (b, line.d0(to)?));
            let is_back = edge.orientation() == Orientation::Reversed;
            let (begin, end) = if is_back {
                (last, first)
            } else {
                (first, last)
            };
            begins.push(begin);
            ends.push(end);
        }
        for (v, q) in &ends {
            let at_v = |list: &[(Vertex, Pnt2d)]| list.iter().filter(|(o, _)| o.is_same(v)).count();
            let Some((_, next)) = begins.iter().find(|(o, _)| o.is_same(v)) else {
                continue;
            };
            let gap = Vec2d::from_points(q, next);
            if gap.magnitude() < GAP || at_v(&begins) != 1 || at_v(&ends) != 1 {
                continue;
            }
            // Whether the surface stands still from the one to the other. The corner may be wide, and says nothing.
            let here = surface.d0(q.x(), q.y())?;
            let mut far: f64 = 0.0;
            for part in [0.25, 0.5, 0.75, 1.0] {
                let q = q.translated(&(gap * part));
                far = far.max(surface.d0(q.x(), q.y())?.distance(&here));
            }
            if far > INSIDE {
                continue;
            }
            let point = B.make_edge_empty();
            let line = Curve2d::Line(Line2d::from_pnt_dir(*q, Dir2d::from_vec(&gap)?));
            B.update_edge_pcurve_face(&point, Some(Arc::new(line)), &flat, INSIDE)?;
            B.add(&point, &v.oriented(Orientation::Forward))?;
            B.add(&point, &v.oriented(Orientation::Reversed))?;
            B.range(&point, 0.0, gap.magnitude(), false)?;
            B.degenerated(&point, true)?;
            B.add(&own, &point)?;
            closed_any = true;
        }
        own.set_closed(true);
        B.add(&out, &own.oriented(wire.orientation()))?;
    }
    Ok(if closed_any {
        out.oriented(face.orientation()).into()
    } else {
        face.clone()
    })
}

/// The faces without edges that are no longer than their corners are wide. Where three faces cross in one place the kernel
/// can find it twice, a hair apart, and the edge between lies in all three.
fn without_specks(faces: Vec<Shape>) -> Answer<Vec<Shape>> {
    let mut known = IndexedMapOfShape::new();
    for e in faces.iter().flat_map(edges_of) {
        occt_parallel::tick();
        known.add(&e);
    }
    let mut change = ReShape::new();
    // Per corner that goes: the one that takes its place.
    let mut into: Vec<(Vertex, Vertex)> = Vec::new();
    for e in known.iter() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(e.clone());
        let (a, b) = top_exp::vertices(&e, false);
        if tool::degenerated(&e) || a.is_null() || b.is_null() || a.is_same(&b) {
            continue;
        }
        let (Some(c), from, to) = tool::curve_transformed(&e)? else {
            continue;
        };
        let middle = c.d0((from + to) / 2.0)?;
        let (p, q) = (tool::pnt(&a), tool::pnt(&b));
        let wide = tool::tolerance_vertex(&a) + tool::tolerance_vertex(&b);
        if p.distance(&middle) + middle.distance(&q) > SPECK * wide {
            continue;
        }
        let last = |v: &Vertex| {
            let mut v = v.clone();
            while let Some((_, to)) = into.iter().find(|(from, _)| from.is_same(&v)) {
                v = to.clone();
            }
            v
        };
        let (a, b) = (last(&a), last(&b));
        change.remove(&e);
        if !a.is_same(&b) {
            let far = tool::pnt(&a).distance(&tool::pnt(&b)) + tool::tolerance_vertex(&b);
            B.update_vertex_tol(&a, far.max(tool::tolerance_vertex(&a)))?;
            into.push((b, a));
        }
    }
    if into.is_empty() && change.recorded().next().is_none() {
        return Ok(faces);
    }
    for (from, to) in &into {
        let mut to = to.clone();
        while let Some((_, next)) = into.iter().find(|(from, _)| from.is_same(&to)) {
            to = next.clone();
        }
        change.replace(
            &from.oriented(Orientation::Forward),
            &to.oriented(Orientation::Forward),
        );
    }
    let mut out = Vec::new();
    for f in &faces {
        let f = change.apply(f, ShapeEnum::Shape)?;
        out.extend((!f.is_null()).then_some(f));
    }
    Ok(out)
}

/// A search along a curve or on a face ends after so many steps.
const STEPS: usize = 20;

/// An edge between pieces of faces.
struct Stretch {
    edge: Edge,
    curve: HCurve,
    range: [f64; 2],
    ends: [Vertex; 2],
    /// The faces that have it.
    faces: Vec<usize>,
}

impl Stretch {
    fn new(edge: &Edge) -> Answer<Option<Stretch>> {
        let edge = edge.oriented(Orientation::Forward);
        let (a, b) = top_exp::vertices(&edge, false);
        if tool::degenerated(&edge) || a.is_null() || b.is_null() {
            return Ok(None);
        }
        let (Some(curve), from, to) = tool::curve_transformed(&edge)? else {
            return Ok(None);
        };
        Ok(Some(Stretch {
            edge,
            curve,
            range: [from, to],
            ends: [a, b],
            faces: Vec::new(),
        }))
    }

    fn end_at(&self, v: &Vertex) -> usize {
        usize::from(!self.ends[0].is_same(v))
    }

    /// Its length (mm), as good as.
    fn long(&self) -> Answer<f64> {
        let places = (even(self.range[0], self.range[1], 8).into_iter())
            .map(|t| Ok(self.curve.d0(t)?))
            .collect::<Answer<Vec<_>>>()?;
        Ok(places.windows(2).map(|p| p[0].distance(&p[1])).sum())
    }

    /// Where its curve passes the far corner of `next`, which goes on from its corner `v`; none where that is not on it.
    fn reaches(&self, next: &Stretch, v: &Vertex) -> Answer<Option<f64>> {
        let end = self.end_at(v);
        let (first, out) = (self.range[end], [-1.0, 1.0][end]);
        let goal = tool::pnt(&next.ends[1 - next.end_at(v)]);
        let mut t = first + out * next.long()? / self.curve.d1(first)?.d1.magnitude().max(1e-300);
        let goes_on = |t: f64| match *self.curve {
            Curve::Line(_) | Curve::Hyperbola(_) | Curve::Parabola(_) => true,
            Curve::Circle(_) | Curve::Ellipse(_) => (t - self.range[1 - end]).abs() <= TAU,
            _ => t >= self.curve.first_parameter() && t <= self.curve.last_parameter(),
        };
        for _ in 0..STEPS {
            occt_parallel::tick();
            if !t.is_finite() || !goes_on(t) {
                return Ok(None);
            }
            let at = self.curve.d1(t)?;
            let step = Vec3::from_points(&at.p, &goal).dot(&at.d1) / at.d1.square_magnitude();
            t += step;
            if step.abs() <= 1e-15 * t.abs() {
                break;
            }
        }
        Ok((t.is_finite() && goes_on(t) && (t - first) * out > 0.0).then_some(t))
    }

    /// This edge as far as `next` goes, which goes on from its corner `v` between the same faces. None where the two are not
    /// one line: then its curve would be farther from the far corner, or from the faces, than the two are.
    fn with(&self, next: &Stretch, v: &Vertex, faces: &[Shape]) -> Answer<Option<Edge>> {
        const COUNTS: [usize; 2] = [64, 256];
        let Some(t) = self.reaches(next, v)? else {
            return Ok(None);
        };
        let (end, other) = (self.end_at(v), next.end_at(v));
        let far = &next.ends[1 - other];
        let loose = tool::tolerance_edge(&self.edge).max(tool::tolerance_edge(&next.edge));
        let off = self.curve.d0(t)?.distance(&tool::pnt(far));
        if off > loose + tool::tolerance_vertex(far) {
            return Ok(None);
        }
        let mut range = self.range;
        range[end] = t;
        let mut ends = self.ends.clone();
        ends[end] = far.clone();
        let edge = B.make_edge(Some(self.curve.clone()), loose);
        B.add(&edge, &ends[0].oriented(Orientation::Forward))?;
        B.add(&edge, &ends[1].oriented(Orientation::Reversed))?;
        B.range(&edge, range[0], range[1], false)?;
        for f in &self.faces {
            let face = Face::from_shape_unchecked(faces[*f].oriented(Orientation::Forward));
            let lines = [self, next].map(|e| tool::curve_on_surface(&e.edge, &face).0);
            let ([Some(own), Some(more)], Some(on)) = (lines, tool::surface_transformed(&face)?)
            else {
                return Ok(None);
            };
            // Beyond its own end the place is the one nearest to its curve, from that of `next` on, as far on its way. Their
            // ends are a hair apart in the corner: a line through the places of both would have a jump there.
            let place = |s: f64| -> Answer<Pnt2d> {
                let part = (s - self.range[end]) / (t - self.range[end]);
                if part <= 0.0 {
                    return Ok(own.d0(s)?);
                }
                let there = next.range[1 - other] - next.range[other];
                let (mut q, p) = (
                    more.d0(next.range[other] + there * part)?,
                    self.curve.d0(s)?,
                );
                for _ in 0..STEPS {
                    occt_parallel::tick();
                    let Some(([du, dv], long)) = step_towards(&on.d1(q.x(), q.y())?, &p) else {
                        break;
                    };
                    q = Pnt2d::new(q.x() + du, q.y() + dv);
                    if long < 1e-12 {
                        break;
                    }
                }
                Ok(q)
            };
            let mut found = None;
            for count in COUNTS {
                let p = even(range[0], range[1], count);
                let places = p.iter().map(|s| place(*s)).collect::<Answer<Vec<_>>>()?;
                let line = spline_2d(&p, &places)?;
                let mut most: f64 = 0.0;
                for s in even(range[0], range[1], 3 * count + 1) {
                    let q = line.d0(s)?;
                    most = most.max(on.d0(q.x(), q.y())?.distance(&self.curve.d0(s)?));
                }
                if most <= loose {
                    found = Some(line);
                    break;
                }
            }
            let Some(line) = found else {
                return Ok(None);
            };
            B.update_edge_pcurve_face(&edge, Some(line), &face, loose)?;
        }
        if off > tool::tolerance_vertex(far) {
            B.update_vertex_tol(far, off * 1.01)?;
        }
        Ok(Some(edge))
    }
}

/// Dissolves corners in which only two edges end, both between the same two faces. Where a third face touches the line in
/// which two others cross, as the roundings round an inner corner do, the kernel can cut that line there, and whether it
/// does hangs on the last digits: the same part turned would get other edges. How short the piece is says nothing: it can be
/// as long as the faces stay together.
fn without_idle_corners(mut faces: Vec<Shape>) -> Answer<Vec<Shape>> {
    // Each round leaves fewer edges.
    loop {
        let (mut edges, mut stretches) = (IndexedMapOfShape::new(), Vec::new());
        for (i, f) in faces.iter().enumerate() {
            for e in edges_of(f) {
                occt_parallel::tick();
                let k = edges.add(&e) - 1;
                if k == stretches.len() {
                    stretches.push(Stretch::new(&e)?);
                }
                if let Some(stretch) = &mut stretches[k] {
                    stretch.faces.push(i);
                }
            }
        }
        // Per corner: the edges that end there. One without a length says that something does.
        let (mut corners, mut around) = (IndexedMapOfShape::new(), Vec::new());
        for (k, e) in edges.iter().enumerate() {
            for v in Explorer::find(e, ShapeEnum::Vertex) {
                occt_parallel::tick();
                let c = corners.add(&v) - 1;
                if c == around.len() {
                    around.push(Vec::new());
                }
                around[c].push(k);
            }
        }
        let mut change = ReShape::new();
        let mut is_done = vec![false; stretches.len()];
        for (v, around) in corners.iter().zip(&around) {
            let [a, b] = around[..] else {
                continue;
            };
            let (Some(one), Some(other)) = (&stretches[a], &stretches[b]) else {
                continue;
            };
            let has_two = one.faces.len() == 2 && one.faces[0] != one.faces[1];
            if a == b || is_done[a] || is_done[b] || !has_two || one.faces != other.faces {
                continue;
            }
            // The longer one says more exactly how it goes on.
            let both = if one.long()? >= other.long()? {
                [one, other]
            } else {
                [other, one]
            };
            let v = Vertex::from_shape_unchecked(v.clone());
            for [stays, goes] in [both, [both[1], both[0]]] {
                if let Some(edge) = stays.with(goes, &v, &faces)? {
                    change.replace(&stays.edge, &edge);
                    change.remove(&goes.edge);
                    (is_done[a], is_done[b]) = (true, true);
                    break;
                }
            }
        }
        if !is_done.contains(&true) {
            return Ok(faces);
        }
        for f in &mut faces {
            *f = change.apply(f, ShapeEnum::Shape)?;
        }
    }
}

/// The solid of these faces. Every edge must lie between two of them.
fn closed(pieces: Vec<Shape>) -> Answer<Shape> {
    let all: Shape = B.make_compound().into();
    let (mut edges, mut sides) = (IndexedMapOfShape::new(), Vec::new());
    for f in without_idle_corners(without_lenses(without_specks(pieces)?)?)? {
        let f = with_closed_outline(&f)?;
        B.add(&all, &f)?;
        for e in edges_of(&f).filter(|e| !tool::degenerated(e)) {
            occt_parallel::tick();
            let k = edges.add(&e) - 1;
            if k == sides.len() {
                sides.push(0);
            }
            sides[k] += 1;
        }
    }
    if sides.is_empty() {
        fail!("{NOT_CLOSED}");
    }
    if let Some(open) = sides.iter().position(|n| *n != 2) {
        let edge = Edge::from_shape_unchecked(edges.find_key(open + 1).clone());
        let (Some(c), from, to) = tool::curve_transformed(&edge)? else {
            fail!("{NOT_CLOSED}");
        };
        fail!("{NOT_CLOSED}{}", near(&c.d0((from + to) / 2.0)?));
    }
    let solid = B.make_solid();
    for block in make_connexity_blocks_compounds(&all, ShapeEnum::Edge, ShapeEnum::Face) {
        let shell = B.make_shell();
        for f in Explorer::find(&block, ShapeEnum::Face) {
            B.add(&shell, &f)?;
        }
        shell.set_closed(true);
        B.add(&solid, &shell)?;
    }
    let solid: Shape = solid.into();
    narrow_corners(&solid)?;
    Ok(solid)
}

/// The cut makes a corner so wide that it holds all it was made of. It has to be no wider than its edges end apart from it,
/// and what is loose elsewhere is measured by that.
fn narrow_corners(solid: &Shape) -> Answer<()> {
    let (mut corners, mut need) = (IndexedMapOfShape::new(), Vec::new());
    for face in Explorer::find(solid, ShapeEnum::Face) {
        let face = Face::from_shape_unchecked(face);
        let Some(surface) = tool::surface_transformed(&face)? else {
            continue;
        };
        for e in edges_of(&face) {
            occt_parallel::tick();
            let line = tool::curve_on_surface(&e, &face).0;
            let (c, from, to) = tool::curve_transformed(&e)?;
            let (a, b) = top_exp::vertices(&e, false);
            for (v, t) in [(a, from), (b, to)] {
                if v.is_null() {
                    continue;
                }
                let k = corners.add(&v) - 1;
                if k == need.len() {
                    need.push(tool::tolerance_edge(&e));
                }
                need[k] = need[k].max(tool::tolerance_edge(&e));
                if tool::degenerated(&e) {
                    // It says nothing of the corner that the others there do not.
                    continue;
                }
                let p = tool::pnt(&v);
                if let Some(c) = &c {
                    need[k] = need[k].max(c.d0(t)?.distance(&p) * 1.01);
                }
                if let Some(line) = &line {
                    let q = line.d0(t)?;
                    need[k] = need[k].max(surface.d0(q.x(), q.y())?.distance(&p) * 1.01);
                }
            }
        }
    }
    for (v, need) in corners.iter().zip(need) {
        let v = Vertex::from_shape_unchecked(v.clone());
        if need < tool::tolerance_vertex(&v) {
            B.set_vertex_tolerance(&v, need);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::pin::Pin;

    use super::super::grow::{grown, Way};
    use super::*;
    use crate::context::{empty_ctx, OcctCtx};
    use crate::volumes::signed_volume;

    /// The volume of the part grown by 0.3 mm, which has to be a valid solid.
    fn volume_of(part: &Shape, way: Way) -> f64 {
        let source = grown(part, 0.3, way).unwrap().expect("this way comes out");
        assert!(is_valid(&source.shape).unwrap());
        signed_volume(&source.shape).unwrap()
    }

    /// At an inner corner of an angle or a pocket the roundings of two edges meet in a line that begins level with the face
    /// they both come from. Whether the kernel cuts that line in two there may not hang on where the part lies.
    #[test]
    fn a_grown_part_has_the_same_edges_wherever_it_lies() {
        for (block, hole, at) in [
            ([6.0, 5.0, 2.0], [4.0, 3.0, 8.0], [3.0, 3.0, -3.0]),
            ([8.0, 8.0, 4.0], [3.0, 4.0, 8.0], [2.0, 2.0, 2.0]),
        ] {
            let mut edges = Vec::new();
            for shift in [[0.0; 3], [1000.0; 3], [1390.0, 1408.0, 1002.0]] {
                for turn in [0.0, 0.37, 1.1] {
                    let mut ctx = empty_ctx();
                    let mut ctx = ctx.pin_mut();
                    let block = ctx.box3(block[0], block[1], block[2]).unwrap();
                    let hole = ctx.box3(hole[0], hole[1], hole[2]).unwrap();
                    let hole = ctx.translate(hole, at[0], at[1], at[2]).unwrap();
                    let part = ctx.cut(block, hole).unwrap();
                    let part = ctx.rotate(part, 0.3, -0.8, 0.52, turn).unwrap();
                    let part = (ctx.translate(part, shift[0], shift[1], shift[2])).unwrap();
                    let source = grown(ctx.shape(part).unwrap(), 0.3, Way::Exact);
                    let source = source.unwrap().expect("this way comes out");
                    assert!(is_valid(&source.shape).unwrap());
                    let mut all = IndexedMapOfShape::new();
                    top_exp::map_shapes(&source.shape, ShapeEnum::Edge, &mut all);
                    edges.push(all.extent());
                }
            }
            assert_eq!(edges, [edges[0]; 9]);
        }
    }

    #[test]
    fn a_grown_box_is_rounded() {
        let mut ctx = empty_ctx();
        let mut ctx = ctx.pin_mut();
        let part = ctx.box3(4.0, 3.0, 2.0).unwrap();
        let (d, pi) = (0.3f64, std::f64::consts::PI);
        // Six slabs, twelve quarters of a cylinder and eight eighths of a ball.
        let right = 24.0 + 52.0 * d + 9.0 * pi * d.powi(2) + 4.0 / 3.0 * pi * d.powi(3);
        for way in [Way::Exact, Way::Splines] {
            let volume = volume_of(ctx.shape(part).unwrap(), way);
            assert!(
                (volume - right).abs() < 1e-5,
                "{way:?}: {volume}, not {right}"
            );
        }
    }

    /// The area across a part that is the same all along one way, once it is grown: by how much 2 mm more of it are larger.
    fn area_across(part: impl Fn(Pin<&mut OcctCtx>, f64) -> usize, way: Way) -> f64 {
        let volume = [5.0, 7.0].map(|long| {
            let mut ctx = empty_ctx();
            let part = part(ctx.pin_mut(), long);
            volume_of(ctx.shape(part).unwrap(), way)
        });
        (volume[1] - volume[0]) / 2.0
    }

    #[test]
    fn a_groove_narrower_than_twice_the_distance_closes() {
        let (d, wide, pi) = (0.3f64, 0.4f64, std::f64::consts::PI);
        // Between the roundings of its two edges a groove stays that is as deep as they are lower in the middle.
        let steps = 20_000;
        let groove = (0..steps).fold(0.0, |sum, k| {
            let s = (f64::from(k) + 0.5) / f64::from(steps) * wide / 2.0;
            sum + (d - (d * d - s * s).sqrt()) * wide / f64::from(steps)
        });
        let right = 18.0 + 18.0 * d + pi * d * d - groove;
        let grooved = |mut ctx: Pin<&mut OcctCtx>, long: f64| {
            let block = ctx.box3(6.0, long, 3.0).unwrap();
            let slot = ctx.box3(wide, long + 4.0, 10.0).unwrap();
            let slot = ctx.translate(slot, 3.0 - wide / 2.0, -2.0, 1.5).unwrap();
            ctx.cut(block, slot).unwrap()
        };
        for way in [Way::Exact, Way::Splines] {
            let area = area_across(grooved, way);
            assert!((area - right).abs() < 1e-5, "{way:?}: {area}, not {right}");
        }
    }

    /// It has no inner edge and no tight crease, but its ends run through each other.
    #[test]
    fn an_open_ring_whose_ends_come_together_is_cut() {
        let (d, gap, pi) = (0.3f64, 0.4f64, std::f64::consts::PI);
        let ring = |mut ctx: Pin<&mut OcctCtx>, long: f64| {
            let outside = ctx.cylinder(12.0, long).unwrap();
            let inside = ctx.cylinder(8.0, long + 4.0).unwrap();
            let inside = ctx.translate(inside, 0.0, 0.0, -2.0).unwrap();
            let slot = ctx.box3(10.0, gap, long + 4.0).unwrap();
            let slot = ctx.translate(slot, 0.0, -gap / 2.0, -2.0).unwrap();
            let part = ctx.cut(outside, inside).unwrap();
            ctx.cut(part, slot).unwrap()
        };
        // A whole ring but for a groove outside and one inside, as deep as the roundings are lower in the middle.
        let groove = (gap / 2.0).powi(3) / (3.0 * d);
        let right = pi * ((6.0 + d).powi(2) - (4.0 - d).powi(2)) - 2.0 * groove;
        for way in [Way::Exact, Way::Splines] {
            let area = area_across(ring, way);
            assert!((area - right).abs() < 3e-3, "{way:?}: {area}, not {right}");
        }
    }

    /// An angle whose inner edge is rounded by no more than the distance: its two sides cross as if it were sharp.
    #[test]
    fn a_tight_round_inner_edge_is_cut() {
        let (d, pi) = (0.3f64, std::f64::consts::PI);
        let bar = 12.0 + 16.0 * d + pi * d * d;
        let right = 2.0 * bar - ((2.0 + 2.0 * d).powi(2) - (3.0 - 0.75 * pi) * d * d);
        for r in [0.2, 0.3] {
            let angle = |mut ctx: Pin<&mut OcctCtx>, long: f64| {
                let foot = ctx.box3(6.0, long, 2.0).unwrap();
                let wall = ctx.box3(2.0, long, 6.0).unwrap();
                let more = ctx.box3(r, long, r).unwrap();
                let more = ctx.translate(more, 2.0, 0.0, 2.0).unwrap();
                let rod = ctx.cylinder(2.0 * r, long + 4.0).unwrap();
                let rod = ctx.rotate(rod, 1.0, 0.0, 0.0, pi / 2.0).unwrap();
                let rod = ctx.translate(rod, 2.0 + r, long + 2.0, 2.0 + r).unwrap();
                let part = ctx.fuse(foot, wall).unwrap();
                let part = ctx.fuse(part, more).unwrap();
                ctx.cut(part, rod).unwrap()
            };
            let area = area_across(angle, Way::Exact);
            assert!((area - right).abs() < 1e-5, "{r}: {area}, not {right}");
        }
    }

    #[test]
    fn a_hole_as_wide_as_the_distance_closes_up() {
        let volumes = [0.2999, 0.3, 0.3001].map(|radius| {
            let mut ctx = empty_ctx();
            let mut ctx = ctx.pin_mut();
            let block = ctx.box3(4.0, 4.0, 2.0).unwrap();
            let hole = ctx.cylinder(2.0 * radius, 6.0).unwrap();
            let hole = ctx.translate(hole, 2.0, 2.0, -2.0).unwrap();
            let part = ctx.cut(block, hole).unwrap();
            volume_of(ctx.shape(part).unwrap(), Way::Exact)
        });
        assert!((volumes[1] - volumes[0]).abs() < 1e-3, "{volumes:?}");
        assert!((volumes[1] - volumes[2]).abs() < 1e-3, "{volumes:?}");
    }

    /// A post of 2 x 2 x 5 on a foot of 6 x 6 x 2: inner edges all round it.
    #[test]
    fn a_grown_step_is_cut_along_its_inner_edges() {
        let mut ctx = empty_ctx();
        let mut ctx = ctx.pin_mut();
        let foot = ctx.box3(6.0, 6.0, 2.0).unwrap();
        let post = ctx.box3(2.0, 2.0, 5.0).unwrap();
        let post = ctx.translate(post, 2.0, 2.0, 0.0).unwrap();
        let part = ctx.fuse(foot, post).unwrap();
        let (d, pi) = (0.3f64, std::f64::consts::PI);
        let ball = 4.0 / 3.0 * pi * d.powi(3);
        let foot = 72.0 + 120.0 * d + 14.0 * pi * d.powi(2) + ball;
        // What stands out of the grown foot: upright walls with round corners, and the rounded top.
        let walls = (3.0 - d) * (4.0 + 8.0 * d + pi * d.powi(2));
        let top = 4.0 * d + 8.0 * pi * d.powi(2) / 4.0 + ball / 2.0;
        let right = foot + walls + top;
        for way in [Way::Exact, Way::Splines] {
            let volume = volume_of(ctx.shape(part).unwrap(), way);
            assert!(
                (volume - right).abs() < 1e-4,
                "{way:?}: {volume}, not {right}"
            );
        }
    }
}
