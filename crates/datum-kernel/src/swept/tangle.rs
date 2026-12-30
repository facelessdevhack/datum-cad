//! Which faces of a grown part have to be cut against each other: only where two come together at the distance from the
//! part, and that is where the part's own faces are nearer to each other than twice that, or bend more tightly. Most of what
//! runs through each other does so inside the grown part, where nothing is left of it.
//!
//! Triangles of the grown faces say where they come together, and triangles of the part how far that is from it. Both are
//! off by a little, so what comes nearly together counts as well. Not so where two faces have an edge or a corner in common:
//! there only what crosses at some way from it says something. At the corners of inner edges the faces on either side cross
//! from the corner on, however flat the angle is: those are always cut.

use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use occt_bnd::BndBox;
use occt_geom::{GeomCurve, GeomSurface};
use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_topo::brep::tool;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum, Vertex};

use super::each;
use super::grower::Grower;
use super::outward::even;
use crate::bounds::wide_box;
use crate::boxes::{Aabb, Boxes};
use crate::context::private_copy;
use crate::error::Answer;
use crate::meshed::{mesh_coarsely, MeshedFace};
use crate::nested::square_distance;

/// Part of the distance that the triangles may be from the faces.
const FINE: f64 = 0.1;
/// In what triangles are off: a crossing nearer to what two faces have in common says nothing.
const BESIDE: f64 = 4.0;
/// A triangle of the part is divided no more often than this for the grown face.
const DEEPEST: usize = 5;
/// So many places of an edge stand for it.
const PLACES: usize = 256;

type Corners = [XYZ; 3];

pub(super) struct Tangle {
    /// To be cut against each other, the smaller number first, in order.
    pub pairs: Vec<(usize, usize)>,
    /// Per face: the place in it that lies farthest from the part, and its parameters. None where it is all well inside the
    /// grown part.
    pub places: Vec<Option<(Pnt, Pnt2d)>>,
}

impl Tangle {
    /// Where these pairs can cross: where the boxes of their two faces meet.
    pub fn rooms(&self, faces: &[Shape]) -> Answer<Vec<BndBox>> {
        let mut out = Vec::new();
        for (a, b) in &self.pairs {
            let (a, b) = (wide_box(&faces[*a])?.get()?, wide_box(&faces[*b])?.get()?);
            let mut both = BndBox::default();
            both.add_pnt(&Pnt::new(a.0.max(b.0), a.1.max(b.1), a.2.max(b.2)));
            both.add_pnt(&Pnt::new(a.3.min(b.3), a.4.min(b.4), a.5.min(b.5)));
            out.push(both);
        }
        Ok(out)
    }
}

/// The corners of a triangle, and the place of the face over its middle with its parameters.
struct Triangle {
    corners: Corners,
    middle: XYZ,
    flat: Pnt2d,
}

struct Mesh {
    triangles: Vec<Triangle>,
    /// Per triangle.
    face: Vec<usize>,
    around: Vec<Aabb>,
    tree: Boxes,
}

impl Mesh {
    /// `made` has one list of triangles per face.
    fn new(made: Vec<Vec<Triangle>>) -> Mesh {
        let (mut triangles, mut face) = (Vec::new(), Vec::new());
        for (i, made) in made.into_iter().enumerate() {
            triangles.extend(made);
            face.resize(triangles.len(), i);
        }
        let around: Vec<Aabb> = triangles.iter().map(|t| Aabb::of(&t.corners)).collect();
        let tree = Boxes::new(&around);
        Mesh {
            triangles,
            face,
            around,
            tree,
        }
    }

    /// mm from `p` to the nearest triangle, if that is less than `reach`.
    fn distance(&self, p: XYZ, reach: f64) -> f64 {
        let here = Aabb::of(&[p]);
        let least = Cell::new(reach);
        self.tree.visit(
            |b| b.meets(&here, least.get()),
            |k| {
                if self.around[k].meets(&here, least.get()) {
                    let far = square_distance(p, &self.triangles[k].corners).sqrt();
                    least.set(least.get().min(far));
                }
            },
        );
        least.get()
    }
}

/// What two faces have in common: places along their edges, one after the other, and single corners.
#[derive(Default)]
struct Common {
    lines: Vec<Vec<XYZ>>,
    corners: Vec<XYZ>,
}

impl Common {
    fn is_near(&self, p: XYZ, reach: f64) -> bool {
        let places = self.lines.iter().map(Vec::len).sum::<usize>() + self.corners.len();
        occt_parallel::ticks(1 + places / 16);
        let lines = self.lines.iter().flat_map(|line| line.windows(2));
        let mut near = lines.map(|l| square_distance(p, &[l[0], l[1], l[1]]));
        near.any(|d| d < reach * reach) || self.corners.iter().any(|q| (p - *q).modulus() < reach)
    }
}

/// Triangles of a face: in its parameters, and in space.
#[derive(Default)]
struct Meshed {
    flat: Vec<[Pnt2d; 3]>,
    space: Vec<Corners>,
}

fn meshed(face: &Shape, off: f64) -> Answer<Meshed> {
    // The triangles stay out of the part.
    let own = private_copy(face)?;
    mesh_coarsely(&own, off)?;
    let mut out = Meshed::default();
    if let Some(face) = MeshedFace::of(&own)? {
        let mesh = face.mesh.read();
        for t in &mesh.triangles {
            occt_parallel::tick();
            out.space.push(t.map(|n| mesh.nodes[n - 1].xyz()));
            if mesh.has_uv_nodes() {
                out.flat.push(t.map(|n| mesh.uv_nodes[n - 1]));
            }
        }
    }
    Ok(out)
}

/// Adds the triangle with these parameters to `out`, in pieces that are no farther than `off` (mm) from the surface.
fn add_pieces(
    [a, b, c]: [Pnt2d; 3],
    at: &dyn Fn(Pnt2d) -> Answer<XYZ>,
    off: f64,
    depth: usize,
    out: &mut Vec<Triangle>,
) -> Answer<()> {
    occt_parallel::tick();
    let middle = |p: Pnt2d, q: Pnt2d| Pnt2d::new((p.x() + q.x()) / 2.0, (p.y() + q.y()) / 2.0);
    let (p, q, r) = (at(a)?, at(b)?, at(c)?);
    let between = [middle(a, b), middle(b, c), middle(c, a)];
    let chords = [(p + q) * 0.5, (q + r) * 0.5, (r + p) * 0.5];
    let mut is_off = false;
    for (flat, chord) in between.iter().zip(chords) {
        is_off |= (at(*flat)? - chord).modulus() > off;
    }
    if !is_off || depth == 0 {
        let sum = |x: f64, y: f64, z: f64| (x + y + z) / 3.0;
        let middle = Pnt2d::new(sum(a.x(), b.x(), c.x()), sum(a.y(), b.y(), c.y()));
        out.push(Triangle {
            corners: [p, q, r],
            middle: at(middle)?,
            flat: middle,
        });
        return Ok(());
    }
    let [ab, bc, ca] = between;
    for t in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
        add_pieces(t, at, off, depth - 1, out)?;
    }
    Ok(())
}

impl Grower {
    /// Triangles of the grown faces, and of those of the part. The first of the grown ones are those of the part in their
    /// order, with the same parameters, so the triangles of the part serve for both: a mesh of a face that folds over itself
    /// would have no end. Then come caps, the roundings in the order of the edges, and pieces of balls.
    fn meshes(&self, grown: &[Shape], off: f64) -> Answer<[Mesh; 2]> {
        let was = each(self.faces.len(), |i| meshed(&self.faces[i].was, off));
        let was = was.into_iter().collect::<Answer<Vec<_>>>()?;
        let rounds: Vec<usize> = (0..self.edges.len())
            .filter(|i| self.moved_edges[*i].round.is_some())
            .collect();
        let caps = self.tips.iter().filter(|t| t.opens).count();
        let first_round = self.faces.len() + caps;
        let now = each(grown.len(), |i| -> Answer<Vec<Triangle>> {
            let mut out = Vec::new();
            if let Some(was) = was.get(i).filter(|was| !was.flat.is_empty()) {
                let at = |q: Pnt2d| Ok(self.moved_faces[i].d0(q.x(), q.y())?.xyz());
                for t in &was.flat {
                    add_pieces(*t, &at, off, DEEPEST, &mut out)?;
                }
                return Ok(out);
            }
            let round = i.checked_sub(first_round).and_then(|k| rounds.get(k));
            if let Some((e, Some(round))) =
                round.map(|k| (&self.edges[*k], &self.moved_edges[*k].round))
            {
                let at = |q: Pnt2d| Ok(round.at(q.x(), q.y())?.xyz());
                let corner = |t: f64, s: f64| Pnt2d::new(t, s);
                let parts = even(e.from, e.to, 4);
                for t in parts.windows(2) {
                    let [a, b, c, d] = [
                        corner(t[0], 0.0),
                        corner(t[1], 0.0),
                        corner(t[1], 1.0),
                        corner(t[0], 1.0),
                    ];
                    add_pieces([a, b, c], &at, off, DEEPEST, &mut out)?;
                    add_pieces([a, c, d], &at, off, DEEPEST, &mut out)?;
                }
                // A cylinder and a torus have parameters of their own.
                for t in &mut out {
                    t.flat = round.on(t.flat.x(), t.flat.y());
                }
                return Ok(out);
            }
            // Small ones, all round: their triangles need no division.
            let made = meshed(&grown[i], off)?;
            let Some(on) =
                tool::surface_transformed(&Face::from_shape_unchecked(grown[i].clone()))?
            else {
                return Ok(out);
            };
            let at = |q: Pnt2d| Ok(on.d0(q.x(), q.y())?.xyz());
            for t in made.flat {
                add_pieces(t, &at, off, 0, &mut out)?;
            }
            Ok(out)
        });
        let now = now.into_iter().collect::<Answer<Vec<_>>>()?;
        let flat = |corners: Corners| Triangle {
            corners,
            middle: (corners[0] + corners[1] + corners[2]) * (1.0 / 3.0),
            flat: Pnt2d::new(0.0, 0.0),
        };
        let was = (was.into_iter())
            .map(|m| m.space.into_iter().map(flat).collect())
            .collect();
        Ok([Mesh::new(now), Mesh::new(was)])
    }
}

/// What is to be done with the grown `faces`. `inner` are the corners of the grown part, by their places, at which an inner
/// edge ends.
pub(super) fn tangle(grower: &Grower, faces: &[Shape], inner: &[Pnt]) -> Answer<Tangle> {
    let by = grower.by;
    let off = by * FINE;
    let [grown, part] = grower.meshes(faces, off)?;
    let (common, mut pairs) = commons(faces, inner)?;
    let none = Common::default();
    // How far from the part a place is not inside the grown part, for all that is known.
    let outside = by - BESIDE * off;
    grown.tree.any_two(2.0 * off, |i, k| {
        let (a, b) = (
            grown.face[i].min(grown.face[k]),
            grown.face[i].max(grown.face[k]),
        );
        if a == b || !grown.around[i].meets(&grown.around[k], 2.0 * off) || pairs.contains(&(a, b))
        {
            return false;
        }
        occt_parallel::tick();
        let both = [&grown.triangles[i].corners, &grown.triangles[k].corners];
        let common = common.get(&(a, b)).unwrap_or(&none);
        let says = |p: XYZ| !common.is_near(p, BESIDE * off);
        let is_cut = if let Some([from, to]) = crossed(both) {
            // What is nearer to a place inside than that one is deep is inside as well: the next step goes as far.
            let (long, mut at) = ((to - from).modulus(), 0.0);
            loop {
                occt_parallel::tick();
                let p = from + (to - from) * if long > 0.0 { at / long } else { 0.0 };
                let deep = outside - part.distance(p, outside);
                if deep <= 0.0 && says(p) {
                    break true;
                }
                at += deep.max(off);
                // No number ends it as well.
                if at.partial_cmp(&long).is_none_or(Ordering::is_gt) {
                    break false;
                }
            }
        } else {
            // Two that go on into each other are near each other beyond their common edge as well.
            common.lines.is_empty()
                && (nearly(both, 2.0 * off).into_iter())
                    .any(|p| says(p) && part.distance(p, outside) >= outside)
        };
        if is_cut {
            pairs.insert((a, b));
        }
        false
    });
    let far = each(grown.triangles.len(), |i| {
        part.distance(grown.triangles[i].middle, by)
    });
    let mut places = vec![(outside, None); faces.len()];
    for ((far, face), t) in far.into_iter().zip(&grown.face).zip(&grown.triangles) {
        if far > places[*face].0 {
            let p = Pnt::new(t.middle.x(), t.middle.y(), t.middle.z());
            places[*face] = (far, Some((p, t.flat)));
        }
    }
    Ok(Tangle {
        pairs: pairs.into_iter().collect(),
        places: places.into_iter().map(|p| p.1).collect(),
    })
}

/// Per pair of faces, and the pairs that have no more in common than a corner of an inner edge.
#[allow(clippy::type_complexity)]
fn commons(
    faces: &[Shape],
    inner: &[Pnt],
) -> Answer<(BTreeMap<(usize, usize), Common>, BTreeSet<(usize, usize)>)> {
    let mut out: BTreeMap<(usize, usize), Common> = BTreeMap::new();
    let mut at_inner = BTreeSet::new();
    for kind in [ShapeEnum::Edge, ShapeEnum::Vertex] {
        let (mut known, mut with) = (IndexedMapOfShape::new(), Vec::<Vec<usize>>::new());
        for (i, f) in faces.iter().enumerate() {
            for x in Explorer::find(f, kind) {
                occt_parallel::tick();
                let k = known.add(&x) - 1;
                if k == with.len() {
                    with.push(Vec::new());
                }
                if with[k].last() != Some(&i) {
                    with[k].push(i);
                }
            }
        }
        for (x, with) in known.iter().zip(&with) {
            let line = match kind {
                ShapeEnum::Edge if with.len() > 1 => {
                    let edge = Edge::from_shape_unchecked(x.clone());
                    let (Some(c), from, to) = tool::curve_transformed(&edge)? else {
                        continue;
                    };
                    let at = |t| Ok(c.d0(t)?.xyz());
                    even(from, to, PLACES)
                        .into_iter()
                        .map(at)
                        .collect::<Answer<Vec<_>>>()?
                }
                _ => Vec::new(),
            };
            let corner = (kind == ShapeEnum::Vertex)
                .then(|| tool::pnt(&Vertex::from_shape_unchecked(x.clone())));
            for (n, b) in with.iter().enumerate() {
                for a in &with[..n] {
                    occt_parallel::tick();
                    let this = out.entry((*a, *b)).or_default();
                    match corner {
                        None => this.lines.push(line.clone()),
                        Some(p) if this.lines.is_empty() => {
                            this.corners.push(p.xyz());
                            if inner.iter().any(|q| q.distance(&p) < 1e-9) {
                                at_inner.insert((*a, *b));
                            }
                        }
                        Some(_) => {}
                    }
                }
            }
        }
    }
    Ok((out, at_inner))
}

/// The line in which two triangles go through each other, from end to end.
fn crossed([a, b]: [&Corners; 2]) -> Option<[XYZ; 2]> {
    let mut found = pierced(a, b).into_iter().chain(pierced(b, a)).flatten();
    let first = found.next()?;
    let mut last = first;
    for p in found {
        if (p - first).modulus() > (last - first).modulus() {
            last = p;
        }
    }
    Some([first, last])
}

/// Where the sides of a triangle go through the other one.
fn pierced(t: &Corners, &[a, b, c]: &Corners) -> [Option<XYZ>; 3] {
    let n = (b - a).crossed(c - a);
    std::array::from_fn(|k| {
        let (from, to) = (t[k], t[(k + 1) % 3]);
        let (x, y) = ((from - a).dot(n), (to - a).dot(n));
        if x * y > 0.0 || x == y {
            return None;
        }
        let p = from + (to - from) * (x / (x - y));
        let is_left = |s: XYZ, t: XYZ| (t - s).crossed(p - s).dot(n) >= 0.0;
        (is_left(a, b) && is_left(b, c) && is_left(c, a)).then_some(p)
    })
}

/// Places of one of two triangles that are nearer to the other one than `reach`: of its corners, and where a side of the one
/// passes a side of the other.
fn nearly([a, b]: [&Corners; 2], reach: f64) -> Vec<XYZ> {
    let is_near = |p: &XYZ, t: &Corners| square_distance(*p, t) < reach * reach;
    let mut out: Vec<XYZ> = a.iter().filter(|p| is_near(p, b)).copied().collect();
    out.extend(b.iter().filter(|p| is_near(p, a)));
    for k in 0..9 {
        let side = |t: &Corners, k: usize| [t[k], t[(k + 1) % 3]];
        let (p, q) = nearest_of(side(a, k / 3), side(b, k % 3));
        out.extend(((p - q).modulus() < reach).then_some(p));
    }
    out
}

fn nearest_of([a, b]: [XYZ; 2], [c, d]: [XYZ; 2]) -> (XYZ, XYZ) {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let (uw, vw) = (u.dot(w), v.dot(w));
    let whole = uu * vv - uv * uv;
    // Two that run side by side are as near everywhere, or nearest at an end: that is a corner.
    let part = |x: f64| {
        if x.is_finite() {
            x.clamp(0.0, 1.0)
        } else {
            0.0
        }
    };
    let s = part((uv * vw - vv * uw) / whole);
    let t = part((uv * s + vw) / vv);
    let s = part((uv * t - uw) / uu);
    (a + u * s, c + v * t)
}

/// The faces `all` (by their numbers) in as few groups as they need, so that none has two that are to be cut against each
/// other. A cut holds every face against those of the other groups whose boxes it meets. So first the faces with an edge in
/// common come together: where two surfaces go on into each other all along it, to look for a crossing takes longest, and
/// there is none.
pub(super) fn groups(faces: &[Shape], all: &[usize], pairs: &[(usize, usize)]) -> Vec<Vec<usize>> {
    let place: BTreeMap<usize, usize> = all.iter().enumerate().map(|(k, f)| (*f, k)).collect();
    // Per face: its group, named by its first member; per group: its members, and the faces they are cut against.
    let mut group: Vec<usize> = (0..all.len()).collect();
    let mut members: Vec<Vec<usize>> = (0..all.len()).map(|k| vec![k]).collect();
    let mut against: Vec<Vec<usize>> = vec![Vec::new(); all.len()];
    for (a, b) in pairs {
        if let (Some(&a), Some(&b)) = (place.get(a), place.get(b)) {
            against[a].push(b);
            against[b].push(a);
        }
    }
    let mut join = |a: usize, b: usize| {
        let (a, b) = (group[a].min(group[b]), group[a].max(group[b]));
        occt_parallel::ticks(against[a].len() / 16 + 1);
        if a == b || against[a].iter().any(|x| group[*x] == b) {
            return;
        }
        for k in std::mem::take(&mut members[b]) {
            group[k] = a;
            members[a].push(k);
        }
        let more = std::mem::take(&mut against[b]);
        against[a].extend(more);
    };
    let mut edges = IndexedMapOfShape::new();
    let mut first: Vec<usize> = Vec::new();
    for (k, f) in all.iter().enumerate() {
        for e in Explorer::find(&faces[*f], ShapeEnum::Edge) {
            let n = edges.add(&e) - 1;
            if n == first.len() {
                first.push(k);
            }
            join(first[n], k);
        }
    }
    for k in 1..all.len() {
        for other in 0..k {
            join(other, k);
        }
    }
    (members.into_iter().filter(|m| !m.is_empty()))
        .map(|m| m.into_iter().map(|k| all[k]).collect())
        .collect()
}

#[cfg(test)]
mod tests {
    use std::pin::Pin;

    use super::*;
    use crate::context::{empty_ctx, OcctCtx};

    /// How many faces the grown part has, and those of its pairs that have to be cut. No two of a group are one.
    fn pairs_of(
        make: impl Fn(Pin<&mut OcctCtx>) -> usize,
        by: f64,
    ) -> (usize, Vec<(usize, usize)>) {
        let mut ctx = empty_ctx();
        let part = make(ctx.pin_mut());
        let grower = Grower::new(ctx.shape(part).unwrap(), by, false).unwrap();
        let grown = grower.assembled().unwrap();
        let faces: Vec<Shape> = Explorer::find(&grown, ShapeEnum::Face).collect();
        let pairs = grower.tangle(&faces).unwrap().pairs;
        let mut all: Vec<usize> = pairs.iter().flat_map(|(a, b)| [*a, *b]).collect();
        all.sort_unstable();
        all.dedup();
        let groups = groups(&faces, &all, &pairs);
        assert_eq!(groups.iter().map(Vec::len).sum::<usize>(), all.len());
        for g in &groups {
            assert!(!pairs.iter().any(|(a, b)| g.contains(a) && g.contains(b)));
        }
        (faces.len(), pairs)
    }

    #[test]
    fn only_what_crosses_is_cut() {
        let (faces, pairs) = pairs_of(|mut ctx| ctx.box3(4.0, 3.0, 2.0).unwrap(), 0.3);
        assert_eq!((faces, pairs.len()), (26, 0));
        // A post on a foot: its four walls and the four roundings between them go through the top of the foot.
        let post = |mut ctx: Pin<&mut OcctCtx>| {
            let foot = ctx.box3(6.0, 6.0, 2.0).unwrap();
            let post = ctx.box3(2.0, 2.0, 5.0).unwrap();
            let post = ctx.translate(post, 2.0, 2.0, 0.0).unwrap();
            ctx.fuse(foot, post).unwrap()
        };
        let (faces, pairs) = pairs_of(post, 0.3);
        assert!(faces > 40 && pairs.len() == 8, "{faces}: {pairs:?}");
        let foot = pairs[0].0;
        assert!(
            pairs.iter().all(|(a, b)| *a == foot || *b == foot),
            "{pairs:?}"
        );
    }

    #[test]
    fn a_groove_is_cut_if_it_is_narrower_than_twice_the_distance() {
        // Its floor is an inner edge's neighbour whatever its width is.
        let grooved = |wide: f64| {
            move |mut ctx: Pin<&mut OcctCtx>| {
                let block = ctx.box3(6.0, 6.0, 3.0).unwrap();
                let slot = ctx.box3(wide, 10.0, 10.0).unwrap();
                let slot = ctx.translate(slot, 3.0 - wide / 2.0, -2.0, 1.5).unwrap();
                ctx.cut(block, slot).unwrap()
            }
        };
        let (_, wide) = pairs_of(grooved(1.0), 0.3);
        let (_, narrow) = pairs_of(grooved(0.5), 0.3);
        assert!(!wide.is_empty() && narrow != wide, "{wide:?} {narrow:?}");
    }

    #[test]
    fn where_triangles_go_through_each_other() {
        let p = XYZ::new;
        let flat = [p(0.0, 0.0, 0.0), p(4.0, 0.0, 0.0), p(0.0, 4.0, 0.0)];
        let upright = |z: f64| [p(1.0, 1.0, z), p(1.0, -3.0, z), p(1.0, 1.0, z + 2.0)];
        let [a, b] = crossed([&flat, &upright(-1.0)]).unwrap();
        let ends = [a.y().min(b.y()), a.y().max(b.y())];
        assert!(
            (ends[0] - 0.0).abs() < 1e-12 && (ends[1] - 1.0).abs() < 1e-12,
            "{ends:?}"
        );
        assert!(crossed([&flat, &upright(0.1)]).is_none());
        assert!(!nearly([&flat, &upright(0.1)], 0.2).is_empty());
        assert!(nearly([&flat, &upright(0.1)], 0.05).is_empty());
        let (p, q) = nearest_of(
            [p(0.0, 0.0, 1.0), p(4.0, 0.0, 1.0)],
            [p(1.0, -1.0, 0.0), p(1.0, 1.0, 0.0)],
        );
        assert!((p - XYZ::new(1.0, 0.0, 1.0)).modulus() < 1e-12 && (p - q).modulus() - 1.0 < 1e-12);
    }
}
