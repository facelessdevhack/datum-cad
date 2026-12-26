// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Whether the pieces of faces and solids are right: they fill what they were cut from, they are cut wherever another face
//! crosses, and on one side of such a line a face is inside the other solid, on the other side outside.
//!
//! The bounds of the pieces, each with its side, add up to the bounds of the whole: what lies between two pieces is a bound
//! of both, once from each side. A piece that is missing, or is there twice, or is turned round, leaves a bound over.
//! That costs a look at each bound. The points of a surface are asked for only where a line crosses a face.

use std::collections::{HashMap, HashSet};

use occt_bopds::boptools::AlgoTools2D;
use occt_bopds::DS;
use occt_geom::geom2d::GeomCurve2d;
use occt_inttools::Context;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Edge, Explorer, Face, Orientation, Shape, ShapeEnum};

use crate::shape_ext::{ShapeExt, ShapeKey};
use crate::tools::are_faces_in_one_place;

/// How often a bound is used: forward, reversed, and neither (it lies inside a piece).
#[derive(Clone, Copy, Default)]
pub(crate) struct Uses {
    forward: i32,
    reversed: i32,
}

impl Uses {
    fn sum(self) -> i32 {
        self.forward - self.reversed
    }

    fn is_between_pieces(self) -> bool {
        self.forward > 0 && self.reversed > 0
    }
}

pub(crate) type Bounds = HashMap<ShapeKey, Uses>;

/// The uses of each bound in the shapes; the shapes may be the bounds themselves.
pub(crate) fn bounds(shapes: &[Shape], kind: ShapeEnum) -> Bounds {
    let mut all = Bounds::new();
    for shape in shapes {
        let mut parts = Explorer::find(shape, kind);
        while parts.more() {
            occt_parallel::tick();
            let uses = all.entry(ShapeKey(parts.current().clone())).or_default();
            match parts.current().orientation() {
                Orientation::Forward => uses.forward += 1,
                Orientation::Reversed => uses.reversed += 1,
                _ => {}
            }
            parts.next();
        }
    }
    all
}

/// What is wrong with the pieces of one shape.
#[derive(Default)]
pub(crate) struct Faults {
    /// The first bound that the pieces do not have as the whole has it, or have too often.
    pub over: Option<Shape>,
    /// The bounds that were to lie between two pieces, and do not.
    pub idle: Vec<Shape>,
}

/// Holds the pieces against the bounds, each with its side, of which they were to be made.
pub(crate) fn faults(whole: &[Shape], pieces: &[Shape], kind: ShapeEnum) -> Faults {
    let (before, after) = (bounds(whole, kind), bounds(pieces, kind));
    let mut faults = Faults::default();
    for b in whole {
        let key = ShapeKey(b.clone());
        let (was, is) = (before.get(&key).copied().unwrap_or_default(), after.get(&key).copied().unwrap_or_default());
        if b.as_edge().is_some_and(|e| brep_tool::degenerated(&e)) {
            continue;
        }
        if is.sum() != was.sum() || is.forward > 1 || is.reversed > 1 {
            faults.over.get_or_insert_with(|| b.clone());
        } else if was.is_between_pieces() && !is.is_between_pieces() && b.orientation() == Orientation::Forward {
            faults.idle.push(b.clone());
        }
    }
    faults
}

/// Where a shape is, in words: the middle of an edge, or of the first edge of a face.
pub(crate) fn place(s: &Shape) -> String {
    let mut edges = Explorer::find(s, ShapeEnum::Edge);
    while edges.more() {
        occt_parallel::tick();
        if let Some(e) = edges.current().as_edge() {
            let (from, to) = brep_tool::range(&e);
            if let Ok(p) = occt_bopds::boptools::AlgoTools::point_on_edge(&e, 0.5 * (from + to)) {
                return format!("at {:.4} {:.4} {:.4}", p.x(), p.y(), p.z());
            }
        }
        edges.next();
    }
    "at an unknown place".into()
}

/// Whether two faces cross in an edge that lies on both, or only touch. None where that can not be told. That the
/// answer is `wrong` is said by two points, and either answer if it is not known which one is wrong.
fn cross(faces: [&Face; 2], e: &Edge, wrong: Option<bool>, ctx: &mut Context) -> Option<bool> {
    let mut curves = Vec::with_capacity(2);
    for f in faces {
        curves.push(AlgoTools2D::curve_on_surface(e, f, ctx).ok()?);
    }
    let a = ctx.surface_adaptor(faces[0]).ok()?.clone();
    let b = ctx.surface_adaptor(faces[1]).ok()?;
    let tol = brep_tool::tolerance_face(faces[0]) + brep_tool::tolerance_face(faces[1]);
    // (One point alone may lie beside a pole, where a surface has no sides.)
    let mut said = [0, 0];
    for part in [0.31, 0.5, 0.77] {
        let mut x = [0.0; 4];
        for (i, (c, from, to, _)) in curves.iter().enumerate() {
            let p = c.d0(from + part * (to - from)).ok()?;
            (x[2 * i], x[2 * i + 1]) = (p.x(), p.y());
        }
        if let Some(crosses) = occt_inttools::cross_at([&a, b], &x, tol) {
            said[usize::from(crosses)] += 1;
            if wrong.is_some_and(|wrong| crosses != wrong) || said[usize::from(crosses)] > 1 {
                return Some(crosses);
            }
        }
    }
    None
}

/// The edges in which source faces cross, with the numbers of the faces, in the order of the faces.
fn lines(ds: &DS) -> Vec<(Shape, Vec<i32>)> {
    let mut lines: Vec<(Shape, Vec<i32>)> = Vec::new();
    let mut at: HashMap<ShapeKey, usize> = HashMap::new();
    for i in 0..ds.nb_source_shapes() as i32 {
        if ds.shape_info(i).shape_type() != ShapeEnum::Face {
            continue;
        }
        let Some(info) = ds.face_info(i) else { continue };
        for block in info.pave_blocks_sc().iter() {
            let e = ds.shape(block.borrow().edge());
            let n = *at.entry(ShapeKey(e.clone())).or_insert(lines.len());
            if n == lines.len() {
                lines.push((e.clone(), Vec::new()));
            }
            lines[n].1.push(i);
        }
    }
    lines
}

/// Whether a solid has an inside: each of its edges is on two of its faces. OCCT takes open skins in the place of solids, too
/// (`BRepFill_Draft`), and nothing of what is said here holds for them.
pub(crate) fn has_inside(solid: &Shape) -> bool {
    let edges = bounds(std::slice::from_ref(solid), ShapeEnum::Edge);
    let is_free = |(e, uses): (&ShapeKey, &Uses)| {
        (uses.forward + uses.reversed) % 2 != 0 && !e.0.as_edge().is_some_and(|e| brep_tool::degenerated(&e))
    };
    !edges.is_empty() && !edges.iter().any(is_free)
}

/// The solids of the arguments by their faces; the faces that lie inside a solid, as walls without a side, are left out, and
/// so are open skins.
fn solids_of_faces(ds: &DS) -> HashMap<ShapeKey, Vec<Shape>> {
    let mut of: HashMap<ShapeKey, Vec<Shape>> = HashMap::new();
    for i in 0..ds.nb_source_shapes() as i32 {
        if ds.shape_info(i).shape_type() == ShapeEnum::Solid && has_inside(ds.shape(i)) {
            let mut faces = Explorer::find(ds.shape(i), ShapeEnum::Face);
            while faces.more() {
                occt_parallel::tick();
                if matches!(faces.current().orientation(), Orientation::Forward | Orientation::Reversed) {
                    of.entry(ShapeKey(faces.current().clone())).or_default().push(ds.shape(i).clone());
                }
                faces.next();
            }
        }
    }
    of
}

/// An edge in which another face crosses a face and that does not divide it, though the other one bounds a solid and so does
/// not end there. `idle`: such edges with the number of the face that they do not divide.
pub(crate) fn undivided(ds: &DS, idle: &[(i32, Shape)], ctx: &mut Context) -> Option<Shape> {
    if idle.is_empty() {
        return None;
    }
    let (lines, solids) = (lines(ds), solids_of_faces(ds));
    for (i, e) in idle {
        let (Some(edge), Some(f)) = (e.as_edge(), ds.shape(*i).as_face()) else { continue };
        let Some((_, faces)) = lines.iter().find(|(l, _)| l.is_same(e)) else { continue };
        for j in faces.iter().filter(|j| *j != i && solids.contains_key(&ShapeKey(ds.shape(**j).clone()))) {
            if ds.shape(*j).as_face().and_then(|g| cross([&f, &g], &edge, Some(true), ctx)) == Some(true) {
                return Some(e.clone());
            }
        }
    }
    None
}

/// The faces `idle` that were to divide a solid and do not, though they are pieces of the bounds of solids. (Not one that
/// lies on another one of the `faces`, which divides it: two walls of one solid without a gap between them.)
pub(crate) fn idle_walls(ds: &DS, idle: &[Shape], faces: &[Shape], images: &HashMap<ShapeKey, Vec<Shape>>, ctx: &mut Context) -> Option<Shape> {
    if idle.is_empty() {
        return None;
    }
    let mut pieces: HashSet<ShapeKey> = HashSet::new();
    for face in solids_of_faces(ds).into_keys() {
        match images.get(&face) {
            Some(cut) => pieces.extend(cut.iter().map(|p| ShapeKey(p.clone()))),
            None => drop(pieces.insert(face)),
        }
    }
    let edges = |f: &Shape| bounds(std::slice::from_ref(f), ShapeEnum::Edge).into_keys().collect::<HashSet<_>>();
    let mut is_twin = |f: &Shape, other: &Shape| {
        !idle.iter().any(|i| i.is_same(other))
            && edges(f) == edges(other)
            && (f.as_face().zip(other.as_face())).is_some_and(|(f, g)| are_faces_in_one_place(&f, &g, ctx, 0.0).unwrap_or(false))
    };
    let is_wall = |f: &&Shape| pieces.contains(&ShapeKey((*f).clone()));
    idle.iter().filter(is_wall).find(|f| !faces.iter().any(|other| is_twin(f, other))).cloned()
}

/// A line in which a face crosses a solid, but the face is inside the solid, or outside, on both sides of it; or one where
/// it touches the solid only, and is inside on one side.
///
/// `images`: the pieces of the faces; `inside`: the pieces inside each solid; `drafts`: the solids of the pieces of their faces.
pub(crate) fn wrong_side(
    ds: &DS,
    images: &HashMap<ShapeKey, Vec<Shape>>,
    same: &HashMap<ShapeKey, Shape>,
    inside: &HashMap<ShapeKey, Vec<Shape>>,
    drafts: &HashMap<ShapeKey, Shape>,
    ctx: &mut Context,
) -> Option<(&'static str, Shape)> {
    let lines = lines(ds);
    if lines.is_empty() {
        return None;
    }
    let solids = solids_of_faces(ds);
    let own: HashMap<&ShapeKey, HashSet<ShapeKey>> =
        drafts.iter().map(|(s, d)| (s, bounds(std::slice::from_ref(d), ShapeEnum::Face).into_keys().collect())).collect();
    let within: HashMap<&ShapeKey, HashSet<ShapeKey>> =
        inside.iter().map(|(s, l)| (s, l.iter().map(|f| ShapeKey(f.clone())).collect())).collect();
    // The pieces of a face beside each of the lines on it.
    let mut beside: HashMap<i32, HashMap<ShapeKey, Vec<Shape>>> = HashMap::new();
    for &j in lines.iter().flat_map(|(_, faces)| faces) {
        beside.entry(j).or_insert_with(|| {
            let mut by_edge: HashMap<ShapeKey, Vec<Shape>> = HashMap::new();
            for p in images.get(&ShapeKey(ds.shape(j).clone())).into_iter().flatten() {
                let mut edges = Explorer::find(p, ShapeEnum::Edge);
                while edges.more() {
                    occt_parallel::tick();
                    by_edge.entry(ShapeKey(edges.current().clone())).or_default().push(p.clone());
                    edges.next();
                }
            }
            by_edge
        });
    }
    let is_inside = |p: &Shape, s: &ShapeKey| {
        let p = ShapeKey(p.clone());
        let is_in = |set: Option<&HashSet<ShapeKey>>| {
            set.is_some_and(|set| set.contains(&p) || same.get(&p).is_some_and(|r| set.contains(&ShapeKey(r.clone()))))
        };
        (!is_in(own.get(s))).then(|| is_in(within.get(s)))
    };
    for (e, faces) in &lines {
        let (Some(edge), line) = (e.as_edge(), ShapeKey(e.clone())) else { continue };
        for &j in faces {
            let Some([p, q]) = beside[&j].get(&line).map(Vec::as_slice) else { continue };
            let Some(g) = ds.shape(j).as_face().filter(|_| !p.is_same(q)) else { continue };
            // The solids that the others of the faces bound, each with its faces. (Two walls of one solid may lie on each other:
            // who goes through both is outside of it again.)
            let mut others: Vec<(ShapeKey, Vec<i32>)> = Vec::new();
            for &i in faces.iter().filter(|i| **i != j) {
                for s in solids.get(&ShapeKey(ds.shape(i).clone())).into_iter().flatten() {
                    let s = ShapeKey(s.clone());
                    match others.iter_mut().find(|(o, _)| *o == s) {
                        Some((_, walls)) => walls.push(i),
                        None => others.push((s, vec![i])),
                    }
                }
            }
            for (s, walls) in &others {
                // (On a bound of the other face its solid goes on in another way.)
                if walls.iter().any(|i| beside[i].get(&line).is_none_or(|pieces| pieces.len() != 2)) {
                    continue;
                }
                let (Some(a), Some(b)) = (is_inside(p, s), is_inside(q, s)) else { continue };
                let mut crosses = Some(false);
                for i in walls {
                    let wrong = (walls.len() == 1).then_some(a == b);
                    let one = ds.shape(*i).as_face().and_then(|f| cross([&f, &g], &edge, wrong, ctx));
                    crosses = crosses.zip(one).map(|(c, one)| c != one);
                }
                let what = match (crosses, a, b) {
                    (Some(true), true, true) => "a face that crosses a solid is inside it on both sides of the line",
                    (Some(true), false, false) => "a face that crosses a solid is outside it on both sides of the line",
                    (Some(false), a, b) if a != b => "a face that only touches a solid is inside it on one side of the line",
                    _ => continue,
                };
                return Some((what, e.clone()));
            }
        }
    }
    None
}
