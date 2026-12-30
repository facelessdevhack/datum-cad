//! A solid grown by a distance on every side, face by face.
//!
//! A plane, a cylinder and their like have one of their own kind beside them. On a spline face every point goes out along
//! its normal, and the new face is the spline through the moved points, with the same parameters, so its borders stay where
//! they were on it. Along a sharp outer edge the faces part, and a rounding goes between them.
//!
//! Where two faces meet at a flat angle, the edge and its corners go out once, along one direction for all faces there, and
//! the grown faces end in it (`bend.rs`). That direction is the mean of the normals, and so long that no face comes nearer
//! than the distance. How far that is says whether an angle is flat ([`FARTHEST`]). A plane, a cylinder and their like stay
//! what they are, and their neighbours end in their borders; where two of them meet at a flat angle something is left
//! between them, as wide as the distance times the angle.
//!
//! At a corner the roundings end in arcs, and a piece of a ball fills what is open between these. At the rim of a thin part
//! the faces above it can all go one way, and so can those below it: then a corner where the rim turns has two arcs between
//! the same two places, and the piece of the ball lies between them ([`Grower::find_arcs`]).
//!
//! In a crease tighter than the distance the grown faces run through each other, and along a sharp inner edge they do so
//! everywhere. The faces are cut where they cross.
//!
//! This file reads the solid and says where each corner goes, `outward.rs` moves the edges and faces and makes the
//! roundings, `bend.rs` brings faces to common borders, `assemble.rs` joins them to a solid, and `untangle.rs` cuts that
//! where it runs through itself.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_bndbase::uv_bounds::uv_bounds;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Pnt, Vec3};
use occt_topo::brep::tool;
use occt_topo::top_exp::{self, map_shapes};
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

use super::assemble::spline_2d;
use super::bend::Bend;
use super::bow::Bow;
use super::creases::crossings;
use super::grow::{room_round, Source, ROOM};
use super::outward::{even, Directions, MovedEdge, Sides};
use super::settle::loosest;
use super::{each, Crossing};
use crate::error::{fail, Answer};

/// Above so many faces a part is fitted less exactly at first (what that leaves off is fitted again: `held.rs`), and only
/// cut if it has sharp inner edges ([`Grower::grown`]).
pub(super) const MANY: usize = 1000;
/// mm between a grown face and where its points belong. Seen along a flat side, an edge and the outline beside it can be a
/// billionth of a mm apart, and what the fit strays by puts them in the wrong order. With [`MANY`] faces more would take too
/// long.
const CLOSE: f64 = 1e-8;
const CLOSE_MANY: f64 = 1e-6;
/// Part of the distance: [`CLOSE`] for a large one.
const CLOSE_OF_DISTANCE: f64 = 3e-8;
/// Part of how far the part's own faces are from their edges, up to [`CLOSE_MANY`]: more poles would only follow how loose
/// the part itself is.
const CLOSE_PART: f64 = 1e-2;
/// Two faces that meet at a flat angle get one common border, at a larger one the edge is a real one. The angle is flat as
/// long as that border strays from the distance by no more than a part of it. This is the one place that says how far.
///
/// Between two spline faces it is too far out, by `distance * angle^2 / 8`: the part is only a little loose there. That may
/// be this part, and no more than so many mm: 15.7 degrees up to 0.2 mm, 12.8 at 0.3, 7.0 at 1. A rounding there would be so
/// narrow that its borders run into each other in a sweep. At a corner several flat angles add up. If its way strays by more
/// mm than that, and by more than the part's own edges are loose, the part is not grown.
const LOOSER: f64 = 1e-2;
pub(super) const FARTHEST: f64 = 2e-3;
/// Part of the distance. Beside an exact face the other one has to go all the way, and comes too near, by `distance *
/// angle^2 / 2`. That is what a part gets stuck on, and to slide so far beside neighbours that do not, a patch needs a
/// hundred poles each way. So the angle is smaller: 2.5 degrees.
const NEARER: f64 = 1e-3;
/// So much of these limits is for the angle. The faces that are bent to their border leave a little, too.
const OF_ANGLE: f64 = 0.95;
/// Two exact faces cannot follow a common border. At an outer edge they meet half way as long as a rounding would be
/// narrower than this (mm) and they turn by less than this (degrees), at an inner one up to the last of these angles.
const NARROW: f64 = 5e-3;
const FLAT_OUTER: f64 = 5.0;
const FLAT_INNER: f64 = 2.0;
/// Beside an exact face the other one slides along itself by the distance times the angle. An edge that is not so many times
/// as long has no room for that: then there is a rounding, if it would not be too narrow.
const ROOM_TO_SLIDE: f64 = 10.0;
/// mm. A face that is farther from a place of its edge has a gap there, and keeps it. Its border can also just run along the
/// edge at another pace; so many steps find what lies side by side.
const GAP: f64 = 1e-6;
const PACES: usize = 6;
/// mm. Faces whose points an edge or a corner takes farther from where their normals do have to be bent.
pub(super) const BENT: f64 = 1e-7;

/// mm that an edge of the grown part may be from its faces, if the part itself has none that is looser. More is a face in
/// the wrong place.
const LOOSE: f64 = 1e-2;

pub(super) struct Use {
    pub face: usize,
    /// Against the edge, seen from outside.
    pub reversed: bool,
    pub at: HCurve2d,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Meeting {
    /// The faces go on into each other.
    Smooth,
    /// The grown faces part.
    Outer,
    /// The grown faces run through each other.
    Inner,
}

pub(super) struct Border {
    pub curve: HCurve,
    pub from: f64,
    pub to: f64,
    pub ends: [usize; 2],
    pub uses: [Use; 2],
    pub meeting: Meeting,
    /// Whether the edge is off the borders of its two faces ([`GAP`]): beside it, or because a border runs along it at
    /// another pace.
    pub gaps: [bool; 2],
    /// How far (mm) these two are from it.
    pub off: [f64; 2],
    /// Per end: which of the arcs of its corner the rounding ends in. None where there is no rounding, or where its two sides
    /// meet.
    pub arcs: [Option<usize>; 2],
    /// Whether the arcs of its rounding take the short way from the one face to the other, all along.
    pub is_direct: bool,
}

impl Border {
    /// Whether each of the two grown faces has an edge of its own here.
    pub fn is_apart(&self) -> bool {
        self.meeting != Meeting::Smooth
    }
    pub fn along(&self, part: f64) -> f64 {
        self.from + (self.to - self.from) * part
    }

    /// The way it goes at `t`, of length 1. Of length 0 where it comes to a stand.
    pub fn way(&self, t: f64) -> Answer<Vec3> {
        let none = Vec3::new(0.0, 0.0, 0.0);
        Ok(self.curve.d1(t)?.d1.normalized().unwrap_or(none))
    }

    /// `on(t)` is the place of a border of a face at `t`. Its place beside the one of the edge at `t`, or the edge's beside
    /// the one of the border.
    fn beside(&self, t: f64, on: &dyn Fn(f64) -> Answer<Pnt>, is_of_edge: bool) -> Answer<f64> {
        let mut out = t;
        for _ in 0..PACES {
            let (of_edge, of_border) = if is_of_edge { (out, t) } else { (t, out) };
            let edge = self.curve.d1(of_edge)?;
            let speed = edge.d1.square_magnitude();
            if speed < 1e-20 {
                break;
            }
            let ahead = Vec3::from_points(&edge.p, &on(of_border)?).dot(&edge.d1) / speed;
            out += if is_of_edge { ahead } else { -ahead };
            out = out.max(self.from).min(self.to);
        }
        Ok(out)
    }
}

#[derive(Clone, Copy)]
pub(super) enum Piece {
    /// This edge, and which of its uses.
    Edge(usize, usize),
    Tip(usize),
}

pub(super) struct Side {
    pub was: Face,
    pub surface: HSurface,
    /// 1 where the surface's own normal points out of the solid, else -1.
    pub sign: f64,
    pub u0: f64,
    pub u1: f64,
    pub v0: f64,
    pub v1: f64,
    pub wires: Vec<Vec<Piece>>,
}

impl Side {
    /// `u` and `v` as parts (0 to 1) of its bounds.
    pub fn place(&self, u: f64, v: f64) -> (f64, f64) {
        (
            self.u0 + (self.u1 - self.u0) * u,
            self.v0 + (self.v1 - self.v0) * v,
        )
    }

    /// Whether it is no spline: then it stays what it is.
    pub fn is_exact(&self) -> bool {
        !matches!(*self.surface, Surface::BSpline(_))
    }

    /// The direction out of the solid.
    pub fn normal(&self, u: f64, v: f64) -> Answer<Vec3> {
        occt_parallel::tick();
        let (middle_u, middle_v) = ((self.u0 + self.u1) / 2.0, (self.v0 + self.v1) / 2.0);
        let at = |inwards: f64| -> Answer<Option<Vec3>> {
            let d = self
                .surface
                .d1(u + (middle_u - u) * inwards, v + (middle_v - v) * inwards)?;
            let n = d.d1u.crossed(&d.d1v);
            let m = n.magnitude();
            let is_one = m > 1e-9 * (d.d1u.magnitude() + d.d1v.magnitude());
            Ok(is_one.then(|| n * (self.sign / m)))
        };
        if let Some(n) = at(0.0)? {
            return Ok(n);
        }
        // A pole, or a corner where two sides of a patch run on in one line, has no direction of its own: go on in a line
        // from two places beside it.
        let mut inwards = 1e-6;
        while inwards < 1e-2 {
            if let (Some(n), Some(further)) = (at(inwards)?, at(2.0 * inwards)?) {
                return Ok((n * 2.0 - further).normalized()?);
            }
            inwards *= 10.0;
        }
        fail!("a face has a place without a direction")
    }

    pub fn away(&self, u: f64, v: f64, by: f64) -> Answer<Pnt> {
        Ok(self
            .surface
            .d0(u, v)?
            .translated(&(self.normal(u, v)? * by)))
    }

    pub fn bent_away(&self, u: f64, v: f64, by: f64, bend: &Bend) -> Answer<Pnt> {
        let n = self.normal(u, v)?;
        let to = n * by + bend.at(u, v, &n);
        Ok(self.surface.d0(u, v)?.translated(&to))
    }

    /// Whether the grown face `moved` folds over itself: this one bends inwards more tightly than the distance.
    fn turns_over(&self, moved: &HSurface) -> Answer<bool> {
        for i in 0..=12 {
            for j in 0..=12 {
                let part = |k: i32| (f64::from(k) + 0.02) / 12.04;
                let (u, v) = self.place(part(i), part(j));
                let d = moved.d1(u, v)?;
                if d.d1u.crossed(&d.d1v).dot(&self.normal(u, v)?) * self.sign < 0.0 {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    fn normals(&self) -> Answer<Vec<Vec3>> {
        let part = |k: i32| (f64::from(k) + 0.02) / 4.04;
        (0..25)
            .map(|k| {
                let (u, v) = self.place(part(k % 5), part(k / 5));
                self.normal(u, v)
            })
            .collect()
    }
}

/// Where a side of a face is a single point: the pole of a ball, which stays one, or the tip of a cone, which opens to a
/// circle with a cap on it.
pub(super) struct Tip {
    pub face: usize,
    pub corner: usize,
    pub reversed: bool,
    pub opens: bool,
    pub from: f64,
    pub to: f64,
    pub at: HCurve2d,
}

/// The faces round a corner that go on smoothly into each other move it to one place: they are a group.
#[derive(Default)]
pub(super) struct Corner {
    /// Per face.
    pub group: BTreeMap<usize, usize>,
    /// Per group: the direction it goes, and how far that is from the distance for its faces, as a part of it.
    pub away: Vec<Vec3>,
    pub strays: Vec<f64>,
    /// On the ball round the corner, from one group to another.
    pub arcs: Vec<CornerArc>,
}

/// Where a rounding ends, or two that go on into each other do. Two edges that turn at a corner can lie between the same two
/// groups, at the rim of a thin part for one: then each has an arc of its own, and a piece of the ball lies between the two.
pub(super) struct CornerArc {
    /// The two groups, the smaller one first.
    pub groups: [usize; 2],
    /// The direction it goes through. None if it takes the short way.
    pub out: Option<Vec3>,
}

impl CornerArc {
    /// `away`: where the groups of its corner go.
    pub fn bow(&self, away: &[Vec3]) -> Bow {
        let [a, b] = self.groups.map(|group| &away[group]);
        match &self.out {
            Some(out) => Bow::through(a, out, b),
            None => Bow::short(a, b),
        }
    }
}

/// An end of an outer edge at a corner, and the way along the edge from there.
struct End {
    edge: usize,
    end: usize,
    along: Vec3,
}

pub(super) struct Grower {
    pub solid: Shape,
    pub by: f64,
    /// The roundings are splines, also where they could be cylinders and tori.
    pub splines: bool,
    pub close: f64,
    pub faces: Vec<Side>,
    pub edges: Vec<Border>,
    pub points: Vec<Pnt>,
    pub tips: Vec<Tip>,
    pub corners: Vec<Corner>,
    /// Per face, where it does not end where its own normals take its border: how it gets there.
    pub bends: Vec<Option<Bend>>,
    /// How far (mm) the common borders are from the distance at most.
    pub stray: f64,
    /// Per face, where it is one whole patch: its edges.
    pub sides: Vec<Option<Sides>>,
    /// Per edge and per face: what it becomes.
    pub moved_edges: Vec<MovedEdge>,
    pub moved_faces: Vec<HSurface>,
    /// Which of them are fitted a second time, closely: the first fit was too far off (`held.rs`).
    pub close_edges: Vec<bool>,
    pub close_faces: Vec<bool>,
    /// The faces that lie in a crease tighter than the distance.
    pub tight: Vec<bool>,
}

impl Grower {
    /// Every edge and face of `solid` moved out by `by` (mm).
    pub fn new(solid: &Shape, by: f64, splines: bool) -> Answer<Grower> {
        let mut g = read(solid, by)?;
        (g.by, g.splines) = (by, splines);
        let off = g.lay_borders()?;
        g.close = if g.faces.len() <= MANY {
            let close = (off * CLOSE_PART).clamp(CLOSE, CLOSE_MANY);
            close.max(by * CLOSE_OF_DISTANCE)
        } else {
            CLOSE_MANY
        };
        let shortest = g.shortest()?;
        let meetings = each(g.edges.len(), |i| {
            let e = &g.edges[i];
            g.meeting(e, shortest[e.ends[0]].min(shortest[e.ends[1]]))
        });
        let mut sharp = Vec::with_capacity(g.edges.len());
        for (e, meeting) in g.edges.iter_mut().zip(meetings) {
            let (meeting, if_sharp) = meeting?;
            e.meeting = meeting;
            sharp.push(if_sharp);
        }
        g.corners = g.all_corners()?;
        let most = may_stray(by).max(loosest(solid)) / by;
        while g.part_corners(&sharp, most)? {
            g.corners = g.all_corners()?;
        }
        g.find_arcs()?;
        g.check_tips()?;
        let (stray, at) = g.farthest_stray()?;
        g.stray = stray;
        if g.stray > FARTHEST.max(loosest(solid)) {
            let edge = g.edges[at].curve.d0(g.edges[at].along(0.5))?;
            fail!("the faces round a corner do not go one way{}", near(&edge));
        }
        let bends = each(g.faces.len(), |i| g.bend(i));
        g.bends = bends.into_iter().collect::<Answer<_>>()?;
        g.move_all()?;
        let tight = each(g.faces.len(), |i| g.faces[i].turns_over(&g.moved_faces[i]));
        g.tight = tight.into_iter().collect::<Answer<_>>()?;
        Ok(g)
    }

    /// Whether its first fit is a rough one.
    pub fn is_large(&self) -> bool {
        self.faces.len() > MANY
    }

    /// How far (mm) from the distance anything that is grown may be: as far as a common border, or as a corner here goes.
    pub fn may_stray(&self) -> f64 {
        may_stray(self.by).max(self.stray)
    }

    pub fn is_tight(&self) -> bool {
        self.tight.contains(&true)
    }

    /// The grown solid, its faces cut where they run through each other. With `leave` they stay as they are; none where that
    /// makes no difference, or where it has sharp inner edges: it is open along these before it is cut.
    ///
    /// A part with more than [`MANY`] faces is cut only if it has sharp inner edges. Else the sweep gets the lines in which
    /// its faces cross, and with `leave` not even these. Other parts get them if they are left: the sweep of a cut part
    /// comes out more often, and sooner.
    pub fn grown(&self, leave: bool) -> Answer<Option<Source>> {
        let shape = self.assembled()?;
        // The kernel calls a solid valid however loose an edge says it is.
        if loosest(&shape) > LOOSE.max(4.0 * loosest(&self.solid)) {
            let off = |i: usize| self.moved_edges[i].loose.into_iter().fold(0.0, f64::max);
            let most = (0..self.edges.len()).max_by(|a, b| off(*a).total_cmp(&off(*b)));
            let place = most.map(|i| self.edges[i].curve.d0(self.edges[i].along(0.5)));
            let place = place.transpose()?.map_or(String::new(), |p| near(&p));
            fail!("an edge of the grown part does not lie on its faces{place}");
        }
        let with = |shape: Shape, crossings: Vec<Crossing>| {
            Ok(Some(Source {
                shape,
                grown: true,
                crossings,
            }))
        };
        let is_tangled = self.edges.iter().any(|e| e.meeting == Meeting::Inner);
        if self.is_large() && !is_tangled {
            return match (self.is_tight(), leave) {
                (false, true) => Ok(None),
                (true, false) => {
                    let room = room_round(&self.creases()?, self.by, ROOM)?;
                    let crossings = crossings(self, &shape, &room)?;
                    with(shape, crossings)
                }
                _ => with(shape, Vec::new()),
            };
        }
        if leave && is_tangled {
            return Ok(None);
        }
        let faces: Vec<Shape> = Explorer::find(&shape, ShapeEnum::Face).collect();
        let tangle = self.tangle(&faces)?;
        if !leave {
            return with(self.untangled(&shape, &tangle)?, Vec::new());
        }
        if tangle.pairs.is_empty() {
            return Ok(None);
        }
        let crossings = crossings(self, &shape, &tangle.rooms(&faces)?)?;
        with(shape, crossings)
    }

    /// The faces of the creases that are tighter than the distance, with their normals.
    pub fn creases(&self) -> Answer<Vec<(Face, Vec<Vec3>)>> {
        (self.faces.iter().zip(&self.tight))
            .filter(|(_, tight)| **tight)
            .map(|(f, _)| Ok((f.was.clone(), f.normals()?)))
            .collect()
    }

    /// The direction out of the solid at place `t` of an edge, on the face of its use `side`.
    pub fn normal_at(&self, e: &Border, side: usize, t: f64) -> Answer<Vec3> {
        let t = if e.gaps[side] {
            e.beside(t, &|t| self.on_border(e, side, t), false)?
        } else {
            t
        };
        let q = e.uses[side].at.d0(t)?;
        self.faces[e.uses[side].face].normal(q.x(), q.y())
    }

    pub fn on_border(&self, e: &Border, side: usize, t: f64) -> Answer<Pnt> {
        let q = e.uses[side].at.d0(t)?;
        Ok(self.faces[e.uses[side].face].surface.d0(q.x(), q.y())?)
    }

    /// The place of an edge beside place `t` of the border of a face, from end to end: at a corner the borders of the face
    /// agree where that is, however far they are from their edges.
    pub fn on_edge(&self, e: &Border, side: usize, t: f64) -> Answer<f64> {
        if e.gaps[side] {
            self.side_by_side(e, side, t, true)
        } else {
            Ok(t)
        }
    }

    /// The place of the edge beside that of the border, or the border's beside that of the edge. The ends go to the ends.
    fn side_by_side(&self, e: &Border, side: usize, t: f64, is_of_edge: bool) -> Answer<f64> {
        let on = |t: f64| self.on_border(e, side, t);
        let ahead = |t: f64| -> Answer<f64> { Ok(e.beside(t, &on, is_of_edge)? - t) };
        let w = (t - e.from) / (e.to - e.from);
        let at_ends = ahead(e.from)? * (1.0 - w) + ahead(e.to)? * w;
        Ok((t + ahead(t)? - at_ends).max(e.from).min(e.to))
    }

    /// Finds the borders that are off their edges, and how far (mm) at most. One that runs along its edge at another pace is
    /// laid at the pace of the edge: what is loose then is only how far the two are apart, and that is often nothing.
    fn lay_borders(&mut self) -> Answer<f64> {
        let found = each(
            self.edges.len(),
            |i| -> Answer<[(f64, Option<HCurve2d>); 2]> {
                let e = &self.edges[i];
                let mut found = [(0.0, None), (0.0, None)];
                for (side, found) in found.iter_mut().enumerate() {
                    let off = self.off_edge(e, &e.uses[side].at, side, 16)?;
                    *found = (off, None);
                    if off > GAP {
                        let (at, left) = self.paced(e, side)?;
                        if left < off / 2.0 {
                            *found = (left, Some(at));
                        }
                    }
                }
                Ok(found)
            },
        );
        let mut most: f64 = 0.0;
        for (e, found) in self.edges.iter_mut().zip(found) {
            for (side, (off, at)) in found?.into_iter().enumerate() {
                (e.gaps[side], e.off[side]) = (off > GAP, off);
                most = most.max(off);
                if let Some(at) = at {
                    e.uses[side].at = at;
                }
            }
        }
        Ok(most)
    }

    /// mm that the border `at` of a face is from its edge at the same parameter, at most.
    fn off_edge(&self, e: &Border, at: &Curve2d, side: usize, count: usize) -> Answer<f64> {
        let on = &self.faces[e.uses[side].face].surface;
        let mut off: f64 = 0.0;
        for t in even(e.from, e.to, count) {
            let q = at.d0(t)?;
            off = off.max(on.d0(q.x(), q.y())?.distance(&e.curve.d0(t)?));
        }
        Ok(off)
    }

    /// The border of a face at the pace of its edge, and how far (mm) it still is from that.
    fn paced(&self, e: &Border, side: usize) -> Answer<(HCurve2d, f64)> {
        let mut count = 64;
        loop {
            let p = even(e.from, e.to, count);
            let places = (p.iter())
                .map(|t| Ok(e.uses[side].at.d0(self.side_by_side(e, side, *t, false)?)?))
                .collect::<Answer<Vec<_>>>()?;
            let at = spline_2d(&p, &places)?;
            let left = self.off_edge(e, &at, side, 3 * count + 1)?;
            if left <= GAP || count >= 256 {
                return Ok((at, left));
            }
            count *= 4;
        }
    }

    /// Per corner the length (mm) of the shortest edge there, as good as.
    fn shortest(&self) -> Answer<Vec<f64>> {
        let mut out = vec![f64::INFINITY; self.points.len()];
        for e in &self.edges {
            occt_parallel::tick();
            let places: Vec<Pnt> = (even(e.from, e.to, 8).into_iter())
                .map(|t| Ok(e.curve.d0(t)?))
                .collect::<Answer<_>>()?;
            let long: f64 = places.windows(2).map(|p| p[0].distance(&p[1])).sum();
            for v in e.ends {
                out[v] = out[v].min(long);
            }
        }
        Ok(out)
    }

    pub fn exact_sides(&self, e: &Border) -> [bool; 2] {
        [0, 1].map(|s| self.faces[e.uses[s].face].is_exact())
    }

    /// How the faces of an edge meet, and how they would if the angle there were not flat. `shortest` is the length (mm) of the
    /// shortest edge at its corners.
    fn meeting(&self, e: &Border, shortest: f64) -> Answer<(Meeting, Meeting)> {
        let (mut most, mut outer) = (0.0, false);
        for i in 0..=12 {
            let t = e.along((f64::from(i) + 0.02) / 12.04);
            let (a, b) = (self.normal_at(e, 0, t)?, self.normal_at(e, 1, t)?);
            let turn = turn_between(&a, &b);
            if turn <= most {
                continue;
            }
            most = turn;
            // Into the first face, square to the edge.
            let along = e.curve.d1(t)?.d1;
            outer = b.dot(&a.crossed(&if e.uses[0].reversed { -along } else { along })) < 0.0;
        }
        let sharp = if outer {
            Meeting::Outer
        } else {
            Meeting::Inner
        };
        let is_flat = is_flat(self.by, most, outer, self.exact_sides(e), shortest);
        Ok((if is_flat { Meeting::Smooth } else { sharp }, sharp))
    }

    /// Flat angles add up round a corner. Where its faces do not go one way for that, up to the part `most` of the distance, the
    /// edges between them are real ones after all. Whether there was such a corner.
    fn part_corners(&mut self, sharp: &[Meeting], most: f64) -> Answer<bool> {
        let mut parted = Vec::new();
        for (i, e) in self.edges.iter().enumerate() {
            occt_parallel::tick();
            for corner in e.ends.map(|v| &self.corners[v]) {
                let strays = corner.strays[corner.group_of(e.uses[0].face)?];
                if e.meeting == Meeting::Smooth && e.uses[0].face != e.uses[1].face && strays > most
                {
                    parted.push(i);
                }
            }
        }
        parted
            .iter()
            .for_each(|i| self.edges[*i].meeting = sharp[*i]);
        Ok(!parted.is_empty())
    }

    /// The directions out of the solid on both faces at place `t` of an outer edge, and the one straight out from the edge: it
    /// halves the way from the one to the other and is square to the edge, also where the faces lie back to back.
    pub fn out_of(&self, e: &Border, t: f64) -> Answer<([Vec3; 2], Vec3)> {
        let normals = [self.normal_at(e, 0, t)?, self.normal_at(e, 1, t)?];
        let mut out = normals[0] + normals[1];
        let along = e.way(t)?;
        for (n, u) in normals.iter().zip(&e.uses) {
            // Into the face, square to the edge.
            out -= n.crossed(&if u.reversed { -along } else { along });
        }
        Ok((normals, out.normalized()?))
    }

    fn all_corners(&self) -> Answer<Vec<Corner>> {
        let mut around = vec![Vec::new(); self.points.len()];
        for (i, e) in self.edges.iter().enumerate() {
            around[e.ends[0]].push((i, 0));
            around[e.ends[1]].push((i, 1));
        }
        around.iter().map(|around| self.corner(around)).collect()
    }

    /// The arcs round the corners in which the roundings end, and which edges have roundings that take the short way.
    ///
    /// All edges between the same two groups end in one arc, the short way from the one to the other, as long as that takes no
    /// more from the distance than a flat angle may ([`Self::most`]). A rounding that would change less is not made: its borders
    /// would run beside others by next to nothing. Else the arc of each goes through its own direction, and two of these are one
    /// again if they lie so close together, or if there is no gap between the roundings that a piece of the ball could fill.
    fn find_arcs(&mut self) -> Answer<()> {
        let mut around: BTreeMap<(usize, [usize; 2]), Vec<End>> = BTreeMap::new();
        for (edge, e) in self.edges.iter().enumerate() {
            for end in (0..2).filter(|_| e.meeting == Meeting::Outer) {
                occt_parallel::tick();
                let corner = &self.corners[e.ends[end]];
                let a = corner.group_of(e.uses[0].face)?;
                let b = corner.group_of(e.uses[1].face)?;
                if a == b {
                    continue;
                }
                let along = e.way([e.from, e.to][end])? * [1.0, -1.0][end];
                let of_arc = around.entry((e.ends[end], [a.min(b), a.max(b)]));
                of_arc.or_default().push(End { edge, end, along });
            }
        }
        let most = self.most();
        for ((v, groups), ends) in around {
            let away = &self.corners[v].away;
            let short = (away[groups[0]] + away[groups[1]]).normalized().ok();
            let is_enough = |s: Vec3| ends.iter().all(|x| askew(&s, &x.along) <= most);
            let first = self.corners[v].arcs.len();
            if short.is_some_and(is_enough) {
                self.corners[v].arcs.push(CornerArc { groups, out: None });
                for x in &ends {
                    self.edges[x.edge].arcs[x.end] = Some(first);
                }
                continue;
            }
            // Of every arc the direction, and the way along its edge as long as it has only one.
            let mut arcs: Vec<(Vec3, Option<Vec3>)> = Vec::new();
            for x in &ends {
                let out = self.out_at(x)?;
                let is_other = |arc: &(Vec3, Option<Vec3>)| {
                    (arc.1)
                        .is_some_and(|along| is_one_arc([&arc.0, &out], [&along, &x.along], most))
                };
                let at = match arcs.iter().position(is_other) {
                    Some(at) => {
                        arcs[at] = ((arcs[at].0 + out).normalized()?, None);
                        at
                    }
                    None => {
                        arcs.push((out, Some(x.along)));
                        arcs.len() - 1
                    }
                };
                self.edges[x.edge].arcs[x.end] = Some(first + at);
            }
            let made = arcs.into_iter().map(|(out, _)| CornerArc {
                groups,
                out: Some(out),
            });
            self.corners[v].arcs.extend(made);
        }
        let direct = each(self.edges.len(), |i| {
            let e = &self.edges[i];
            Ok(e.meeting != Meeting::Outer || Directions::new(self, e)?.are_direct(most)?)
        });
        for (e, direct) in self.edges.iter_mut().zip(direct) {
            let direct: Answer<bool> = direct;
            e.is_direct = direct?;
        }
        Ok(())
    }

    /// The direction straight out from an edge at its corner, where the groups there go instead of its two faces.
    fn out_at(&self, x: &End) -> Answer<Vec3> {
        let e = &self.edges[x.edge];
        let (normals, mut out) = self.out_of(e, [e.from, e.to][x.end])?;
        for (n, u) in normals.iter().zip(&e.uses) {
            out += (self.corners[e.ends[x.end]].away_of(u.face)? - *n) * 0.5;
        }
        Ok(out.normalized()?)
    }

    /// Part of the distance that an angle may take from it or add to it.
    fn most(&self) -> f64 {
        OF_ANGLE * may_stray(self.by) / self.by
    }

    fn corner(&self, around: &[(usize, usize)]) -> Answer<Corner> {
        let mut to: BTreeMap<usize, usize> = BTreeMap::new();
        let mut normals: BTreeMap<usize, Vec<Vec3>> = BTreeMap::new();
        let mut is_sharp = false;
        for &(edge, end) in around {
            occt_parallel::tick();
            let e = &self.edges[edge];
            for (s, u) in e.uses.iter().enumerate() {
                to.entry(u.face).or_insert(u.face);
                let n = self.normal_at(e, s, [e.from, e.to][end])?;
                normals.entry(u.face).or_default().push(n);
            }
            if e.is_apart() {
                is_sharp = true;
                continue;
            }
            let [a, b] = [0, 1].map(|s| first_of(&to, e.uses[s].face));
            if a != b {
                to.insert(a.max(b), a.min(b));
            }
        }
        let mut out = Corner::default();
        let mut number: BTreeMap<usize, usize> = BTreeMap::new();
        let mut all: Vec<Vec<(Vec3, bool)>> = Vec::new();
        for (face, normals) in normals {
            let n = *number.entry(first_of(&to, face)).or_insert_with(|| {
                all.push(Vec::new());
                all.len() - 1
            });
            out.group.insert(face, n);
            let is_exact = self.faces[face].is_exact();
            all[n].extend(normals.into_iter().map(|n| (n, is_exact)));
        }
        for normals in all {
            let of_faces: Vec<Vec3> = normals.iter().map(|n| n.0).collect();
            let mut away = together(normals)?;
            if is_sharp {
                // The arcs and the ball there are at the distance from the corner itself.
                away.normalize()?;
            }
            out.strays.push(strays(&away, &of_faces));
            out.away.push(away);
        }
        out.join_close_groups(self.by)?;
        Ok(out)
    }
}

impl Corner {
    pub fn away_of(&self, face: usize) -> Answer<Vec3> {
        Ok(self.away[self.group_of(face)?])
    }

    pub fn group_of(&self, face: usize) -> Answer<usize> {
        match self.group.get(&face) {
            Some(group) => Ok(*group),
            None => fail!("a face does not reach a corner of its edges"),
        }
    }

    /// A sharp edge can run out smoothly into its end: what is left of its rounding there is narrower than anything, and the
    /// faces go on into each other after all.
    fn join_close_groups(&mut self, by: f64) -> Answer<()> {
        let mut a = 0;
        while a < self.away.len() {
            for b in (a + 1..self.away.len()).rev() {
                if (self.away[a] - self.away[b]).magnitude() * by > 1e-4 {
                    continue;
                }
                self.away[a] = (self.away[a] + self.away[b]).normalized()?;
                self.strays[a] = self.strays[a].max(self.strays[b]);
                self.away.remove(b);
                self.strays.remove(b);
                for g in self.group.values_mut() {
                    match (*g).cmp(&b) {
                        std::cmp::Ordering::Equal => *g = a,
                        std::cmp::Ordering::Greater => *g -= 1,
                        std::cmp::Ordering::Less => {}
                    }
                }
            }
            a += 1;
        }
        Ok(())
    }
}

/// Where something is, for a message.
pub(super) fn near(p: &Pnt) -> String {
    format!(", near {:.3} {:.3} {:.3}", p.x(), p.y(), p.z())
}

fn first_of(to: &BTreeMap<usize, usize>, mut f: usize) -> usize {
    while let Some(&next) = to.get(&f).filter(|next| **next != f) {
        f = next;
    }
    f
}

/// The one way for faces with these normals to go: their mean, so long that none of them comes nearer than the distance.
/// Beside exact faces (marked) it is their way.
pub(super) fn together(normals: impl IntoIterator<Item = (Vec3, bool)>) -> Answer<Vec3> {
    let normals: Vec<(Vec3, bool)> = normals.into_iter().collect();
    let has_exact = normals.iter().any(|n| n.1);
    let mut mean = Vec3::new(0.0, 0.0, 0.0);
    for (n, _) in normals.iter().filter(|n| n.1 == has_exact) {
        mean += *n;
    }
    if mean.magnitude() < 1e-6 {
        fail!("faces lie back to back along an edge");
    }
    mean.normalize()?;
    if has_exact {
        return Ok(mean);
    }
    let least = (normals.iter()).fold(1.0f64, |least, (n, _)| least.min(n.dot(&mean)));
    // Normals that turn by more than a right angle have no such way.
    Ok(if least > 0.5 {
        mean * (1.0 / least)
    } else {
        mean
    })
}

/// mm nearer than the distance or farther that something may be that is grown `by` that.
pub(super) fn may_stray(by: f64) -> f64 {
    (by * LOOSER).min(FARTHEST)
}

/// Whether faces that turn by `turn` (radians) at an edge have a common border when they are moved out `by` a distance.
/// Which of them are exact ones says how; `shortest` (mm) is the length of the shortest edge at its corners.
fn is_flat(by: f64, turn: f64, outer: bool, exact: [bool; 2], shortest: f64) -> bool {
    let is_narrow = turn * by <= NARROW && turn.to_degrees() <= FLAT_OUTER;
    if exact == [true, true] {
        return if outer {
            is_narrow
        } else {
            turn.to_degrees() <= FLAT_INNER
        };
    }
    let has_exact = exact.contains(&true);
    // What [`strays`] says of the way they go [`together`].
    let (stray, most) = if has_exact {
        (1.0 - turn.cos(), NEARER)
    } else {
        (1.0 / (turn / 2.0).cos() - 1.0, LOOSER)
    };
    let has_room = !has_exact || !outer || is_narrow || shortest > ROOM_TO_SLIDE * turn * by;
    stray <= OF_ANGLE * most.min(FARTHEST / by) && has_room
}

/// How far from the distance a point of an edge comes that goes along `way`, of a distance of 1: from the edge, or from the
/// planes of its faces.
pub(super) fn strays(way: &Vec3, normals: &[Vec3]) -> f64 {
    let near = |n: &Vec3| 1.0 - way.dot(n);
    (normals.iter()).fold((way.magnitude() - 1.0).max(0.0), |far, n| far.max(near(n)))
}

/// Part of the distance that is missing beside an edge where something goes out along `way`, of length 1, and not square to it.
pub(super) fn askew(way: &Vec3, along: &Vec3) -> f64 {
    1.0 - (1.0 - way.dot(along).powi(2)).max(0.0).sqrt()
}

/// Whether the roundings of two edges between the same groups end in one arc at the corner that they share: the directions
/// straight out from them there, and the ways along them.
fn is_one_arc(out: [&Vec3; 2], along: [&Vec3; 2], most: f64) -> bool {
    let has_gap = out[0].dot(along[1]) + out[1].dot(along[0]) < 0.0;
    !has_gap || 1.0 - (turn_between(out[0], out[1]) / 2.0).cos() <= most
}

/// Radians.
pub(super) fn turn_between(a: &Vec3, b: &Vec3) -> f64 {
    a.crossed(b).magnitude().atan2(a.dot(b))
}

#[derive(Default)]
struct Points {
    known: IndexedMapOfShape,
    at: Vec<Pnt>,
}

impl Points {
    fn number(&mut self, v: &Vertex) -> usize {
        let n = self.known.add(v) - 1;
        if n == self.at.len() {
            self.at.push(tool::pnt(v));
        }
        n
    }
}

struct Found {
    room: f64,
    curve: HCurve,
    from: f64,
    to: f64,
    ends: [usize; 2],
    uses: Vec<Use>,
}

/// The centre curve of a rounding at a plane must lie in that plane. Orthogonal
/// projection of the poles bounds the displacement of the whole spline (mm).
fn in_plane(
    curve: &HCurve,
    plane: &occt_geom::Plane,
    room: f64,
    ends: [Pnt; 2],
) -> Answer<Option<(HCurve, [Pnt; 2])>> {
    let occt_geom::Curve::BSpline(c) = &**curve else {
        return Ok(None);
    };
    let n = Vec3::from_dir(plane.axis().direction());
    let off = |p: &Pnt| Vec3::from_points(p, plane.location()).dot(&n);
    let far = c.poles().iter().map(|p| off(p).abs()).fold(0.0, f64::max);
    if far <= GAP || far > room || ends.iter().any(|p| off(p).abs() > room) {
        return Ok(None);
    }
    let project = |p: Pnt| p.translated(&(n * off(&p)));
    let mut out = c.clone();
    for (i, &p) in c.poles().iter().enumerate() {
        occt_parallel::tick();
        out.set_pole(i as i32 + 1, project(p))?;
    }
    Ok(Some((Arc::new(out.into()), ends.map(project))))
}

fn read(solid: &Shape, by: f64) -> Answer<Grower> {
    let (mut shapes, mut known) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    map_shapes(solid, ShapeEnum::Face, &mut shapes);
    let mut points = Points::default();
    let (mut faces, mut tips) = (Vec::new(), Vec::new());
    let mut found: Vec<Found> = Vec::new();
    for (i, face) in shapes.iter().enumerate() {
        let mut side = read_face(Face::from_shape_unchecked(face.clone()))?;
        for wire in Explorer::find(face, ShapeEnum::Wire) {
            let mut pieces = Vec::new();
            for edge in Explorer::find(&wire, ShapeEnum::Edge) {
                occt_parallel::tick();
                let edge = Edge::from_shape_unchecked(edge);
                if tool::degenerated(&edge) {
                    pieces.push(Piece::Tip(tips.len()));
                    tips.push(read_tip(i, &side, &edge, &mut points)?);
                    continue;
                }
                let k = known.add(&edge) - 1;
                if k == found.len() {
                    found.push(read_edge(&edge, &mut points)?);
                }
                let Some(at) = tool::curve_on_surface(&edge, &side.was).0 else {
                    fail!("an edge has no parameter curve");
                };
                let reversed = edge.orientation() == Orientation::Reversed;
                pieces.push(Piece::Edge(k, found[k].uses.len()));
                found[k].uses.push(Use {
                    face: i,
                    reversed,
                    at,
                });
            }
            side.wires.push(pieces);
        }
        faces.push(side);
    }
    // A vertex constrained by several different analytic surfaces cannot
    // be projected independently onto any one of them.
    let mut fixed = vec![None; points.at.len()];
    let mut shared = vec![false; points.at.len()];
    for e in &found {
        occt_parallel::tick();
        for u in &e.uses {
            if faces[u.face].is_exact() {
                for v in e.ends {
                    shared[v] |= *fixed[v].get_or_insert(u.face) != u.face;
                }
            }
        }
    }
    let mut edges = Vec::new();
    for Found {
        room,
        mut curve,
        from,
        to,
        ends,
        uses,
    } in found
    {
        let Ok(uses) = <[Use; 2]>::try_from(uses) else {
            fail!("the part is not a closed manifold solid");
        };
        let room = room.min(may_stray(by)).min(NEARER * by);
        if room > GAP && !ends.iter().any(|&v| shared[v]) {
            for side in 0..2 {
                let Surface::Plane(f) = &*faces[uses[side].face].surface else {
                    continue;
                };
                if !faces[uses[1 - side].face].is_exact() {
                    let before = ends.map(|v| points.at[v]);
                    if let Some((projected, after)) = in_plane(&curve, f, room, before)? {
                        curve = projected;
                        for (v, p) in ends.into_iter().zip(after) {
                            points.at[v] = p;
                        }
                    }
                }
            }
        }
        edges.push(Border {
            curve,
            from,
            to,
            ends,
            uses,
            meeting: Meeting::Smooth,
            gaps: [false; 2],
            off: [0.0; 2],
            arcs: [None; 2],
            is_direct: true,
        });
    }
    Ok(Grower {
        solid: solid.clone(),
        by: 0.0,
        splines: false,
        close: CLOSE,
        faces,
        edges,
        points: points.at,
        tips,
        corners: Vec::new(),
        bends: Vec::new(),
        stray: 0.0,
        sides: Vec::new(),
        moved_edges: Vec::new(),
        moved_faces: Vec::new(),
        close_edges: Vec::new(),
        close_faces: Vec::new(),
        tight: Vec::new(),
    })
}

fn read_face(was: Face) -> Answer<Side> {
    let Some(mut surface) = tool::surface_transformed(&was)? else {
        fail!("a face has no surface");
    };
    if let Surface::RectangularTrimmed(t) = &*surface {
        surface = t.basis_surface().clone();
    }
    if let Surface::BSpline(s) = &*surface {
        if s.is_u_periodic() || s.is_v_periodic() {
            let mut open = s.clone();
            if open.is_u_periodic() {
                open.set_u_not_periodic();
            }
            if open.is_v_periodic() {
                open.set_v_not_periodic();
            }
            surface = Arc::new(Surface::BSpline(open));
        }
    }
    let sign = if was.orientation() == Orientation::Reversed {
        -1.0
    } else {
        1.0
    };
    let (u0, u1, v0, v1) = uv_bounds(&was)?;
    Ok(Side {
        was,
        surface,
        sign,
        u0,
        u1,
        v0,
        v1,
        wires: Vec::new(),
    })
}

fn read_edge(edge: &Edge, points: &mut Points) -> Answer<Found> {
    let was = edge.oriented(Orientation::Forward);
    let (Some(curve), from, to) = tool::curve_transformed(&was)? else {
        fail!("an edge has no curve");
    };
    let (a, b) = top_exp::vertices(&was, false);
    if a.is_null() || b.is_null() {
        fail!("an edge has no end points");
    }
    let ends = [points.number(&a), points.number(&b)];
    Ok(Found {
        room: tool::tolerance_edge(edge)
            .min(tool::tolerance_vertex(&a))
            .min(tool::tolerance_vertex(&b)),
        curve,
        from,
        to,
        ends,
        uses: Vec::new(),
    })
}

fn read_tip(face: usize, side: &Side, edge: &Edge, points: &mut Points) -> Answer<Tip> {
    let (at, from, to, _) = tool::curve_on_surface(edge, &side.was);
    let v = top_exp::first_vertex(edge, false);
    let (Some(at), false) = (at, v.is_null()) else {
        fail!("a face ends in a point that lies nowhere");
    };
    let normal = |part: f64| -> Answer<Vec3> {
        let q = at.d0(from + (to - from) * part)?;
        side.normal(q.x(), q.y())
    };
    let first = normal(0.0)?;
    let mut opens = false;
    for i in 1..=8 {
        opens = opens || turn_between(&first, &normal(f64::from(i) / 8.0)?) > 1e-3;
    }
    let reversed = edge.orientation() == Orientation::Reversed;
    Ok(Tip {
        face,
        corner: points.number(&v),
        reversed,
        opens,
        from,
        to,
        at,
    })
}

#[cfg(test)]
mod tests {
    use occt_brepbuilder::make_solid::MakeSolid;
    use occt_brepbuilder::MakeFace;
    use occt_brepbuilder2::brep_lib::orient_closed_solid;
    use occt_brepextrema::nearest::Body;
    use occt_geom::BSplineSurface;
    use occt_sewing::Sewing;
    use occt_topo::Shell;

    use super::*;
    use crate::brep::is_valid;
    use crate::context::empty_ctx;
    use crate::swept::mend::polyhedron;
    use crate::swept::untangle::foot;
    use crate::volumes::volume_of;

    /// A ball (radius 10 mm) of 6 `n` `n` bicubic patches. Their borders are the same on both sides to the last digit, and
    /// they meet there at about `kink` degrees, some outwards and some inwards.
    fn ball(n: usize, kink: f64) -> Shape {
        let step = 2.0 / n as f64;
        let place = |side: usize, x: f64, y: f64| {
            let turn = |x: f64| (x * std::f64::consts::FRAC_PI_4).tan();
            let (x, y) = (turn(x), turn(y));
            let v = match side {
                0 => Vec3::new(1.0, x, y),
                1 => Vec3::new(-1.0, y, x),
                2 => Vec3::new(y, 1.0, x),
                3 => Vec3::new(x, -1.0, y),
                4 => Vec3::new(x, y, 1.0),
                _ => Vec3::new(y, x, -1.0),
            };
            v * (10.0 / v.magnitude())
        };
        let mut sewing = Sewing::new(1e-6, true, true, true, false);
        for k in 0..6 * n * n {
            let (side, i, j) = (k / (n * n), k / n % n, k % n);
            // Every corner of the patch gives the four poles next to it: it has the ball's own tangents there.
            let mut poles = vec![Pnt::new(0.0, 0.0, 0.0); 16];
            for (a, b) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let e = 1e-4;
                let (x, y) = (step * (i + a) as f64 - 1.0, step * (j + b) as f64 - 1.0);
                let at = |p: f64, q: f64| place(side, x + p * e, y + q * e);
                let third = step / 3.0 / (2.0 * e);
                let (to_x, to_y) = ([1.0, -1.0][a] * third, [1.0, -1.0][b] * third);
                let along_x = (at(1.0, 0.0) - at(-1.0, 0.0)) * to_x;
                let along_y = (at(0.0, 1.0) - at(0.0, -1.0)) * to_y;
                let twist =
                    (at(1.0, 1.0) - at(1.0, -1.0) - at(-1.0, 1.0) + at(-1.0, -1.0)) * (to_x * to_y);
                // An inner pole in or out turns the patch at both borders.
                let out = [1.0, -1.0, 0.5][k % 3] * (kink / 2.0).to_radians().tan();
                let lift = at(0.0, 0.0) * (0.1 * out * along_x.magnitude());
                let (c, x, y) = (at(0.0, 0.0), 3 * a, 3 * b);
                let (x1, y1) = (1 + a, 1 + b);
                for (x, y, p) in [
                    (x, y, c),
                    (x1, y, c + along_x),
                    (x, y1, c + along_y),
                    (x1, y1, c + along_x + along_y + twist + lift),
                ] {
                    // The same number from every patch that has the pole.
                    let round = |x: f64| (x * 1e6).round() / 1e6;
                    poles[4 * x + y] = Pnt::new(round(p.x()), round(p.y()), round(p.z()));
                }
            }
            let (knots, mults) = ([0.0, 1.0], [4, 4]);
            let patch = BSplineSurface::new(
                &poles, 4, &knots, &knots, &mults, &mults, 3, 3, false, false,
            );
            let patch: HSurface = Arc::new(Surface::BSpline(patch.unwrap()));
            let face = MakeFace::surface(&patch, 1e-7).unwrap();
            sewing
                .add(&face.face_result().unwrap().clone().into())
                .unwrap();
        }
        sewing.perform().unwrap();
        let shells: Vec<Shell> = Explorer::find(sewing.sewed_shape(), ShapeEnum::Shell)
            .map(Shell::from_shape_unchecked)
            .collect();
        let mut solid = MakeSolid::from_shells(&shells).unwrap().solid().clone();
        assert!(orient_closed_solid(&mut solid).unwrap());
        solid.into()
    }

    /// How far the two grown faces of an edge without a rounding are apart, and the two faces of the part.
    fn gaps(g: &Grower) -> (f64, f64) {
        let (mut now, mut was) = (0.0f64, 0.0f64);
        for e in g.edges.iter().filter(|e| !e.is_apart()) {
            for i in 0..=40 {
                let t = e.along(f64::from(i) / 40.0);
                let [a, b] = [0, 1].map(|s| {
                    let q = e.uses[s].at.d0(t).unwrap();
                    let face = e.uses[s].face;
                    [&g.moved_faces[face], &g.faces[face].surface]
                        .map(|on| on.d0(q.x(), q.y()).unwrap())
                });
                now = now.max(a[0].distance(&b[0]));
                was = was.max(a[1].distance(&b[1]));
            }
        }
        (now, was)
    }

    fn count(g: &Grower, meeting: Meeting) -> usize {
        g.edges.iter().filter(|e| e.meeting == meeting).count()
    }

    #[test]
    fn patches_with_flat_kinks_meet_again() {
        for kink in [0.0, 0.1, 1.0, 3.0] {
            let g = Grower::new(&ball(2, kink), 0.3, false).unwrap();
            assert_eq!((g.faces.len(), count(&g, Meeting::Smooth)), (24, 48));
            assert!(kink == 0.0 || g.bends.iter().all(Option::is_some));
            let (now, was) = gaps(&g);
            assert!(was < 1e-12 && now < 1e-8, "{kink}: {was:e} {now:e}");
            assert!(g.stray < 1e-4, "{kink}: {}", g.stray);
            assert!(is_valid(&g.grown(false).unwrap().unwrap().shape).unwrap());
        }
    }

    #[test]
    fn loose_spline_and_its_arc_centres_share_the_cut_plane() {
        let o = Pnt::new(0.0, 0.0, 2.0);
        let plane = occt_geom::Plane::from_pnt_dir(o, occt_gp::Dir::DZ);
        let ends = [Pnt::new(-1.0, 0.0, 1.9999), Pnt::new(1.0, 0.0, 2.0)];
        let poles = vec![ends[0], Pnt::new(0.0, 1.0, 2.0001), ends[1]];
        let spline =
            occt_geom::BSplineCurve::new(poles, vec![0.0, 1.0], vec![3, 3], 2, false).unwrap();
        let original: HCurve = Arc::new(spline.into());
        assert!(in_plane(&original, &plane, 0.00005, ends)
            .unwrap()
            .is_none());
        let (curve, at) = in_plane(&original, &plane, 0.0002, ends).unwrap().unwrap();
        assert_eq!(at[0], Pnt::new(-1.0, 0.0, 2.0));
        assert_eq!(at[1], ends[1]);
        assert_eq!(curve.d0(0.5).unwrap(), Pnt::new(0.0, 0.5, 2.0));
        assert_eq!(original.d0(0.0).unwrap(), ends[0]);
    }

    #[test]
    fn a_patch_that_is_cut_meets_its_neighbours_too() {
        let mut ctx = empty_ctx();
        let mut ctx = ctx.pin_mut();
        let bytes = occt_topo::exact::write(&ball(2, 2.0)).unwrap();
        let ball = [b"DATUM-BREP 2\n".as_slice(), &bytes].concat();
        let ball = ctx.brep_load(&ball, false).unwrap();
        let block = ctx.box3(40.0, 40.0, 10.0).unwrap();
        let block = ctx.translate(block, -20.0, -20.0, -13.0).unwrap();
        let cut = ctx.cut(ball, block).unwrap();
        let g = Grower::new(ctx.shape(cut).unwrap(), 0.3, false).unwrap();
        let (now, was) = gaps(&g);
        assert!(was < 1e-6 && now < 2e-6, "{was:e} {now:e}");
        assert!(count(&g, Meeting::Outer) >= 8 && count(&g, Meeting::Inner) == 0);
        // The patches meet at a flat angle at the corners of the cut as well. The roundings there are what they would be without.
        assert!(g.edges.iter().all(|e| e.is_direct));
        let arcs = || g.corners.iter().flat_map(|c| &c.arcs);
        assert!(arcs().count() > 0 && arcs().all(|a| a.out.is_none()));
        let is_flat = |s: &&HSurface| matches!(***s, Surface::Plane(_));
        assert_eq!(g.moved_faces.iter().filter(is_flat).count(), 1);
        assert!(is_valid(&g.grown(false).unwrap().unwrap().shape).unwrap());
    }

    #[test]
    fn a_border_that_runs_at_another_pace_is_laid_beside_its_edge() {
        let mut g = read(&ball(2, 0.0), 0.0).unwrap();
        let (from, to) = (g.edges[5].from, g.edges[5].to);
        let was = g.edges[5].uses[1].at.clone();
        let ahead = |t: f64| t + 0.05 * (t - from) * (to - t) / (to - from);
        let p = even(from, to, 64);
        let places: Vec<_> = p.iter().map(|t| was.d0(ahead(*t)).unwrap()).collect();
        g.edges[5].uses[1].at = spline_2d(&p, &places).unwrap();
        let off = |g: &Grower| {
            let e = &g.edges[5];
            g.off_edge(e, &e.uses[1].at, 1, 100).unwrap()
        };
        assert!(off(&g) > 0.05);
        g.lay_borders().unwrap();
        assert!(off(&g) <= GAP && g.edges[5].gaps == [false, false]);
        // Where the face is beside its edge no pace closes that: it is a gap, and it is told.
        let aside: Vec<_> = (p.iter())
            .map(|t| was.d0(*t).unwrap())
            .map(|q| occt_gp::Pnt2d::new(q.x() * 0.99 + 0.005, q.y() * 0.99 + 0.005))
            .collect();
        g.edges[5].uses[1].at = spline_2d(&p, &aside).unwrap();
        g.lay_borders().unwrap();
        assert_eq!(g.edges[5].gaps, [false, true]);
    }

    #[test]
    fn what_is_flat() {
        let flat = |by, degrees: f64, outer, exact, shortest| {
            is_flat(by, degrees.to_radians(), outer, exact, shortest)
        };
        let (splines, mixed, exact) = ([false, false], [false, true], [true, true]);
        for (by, most) in [(0.3, 12.8), (0.2, 15.7), (0.01, 15.7), (1.0, 7.0)] {
            assert!(
                flat(by, most, true, splines, 1.0) && !flat(by, most + 0.1, true, splines, 1.0)
            );
        }
        for by in [0.05, 0.3, 1.0] {
            assert!(flat(by, 2.45, true, mixed, 1.0) && !flat(by, 2.55, true, mixed, 1.0));
        }
        // At a short edge a spline face has no room to slide: a rounding, unless that would be too narrow.
        assert!(!flat(0.3, 2.45, true, mixed, 0.1) && flat(0.3, 0.9, true, mixed, 0.01));
        assert!(flat(0.3, 0.9, true, exact, 1.0) && !flat(0.3, 1.0, true, exact, 1.0));
        assert!(flat(0.3, 1.9, false, exact, 1.0) && !flat(0.3, 2.1, false, exact, 1.0));
        assert!(!flat(0.003, 90.0, true, exact, 1.0) && !flat(0.003, 90.0, true, splines, 1.0));
    }

    #[test]
    fn patches_that_meet_at_twelve_degrees_keep_the_distance() {
        // As edges of their own they would have roundings some hundredths of a mm wide.
        let part = ball(1, 10.0);
        let g = Grower::new(&part, 0.3, false).unwrap();
        assert_eq!(count(&g, Meeting::Smooth), 12);
        assert!(is_valid(&g.grown(false).unwrap().unwrap().shape).unwrap());
        let body = Body::new(&part).unwrap();
        let (mut least, mut most) = (f64::INFINITY, 0.0f64);
        for (side, moved) in g.faces.iter().zip(&g.moved_faces) {
            for i in 0..121 {
                let along = |k: i32| f64::from(k) / 10.0;
                let (u, v) = side.place(along(i % 11), along(i / 11));
                let (far, _) = foot(&body, &moved.d0(u, v).unwrap()).unwrap();
                (least, most) = (least.min(far), most.max(far));
            }
        }
        assert!(
            least > 0.3 - 1e-5 && (1e-3..FARTHEST).contains(&(most - 0.3)),
            "{least} {most}"
        );
        let mut ctx = empty_ctx();
        let mut ctx = ctx.pin_mut();
        let bytes = occt_topo::exact::write(&part).unwrap();
        let ball = [b"DATUM-BREP 2\n".as_slice(), &bytes].concat();
        let ball = ctx.brep_load(&ball, false).unwrap();
        let swept = ctx.swept_volume(ball, [0.0, 0.0, 1.0], 40.0, 0.3);
        assert!(ctx.swept_mends(swept.unwrap()).is_empty());
    }

    #[test]
    fn a_kink_that_is_not_flat_is_an_edge() {
        let g = Grower::new(&ball(2, 16.0), 1.0, false).unwrap();
        assert!(count(&g, Meeting::Outer) > 0 && count(&g, Meeting::Inner) > 0);
        // What is flat depends on the distance: the same angle takes a point farther away.
        let g = Grower::new(&ball(2, 16.0), 0.01, false).unwrap();
        assert_eq!(count(&g, Meeting::Smooth), 48);
    }

    /// An upright pyramid with its foot in the plane: these corners, the tip `high` (mm) over the middle. And the volume that
    /// it has grown `by` a distance: for every face that times its size, for every edge a part of a cylinder, for all corners
    /// together a ball.
    fn pyramid(foot: &[[f64; 2]], high: f64, by: f64) -> (Shape, f64) {
        let n = foot.len();
        let mut points: Vec<Pnt> = foot.iter().map(|p| Pnt::new(p[0], p[1], 0.0)).collect();
        points.push(Pnt::new(0.0, 0.0, high));
        let mut faces: Vec<Vec<usize>> = (0..n).map(|i| vec![i, (i + 1) % n, n]).collect();
        faces.push((0..n).rev().collect());
        let normal = |f: &[usize]| {
            let to = |i: usize| Vec3::from_points(&points[f[0]], &points[f[i]]);
            to(1).crossed(&to(2))
        };
        let down = Vec3::new(0.0, 0.0, -1.0);
        let (mut size, mut sides, mut edges) = (0.0, 0.0, 0.0);
        for i in 0..n {
            let (this, next) = (normal(&faces[i]), normal(&faces[(i + 1) % n]));
            sides += this.magnitude() / 2.0;
            size += this.z() / 2.0;
            let j = (i + 1) % n;
            edges += points[i].distance(&points[j]) * turn_between(&this, &down) / 2.0;
            edges += points[j].distance(&points[n]) * turn_between(&this, &next) / 2.0;
        }
        let ball = 4.0 / 3.0 * std::f64::consts::PI * by.powi(3);
        let grown = size * high / 3.0 + (size + sides) * by + edges * by * by + ball;
        (polyhedron(&points, &faces).unwrap(), grown)
    }

    fn even_foot(n: usize) -> Vec<[f64; 2]> {
        let turn = |i: usize| std::f64::consts::TAU * i as f64 / n as f64;
        (0..n)
            .map(|i| [4.0 * turn(i).cos(), 4.0 * turn(i).sin()])
            .collect()
    }

    #[test]
    fn the_rim_of_a_thin_part_has_a_piece_of_a_ball_where_it_turns() {
        // The faces above the rim go on into each other: each corner has two edges between the same two groups.
        let mut feet: Vec<(Vec<[f64; 2]>, f64, f64)> = Vec::new();
        for (n, high, by) in [
            (3, 0.015, 0.3),
            (4, 0.03, 0.3),
            (6, 0.2, 0.08),
            (12, 0.003, 0.3),
        ] {
            feet.push((even_foot(n), high, by));
        }
        // By 159, 80, 42 and 80 degrees.
        feet.push((
            vec![[-4.0, 0.0], [3.0, -1.3], [3.5, 0.0], [3.0, 1.3]],
            0.003,
            0.3,
        ));
        for (foot, high, by) in feet {
            let (part, right) = pyramid(&foot, high, by);
            let g = Grower::new(&part, by, false).unwrap();
            assert_eq!(count(&g, Meeting::Outer), foot.len());
            let arcs: usize = g.corners.iter().map(|c| c.arcs.len()).sum();
            assert_eq!(arcs, 2 * foot.len());
            assert!(g
                .edges
                .iter()
                .all(|e| e.is_direct == (e.meeting != Meeting::Outer)));
            let grown = g.grown(false).unwrap().unwrap().shape;
            assert!(is_valid(&grown).unwrap());
            let off = volume_of(&grown).unwrap() / right - 1.0;
            assert!(off.abs() < 2e-5, "{} corners: {off:e}", foot.len());
        }
    }

    #[test]
    fn a_thin_corner_whose_faces_are_apart_is_not_too_wide() {
        // Two directions lie close together above it and one below: their sum says nothing of where the piece of the ball is.
        for (corners, high) in [(3, 0.1), (4, 0.2), (5, 0.4)] {
            let (part, right) = pyramid(&even_foot(corners), high, 0.3);
            let g = Grower::new(&part, 0.3, false).unwrap();
            assert_eq!(count(&g, Meeting::Outer), 2 * corners);
            let grown = g.grown(false).unwrap().unwrap().shape;
            let off = volume_of(&grown).unwrap() / right - 1.0;
            assert!(
                is_valid(&grown).unwrap() && off.abs() < 1e-7,
                "{corners}: {off:e}"
            );
        }
    }

    #[test]
    fn a_rim_that_hardly_turns_goes_round_in_one_arc() {
        // Half way between two edges the cosine of half the angle is left: 0.55 % of the distance are missing where the rim turns
        // by 12 degrees, and 0.86 % would be by 15. 0.002 mm may be, that is 0.67 %.
        for (corners, arcs) in [(100, 1), (30, 1), (24, 2)] {
            let (part, right) = pyramid(&even_foot(corners), 0.02, 0.3);
            let g = Grower::new(&part, 0.3, false).unwrap();
            let of_rim = |c: &&Corner| !c.arcs.is_empty();
            assert_eq!(g.corners.iter().filter(of_rim).count(), corners);
            assert!(
                (g.corners.iter().filter(of_rim)).all(|c| c.arcs.len() == arcs),
                "{corners}"
            );
            let grown = g.grown(false).unwrap().unwrap().shape;
            let off = volume_of(&grown).unwrap() / right - 1.0;
            assert!(is_valid(&grown).unwrap() && off.abs() < 1e-3, "{off:e}");
        }
    }

    #[test]
    fn flat_angles_that_add_up_at_a_tip_are_edges_there() {
        // Its sides turn by 4.4 degrees from one to the next, and by 8.5 from the way straight up.
        let (part, right) = pyramid(&even_foot(12), 0.6, 0.05);
        let g = Grower::new(&part, 0.05, false).unwrap();
        assert_eq!(count(&g, Meeting::Outer), 24);
        let grown = g.grown(false).unwrap().unwrap().shape;
        let off = volume_of(&grown).unwrap() / right - 1.0;
        assert!(off.abs() < 1e-7, "{off:e}");
        // Half as steep they go one way.
        let (part, _) = pyramid(&even_foot(12), 0.3, 0.05);
        let g = Grower::new(&part, 0.05, false).unwrap();
        assert_eq!(count(&g, Meeting::Outer), 12);
    }

    #[test]
    fn faces_at_a_flat_angle_go_one_way() {
        let turned = |a: f64| Vec3::new(a.sin(), 0.0, a.cos());
        let (a, b) = (turned(-0.03), turned(0.05));
        let way = together([(a, false), (b, false)]).unwrap();
        assert!((way.dot(&a) - 1.0).abs() < 1e-12 && (way.dot(&b) - 1.0).abs() < 1e-12);
        // As far from the distance as an angle of 0.08 says, a fourth of what it is beside an exact face.
        assert!((strays(&way, &[a, b]) - 0.08f64.powi(2) / 8.0).abs() < 1e-6);
        let way = together([(a, true), (b, false)]).unwrap();
        assert!((way - a).magnitude() < 1e-12);
        assert!((strays(&way, &[a, b]) - 0.08f64.powi(2) / 2.0).abs() < 2e-6);
    }

    #[test]
    fn groups_that_go_to_one_place_are_one() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let mut corner = Corner {
            group: [(3, 0), (5, 1), (7, 2)].into(),
            away: vec![up, Vec3::new(1.0, 0.0, 0.0), Vec3::new(1e-5, 0.0, 1.0)],
            strays: vec![0.0; 3],
            arcs: Vec::new(),
        };
        corner.join_close_groups(0.3).unwrap();
        assert_eq!(corner.group, [(3, 0), (5, 1), (7, 0)].into());
        assert_eq!(corner.away.len(), 2);
    }
}
