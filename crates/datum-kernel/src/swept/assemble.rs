//! The moved faces, the roundings between them and the pieces of balls at the corners, joined to one solid.

use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{Circle, Curve, GeomCurve, GeomSurface, HCurve, SphericalSurface, Surface};
use occt_gp::{elslib, Ax2, Ax3, Dir, Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_topo::brep::tool;
use occt_topo::{Builder, Edge, Face, Location, Orientation, Shape, Shell, Vertex, Wire};

use super::grower::{near, Border, Corner, Grower, Meeting, Piece, Tip};
use super::outward::{curve_through, even, spline, Round};
use crate::error::{fail, Answer, Failure};

const B: Builder = Builder;
const FORWARD: Orientation = Orientation::Forward;
const REVERSED: Orientation = Orientation::Reversed;
/// mm: the least tolerance of an edge or a corner here, and that of a face.
const TOLERANCE: f64 = 1e-7;
const FACE_TOLERANCE: f64 = 1e-6;
/// Radians from the equator: up to the second a piece of a ball can go, and up to the first there is no need for another
/// equator.
const FAR_FROM_POLE: f64 = 1.1;
const NEXT_TO_POLE: f64 = 1.45;
/// The border of such a piece goes through so many places of each arc.
const PLACES: usize = 32;

/// An arc round a corner: the corner, and which of its arcs.
type ArcAt = [usize; 2];

fn way(reversed: bool) -> Orientation {
    if reversed {
        REVERSED
    } else {
        FORWARD
    }
}

/// One place per number of `p`.
pub(super) fn spline_2d(p: &[f64], places: &[Pnt2d]) -> Answer<HCurve2d> {
    let rows = places.iter().flat_map(|q| [q.x(), q.y()]).collect();
    let s = spline(p, &[], 2, rows, 3)?;
    let poles = s
        .poles
        .as_chunks()
        .0
        .iter()
        .map(|&[u, v]| Pnt2d::new(u, v))
        .collect();
    Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(
        poles, s.knots, s.mults, 3, false,
    )?)))
}

fn widen(v: &Vertex, p: &Pnt) -> Answer<()> {
    let need = tool::pnt(v).distance(p) * 1.01 + 1e-9;
    if need > tool::tolerance_vertex(v) {
        B.update_vertex_tol(v, need)?;
    }
    Ok(())
}

fn end(e: &Edge, a: &Vertex, b: &Vertex, from: f64, to: f64) -> Answer<()> {
    B.add(e, &a.oriented(FORWARD))?;
    B.add(e, &b.oriented(REVERSED))?;
    Ok(B.range(e, from, to, false)?)
}

/// An arc at one end of a rounding.
struct End {
    arc: Edge,
    /// It runs from the second side of the rounding to the first.
    turned: bool,
}

struct Assembly<'a> {
    grower: &'a Grower,
    shell: Shell,
    /// Per corner of the solid and group of faces there.
    corners: Vec<Vec<Vertex>>,
    /// Per edge: one for both faces, or one for each.
    edges: Vec<Vec<Edge>>,
    arcs: BTreeMap<ArcAt, Edge>,
    /// How the roundings run along each arc: whether forward, seen from outside.
    runs: BTreeMap<ArcAt, Vec<bool>>,
}

impl Grower {
    /// Whether the tips can be moved. That is known before anything else is done.
    pub fn check_tips(&self) -> Answer<()> {
        for t in &self.tips {
            if self.corners[t.corner].away.len() != 1 {
                let place = near(&self.points[t.corner]);
                fail!("several faces end in one point{place}");
            }
            if t.opens {
                self.out_of_tip(t)?;
            }
        }
        Ok(())
    }

    /// The direction out of the solid at a tip that opens.
    fn out_of_tip(&self, t: &Tip) -> Answer<Vec3> {
        let f = &self.faces[t.face];
        let mut middle = Vec3::new(0.0, 0.0, 0.0);
        for i in 0..16 {
            let q = t.at.d0(t.from + (t.to - t.from) * f64::from(i) / 16.0)?;
            middle += f.normal(q.x(), q.y())?;
        }
        // Seen from the tip the face must fall away: an inner tip has no cap.
        let (u, v) = f.place(0.5, 0.5);
        let inwards = Vec3::from_points(&self.points[t.corner], &f.surface.d0(u, v)?);
        if middle.magnitude() < 1e-6 || middle.dot(&inwards) > 0.0 {
            fail!(
                "an inner tip cannot be moved{}",
                near(&self.points[t.corner])
            );
        }
        Ok(middle)
    }

    pub fn assembled(&self) -> Answer<Shape> {
        let mut a = Assembly {
            grower: self,
            shell: B.make_shell(),
            corners: Vec::new(),
            edges: Vec::new(),
            arcs: BTreeMap::new(),
            runs: BTreeMap::new(),
        };
        a.make_corners();
        for i in 0..self.edges.len() {
            occt_parallel::tick();
            a.make_edge(i)?;
        }
        let mut tips = Vec::new();
        for i in 0..self.faces.len() {
            occt_parallel::tick();
            a.make_face(i, &mut tips)?;
        }
        for (tip, edge) in &tips {
            a.make_cap(&self.tips[*tip], edge)?;
        }
        for (i, e) in self.edges.iter().enumerate() {
            occt_parallel::tick();
            if let Some(round) = &self.moved_edges[i].round {
                a.make_round(i, e, round)?;
            }
        }
        a.make_balls()?;
        a.shell.set_closed(true);
        let solid = B.make_solid();
        B.add(&solid, &a.shell)?;
        Ok(solid.into())
    }
}

impl Assembly<'_> {
    fn make_corners(&mut self) {
        let g = self.grower;
        for (p, corner) in g.points.iter().zip(&g.corners) {
            let make = |n: &Vec3| B.make_vertex(&p.translated(&(*n * g.by)), TOLERANCE);
            self.corners.push(corner.away.iter().map(make).collect());
        }
    }

    /// The new corner of a face at corner `v` of the solid.
    fn corner_of(&self, v: usize, face: usize) -> Answer<&Vertex> {
        Ok(&self.corners[v][self.grower.corners[v].group_of(face)?])
    }

    fn make_edge(&mut self, i: usize) -> Answer<()> {
        let (e, moved) = (&self.grower.edges[i], &self.grower.moved_edges[i]);
        let mut edges = Vec::new();
        for side in 0..moved.count() {
            let c = moved.curve(side);
            let [a, b] = e.ends.map(|v| self.corner_of(v, e.uses[side].face));
            let (a, b) = (a?, b?);
            let x = B.make_edge(Some(c.clone()), (moved.loose[side] * 1.05).max(TOLERANCE));
            end(&x, a, b, e.from, e.to)?;
            widen(a, &c.d0(e.from)?)?;
            widen(b, &c.d0(e.to)?)?;
            edges.push(x);
        }
        self.edges.push(edges);
        Ok(())
    }

    /// Puts the edges of the tips that open into `tips`.
    fn make_face(&mut self, i: usize, tips: &mut Vec<(usize, Edge)>) -> Answer<()> {
        let g = self.grower;
        let (f, moved) = (&g.faces[i], &g.moved_faces[i]);
        let is_inside_out = f.sign < 0.0;
        let new = B.make_face(Some(moved.clone()), FACE_TOLERANCE);
        for pieces in &f.wires {
            let wire = B.make_wire();
            for piece in pieces {
                let (edge, side) = match *piece {
                    Piece::Edge(edge, side) => (edge, side),
                    Piece::Tip(tip) => {
                        let edge = self.make_tip(&g.tips[tip], &wire)?;
                        if g.tips[tip].opens {
                            tips.push((tip, edge));
                        }
                        continue;
                    }
                };
                let e = &g.edges[edge];
                let edges = &self.edges[edge];
                let x = &edges[side.min(edges.len() - 1)];
                let (tol, here) = (tool::tolerance_edge(x), Location::default());
                let u = &e.uses[side];
                // The corners say how far the face is from them.
                for (v, t) in e.ends.into_iter().zip([e.from, e.to]) {
                    let q = u.at.d0(t)?;
                    widen(self.corner_of(v, i)?, &moved.d0(q.x(), q.y())?)?;
                }
                if e.uses[0].face == e.uses[1].face {
                    // A seam: its own curve on either side.
                    let forward = usize::from(e.uses[0].reversed != is_inside_out);
                    let [a, b] = [forward, 1 - forward].map(|s| Some(e.uses[s].at.clone()));
                    B.update_edge_pcurves(x, a, b, Some(moved), &here, tol)?;
                } else {
                    B.update_edge_pcurve(x, Some(u.at.clone()), Some(moved), &here, tol)?;
                }
                B.add(&wire, &x.oriented(way(u.reversed != is_inside_out)))?;
            }
            wire.set_closed(true);
            B.add(&new, &wire)?;
        }
        B.add(&self.shell, &new.oriented(way(is_inside_out)))?;
        Ok(())
    }

    fn make_tip(&self, t: &Tip, wire: &Wire) -> Answer<Edge> {
        let moved = &self.grower.moved_faces[t.face];
        let [v] = &self.corners[t.corner][..] else {
            let place = near(&self.grower.points[t.corner]);
            fail!("several faces end in one point{place}");
        };
        let edge = if t.opens {
            let at = |x: f64| -> Answer<Pnt> {
                let q = t.at.d0(x)?;
                Ok(moved.d0(q.x(), q.y())?)
            };
            let p = even(t.from, t.to, 32);
            let points = p.iter().map(|x| at(*x)).collect::<Answer<Vec<_>>>()?;
            let c = curve_through(&p, &[], &points, 3)?;
            let mut off: f64 = 0.0;
            for x in even(t.from, t.to, 100) {
                off = off.max(c.d0(x)?.distance(&at(x)?));
            }
            widen(v, &c.d0(t.from)?)?;
            widen(v, &c.d0(t.to)?)?;
            B.make_edge(Some(c), (off * 1.05).max(TOLERANCE))
        } else {
            let edge = B.make_edge_empty();
            B.degenerated(&edge, true)?;
            edge
        };
        let tol = tool::tolerance_edge(&edge).max(TOLERANCE);
        B.update_edge_pcurve(
            &edge,
            Some(t.at.clone()),
            Some(moved),
            &Location::default(),
            tol,
        )?;
        end(&edge, v, v, t.from, t.to)?;
        let is_inside_out = self.grower.faces[t.face].sign < 0.0;
        B.add(wire, &edge.oriented(way(t.reversed != is_inside_out)))?;
        Ok(edge)
    }

    fn make_cap(&self, t: &Tip, edge: &Edge) -> Answer<()> {
        let g = self.grower;
        let f = &g.faces[t.face];
        let middle = g.out_of_tip(t)?;
        self.make_piece(
            t.corner,
            &[(edge.clone(), t.reversed != (f.sign < 0.0))],
            &[middle],
        )
    }

    /// The arc at end `s` of the rounding along an edge, where it lies on that, and how far (mm) off it is at most. None
    /// where the edge runs out: its two sides meet again there.
    fn make_arc(
        &mut self,
        e: &Border,
        round: &Round,
        s: usize,
    ) -> Answer<Option<(End, HCurve2d, f64)>> {
        let g = self.grower;
        let (v, t) = (e.ends[s], [e.from, e.to][s]);
        let corner = &g.corners[v];
        let Some(at) = e.arcs[s] else {
            return Ok(None);
        };
        let key = [v, at];
        let groups = &corner.arcs[at].groups;
        let turned = corner.group_of(e.uses[0].face)? != groups[0];
        let bow = corner.arcs[at].bow(&corner.away);
        let turn = bow.turn;
        if !self.arcs.contains_key(&key) {
            let (middle, up, from, radius) = bow.circle();
            let plane = Ax2::new(
                g.points[v].translated(&(middle * g.by)),
                Dir::from_vec(up)?,
                Dir::from_vec(from)?,
            )?;
            let circle = Circle::new(plane, g.by * radius)?;
            let circle: HCurve = Arc::new(Curve::Circle(circle));
            let x = B.make_edge(Some(circle), 2e-6);
            let [a, b] = groups.map(|group| &self.corners[v][group]);
            end(&x, a, b, 0.0, turn)?;
            self.arcs.insert(key, x);
        }
        let Some(arc) = self.arcs.get(&key).cloned() else {
            return Ok(None);
        };
        // On the rounding the arc is the straight line across its end.
        let place = |w: f64| {
            let x = round.pace(w, turn);
            round.on(t, if turned { 1.0 - x } else { x })
        };
        let line = if round.is_rational {
            let p = even(0.0, turn, 32);
            let places: Vec<Pnt2d> = p.iter().map(|x| place(x / turn)).collect();
            spline_2d(&p, &places)?
        } else {
            let poles = vec![place(0.0), place(1.0)];
            Arc::new(Curve2d::BSpline(BSplineCurve2d::new(
                poles,
                vec![0.0, turn],
                vec![2, 2],
                1,
                false,
            )?))
        };
        let mut off: f64 = 0.0;
        for i in 0..=100 {
            let w = f64::from(i) / 100.0;
            let x = g.points[v].translated(&(bow.at(w) * g.by));
            let q = line.d0(turn * w)?;
            off = off.max(x.distance(&round.surface.d0(q.x(), q.y())?));
        }
        for k in *groups {
            if tool::tolerance_vertex(&self.corners[v][k]) < off * 1.05 {
                B.update_vertex_tol(&self.corners[v][k], off * 1.05)?;
            }
        }
        Ok(Some((End { arc, turned }, line, off)))
    }

    /// The rounding along the outer edge `i`, and between two that follow each other the arc they share.
    fn make_round(&mut self, i: usize, e: &Border, round: &Round) -> Answer<()> {
        let here = Location::default();
        let on = Some(&round.surface);
        // On the rounding, seen from outside.
        let mirrored = round.along.crossed(&round.across) < 0.0;
        let start = self.make_arc(e, round, 0)?;
        if let Some((end, line, off)) = &start {
            let tol = tool::tolerance_edge(&end.arc).max(off * 1.05);
            B.update_edge_pcurve(&end.arc, Some(line.clone()), on, &here, tol)?;
        }
        let stop = self.make_arc(e, round, 1)?;
        if let Some((end, line, off)) = &stop {
            let tol = tool::tolerance_edge(&end.arc).max(off * 1.05);
            match &start {
                Some((other, across, _)) if other.arc.is_same(&end.arc) => {
                    // The edge is a ring: the rounding meets itself, on either side of the one arc.
                    let (a, b) = if end.turned == mirrored {
                        (line, across)
                    } else {
                        (across, line)
                    };
                    B.update_edge_pcurves(
                        &end.arc,
                        Some(a.clone()),
                        Some(b.clone()),
                        on,
                        &here,
                        tol,
                    )?;
                }
                _ => B.update_edge_pcurve(&end.arc, Some(line.clone()), on, &here, tol)?,
            }
        }
        let straight = |from: Pnt2d, along: &Vec2d| -> Answer<HCurve2d> {
            Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                from,
                Dir2d::from_vec(along)?,
            ))))
        };
        let edges = &self.edges[i];
        for (side, x) in edges.iter().enumerate() {
            let line = straight(round.on(0.0, side as f64), &round.along)?;
            B.update_edge_pcurve(x, Some(line), on, &here, tool::tolerance_edge(x))?;
        }
        let wire = B.make_wire();
        B.add(&wire, &edges[0].oriented(FORWARD))?;
        for (s, end_here) in [(1, &stop), (0, &start)] {
            if let Some((end, ..)) = end_here {
                B.add(&wire, &end.arc.oriented(way((s == 1) == end.turned)))?;
            } else {
                let p = self.corner_of(e.ends[s], e.uses[0].face)?;
                let point = B.make_edge_empty();
                let line = straight(round.on([e.from, e.to][s], 0.0), &round.across)?;
                B.update_edge_pcurve(&point, Some(line), on, &here, TOLERANCE)?;
                end(&point, p, p, 0.0, round.across.magnitude())?;
                B.degenerated(&point, true)?;
                B.add(&wire, &point.oriented(way(s == 0)))?;
            }
            if s == 1 {
                B.add(&wire, &edges[1].oriented(REVERSED))?;
            }
        }
        wire.set_closed(true);
        // Its first side borders the first face, so it runs against that one's border.
        let back = !e.uses[0].reversed;
        let new = B.make_face(on.cloned(), FACE_TOLERANCE);
        let outline = if mirrored { wire.reversed() } else { wire };
        B.add(&new, &outline)?;
        B.add(&self.shell, &new.oriented(way(back != mirrored)))?;
        for (s, end) in [(0, &start), (1, &stop)] {
            if let (Some((end, ..)), Some(at)) = (end, e.arcs[s]) {
                let runs = self.runs.entry([e.ends[s], at]).or_default();
                runs.push(((s == 1) != end.turned) != back);
            }
        }
        Ok(())
    }

    /// Where three or more roundings meet, or two that turn from one to the other, a piece of a ball closes the corner.
    fn make_balls(&self) -> Answer<()> {
        let g = self.grower;
        let mut open: BTreeMap<usize, Vec<(ArcAt, bool)>> = BTreeMap::new();
        for (key, runs) in &self.runs {
            if let [runs] = runs[..] {
                open.entry(key[0]).or_default().push((*key, runs));
            }
        }
        let mut is_inner = vec![false; g.points.len()];
        for e in g.edges.iter().filter(|e| e.meeting == Meeting::Inner) {
            e.ends.iter().for_each(|v| is_inner[*v] = true);
        }
        for (v, arcs) in open {
            match self.make_ball(v, arcs) {
                // At an inner edge they end inside the grown part.
                Err(Failure::Said(_)) if is_inner[v] => {}
                done => done?,
            }
        }
        Ok(())
    }

    /// The pieces of the ball round corner `v` inside these arcs, which each have a rounding on one side only.
    fn make_ball(&self, v: usize, mut left: Vec<(ArcAt, bool)>) -> Answer<()> {
        let Corner { away, arcs, .. } = &self.grower.corners[v];
        let place = near(&self.grower.points[v]);
        let open = format!("the roundings round a corner do not close{place}");
        while let Some((mut key, runs)) = left.pop() {
            // The piece runs along each arc against the rounding.
            let mut forward = !runs;
            let start = |key: &ArcAt, forward: bool| arcs[key[1]].groups[usize::from(!forward)];
            let first = start(&key, forward);
            let none = Vec3::new(0.0, 0.0, 0.0);
            let [mut of_ends, mut of_arcs] = [none; 2];
            let mut border = Vec::new();
            loop {
                occt_parallel::tick();
                let Some(arc) = self.arcs.get(&key) else {
                    fail!("{open}")
                };
                border.push((arc.clone(), forward));
                let arc = &arcs[key[1]];
                of_ends += away[arc.groups[0]] + away[arc.groups[1]];
                of_arcs += arc.bow(away).at(0.5);
                let to = start(&key, !forward);
                if to == first {
                    break;
                }
                let Some(next) = left.iter().position(|(key, runs)| start(key, !runs) == to) else {
                    fail!("{open}");
                };
                let (next, runs) = left.remove(next);
                (key, forward) = (next, !runs);
            }
            // Where the piece is: the ends of two arcs lie to either side of it, and say nothing of that. Nor do those of more
            // always, where they lie nearly back to back.
            let mut middles = if border.len() > 2 {
                vec![of_ends, of_arcs]
            } else {
                vec![of_arcs]
            };
            middles.retain(|m| m.magnitude() >= 1e-6);
            if border.len() < 2 || middles.is_empty() {
                fail!("{open}");
            }
            self.make_piece(v, &border, &middles)?;
        }
        Ok(())
    }

    /// The piece of the ball round corner `v` inside a border of edges on it, each forward or not. It lies about one of the
    /// `middles`.
    fn make_piece(&self, v: usize, border: &[(Edge, bool)], middles: &[Vec3]) -> Answer<()> {
        let g = self.grower;
        // The poles and the seam of the ball lie far from the piece. One between two arcs reaches a quarter round the ball
        // either way: that has to be along the equator.
        let mut best: Option<(f64, SphericalSurface)> = None;
        'found: for middle in middles {
            let x = Dir::from_vec(-*middle)?;
            let any = if x.z().abs() < 0.9 {
                Vec3::new(0.0, 0.0, 1.0)
            } else {
                Vec3::new(1.0, 0.0, 0.0)
            };
            for beside in [any, farthest_from(middle, &g.points[v], border)?] {
                let z = Dir::from_vec(beside.crossed(&Vec3::from_dir(&x)))?;
                let ball = SphericalSurface::new(Ax3::new(g.points[v], z, x)?, g.by)?;
                let high = highest(&ball, border)?;
                if best.as_ref().is_none_or(|(least, _)| high < *least) {
                    best = Some((high, ball));
                }
                if high < FAR_FROM_POLE {
                    break 'found;
                }
            }
        }
        let Some((_, ball)) = best.filter(|(high, _)| *high <= NEXT_TO_POLE) else {
            fail!("a corner is too wide to be rounded{}", near(&g.points[v]));
        };
        let lines = (border.iter())
            .map(|(edge, _)| line_on(&ball, edge))
            .collect::<Answer<Vec<_>>>()?;
        let surface = Arc::new(Surface::Sphere(ball));
        let (here, wire) = (Location::default(), B.make_wire());
        for ((edge, forward), (line, off)) in border.iter().zip(lines) {
            let tol = tool::tolerance_edge(edge).max(off * 1.05);
            B.update_edge_pcurve(edge, Some(line), Some(&surface), &here, tol)?;
            B.add(&wire, &edge.oriented(way(!forward)))?;
        }
        wire.set_closed(true);
        let new: Face = B.make_face(Some(surface), FACE_TOLERANCE);
        B.add(&new, &wire)?;
        B.add(&self.shell, &new)?;
        Ok(())
    }
}

/// The way from the corner to the place of the border that turns farthest from `middle`.
fn farthest_from(middle: &Vec3, corner: &Pnt, border: &[(Edge, bool)]) -> Answer<Vec3> {
    let mut out = (f64::INFINITY, *middle);
    for (edge, _) in border {
        let (Some(c), a, b) = tool::curve_transformed(edge)? else {
            fail!("an edge has no curve");
        };
        for t in even(a, b, 4) {
            let way = Vec3::from_points(corner, &c.d0(t)?);
            let ahead = way.dot(middle);
            if ahead < out.0 {
                out = (ahead, way);
            }
        }
    }
    Ok(out.1)
}

/// How far (radians) from the equator the border goes. As far as can be where it comes near the seam.
fn highest(ball: &SphericalSurface, border: &[(Edge, bool)]) -> Answer<f64> {
    let mut high: f64 = 0.0;
    for (edge, _) in border {
        let (Some(c), a, b) = tool::curve_transformed(edge)? else {
            fail!("an edge has no curve");
        };
        for t in even(a, b, PLACES) {
            let (u, w) = elslib::sphere_parameters(ball.position(), ball.radius(), &c.d0(t)?);
            high = if (0.1..=6.18).contains(&u) {
                high.max(w.abs())
            } else {
                FRAC_PI_2
            };
        }
    }
    Ok(high)
}

/// The edge as a curve on the ball, and how far (mm) it is off it.
fn line_on(ball: &SphericalSurface, edge: &Edge) -> Answer<(HCurve2d, f64)> {
    let (Some(c), a, b) = tool::curve_transformed(edge)? else {
        fail!("an edge has no curve");
    };
    let p = even(a, b, PLACES);
    let mut places = Vec::new();
    for t in &p {
        let (u, w) = elslib::sphere_parameters(ball.position(), ball.radius(), &c.d0(*t)?);
        places.push(Pnt2d::new(u, w));
    }
    let line = spline_2d(&p, &places)?;
    let mut off: f64 = 0.0;
    for t in even(a, b, 4 * PLACES) {
        let q = line.d0(t)?;
        off = off.max(ball.d0(q.x(), q.y())?.distance(&c.d0(t)?));
    }
    Ok((line, off))
}
