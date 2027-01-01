//! Faces, walls and their edges, each edge shared by its two faces.
//!
//! A region of the map is a face on the surface that is seen there, and a chain with a height is a wall. Both get their
//! borders from the chains, and from upright edges where two of them end above each other.

mod upright;
mod vertices;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{GeomCurve, GeomSurface, HCurve, HSurface, Line};
use occt_gp::{Dir, Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_topo::brep::tool;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedMapOfShape, Location, Orientation,
    Shape, ShapeEnum, Shell,
};

use self::upright::upright_on;
use self::vertices::Corners;
use super::fit::{foot, raised};
use super::table::Groups;
use super::{only, wrong, wrong_at, Fitted, Kind, Life, Step, Stop, Surf, Sweep, Vec2, WallKind};

impl Sweep {
    /// Whether the curve that [`Self::curve_of`] gives is the upper border of the chain.
    fn is_upper(&self, c: usize, m: usize, left: bool) -> bool {
        let q = &self.chains[c];
        match q.kind {
            Kind::Shared => false,
            Kind::Outline => m == 1,
            Kind::Wall => (m == 0) != (left == q.inside_left),
        }
    }
    /// The curve of chain `c` as the border of what lies left (or right) of it, seen in direction `m`.
    pub fn curve_of(&self, c: usize, m: usize, left: bool) -> &Fitted {
        if self.is_upper(c, m, left) {
            &self.chains[c].hi
        } else {
            &self.chains[c].lo
        }
    }
    /// Which of the curves on surfaces of [`Self::curve_of`] is on the face.
    pub fn pc_index(&self, c: usize, left: bool) -> usize {
        usize::from(self.chains[c].kind == Kind::Shared && !left)
    }

    /// How far (mm) a border of the result is above its place on the solid.
    fn shift(&self, c: usize, upper: bool) -> f64 {
        let q = &self.chains[c];
        let above = if q.kind == Kind::Outline {
            upper
        } else {
            q.m == 1
        };
        if above {
            self.travel
        } else {
            0.0
        }
    }

    /// The solid inside the chains, with a face for each of their loops and a wall for each step between two of them. What
    /// cannot be made is left out, and `unmade` says why: then the check finds what is wrong elsewhere as well.
    pub fn make_solid(&mut self) -> Step<Shape> {
        let (solid, unmade) = self.solid_and_gaps()?;
        self.unmade = unmade;
        Ok(solid)
    }

    fn solid_and_gaps(&self) -> Step<(Shape, Vec<Stop>)> {
        let mut unmade = Vec::new();
        let mut note = |made: Step| match made {
            Err(stop @ Stop::Wrong(..)) => {
                unmade.push(stop);
                Ok(())
            }
            made => made,
        };
        let mut maker = Maker {
            sweep: self,
            corners: self.corners()?,
            edges: Vec::with_capacity(self.chains.len()),
            uprights: BTreeMap::new(),
            faces: Vec::new(),
        };
        for c in 0..self.chains.len() {
            note(maker.border_edges(c))?;
        }
        for m in 0..2 {
            let mut regions: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for (i, &r) in self.loop_region[m].iter().enumerate() {
                regions.entry(r).or_default().push(i);
            }
            let mut bounds = Vec::new();
            for loops in regions.into_values() {
                bounds.extend(self.faces_of(m, loops)?);
            }
            for loops in bounds {
                note(maker.seen_face(m, &loops))?;
            }
        }
        for (c, chain) in self.chains.iter().enumerate() {
            if self.life[c] == Life::Alive && chain.kind != Kind::Shared {
                let made = maker.wall_face(c);
                note(made.map_err(|stop| self.at_chain(stop, chain)))?;
            }
        }
        maker.widen_corners()?;
        Ok((solids(&maker.faces)?, unmade))
    }

    /// The loops of one region of direction `m`, as the faces they bound: mostly one, but a wall that was joined to the
    /// crossing beside it can cut a region in two. A face has one loop round it, and its holes.
    fn faces_of(&self, m: usize, ids: Vec<usize>) -> Step<Vec<Vec<usize>>> {
        if ids.len() < 2 {
            return Ok(vec![ids]);
        }
        let lines: Vec<Vec<Vec2>> = ids
            .iter()
            .map(|&i| self.seen_line(&self.loops[m][i]))
            .collect();
        let areas: Vec<f64> = ids
            .iter()
            .zip(&lines)
            .map(|(&i, line)| {
                // A slit is walked along both its sides: it has no area, whatever the sum says.
                let mut times: BTreeMap<usize, usize> = BTreeMap::new();
                for q in &self.loops[m][i] {
                    *times.entry(q / 2).or_insert(0) += 1;
                }
                if times.values().all(|&n| n == 2) {
                    0.0
                } else {
                    area(line)
                }
            })
            .collect();
        let outer: Vec<usize> = (0..ids.len()).filter(|&i| areas[i] > 0.0).collect();
        if outer.len() < 2 {
            return Ok(vec![ids]);
        }
        let mut r: Vec<Vec<usize>> = outer.iter().map(|&i| vec![ids[i]]).collect();
        for i in (0..ids.len()).filter(|i| !outer.contains(i)) {
            let line = &lines[i];
            let Some(&p) = line.get(line.len() / 2) else {
                continue;
            };
            let mut round: Option<usize> = None; // the smallest one round it
            for (k, &o) in outer.iter().enumerate() {
                let smaller = round.is_none_or(|r| areas[o] < areas[outer[r]]);
                if smaller && is_inside(&lines[o], p) {
                    round = Some(k);
                }
            }
            match round {
                Some(k) => r[k].push(ids[i]),
                None => wrong_at!(p, only(m), "a hole of a face lies outside it"),
            }
        }
        Ok(r)
    }

    fn seen_line(&self, half_chains: &[usize]) -> Vec<Vec2> {
        let mut line = Vec::with_capacity(16 * half_chains.len());
        for &q in half_chains {
            let c = &self.chains[q / 2];
            let (a, b) = if q & 1 == 1 {
                (c.tb, c.ta)
            } else {
                (c.ta, c.tb)
            };
            line.extend((0..16).map(|j| self.curve_xy(c.curve, a + (b - a) * f64::from(j) / 16.0)));
        }
        line
    }
}

/// Below 0 where the polygon runs clockwise.
fn area(line: &[Vec2]) -> f64 {
    let Some(o) = line.first() else {
        return 0.0;
    };
    let next = line.iter().cycle().skip(1);
    let parts = line
        .iter()
        .zip(next)
        .map(|(p, n)| ((p[0] - o[0]) * (n[1] - o[1]) - (n[0] - o[0]) * (p[1] - o[1])) / 2.0);
    parts.sum()
}

fn is_inside(line: &[Vec2], p: Vec2) -> bool {
    let next = line.iter().cycle().skip(1);
    let crossed = line.iter().zip(next).filter(|(a, b)| {
        (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1])
    });
    crossed.count() % 2 == 1
}

struct Upright {
    edge: Edge,
    /// Whether the first face that has it goes along it one way or the other, as [`Maker::upright`] is told, and whether the
    /// second one has come.
    way: bool,
    shared: bool,
}

struct Maker<'a> {
    sweep: &'a Sweep,
    corners: Corners,
    /// Per chain: the edges on its lower and on its upper border.
    edges: Vec<[Option<Edge>; 2]>,
    /// By the corners at their ends.
    uprights: BTreeMap<(usize, usize), Vec<Upright>>,
    faces: Vec<Face>,
}

/// A border of a seen face, as its loop goes along it.
struct Use {
    edge: Edge,
    forward: bool,
    /// Its ends on the surface, and the corners there.
    a: Pnt2d,
    b: Pnt2d,
    from: usize,
    to: usize,
    /// The point of the map where it ends.
    node: usize,
}

struct Seen<'a> {
    s: &'a Surf,
    /// The surface in its place in the result.
    on: HSurface,
    m: usize,
    /// How far (mm) that is above the solid.
    up: f64,
    /// Whether its wires run against the direction of the map.
    rev: bool,
    /// The curves of the upright edges on it, by the address of the edge, and which way they were first gone along.
    along: BTreeMap<usize, (HCurve2d, bool)>,
}

impl Seen<'_> {
    fn on_solid(&self, p: &Pnt) -> Pnt {
        Pnt::new(p.x(), p.y(), p.z() - self.up)
    }

    /// The place at height `z` of the result, on the way from `a` to `b` or beside it. `line` is any point of the upright
    /// line that is gone along.
    fn at_height(&self, (a, b): (Pnt2d, Pnt2d), z: f64, line: &Pnt, upwards: bool) -> Pnt2d {
        if self.s.plane {
            return a;
        }
        let way = |f: f64| Pnt2d::from_xy(a.xy() + (b.xy() - a.xy()) * f);
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..50 {
            let f = (lo + hi) / 2.0;
            if (self.s.at(way(f)).z() + self.up < z) == upwards {
                lo = f;
            } else {
                hi = f;
            }
        }
        let w = way((lo + hi) / 2.0);
        let to = Pnt::new(line.x(), line.y(), z - self.up);
        let off = self.s.at(w).distance(&to);
        if off > 2e-5 {
            let (x, y) = foot(self.s, to, (w.x(), w.y()));
            let beside = Pnt2d::new(x, y);
            if self.s.at(beside).distance(&to) < off {
                return beside;
            }
        }
        w
    }
}

fn turned(e: &Edge, forward: bool) -> Edge {
    e.oriented(if forward {
        Orientation::Forward
    } else {
        Orientation::Reversed
    })
}

/// How far (mm) the way straight on from one place of a face to another leaves the corner that both are in, if the border
/// has to go along it. `corner`: where it is, and how wide.
///
/// Where the face folds over, that way goes round the fold and leaves the corner by more than the two places are apart. So
/// it can be as far as the borders of one corner can be from each other (`most`). But then it is only gone where the border
/// is open without it: along two borders that merely stop short of each other it would go to and fro.
fn way_in_corner(s: &Surf, ends: [Pnt2d; 2], corner: (Pnt, f64), most: f64) -> Option<f64> {
    let [a, b] = ends;
    let farthest = |from: &Pnt, steps: u32| {
        let far = (0..=steps).map(|i| {
            let w = f64::from(i) / f64::from(steps);
            from.distance(&s.at(Pnt2d::from_xy(a.xy() * (1.0 - w) + b.xy() * w)))
        });
        far.fold(0.0, f64::max)
    };
    let far = farthest(&s.at(a), 4);
    let wide = ends.map(|q| corner.0.distance(&s.at(q)));
    let wide = wide.into_iter().fold(corner.1, f64::max);
    let is_in = far < 1e-3 || (far < most && is_open(s, ends, wide));
    is_in.then(|| farthest(&corner.0, 16))
}

/// Whether the kernel takes a border for open that goes on from one place of a face to another in a corner this wide (mm):
/// they are more than a hundredth of the surface apart, and more than the corner is wide there.
fn is_open(s: &Surf, [a, b]: [Pnt2d; 2], wide: f64) -> bool {
    let (u, v) = ((a.x() - b.x()).abs(), (a.y() - b.y()).abs());
    if u < 0.01 * (s.su1 - s.su0) && v < 0.01 * (s.sv1 - s.sv0) {
        return false;
    }
    let d = s.d1((a.x() + b.x()) / 2.0, (a.y() + b.y()) / 2.0);
    // The kernel does not ask a surface that stands still there.
    let speeds = [d.d1u, d.d1v].map(|d| d.magnitude()).into_iter();
    let room = speeds.filter(|x| *x > 1e-7).map(|x| wide / x);
    u.max(v) >= 2.0 * room.fold(0.0, f64::max)
}

fn add_wire(f: &Face, edges: &[Edge]) -> Step {
    let w = Builder.make_wire();
    for e in edges {
        Builder.add(&w, e)?;
    }
    w.set_closed(true);
    Builder.add(f, &w)?;
    Ok(())
}

impl Maker<'_> {
    fn edge(
        &self,
        c: HCurve,
        (t0, t1): (f64, f64),
        (a, b): (usize, usize),
        tol: f64,
    ) -> Step<Edge> {
        let e = Builder.make_edge(Some(c), f64::max(1e-7, tol));
        Builder.add(&e, &self.corners.vertex[a].oriented(Orientation::Forward))?;
        Builder.add(&e, &self.corners.vertex[b].oriented(Orientation::Reversed))?;
        Builder.range(&e, t0, t1, false)?;
        Ok(e)
    }

    fn border_edges(&mut self, c: usize) -> Step {
        occt_parallel::tick();
        self.edges.push([None, None]);
        let sweep = self.sweep;
        let chain = &sweep.chains[c];
        if sweep.life[c] != Life::Alive {
            return Ok(());
        }
        let borders = if chain.kind == Kind::Shared { 1 } else { 2 };
        for border in 0..borders {
            let edge = self.border_edge(c, border == 1);
            self.edges[c][border] = edge.map_err(|stop| sweep.at_chain(stop, chain))?;
        }
        Ok(())
    }

    /// None where the border has no length.
    fn border_edge(&self, c: usize, upper: bool) -> Step<Option<Edge>> {
        let sweep = self.sweep;
        let chain = &sweep.chains[c];
        let g = if upper { &chain.hi } else { &chain.lo };
        let Some(line) = &g.c else {
            return Ok(None);
        };
        let up = sweep.shift(c, upper);
        let line = if up == 0.0 {
            line.clone()
        } else {
            let mut line = line.copy();
            line.translate(&Vec3::new(0.0, 0.0, up))?;
            Arc::new(line)
        };
        let mut tol = g.dev * 1.5;
        let k = &sweep.curves[chain.curve];
        if !k.fold {
            tol = f64::max(tol, tool::tolerance_edge(&sweep.edges[k.edge].e));
        }
        let ends = (self.corners.at(c, upper, 0)?, self.corners.at(c, upper, 1)?);
        self.edge(line, (g.t0, g.t1), ends, tol).map(Some)
    }

    fn made(&self, c: usize, upper: bool) -> Step<Edge> {
        match &self.edges[c][usize::from(upper)] {
            Some(e) => Ok(e.clone()),
            None => wrong!("a border has no edge"),
        }
    }

    /// The edge from corner `a` up to corner `b`, for a face that goes along it one `way` or the other: that of the face on
    /// its other side, if there is one already.
    fn upright(&mut self, a: usize, b: usize, way: bool) -> Step<Edge> {
        let made = self.uprights.entry((a, b)).or_default();
        if let Some(u) = made.iter_mut().find(|u| !u.shared && u.way != way) {
            u.shared = true;
            return Ok(u.edge.clone());
        }
        let (p, q) = (self.corners.point[a], self.corners.point[b]);
        let line = Line::from_pnt_dir(p, Dir::from_vec(Vec3::from_points(&p, &q))?);
        let edge = self.edge(Arc::new(line.into()), (0.0, p.distance(&q)), (a, b), 1e-7)?;
        let upright = Upright {
            edge: edge.clone(),
            way,
            shared: false,
        };
        self.uprights.entry((a, b)).or_default().push(upright);
        Ok(edge)
    }

    /// The corners over point `node` of the map from `from` on to `to`, and whether that is upwards.
    fn way(&self, node: usize, from: usize, to: usize) -> Option<(Vec<usize>, bool)> {
        let over = &self.corners.over[node];
        let at = |v: usize| over.iter().position(|&o| o == v);
        let (i, j) = (at(from)?, at(to)?);
        Some(if i < j {
            (over[i..=j].to_vec(), true)
        } else {
            (over[j..=i].iter().rev().copied().collect(), false)
        })
    }

    /// The face that is seen inside of these loops, in its place in the result.
    fn seen_face(&mut self, m: usize, loops: &[usize]) -> Step {
        let sweep = self.sweep;
        let Some(&first) = loops.first().and_then(|&i| sweep.loops[m][i].first()) else {
            wrong!("a region without a border has a face");
        };
        let Some(hit) = sweep.left_end(first, m).h else {
            let p = sweep.node_xy[sweep.node_of(sweep.from(first))];
            wrong_at!(p, only(m), "a region without a face has a border");
        };
        let s = &sweep.faces[hit.face];
        let up = if m == 1 { sweep.travel } else { 0.0 };
        let on = raised(&s.s, up)?;
        let mut f = Builder.make_face(Some(on.clone()), tool::tolerance_face(&s.face));
        let rev = (s.sign < 0.0) == (m == 1);
        let mut seen = Seen {
            s,
            on,
            m,
            up,
            rev,
            along: BTreeMap::new(),
        };
        let own: BTreeSet<usize> = (loops.iter())
            .flat_map(|&i| sweep.loops[m][i].iter().copied())
            .collect();
        for &i in loops {
            occt_parallel::tick();
            let uses = self.uses(&seen, &sweep.loops[m][i], &own)?;
            let mut edges: Vec<Edge> = Vec::with_capacity(uses.len());
            for (this, next) in uses.iter().zip(uses.iter().cycle().skip(1)) {
                edges.push(turned(&this.edge, this.forward != rev));
                let at_corner = |stop: Stop| stop.seen_at(sweep.node_xy[this.node], only(m));
                if this.to != next.from {
                    let climbed = self.climb(&mut seen, this, next, &mut edges);
                    climbed.map_err(at_corner)?;
                } else if !s.plane {
                    edges.extend(self.pole(&seen, this, next).map_err(at_corner)?);
                }
            }
            if rev {
                edges.reverse();
            }
            add_wire(&f, &edges)?;
        }
        if s.sign < 0.0 {
            f.set_orientation(Orientation::Reversed);
        }
        self.faces.push(f);
        Ok(())
    }

    /// The edges along a loop, each with its curve on the face. `own`: the half chains of all its loops.
    fn uses(&self, seen: &Seen, half_chains: &[usize], own: &BTreeSet<usize>) -> Step<Vec<Use>> {
        let sweep = self.sweep;
        let m = seen.m;
        let mut r = Vec::with_capacity(half_chains.len());
        for &q in half_chains {
            let (c, left) = (q / 2, q & 1 == 0);
            let chain = &sweep.chains[c];
            let at_chain = |stop| sweep.at_chain(stop, chain);
            let (g, upper) = (sweep.curve_of(c, m, left), sweep.is_upper(c, m, left));
            let i = sweep.pc_index(c, left);
            let (Some(&qa), Some(&qb)) = (g.qa.get(i), g.qb.get(i)) else {
                let p = sweep.node_xy[sweep.node_of(sweep.from(q))];
                wrong_at!(p, only(m), "a border has no place on its face");
            };
            if g.c.is_none() {
                continue; // It has no length.
            }
            let edge = self.made(c, upper).map_err(at_chain)?;
            let flat = |i: usize| g.pc.get(i).cloned().flatten();
            if let Some(line) = flat(i).filter(|_| !seen.s.plane) {
                // Its two sides can be one region and still two faces, where the line cuts it.
                let twice = chain.kind == Kind::Shared && own.contains(&(q ^ 1));
                let tol = tool::tolerance_edge(&edge);
                let (on, here) = (Some(&seen.on), Location::default());
                if !twice {
                    Builder.update_edge_pcurve(&edge, Some(line), on, &here, tol)?;
                } else if left {
                    let (a, b) = if seen.rev {
                        (flat(1), flat(0))
                    } else {
                        (flat(0), flat(1))
                    };
                    Builder.update_edge_pcurves(&edge, a, b, on, &here, tol)?;
                }
            }
            let corner = |last: bool| {
                let at = self.corners.at(c, upper, usize::from(last == left));
                at.map_err(at_chain)
            };
            r.push(Use {
                edge,
                forward: left,
                a: if left { qa } else { qb },
                b: if left { qb } else { qa },
                from: corner(false)?,
                to: corner(true)?,
                node: sweep.node_of(if left { chain.vb } else { chain.va }),
            });
        }
        Ok(r)
    }

    /// Two borders of a face end above each other: go up or down along the surface.
    fn climb(&mut self, seen: &mut Seen, this: &Use, next: &Use, edges: &mut Vec<Edge>) -> Step {
        let Some((way, upwards)) = self.way(this.node, this.to, next.from) else {
            let p = seen.s.at(this.b);
            wrong_at!(
                [p.x(), p.y()],
                only(seen.m),
                "a face's border does not close"
            );
        };
        let line = self.corners.point[this.to];
        let ends = (this.b, next.a);
        let mut before = this.b;
        for w in way.windows(2) {
            let (low, high) = if upwards { (w[0], w[1]) } else { (w[1], w[0]) };
            let e = self.upright(low, high, upwards == (seen.m == 1))?;
            let after = if w[1] == next.from {
                next.a
            } else {
                seen.at_height(ends, self.corners.point[w[1]].z(), &line, upwards)
            };
            if !seen.s.plane {
                let flat = if upwards {
                    (before, after)
                } else {
                    (after, before)
                };
                let (p, q) = (self.corners.point[low], self.corners.point[high]);
                lay_upright(seen, &e, (p, q), flat, upwards != seen.rev)?;
            }
            edges.push(turned(&e, upwards != seen.rev));
            before = after;
        }
        Ok(())
    }

    /// Two borders of a face end in one corner, but apart on its surface: at a pole or an apex, or a place so near one that
    /// the two became one corner. Without an edge for it the border is open in the face's own parameters, and the kernel
    /// takes the face for all of its surface. Or a grown face folds over, and the short stretches between two of its sheets
    /// became one corner.
    fn pole(&self, seen: &Seen, this: &Use, next: &Use) -> Step<Option<Edge>> {
        let s = seen.s;
        if this.b.distance(&next.a) <= 1e-3 * f64::max(s.u1 - s.u0, s.v1 - s.v0) {
            return Ok(None);
        }
        let most = 2e-3;
        let v = top_exp::last_vertex(&turned(&this.edge, this.forward), true);
        let corner = (seen.on_solid(&tool::pnt(&v)), tool::tolerance_vertex(&v));
        if let Some(far) = way_in_corner(s, [this.b, next.a], corner, most) {
            let (a, b) = if seen.rev {
                (next.a, this.b)
            } else {
                (this.b, next.a)
            };
            let d = Vec2d::from_points(&a, &b);
            let line = Arc::new(Curve2d::from(Line2d::from_pnt_dir(a, Dir2d::from_vec(&d)?)));
            let e = Builder.make_edge_empty();
            let here = Location::default();
            Builder.update_edge_pcurve(&e, Some(line), Some(&seen.on), &here, far + 1e-7)?;
            Builder.add(&e, &v.oriented(Orientation::Forward))?;
            Builder.add(&e, &v.oriented(Orientation::Reversed))?;
            Builder.range(&e, 0.0, d.magnitude(), false)?;
            Builder.degenerated(&e, true)?;
            return Ok(Some(turned(&e, true)));
        }
        let (p, q) = (s.at(this.b), s.at(next.a));
        if p.distance(&q) > most {
            let far = p.distance(&q);
            wrong_at!(
                [p.x(), p.y()],
                only(seen.m),
                "a face's border jumps by {far:.1e} mm"
            );
        }
        Ok(None)
    }

    /// The upright edges at one end of a wall, from its lower border to its upper one, and whether that is upwards: at a tip
    /// the two may have changed places by less than their tolerance.
    fn column(&mut self, c: usize, end: usize) -> Step<(Vec<Edge>, bool)> {
        let chain = &self.sweep.chains[c];
        let (a, b) = (
            self.corners.at(c, false, end)?,
            self.corners.at(c, true, end)?,
        );
        if a == b {
            return Ok((Vec::new(), true));
        }
        let node = self
            .sweep
            .node_of(if end == 1 { chain.vb } else { chain.va });
        let Some((way, upwards)) = self.way(node, a, b) else {
            let p = self.sweep.node_xy[node];
            wrong_at!(p, [true; 2], "a wall's border does not close");
        };
        let mut r = Vec::with_capacity(way.len());
        for w in way.windows(2) {
            let (low, high) = if upwards { (w[0], w[1]) } else { (w[1], w[0]) };
            r.push(self.upright(low, high, (upwards == (end == 1)) == chain.inside_left)?);
        }
        Ok((r, upwards))
    }

    fn wall_face(&mut self, c: usize) -> Step {
        occt_parallel::tick();
        let sweep = self.sweep;
        let chain = &sweep.chains[c];
        let up = if chain.kind == Kind::Wall {
            sweep.shift(c, false)
        } else {
            0.0
        };
        let w = &chain.w;
        let on = raised(w.surface()?, up)?;
        let here = Location::default();
        let mut f = Builder.make_face(Some(on.clone()), 1e-7);
        let flat = w.kind == WallKind::Plane;
        let borders = self.edges[c].clone();
        if !flat {
            for (e, g) in borders.iter().zip([&chain.lo, &chain.hi]) {
                let Some(e) = e else { continue };
                let line = g.pc.get(1).cloned().flatten();
                Builder.update_edge_pcurve(e, line, Some(&on), &here, tool::tolerance_edge(e))?;
            }
        }
        let (last, last_up) = self.column(c, 1)?;
        let (first, first_up) = self.column(c, 0)?;
        let columns = [(&first, chain.ta), (&last, chain.tb)];
        let place = |p: &Pnt, t: f64| w.uv(t, &Pnt::new(p.x(), p.y(), p.z() - up));
        if !flat {
            let line = |e: &Edge, t: f64| -> Step<Option<HCurve2d>> {
                let (a, b) = top_exp::vertices(e, false);
                let (p, q) = (tool::pnt(&a), tool::pnt(&b));
                Ok(Some(column_curve(
                    place(&p, t),
                    place(&q, t),
                    p.distance(&q),
                )?))
            };
            for (end, (column, t)) in columns.into_iter().enumerate() {
                for e in column {
                    // The wall over a ring has the same edges at both ends.
                    if !columns[1 - end].0.iter().any(|x| x.is_same(e)) {
                        Builder.update_edge_pcurve(e, line(e, t)?, Some(&on), &here, 1e-7)?;
                    } else if end == 1 {
                        let (a, b) = (line(e, chain.ta)?, line(e, chain.tb)?);
                        let (a, b) = if w.flip { (a, b) } else { (b, a) };
                        Builder.update_edge_pcurves(e, a, b, Some(&on), &here, 1e-7)?;
                    }
                }
            }
        }
        for (column, t) in columns {
            for e in column {
                let (x, y) = top_exp::vertices(e, false);
                let mut d: f64 = 0.0;
                for v in [x, y] {
                    let p = tool::pnt(&v);
                    let q = place(&p, t);
                    d = d.max(on.d0(q.x(), q.y())?.distance(&p));
                }
                widen(e, d)?;
            }
        }
        let [lower, upper] = borders;
        let mut edges: Vec<Edge> = lower.iter().map(|e| turned(e, true)).collect();
        edges.extend(last.iter().map(|e| turned(e, last_up)));
        edges.extend(upper.iter().map(|e| turned(e, false)));
        edges.extend(first.iter().rev().map(|e| turned(e, !first_up)));
        if w.flip {
            edges.reverse();
            for e in &mut edges {
                e.reverse();
            }
        }
        add_wire(&f, &edges)?;
        // The natural normal points right of the curve (left when flipped).
        if chain.inside_left == w.flip {
            f.set_orientation(Orientation::Reversed);
        }
        self.faces.push(f);
        Ok(())
    }

    /// No corner is less wide than an edge that ends there.
    fn widen_corners(&self) -> Step {
        for f in &self.faces {
            for e in Explorer::find(f, ShapeEnum::Edge) {
                let t = tool::tolerance_edge(&topods::edge(&e)?);
                for v in Explorer::find(&e, ShapeEnum::Vertex) {
                    let v = topods::vertex(&v)?;
                    if tool::tolerance_vertex(&v) < t {
                        Builder.update_vertex_tol(&v, t)?;
                    }
                }
            }
        }
        Ok(())
    }
}

/// The edge parameter is distance in space. Its projection onto the wall spans only the change in height.
fn column_curve(a: Pnt2d, b: Pnt2d, length: f64) -> Step<HCurve2d> {
    if b.y() - a.y() == length {
        Ok(Arc::new(Line2d::from_pnt_dir(a, Dir2d::DY).into()))
    } else {
        super::fit::stretch(a, b, 0.0, length)
    }
}

/// An edge that is `d` (mm) from where it should be says so.
fn widen(e: &Edge, d: f64) -> Step {
    if d > tool::tolerance_edge(e) {
        Builder.update_edge_tol(e, d * 1.05 + 1e-9)?;
    }
    Ok(())
}

/// Gives an upright edge from `p` to `q` its curve on a face, from the first to the second place of `flat`.
fn lay_upright(
    seen: &mut Seen,
    e: &Edge,
    (p, q): (Pnt, Pnt),
    flat: (Pnt2d, Pnt2d),
    forward: bool,
) -> Step {
    let line = (seen.on_solid(&p), seen.on_solid(&q));
    let (c, d) = upright_on(seen.s, line, flat, p.distance(&q))?;
    widen(e, d)?;
    let (on, here, tol) = (Some(&seen.on), Location::default(), tool::tolerance_edge(e));
    // A face that goes round a seam goes along it twice, on either side of its surface's parameters.
    match seen.along.get(&e.tshape_addr()) {
        None => {
            Builder.update_edge_pcurve(e, Some(c.clone()), on, &here, tol)?;
            seen.along.insert(e.tshape_addr(), (c, forward));
        }
        Some((other, way)) if *way != forward => {
            let (a, b) = if forward {
                (c, other.clone())
            } else {
                (other.clone(), c)
            };
            Builder.update_edge_pcurves(e, Some(a), Some(b), on, &here, tol)?;
        }
        Some(_) => {}
    }
    Ok(())
}

/// Faces that share edges make a shell, and each shell a solid: that one, or a compound of them.
fn solids(faces: &[Face]) -> Step<Shape> {
    let mut edges = IndexedMapOfShape::new();
    let mut first: Vec<usize> = Vec::new();
    let mut groups = Groups::new(faces.len());
    for (i, f) in faces.iter().enumerate() {
        for e in Explorer::find(f, ShapeEnum::Edge) {
            match first.get(edges.add(&e) - 1) {
                Some(&other) => groups.join(i, other),
                None => first.push(i),
            }
        }
    }
    let mut shells: BTreeMap<usize, Shell> = BTreeMap::new();
    for (i, f) in faces.iter().enumerate() {
        let shell = shells
            .entry(groups.of(i))
            .or_insert_with(|| Builder.make_shell());
        Builder.add(shell, f)?;
    }
    let mut solids: Vec<Shape> = Vec::with_capacity(shells.len());
    for shell in shells.values() {
        shell.set_closed(true);
        let solid = Builder.make_solid();
        Builder.add(&solid, shell)?;
        solids.push(solid.into());
    }
    match solids.len() {
        0 => wrong!("the sweep is empty"),
        1 => Ok(solids.swap_remove(0)),
        _ => {
            let all = Builder.make_compound();
            for solid in &solids {
                Builder.add(&all, solid)?;
            }
            Ok(all.into())
        }
    }
}

#[cfg(test)]
pub(in crate::swept) mod tests {
    use std::f64::consts::{PI, TAU};
    use std::sync::OnceLock;

    use occt_check::Analyzer;
    use occt_geom::geom2d::GeomCurve2d;
    use occt_geom::{Circle, CylindricalSurface, Plane, Surface};
    use occt_gp::{gp, Ax2, Ax3};

    use super::*;
    use crate::swept::creases::tests::folded;
    use crate::swept::{Chain, Curve, End, Hit, PlanarMap, Wall};
    use crate::volumes::signed_volume;

    #[test]
    fn a_column_ends_at_its_projected_height() -> Step {
        let start = Pnt2d::new(1.0, 7.0);
        let end = Pnt2d::new(1.0, 7.004);
        let c = column_curve(start, end, 0.005)?;
        assert!(c.d0(0.0025)?.distance(&Pnt2d::new(1.0, 7.002)) < 1e-12);
        assert!(c.d0(0.005)?.distance(&end) < 1e-12);
        Ok(())
    }

    /// A horizontal plane of the solid. `sign`: -1 where it is seen from below.
    fn level(z: f64, sign: f64) -> Surf {
        let axes = Ax3::new(Pnt::new(0.0, 0.0, z), gp::DZ, gp::DX).unwrap();
        let s: HSurface = Arc::new(Surface::from(Plane::new(axes)));
        Surf {
            face: Builder.make_face(Some(s.clone()), 1e-7),
            s,
            sign,
            side: false,
            trace: None,
            u_periodic: false,
            v_periodic: false,
            plane: true,
            rect: false,
            u0: -10.0,
            u1: 10.0,
            v0: -10.0,
            v1: 10.0,
            su0: -2e100,
            su1: 2e100,
            sv0: -2e100,
            sv1: 2e100,
            uv: Vec::new(),
            p: Vec::new(),
            g: Vec::new(),
            sn: Vec::new(),
            t: Vec::new(),
            t0: Vec::new(),
            class: OnceLock::new(),
        }
    }

    fn seen(face: usize, reg: usize) -> End {
        let h = Hit {
            face,
            u: 0.0,
            v: 0.0,
            z: 0.0,
            sgn: 1,
        };
        End {
            reg,
            h: Some(h),
            ..End::default()
        }
    }

    /// A level border at height `z`, with its curve on the wall.
    fn border(c: impl Into<occt_geom::Curve>, z: f64, t1: f64, flat: bool) -> Fitted {
        let mut c: occt_geom::Curve = c.into();
        c.translate(&Vec3::new(0.0, 0.0, z)).unwrap();
        let on_wall = Curve2d::from(Line2d::from_pnt_dir(Pnt2d::new(0.0, z), Dir2d::DX));
        let (a, b) = (c.d0(0.0).unwrap(), c.d0(t1).unwrap());
        let on_plane = |p: &Pnt| Pnt2d::new(p.x(), p.y());
        Fitted {
            t1,
            pc: vec![None, (!flat).then(|| Arc::new(on_wall))],
            qa: vec![on_plane(&a)],
            qb: vec![on_plane(&b)],
            a,
            b,
            c: Some(Arc::new(c)),
            ..Fitted::default()
        }
    }

    fn sweep_of(chains: Vec<Chain>, points: Vec<Vec2>, faces: Vec<Surf>, travel: f64) -> Sweep {
        Sweep {
            travel,
            faces,
            // As a fold it asks for no edge of the solid.
            curves: vec![Curve {
                fold: true,
                ..Curve::default()
            }],
            life: vec![Life::Alive; chains.len()],
            chains,
            merged_into: (0..points.len()).collect(),
            map: PlanarMap {
                points,
                ..PlanarMap::default()
            },
            ..Sweep::default()
        }
    }

    /// The solid between borders that are drawn: their corners are where these end.
    fn solid_of(mut sweep: Sweep) -> Shape {
        for (q, around) in half_chains(&sweep.chains) {
            sweep.around[q.0].insert(q.1, around);
        }
        sweep.node_xy = sweep.map.points.clone();
        sweep.fill_table();
        sweep.take_drawn_corners();
        sweep.make_solid().unwrap()
    }

    /// Per direction and point: the half chains that leave it, in the order of the chains. (Where there are three in these
    /// tests, that is counterclockwise.)
    fn half_chains(chains: &[Chain]) -> BTreeMap<(usize, usize), Vec<usize>> {
        let mut around: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (i, c) in chains.iter().enumerate() {
            for m in (0..2).filter(|&m| c.kind == Kind::Outline || c.m == m) {
                around.entry((m, c.va)).or_default().push(2 * i);
                around.entry((m, c.vb)).or_default().push(2 * i + 1);
            }
        }
        around
    }

    /// A cylinder of radius 2 and height 3 that moves up by 4. Its upper edge is `off` beside its face.
    pub(in crate::swept) fn swept_cylinder(off: f64) -> Shape {
        let axes = Ax2::new(gp::ORIGIN, gp::DZ, gp::DX).unwrap();
        let ring = Circle::new(axes, 2.0).unwrap();
        let wide = Circle::new(axes, 2.0 + off).unwrap();
        let s = CylindricalSurface::new(Ax3::new(gp::ORIGIN, gp::DZ, gp::DX).unwrap(), 2.0);
        let wall = Wall {
            kind: WallKind::Cylinder,
            s: Some(Arc::new(s.unwrap().into())),
            sgn: 1.0,
            ..Wall::default()
        };
        let mut hi = border(wide, 3.0, TAU, false);
        let raised = Line2d::from_pnt_dir(Pnt2d::new(0.0, 7.0), Dir2d::DX);
        hi.pc[1] = Some(Arc::new(raised.into()));
        let outline = Chain {
            kind: Kind::Outline,
            tb: TAU,
            e: [[seen(0, 1), End::default()], [seen(1, 1), End::default()]],
            inside_left: true,
            lo: border(ring, 0.0, TAU, false),
            hi,
            w: wall,
            ..Chain::default()
        };
        let faces = vec![level(0.0, -1.0), level(3.0, 1.0)];
        let mut sweep = sweep_of(vec![outline], vec![[2.0, 0.0]], faces, 4.0);
        sweep.loops = [vec![vec![0]], vec![vec![0]]];
        sweep.loop_region = [vec![1], vec![1]];
        solid_of(sweep)
    }

    fn assert_solid(s: &Shape, faces: usize, volume: f64) {
        assert_eq!(s.shape_type(), ShapeEnum::Solid);
        assert_eq!(Explorer::find(s, ShapeEnum::Face).count(), faces);
        assert!(Analyzer::new(s, true).unwrap().is_valid_shape().unwrap());
        let is = signed_volume(s).unwrap();
        assert!((is - volume).abs() < 1e-6 * volume, "{is} for {volume}");
    }

    #[test]
    fn a_ring_is_a_wall_with_a_seam() {
        assert_solid(&swept_cylinder(0.0), 3, 7.0 * 4.0 * PI);
    }

    /// A face that folds over, seen from one of its sheets to the other: the two places of it at the corner are one in
    /// space, and the way round the fold leaves it by `1.6e-3 * (half / 0.15)³` mm.
    fn over_a_fold(half: f64) -> (Surf, [Pnt2d; 2]) {
        let s = folded(0.0);
        let patch = Surf {
            face: Builder.make_face(Some(s.clone()), 1e-7),
            s,
            plane: false,
            u0: 0.0,
            u1: 1.0,
            v0: 0.0,
            v1: 1.0,
            su0: 0.0,
            su1: 1.0,
            sv0: 0.0,
            sv1: 1.0,
            ..level(0.0, 1.0)
        };
        let at = |u: f64| Pnt2d::new(0.5 + u, 0.5 - 2.0 * u * u);
        (patch, [at(half), at(-half)])
    }

    #[test]
    fn the_way_round_a_fold_stays_in_its_corner() {
        let far = |half: f64, most: f64| {
            let (s, ends) = over_a_fold(half);
            way_in_corner(&s, ends, (s.at(ends[0]), 1e-7), most)
        };
        assert!(far(0.1, 2e-3).is_some_and(|far| far > 3e-4 && far < 1e-3));
        assert!(far(0.15, 2e-3).is_some_and(|far| far > 1.3e-3 && far < 2e-3));
        assert!(far(0.2, 2e-3).is_none());
        // Places that are no farther apart on the face than in space: the corner is as wide as that.
        let s = over_a_fold(0.1).0;
        let [a, b] = [0.0, 0.012].map(|v| Pnt2d::new(0.9, 0.9 + v));
        let apart = s.at(a).distance(&s.at(b));
        assert!(apart > 1e-3 && apart < 5e-3);
        assert!(way_in_corner(&s, [a, b], (s.at(a), 1e-7), 5e-3).is_none());
    }

    #[test]
    fn a_face_is_closed_where_its_border_goes_on_from_one_sheet_of_a_fold_to_the_other() {
        let (patch, [b, a]) = over_a_fold(0.15);
        let on = patch.s.clone();
        // Down one side of the fold, across, and up the other side to the same corner.
        let border = |c: occt_geom::Curve, from: Pnt2d, way: Dir2d, t1: f64| {
            let flat = Curve2d::from(Line2d::from_pnt_dir(from, way));
            let to = flat.d0(t1).unwrap();
            Fitted {
                c: Some(Arc::new(c)),
                t1,
                pc: vec![Some(Arc::new(flat)); 2],
                qa: vec![from; 2],
                qb: vec![to; 2],
                a: on.d0(from.x(), from.y()).unwrap(),
                b: on.d0(to.x(), to.y()).unwrap(),
                ..Fitted::default()
            }
        };
        let up = |u: f64| border(on.u_iso(u).unwrap(), Pnt2d::new(u, 0.0), Dir2d::DY, a.y());
        let across = {
            let c = on.v_iso(0.0).unwrap();
            let mut g = border(c, Pnt2d::new(0.0, 0.0), Dir2d::DX, b.x());
            g.t0 = a.x();
            g.qa = vec![Pnt2d::new(a.x(), 0.0); 2];
            g.a = on.d0(a.x(), 0.0).unwrap();
            g
        };
        let chain = |va, vb, lo: Fitted| Chain {
            m: 1,
            va,
            vb,
            tb: lo.t1,
            e: [[End::default(); 2], [seen(0, 1), seen(0, 1)]],
            lo,
            ..Chain::default()
        };
        let chains = vec![
            chain(1, 0, up(a.x())),
            chain(1, 2, across),
            chain(2, 0, up(b.x())),
        ];
        let points = [a, Pnt2d::new(a.x(), 0.0), Pnt2d::new(b.x(), 0.0)];
        let points = points.map(|q| patch.at(q)).map(|p| [p.x(), p.y()]);
        let mut sweep = sweep_of(chains, points.to_vec(), vec![patch], 1.0);
        sweep.loops = [vec![], vec![vec![1, 2, 4]]];
        sweep.loop_region = [vec![], vec![1]];
        let made = solid_of(sweep);
        let face = Explorer::find(&made, ShapeEnum::Face).last().unwrap();
        assert_eq!(Explorer::find(&face, ShapeEnum::Edge).count(), 4);
        assert!(Analyzer::new(&face, true)
            .unwrap()
            .is_valid_shape()
            .unwrap());
    }

    /// Two steps, 2 and 1 high, seen from above as two regions with a wall between them.
    #[test]
    fn upright_edges_are_shared_and_divided_where_corners_are() {
        let points = vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [2.0, 0.0],
            [2.0, 1.0],
            [1.0, 1.0],
            [0.0, 1.0],
        ];
        let chain = |a: usize, b: usize, kind: Kind, heights: [f64; 2], e: [[End; 2]; 2]| {
            let (p, q): (Vec2, Vec2) = (points[a], points[b]);
            let o = Pnt::new(p[0], p[1], 0.0);
            let dir = Dir::new(q[0] - p[0], q[1] - p[1], 0.0).unwrap();
            let len = (q[0] - p[0]).hypot(q[1] - p[1]);
            let plane = Plane::new(Ax3::new(o, dir.crossed(&gp::DZ).unwrap(), dir).unwrap());
            let line = |z: f64| border(Line::from_pnt_dir(o, dir), z, len, true);
            Chain {
                kind,
                m: usize::from(kind == Kind::Wall),
                va: a,
                vb: b,
                tb: len,
                e,
                inside_left: true,
                lo: line(heights[0]),
                hi: line(heights[1]),
                w: Wall {
                    s: Some(Arc::new(plane.into())),
                    o,
                    dir: Some(dir),
                    ..Wall::default()
                },
                ..Chain::default()
            }
        };
        let out = End::default();
        let round = |a: usize, b: usize, high: bool| {
            let above = if high { seen(1, 1) } else { seen(2, 2) };
            let z = if high { 2.0 } else { 1.0 };
            chain(
                a,
                b,
                Kind::Outline,
                [0.0, z],
                [[seen(0, 1), out], [above, out]],
            )
        };
        let step = [[out; 2], [seen(1, 1), seen(2, 2)]];
        let chains = vec![
            round(0, 1, true),
            round(1, 2, false),
            round(2, 3, false),
            round(3, 4, false),
            round(4, 5, true),
            round(5, 0, true),
            chain(1, 4, Kind::Wall, [1.0, 2.0], step),
        ];
        let faces = vec![level(0.0, -1.0), level(2.0, 1.0), level(1.0, 1.0)];
        let mut sweep = sweep_of(chains, points.clone(), faces, 3.0);
        sweep.loops = [
            vec![vec![0, 2, 4, 6, 8, 10]],
            vec![vec![0, 12, 8, 10], vec![2, 4, 6, 13]],
        ];
        sweep.loop_region = [vec![1], vec![1, 2]];
        let s = solid_of(sweep);
        assert_solid(&s, 10, 9.0);
        let mut edges = IndexedMapOfShape::new();
        top_exp::map_shapes(&s, ShapeEnum::Edge, &mut edges);
        // 14 along the borders, 4 at the corners, and two above each other at each end of the step.
        assert_eq!(edges.extent(), 22);
    }

    #[test]
    fn holes_and_slits_have_no_area_of_their_own() {
        let square = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        assert_eq!(area(&square), 4.0);
        let back: Vec<Vec2> = square.iter().rev().copied().collect();
        assert_eq!(area(&back), -4.0);
        assert!(is_inside(&square, [1.0, 1.0]) && !is_inside(&square, [3.0, 1.0]));
        assert!(!is_inside(&[], [0.0, 0.0]));
    }
}
