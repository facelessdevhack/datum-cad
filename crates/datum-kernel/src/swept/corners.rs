//! What the chains need before they bound faces: no chain without a length, corners in one place, their borders in order,
//! and the loops round every region.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::GeomCurve;
use occt_gp::Pnt;
use occt_topo::Shape;

use super::mend::{with_posts, Post};
use super::table::is_one;
use super::{distance, each, only, wrong_at, Chain, End, Kind, Life, Step, Stop, Sweep, Vec2};

/// mm in the map. Copies of a corner lie in one place, but for what the arithmetic leaves.
const COPIES: f64 = 1e-6;
/// Part of the range of the face in its parameters: the sides of a slit are together where they are no farther apart.
const SLIT: f64 = 1e-3;

/// mm. Shorter is nothing to the kernel.
pub(super) const NOTHING: f64 = 2e-7;
/// In [`Options::snap`]: so far apart can points be that belong together.
const TANGLED: f64 = 5.0;
/// So often corners are made anew where walls turned out to have no height, or to cross their own borders.
const ROUNDS: usize = 8;

/// mm. The end of a slit and that of the fold or the cut that goes on from its tip were found one by one: nearer than this
/// they are one corner.
const LONE: f64 = 2e-3;

/// mm. Two borders of a face that are nowhere farther apart are one line: that is how exactly the kernel looks for where
/// borders cross. Real strips can be five times as wide, and borders of nothing were no more than 5e-12 apart.
const ONE_LINE: f64 = 1e-10;
const THIRDS: usize = 60;

enum Round {
    /// The faces between the borders fit. Counterclockwise.
    Fits(Vec<usize>),
    /// They do as well, but several rounds go through the corner, each in itself.
    Several,
    Wrong,
}

/// The faces are those left and right of the border.
#[derive(Clone, Copy, Debug)]
struct Way {
    angle: f64,
    q: usize,
    left: Option<usize>,
    right: Option<usize>,
}

/// The search for the order round a corner in which there is one face between each border and the next. Along a flat face
/// that is seen edge on many leave in one direction: of those the faces tell which comes first. Each next one is no further
/// back than 2 degrees.
struct Search {
    ways: Vec<Way>,
    tries: usize,
}

impl Search {
    /// None if there is no such order.
    fn run(mut ways: Vec<Way>) -> Option<Vec<usize>> {
        // Adding 0 makes -0 a 0, which is the same angle.
        ways.sort_by(|a, b| {
            (a.angle + 0.0)
                .total_cmp(&(b.angle + 0.0))
                .then(a.q.cmp(&b.q))
        });
        let mut search = Search { ways, tries: 0 };
        let fits = !search.ways.is_empty() && search.next(1, 0.0);
        fits.then(|| search.ways.iter().map(|w| w.q).collect())
    }
    /// None where the face between them is not one.
    fn turn(&self, i: usize, j: usize) -> Option<f64> {
        let (a, b) = (&self.ways[i], &self.ways[j]);
        if a.left != b.right {
            return None;
        }
        let mut d = b.angle - a.angle;
        while d < -PI / 90.0 {
            d += TAU;
        }
        Some(d)
    }
    /// The first `k` are in order and go round by `turned`. Whether the others can follow; then they are in order too.
    fn next(&mut self, k: usize, turned: f64) -> bool {
        if k == self.ways.len() {
            return self.turn(k - 1, 0).is_some_and(|d| turned + d < TAU + 0.1);
        }
        for j in k..self.ways.len() {
            occt_parallel::tick();
            self.tries += 1;
            if self.tries >= 100_000 {
                return false;
            }
            let Some(d) = self.turn(k - 1, j) else {
                continue;
            };
            if turned + d > TAU + 0.1 {
                continue;
            }
            self.ways[k..=j].rotate_right(1);
            if self.next(k + 1, turned + d) {
                return true;
            }
            self.ways[k..=j].rotate_left(1);
        }
        false
    }
}

fn face_of(e: &End) -> Option<usize> {
    e.h.map(|h| h.face)
}

/// `to` leads from each member towards the one that stands for its group.
fn group_of(to: &mut BTreeMap<usize, usize>, x: usize) -> usize {
    let mut last = x;
    while let Some(&next) = to.get(&last) {
        last = next;
    }
    if last != x {
        to.insert(x, last);
    }
    last
}

impl Sweep {
    /// The swept volume of `s` along +z.
    pub fn run(&mut self, s: &Shape, travel: f64) -> Step<Shape> {
        self.travel = travel;
        self.load(&with_posts(s, &self.options.posts)?)?;
        let of_posts = (self.options.posts.iter()).map(Post::faces).sum::<usize>();
        self.own_faces = self.faces.len() - of_posts;
        self.make_curves()?;
        self.take_cuts();
        self.arrange()?;
        self.make_locator();
        self.label_regions()?;
        self.label_slivers()?;
        self.settle_labels();
        self.close_slits();
        self.find_borders()?;
        if self.needed > 0.0 {
            return Err(Stop::Gap(self.needed));
        }
        self.make_chains()?;
        self.split_junctions()?;
        self.place_nodes()?;
        self.join_ends();
        // Which walls have no height, and which cross their own borders, is only seen once they are drawn. Then other
        // borders meet in their corners.
        for round in 0..=ROUNDS {
            self.drop_doubled();
            self.join_tips();
            self.begin_cuts();
            self.make_corners();
            self.geometry()?;
            self.take_drawn_corners();
            self.geometry()?;
            // What is changed after the last round would lack its corners.
            if round == ROUNDS {
                break;
            }
            let changed = [
                self.drop_empty(),
                self.drop_flat(),
                self.divide_crossed(),
                self.join_copies(),
                self.join_tips(),
                self.begin_cuts(),
                self.drop_within_corners(),
            ];
            if changed == [false; 7] {
                break;
            }
        }
        self.trace_loops()?;
        self.make_solid()
    }

    fn is_alive(&self, c: usize) -> bool {
        self.life[c] == Life::Alive
    }

    /// Per corner: the living chains that end there, and which end of them does.
    fn ends_at(&self) -> Vec<Vec<(usize, usize)>> {
        let mut at = vec![Vec::new(); self.merged_into.len()];
        for (i, c) in self.chains.iter().enumerate() {
            if self.is_alive(i) {
                for e in 0..2 {
                    at[self.node_of(c.point_of_end(e))].push((i, e));
                }
            }
        }
        at
    }

    /// The angle at which half chain `q` crosses a circle of radius `r` round `o`, where it begins. Its way is halved
    /// `steps` times.
    fn angle_at(&self, q: usize, o: Vec2, r: f64, steps: usize) -> f64 {
        let c = &self.chains[q / 2];
        let (a, b) = (c.param_of_end(q & 1), c.param_of_end(1 - (q & 1)));
        let (mut inside, mut outside) = (0.0, 1.0);
        for _ in 0..steps {
            let t = (inside + outside) / 2.0;
            if distance(self.curve_xy(c.curve, a + (b - a) * t), o) < r {
                inside = t;
            } else {
                outside = t;
            }
        }
        let x = self.curve_xy(c.curve, a + (b - a) * outside);
        (x[1] - o[1]).atan2(x[0] - o[0])
    }

    /// Makes points of the chains that have no length. Whether there were any.
    pub(super) fn drop_points(&mut self) -> bool {
        let mut any = false;
        for i in 0..self.chains.len() {
            occt_parallel::tick();
            if self.is_alive(i) && self.is_point(&self.chains[i]) {
                self.kill(i);
                any = true;
            }
        }
        any
    }

    /// Whether a stretch of chain `i` is no longer than the borders in its corners miss these by. Then its two ends are one,
    /// and a wall over it has no height. This is the one place that decides it, for walls that are to be divided as well as
    /// for what is dropped.
    fn is_within_corners(&self, i: usize, ta: f64, tb: f64) -> bool {
        let part = Chain {
            ta,
            tb,
            ..self.chains[i].clone()
        };
        let off = self.missed_at(i);
        off > 0.0 && is_one(self.length(&part), off)
    }

    /// Makes points of the chains that [`Self::is_within_corners`]. Whether there were any.
    ///
    /// Where a chain ended that became something else in this round, or went, it is asked in the next one: the corner is
    /// still that of what was there. If a wall on a nearly upright face turned out to be an edge, its corner moves by
    /// thousandths of a mm.
    fn drop_within_corners(&mut self) -> bool {
        let mut is_old = vec![false; self.table.corners.len()];
        for (i, c) in self.chains.iter().enumerate() {
            if !self.is_alive(i) || c.drawn.is_none() {
                self.corners_of(i).for_each(|x| is_old[x] = true);
            }
        }
        let short: Vec<usize> = (0..self.chains.len())
            .filter(|&i| {
                let c = &self.chains[i];
                self.is_alive(i)
                    && !self.corners_of(i).any(|x| is_old[x])
                    && self.is_within_corners(i, c.ta, c.tb)
                    && (c.kind != Kind::Wall || self.table.tip_height(i, c.m).is_none())
            })
            .collect();
        for &i in &short {
            self.kill(i);
        }
        !short.is_empty()
    }

    /// mm in the map.
    fn width(&self, c: &Chain) -> f64 {
        let a = self.curve_xy(c.curve, c.ta);
        (1..=8).fold(0.0, |w: f64, j| {
            w.max(distance(
                self.curve_xy(c.curve, c.ta + (c.tb - c.ta) * f64::from(j) / 8.0),
                a,
            ))
        })
    }

    /// mm in space.
    pub(super) fn length(&self, c: &Chain) -> f64 {
        let k = &self.curves[c.curve];
        let mut long = 0.0;
        let mut p = self.curve_point(k, c.ta);
        for j in 1..=4 {
            let q = self.curve_point(k, c.ta + (c.tb - c.ta) * f64::from(j) / 4.0);
            long += q.distance(&p);
            p = q;
        }
        long
    }

    fn is_point(&self, c: &Chain) -> bool {
        let k = &self.curves[c.curve];
        if c.tb - c.ta <= 1e-12 * (k.tb - k.ta) {
            return true;
        }
        // Where a wall stands over a curve that is no border of its own faces, only its way in the map counts.
        let is_own = |e: &End| e.h.is_some() && e.o.k == Some(c.curve);
        if !c.e.iter().flatten().any(is_own) && self.width(c) < NOTHING {
            return true;
        }
        let long = self.length(c);
        // Over a few times the distance at which points of the map are one, it does not say what lies where. A steep curve
        // can go up by much there: what ends at the point finds its own place on it.
        long < NOTHING || self.width(c) < TANGLED * self.options.snap
    }

    /// Walls that turned out to have no height become a shared edge, or nothing at all inside one face: then what lies on
    /// both sides is one region. Whether there were any.
    fn drop_flat(&mut self) -> bool {
        let mut any = false;
        for i in 0..self.chains.len() {
            let c = &self.chains[i];
            let Some(sides) = c.flat else { continue };
            if !self.is_alive(i) || c.kind != Kind::Wall {
                continue;
            }
            any = true;
            let (m, [left, right]) = (c.m, &c.e[c.m]);
            let regions = [left.reg, right.reg];
            let is_one_region = regions[0] == regions[1];
            // A fold and the edge of what stands in front of it can run so close to each other that the region between them
            // has no width. Round a cylinder one that is joined to itself would have no border left.
            let is_open = |f: usize| !self.faces[f].u_periodic && !self.faces[f].v_periodic;
            let can_be_one = is_one_region || face_of(left).is_some_and(is_open);
            if face_of(left) != face_of(right) || !can_be_one {
                let c = &mut self.chains[i];
                for (e, o) in c.e[m].iter_mut().zip(sides) {
                    e.o = o;
                }
                c.kind = Kind::Shared;
                c.flat = None;
                c.drawn = None;
                continue;
            }
            if !is_one_region {
                self.join_regions(m, regions);
            }
            self.take_out(i);
        }
        any
    }

    /// Drops regions that turned out to have nothing inside: both their borders are one line on the face. The map has such a
    /// region beside a loose edge of a face, where a curve in front of the face passes by a hair outside of the edge or
    /// inside of it. One of the two chains stays, between what lies beyond them. Whether there were any.
    fn drop_empty(&mut self) -> bool {
        let found = each(2 * self.chains.len(), |q| {
            [0, 1].map(|m| {
                self.other_border(q, m)
                    .filter(|&r| self.is_one_line([q, r], m))
            })
        });
        let mut any = false;
        for (q, others) in found.into_iter().enumerate() {
            for (m, r) in others.into_iter().enumerate() {
                // Where a region beside it was one as well, a border is to be drawn anew. That comes in the next round.
                let is_drawn = |q: usize| self.chains[q / 2].drawn.is_some();
                let is_as_it_was =
                    |&r: &usize| self.other_border(q, m) == Some(r) && is_drawn(q) && is_drawn(r);
                if let Some(r) = r.filter(is_as_it_was) {
                    any |= self.close_region([q, r], m);
                }
            }
        }
        any
    }

    /// The half chain that goes round the region left of `q` with it, if these are its only two borders. Told for the lower
    /// one only.
    fn other_border(&self, q: usize, m: usize) -> Option<usize> {
        if !self.is_alive(q / 2) || !self.borders_in(q / 2, m) {
            return None;
        }
        let face = face_of(self.left_end(q, m))?;
        let r = self.following(q, m)?;
        let is_other = r / 2 > q / 2 && face_of(self.left_end(r, m)) == Some(face);
        (is_other && self.following(r, m) == Some(q)).then_some(r)
    }

    /// The place on the face left of half chain `q`, at this part of the way along it.
    fn on_left(&self, q: usize, m: usize, along: f64) -> Option<Pnt> {
        let (c, left) = (q / 2, q & 1 == 0);
        let g = self.curve_of(c, m, left);
        let w = if left { along } else { 1.0 - along };
        let Some(line) = &g.c else {
            return Some(if w < 0.5 { g.a } else { g.b });
        };
        let t = g.t0 + (g.t1 - g.t0) * w;
        let face = face_of(self.left_end(q, m))?;
        match g.pc.get(self.pc_index(c, left)).cloned().flatten() {
            Some(flat) => Some(self.faces[face].at(flat.d0(t).ok()?)),
            None => line.d0(t).ok(),
        }
    }

    /// Whether the borders that two half chains are for the region on their left are one line, as they were drawn.
    fn is_one_line(&self, [q, r]: [usize; 2], m: usize) -> bool {
        let behind = |h: usize| {
            let c = &self.chains[h / 2];
            let side = c.flat.map_or_else(|| self.left_end(h, m).o, |s| s[h & 1]);
            c.kind == Kind::Wall && (h & 1 == 0) != c.inside_left && side.k.is_none()
        };
        // Only a recessed strip between two projected borders. A face's own edge or a ridge must stay.
        let (limit, uncertainty) = if self.options.grown && behind(q) && behind(r) {
            let dev = |h: usize| self.curve_of(h / 2, m, h & 1 == 0).dev;
            let missed = self.missed_at(q / 2).max(self.missed_at(r / 2));
            (missed.min(self.options.fit), dev(q) + dev(r))
        } else {
            (0.0, 0.0)
        };
        (1..8).all(|i| {
            occt_parallel::tick();
            let w = f64::from(i) / 8.0;
            let Some(p) = self.on_left(q, m, w) else {
                return false;
            };
            let far = |w: f64| {
                self.on_left(r, m, w)
                    .map_or(f64::INFINITY, |x| x.distance(&p))
            };
            let (mut a, mut b) = (0.0, 1.0);
            for _ in 0..THIRDS {
                let (x, y) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                if far(x) < far(y) {
                    b = y;
                } else {
                    a = x;
                }
            }
            let apart = far((a + b) / 2.0).min(far(1.0 - w));
            apart <= ONE_LINE || (apart <= limit && uncertainty > 0.0 && is_one(apart, uncertainty))
        })
    }

    /// Makes one chain of the only two round a region, as seen in direction `m`. Whether that can be done: an outline is
    /// needed where it is, for what is seen from the other side.
    fn close_region(&mut self, both: [usize; 2], m: usize) -> bool {
        let [mut stays, mut goes] = both;
        if self.chains[goes / 2].kind > self.chains[stays / 2].kind {
            (stays, goes) = (goes, stays);
        }
        if self.chains[goes / 2].kind == Kind::Outline {
            return false;
        }
        let beyond = *self.right_end(goes, m);
        // If neither is in front, that is seen when the wall is drawn.
        let height = |q: usize| Some(self.on_left(q, m, 0.5)?.z());
        let is_behind = (height(stays ^ 1).zip(height(goes ^ 1)))
            .is_some_and(|(here, there)| (here > there) == (m == 0));
        let (i, side) = (stays / 2, stays & 1);
        self.take_out(goes / 2);
        let c = &mut self.chains[i];
        c.e[m][side] = beyond;
        c.drawn = None;
        if c.kind != Kind::Outline {
            c.kind = Kind::Wall;
            c.flat = None;
            c.split = None;
            c.inside_left = (side == 0) == is_behind;
        }
        true
    }

    fn take_out(&mut self, i: usize) {
        let c = &self.chains[i];
        let points = [c.va, c.vb];
        self.life[i] = Life::Gone;
        for v in points {
            for around in &mut self.around {
                if let Some(l) = around.get_mut(&v) {
                    l.retain(|q| q / 2 != i);
                    if l.is_empty() {
                        around.remove(&v);
                    }
                }
            }
        }
    }

    /// Drops two chains over the same stretch of one curve, each with what the other one has on its other side: the two
    /// sides of a tongue of a face that has no width at all.
    fn drop_doubled(&mut self) {
        let mut over: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (i, c) in self.chains.iter().enumerate() {
            if self.is_alive(i) {
                over.entry((c.curve, c.m)).or_default().push(i);
            }
        }
        for same in over.into_values().filter(|same| same.len() > 1) {
            for (n, &i) in same.iter().enumerate() {
                for &j in &same[n + 1..] {
                    let (a, b) = (&self.chains[i], &self.chains[j]);
                    let is_turned = |m: usize| {
                        let face = |c: &Chain, side: usize| face_of(&c.e[m][side]);
                        face(a, 0) == face(b, 1) && face(a, 1) == face(b, 0)
                    };
                    let ends = [(a.va, b.va), (a.vb, b.vb)];
                    let xy = |v: usize| self.node_xy[self.node_of(v)];
                    let is_there = |(v, w)| distance(xy(v), xy(w)) < COPIES;
                    let on = |t: f64| self.curve_xy(a.curve, t);
                    let is_same = distance(on(a.ta), on(b.ta)) < self.options.snap
                        && distance(on(a.tb), on(b.tb)) < self.options.snap;
                    let both = self.is_alive(i) && self.is_alive(j) && a.kind == b.kind && is_same;
                    if both && (0..2).all(is_turned) && ends.into_iter().all(is_there) {
                        for (v, w) in ends {
                            self.merge(v, w);
                        }
                        self.take_out(i);
                        self.take_out(j);
                    }
                }
            }
        }
    }

    fn join_regions(&mut self, m: usize, [to, from]: [usize; 2]) {
        for c in &mut self.chains {
            occt_parallel::tick();
            for end in c.e[m].iter_mut().filter(|end| end.reg == from) {
                end.reg = to;
            }
        }
    }

    /// Where a face passes through an edge of the solid by less than the edge is exact, the borders of the wall between them
    /// cross. Divides the wall there: one part has no height. Whether there was one.
    fn divide_crossed(&mut self) -> bool {
        let n = self.chains.len();
        for i in 0..n {
            let split = self.chains[i].split.take();
            let c = &self.chains[i];
            let Some(t) = split else { continue };
            if !self.is_alive(i) || c.kind != Kind::Wall || c.flat.is_some() {
                continue;
            }
            let most = c.tb - c.ta;
            if t < c.ta + 1e-6 * most || t > c.tb - 1e-6 * most {
                continue;
            }
            // One part would be a corner and no border.
            if self.is_within_corners(i, c.ta, t) || self.is_within_corners(i, t, c.tb) {
                continue;
            }
            let xy = self.curve_xy(c.curve, t);
            let mut rest = c.clone();
            let v = self.add_point(xy);
            self.node_xy.push(xy);
            rest.ta = t;
            rest.va = v;
            rest.drawn = None;
            let (m, end) = (rest.m, rest.vb);
            self.chains[i].tb = t;
            self.chains[i].vb = v;
            let j = self.add_chain(rest);
            for q in self.around[m].get_mut(&end).into_iter().flatten() {
                if *q == 2 * i + 1 {
                    *q = 2 * j + 1;
                }
            }
            self.around[m].insert(v, vec![2 * i + 1, 2 * j]);
        }
        self.chains.len() > n
    }

    /// Joins walls that stopped a hair short of the crossing they belong to, because the last bit of their curve was taken
    /// for hidden. A wall ends alone only where its height runs out, at a cusp, which is an end of its curve.
    fn join_ends(&mut self) {
        for m in 0..2 {
            let ends: Vec<(usize, usize)> = self.around[m]
                .iter()
                .filter_map(|(&v, l)| match l[..] {
                    [q] if self.stops_short(q) => Some((q, v)),
                    _ => None,
                })
                .collect();
            for (q, v) in ends {
                occt_parallel::tick();
                if self.around[m].get(&v).is_some_and(|l| l.len() == 1) {
                    self.join_end(q, v, m);
                }
            }
        }
    }

    /// Whether half chain `q` is a wall that does not start at an end of its curve.
    fn stops_short(&self, q: usize) -> bool {
        let c = &self.chains[q / 2];
        let (k, t) = (&self.curves[c.curve], c.param_of_end(q & 1));
        self.is_alive(q / 2) && c.kind == Kind::Wall && t != k.ta && t != k.tb
    }

    fn join_end(&mut self, q: usize, v: usize, m: usize) {
        let p = self.node_xy[self.node_of(v)];
        let (mut near, mut to) = (1e-3, None);
        for (&w, l) in &self.around[m] {
            if w == v || l.is_empty() {
                continue;
            }
            let d = distance(self.node_xy[self.node_of(w)], p);
            if d < near {
                near = d;
                to = Some(w);
            }
        }
        // Where the end of its own curve is nearer than all of them, its height ran out there.
        let c = &self.chains[q / 2];
        let k = &self.curves[c.curve];
        let tip = if q & 1 == 0 { k.ta } else { k.tb };
        let at_tip = self.curve_xy(c.curve, tip);
        if distance(at_tip, p) < near {
            *self.chains[q / 2].param_of_end_mut(q & 1) = tip;
            let node = self.node_of(v);
            self.node_xy[node] = at_tip;
            return;
        }
        let Some(to) = to else { return };
        // Its place among the others: by where they cross a small circle round the point, in a sector of the region it
        // borders.
        let o = self.node_xy[self.node_of(to)];
        let r = (20.0 * near).max(1e-5);
        let mine = self.angle_at(q, o, r, 40);
        let region = self.left_end(q, m).reg;
        let others = self.around[m].get(&to).map_or(&[][..], Vec::as_slice);
        let mut at: Option<(usize, f64)> = None;
        for (i, &other) in others.iter().enumerate() {
            if self.left_end(other, m).reg != region {
                continue;
            }
            let mut after = mine - self.angle_at(other, o, r, 40);
            while after < 0.0 {
                after += TAU;
            }
            if at.is_none_or(|(_, least)| after < least) {
                at = Some((i, after));
            }
        }
        let Some((at, _)) = at else { return };
        if let Some(others) = self.around[m].get_mut(&to) {
            others.insert(at + 1, q);
        }
        *self.chains[q / 2].point_of_end_mut(q & 1) = to;
        self.around[m].remove(&v);
        self.merge(v, to);
        let node = self.node_of(to);
        self.node_xy[node] = o;
    }

    /// The half chain that follows `q` round the region on its left, over what has no length. None where the way does not go
    /// on.
    pub(super) fn following(&self, q: usize, m: usize) -> Option<usize> {
        let mut r = q;
        for _ in 0..1000 {
            r = self.next_round(r, m)?;
            if self.is_alive(r / 2) {
                return Some(r);
            }
        }
        None
    }

    fn next_round(&self, q: usize, m: usize) -> Option<usize> {
        let l = self.around[m].get(&self.to(q))?;
        let i = l.iter().position(|&x| x == q ^ 1)?;
        l.get(i.checked_sub(1).unwrap_or(l.len() - 1)).copied()
    }

    /// Where a corner was copied for two curves that part, the copies can stay two corners in one place. Two things tell so:
    /// a border that is listed at one and ends at the other, and a slit that begins at one of them alone. Whether there were
    /// any.
    fn join_copies(&mut self) -> bool {
        let (mut one, mut alone) = (Vec::new(), Vec::new());
        for around in &self.around {
            for (&v, listed) in around {
                for &q in listed.iter().filter(|&&q| self.is_alive(q / 2)) {
                    let [here, there] = [v, self.from(q)].map(|v| self.node_of(v));
                    if here != there && distance(self.node_xy[here], self.node_xy[there]) < COPIES {
                        one.push((here, there));
                    }
                }
            }
        }
        let at = self.ends_at();
        for (v, ends) in at.iter().enumerate() {
            if ends.len() != 1 || !self.is_open_end(ends[0]) {
                continue;
            }
            let far = |w: usize| distance(self.node_xy[v], self.node_xy[w]);
            let others = (0..at.len()).filter(|&w| w != v && !at[w].is_empty() && far(w) < COPIES);
            if let Some(w) = others.min_by(|&a, &b| far(a).total_cmp(&far(b)).then(a.cmp(&b))) {
                one.push((v, w));
                // Alone it goes round its own beginning. Without that the order is looked for anew.
                let (i, end) = ends[0];
                alone.push(self.chains[i].point_of_end(end));
            }
        }
        for v in alone {
            for around in &mut self.around {
                around.remove(&v);
            }
        }
        let any = !one.is_empty();
        for (a, b) in one {
            self.merge(a, b);
        }
        any
    }

    /// Joins two ends in the middle of a face, one right beside the other, with nothing else there: a line in which the face
    /// crosses itself ends in a tip, and so does the fold that begins there, or the cut that goes on from it. The three were
    /// found one by one and are a hair apart.
    fn join_tips(&mut self) -> bool {
        let at = self.ends_at();
        let face = |v: usize| {
            let &[(i, _)] = at[v].as_slice() else {
                return None;
            };
            let c = &self.chains[i];
            let [left, right] = &c.e[c.m];
            let one = c.kind != Kind::Outline && face_of(left) == face_of(right);
            face_of(left).filter(|_| one)
        };
        let lone: Vec<usize> = (0..at.len()).filter(|&v| face(v).is_some()).collect();
        let mut one = Vec::new();
        for (k, &v) in lone.iter().enumerate() {
            let far = |w: usize| distance(self.node_xy[v], self.node_xy[w]);
            let beside = lone[k + 1..].iter().copied();
            let beside = beside.filter(|&w| far(w) < LONE && face(v) == face(w));
            let nearest = beside.min_by(|&a, &b| far(a).total_cmp(&far(b)).then(a.cmp(&b)));
            one.extend(nearest.map(|w| (v, w)));
        }
        // Alone each goes round its own beginning. Without that the order is looked for anew.
        for &(v, w) in &one {
            for (i, end) in [at[v][0], at[w][0]] {
                let point = self.chains[i].point_of_end(end);
                for around in &mut self.around {
                    around.remove(&point);
                }
            }
            self.merge(v, w);
        }
        !one.is_empty()
    }

    /// Where a line in which a face crosses itself ends in its tip, the face is cut from there on: no border may end in the
    /// middle of it. But the first stretch of the cut can count as hidden, for an edge of the fold lies a hair in front of
    /// it. If that edge goes from the line to the cut, it is the border, and the end of the line behind it is dropped. Else
    /// the cut begins at the tip. Whether there was such a tip.
    fn begin_cuts(&mut self) -> bool {
        let at = self.ends_at();
        let mut cuts: BTreeMap<usize, (f64, usize, usize)> = BTreeMap::new();
        for (i, end) in (0..self.chains.len()).flat_map(|i| [(i, 0), (i, 1)]) {
            let Some((tip, far)) = self.tip_of_cut(i, end) else {
                continue;
            };
            let is_line =
                |l: usize| self.chains[l].curve != self.chains[i].curve && self.is_line_on_face(l);
            if !matches!(at[tip][..], [(l, _)] if is_line(l)) {
                continue;
            }
            let nearest = cuts.entry(tip).or_insert((far, i, end));
            if far < nearest.0 {
                *nearest = (far, i, end);
            }
        }
        for (&tip, &(_, cut, end)) in &cuts {
            let (line, last) = at[tip][0];
            let ends = [(line, 1 - last), (cut, end)];
            let [from, to] = ends.map(|(i, e)| self.node_of(self.chains[i].point_of_end(e)));
            let in_front = at[from].iter().any(|&(w, e)| {
                let c = &self.chains[w];
                c.kind == Kind::Wall && self.node_of(c.point_of_end(1 - e)) == to
            });
            if in_front {
                let c = &self.chains[line];
                let (m, regions) = (c.m, [0, 1].map(|side| c.e[c.m][side].reg));
                if regions[0] != regions[1] {
                    self.join_regions(m, regions);
                }
                self.take_out(line);
            } else {
                self.add_first_stretch((cut, end), self.chains[line].point_of_end(last));
            }
        }
        !cuts.is_empty()
    }

    /// The tip that the cut goes on from which chain `i` is a stretch of, and how far from it the chain ends, as a part of
    /// the cut. None if it is no cut, or begins at the tip.
    fn tip_of_cut(&self, i: usize, end: usize) -> Option<(usize, f64)> {
        let c = &self.chains[i];
        let k = self.curves.get(c.curve).filter(|k| !k.fold)?;
        if !self.is_alive(i) || !self.is_line_on_face(i) || self.edges[k.edge].v.is_some() {
            return None;
        }
        let (tip, point) = if end == 0 {
            (k.ta, self.v0[c.curve])
        } else {
            (k.tb, self.v1[c.curve])
        };
        // Both sides of a cut are at one place of the face, those of the line are not.
        let middle = (k.ta + k.tb) / 2.0;
        let is_cut = self.curve_uv(k, 0, middle) == self.curve_uv(k, 1, middle);
        let far = (c.param_of_end(end) - tip).abs();
        (is_cut && far > 0.0).then(|| (self.node_of(point), far))
    }

    fn add_first_stretch(&mut self, (cut, end): (usize, usize), tip: usize) {
        let c = &self.chains[cut];
        let k = &self.curves[c.curve];
        let begin = c.point_of_end(end);
        let mut first = c.clone();
        first.drawn = None;
        let (at_tip, t) = if end == 0 { (0, k.ta) } else { (1, k.tb) };
        *first.param_of_end_mut(1 - at_tip) = c.param_of_end(end);
        *first.point_of_end_mut(1 - at_tip) = begin;
        *first.param_of_end_mut(at_tip) = t;
        *first.point_of_end_mut(at_tip) = tip;
        self.add_chain(first);
        // The order round both ends is looked for anew.
        for around in &mut self.around {
            around.remove(&begin);
            around.remove(&tip);
        }
    }

    fn is_line_on_face(&self, i: usize) -> bool {
        let c = &self.chains[i];
        let [left, right] = &c.e[c.m];
        c.kind == Kind::Shared && face_of(left).is_some() && face_of(left) == face_of(right)
    }

    /// Whether a line in which a face crosses itself ends there with its two sides apart on the face. In the middle of a
    /// face it can only end in a tip, where they come together.
    fn is_open_end(&self, (i, end): (usize, usize)) -> bool {
        let c = &self.chains[i];
        let Some(face) = face_of(&c.e[c.m][0]).filter(|_| self.is_line_on_face(i)) else {
            return false;
        };
        let g = &c.lo;
        let q = if end == 0 { &g.qa } else { &g.qb };
        let [Some(a), Some(b)] = [true, false].map(|left| q.get(self.pc_index(i, left))) else {
            return false;
        };
        let s = &self.faces[face];
        a.distance(b) > SLIT * (s.u1 - s.u0).max(s.v1 - s.v0)
    }

    /// Puts the borders round joined corners in the order in which they leave the corner, looked at from further away.
    /// Directions over a hundred-millionth of a mm say nothing, and what was joined to one of its points can be missing at
    /// another. The faces tell whether an order is right: between two borders that follow each other there is one face.
    pub(super) fn sort_corners(&mut self) {
        let n = self.merged_into.len();
        let mut leaving = vec![Vec::new(); n]; // corner -> half chains that leave it
        for q in 0..2 * self.chains.len() {
            if self.is_alive(q / 2) {
                leaving[self.node_of(self.from(q))].push(q);
            }
        }
        let mut points = vec![Vec::new(); n]; // corner -> its points
        for v in 0..n {
            points[self.node_of(v)].push(v);
        }
        for (v, here) in leaving.iter().enumerate() {
            occt_parallel::tick();
            let Some(order) = self.sorted_corner(v, here) else {
                continue;
            };
            for (around, order) in self.around.iter_mut().zip(order) {
                for p in &points[v] {
                    around.remove(p);
                }
                if !order.is_empty() {
                    around.insert(v, order);
                }
            }
            for &q in here {
                *self.chains[q / 2].point_of_end_mut(q & 1) = v;
            }
            // It lies in one point now: nothing goes on through what had no length there.
            for i in 0..self.chains.len() {
                if self.life[i] == Life::Point && self.node_of(self.chains[i].va) == v {
                    self.life[i] = Life::Gone;
                }
            }
        }
    }

    /// The order round corner `v` in both directions, None where it is right as it is. `here` leaves the corner.
    fn sorted_corner(&self, v: usize, here: &[usize]) -> Option<[Vec<usize>; 2]> {
        let mut order = [Vec::new(), Vec::new()];
        let mut wrong = false;
        for (m, order) in order.iter_mut().enumerate() {
            let here: Vec<usize> = here
                .iter()
                .copied()
                .filter(|q| self.borders_in(q / 2, m))
                .collect();
            if here.is_empty() {
                continue;
            }
            *order = match self.round_as_it_is(v, &here, m) {
                Round::Fits(round) => round,
                Round::Several => return None,
                Round::Wrong => {
                    wrong = true;
                    self.round_by_angle(&here, m)?
                }
            };
        }
        wrong.then_some(order)
    }

    fn round_as_it_is(&self, v: usize, here: &[usize], m: usize) -> Round {
        let next = |q: usize| {
            self.following(q ^ 1, m).filter(|&n| {
                self.node_of(self.from(n)) == v
                    && face_of(self.right_end(q, m)) == face_of(self.left_end(n, m))
            })
        };
        let mut round = vec![here[0]];
        let mut last = here[0];
        loop {
            let Some(n) = next(last).filter(|_| round.len() <= here.len()) else {
                return Round::Wrong;
            };
            if n == here[0] {
                break;
            }
            round.push(n);
            last = n;
        }
        if round.len() < here.len() {
            return if here.iter().all(|&q| next(q).is_some()) {
                Round::Several
            } else {
                Round::Wrong
            };
        }
        round.reverse();
        Round::Fits(round)
    }

    /// The order of `here`, looked at from further and further away until the faces fit.
    fn round_by_angle(&self, here: &[usize], m: usize) -> Option<Vec<usize>> {
        [1e-5, 1e-4, 1e-3, 1e-2, 1e-6].into_iter().find_map(|r| {
            let way = |&q: &usize| {
                let c = &self.chains[q / 2];
                let o = self.curve_xy(c.curve, c.param_of_end(q & 1));
                Way {
                    angle: self.angle_at(q, o, r, 50),
                    q,
                    left: face_of(self.left_end(q, m)),
                    right: face_of(self.right_end(q, m)),
                }
            };
            Search::run(here.iter().map(way).collect())
        })
    }

    /// Stretches without a length join their two ends, and the walk along the borders goes on through them. Where they close
    /// a ring, one of them is one too many: it would hide what is attached inside.
    fn open_rings(&mut self, m: usize, used: &mut [bool]) {
        let mut groups = BTreeMap::new();
        for i in 0..self.chains.len() {
            if self.life[i] != Life::Point || !self.borders_in(i, m) {
                continue;
            }
            let ends = [self.chains[i].va, self.chains[i].vb];
            let [a, b] = ends.map(|v| group_of(&mut groups, v));
            if a != b {
                groups.insert(a, b);
                continue;
            }
            for v in ends {
                if let Some(l) = self.around[m].get_mut(&v) {
                    l.retain(|q| q / 2 != i);
                }
            }
            used[2 * i] = true;
            used[2 * i + 1] = true;
        }
    }

    /// Fills `loops`, `loop_region`.
    fn trace_loops(&mut self) -> Step {
        for m in 0..2 {
            let mut used = vec![false; 2 * self.chains.len()];
            self.open_rings(m, &mut used);
            for start in 0..used.len() {
                if used[start]
                    || !self.borders_in(start / 2, m)
                    || self.life[start / 2] == Life::Gone
                {
                    continue;
                }
                let (mut round, mut q, mut n) = (Vec::new(), start, 0);
                loop {
                    occt_parallel::tick();
                    used[q] = true;
                    if self.is_alive(q / 2) {
                        round.push(q);
                    }
                    let Some(next) = self.next_round(q, m).filter(|_| n <= used.len()) else {
                        let c = &self.chains[q / 2];
                        let v = self.node_of(if q & 1 == 1 { c.va } else { c.vb });
                        let way = ["below", "above"][m];
                        wrong_at!(
                            self.node_xy[v],
                            only(m),
                            "borders seen from {way} do not connect"
                        );
                    };
                    n += 1;
                    q = next;
                    if q == start {
                        break;
                    }
                }
                let Some(&first) = round.first() else {
                    continue;
                };
                let End { reg, h, .. } = *self.left_end(first, m);
                if h.is_some() {
                    self.loops[m].push(round);
                    self.loop_region[m].push(reg);
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use occt_geom::geom2d::Line2d;
    use occt_geom::Line;
    use occt_gp::{gp, Dir2d, Pnt, Pnt2d};

    use super::super::locate::tests::square;
    use super::super::{Curve, CurveSide, Fitted, Hit, Place, SrcEdge};
    use super::*;

    fn end(face: Option<usize>, reg: usize) -> End {
        let h = face.map(|face| Hit {
            face,
            u: 0.0,
            v: 0.0,
            z: 0.0,
            sgn: -1,
        });
        End {
            reg,
            h,
            ..End::default()
        }
    }

    fn chain(va: usize, vb: usize, left: End, right: End) -> Chain {
        Chain {
            va,
            vb,
            e: [[left, right], [End::default(); 2]],
            ..Chain::default()
        }
    }

    /// Three borders from point 0 on the left to point 1 on the right, one above the other: faces 11 and 12 between them.
    fn three() -> Sweep {
        let (outside, above, below) = (end(None, 0), end(Some(11), 1), end(Some(12), 2));
        let mut s = Sweep {
            chains: vec![
                chain(0, 1, outside, above),
                chain(0, 1, above, below),
                chain(0, 1, below, outside),
            ],
            life: vec![Life::Alive; 3],
            merged_into: (0..2).collect(),
            node_xy: vec![[0.0, 0.0], [1.0, 0.0]],
            ..Sweep::default()
        };
        s.around[0].insert(0, vec![4, 2, 0]);
        s.around[0].insert(1, vec![1, 3, 5]);
        s
    }

    #[test]
    fn a_line_in_one_face_with_nothing_on_it_is_dropped() -> Step {
        let mut s = three();
        s.faces = vec![square()];
        for c in &mut s.chains {
            for h in c.e[0].iter_mut().filter_map(|end| end.h.as_mut()) {
                h.face = 0;
            }
        }
        (s.chains[1].kind, s.chains[1].flat) = (Kind::Wall, Some(Default::default()));
        assert!(s.drop_flat());
        assert_eq!(s.life, [Life::Alive, Life::Gone, Life::Alive]);
        s.trace_loops()?;
        assert_eq!(s.loops, [vec![vec![1, 4]], vec![]]);
        assert_eq!(s.loop_region, [vec![1], vec![]]);
        Ok(())
    }

    /// Seen from below: face 1 in front, then a region of face 0 between a wall and an outline, over the same two points of
    /// the map. On face 0 the border at the wall is the line `y = 0`, the one at the outline runs `wide` beside it.
    fn beside_an_outline(kind: Kind, wide: f64) -> Sweep {
        let line = |y: f64| {
            let c = Line::from_pnt_dir(Pnt::new(0.0, y, 0.0), gp::DX);
            let on = Line2d::from_pnt_dir(Pnt2d::new(0.0, y), Dir2d::DX);
            Fitted {
                c: Some(Arc::new(c.into())),
                t1: 1.0,
                pc: vec![Some(Arc::new(on.into()))],
                ..Fitted::default()
            }
        };
        let (front, behind) = (end(Some(1), 1), end(Some(0), 2));
        let wall = Chain {
            kind: Kind::Wall,
            inside_left: true,
            lo: line(0.0),
            hi: line(0.0),
            drawn: Some((0.0, 1.0)),
            ..chain(0, 1, front, behind)
        };
        let outline = Chain {
            kind,
            inside_left: true,
            lo: line(-wide),
            hi: line(-wide),
            drawn: Some((0.0, 1.0)),
            ..chain(0, 1, behind, end(None, 0))
        };
        let mut s = Sweep {
            chains: vec![outline, wall],
            life: vec![Life::Alive; 2],
            merged_into: (0..2).collect(),
            faces: vec![square(), square()],
            ..Sweep::default()
        };
        s.around[0].insert(0, vec![0, 2]);
        s.around[0].insert(1, vec![3, 1]);
        s
    }

    #[test]
    fn a_region_between_two_borders_on_one_line_is_dropped() {
        let mut s = beside_an_outline(Kind::Outline, 0.0);
        assert!(s.drop_empty());
        // The outline stays, now beside the face in front, and is drawn anew.
        assert_eq!(s.life, [Life::Alive, Life::Gone]);
        let [left, right] = &s.chains[0].e[0];
        assert_eq!([face_of(left), face_of(right)], [Some(1), None]);
        assert_eq!((left.reg, s.chains[0].drawn), (1, None));
        assert_eq!((&s.around[0][&0], &s.around[0][&1]), (&vec![0], &vec![1]));
        assert!(!s.drop_empty());
        let mut s = beside_an_outline(Kind::Outline, 1e-9);
        assert!(!s.drop_empty());
        assert_eq!(s.life, [Life::Alive; 2]);
    }

    #[test]
    fn only_a_recess_within_both_fit_and_corner_error_is_a_line() {
        let recess = |width, miss| {
            let mut s = beside_an_outline(Kind::Wall, width);
            s.options.grown = true;
            s.chains[0].inside_left = false;
            s.chains[0].hi.dev = 1e-6;
            s.chains[1].hi.dev = 1e-6;
            s.node_xy = vec![[0.0, 0.0], [1.0, 0.0]];
            s.fill_table();
            for c in &mut s.table.corners {
                c.off = miss;
            }
            s
        };
        let mut s = recess(1e-6, 2e-6);
        assert!(s.is_one_line([0, 3], 0));
        let mut sides = s.chains[0].e[0].map(|e| e.o);
        sides[0].k = Some(0);
        s.chains[0].flat = Some(sides);
        assert!(!s.is_one_line([0, 3], 0));
        s.chains[0].flat = None;
        s.chains[0].inside_left = true;
        assert!(!s.is_one_line([0, 3], 0));
        assert!(!recess(1e-5, 1e-4).is_one_line([0, 3], 0));
        assert!(!recess(3e-6, 2e-6).is_one_line([0, 3], 0));
        assert!(!recess(1e-6, 8e-7).is_one_line([0, 3], 0));
        let mut bounded = recess(2.5e-5, 1e-4);
        for chain in &mut bounded.chains {
            chain.hi.dev = 1.5e-5;
        }
        assert!(!bounded.is_one_line([0, 3], 0));
        assert!(recess(2.5e-6, 4e-6).is_one_line([0, 3], 0));
        assert!(!recess(1e-6, 0.0).is_one_line([0, 3], 0));
    }

    #[test]
    fn a_short_wall_is_split_only_outside_its_corners() {
        let wall = |off| {
            let mut s = beside_an_outline(Kind::Outline, 1.0);
            let line = Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), gp::DX);
            s.curves.push(Curve {
                c: Some(Arc::new(line.into())),
                tb: 1e-4,
                ..Curve::default()
            });
            s.node_xy = vec![[0.0, 0.0], [1e-4, 0.0]];
            s.map.points = s.node_xy.clone();
            s.chains[1].tb = 1e-4;
            s.chains[1].split = Some(4e-5);
            s.fill_table();
            s.table.corners.iter_mut().for_each(|c| c.off = off);
            s
        };
        let mut s = wall(1e-7);
        assert!(s.divide_crossed());
        assert_eq!(s.node_xy[2], [4e-5, 0.0]);
        assert_eq!((s.chains[1].vb, s.chains[2].va), (2, 2));
        assert_eq!(s.around[0][&2], [3, 4]);
        assert!(!wall(4e-5).divide_crossed());
    }

    #[test]
    fn a_wall_that_turned_out_to_be_an_edge_is_not_taken_for_a_corner() {
        // Two stretches of an edge, 5e-6 mm long. The first was drawn as a wall, and one of its two sheets stands so nearly
        // upright that the corners were only known to 2e-5 mm.
        const LONG: f64 = 5e-6;
        let line = Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), gp::DX);
        let stretch = |v: usize, kind: Kind| Chain {
            kind,
            flat: (kind == Kind::Wall).then(Default::default),
            tb: LONG,
            drawn: Some((0.0, LONG)),
            ..chain(v, v + 1, end(Some(0), 1), end(Some(1), 2))
        };
        let mut s = Sweep {
            curves: vec![Curve {
                c: Some(Arc::new(line.into())),
                tb: LONG,
                ..Curve::default()
            }],
            chains: vec![stretch(0, Kind::Wall), stretch(1, Kind::Shared)],
            life: vec![Life::Alive; 2],
            merged_into: (0..3).collect(),
            faces: vec![square(), square()],
            ..Sweep::default()
        };
        for (v, round) in [(0, vec![0]), (1, vec![2, 1]), (2, vec![3])] {
            s.around[0].insert(v, round);
        }
        let known_to = |s: &mut Sweep, off: f64| {
            s.fill_table();
            assert_eq!(
                s.corners_of(0)
                    .filter(|&x| s.corners_of(1).any(|y| x == y))
                    .count(),
                2
            );
            s.table.corners.iter_mut().for_each(|c| c.off = off);
        };
        known_to(&mut s, 2e-5);
        assert!(s.drop_flat());
        assert_eq!((s.chains[0].kind, s.chains[0].drawn), (Kind::Shared, None));
        assert!(!s.drop_within_corners());
        assert_eq!(s.life, [Life::Alive; 2]);
        s.chains[0].drawn = Some((0.0, LONG));
        known_to(&mut s, 0.0);
        assert!(!s.drop_within_corners());
        known_to(&mut s, 2e-5);
        assert!(s.drop_within_corners());
        assert_eq!(s.life, [Life::Point; 2]);
    }

    #[test]
    fn a_tongue_without_a_width_is_dropped() {
        // The two lower borders run over one line, with the same two faces beside them the other way round.
        let tongue = |to: f64| {
            let line = Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), gp::DX);
            let mut s = three();
            s.curves = vec![Curve {
                c: Some(Arc::new(line.into())),
                tb: 1.0,
                ..Curve::default()
            }];
            s.chains[2] = chain(0, 1, end(Some(12), 2), end(Some(11), 1));
            for (c, tb) in s.chains.iter_mut().zip([0.5, 1.0, to]) {
                c.tb = tb;
            }
            s.drop_doubled();
            s
        };
        let s = tongue(1.0);
        assert_eq!(s.life, [Life::Alive, Life::Gone, Life::Gone]);
        assert_eq!(s.around[0][&0], [0]);
        assert_eq!(tongue(0.9).life, [Life::Alive; 3]);
    }

    #[test]
    fn a_wall_that_runs_out_right_before_its_tip_ends_there() {
        // Along x up to here. Another border of the same region ends beside that place, 4e-4 mm away.
        const TO: f64 = 1.0 - 5e-7;
        let ended = |tip: f64| {
            let line = |x: f64, y: f64, way| {
                let line = Line::from_pnt_dir(Pnt::new(x, y, 0.0), way);
                Curve {
                    c: Some(Arc::new(line.into())),
                    tb: tip,
                    ..Curve::default()
                }
            };
            let in_face = || end(Some(11), 1);
            let mut wall = chain(0, 1, in_face(), in_face());
            (wall.kind, wall.tb) = (Kind::Wall, TO);
            let mut other = chain(2, 3, in_face(), in_face());
            (other.curve, other.tb) = (1, tip);
            let mut s = Sweep {
                curves: vec![line(0.0, 0.0, gp::DX), line(1.0, 4e-4, gp::DY)],
                chains: vec![wall, other],
                life: vec![Life::Alive; 2],
                merged_into: (0..4).collect(),
                node_xy: vec![[0.0, 0.0], [TO, 0.0], [1.0, 4e-4], [1.0, 4e-4 + tip]],
                ..Sweep::default()
            };
            for v in 0..4 {
                s.around[0].insert(v, vec![v]);
            }
            s.join_ends();
            (s.chains[0].tb, s.node_of(1) == s.node_of(2))
        };
        assert_eq!(ended(1.0), (1.0, false));
        assert_eq!(ended(1.5), (TO, true));
    }

    /// Along x a line in which face 11 crosses itself goes to its tip at 1, and the cut from there to 2 is seen from 1.1 on.
    /// Beside them a wall of that face between the points 4 and 5.
    fn a_tip_and_its_cut(wall: [usize; 2]) -> Sweep {
        let mut s = Sweep {
            v0: vec![0, 1],
            v1: vec![1, 3],
            life: vec![Life::Alive; 3],
            merged_into: (0..6).collect(),
            node_xy: [0.0, 1.0, 1.1, 2.0, 3.0, 4.0].map(|x| [x, 0.0]).into(),
            ..Sweep::default()
        };
        // Both sides of the cut are at one place of the face.
        for (from, apart) in [(0.0, 0.5), (1.0, 0.0)] {
            let line = Line::from_pnt_dir(Pnt::new(from, 0.0, 0.0), gp::DX);
            let c: occt_geom::HCurve = Arc::new(line.into());
            let side = |y: f64| CurveSide {
                face: 11,
                sgn: -1,
                pc: Some(Arc::new(
                    Line2d::from_pnt_dir(Pnt2d::new(from, y), Dir2d::DX).into(),
                )),
                left: y > 0.0,
            };
            s.curves.push(Curve {
                edge: s.edges.len(),
                c: Some(c.clone()),
                tb: 1.0,
                s: vec![side(apart), side(-apart)],
                ..Curve::default()
            });
            s.edges.push(SrcEdge {
                v: None,
                e: occt_topo::Edge::default(),
                c,
                f: 0.0,
                l: 1.0,
                ce: Vec::new(),
                tol: 0.0,
                trace: None,
            });
        }
        let on_face = |va: usize, vb: usize, kind: Kind, curve: usize, ta: f64| Chain {
            kind,
            curve,
            ta,
            tb: 1.0,
            ..chain(va, vb, end(Some(11), 1), end(Some(11), 1))
        };
        s.chains = vec![
            on_face(0, 1, Kind::Shared, 0, 0.0),
            on_face(2, 3, Kind::Shared, 1, 0.1),
            on_face(wall[0], wall[1], Kind::Wall, 0, 0.0),
        ];
        s
    }

    #[test]
    fn a_line_in_a_face_does_not_end_in_the_middle_of_it() {
        let mut s = a_tip_and_its_cut([4, 5]);
        assert!(s.begin_cuts());
        let first = &s.chains[3];
        assert_eq!([first.va, first.vb, first.curve], [1, 2, 1]);
        assert_eq!([first.ta, first.tb], [0.0, 0.1]);
        assert_eq!(s.life, [Life::Alive; 4]);
        assert!(!s.begin_cuts());
        // A wall from the line to the cut: the tip lies behind it.
        let mut s = a_tip_and_its_cut([2, 0]);
        assert!(s.begin_cuts());
        assert_eq!(s.life, [Life::Gone, Life::Alive, Life::Alive]);
        assert!(!s.begin_cuts());
    }

    #[test]
    fn the_tip_of_a_line_and_the_end_of_its_fold_are_one_corner() {
        // A wall inside of face 11 ends a hair beside the place where a line in which that face crosses itself begins.
        let on_face = |va: usize, vb: usize, kind: Kind, face: usize| Chain {
            kind,
            ..chain(va, vb, end(Some(face), 1), end(Some(face), 1))
        };
        let joined = |face: usize| {
            let mut s = Sweep {
                chains: vec![
                    on_face(0, 1, Kind::Wall, 11),
                    on_face(2, 3, Kind::Shared, face),
                ],
                life: vec![Life::Alive; 2],
                merged_into: (0..4).collect(),
                node_xy: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1e-5], [2.0, 0.0]],
                ..Sweep::default()
            };
            for (v, q) in [(0, 0), (1, 1), (2, 2), (3, 3)] {
                s.around[0].insert(v, vec![q]);
            }
            let any = s.join_tips();
            (any, [0, 1, 2, 3].map(|v| s.node_of(v)))
        };
        assert_eq!(joined(11), (true, [0, 1, 1, 3]));
        assert_eq!(joined(12), (false, [0, 1, 2, 3]));
    }

    #[test]
    fn a_loop_goes_round_each_region_that_has_a_face() -> Step {
        let mut s = three();
        s.trace_loops()?;
        assert_eq!(s.loops, [vec![vec![1, 2], vec![3, 4]], vec![]]);
        assert_eq!(s.loop_region, [vec![1, 2], vec![]]);
        Ok(())
    }

    #[test]
    fn what_a_ring_without_a_length_hides_is_found() -> Step {
        let mut s = three();
        // At point 0, in the region of face 11: a ring that became a point, and in it one that did not.
        s.chains
            .push(chain(0, 0, end(Some(11), 1), end(Some(11), 1)));
        s.chains
            .push(chain(0, 0, end(Some(13), 3), end(Some(11), 1)));
        s.life.extend([Life::Point, Life::Alive]);
        s.around[0].insert(0, vec![4, 2, 6, 8, 9, 7, 0]);
        s.trace_loops()?;
        assert_eq!(s.loops[0], [vec![1, 9, 2], vec![3, 4], vec![8]]);
        assert_eq!(s.loop_region[0], [1, 2, 3]);
        Ok(())
    }

    #[test]
    fn borders_that_do_not_connect_are_an_error() {
        let mut s = three();
        s.around[0].insert(1, vec![1, 3]);
        let Err(Stop::Wrong(what, Some(Place::Seen(at, seen)))) = s.trace_loops() else {
            panic!("a loop goes on through a corner that does not list it");
        };
        assert!(
            what.ends_with("do not connect near 1.00000 0.00000"),
            "{what}"
        );
        assert_eq!((at, seen), ([1.0, 0.0], [true, false]));
    }

    #[test]
    fn a_corner_is_in_order_where_one_face_lies_between_each_border_and_the_next() {
        let mut s = three();
        assert!(matches!(s.round_as_it_is(0, &[0, 2, 4], 0), Round::Fits(l) if l == [4, 2, 0]));
        assert!(s.sorted_corner(0, &[0, 2, 4]).is_none());
        s.around[0].insert(0, vec![2, 4, 0]);
        assert!(matches!(s.round_as_it_is(0, &[0, 2, 4], 0), Round::Wrong));
        s.around[0].insert(0, vec![4, 0]);
        assert!(matches!(s.round_as_it_is(0, &[0, 2, 4], 0), Round::Wrong));
    }

    #[test]
    fn faces_tell_the_order_of_borders_that_leave_in_one_direction() {
        let way = |q, angle, left, right| Way {
            angle,
            q,
            left: Some(left),
            right: Some(right),
        };
        let flat = |angles: [f64; 3]| {
            let [a, b, c] = angles;
            Search::run(vec![way(0, a, 1, 3), way(1, b, 3, 2), way(2, c, 2, 1)])
        };
        assert_eq!(flat([0.0; 3]), Some(vec![0, 2, 1]));
        assert_eq!(flat([0.0, 2.0, 1.0]), Some(vec![0, 2, 1]));
        assert_eq!(flat([0.0, 1.0, 2.0]), None);
        assert_eq!(Search::run(vec![way(5, 1.0, 4, 4)]), Some(vec![5]));
        assert_eq!(Search::run(vec![way(5, 1.0, 4, 3)]), None);
    }

    #[test]
    fn points_that_were_joined_are_one_group() {
        let mut to = BTreeMap::new();
        for (a, b) in [(1, 2), (3, 4), (2, 4)] {
            let (a, b) = (group_of(&mut to, a), group_of(&mut to, b));
            to.insert(a, b);
        }
        assert_eq!(group_of(&mut to, 1), group_of(&mut to, 3));
        assert_ne!(group_of(&mut to, 1), group_of(&mut to, 5));
    }
}
