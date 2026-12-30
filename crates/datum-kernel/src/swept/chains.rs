//! The borders joined to chains from one branching point to the next.

use std::collections::{BTreeMap, BTreeSet};

use super::locate::between;
use super::{distance, each, only, wrong_at, Chain, End, Hit, Kind, Life, Side, Step, Sweep, Vec2};

/// Of the two ends of a chain, 0 is where its curve begins. Half chain `q` starts at end `q & 1`.
impl Chain {
    pub(super) fn param_of_end(&self, end: usize) -> f64 {
        if end == 1 {
            self.tb
        } else {
            self.ta
        }
    }
    pub(super) fn param_of_end_mut(&mut self, end: usize) -> &mut f64 {
        if end == 1 {
            &mut self.tb
        } else {
            &mut self.ta
        }
    }
    pub(super) fn point_of_end(&self, end: usize) -> usize {
        if end == 1 {
            self.vb
        } else {
            self.va
        }
    }
    pub(super) fn point_of_end_mut(&mut self, end: usize) -> &mut usize {
        if end == 1 {
            &mut self.vb
        } else {
            &mut self.va
        }
    }
    pub(super) fn turn(&mut self) {
        for e in &mut self.e {
            e.swap(0, 1);
        }
        self.h.reverse();
        for h in &mut self.h {
            *h ^= 1;
        }
        self.inside_left = !self.inside_left;
    }
}

/// What a stretch is the border of. Where it is the same on both sides of a point, one chain goes on through it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Signature {
    kind: Kind,
    /// Left and right of it. Of an outline only the side of the solid, as seen from below.
    sides: [Side; 2],
    /// Of an outline, as seen from above.
    upper: Side,
    curve: usize,
    /// Of an outline: the solid lies to its left. Of a wall: the sheet in front does.
    inside_left: bool,
}

impl Signature {
    fn turned(mut self) -> Signature {
        self.sides.swap(0, 1);
        if self.kind != Kind::Shared {
            self.inside_left = !self.inside_left;
        }
        self
    }
    fn along(self, h: usize) -> Signature {
        if h & 1 == 1 {
            self.turned()
        } else {
            self
        }
    }
}

/// Per segment and direction; none where there is no border.
type Signatures = [[Option<Signature>; 2]];

impl Sweep {
    /// Fills `chains`, `around`.
    pub fn make_chains(&mut self) -> Step {
        let (segments, points) = (self.map.segments.len(), self.map.points.len());
        let signs = each(segments, |e| [0, 1].map(|m| self.signature(e, m)));
        let mut breaks = [self.breaks(&signs, 0)?, self.breaks(&signs, 1)?];
        // An outline is one chain for both directions.
        for v in 0..points {
            let outline =
                |&h: &usize| self.kinds[0][h / 2] == Kind::Outline && self.border[0][h / 2];
            if (breaks[0][v] || breaks[1][v]) && self.map.out[v].iter().any(outline) {
                breaks[0][v] = true;
                breaks[1][v] = true;
            }
        }
        let mut chains = Vec::new();
        for m in 0..2 {
            let mut used = vec![false; segments];
            let begins =
                |e: usize| self.border[m][e] && !(m == 1 && self.kinds[1][e] == Kind::Outline);
            for v in 0..points {
                if !breaks[m][v] {
                    continue;
                }
                for &h in &self.map.out[v] {
                    if begins(h / 2) && !used[h / 2] {
                        chains.push(self.chain_from(h, m, &signs, &breaks[m], &mut used)?);
                    }
                }
            }
            // What is left are rings without a branching point.
            for e in 0..segments {
                if begins(e) && !used[e] {
                    let v = self.map.segments[e].a;
                    breaks[m][v] = true;
                    if self.kinds[m][e] == Kind::Outline {
                        breaks[1][v] = true;
                    }
                    chains.push(self.chain_from(2 * e, m, &signs, &breaks[m], &mut used)?);
                }
            }
        }
        self.chains = chains;
        self.rotations();
        Ok(())
    }

    /// None where segment `e` is no border.
    fn signature(&self, e: usize, m: usize) -> Option<Signature> {
        if !self.border[m][e] {
            return None;
        }
        let (left, right) = (self.map.region[2 * e], self.map.region[2 * e + 1]);
        let kind = self.kinds[m][e];
        let mut r = Signature {
            kind,
            sides: [Side::default(); 2],
            upper: Side::default(),
            curve: 0,
            inside_left: false,
        };
        let curve = if kind == Kind::Outline {
            r.inside_left = self.covered[left];
            let side = usize::from(!r.inside_left);
            r.sides[side] = self.owners[0][e][side];
            r.upper = self.owners[1][e][side];
            r.sides[side].k.or(r.upper.k)
        } else {
            r.sides = self.owners[m][e];
            r.sides[0].face = self.visible[m][left].map(|h| h.face);
            r.sides[1].face = self.visible[m][right].map(|h| h.face);
            let (a, b) = (r.sides[0].k, r.sides[1].k);
            if kind == Kind::Shared {
                a.or(b)
            } else {
                let (x, y) = (self.border_height(e, m, 0), self.border_height(e, m, 1));
                r.inside_left = if m == 1 { x > y } else { x < y };
                if r.inside_left {
                    a.or(b)
                } else {
                    b.or(a)
                }
            }
        };
        r.curve = curve.or(self.map.segments[e].tags.first().map(|t| t.k))?;
        Some(r)
    }

    /// The points where chains of direction `m` end: branching points, and those where a border becomes another one.
    fn breaks(&self, signs: &Signatures, m: usize) -> Step<Vec<bool>> {
        let mut breaks = vec![false; self.map.points.len()];
        for (v, ends) in breaks.iter_mut().enumerate() {
            let out: Vec<usize> = self.map.out[v]
                .iter()
                .copied()
                .filter(|h| self.border[m][h / 2])
                .collect();
            if out.is_empty() {
                continue;
            }
            let &[h, g] = out.as_slice() else {
                *ends = true;
                continue;
            };
            let (Some(a), Some(b)) = (signs[h / 2][m], signs[g / 2][m]) else {
                let p = self.map.points[v];
                wrong_at!(p, only(m), "a border of the map belongs to no curve");
            };
            let (a, b) = (a.along(h ^ 1), b.along(g));
            if a != b {
                *ends = true;
                continue;
            }
            // The curve has to go on through the point as well.
            let at = |h: usize, v: usize| self.tag_param(h / 2, a.curve, v);
            if let (Some(t0), Some(t1), Some(t2), Some(t3)) = (
                at(h, self.map.head(h)),
                at(h, v),
                at(g, v),
                at(g, self.map.head(g)),
            ) {
                let r = self.curves[a.curve].tb - self.curves[a.curve].ta;
                *ends = (t1 - t2).abs() > 1e-3 * r || (t1 - t0) * (t3 - t2) <= 0.0;
            }
        }
        Ok(breaks)
    }

    /// The chain from half edge `h0` up to the next break.
    fn chain_from(
        &self,
        h0: usize,
        m: usize,
        signs: &Signatures,
        breaks: &[bool],
        used: &mut [bool],
    ) -> Step<Chain> {
        let from = self.map.points[self.map.tail(h0)];
        let Some(sign) = signs[h0 / 2][m] else {
            wrong_at!(from, only(m), "a border of the map belongs to no curve");
        };
        let mut sign = sign.along(h0);
        let mut c = Chain {
            m,
            kind: self.kinds[m][h0 / 2],
            curve: sign.curve,
            ..Chain::default()
        };
        let mut h = h0;
        loop {
            occt_parallel::tick();
            used[h / 2] = true;
            c.h.push(h);
            let v = self.map.head(h);
            if breaks[v] {
                break;
            }
            let on = self.map.out[v]
                .iter()
                .find(|&&g| self.border[m][g / 2] && !used[g / 2]);
            let Some(&g) = on else { break };
            h = g;
        }
        (c.va, c.vb) = (self.map.tail(h0), self.map.head(h));
        let ends = (
            self.tag_param(h0 / 2, c.curve, c.va),
            self.tag_param(h / 2, c.curve, c.vb),
        );
        let (Some(ta), Some(tb)) = ends else {
            wrong_at!(from, only(m), "a border leaves its curve");
        };
        (c.ta, c.tb) = (ta, tb);
        if c.ta > c.tb {
            c.turn();
            std::mem::swap(&mut c.va, &mut c.vb);
            std::mem::swap(&mut c.ta, &mut c.tb);
            sign = sign.turned();
        }
        c.inside_left = sign.inside_left;
        let middle = c.h[c.h.len() / 2];
        let regions = [self.map.region[middle], self.map.region[middle ^ 1]];
        for d in 0..2 {
            if c.kind == Kind::Outline || d == m {
                for (e, &region) in c.e[d].iter_mut().zip(&regions) {
                    e.reg = self.region_of[d][region];
                    e.h = self.visible[d][region];
                }
            }
        }
        if c.kind == Kind::Outline {
            let side = usize::from(!c.inside_left);
            c.e[0][side].o = sign.sides[side];
            c.e[1][side].o = sign.upper;
        } else {
            c.e[m][0].o = sign.sides[0];
            c.e[m][1].o = sign.sides[1];
        }
        Ok(c)
    }

    /// Fills `around`: the half chains round every point, in the order of the map.
    fn rotations(&mut self) {
        self.around = [0, 1].map(|m| {
            let mut starts = vec![None; 2 * self.map.segments.len()];
            let mut points = BTreeSet::new();
            for (i, c) in self.chains.iter().enumerate() {
                if !self.borders_in(i, m) {
                    continue;
                }
                if let (Some(&first), Some(&last)) = (c.h.first(), c.h.last()) {
                    starts[first] = Some(2 * i);
                    starts[last ^ 1] = Some(2 * i + 1);
                }
                points.extend([c.va, c.vb]);
            }
            let mut around = BTreeMap::new();
            for v in points {
                let out: Vec<usize> = self.map.out[v].iter().filter_map(|&h| starts[h]).collect();
                if !out.is_empty() {
                    around.insert(v, out);
                }
            }
            around
        });
    }

    pub fn from(&self, q: usize) -> usize {
        self.chains[q / 2].point_of_end(q & 1)
    }
    pub fn to(&self, q: usize) -> usize {
        self.from(q ^ 1)
    }
    /// None if curve `k` does not run where half chain `q` starts.
    pub fn param_at(&self, q: usize, k: usize) -> Option<f64> {
        let c = &self.chains[q / 2];
        if k == c.curve {
            return Some(c.param_of_end(q & 1));
        }
        let h = if q & 1 == 1 {
            c.h.last()? ^ 1
        } else {
            *c.h.first()?
        };
        self.tag_param(h / 2, k, self.map.tail(h))
    }
    pub fn left_end(&self, q: usize, m: usize) -> &End {
        &self.chains[q / 2].e[m][q & 1]
    }
    pub fn right_end(&self, q: usize, m: usize) -> &End {
        &self.chains[q / 2].e[m][1 - (q & 1)]
    }
    /// The border that curve `k` is for the face of `h`, as seen in direction `m`.
    pub fn own_of(&self, k: usize, h: &Hit, m: usize) -> Side {
        let sgn = if m == 1 { 1 } else { -1 };
        let ks = self.curves[k]
            .s
            .iter()
            .rposition(|s| s.face == h.face && s.sgn == sgn);
        Side {
            face: Some(h.face),
            k: ks.map(|_| k),
            ks: ks.unwrap_or(0),
        }
    }
    pub fn kill(&mut self, i: usize) {
        self.life[i] = Life::Point;
        self.merge(self.chains[i].va, self.chains[i].vb);
    }
    pub(super) fn merge(&mut self, a: usize, b: usize) {
        let (a, b) = (self.node_of(a), self.node_of(b));
        if a != b {
            self.merged_into[a.max(b)] = a.min(b);
        }
    }
    /// No segment of the map ends in the new point.
    pub(super) fn add_point(&mut self, xy: Vec2) -> usize {
        self.map.points.push(xy);
        self.map.out.push(Vec::new());
        self.merged_into.push(self.merged_into.len());
        self.map.points.len() - 1
    }
    pub(super) fn add_chain(&mut self, c: Chain) -> usize {
        self.chains.push(c);
        self.life.push(Life::Alive);
        self.chains.len() - 1
    }
    pub fn borders_in(&self, c: usize, m: usize) -> bool {
        self.chains[c].kind == Kind::Outline || self.chains[c].m == m
    }
    /// Half chain `q` begins at point `v` now, at `t` if it runs on curve `k`.
    pub fn set_start(&mut self, q: usize, v: usize, t: f64, k: usize) {
        let c = &mut self.chains[q / 2];
        *c.point_of_end_mut(q & 1) = v;
        if c.curve == k {
            *c.param_of_end_mut(q & 1) = t;
        }
    }

    /// A parameter of curve `k` near `p`, looked for from its end `t0` on.
    pub fn closest_guess(&self, k: usize, t0: f64, p: Vec2) -> f64 {
        let q = &self.curves[k];
        let other = if t0 == q.ta { q.tb } else { q.ta };
        let (mut best, mut near) = (t0, 1e300);
        for i in 0..=200 {
            occt_parallel::tick();
            let w = f64::from(i) / 200.0;
            let t = t0 + (other - t0) * w * w;
            let d = distance(self.curve_xy(k, t), p);
            if d < near {
                near = d;
                best = t;
            }
            if d > near * 4.0 + 0.1 {
                break;
            }
        }
        best
    }

    /// Fills `node_xy` and moves the ends of the chains there.
    pub fn place_nodes(&mut self) -> Step {
        // Where a junction was not moved back, its guest ends there and not at the curve's own end: curve, end, direction.
        let mut stay = BTreeSet::new();
        for (z, back) in self.junctions.iter().zip(&self.moved_back) {
            for (m, &back) in back.iter().enumerate() {
                if !back {
                    stay.insert((z.guest, z.gend, m));
                }
            }
        }
        let n = self.map.points.len();
        let nodes: Vec<usize> = (0..n).map(|v| self.node_of(v)).collect();
        let mut ends = vec![Vec::new(); n]; // node -> the chains there, and which end
        for (i, c) in self.chains.iter().enumerate() {
            if self.life[i] == Life::Alive {
                ends[nodes[c.va]].push((i, 0));
                ends[nodes[c.vb]].push((i, 1));
            }
        }
        let placed = each(n, |v| self.place_node(v, &ends[v], &nodes, &stay));
        self.node_xy = Vec::with_capacity(n);
        for ((xy, t), ends) in placed.into_iter().zip(&ends) {
            self.node_xy.push(xy);
            for (t, &(i, e)) in t.into_iter().zip(ends) {
                *self.chains[i].param_of_end_mut(e) = t;
            }
        }
        Ok(())
    }

    /// Where point `v` lies exactly, and the parameters there of the chains that end in it.
    fn place_node(
        &self,
        v: usize,
        ends: &[(usize, usize)],
        nodes: &[usize],
        stay: &BTreeSet<(usize, usize, usize)>,
    ) -> (Vec2, Vec<f64>) {
        occt_parallel::tick();
        let mut t: Vec<f64> = ends
            .iter()
            .map(|&(i, e)| self.chains[i].param_of_end(e))
            .collect();
        // Each once, and where they run through the point.
        let mut runs: Vec<(usize, f64)> = Vec::new();
        let mut xy = None;
        for (t, &(i, e)) in t.iter_mut().zip(ends) {
            let (c, k) = (&self.chains[i], &self.curves[self.chains[i].curve]);
            // Whether the curve ends here itself: at the same end as the chain, or else at its other one.
            let own = [e, 1 - e].into_iter().find_map(|e| {
                let (p, own) = if e == 1 {
                    (self.v1[c.curve], k.tb)
                } else {
                    (self.v0[c.curve], k.ta)
                };
                let here = !stay.contains(&(c.curve, e, c.m))
                    && nodes.get(p) == Some(&v)
                    && (*t - own).abs() <= 0.5 * (k.tb - k.ta);
                here.then_some(own)
            });
            if let Some(own) = own {
                *t = own;
                xy.get_or_insert_with(|| self.curve_xy(c.curve, own));
            }
            if runs.iter().all(|r| r.0 != c.curve) {
                runs.push((c.curve, *t));
            }
        }
        let xy = xy.unwrap_or_else(|| self.crossing_at(v, &runs));
        for (t, &(i, _)) in t.iter_mut().zip(ends) {
            let c = &self.chains[i];
            let k = &self.curves[c.curve];
            if *t != k.ta && *t != k.tb {
                *t = self.closest(c.curve, *t, xy);
            }
        }
        // Pieces of one curve go on from the same parameter.
        for i in 0..ends.len() {
            for j in 0..i {
                let curve = self.chains[ends[i].0].curve;
                if self.chains[ends[j].0].curve != curve {
                    continue;
                }
                let k = &self.curves[curve];
                if (t[j] - t[i]).abs() < 1e-2 * (k.tb - k.ta)
                    && distance(self.curve_xy(curve, t[j]), self.curve_xy(curve, t[i])) <= 3e-5
                {
                    t[i] = t[j];
                    break;
                }
            }
        }
        (xy, t)
    }

    /// Where the two of these curves cross that do so most clearly.
    fn crossing_at(&self, v: usize, runs: &[(usize, f64)]) -> Vec2 {
        let here = self.map.points[v];
        let (mut a, mut b) = match *runs {
            [] => return here,
            [(k, t)] => return self.curve_xy(k, t),
            [a, b, ..] => (a, b),
        };
        let mut sharpest = 0.0;
        for (i, &x) in runs.iter().enumerate() {
            for &y in &runs[i + 1..] {
                let (p, q) = (
                    self.curve_direction(x.0, x.1),
                    self.curve_direction(y.0, y.1),
                );
                let sine = (p[0] * q[1] - p[1] * q[0]).abs()
                    / (p[0].hypot(p[1]) * q[0].hypot(q[1])).max(1e-300);
                if sine > sharpest {
                    sharpest = sine;
                    (a, b) = (x, y);
                }
            }
        }
        let (mut s, mut t) = (a.1, b.1);
        let mut meets = false;
        for _ in 0..30 {
            let (p, q) = (self.curve_xy(a.0, s), self.curve_xy(b.0, t));
            let (dp, dq) = (self.curve_direction(a.0, s), self.curve_direction(b.0, t));
            let (rx, ry) = (q[0] - p[0], q[1] - p[1]);
            if rx.hypot(ry) < 1e-11 {
                meets = true;
                break;
            }
            let det = dp[0] * -dq[1] + dp[1] * dq[0];
            if det.abs() < 1e-300 {
                break;
            }
            s += (rx * -dq[1] + ry * dq[0]) / det;
            t += (dp[0] * ry - dp[1] * rx) / det;
            s = between(s, self.curves[a.0].ta, self.curves[a.0].tb);
            t = between(t, self.curves[b.0].ta, self.curves[b.0].tb);
        }
        let p = self.curve_xy(a.0, s);
        // Nearly parallel curves cross more than once: stay at this crossing.
        let (mut most, mut across) = (0.0, 0.0);
        for (k, t) in [a, b] {
            let (c, d) = (self.curve_xy(k, t), self.curve_direction(k, t));
            let n = d[0].hypot(d[1]).max(1e-300);
            let (rx, ry) = (here[0] - c[0], here[1] - c[1]);
            let beside = (rx * d[1] - ry * d[0]).abs() / n;
            across += beside;
            most += 4.0 * (beside + self.options.snap) / sharpest.max(1e-12)
                + 4.0 * (rx * d[0] + ry * d[1]).abs() / n;
        }
        most = most.min(2e-2);
        if sharpest < 1e-3 && across < 1e-7 {
            most = 0.0; // They run together here: any point of either will do.
        }
        if (meets || distance(p, self.curve_xy(b.0, t)) <= 1e-9) && distance(p, here) <= most {
            p
        } else {
            self.curve_xy(a.0, a.1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn side(face: usize, k: Option<usize>) -> Side {
        Side {
            face: Some(face),
            k,
            ks: 0,
        }
    }

    #[test]
    fn a_turned_signature_swaps_its_sides_and_only_a_wall_its_front() {
        let shared = Signature {
            kind: Kind::Shared,
            sides: [side(3, Some(7)), side(4, None)],
            upper: Side::default(),
            curve: 7,
            inside_left: false,
        };
        let turned = shared.along(5);
        assert_eq!(turned.sides, [side(4, None), side(3, Some(7))]);
        assert!(!turned.inside_left);
        assert_eq!(shared.along(4), shared);
        let wall = Signature {
            kind: Kind::Wall,
            ..shared
        };
        assert!(wall.turned().inside_left);
        assert_eq!(wall.turned().turned(), wall);
    }

    #[test]
    fn between_takes_what_is_no_number_as_it_is() {
        assert_eq!(between(-1.0, 0.0, 2.0), 0.0);
        assert_eq!(between(3.0, 0.0, 2.0), 2.0);
        assert_eq!(between(1.0, f64::NAN, f64::NAN), 1.0);
        assert!(between(f64::NAN, 0.0, 2.0).is_nan());
    }

    #[test]
    fn merged_points_go_to_the_first_of_them() {
        let mut s = Sweep {
            merged_into: (0..5).collect(),
            ..Sweep::default()
        };
        s.merge(3, 4);
        s.merge(4, 1);
        assert_eq!(
            (s.node_of(3), s.node_of(4), s.node_of(1), s.node_of(2)),
            (1, 1, 1, 2)
        );
    }
}
