//! Curves that leave a point tangent to each other: joined to one further on, or spread.

use std::collections::BTreeMap;

use super::map::{cross, on_stretch, way, Snapper};
use super::{distance, Curve, Junction, Step, Sweep, Vec2};

/// mm. No curve is made straight for longer.
const LONGEST: f64 = 5e-2;

/// Which curve, and 0 for its start or 1.
type CurveEnd = (usize, usize);

/// A curve that others may join, looked at from one of its ends.
struct Host<'a> {
    ts: &'a [f64],
    xy: &'a [Vec2],
    end: usize,
    /// As far as this (mm) from it a curve counts as running along it.
    near: f64,
}

impl Host<'_> {
    /// The place of its chords nearest to `p`: how far from `p`, its parameter, and where it is. Only as far along as `p` is
    /// from the end, and half as far again.
    fn nearest(&self, p: Vec2) -> (f64, f64, Vec2) {
        let last = self.ts.len() - 1;
        let place = |i: usize| if self.end == 1 { last - i } else { i };
        let start = place(0);
        let enough = 1.5 * distance(p, self.xy[start]) + 10. * self.near;
        let mut best = (1e300, self.ts[start], self.xy[start]);
        let mut length = 0.;
        for i in 0..last {
            occt_parallel::tick();
            let (i, j) = (place(i), place(i + 1));
            let (a, b) = (self.xy[i], self.xy[j]);
            let (w, d) = on_stretch(p, a, b);
            if d < best.0 {
                let to = way(a, b);
                let t = self.ts[i] + (self.ts[j] - self.ts[i]) * w;
                best = (d, t, [a[0] + to[0] * w, a[1] + to[1] * w]);
            }
            length += distance(a, b);
            if length > enough {
                break;
            }
        }
        best
    }
}

/// A guest at its junction, and the place where it leaves its own curve for it.
type Joined = (Junction, Vec2);

/// A piece of a curve that becomes one chord: its parameters, and where it begins and ends.
struct Straight {
    from: f64,
    to: f64,
    p: Vec2,
    q: Vec2,
}

impl Sweep {
    /// Joins a curve that leaves a point tangent to another one to that, its host, where they are clearly apart; later the
    /// junction is moved back to the point. Fills `junctions`. `ts[k]`, `xy[k]`: the places of curve `k`.
    pub(super) fn join_tangents(&mut self, ts: &mut [Vec<f64>], xy: &mut [Vec<Vec2>]) -> Step {
        let mut at: BTreeMap<usize, Vec<CurveEnd>> = BTreeMap::new();
        for (i, k) in self
            .curves
            .iter()
            .enumerate()
            .filter(|(i, _)| xy[*i].len() > 1)
        {
            for (end, &v) in k.g.iter().enumerate() {
                at.entry(v).or_default().push((i, end));
            }
        }
        // Folds come first, so they are the hosts.
        for ends in at.values_mut() {
            ends.sort_by_key(|&(k, _)| !self.curves[k].fold);
        }

        let mut near = vec![self.options.snap * 3.; self.curves.len()];
        let mut joined: Vec<Joined> = Vec::new();
        for round in 0..3 {
            joined.clear();
            for ends in at.values() {
                self.join_at(ends, &near, ts, xy, &mut joined);
            }
            if round == 2 || !self.part_overlaps(&joined, &mut near) {
                break;
            }
        }

        let mut guests: Vec<&Joined> = joined.iter().collect();
        guests.sort_by_key(|(z, _)| (z.guest, z.gend));
        for (z, leaves) in guests {
            let (ts, xy) = (&mut ts[z.guest], &mut xy[z.guest]);
            let k = &self.curves[z.guest];
            // What lies between the common point and the junction goes, and the curve starts at that.
            if z.gend == 1 {
                let i = ts.partition_point(|&t| t < z.tg);
                ts.splice(i.., [z.tg, k.tb]);
                xy.splice(i.., [*leaves, z.p]);
            } else {
                let i = ts.partition_point(|&t| t <= z.tg);
                ts.splice(..i, [k.ta, z.tg]);
                xy.splice(..i, [z.p, *leaves]);
            }
        }
        for (z, _) in &joined {
            let (ts, xy) = (&mut ts[z.host], &mut xy[z.host]);
            let i = ts.partition_point(|&t| t < z.th);
            if ts.get(i) == Some(&z.th) {
                xy[i] = z.p;
            } else {
                ts.insert(i, z.th);
                xy.insert(i, z.p);
            }
        }
        self.junctions = joined.into_iter().map(|(z, _)| z).collect();
        Ok(())
    }
    /// The junctions of the curves that end in one point. `near`: per host, how far (mm) is clearly apart.
    fn join_at(
        &self,
        ends: &[CurveEnd],
        near: &[f64],
        ts: &[Vec<f64>],
        xy: &[Vec<Vec2>],
        joined: &mut Vec<Joined>,
    ) {
        let mut is_guest = vec![false; ends.len()];
        for (h, &(host, hend)) in ends.iter().enumerate() {
            if is_guest[h] {
                continue;
            }
            let along = Host {
                ts: &ts[host],
                xy: &xy[host],
                end: hend,
                near: near[host],
            };
            for (q, &(guest, gend)) in ends.iter().enumerate().skip(h + 1) {
                if is_guest[q] || guest == host {
                    continue;
                }
                let found = self.junction(&along, host, (guest, gend), &ts[guest], &xy[guest]);
                is_guest[q] = found.is_some();
                joined.extend(found);
            }
        }
    }
    /// Where a guest that starts out along curve `host` leaves it.
    fn junction(
        &self,
        along: &Host,
        host: usize,
        (guest, gend): CurveEnd,
        ts: &[f64],
        xy: &[Vec2],
    ) -> Option<Joined> {
        let place = |i: usize| if gend == 1 { ts.len() - 1 - i } else { i };
        let i = (1..ts.len()).find(|&i| along.nearest(xy[place(i)]).0 > along.near)?;
        let (mut a, mut b) = (ts[place(i - 1)], ts[place(i)]);
        for _ in 0..40 {
            let c = (a + b) / 2.;
            if along.nearest(self.curve_xy(guest, c)).0 > along.near {
                b = c;
            } else {
                a = c;
            }
        }
        let leaves = self.curve_xy(guest, b);
        let (_, th, p) = along.nearest(leaves);
        if distance(p, xy[place(0)]) < 1.5 * self.options.snap {
            return None;
        }
        let k = &self.curves[host];
        let (end, far) = if along.end == 1 {
            (k.tb, k.ta)
        } else {
            (k.ta, k.tb)
        };
        if (th - far).abs() < 1e-6 * (end - far).abs() {
            return None;
        }
        let p = self.curve_xy(host, th);
        Some((
            Junction {
                guest,
                gend,
                host,
                hend: along.end,
                v: None,
                th,
                tg: b,
                p,
            },
            leaves,
        ))
    }
    /// Stretches from the two ends of one host, or of one guest, must not run into each other: where they do, less than now
    /// is clearly apart from that host. Whether there is any such place.
    fn part_overlaps(&self, joined: &[Joined], near: &mut [f64]) -> bool {
        let snap = self.options.snap;
        let mut free = vec![[-1e300f64, 1e300f64]; self.curves.len()];
        for (z, _) in joined {
            for (k, end, t) in [(z.host, z.hend, z.th), (z.guest, z.gend, z.tg)] {
                let [from, to] = &mut free[k];
                if end == 1 {
                    *to = to.min(t);
                } else {
                    *from = from.max(t);
                }
            }
        }
        let mut any = false;
        for (z, _) in joined {
            let overlap = [z.host, z.guest].iter().any(|&k| free[k][0] >= free[k][1]);
            if overlap && near[z.host] > snap * 1.3 {
                near[z.host] = (near[z.host] * 0.5).max(snap * 1.25);
                any = true;
            }
        }
        any
    }

    /// Keeps curves that leave one place tangent to each other in order without joining them: each goes straight from there
    /// to where they are clearly apart, all equally far, and the places between, which would run together, are left out.
    pub(super) fn spread_tangents(&self, ts: &mut [Vec<f64>], xy: &mut [Vec<Vec2>]) -> Step {
        let mut points = Vec::new();
        let mut same = Snapper::new(self.options.snap);
        let mut ends: Vec<Vec<CurveEnd>> = Vec::new();
        for (k, xy) in xy.iter().enumerate().filter(|(_, xy)| xy.len() > 1) {
            for (end, p) in [xy[0], xy[xy.len() - 1]].into_iter().enumerate() {
                let v = same.add(&mut points, p);
                ends.resize_with(points.len(), Vec::new);
                ends[v].push((k, end));
            }
        }
        let mut straight: Vec<Vec<Straight>> = Vec::new();
        straight.resize_with(self.curves.len(), Vec::new);
        for (p, ends) in points.into_iter().zip(&ends) {
            if ends.len() > 1 {
                self.spread_at(p, ends, ts, xy, &mut straight);
            }
        }
        for ((ts, xy), straight) in ts.iter_mut().zip(xy).zip(straight) {
            for c in straight {
                let forward = c.from < c.to;
                let (t, x) = if forward {
                    ([c.from, c.to], [c.p, c.q])
                } else {
                    ([c.to, c.from], [c.q, c.p])
                };
                let i = ts.partition_point(|&s| s < t[0]);
                let j = ts.partition_point(|&s| s <= t[1]).max(i);
                ts.splice(i..j, t);
                xy.splice(i..j, x);
            }
        }
        Ok(())
    }
    /// How far (mm) from each other two curves that end in one point have to be to be clearly apart. All of them are drawn
    /// from that point, and at a loose edge they miss it: nearer than the two that do so most are to each other, it says
    /// nothing on which side of the one the other seems to be.
    ///
    /// Asked only where curves are spread. Where they are joined it would move a junction past the next corner, if that is
    /// nearer than the edges are loose: the edges of the two corners are not compared with each other.
    fn known_apart(&self, ends: &[CurveEnd]) -> f64 {
        let mut missed = [0f64; 2];
        for &(k, end) in ends {
            let k = &self.curves[k];
            let by = self.missed(k, end);
            if by > missed[0] {
                missed = [by, missed[0]];
            } else {
                missed[1] = missed[1].max(by);
            }
        }
        missed[0] + missed[1]
    }
    /// mm in the map between the end of a curve and the point where it ends.
    fn missed(&self, k: &Curve, end: usize) -> f64 {
        let t = [k.ta, k.tb][end];
        let p = self.curve_point(k, t);
        let corner = self.ends.get(k.g[end]);
        corner.map_or(0., |q| distance([p.x(), p.y()], [q.x(), q.y()]))
    }
    /// Where the curves that end in `p` go straight from there.
    fn spread_at(
        &self,
        p: Vec2,
        ends: &[CurveEnd],
        ts: &[Vec<f64>],
        xy: &[Vec<Vec2>],
        straight: &mut [Vec<Straight>],
    ) {
        let snap = self.options.snap;
        let start = |(k, end): CurveEnd| if end == 1 { xy[k].len() - 1 } else { 0 };
        let step = |end: usize| if end == 1 { -1 } else { 1 };
        let leaves = |(k, end): CurveEnd, r: f64| {
            self.away((k, &ts[k], &xy[k]), start((k, end)), step(end), p, r)
        };
        let reach: Vec<f64> = ends
            .iter()
            .map(|e| (xy[e.0].iter().map(|x| distance(*x, p)).fold(0., f64::max) / 2.).min(LONGEST))
            .collect();

        // Curves tangent to each other form a group. Per curve: how far out it is apart from all of them.
        let mut group: Vec<usize> = (0..ends.len()).collect();
        let mut far = vec![0f64; ends.len()];
        let apart = self.known_apart(ends).max(4. * snap);
        for i in 0..ends.len() {
            for j in i + 1..ends.len() {
                let mut r = 2.5 * apart;
                let mut tangent = false;
                let mut parted = false;
                while r < reach[i].min(reach[j]) {
                    let (Some(a), Some(b)) = (leaves(ends[i], r), leaves(ends[j], r)) else {
                        break;
                    };
                    if distance(self.curve_xy(ends[i].0, a), self.curve_xy(ends[j].0, b)) > apart {
                        parted = true;
                        break;
                    }
                    tangent = true;
                    r *= 1.3;
                }
                if !tangent || !parted {
                    continue;
                }
                far[i] = far[i].max(r);
                far[j] = far[j].max(r);
                let (a, b) = (group[i], group[j]);
                group.iter_mut().filter(|g| **g == b).for_each(|g| *g = a);
            }
        }
        for g in 0..ends.len() {
            let of_group = || (0..ends.len()).filter(|&i| group[i] == g);
            let r = of_group().map(|i| far[i]).fold(0., f64::max);
            if r == 0. {
                continue;
            }
            let mut out: Vec<Vec2> = Vec::new();
            for i in of_group() {
                let Some(t) = leaves(ends[i], r) else {
                    continue;
                };
                let k = ends[i].0;
                let mut q = self.curve_xy(k, t);
                for o in &out {
                    if distance(*o, q) < snap / 2. {
                        q = *o;
                    }
                }
                out.push(q);
                straight[k].push(Straight {
                    from: ts[k][start(ends[i])],
                    to: t,
                    p,
                    q,
                });
            }
            self.spread_passing(p, r, &out, ts, xy, straight);
        }
    }
    /// A curve that only passes `p`, along one of those that go straight from there to `out`, `r` away, takes the same way.
    fn spread_passing(
        &self,
        p: Vec2,
        r: f64,
        out: &[Vec2],
        ts: &[Vec<f64>],
        xy: &[Vec<Vec2>],
        straight: &mut [Vec<Straight>],
    ) {
        for (k, (ts, xy)) in ts.iter().zip(xy).enumerate() {
            for (j, x) in xy.windows(2).enumerate() {
                occt_parallel::tick();
                let (d, to) = (way(x[0], x[1]), way(x[0], p));
                let l2 = d[0] * d[0] + d[1] * d[1];
                if l2 == 0. {
                    continue;
                }
                let w = (to[0] * d[0] + to[1] * d[1]) / l2;
                if w <= 0. || w > 1. || (j + 2 == xy.len() && w == 1.) {
                    continue;
                }
                if cross(to, d).abs() > 1e-3 * l2.sqrt() {
                    continue;
                }
                let ahead = |t: f64| {
                    let c = way(p, self.curve_xy(k, t));
                    c[0] * d[0] + c[1] * d[1] > 0.
                };
                let (mut a, mut b) = (ts[j], ts[j + 1]);
                for _ in 0..60 {
                    let c = (a + b) / 2.;
                    if c == a || c == b {
                        break;
                    }
                    if ahead(c) {
                        b = c;
                    } else {
                        a = c;
                    }
                }
                let is_end = b == ts[0] || b == ts[ts.len() - 1];
                if is_end || distance(self.curve_xy(k, b), p) > self.options.snap / 2. {
                    continue;
                }
                for (i, step) in [(j + 1, -1), (j, 1)] {
                    let Some(t) = self.away((k, ts, xy), i, step, p, r) else {
                        continue;
                    };
                    let q = self.curve_xy(k, t);
                    if let Some(&o) = out
                        .iter()
                        .find(|o| distance(**o, q) < self.options.snap / 2.)
                    {
                        straight[k].push(Straight {
                            from: b,
                            to: t,
                            p,
                            q: o,
                        });
                    }
                }
            }
        }
    }
    /// Where a curve (its number and its places), going on from its place `i` to one side, is `r` away from `p`.
    fn away(
        &self,
        (k, ts, xy): (usize, &[f64], &[Vec2]),
        mut i: usize,
        step: isize,
        p: Vec2,
        r: f64,
    ) -> Option<f64> {
        while let Some(j) = i.checked_add_signed(step).filter(|&j| j < xy.len()) {
            occt_parallel::tick();
            if distance(xy[j], p) <= r {
                i = j;
                continue;
            }
            let (mut a, mut b) = (ts[i], ts[j]);
            for _ in 0..60 {
                let c = (a + b) / 2.;
                if c == a || c == b {
                    break;
                }
                if distance(self.curve_xy(k, c), p) > r {
                    b = c;
                } else {
                    a = c;
                }
            }
            return Some(b);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_host_is_followed_from_the_end_that_is_shared() {
        let ts = [0., 1., 2., 3.];
        // It comes back beside its own start.
        let xy = [[0., 0.], [10., 0.], [10., 1.], [0., 1.]];
        let host = |end| Host {
            ts: &ts,
            xy: &xy,
            end,
            near: 1e-3,
        };
        assert_eq!(host(0).nearest([2., 0.9]), (0.9, 0.2, [2., 0.]));
        let (d, t, p) = host(1).nearest([2., 0.1]);
        assert!((d - 0.9).abs() < 1e-12 && (t - 2.8).abs() < 1e-12);
        assert_eq!(p, [2., 1.]);
    }
}
