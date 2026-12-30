//! Two curves that leave one point tangent to each other ran as one from there to their junction. Here they are taken apart
//! again.
//!
//! The common point is V, the junction V'. Each of the two curves gets its own copy of the common stretch, and whatever met
//! the stretch stays on its own side of it. The two curves of a [`Junction`] are its guest, which was moved, and its host,
//! which runs where it always did.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use super::{distance, only, wrong_at, End, Junction, Kind, Life, Side, Step, Sweep, Vec2};

/// The length of `l` if `q` is not there.
fn place(l: &[usize], q: usize) -> usize {
    l.iter().position(|&x| x == q).unwrap_or(l.len())
}

/// The half chains `l` round a point that are left of the way that comes in against `into` and goes on along `out`, and
/// those right of it. Each counterclockwise.
fn beside_way(l: &[usize], into: usize, out: usize) -> [Vec<usize>; 2] {
    let mut sides = [Vec::new(), Vec::new()];
    let (from, mut side) = (place(l, out), 0);
    for i in 1..l.len() {
        let q = l[(from + i) % l.len()];
        if q == into {
            side = 1;
        } else {
            sides[side].push(q);
        }
    }
    sides
}

/// How far angle `a` is past `from`, counterclockwise: more than nothing, at most once round.
fn past(a: f64, from: f64) -> f64 {
    let mut d = a - from;
    while d <= 0.0 {
        d += TAU;
    }
    while d > TAU {
        d -= TAU;
    }
    d
}

/// Where the junctions are by now: one can lie on the common stretch of another, and moves with it.
struct Places {
    /// Per junction and direction: its point.
    of: Vec<[Option<usize>; 2]>,
    /// The junctions that are or were at a point.
    at: BTreeMap<usize, Vec<usize>>,
}

/// Where the copies of a common stretch end: the point, and the parameters of host and guest there.
#[derive(Clone, Copy)]
struct Goal {
    v: usize,
    host: f64,
    guest: f64,
}

/// A junction as it is seen in direction `m`.
#[derive(Clone, Copy)]
struct Parting<'a> {
    /// Its place in [`Sweep::junctions`].
    i: usize,
    z: &'a Junction,
    m: usize,
    /// V'.
    at: usize,
    /// V.
    goal: Goal,
    /// The half chains that go on from V' along the guest and along the host. The host can end there.
    guest: usize,
    host: Option<usize>,
}

/// A point on the common stretch, and what is attached there on one side of the stretch: per direction the half chains that
/// leave it, counterclockwise.
#[derive(Clone, Default)]
struct Station {
    v: usize,
    beside: [Vec<usize>; 2],
}

/// The common stretch of a junction. Its left side is 0, its right side 1, on the way from V' to V.
struct Stretch<'a> {
    of: Parting<'a>,
    /// Its half chains.
    path: Vec<usize>,
    /// The half chain that goes on from V' on each side of it. The same one twice where the host ends there.
    far: [usize; 2],
    /// Of an outline: on which side the outside is. The copy on that side stays the outline for both directions.
    outer: Option<usize>,
    /// What is seen between the two copies.
    between: Option<End>,
    /// Per side: one station for each half chain of the path, where it starts.
    stations: [Vec<Station>; 2],
}

impl Stretch<'_> {
    /// Adds the stations at point `v`. `same` is attached left and right of the path in the stretch's own direction, `other`
    /// in the other one, if it borders something there. That lies inside, across the outline from the outside.
    fn stop_at(&mut self, v: usize, same: [Vec<usize>; 2], other: Option<[Vec<usize>; 2]>) {
        let m = self.of.m;
        let mut both = same.map(|same| {
            let mut s = Station {
                v,
                ..Station::default()
            };
            s.beside[m] = same;
            s
        });
        if let (Some(outer), Some(mut other)) = (self.outer, other) {
            both[outer].beside[1 - m] = std::mem::take(&mut other[1 - outer]);
        }
        for (all, s) in self.stations.iter_mut().zip(both) {
            all.push(s);
        }
    }
    fn is_free(&self) -> bool {
        self.stations
            .iter()
            .flatten()
            .all(|s| s.beside.iter().all(Vec::is_empty))
    }
}

impl Sweep {
    /// Fills `merged_into`, `life`, `moved_back`.
    pub fn split_junctions(&mut self) -> Step {
        self.merged_into = (0..self.map.points.len()).collect();
        self.life = vec![Life::Alive; self.chains.len()];
        self.moved_back = vec![[false; 2]; self.junctions.len()];
        let junctions = self.junctions.clone();
        let mut places = Places {
            of: junctions.iter().map(|z| [z.v; 2]).collect(),
            at: BTreeMap::new(),
        };
        for (i, z) in junctions.iter().enumerate() {
            if let Some(v) = z.v {
                places.at.entry(v).or_default().push(i);
            }
        }
        // The shortest stretch first.
        let long = |i: usize| {
            let z = &junctions[i];
            (z.th - self.param_of_curve_end(z.host, z.hend)).abs()
        };
        let mut order: Vec<usize> = (0..junctions.len()).collect();
        order.sort_by(|&x, &y| long(x).total_cmp(&long(y)));
        for i in order {
            for m in 0..2 {
                occt_parallel::tick();
                self.split_junction(i, &junctions[i], m, &mut places)?;
            }
        }
        // A junction that had to stay keeps the guest where it really is.
        for (z, of) in junctions.iter().zip(&places.of) {
            let end = self.param_of_curve_end(z.guest, z.gend);
            for (m, v) in of.iter().enumerate() {
                for &q in v.and_then(|v| self.around[m].get(&v)).into_iter().flatten() {
                    let c = &mut self.chains[q / 2];
                    if c.curve == z.guest && c.param_of_end(q & 1) == end {
                        *c.param_of_end_mut(q & 1) = z.tg;
                    }
                }
            }
        }
        Ok(())
    }

    fn param_of_curve_end(&self, k: usize, end: usize) -> f64 {
        if end == 1 {
            self.curves[k].tb
        } else {
            self.curves[k].ta
        }
    }

    /// Moves junction `i` back to the common point of its curves, as far as they are seen in direction `m`. Where that
    /// cannot be done it stays.
    fn split_junction(&mut self, i: usize, z: &Junction, m: usize, places: &mut Places) -> Step {
        let Some(at) = places.of[i][m] else {
            return Ok(());
        };
        let Some(round) = self.around[m].get(&at).cloned() else {
            return Ok(());
        };
        let goal = Goal {
            v: if z.hend == 1 {
                self.v1[z.host]
            } else {
                self.v0[z.host]
            },
            host: self.param_of_curve_end(z.host, z.hend),
            guest: self.param_of_curve_end(z.guest, z.gend),
        };
        let (mut guest, mut host, mut back) = (None, None, None);
        for &q in &round {
            match (self.param_at(q, z.host), self.param_at(q ^ 1, z.host)) {
                (Some(from), Some(to)) if (to - goal.host).abs() < (from - goal.host).abs() => {
                    back = Some(q);
                }
                (Some(_), Some(_)) => host = Some(q),
                _ if self.param_at(q, z.guest).is_some() => guest = Some(q),
                _ => {}
            }
        }
        let Some(guest) = guest else { return Ok(()) };
        let of = Parting {
            i,
            z,
            m,
            at,
            goal,
            guest,
            host,
        };
        let Some(back) = back else {
            self.join_hidden(&of, &round);
            return Ok(());
        };
        let (path, end) = self.way_back(&of, back);
        let tee = end != goal.v;
        if tee {
            let three = self.around[m].get(&end).is_some_and(|r| r.len() == 3);
            if !three || end == at || host.is_none() {
                return Ok(());
            }
        }
        let Some(s) = self.stretch(of, &round, path) else {
            return Ok(());
        };
        if tee {
            self.split_at_tee(&s, end, places)
        } else {
            self.split_stretch(&s, places)
        }
    }

    /// The common stretch from `back` on along the host towards V, and the point it leads to: V, unless what is seen of it
    /// ends before.
    fn way_back(&self, of: &Parting, back: usize) -> (Vec<usize>, usize) {
        let away = |q: usize| {
            self.param_at(q, of.z.host)
                .map(|t| (t - of.goal.host).abs())
        };
        let (mut path, mut last) = (vec![back], back);
        loop {
            occt_parallel::tick();
            let v = self.to(last);
            if v == of.goal.v || path.len() >= 60 {
                return (path, v);
            }
            let (Some(here), Some(round)) = (away(last ^ 1), self.around[of.m].get(&v)) else {
                return (path, v);
            };
            let closer = |&q: &usize| {
                q != last ^ 1 && away(q).is_some() && away(q ^ 1).is_some_and(|d| d < here)
            };
            let Some(next) = round.iter().copied().rfind(closer) else {
                return (path, v);
            };
            path.push(next);
            last = next;
        }
    }

    /// The stretch back to V is hidden, or not a border. If the two curves are what is seen at V', they go on from V itself.
    /// `round` is what leaves V'.
    fn join_hidden(&mut self, of: &Parting, round: &[usize]) {
        let &Parting {
            z,
            m,
            at,
            goal,
            guest,
            host,
            ..
        } = of;
        // Else the curves only pass by: whatever is seen along these stretches is another curve's.
        let theirs = |q: usize| {
            let own = |e: &End| e.o.k == Some(z.guest) || e.o.k == Some(z.host);
            self.chains[q / 2].e[m].iter().any(own)
        };
        if !theirs(guest) && !host.is_some_and(theirs) {
            return;
        }
        let outline = |l: &[usize]| l.iter().any(|q| self.chains[q / 2].kind == Kind::Outline);
        if outline(round) || round.len() != 1 + usize::from(host.is_some()) {
            return;
        }
        let (from, to) = (self.map.points[at], self.map.points[goal.v]);
        let joined = match self.around[m].get(&goal.v).map(Vec::as_slice) {
            None => round.to_vec(),
            Some(&[other]) if round.len() == 1 => vec![other, guest],
            // The stretch back to V is not visible, but it is too short to matter.
            Some(there) if !outline(there) && distance(from, to) < 2e-3 => {
                self.one_round(round, there, from, to)
            }
            Some(_) => return,
        };
        self.set_start(guest, goal.v, goal.guest, z.guest);
        if let Some(host) = host {
            self.set_start(host, goal.v, goal.host, z.host);
        }
        self.around[m].remove(&at);
        self.around[m].insert(goal.v, joined);
        self.moved_back[of.i][m] = true;
    }

    /// The order round one point of what leaves two close ones: `a` leaves `from`, `b` leaves `to`.
    fn one_round(&self, a: &[usize], b: &[usize], from: Vec2, to: Vec2) -> Vec<usize> {
        let direction = |p: Vec2, q: Vec2| (q[1] - p[1]).atan2(q[0] - p[0]);
        let angle = |q: usize| {
            let h = &self.chains[q / 2].h;
            let h = if q & 1 == 1 {
                h.last().map(|h| h ^ 1)
            } else {
                h.first().copied()
            };
            h.map_or(0.0, |h| {
                direction(
                    self.map.points[self.map.tail(h)],
                    self.map.points[self.map.head(h)],
                )
            })
        };
        let sorted = |l: &[usize], from: f64| {
            let mut l = l.to_vec();
            l.sort_by(|&x, &y| past(angle(x), from).total_cmp(&past(angle(y), from)));
            l
        };
        let mut round = sorted(a, direction(from, to));
        round.extend(sorted(b, direction(to, from)));
        round
    }

    /// The common stretch along `path`, with what is attached to it. `round` is what leaves V'. None where it cannot be
    /// copied: something lies between the two curves, or only a part of it is an outline.
    fn stretch<'a>(
        &self,
        of: Parting<'a>,
        round: &[usize],
        path: Vec<usize>,
    ) -> Option<Stretch<'a>> {
        let Parting {
            m, at, guest, host, ..
        } = of;
        let &back = path.first()?;
        // Round V': the path, what is attached left of it, the two curves, what is attached right of it.
        let start = place(round, back);
        let rest: Vec<usize> = (1..round.len())
            .map(|i| round[(start + i) % round.len()])
            .collect();
        let ig = place(&rest, guest);
        let io = host.map_or(ig, |host| place(&rest, host));
        if host.is_some() && ig.abs_diff(io) != 1 {
            return None;
        }
        let far = match host {
            None => [guest; 2],
            Some(host) if ig < io => [guest, host],
            Some(host) => [host, guest],
        };
        let outlines = path
            .iter()
            .filter(|&q| self.chains[q / 2].kind == Kind::Outline)
            .count();
        if outlines != 0 && outlines != path.len() {
            return None;
        }
        let outer = (outlines != 0).then(|| {
            let inside_left = self.chains[back / 2].inside_left != (back & 1 == 1);
            usize::from(inside_left)
        });
        let between = host.map(|_| {
            if far[0] == guest {
                *self.left_end(guest, m)
            } else {
                *self.right_end(guest, m)
            }
        });
        let mut s = Stretch {
            of,
            path,
            far,
            outer,
            between,
            stations: [Vec::new(), Vec::new()],
        };
        let same = [
            rest.iter().copied().take(ig.min(io)).collect(),
            rest.iter().copied().skip(ig.max(io) + 1).collect(),
        ];
        let other = match (outer, self.around[1 - m].get(&at)) {
            (Some(outer), Some(l)) => {
                if !l.contains(&far[outer]) {
                    return None;
                }
                Some(beside_way(l, far[outer], back))
            }
            _ => None,
        };
        s.stop_at(at, same, other);
        for i in 1..s.path.len() {
            let (into, out) = (s.path[i - 1] ^ 1, s.path[i]);
            let v = self.to(s.path[i - 1]);
            let [same, other] = [m, 1 - m].map(|d| {
                self.around[d]
                    .get(&v)
                    .map(|l| beside_way(l, into, out))
                    .unwrap_or_default()
            });
            s.stop_at(v, same, Some(other));
        }
        Some(s)
    }

    /// Takes the two curves apart from V' to V.
    fn split_stretch(&mut self, s: &Stretch, places: &mut Places) -> Step {
        let Parting {
            i, m, goal, host, ..
        } = s.of;
        // The half chains that leave V in the path's place, per direction: the left copy, then the right one.
        let mut first = [Vec::new(), Vec::new()];
        let sides = if host.is_some() {
            0..2
        } else if s.is_free() {
            // There is only the guest here, which runs along the whole stretch.
            let side = s.outer.unwrap_or(0);
            side..side + 1
        } else {
            return Ok(());
        };
        for side in sides {
            let q = self.copy_stretch(s, side, &goal, places)?;
            first[m].push(q);
            if s.outer == Some(side) {
                first[1 - m].push(q);
            }
        }
        for (d, first) in first.into_iter().enumerate() {
            let there = if d == m || s.outer.is_some() {
                self.around[d].get_mut(&goal.v)
            } else {
                None
            };
            let last = s.path.last().map(|q| q ^ 1);
            let place = there
                .as_ref()
                .and_then(|l| l.iter().position(|&q| Some(q) == last));
            if let (Some(l), Some(i)) = (there, place) {
                l.splice(i..=i, first);
            } else if d == m {
                let p = self.map.points[goal.v];
                wrong_at!(
                    p,
                    only(m),
                    "two curves that touch do not lead to their common point"
                );
            }
        }
        self.remove_path(s);
        self.moved_back[i][m] = true;
        if s.outer.is_some() {
            self.moved_back[i][1 - m] = true;
        }
        Ok(())
    }

    /// Copies a stretch for the curve that goes on from V' on this side of it, with what is attached there. That curve comes
    /// from the goal then. Returns the half chain that leaves the goal.
    fn copy_stretch(
        &mut self,
        s: &Stretch,
        side: usize,
        goal: &Goal,
        places: &mut Places,
    ) -> Step<usize> {
        let Parting { z, m, guest, .. } = s.of;
        let far = s.far[side];
        let (k, end) = if far == guest {
            (z.guest, goal.guest)
        } else {
            (z.host, goal.host)
        };
        let outer = s.outer == Some(side);
        // The half chain whose start still has to be placed. It leads to the far side.
        let mut open = far;
        for (i, (station, &along)) in s.stations[side].iter().zip(&s.path).enumerate() {
            occt_parallel::tick();
            if station.beside.iter().all(Vec::is_empty) {
                continue;
            }
            let from = self.map.points[station.v];
            let t = if k != z.host {
                self.closest(k, self.closest_guess(k, end, from), from)
            } else if i == 0 {
                z.th
            } else if let Some(t) = self.param_at(along, k) {
                t
            } else {
                wrong_at!(
                    from,
                    only(m),
                    "the common stretch of two curves leaves one of them"
                );
            };
            let v = self.add_point(self.curve_xy(k, t));
            self.set_start(open, v, t, k);
            // The piece from here to the goal runs like the path, its chain with the parameter.
            let forward = end > t;
            let mut c = self.chains[along / 2].clone();
            if (along & 1 == 1) == forward {
                c.turn();
            }
            (c.curve, c.m) = (k, m);
            (c.va, c.vb) = if forward { (v, goal.v) } else { (goal.v, v) };
            (c.ta, c.tb) = (t.min(end), t.max(end));
            if let Some(between) = &s.between {
                let o = self.own_of_end(k, between, m);
                c.e[m][usize::from((side == 0) == forward)] = End { o, ..*between };
            }
            // An outline stays one. The inner copy is what the far chain is.
            let beyond = &self.chains[far / 2];
            c.kind = match beyond.kind {
                _ if outer => Kind::Outline,
                Kind::Outline => Kind::Wall,
                kind => kind,
            };
            if c.kind == Kind::Wall {
                c.inside_left = if beyond.kind == Kind::Wall {
                    // `far` leads away from the goal, the piece towards it.
                    let same_way = (far & 1 == 0) != forward;
                    beyond.inside_left == same_way
                } else {
                    let [left, right] = c.e[m].map(|e| e.h.map_or(0.0, |h| h.z));
                    if m == 1 {
                        left > right
                    } else {
                        left < right
                    }
                };
            }
            let out = 2 * self.add_chain(c) + usize::from(!forward);
            for d in 0..2 {
                if d != m && !outer {
                    continue;
                }
                let attached = &station.beside[d];
                let mut round = vec![out];
                // In the other direction what is attached lies inside, across the outline.
                if (d == m) == (side == 0) {
                    round.extend(attached);
                    round.push(open);
                } else {
                    round.push(open);
                    round.extend(attached);
                }
                self.around[d].insert(v, round);
                for &q in attached {
                    *self.chains[q / 2].point_of_end_mut(q & 1) = v;
                    self.move_junctions(&s.of, places, self.chains[q / 2].curve, d, (station.v, v));
                }
            }
            // The piece ends at the goal. The next station lies on it, and shortens it.
            open = out ^ 1;
        }
        if open == far {
            self.set_start(far, goal.v, end, k);
        }
        Ok(open)
    }

    /// The junctions of curve `guest` with the host of `of`, at the same end of it, went from one point to another.
    fn move_junctions(
        &self,
        of: &Parting,
        places: &mut Places,
        guest: usize,
        m: usize,
        (from, to): (usize, usize),
    ) {
        for i in places.at.get(&from).cloned().unwrap_or_default() {
            let z = &self.junctions[i];
            if i != of.i
                && places.of[i][m] == Some(from)
                && (z.host, z.hend, z.guest) == (of.z.host, of.z.hend, guest)
            {
                places.of[i][m] = Some(to);
                places.at.entry(to).or_default().push(i);
            }
        }
    }

    /// The common stretch is seen up to `tee`, where a fold covers it: each copy meets that fold at a point of its own.
    fn split_at_tee(&mut self, s: &Stretch, tee: usize, places: &mut Places) -> Step {
        let Parting { i, z, m, goal, .. } = s.of;
        let (Some(between), Some(round), Some(&last)) =
            (s.between, self.around[m].get(&tee), s.path.last())
        else {
            return Ok(());
        };
        let back = last ^ 1;
        let at = place(round, back);
        let (right, left) = (round[(at + 1) % round.len()], round[(at + 2) % round.len()]);
        // One copy keeps the point: of an outline the one that stays the outline. The fold is cut beside it.
        let fold = if s.outer == Some(0) { right } else { left };
        if self.chains[fold / 2].kind != Kind::Wall {
            return Ok(());
        }
        let Some(th) = self.param_at(back, z.host) else {
            wrong_at!(
                self.map.points[tee],
                only(m),
                "the common stretch of two curves leaves one of them"
            );
        };
        let from = self.curve_xy(z.host, th);
        let tg = self.closest(z.guest, self.closest_guess(z.guest, goal.guest, from), from);
        let new = self.add_point(from);
        let (vl, vr) = if s.outer == Some(1) {
            (new, tee)
        } else {
            (tee, new)
        };
        let a = self.copy_stretch(
            s,
            0,
            &Goal {
                v: vl,
                host: th,
                guest: tg,
            },
            places,
        )?;
        let b = self.copy_stretch(
            s,
            1,
            &Goal {
                v: vr,
                host: th,
                guest: tg,
            },
            places,
        )?;

        let (start, end) = (fold & 1, 1 - (fold & 1));
        let to_right = fold == right;
        let mut c = self.chains[fold / 2].clone();
        let t = c.param_of_end(start);
        (c.ta, c.tb) = (t, t);
        *c.point_of_end_mut(start) = if to_right { vl } else { vr };
        *c.point_of_end_mut(end) = if to_right { vr } else { vl };
        let side = usize::from(to_right) ^ start;
        let mut o = self.own_of_end(c.curve, &between, m);
        if o.k.is_some() && c.e[m][1 - side].o.k == o.k {
            o = Side {
                face: o.face,
                ..Side::default()
            };
        }
        c.e[m][side] = End { o, ..between };
        let piece = 2 * self.add_chain(c) + start;
        let from_left = if to_right { piece } else { piece ^ 1 };
        self.around[m].insert(vl, vec![left, a, from_left]);
        self.around[m].insert(vr, vec![from_left ^ 1, b, right]);
        *self.chains[left / 2].point_of_end_mut(left & 1) = vl;
        *self.chains[right / 2].point_of_end_mut(right & 1) = vr;
        if let Some(outer) = s.outer {
            let there = self.around[1 - m].get_mut(&tee);
            if let Some(q) = there.and_then(|l| l.iter_mut().find(|q| **q == back)) {
                *q = [a, b][outer];
            }
        }
        self.remove_path(s);
        self.moved_back[i][m] = true;
        Ok(())
    }

    /// Removes the common stretch, with the points that its half chains leave.
    fn remove_path(&mut self, s: &Stretch) {
        for &q in &s.path {
            self.life[q / 2] = Life::Gone;
            let v = self.from(q);
            self.around[s.of.m].remove(&v);
            if s.outer.is_some() {
                self.around[1 - s.of.m].remove(&v);
            }
        }
    }

    fn own_of_end(&self, k: usize, e: &End, m: usize) -> Side {
        e.h.map_or(Side::default(), |h| self.own_of(k, &h, m))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_is_beside_a_way_is_told_by_side() {
        // Counterclockwise round a point: out, two on the left, the way in, one on the right.
        assert_eq!(
            beside_way(&[10, 1, 2, 20, 3], 20, 10),
            [vec![1, 2], vec![3]]
        );
        assert_eq!(
            beside_way(&[2, 20, 3, 10, 1], 20, 10),
            [vec![1, 2], vec![3]]
        );
        assert_eq!(beside_way(&[20, 10], 20, 10), [vec![], vec![]]);
        assert_eq!(beside_way(&[], 20, 10), [vec![], vec![]]);
    }

    #[test]
    fn an_angle_is_past_another_by_up_to_once_round() {
        assert_eq!(past(1.0, 1.0), TAU);
        assert!((past(-3.0, 3.0) - (TAU - 6.0)).abs() < 1e-12);
        assert!((past(3.0, -3.0) - 6.0).abs() < 1e-12);
    }

    #[test]
    fn what_is_attached_to_an_outline_lies_across_it_in_the_other_direction() {
        let z = Junction {
            guest: 0,
            gend: 0,
            host: 1,
            hend: 0,
            v: None,
            th: 0.0,
            tg: 0.0,
            p: [0.0; 2],
        };
        let goal = Goal {
            v: 0,
            host: 0.0,
            guest: 0.0,
        };
        let of = Parting {
            i: 0,
            z: &z,
            m: 0,
            at: 0,
            goal,
            guest: 2,
            host: None,
        };
        let mut s = Stretch {
            of,
            path: vec![0],
            far: [2; 2],
            outer: Some(0),
            between: None,
            stations: Default::default(),
        };
        s.stop_at(5, [vec![1], vec![2]], Some([vec![3], vec![4]]));
        assert_eq!(s.stations[0][0].beside, [vec![1], vec![4]]);
        assert_eq!(s.stations[1][0].beside, [vec![2], vec![]]);
        assert!(!s.is_free());
    }
}
