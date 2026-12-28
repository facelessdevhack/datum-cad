//! How far the surface at a corner where rounds of one radius meet lies from the balls that may stand there. (Not in OCCT.)
//!
//! OCCT makes a ball or a ring at such a corner where it sees that one fits. Else it rolls a ball around the corner, with
//! circles across a guide, or draws a free surface through the borders. That one keeps to the borders only, and the borders
//! may be wrong too: where an edge is shorter than its rounds need, no ball touches all three faces.
//!
//! Where only a round in a hollow and one on a ridge meet, the third edge stays sharp. The round on the ridge runs out on the way
//! to it, and no ball tells how. But the round in the hollow goes all the way up to the top on the wall beside the sharp edge.
//! So the round on the ridge is one of the body that has the round in the hollow already, and two limits hold for each that is
//! made with a ball of this radius or, where it runs out, of a smaller one:
//! - It adds nothing to that body.
//! - It takes nothing away that a ball of this radius inside of that body reaches: that ball is full of smaller ones.
//!
//! The walls may end behind the corner. So both limits hold for the surfaces there, and for each of the two rounds up to where it
//! lies on both of its faces. From there on it is held against its own ball.
//!
//! (Where the ridge gets its round first, and then the hollow up to what is left of it, more can be gone. But the round in the
//! hollow leaves the wall below the top then.)

use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_topo::Face;

use super::patch_check::{ball_beside, farthest, from_edge, from_faces, root, supports, Ball, Rail, Support, ENOUGH};
use crate::error::Result;
use occt_geom::HSurface;

/// The end of one round at the corner.
pub(super) struct End {
    /// The two faces of the round by their numbers, each with places where the round touches it. The first places of both
    /// belong to one ball, and the second ones lie at the corner.
    pub(super) faces: [(i32, HSurface, Vec<Pnt2d>); 2],
    /// The surface of the round, with places on it. The first one belongs to the same ball.
    pub(super) round: (HSurface, Vec<Pnt2d>),
    /// Of the three edges at the corner this one alone bends its way.
    pub(super) odd: bool,
}

/// The balls that may lie beside the surface of a corner.
pub(super) struct Corner {
    on: Vec<Support>,
    /// Where a round ends at this corner on each of them.
    starts: Vec<Pnt2d>,
    /// Those that the balls may touch.
    touched: Vec<usize>,
    /// The balls that roll on two of them.
    pairs: Vec<[usize; 2]>,
    /// The balls that touch three faces: the centre, and where they touch.
    still: Vec<(XYZ, [XYZ; 3])>,
    /// Sharp edges at the corner that get no round: the ball may roll on them.
    rails: Vec<Rail>,
    turns: Vec<Turn>,
    /// All sharp edges get a round, and all rounds but those of the `turns` are on one side of the faces. Then a ball may
    /// stand wherever it is not nearer to what is left of the body than its radius, and nowhere else.
    whole: bool,
    /// A round runs out at the corner, between this face and the round in the hollow: every place between the balls and what
    /// they lie in is right.
    runs_out: Option<[usize; 2]>,
    /// Those of the rounds where one runs out, in the order of the ends.
    ways: Vec<Way>,
    r: f64,
}

/// The way of the ball of a round, from the corner on.
struct Way {
    /// The two faces of the round.
    on: [usize; 2],
    centres: Vec<XYZ>,
    /// From here on (mm along the way) the round lies on both faces.
    both: f64,
}

impl Way {
    /// `lines`: the centres of the balls that touch the line on the one face and on the other, each from the corner on.
    fn new(on: [usize; 2], lines: [Vec<XYZ>; 2]) -> Way {
        let [a, b] = [0, 1].map(|k| lines[1 - k].first().map_or(0.0, |start| along(&lines[k], start)));
        let [one, other] = lines;
        match a >= b {
            true => Way { on, centres: one, both: a },
            false => Way { on, centres: other, both: b },
        }
    }
}

/// How far (mm) along the line through `places` it comes nearest to `p`.
fn along(places: &[XYZ], p: &XYZ) -> f64 {
    let (mut nearest, mut at, mut before) = (f64::MAX, 0.0, 0.0);
    for ends in places.windows(2) {
        let (way, to) = (ends[1] - ends[0], *p - ends[0]);
        let long = way.modulus();
        let part = if long > 0.0 { (to.dot(way) / (long * long)).clamp(0.0, 1.0) } else { 0.0 };
        let off = (to - way * part).modulus();
        if off < nearest {
            (nearest, at) = (off, before + part * long);
        }
        before += long;
    }
    at
}

/// A round that bends the other way than those beside it. For the ball of these its two faces and it are one surface: the
/// ball touches a face up to where the round begins, and then the round.
struct Turn {
    /// Its two faces, on the side of its own ball.
    own: [usize; 2],
    /// The same two on the side of the other balls.
    walls: [usize; 2],
    round: usize,
}

impl Turn {
    fn has(&self, k: usize) -> bool {
        self.walls.contains(&k) || self.round == k
    }
}

/// The largest distance (mm) between the top and the end of a round in a hollow that goes up to it.
const AT_TOP: f64 = 1.0e-3;

/// Where the first of the faces of a round is among all, and that of its ball.
struct Known {
    faces: [i32; 2],
    on: [usize; 2],
}

impl Corner {
    /// The balls at a corner with the `ends` of rounds with the radius `r`. `rails`: the sharp edges there that get no
    /// round. Nothing where it is not known which surface is right.
    pub(super) fn new(ends: &[End], r: f64, rails: Vec<Rail>) -> Result<Option<Corner>> {
        let mut on: Vec<Support> = vec![];
        let mut numbers: Vec<i32> = vec![];
        let mut starts: Vec<Pnt2d> = vec![];
        let mut known: Vec<Known> = vec![];
        let mut middles = vec![];
        for end in ends {
            let [(_, s1, p1), (_, s2, p2)] = &end.faces;
            let Some(two) = supports([(s1, p1), (s2, p2)], r)? else { return Ok(None) };
            let Some((_, middle)) = p1.first().and_then(|q| two[0].ball(q.x(), q.y())) else { return Ok(None) };
            middles.push(middle);
            let faces = [end.faces[0].0, end.faces[1].0];
            let mut at = [0; 2];
            for (k, (support, places)) in two.into_iter().zip([p1, p2]).enumerate() {
                let same = (0..on.len()).find(|&i| numbers[i] == faces[k] && on[i].is_beside(&support));
                at[k] = same.unwrap_or(on.len());
                match same {
                    Some(i) => on[i].add(places)?,
                    None => {
                        let Some(&start) = places.get(1) else { return Ok(None) };
                        on.push(support);
                        numbers.push(faces[k]);
                        starts.push(start);
                    }
                }
            }
            known.push(Known { faces, on: at });
        }

        // Two rounds that share a face are on one side of it, or the one is in a hollow and the other on a ridge.
        let shared = |a: &Known, b: &Known| a.faces.iter().any(|f| b.faces.contains(f));
        let beside = |a: &Known, b: &Known| a.on.iter().any(|f| b.on.contains(f));
        let others = |k: usize| (0..known.len()).filter(move |&j| j != k);
        let is_turned = |k: usize, j: usize| shared(&known[k], &known[j]) && !beside(&known[k], &known[j]);
        let turned = |k: usize| others(k).filter(|&j| is_turned(k, j)).count();
        let fades = matches!(ends, [a, b] if a.odd != b.odd) && turned(0) == 1;
        let is_pivot = |k: usize| match fades {
            true => ends[k].odd,
            false => turned(k) > 1 && others(k).all(|j| !beside(&known[k], &known[j])),
        };
        let pivots: Vec<usize> = (0..known.len()).filter(|&k| is_pivot(k)).collect();
        if (0..known.len()).any(|k| turned(k) > 0 && !is_pivot(k) && !others(k).any(|j| pivots.contains(&j))) {
            return Ok(None);
        }

        let (mut runs_out, mut ways) = (None, vec![]);
        if let (true, &[k]) = (fades, &pivots[..]) {
            // The wall without a round on top: the balls inside roll along it, too.
            let walls = known[k].on;
            let Some(top) = (0..on.len()).find(|&i| !known[k].faces.contains(&numbers[i])) else { return Ok(None) };
            let is_alone = |&i: &usize| (0..on.len()).all(|j| numbers[j] != numbers[i] || on[j].is_beside(&on[i]));
            let Some(wall) = walls.into_iter().find(is_alone) else { return Ok(None) };
            let end = on[wall].ball(starts[wall].x(), starts[wall].y()).and_then(|(end, _)| on[top].depth(&end));
            if !end.is_some_and(|(_, deep)| deep.abs() < AT_TOP) {
                return Ok(None);
            }
            ways.extend(ends.iter().zip(&known).map(|(end, known)| {
                let centres = |side: usize| {
                    let places = end.faces[side].2.iter().skip(1);
                    places.filter_map(|q| on[known.on[side]].ball(q.x(), q.y())).map(|(_, centre)| centre).collect()
                };
                Way::new(known.on, [0, 1].map(centres))
            }));
            on.push(on[wall].other_side());
            numbers.push(numbers[wall]);
            starts.push(starts[wall]);
            // (The round comes behind the faces.)
            runs_out = Some([top, on.len()]);
        }

        // The ball of the other rounds rolls over the round of the pivot, not on its two faces.
        let of_faces = on.len();
        let mut turns = vec![];
        let mut pairs: Vec<[usize; 2]> = known.iter().map(|k| k.on).collect();
        for &k in &pivots {
            let (surface, places) = &ends[k].round;
            let Some(round) = Support::on_round(surface, places, r, &middles[k])? else { return Ok(None) };
            let far = |f: &usize| !known[k].faces.contains(&numbers[*f]) && others(k).any(|j| known[j].on.contains(f));
            pairs.extend((0..of_faces).filter(far).map(|f| [f, on.len()]));
            let own = known[k].on;
            let [one, other] = own.map(|i| (0..of_faces).find(|&j| numbers[j] == numbers[i] && !on[j].is_beside(&on[i])));
            if let (Some(one), Some(other)) = (one, other) {
                turns.push(Turn { own, walls: [one, other], round: on.len() });
            }
            starts.push(places.get(1).copied().unwrap_or_default());
            on.push(round);
        }
        // Where a pivot lies beside another one, or a face of it has no other round, it is not known what is left.
        let is_known = |k: usize| others(k).all(|j| !is_turned(k, j) || is_pivot(j) != is_pivot(k));
        let rails = if fades { vec![] } else { rails };
        let whole = rails.is_empty() && turns.len() == pivots.len() && (0..known.len()).all(is_known);
        let mut touched: Vec<usize> = (0..on.len()).collect();
        if whole {
            touched.retain(|k| turns.iter().all(|turn| !turn.own.contains(k)));
            let apart = |i: usize, j: usize| turns.iter().all(|turn| !(turn.has(i) && turn.has(j)));
            let two = touched.iter().enumerate().flat_map(|(n, &i)| touched[n + 1..].iter().map(move |&j| [i, j]));
            pairs = two.filter(|&[i, j]| apart(i, j)).collect();
        }
        let mut corner = Corner { on, starts, touched, pairs, still: vec![], rails, turns, whole, runs_out, ways, r };
        if whole {
            corner.stand();
        }
        Ok(Some(corner))
    }

    /// The face and the round in a hollow between which a round runs out here, for the balls between them.
    pub(super) fn runs_out(&self) -> Option<[&Support; 2]> {
        self.runs_out.map(|both| both.map(|k| &self.on[k]))
    }

    /// Finds the balls that touch three faces.
    fn stand(&mut self) {
        let mut still = vec![];
        for &[i, j] in &self.pairs {
            for &k in self.touched.iter().filter(|&&k| k > j && self.pairs.contains(&[i, k]) && self.pairs.contains(&[j, k])) {
                let three = [i, j, k].map(|i| &self.on[i]);
                // (Two planes and a ball have such a ball at each end of their edges: the search begins at this corner.)
                let [a, b, c] = [i, j, k].map(|i| self.starts[i]);
                let start = [a.x(), a.y(), b.x(), b.y(), c.x(), c.y()];
                still.extend(on_three(three, start).filter(|(c, _)| self.may_stand(c, &[i, j, k])));
            }
        }
        self.still = still;
    }

    /// Whether the ball about `c` keeps its distance from what is left of the body. It touches those in `but`.
    fn may_stand(&self, c: &XYZ, but: &[usize]) -> bool {
        self.depth(c, but).is_some_and(|deep| deep > self.r - ENOUGH)
    }

    /// How deep `c` lies in what is left of the body (below 0: outside of it), without the faces in `but`.
    fn depth(&self, c: &XYZ, but: &[usize]) -> Option<f64> {
        let under = |k: usize| match but.contains(&k) {
            true => f64::MAX,
            false => self.on[k].depth(c).map_or(f64::MAX, |(_, deep)| deep),
        };
        let past = |turn: &Turn| {
            let own = ball_beside(turn.own.map(|k| &self.on[k]), c)?;
            // Beside the round, or beside one of its faces.
            let [a, b] = own.parts(c);
            if a >= 0.0 && b >= 0.0 {
                return Some((*c - own.centre).modulus() - self.r);
            }
            Some(under(turn.walls[usize::from(a < b)]))
        };
        let alone = |k: &&usize| !self.turns.iter().any(|turn| turn.has(**k));
        let least = self.touched.iter().filter(alone).map(|&k| under(k)).fold(f64::MAX, f64::min);
        self.turns.iter().map(past).try_fold(least, |least, deep| Some(deep?.min(least)))
    }

    /// How far `p` lies beside the right surface (below 0: inside of a ball). Nothing where none is found. `last`: for each of
    /// the pairs the ball that was found for the point before.
    fn off(&self, p: &XYZ, last: &mut [Option<Ball>]) -> Option<f64> {
        let off = self.off_balls(p, last);
        if self.runs_out.is_none() || off.is_some_and(|off| off < 0.0) {
            return off;
        }
        self.depth(p, &[]).map(|deep| f64::max(-deep, 0.0))
    }

    /// How far `p` lies outside of the ball beside it (below 0: inside). Nothing where none is found. `last`: for each of
    /// the pairs the ball that was found for the point before.
    fn off_balls(&self, p: &XYZ, last: &mut [Option<Ball>]) -> Option<f64> {
        // Where a ball may stand is known: then the nearest one counts. Else one that fits.
        let better = |a: f64, b: f64| if self.whole { a < b } else { a.abs() < b.abs() };
        let mut best: Option<f64> = None;
        let mut offer = |off: Option<f64>| {
            if let Some(off) = off.filter(|&off| best.is_none_or(|best| better(off, best))) {
                best = Some(off);
            }
            best.is_some_and(|best| !self.whole && best.abs() <= ENOUGH)
        };
        // Inside of a ball that stands no place is right, also behind the places where it touches.
        let inside = |c: &XYZ| Some((*p - *c).modulus() - self.r).filter(|&off| self.whole && off < 0.0);
        for (c, touches) in &self.still {
            offer(outside(p, c, touches, self.r).or_else(|| inside(c)));
        }
        for (pair, last) in self.pairs.iter().zip(last) {
            let off = from_faces(pair.map(|k| &self.on[k]), p, ENOUGH, last);
            let stands = |ball: &Ball| !self.whole || self.may_stand(&ball.centre, pair);
            let found = last.as_ref().and_then(|ball| off.or_else(|| inside(&ball.centre)).filter(|_| stands(ball)));
            if offer(found) {
                return best;
            }
        }
        // On a face that is left.
        for &k in &self.touched {
            let Some((centre, _)) = self.on[k].depth(p) else { continue };
            if offer(Some((*p - centre).modulus() - self.r).filter(|_| !self.whole || self.may_stand(&centre, &[k]))) {
                return best;
            }
        }
        for (rail, s) in self.rails.iter().flat_map(|rail| self.on.iter().map(move |s| (rail, s))) {
            if offer(from_edge(s, rail, p)) {
                return best;
            }
        }
        best
    }

    /// The same as `off` for a place `p` of a round.
    fn off_round(&self, way: &Way, p: &XYZ, last: &mut [Option<Ball>]) -> Option<f64> {
        let on = way.on.map(|k| &self.on[k]);
        let Some(ball) = ball_beside(on, p).filter(|ball| along(&way.centres, &ball.centre) > way.both + ENOUGH) else {
            return self.off(p, last);
        };
        let [a, b] = ball.parts(p);
        if a >= 0.0 && b >= 0.0 {
            return Some((*p - ball.centre).modulus() - self.r);
        }
        // Behind the place where the ball touches a face, this face is right.
        on[usize::from(a < b)].depth(p).map(|(_, deep)| -deep)
    }

    /// The largest distance of `face` from the balls, and where it is: a surface at the corner, or that of the `round` with
    /// this place among the ends.
    pub(super) fn worst(&self, face: &Face, round: Option<usize>) -> Result<(f64, Pnt)> {
        let way = round.and_then(|k| self.ways.get(k));
        let mut last: Vec<Option<Ball>> = self.pairs.iter().map(|_| None).collect();
        farthest(face, true, |p| match way {
            Some(way) => self.off_round(way, p, &mut last),
            None => self.off(p, &mut last),
        })
    }
}

/// The ball that touches three faces: its centre, and where it touches. The search begins with these parameters of the faces.
pub(super) fn on_three(on: [&Support; 3], start: [f64; 6]) -> Option<(XYZ, [XYZ; 3])> {
    let at = |x: &[f64; 6]| Some([on[0].ball(x[0], x[1])?, on[1].ball(x[2], x[3])?, on[2].ball(x[4], x[5])?]);
    let found = root::<6>(
        &|x| {
            let [a, b, c] = at(x)?;
            let (d, e) = (a.1 - b.1, a.1 - c.1);
            Some([d.x(), d.y(), d.z(), e.x(), e.y(), e.z()])
        },
        start,
    )?;
    let [a, b, c] = at(&found)?;
    Some((a.1, [a.0, b.0, c.0]))
}

/// How far `p` lies outside of the ball about `c`, or nothing where it is not between the places where that one touches.
fn outside(p: &XYZ, c: &XYZ, touches: &[XYZ; 3], r: f64) -> Option<f64> {
    let [a, b, d] = touches.map(|t| t - *c);
    let q = *p - *c;
    let size = a.dot(b.crossed(d));
    let part = |x: XYZ, y: XYZ| q.dot(x.crossed(y)) / size;
    let least = [part(b, d), part(d, a), part(a, b)].into_iter().fold(f64::MAX, f64::min);
    (least >= -1.0e-3).then(|| q.modulus() - r)
}

#[cfg(test)]
#[path = "../../tests/chfi3d_corner/corner_check.rs"]
mod tests;
