//! How far the surface at a corner where rounds of one radius meet lies from the balls that may stand there. (Not in OCCT.)
//!
//! OCCT makes a ball or a ring at such a corner where it sees that one fits. Else it rolls a ball around the corner, with
//! circles across a guide, or draws a free surface through the borders. That one keeps to the borders only, and the borders
//! may be wrong too: where an edge is shorter than its rounds need, no ball touches all three faces.

use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_topo::Face;

use super::patch_check::{from_edge, from_faces, places_of, root, supports, Ball, Rail, Support, ENOUGH};
use crate::error::Result;
use occt_geom::HSurface;

/// The end of one round at the corner.
pub(super) struct End {
    /// The two faces of the round by their numbers, each with places where the round touches it. The first places of both
    /// belong to one ball, and the second ones lie at the corner.
    pub(super) faces: [(i32, HSurface, Vec<Pnt2d>); 2],
    /// The surface of the round, with places on it. The first one belongs to the same ball.
    pub(super) round: (HSurface, Vec<Pnt2d>),
}

/// The balls that may lie beside the surface of a corner.
pub(super) struct Corner {
    on: Vec<Support>,
    /// Where a round ends at this corner on each of the faces.
    starts: Vec<Pnt2d>,
    /// The balls that roll on two of them.
    pairs: Vec<[usize; 2]>,
    /// The balls that touch three faces: the centre, and where they touch.
    still: Vec<(XYZ, [XYZ; 3])>,
    /// Sharp edges at the corner that get no round: the ball may roll on them.
    rails: Vec<Rail>,
    /// All sharp edges get a round, and all rounds are on one side of the faces. Then a ball may stand wherever it is not
    /// nearer to any of the faces than its radius, and nowhere else.
    whole: bool,
    r: f64,
}

/// Where the first of the faces of a round is among all, and that of its ball.
struct Known {
    faces: [i32; 2],
    on: [usize; 2],
}

impl Corner {
    /// The balls at a corner with the `ends` of rounds with the radius `r`. `rails`: the sharp edges there that get no
    /// round. Nothing where it is not known which surface is right: where a round in a hollow goes over into one on a ridge.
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
        let turned = |k: usize| others(k).filter(|&j| shared(&known[k], &known[j]) && !beside(&known[k], &known[j])).count();
        let is_pivot = |k: usize| turned(k) > 1 && others(k).all(|j| !beside(&known[k], &known[j]));
        let pivots: Vec<usize> = (0..known.len()).filter(|&k| is_pivot(k)).collect();
        let any_turned = (0..known.len()).any(|k| turned(k) > 0);
        if (0..known.len()).any(|k| turned(k) > 0 && !is_pivot(k) && !others(k).any(|j| pivots.contains(&j))) {
            return Ok(None);
        }

        let whole = rails.is_empty() && !any_turned;
        let mut pairs: Vec<[usize; 2]> = if whole {
            (0..on.len()).flat_map(|i| (i + 1..on.len()).map(move |j| [i, j])).collect()
        } else {
            known.iter().map(|k| k.on).collect()
        };
        // The ball of the other rounds rolls over the round of the pivot, not on its two faces.
        let of_faces = on.len();
        for &k in &pivots {
            let (surface, places) = &ends[k].round;
            let Some(round) = Support::on_round(surface, places, r, &middles[k])? else { return Ok(None) };
            on.push(round);
            let far = |f: &usize| !known[k].faces.contains(&numbers[*f]) && others(k).any(|j| known[j].on.contains(f));
            pairs.extend((0..of_faces).filter(far).map(|f| [f, on.len() - 1]));
        }
        let mut corner = Corner { on, starts, pairs, still: vec![], rails, whole, r };
        if whole {
            corner.stand();
        }
        Ok(Some(corner))
    }

    /// Finds the balls that touch three faces.
    fn stand(&mut self) {
        let n = self.on.len();
        let mut still = vec![];
        for (i, j, k) in (0..n).flat_map(|i| (i + 1..n).flat_map(move |j| (j + 1..n).map(move |k| (i, j, k)))) {
            let three = [i, j, k].map(|i| &self.on[i]);
            // (Two planes and a ball have such a ball at each end of their edges: the search begins at this corner.)
            let [a, b, c] = [i, j, k].map(|i| self.starts[i]);
            let start = [a.x(), a.y(), b.x(), b.y(), c.x(), c.y()];
            still.extend(on_three(three, start).filter(|(c, _)| self.may_stand(c, &[i, j, k])));
        }
        self.still = still;
    }

    /// Whether the ball about `c` keeps its distance from all faces. It touches those in `but`.
    fn may_stand(&self, c: &XYZ, but: &[usize]) -> bool {
        let free = |s: &Support| s.depth(c).is_none_or(|(_, deep)| deep > self.r - ENOUGH);
        self.on.iter().enumerate().all(|(k, s)| but.contains(&k) || free(s))
    }

    /// How far `p` lies outside of the ball beside it (below 0: inside). Nothing where none is found. `last`: for each of
    /// the pairs the ball that was found for the point before.
    fn off(&self, p: &XYZ, last: &mut [Option<Ball>]) -> Option<f64> {
        // Where a ball may stand is known: then the nearest one counts. Else one that fits.
        let better = |a: f64, b: f64| if self.whole { a < b } else { a.abs() < b.abs() };
        let mut best: Option<f64> = None;
        let mut offer = |off: Option<f64>| {
            if let Some(off) = off.filter(|&off| best.is_none_or(|best| better(off, best))) {
                best = Some(off);
            }
            best.is_some_and(|best| !self.whole && best.abs() <= ENOUGH)
        };
        for (c, touches) in &self.still {
            offer(outside(p, c, touches, self.r));
        }
        for (pair, last) in self.pairs.iter().zip(last) {
            let off = from_faces(pair.map(|k| &self.on[k]), p, ENOUGH, last);
            let stands = |ball: &Ball| !self.whole || self.may_stand(&ball.centre, pair);
            if offer(off.filter(|_| last.as_ref().is_some_and(stands))) {
                return best;
            }
        }
        // On a face that is left. (The foot may be one on the far side of a round face, with the middle of its ball between.)
        for (k, s) in self.on.iter().enumerate() {
            let Some((touch, deep)) = s.depth(p) else { continue };
            let centre = || touch + (*p - touch) * (self.r / deep);
            let stands = !self.whole || deep.abs() > 1.0e-9 && self.may_stand(&centre(), &[k]);
            if offer(Some((deep - self.r).abs() - self.r).filter(|_| stands)) {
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

    /// The largest distance of `face`, the face at the corner, from the balls, and where it is.
    pub(super) fn worst(&self, face: &Face) -> Result<(f64, Pnt)> {
        let mut last: Vec<Option<Ball>> = self.pairs.iter().map(|_| None).collect();
        let mut found = (0.0, Pnt::default());
        for p in places_of(face, true)? {
            if let Some(off) = self.off(&p.xyz(), &mut last).filter(|off| off.abs() > found.0) {
                found = (off.abs(), p);
            }
        }
        Ok(found)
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
