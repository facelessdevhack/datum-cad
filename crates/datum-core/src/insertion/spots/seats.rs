//! Whether several bolts that stand along `+Z` each find a place of their own, and which one each may be in then.

use std::f64::consts::PI;

/// More comparisons of two bolts than this are not made for one answer.
const MAX_WORK: usize = 3_000_000;

/// A bolt in one place: cylinders round one line along `+Z`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Rod {
    pub at: [f64; 2],
    /// How far (mm) from there its line may be, too: in a hole that is wider than its thread, or between two places that
    /// are known along a slot.
    pub play: f64,
    /// Radius, and from where to where (mm): the shank, the washer (or nothing), the head.
    pub pieces: [[f64; 3]; 3],
}

/// What two circles whose middles are `apart` have in common.
fn lens(a: f64, b: f64, apart: f64) -> f64 {
    let small = a.min(b);
    if apart >= a + b {
        return 0.0;
    }
    if apart <= (a - b).abs() {
        return PI * small * small;
    }
    let part = |r: f64, other: f64| {
        let to_the_chord = (apart * apart + r * r - other * other) / (2.0 * apart);
        let share = (to_the_chord / r).clamp(-1.0, 1.0);
        r * r * share.acos() - to_the_chord * (r * r - to_the_chord * to_the_chord).max(0.0).sqrt()
    };
    part(a, b) + part(b, a)
}

fn common(a: &[[f64; 3]], b: &[[f64; 3]], apart: f64) -> f64 {
    let each = a.iter().flat_map(|a| b.iter().map(move |b| (a, b)));
    each.map(|(a, b)| {
        let high = a[2].min(b[2]) - a[1].max(b[1]);
        if high > 0.0 {
            lens(a[0], b[0], apart) * high
        } else {
            0.0
        }
    })
    .sum()
}

impl Rod {
    fn apart(&self, other: &Rod) -> f64 {
        (self.at[0] - other.at[0]).hypot(self.at[1] - other.at[1])
    }

    fn widest(&self) -> f64 {
        self.pieces.iter().map(|p| p[0]).fold(0.0, f64::max)
    }

    fn is_far_from(&self, other: &Rod) -> bool {
        self.apart(other) >= self.widest() + other.widest()
    }

    fn meet_at(&self, other: &Rod, apart: f64) -> bool {
        apart < self.widest() + other.widest()
            && common(&self.pieces, &other.pieces, apart) > super::super::MOTION_CLEARANCE_ALLOWANCE
    }

    /// Whether the two are in each other's way there.
    pub(crate) fn meets(&self, other: &Rod) -> bool {
        self.meet_at(other, self.apart(other))
    }

    /// Whether they are so with all the play there is.
    fn meets_for_sure(&self, other: &Rod) -> bool {
        self.meet_at(other, self.apart(other) + self.play + other.play)
    }

    /// Whether this one, in its place, is in the way of the `other` one or its tool on their way up.
    pub(crate) fn is_over(&self, other: &Rod) -> bool {
        if self.is_far_from(other) {
            return false;
        }
        let [shank, washer, head] = other.pieces;
        let up = [shank, [washer[0].max(head[0]), shank[2], f64::INFINITY]];
        common(&up, &self.pieces, self.apart(other)) > super::super::MOTION_CLEARANCE_ALLOWANCE
    }
}

/// So many bolts that are alike, and the places each of them may be in.
pub(crate) struct Group {
    pub count: usize,
    pub rods: Vec<Rod>,
}

/// A place of a group: the numbers of both.
type At = (usize, usize);

#[derive(Debug, PartialEq)]
pub(crate) enum Seats {
    /// Each finds one: whether a bolt of this group may be in this place, with all others in one of theirs. (Also where
    /// that was not found out.)
    Each(Vec<Vec<bool>>),
    /// The bolts of these groups do not, and these are the places there are for them, one (group, place) for all those of
    /// which no two bolts can be in both. `beside`: there are enough, but they do not fit beside each other.
    TooFew {
        groups: Vec<usize>,
        places: Vec<At>,
        beside: bool,
    },
    /// Nobody knows: they may fit beside each other or not, or there are too many ways to try.
    Unknown,
}

/// The [`Seats`] of all these bolts.
pub(crate) fn seats(groups: &[Group]) -> Seats {
    let mut search = Search {
        groups,
        work: 0,
        for_sure: false,
    };
    let mut may_be: Vec<Vec<bool>> = groups.iter().map(|g| vec![true; g.rods.len()]).collect();
    for near in search.together() {
        let alone = matches!(near[..], [g] if groups[g].count == 1);
        if alone && !groups[near[0]].rods.is_empty() {
            continue;
        }
        // That there are too few is said only of bolts that do not fit with all their play.
        search.for_sure = true;
        if let Some((groups, places)) = search.too_few(&near) {
            return Seats::TooFew {
                groups,
                places,
                beside: false,
            };
        }
        search.for_sure = false;
        let mut found = Vec::new();
        let fits = search.each(&near, None, &mut found);
        search.for_sure = true;
        if fits != Some(true) {
            if search.each(&near, None, &mut Vec::new()) != Some(false) {
                return Seats::Unknown;
            }
            let places = search.one_for_all(&near);
            return Seats::TooFew {
                groups: near,
                places: places.into_iter().map(|all| all[0]).collect(),
                beside: true,
            };
        }
        for &g in &near {
            for (place, may) in may_be[g].iter_mut().enumerate() {
                let one = (g, place);
                if !found.contains(&one) {
                    *may = search.each(&near, Some(one), &mut Vec::new()) != Some(false);
                }
            }
        }
    }
    Seats::Each(may_be)
}

struct Search<'a> {
    groups: &'a [Group],
    work: usize,
    /// Whether two bolts are in each other's way only if they are so with all their play.
    for_sure: bool,
}

impl Search<'_> {
    fn rod(&self, (group, place): At) -> &Rod {
        &self.groups[group].rods[place]
    }

    fn meet(&mut self, a: At, b: At) -> bool {
        self.work += 1;
        match self.for_sure {
            true => self.rod(a).meets_for_sure(self.rod(b)),
            false => self.rod(a).meets(self.rod(b)),
        }
    }

    /// The groups, those together of which any two bolts are in each other's way somewhere.
    fn together(&mut self) -> Vec<Vec<usize>> {
        let mut all: Vec<Vec<usize>> = Vec::new();
        for g in 0..self.groups.len() {
            let mut own = vec![g];
            let mut apart = Vec::new();
            for others in all {
                let meets = others.iter().any(|&o| {
                    (0..self.groups[g].rods.len())
                        .any(|p| (0..self.groups[o].rods.len()).any(|q| self.meet((g, p), (o, q))))
                });
                match meets {
                    true => own.extend(others),
                    false => apart.push(others),
                }
            }
            own.sort_unstable();
            apart.push(own);
            all = apart;
        }
        all
    }

    /// The places of these groups, those together of which each is in the way of each other one.
    fn one_for_all(&mut self, near: &[usize]) -> Vec<Vec<At>> {
        let mut all: Vec<Vec<At>> = Vec::new();
        for &g in near {
            for place in 0..self.groups[g].rods.len() {
                let here = (g, place);
                let of = (0..all.len()).find(|&k| all[k].iter().all(|&o| self.meet(here, o)));
                match of {
                    Some(k) => all[k].push(here),
                    None => all.push(vec![here]),
                }
            }
        }
        all
    }

    /// Bolts that have fewer places than they are, if each of those ([`Self::one_for_all`]) takes one bolt: their groups, and
    /// one of each.
    fn too_few(&mut self, near: &[usize]) -> Option<(Vec<usize>, Vec<At>)> {
        let places = self.one_for_all(near);
        let bolts = near
            .iter()
            .flat_map(|&g| std::iter::repeat_n(g, self.groups[g].count));
        let bolts: Vec<usize> = bolts.collect();
        let of = |g: usize| -> Vec<usize> {
            let own = |k: &usize| places[*k].iter().any(|(o, _)| *o == g);
            (0..places.len()).filter(own).collect()
        };
        let mut taken: Vec<Option<usize>> = vec![None; places.len()];
        for bolt in 0..bolts.len() {
            // (Which place each place that was looked at was come to from, and the bolts that were asked.)
            let mut from: Vec<Option<Option<usize>>> = vec![None; places.len()];
            let mut asked = vec![(bolt, None)];
            let mut next = 0;
            let mut end = None;
            while let Some(&(b, came)) = asked.get(next).filter(|_| end.is_none()) {
                next += 1;
                for k in of(bolts[b]) {
                    if from[k].is_some() {
                        continue;
                    }
                    from[k] = Some(came);
                    match taken[k] {
                        Some(other) => asked.push((other, Some(k))),
                        None => {
                            end = Some(k);
                            break;
                        }
                    }
                }
            }
            let Some(mut k) = end else {
                let mut groups: Vec<usize> = asked.iter().map(|(b, _)| bolts[*b]).collect();
                groups.sort_unstable();
                groups.dedup();
                let there = (0..places.len()).filter(|&k| from[k].is_some());
                let there = there.filter_map(|k| {
                    let own = |place: &&At| groups.contains(&place.0);
                    places[k].iter().find(own).copied()
                });
                return Some((groups.clone(), there.collect()));
            };
            loop {
                match from[k].flatten() {
                    Some(before) => {
                        taken[k] = taken[before];
                        k = before;
                    }
                    None => {
                        taken[k] = Some(bolt);
                        break;
                    }
                }
            }
        }
        None
    }

    /// Whether each bolt of these groups finds a place beside the others, one of them (if it is given) in `one`: then
    /// where (`chosen`). `None`: there are too many ways to try.
    fn each(&mut self, near: &[usize], one: Option<At>, chosen: &mut Vec<At>) -> Option<bool> {
        chosen.extend(one);
        let left = |g: usize| self.groups[g].count - usize::from(one.is_some_and(|o| o.0 == g));
        let mut order: Vec<(usize, usize)> = near.iter().map(|&g| (g, left(g))).collect();
        order.sort_by_key(|&(g, left)| (self.groups[g].rods.len().saturating_sub(left), g));
        self.rest(&order, 0, chosen)
    }

    /// [`Self::each`] of the bolts that are left (a group, and how many of it), the first of them in no place before `from`.
    fn rest(
        &mut self,
        order: &[(usize, usize)],
        from: usize,
        chosen: &mut Vec<At>,
    ) -> Option<bool> {
        let Some((&(g, left), others)) = order.split_first() else {
            return Some(true);
        };
        if left == 0 {
            return self.rest(others, 0, chosen);
        }
        let mut free = Vec::new();
        for place in from..self.groups[g].rods.len() {
            if !chosen.iter().any(|&o| self.meet((g, place), o)) {
                free.push(place);
            }
        }
        if self.work > MAX_WORK {
            return None;
        }
        let mut order = order.to_vec();
        order[0].1 -= 1;
        for (at, &place) in free.iter().enumerate() {
            if free.len() - at < left {
                break;
            }
            chosen.push((g, place));
            match self.rest(&order, place + 1, chosen) {
                Some(false) => chosen.pop(),
                known => return known,
            };
        }
        Some(false)
    }
}

#[cfg(test)]
mod tests;
