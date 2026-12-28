//! What is known of the bolts at each place they may be in ([`super::super::spots`]), and what of it an order is asked
//! for: that a bolt goes in wherever it is, or that it does somewhere.

use super::super::spots::seats::{seats, Group, Rod, Seats};
use super::super::{better, worst};
use crate::discharge::Status;

/// What is known of a bolt and another part: whether that leaves its tool room free, whether that goes on past the bolt,
/// and whether that is not in the way of its head, of its shank and washer, nor of its nut where they are.
pub(super) type Verdicts = [Status; 5];

/// What a part may be in the way of when a bolt goes in, and its [`Verdicts`].
const IN_THE_WAY_OF: [(usize, &str); 4] = [(0, "tool"), (2, "head"), (3, "shank"), (4, "nut")];

/// A bolt in each of its places.
pub(super) struct Judged {
    /// The same number for all that are alike.
    pub like: usize,
    /// By place, then by member. (Of a bolt whose places are not known: one that stands for all of them.)
    pub at: Vec<Vec<Verdicts>>,
    /// None: its places are not known.
    pub rods: Vec<Rod>,
    /// Whether these are shown to be all.
    pub complete: bool,
}

pub(super) struct Table {
    of: Vec<Judged>,
    /// The bolts of which the first cannot leave somewhere while the second is in somewhere.
    over: Vec<(usize, usize)>,
}

/// More orders than this are not searched for one answer.
const MAX_ORDERS: usize = 400;

/// What an order is asked for.
#[derive(Clone, Copy)]
pub(super) enum Asked {
    /// Each bolt goes in at every place it may be in.
    Everywhere,
    /// It does so at one of them.
    Somewhere,
    /// The same, but this bolt at this place.
    There(usize, usize),
}

/// The first of the `members` that is in the way of a bolt with these verdicts, and of what of it.
pub(super) fn in_the_way(
    members: impl Iterator<Item = usize> + Clone,
    verdicts: impl Fn(usize) -> Verdicts,
) -> Option<(usize, &'static str)> {
    IN_THE_WAY_OF.into_iter().find_map(|(of, what)| {
        let mut members = members.clone();
        let m = members.find(|&m| verdicts(m)[of] == Status::Fail)?;
        Some((m, what))
    })
}

/// Whether a bolt goes in past a part it has these verdicts with.
pub(super) fn goes_in(verdicts: Verdicts) -> Status {
    let each = IN_THE_WAY_OF.into_iter().map(|(of, _)| verdicts[of]);
    each.fold(Status::Pass, worst)
}

impl Table {
    pub fn new(of: Vec<Judged>) -> Table {
        let is_over = |a: &Judged, b: &Judged| {
            let mut both = a
                .rods
                .iter()
                .flat_map(|r| b.rods.iter().map(move |s| (r, s)));
            both.any(|(a, b)| !a.meets(b) && b.is_over(a))
        };
        let mut over = Vec::new();
        for i in 0..of.len() {
            for j in (0..of.len()).filter(|&j| j != i) {
                let known = (0..i).find(|&k| of[k].like == of[i].like && k != j);
                let known = known.filter(|_| of[i].like != of[j].like);
                let is = match known {
                    Some(k) => over.contains(&(k, j)),
                    None => is_over(&of[i], &of[j]),
                };
                if is {
                    over.push((i, j));
                }
            }
        }
        Table { of, over }
    }

    /// Whether some bolt may be in more than one place.
    pub fn several(&self) -> bool {
        self.of.iter().any(|b| b.at.len() > 1)
    }

    pub fn view(&self, asked: Asked) -> View<'_> {
        View { table: self, asked }
    }

    /// The places at which each bolt goes in when the others are where that lets it: `goes_in` is asked for one bolt of
    /// each kind at each place. `None`: there are too many to ask.
    pub fn usable(&self, mut goes_in: impl FnMut(Asked) -> bool) -> Option<Vec<Vec<bool>>> {
        let first = |i: usize| (0..i).find(|&k| self.of[k].like == self.of[i].like);
        let own = (0..self.of.len()).filter(|&i| first(i).is_none());
        if own.map(|i| self.of[i].at.len()).sum::<usize>() > MAX_ORDERS {
            return None;
        }
        let mut out: Vec<Vec<bool>> = Vec::new();
        for (i, bolt) in self.of.iter().enumerate() {
            let known = first(i).and_then(|k| out.get(k).cloned());
            let places = 0..bolt.at.len();
            out.push(known.unwrap_or_else(|| {
                places
                    .map(|place| goes_in(Asked::There(i, place)))
                    .collect()
            }));
        }
        Some(out)
    }

    /// The bolts that are more than there are `usable` places for them, and one of those places for each that there is.
    pub fn too_few(&self, usable: &[Vec<bool>]) -> Option<(Vec<usize>, Vec<[f64; 2]>, bool)> {
        let mut of_group: Vec<Vec<usize>> = Vec::new();
        let known = |i: &usize| self.of[*i].complete && !self.of[*i].rods.is_empty();
        for i in (0..self.of.len()).filter(known) {
            match of_group
                .iter_mut()
                .find(|g| self.of[g[0]].like == self.of[i].like)
            {
                Some(group) => group.push(i),
                None => of_group.push(vec![i]),
            }
        }
        let groups = of_group.iter().map(|g| {
            let usable = self.of[g[0]].rods.iter().zip(&usable[g[0]]);
            Group {
                count: g.len(),
                rods: usable
                    .filter(|(_, is)| **is)
                    .map(|(rod, _)| rod.clone())
                    .collect(),
            }
        });
        let groups: Vec<Group> = groups.collect();
        let Seats::TooFew {
            groups: few,
            places,
            beside,
        } = seats(&groups)
        else {
            return None;
        };
        let bolts = few.iter().flat_map(|&g| of_group[g].iter().copied());
        let places = places.iter().map(|&(g, k)| groups[g].rods[k].at);
        Some((bolts.collect(), places.collect(), beside))
    }

    /// The places of a bolt that there are verdicts for, where those are known.
    pub fn rods(&self, bolt: usize) -> &[Rod] {
        self.of.get(bolt).map_or(&[], |b| &b.rods)
    }

    /// The first member that is in the way of this bolt there, and of what of it, of those that are asked for.
    pub fn blocker(
        &self,
        (bolt, place): (usize, usize),
        members: impl Iterator<Item = usize> + Clone,
    ) -> Option<(usize, &'static str)> {
        let at = self.of[bolt].at.get(place)?;
        in_the_way(members, |m| at[m])
    }
}

/// A [`Table`] as an order is asked for.
#[derive(Clone, Copy)]
pub(super) struct View<'a> {
    pub table: &'a Table,
    asked: Asked,
}

impl View<'_> {
    fn places(&self, bolt: usize) -> std::ops::Range<usize> {
        match self.asked {
            Asked::There(own, place) if own == bolt => place..place + 1,
            _ => 0..self.table.of[bolt].at.len(),
        }
    }

    /// What is so of a bolt that has these verdicts at its places.
    fn all(&self, mut each: impl Iterator<Item = Status>) -> Status {
        let Some(first) = each.next() else {
            return Status::Pass;
        };
        match self.asked {
            Asked::Everywhere => {
                each.fold(first, |a, b| if a == b { a } else { Status::Indeterminate })
            }
            Asked::Somewhere | Asked::There(..) => each.fold(first, better),
        }
    }

    /// The verdicts of a bolt and one member.
    pub fn past(&self, bolt: usize, member: usize) -> Verdicts {
        let at = &self.table.of[bolt].at;
        [0, 1, 2, 3, 4].map(|what| self.all(self.places(bolt).map(|p| at[p][member][what])))
    }

    /// Whether a bolt leaves with these members and these bolts in.
    pub fn leaves(
        &self,
        bolt: usize,
        members: impl Iterator<Item = usize> + Clone,
        fitted: &[bool],
    ) -> Status {
        self.all(
            self.places(bolt)
                .map(|place| self.leaves_from((bolt, place), members.clone(), fitted)),
        )
    }

    /// [`Self::leaves`], from one place.
    pub fn leaves_from(
        &self,
        (bolt, place): (usize, usize),
        members: impl Iterator<Item = usize>,
        fitted: &[bool],
    ) -> Status {
        let at = &self.table.of[bolt].at[place];
        let past = members.map(|m| goes_in(at[m])).fold(Status::Pass, worst);
        let over = self
            .table
            .over
            .iter()
            .filter(|(own, o)| *own == bolt && fitted[*o]);
        over.map(|(_, o)| self.past_the_bolt((bolt, place), *o))
            .fold(past, worst)
    }

    /// Whether a bolt leaves its place with this other one in.
    fn past_the_bolt(&self, (bolt, place): (usize, usize), other: usize) -> Status {
        let own = &self.table.of[bolt].rods[place];
        let others = self
            .places(other)
            .filter_map(|p| self.table.of[other].rods.get(p));
        let both_there = others.filter(|other| !own.meets(other));
        self.all(both_there.map(|other| match other.is_over(own) {
            true => Status::Fail,
            false => Status::Pass,
        }))
    }

    /// Takes these bolts out one after the other, the first one that leaves first: whether all do, and those that did.
    /// `members`: those that are in.
    pub fn take_out(
        &self,
        bolts: &[usize],
        members: &[usize],
        fitted: &[bool],
    ) -> (Status, Vec<usize>) {
        let (mut left, mut out) = (fitted.to_vec(), Vec::new());
        let still =
            |left: &[bool]| -> Vec<usize> { bolts.iter().copied().filter(|&i| left[i]).collect() };
        let leaves = |i: usize, left: &[bool]| self.leaves(i, members.iter().copied(), left);
        while let Some(i) = (still(&left).into_iter()).find(|&i| leaves(i, &left) == Status::Pass) {
            left[i] = false;
            out.push(i);
        }
        let stay = still(&left).into_iter();
        let stay = stay.map(|i| leaves(i, &left));
        (stay.fold(Status::Pass, worst), out)
    }

    /// The bolt over this one that it cannot leave past, wherever the two are.
    pub fn under(&self, bolt: usize, fitted: &[bool]) -> Option<usize> {
        let over = self
            .table
            .over
            .iter()
            .filter(|(own, o)| *own == bolt && fitted[*o]);
        let mut over = over.map(|(_, o)| *o);
        over.find(|&o| {
            let mut each = self.places(bolt).map(|p| self.past_the_bolt((bolt, p), o));
            each.all(|st| st == Status::Fail)
        })
    }
}
