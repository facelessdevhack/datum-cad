//! What a sweep has seen of a `clearance` requirement: one line for all the pairs it names, however
//! many, and the same for a program.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::discharge::Status;
use datum_core::ir::{Design, Metric, Obligation, ShapeId};
use datum_core::motion_check::{Nearest, PairGap, PairMotion, Shown, Sweep, GAP_MM};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use super::{at, at_least, elsewhere, measured_as, members, names, nearness};
use crate::report;
use crate::told::{exact, joint_name, Scale};

/// The pairs of a requirement, by the two shapes it names.
pub type Required = BTreeMap<(ShapeId, ShapeId), BTreeSet<(usize, usize)>>;

/// How near the parts of one requirement come in one sweep.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Way {
    #[serde(default)]
    pub(crate) basis: datum_core::basis::Basis,
    /// The two shapes the requirement names.
    of: (usize, usize),
    /// Which `emit` of the program was swept.
    emit: usize,
    text: String,
    record: Value,
}

impl Way {
    /// Those of requirement `o`.
    pub fn under<'w>(all: &'w [Way], o: &Obligation) -> Vec<&'w Way> {
        let named = o.predicate.iter().find(|p| p.metric == Metric::Clearance);
        let of = named.map(|p| (p.a.0, p.b.0));
        all.iter().filter(|w| Some(w.of) == of).collect()
    }

    /// The lines under a requirement. Where several emitted assemblies move it each says which.
    pub fn lines(under: &[&Way]) -> Vec<String> {
        let several = under.windows(2).any(|w| w[0].emit != w[1].emit);
        let emit = |w: &Way| match several {
            true => format!(" (emit #{})", w.emit),
            false => String::new(),
        };
        let line = |w: &&Way| format!("{}{}", w.text, emit(w));
        under.iter().map(line).collect()
    }

    pub fn records(under: &[&Way]) -> Vec<Value> {
        under.iter().map(|w| w.record.clone()).collect()
    }
}

/// Nowhere on the way a pair is known to be nearer (mm).
fn least(g: &PairGap) -> f64 {
    match g.nearest {
        Nearest::Seen { least, .. } | Nearest::Beyond { least } | Nearest::Unmeasured { least } => {
            least.max(0.0)
        }
    }
}

/// The pairs of a requirement that a sweep moves.
struct Group<'s> {
    collide: Vec<&'s PairMotion>,
    /// The others, the smaller index first.
    seen: Vec<PairGap>,
    beyond: Vec<PairGap>,
    unmeasured: Vec<PairGap>,
}

/// What there is to say about it.
enum Told<'g> {
    Collision(&'g PairMotion),
    /// The nearest pair: its gap, the driver value there, the least that any measured pair may have.
    Gap(&'g PairGap, f64, f64, f64),
    /// No sample that was measured is nearer than [`GAP_MM`]; the least where one was not.
    Beyond(Option<f64>),
    Nothing,
}

impl<'s> Group<'s> {
    /// `None`: the sweep moves none of them.
    fn of(sweep: &'s Sweep, pairs: &BTreeSet<(usize, usize)>) -> Option<Group<'s>> {
        let mut judged: BTreeMap<(usize, usize), &PairMotion> = (sweep.pairs.iter())
            .map(|p| ((p.a.min(p.b), p.a.max(p.b)), p))
            .filter(|(m, _)| pairs.contains(m))
            .collect();
        let mut group = Group {
            collide: (judged.values().copied())
                .filter(|p| p.status == Status::Fail)
                .collect(),
            seen: Vec::new(),
            beyond: Vec::new(),
            unmeasured: Vec::new(),
        };
        judged.retain(|_, p| p.status != Status::Fail);
        let hit: BTreeSet<_> = group
            .collide
            .iter()
            .map(|p| (p.a.min(p.b), p.a.max(p.b)))
            .collect();
        for g in &sweep.gaps {
            let m = members(g);
            if !pairs.contains(&m) || hit.contains(&m) {
                continue;
            }
            judged.remove(&m);
            let list = match g.nearest {
                Nearest::Seen { .. } => &mut group.seen,
                Nearest::Beyond { .. } => &mut group.beyond,
                Nearest::Unmeasured { .. } => &mut group.unmeasured,
            };
            list.push(g.clone());
        }
        // Without a pose of the machine no gap is looked for.
        group.unmeasured.extend(judged.values().map(|p| PairGap {
            a: p.a,
            b: p.b,
            with: [""; 2],
            nearest: Nearest::Unmeasured { least: 0.0 },
        }));
        (group.all() > 0).then_some(group)
    }

    fn measured(&self) -> usize {
        self.seen.len() + self.beyond.len()
    }

    fn all(&self) -> usize {
        self.collide.len() + self.measured() + self.unmeasured.len()
    }

    fn told(&self) -> Told<'_> {
        if let Some(p) = self.collide.first() {
            return Told::Collision(p);
        }
        let seen = |g| match g {
            &PairGap {
                nearest: Nearest::Seen { gap, at, least },
                ..
            } => Some((g, gap, at, least)),
            _ => None,
        };
        let all = self.seen.iter().filter_map(seen);
        let least = all.clone().map(|(.., least)| least).reduce(f64::min);
        let nearest = all.min_by_key(|(g, gap, ..)| nearness(*gap, g));
        match (nearest, least) {
            // (Of those beyond it is not known whether one is nearer than such a gap.)
            (Some((_, gap, ..)), _) if gap >= GAP_MM && !self.beyond.is_empty() => {
                Told::Beyond(least)
            }
            (Some((g, gap, at, _)), Some(least)) => Told::Gap(g, gap, at, least),
            _ if self.beyond.is_empty() => Told::Nothing,
            _ => Told::Beyond(None),
        }
    }

    /// The least that a pair without a measurement may have.
    fn unmeasured_least(&self) -> Option<f64> {
        self.unmeasured.iter().map(least).reduce(f64::min)
    }

    /// The least that any pair may have. `None`: nothing is known of one of them, or it collides.
    fn least(&self) -> Option<f64> {
        let unknown = |g| least(g) <= 0.0;
        let all = [&self.seen, &self.beyond, &self.unmeasured];
        if !self.collide.is_empty() || all.iter().copied().flatten().any(unknown) {
            return None;
        }
        all.into_iter().flatten().map(least).reduce(f64::min)
    }

    /// The one pair that the line names.
    fn named(&self) -> Option<(usize, usize)> {
        match self.told() {
            Told::Collision(p) => Some((p.a.min(p.b), p.a.max(p.b))),
            Told::Gap(g, ..) => Some(members(g)),
            Told::Beyond(_) => self.only(&[&self.seen, &self.beyond]).map(members),
            Told::Nothing => self.only(&[&self.unmeasured]).map(members),
        }
    }

    fn only<'g>(&self, of: &[&'g [PairGap]]) -> Option<&'g PairGap> {
        let mut all = of.iter().flat_map(|l| l.iter());
        all.next().filter(|_| all.next().is_none())
    }

    fn text(&self, design: &Design, sweep: &Sweep, name: &impl Fn(usize) -> String) -> String {
        let shown = Shown::component(design, sweep.joint, sweep.component);
        let drive = joint_name(design, sweep.joint);
        let who = |one: Option<&PairGap>, n: usize| match one {
            Some(g) => names(g, name),
            None => format!("{n} pairs"),
        };
        let not_measured = match (self.unmeasured.len(), self.unmeasured_least()) {
            (0, _) | (_, None) => String::new(),
            (1, Some(least)) => format!("; 1 more pair not measured{}", at_least(least)),
            (n, Some(least)) => format!("; {n} more pairs not measured{}", at_least(least)),
        };
        match self.told() {
            Told::Collision(p) => {
                let there = p.at.map_or(format!("on the way of {drive}"), |q| {
                    format!("with {drive} at {}", shown.text(q))
                });
                let count = match self.all() {
                    1 => String::new(),
                    all => format!("; {} of {all} pairs do", self.collide.len()),
                };
                format!(
                    "`{}` / `{}` — they collide, {there}{count}{not_measured}",
                    name(p.a),
                    name(p.b)
                )
            }
            Told::Gap(g, gap, there, least) => {
                let count = match self.measured() {
                    1 => String::new(),
                    n => format!(", the nearest of {n} pairs"),
                };
                format!(
                    "{} — smallest gap seen {gap:.3}mm, with {drive} at {}{count}{not_measured}{}",
                    names(g, name),
                    at(shown, there),
                    elsewhere(gap, least)
                )
            }
            Told::Beyond(least) => {
                let who = who(self.only(&[&self.seen, &self.beyond]), self.measured());
                match least.filter(|l| *l < GAP_MM) {
                    None => format!(
                        "{who} — at no sample of {drive} nearer than {GAP_MM:.0}mm{not_measured}"
                    ),
                    Some(least) => format!(
                        "{who} — at no measured sample of {drive} nearer than {GAP_MM:.0}mm, but it \
                         may be down to {least:.3}mm{not_measured}"
                    ),
                }
            }
            Told::Nothing => format!(
                "{} — gap not measured on the way of {drive}{}",
                who(self.only(&[&self.unmeasured]), self.unmeasured.len()),
                self.unmeasured_least().map_or(String::new(), at_least)
            ),
        }
    }

    fn record(
        &self,
        design: &Design,
        sweep: &Sweep,
        emit: usize,
        name: &impl Fn(usize) -> String,
    ) -> Value {
        let scale = Scale::component(design, sweep.joint, sweep.component);
        let pair = self.named();
        let (hit, seen) = match self.told() {
            Told::Collision(p) => (p.at.map(|q| scale.value(q)), None),
            Told::Gap(g, gap, at, _) => (None, Some((g, exact(gap), scale.counted(at)))),
            Told::Beyond(_) | Told::Nothing => (None, None),
        };
        json!({
            "assembly_number": emit,
            "drive": joint_name(design, sweep.joint),
            "unit": scale.unit(),
            "from": scale.value(sweep.lo),
            "to": scale.value(sweep.hi),
            "moving_pairs": self.all(),
            "colliding_pairs": self.collide.len(),
            "unmeasured_pairs": self.unmeasured.len(),
            "a": pair.map(|p| name(p.0)),
            "b": pair.map(|p| name(p.1)),
            "collides_at_drive": hit,
            "smallest_gap_mm": seen.map(|s| s.1),
            "smallest_gap_at_drive": seen.map(|s| s.2),
            "gap_at_least_mm": self.least().map(exact),
            "measured_as": seen.map_or(Vec::new(), |s| measured_as(s.0, name)),
        })
    }
}

/// What the sweep has seen of every requirement that it moves.
pub fn ways(
    design: &Design,
    sweep: &Sweep,
    required: &Required,
    emit: usize,
    name: impl Fn(usize) -> String,
) -> Vec<Way> {
    let way = |(&(a, b), pairs): (&(ShapeId, ShapeId), &BTreeSet<_>)| {
        let group = Group::of(sweep, pairs)?;
        Some(Way {
            basis: Default::default(),
            of: (a.0, b.0),
            emit,
            text: group.text(design, sweep, &name),
            record: group.record(design, sweep, emit, &name),
        })
    };
    required.iter().filter_map(way).collect()
}

/// The pairs that the lines of the requirements name, the smaller index first.
pub fn told(sweep: &Sweep, required: &Required) -> BTreeSet<(usize, usize)> {
    let named = |pairs| Group::of(sweep, pairs)?.named();
    required.values().filter_map(named).collect()
}

/// The lines of the requirements where the command judges none: each with what it asks for.
pub fn not_judged(design: &Design, ways: &[Way]) {
    for o in &design.obligations {
        for line in Way::lines(&Way::under(ways, o)) {
            report::line(format_args!("  gap: {}: {line}", o.description));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sweep of a rail from 0 to 30 mm with these gaps, and the design with the rail.
    fn swept(gaps: &[Nearest]) -> (Design, Sweep, BTreeSet<(usize, usize)>) {
        let source = "struct Way { d: Length }
fn along(d: Length) -> Solid { return rotate(cylinder(d, 10mm, datum_z()), 0, 1, 0, 90deg); }
fn main() {
    process fdm;
    let base = move(box(9mm, 9mm, 2mm), 0mm, 0mm, -10mm);
    let car = box(4mm, 4mm, 4mm);
    rail(provide(base.x, Way { d: 2.4mm }, along(2.4mm)), provide(car.x, Way { d: 2mm }, along(2mm)), 0mm, 30mm);
    emit assembly(base, car);
}";
        let result = datum_core::pipeline::compile(source);
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let gap = |(k, nearest): (usize, &Nearest)| PairGap {
            a: 0,
            b: k + 1,
            with: [""; 2],
            nearest: *nearest,
        };
        let sweep = Sweep {
            joint: 0,
            component: 0,
            beyond: Default::default(),
            lo: 0.0,
            hi: 30.0,
            moved_with: vec![0],
            samples: 2,
            pairs: Vec::new(),
            gaps: gaps.iter().enumerate().map(gap).collect(),
            fitted_gaps: Vec::new(),
            out_of_range: Vec::new(),
            partly: Vec::new(),
            unsolved: Vec::new(),
            unsettled: Vec::new(),
            undecided: Vec::new(),
            poses: Vec::new(),
            travels: Vec::new(),
            others_apart: true,
            springs: Vec::new(),
            statics: Vec::new(),
            spring_diagnostics: Vec::new(),
        };
        let pairs = (1..=gaps.len()).map(|b| (0, b)).collect();
        (result.design.unwrap(), sweep, pairs)
    }

    fn told(gaps: &[Nearest]) -> (String, Value) {
        said(swept(gaps))
    }

    fn said((design, sweep, pairs): (Design, Sweep, BTreeSet<(usize, usize)>)) -> (String, Value) {
        let required = BTreeMap::from([((ShapeId(3), ShapeId(4)), pairs)]);
        let all = ways(&design, &sweep, &required, 1, |m| format!("p{m}"));
        let [way] = &all[..] else { panic!("{all:?}") };
        let numbers = [
            "moving_pairs",
            "unmeasured_pairs",
            "a",
            "b",
            "smallest_gap_mm",
        ]
        .into_iter()
        .chain(["smallest_gap_at_drive", "gap_at_least_mm"])
        .map(|of| way.record[of].clone())
        .collect();
        (way.text.clone(), numbers)
    }

    fn seen(gap: f64, at: f64, least: f64) -> Nearest {
        Nearest::Seen { gap, at, least }
    }

    const BEYOND: Nearest = Nearest::Beyond { least: GAP_MM };

    fn unmeasured(least: f64) -> Nearest {
        Nearest::Unmeasured { least }
    }

    // Value: protects=pairs that were not measured are counted beside the nearest one, with what is
    // known of them, and never pass for measured; fails_when=they are left out, or counted among those
    // the nearest is the nearest of; why_new=no machine of the tests has both; seam=Group; no_claim=none
    #[test]
    fn what_was_not_measured_is_counted_beside_the_nearest() {
        let (text, record) = told(&[
            seen(0.9, 1.0, 0.8),
            unmeasured(1.5),
            seen(0.5, 4.0, 0.45),
            BEYOND,
            unmeasured(1.2),
        ]);
        assert_eq!(
            text,
            "`p0` / `p3` — smallest gap seen 0.500mm, with rail #0 at 4.000mm, the nearest of 3 pairs; \
             2 more pairs not measured, but not smaller than 1.200mm; elsewhere it may be down to 0.450mm"
        );
        assert_eq!(record, json!([5, 2, "p0", "p3", 0.5, 4.0, 0.45]));
        // Nothing is known of one: the least gap of them all is not known either.
        let (text, record) = told(&[BEYOND, unmeasured(0.0), BEYOND]);
        assert_eq!(
            text,
            "2 pairs — at no sample of rail #0 nearer than 2mm; 1 more pair not measured"
        );
        assert_eq!(record, json!([3, 1, null, null, null, null, null]));
        let (text, record) = told(&[unmeasured(0.0)]);
        assert_eq!(text, "`p0` / `p1` — gap not measured on the way of rail #0");
        assert_eq!(record, json!([1, 1, "p0", "p1", null, null, null]));
        let (text, record) = told(&[unmeasured(1.7), unmeasured(1.6)]);
        assert_eq!(
            text,
            "2 pairs — gap not measured on the way of rail #0, but not smaller than 1.600mm"
        );
        assert_eq!(record, json!([2, 2, null, null, null, null, 1.6]));
    }

    // Value: protects=the bound is the smallest of all the pairs, also of one that is not the nearest;
    // fails_when=a pair that may be nearer than the nearest seen is passed over in silence; why_new=as
    // above; seam=Group::told; no_claim=none
    #[test]
    fn the_bound_is_that_of_all_the_pairs() {
        let (text, record) = told(&[seen(0.5, 4.0, 0.495), seen(0.8, 1.0, 0.1)]);
        assert!(
            text.ends_with(", the nearest of 2 pairs; elsewhere it may be down to 0.100mm"),
            "{text}"
        );
        assert_eq!(record, json!([2, 0, "p0", "p1", 0.5, 4.0, 0.1]));
    }

    // Value: protects=which of two pairs of the same gap is named hangs on their order, not on the last
    // digit of a measurement; fails_when=two ways to measure the same machine name two pairs; why_new=as
    // above; seam=nearness; no_claim=none
    #[test]
    fn of_two_pairs_as_near_the_first_is_named() {
        for noise in [-1e-10, 0.0, 1e-10] {
            let (text, _) = told(&[
                seen(0.9, 1.0, 0.9),
                seen(0.3 + noise, 2.0, 0.3),
                seen(0.3, 5.0, 0.3),
            ]);
            assert_eq!(
                text,
                "`p0` / `p2` — smallest gap seen 0.300mm, with rail #0 at 2.000mm, the nearest of 3 pairs"
            );
        }
    }

    // Value: protects=a gap of 2 mm or more is not told as the smallest beside pairs of which only
    // "beyond 2 mm" is known; fails_when=2.3 mm is told and another pair is 2.1 mm away; why_new=as above;
    // seam=Group::told; no_claim=none
    #[test]
    fn a_gap_beyond_the_limit_is_no_smallest_one() {
        let (text, record) = told(&[BEYOND, seen(2.3, 4.0, 1.7)]);
        assert_eq!(
            text,
            "2 pairs — at no measured sample of rail #0 nearer than 2mm, but it may be down to 1.700mm"
        );
        assert_eq!(record, json!([2, 0, null, null, null, null, 1.7]));
        let (text, record) = told(&[seen(2.3, 4.0, 1.7)]);
        assert_eq!(
            text,
            "`p0` / `p1` — smallest gap seen 2.300mm, with rail #0 at 4.000mm; elsewhere it may be down to \
             1.700mm"
        );
        assert_eq!(record, json!([1, 0, "p0", "p1", 2.3, 4.0, 1.7]));
    }

    // Value: protects=what a sweep has seen of the requirements comes back from the cache as it was;
    // fails_when=a field is lost on the way and a second run tells less; why_new=it is stored beside the
    // verdict; seam=verdict_cache::Outcome; no_claim=none
    #[test]
    fn what_was_seen_is_stored_whole() {
        use crate::verdict_cache::Outcome;
        let (design, sweep, pairs) = swept(&[seen(1.0 / 3.0, 0.1 + 0.2, 0.1), unmeasured(0.0)]);
        let required = BTreeMap::from([((ShapeId(3), ShapeId(4)), pairs)]);
        let stored = (
            Status::Pass,
            ways(&design, &sweep, &required, 2, |m| format!("p{m}")),
        );
        let bytes = stored.encode().expect("storable");
        assert_eq!(<(Status, Vec<Way>)>::decode(&bytes), Some(stored));
        assert_eq!(
            <(Status, Vec<Way>)>::decode(&bytes[..bytes.len() - 1]),
            None
        );
    }

    // Value: protects=beside a pair that collides the pairs that were not measured are counted in the
    // line as in the record; fails_when=the line has the collisions alone; why_new=no other test has
    // both; seam=Group::text; no_claim=none
    #[test]
    fn what_was_not_measured_is_counted_beside_a_collision() {
        let (design, mut sweep, mut pairs) = swept(&[unmeasured(0.0)]);
        sweep.pairs.push(PairMotion::colliding(0, 2, 6.0));
        pairs.insert((0, 2));
        let (text, record) = said((design, sweep, pairs));
        assert_eq!(
            text,
            "`p0` / `p2` — they collide, with rail #0 at 6.000mm; 1 of 2 pairs do; 1 more pair \
             not measured"
        );
        assert_eq!(record[1], 1);
    }
}
