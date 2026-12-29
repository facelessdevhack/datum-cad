//! A link of a ride's chain, and what it CARRIES: put together on the bench before the chain is
//! ([`crate::ride_assembly`] proves the rest), part by part like every group that is ([`Workbench`]).
//!
//! What the bench does not show is asked of the search itself, with nothing but the link there: a
//! part with a motion of its own (a snap, a keyed turn), one drawn without clearance, and in the
//! end one that only goes in along a path with turns. The collar of a chain's joint is left on its
//! link: how it gets there is part of the chain's own proof.
//!
//! A part goes on straight along its mates or where what is round it leads it: the faces of the link,
//! of the other parts on that, and its own ([`super::leads`]).
//!
//! What has a step of its own goes on when the chain is snapped together, past the links beside its own
//! in their straight line ([`Loads`]). Where that is not shown it goes on before its link is snapped on,
//! which is what the chain's own proof has, and past the lock collars of the link as that needs them:
//! parked ([`with_collars_parked`]).

use super::advanced::{NoPath, RigidAssembly};
use super::bench::{Piece, Workbench};
use super::dismantle::{called, cannot_leave};
use super::{
    aboard, hardware, Judge, LocatedGeom, OrderSearch, RigidPath, Stuck, StuckHardware, Subassembly,
};
use crate::assembly::{SolveResult, Transform};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, GeometryResult, Placements};
use crate::ride::RideSetup;
use crate::ride_assembly::{ChainAssembly, InLine};

/// A lock collar of the chain, and how far off its lock (world, in the assembly) it is parked.
pub(super) type Park = (usize, [f64; 3]);

/// How a link and what it carries go together.
#[derive(Clone, Default)]
pub(super) struct OnTheLink {
    /// What comes off the link, in that order.
    pub off: Vec<Piece>,
    /// The members and the hardware that do not, or that the chain's own proof is about.
    left: Vec<usize>,
    /// The parts that go on along a path with turns, or lead a group there.
    pub paths: Vec<(usize, RigidPath)>,
    /// The groups that are put together first and go onto the link as one.
    pub groups: Vec<Subassembly>,
    /// The hardware that cannot go in, and why.
    pub stuck: Vec<(Status, StuckHardware)>,
    /// What cannot be put onto the link, in words.
    pub shut_in: Vec<(Status, String)>,
    /// Of that, what no way was found for, and how far it comes off the link.
    pub no_way: Vec<Stuck>,
    /// The bought parts that go onto it by themselves ([`super::aboard`]).
    pub steps: Vec<usize>,
}

impl OnTheLink {
    /// Whether all of it is shown to go onto the link.
    fn goes_on(&self) -> bool {
        self.stuck.is_empty() && self.shut_in.is_empty()
    }

    /// Why something is not.
    fn why(&self) -> Option<&String> {
        let stuck = self.stuck.iter().map(|(_, stuck)| &stuck.why);
        stuck.chain(self.shut_in.iter().map(|(_, why)| why)).next()
    }
}

/// Take what is on the link `base` off it. `unit`: the link, what it carries and the hardware
/// between them; `collars`: of the chain's joints.
pub(super) fn take_apart(
    geom: &mut LocatedGeom<'_>,
    solved: &SolveResult,
    (judge, search): (&mut Judge, OrderSearch),
    backend: &mut impl GeometryBackend,
    link: (usize, &[usize], &[Park]),
) -> OnTheLink {
    let mut steps = Vec::new();
    loop {
        let mut found = off_the_link(geom, solved, judge, backend, link);
        if !found.goes_on() {
            let parked = with_collars_parked(geom, solved, search, backend, link, &found);
            found = Some(parked).filter(OnTheLink::goes_on).unwrap_or(found);
        }
        // (As on the machine: a bought part that is in the way there may go on later.)
        let mut there = vec![false; geom.handles.len()];
        for &x in found.left.iter().chain([&link.0]) {
            there[x] = true;
        }
        let more = match found.goes_on() {
            true => Vec::new(),
            false => {
                let on_it = (link.0, &there[..]);
                let some = aboard::set_apart_where_it_helps(geom, judge, backend, on_it, &mut []);
                match some.is_empty() {
                    true => aboard::set_all_apart(geom, judge, &there, &mut []),
                    false => some,
                }
            }
        };
        if more.is_empty() {
            found.steps = steps;
            return found;
        }
        steps.extend(more);
    }
}

/// How the link goes together with its lock collars parked, as its snaps need them: as it was `found`
/// with each in its lock, if that is clear of them there too, else as it is found now.
fn with_collars_parked(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    search: OrderSearch,
    backend: &mut impl GeometryBackend,
    link: (usize, &[usize], &[Park]),
    found: &OnTheLink,
) -> OnTheLink {
    let (_, unit, collars) = link;
    let on_it = collars.iter().filter(|c| unit.contains(&c.0));
    let parked: Vec<(usize, Transform)> = on_it
        .map(|&(c, [x, y, z])| (c, Transform::translation(x, y, z)))
        .collect();
    if parked.is_empty() {
        return found.clone();
    }
    let mark = backend.arena_mark();
    let there = match placed(geom, backend, unit, &parked) {
        Some(bench) => {
            let mut judge = Judge::new(&bench, search);
            let mut clear = |piece: &Piece| {
                let past = |way| {
                    let mut collars = parked.iter();
                    collars.all(|c| judge.past(&bench, backend, way, c.0) == Status::Pass)
                };
                piece.way().is_some_and(past)
            };
            match found.goes_on() && found.off.iter().all(&mut clear) {
                true => found.clone(),
                false => off_the_link(&bench, solved, &mut judge, backend, link),
            }
        }
        None => {
            let why = "a parked lock collar could not be placed in the kernel".to_string();
            OnTheLink {
                shut_in: vec![(Status::Indeterminate, why)],
                ..Default::default()
            }
        }
    };
    let _ = backend.arena_truncate(mark);
    there
}

/// [`take_apart`] with what is bought where it is.
fn off_the_link(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (base, unit, collars): (usize, &[usize], &[Park]),
) -> OnTheLink {
    let is_collar = |m: &usize| collars.iter().any(|c| c.0 == *m);
    let mut out = OnTheLink::default();
    let mut bench = Workbench::new(geom, base, unit, Vec::new());
    let carried = |bench: &Workbench<'_, '_>| -> Vec<usize> {
        let mut left = bench.left();
        left.retain(|m| !is_collar(m));
        left
    };
    let mut unsure = false;
    while !bench.take_apart(backend) {
        let left = carried(&bench);
        let hardware = geom.hardware().any(|h| bench.present[h]);
        if left.is_empty() && !hardware {
            break;
        }
        if let Some(pieces) = next_judged(geom, judge, backend, &left, &bench.present, &mut unsure)
        {
            pieces.into_iter().for_each(|p| bench.take(p));
            continue;
        }
        let round = RigidAssembly {
            geom,
            solved,
            base,
            present: &bench.present,
            moved: &vec![false; geom.graph.parts.len()],
            only: None,
        }
        .withdraw(judge, backend);
        match round {
            Ok(found) if !is_collar(&found.base) => {
                for (h, way) in &found.first {
                    bench.take(Piece::Hardware(*h, *way));
                }
                out.groups.extend(found.group());
                out.paths.extend(found.path.map(|path| (found.base, path)));
                found.bench.into_iter().for_each(|piece| bench.take(piece));
                bench.take(Piece::Member(found.base, None));
            }
            Err(NoPath::NotMeasured(_)) => {
                unsure = true;
                break;
            }
            _ => break,
        }
    }
    // Hardware that cannot go in says why the parts it holds do not come off.
    let there = bench.present.clone();
    for h in geom.hardware().filter(|&h| there[h]) {
        let stuck = cannot_leave(geom, judge, backend, h, &there);
        out.stuck
            .extend(stuck.filter(|(st, _)| *st != Status::Pass));
    }
    if out.stuck.is_empty() {
        let names = crate::assembly::member_display_names(geom.design, geom.graph);
        let named = |o: usize| called(geom, &names, o).1;
        for m in carried(&bench) {
            let what = match judge.in_the_way_of(geom, backend, m, &there) {
                _ if unsure => "what is in its way could not all be measured".to_string(),
                Some(o) if o != base => format!("{} is in its way", named(o)),
                _ => "no way was found past that, straight on or with turns".to_string(),
            };
            let (status, cannot) = match unsure {
                true => (Status::Indeterminate, "is not shown to go"),
                false => (Status::Fail, "cannot be put"),
            };
            let why = format!(
                "{} {cannot} onto its link {}: {what}",
                named(m),
                named(base)
            );
            out.shut_in.push((status, why));
        }
        if !unsure {
            out.no_way = Stuck::of(geom, backend, (&carried(&bench), &|_| true), &there);
        }
    }
    out.left = (0..there.len())
        .filter(|&x| there[x] && x != base)
        .collect();
    out.off = bench.off;
    out
}

/// The first of the parts `left` on the link that the search lets out of the state `present`, its
/// hardware first.
fn next_judged(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    left: &[usize],
    present: &[bool],
    unsure: &mut bool,
) -> Option<Vec<Piece>> {
    *unsure = false;
    for &m in left {
        let leave = judge.leave(geom, backend, m, present);
        *unsure |= leave.status == Status::Indeterminate;
        if leave.status != Status::Pass {
            continue;
        }
        let mut there = present.to_vec();
        let mut pieces = Vec::new();
        for h in leave.first {
            pieces.push(Piece::Hardware(
                h,
                judge.first_clear(geom, backend, h, &there)?,
            ));
            there[h] = false;
        }
        if let Some(way) = judge.first_clear(geom, backend, m, &there) {
            pieces.push(Piece::Member(m, Some(way)));
            return Some(pieces);
        }
    }
    None
}

/// A link and what is on it.
pub(super) struct Laden {
    pub base: usize,
    /// The link, and the parts on it that have a step of their own on the machine.
    pub members: Vec<usize>,
    /// Those, what goes along with them and the hardware between them.
    pub unit: Vec<usize>,
    /// How that goes onto it.
    pub found: OnTheLink,
    /// It only hangs on the link, and is told with it: no step has to come before another.
    pub hangs: bool,
}

impl Laden {
    /// What of it has a step of its own, in the order it comes off.
    pub(super) fn off(&self) -> &[Piece] {
        match self.hangs {
            true => &[],
            false => &self.found.off,
        }
    }
}

/// When what the links of a chain carry goes on, of what has a step of its own.
#[derive(Default)]
pub(super) struct Loads {
    /// The links that get theirs before they are snapped on.
    pub first: Vec<usize>,
    /// Why something is not shown to go on, before or after.
    pub open: Vec<String>,
    /// Those links, each with the bodies that go onto it.
    before: Vec<(usize, Vec<usize>)>,
    /// The links that get theirs when the chain is together, each with those bodies.
    later: Vec<(usize, Vec<usize>)>,
}

impl Loads {
    /// The loads of the chain of `s`, whose `links` are taken apart in this order.
    pub(super) fn of(
        geom: &LocatedGeom<'_>,
        solved: &SolveResult,
        (s, collars): (&RideSetup, &[Park]),
        search: OrderSearch,
        backend: &mut impl GeometryBackend,
        links: &mut [Laden],
    ) -> Loads {
        let mut loads = Loads::default();
        let line = crate::ride_assembly::in_line(geom.design, geom.graph, solved, s);
        let line = line.and_then(|(motions, parked)| {
            let at = |own: &Laden| s.links.iter().position(|&l| l == own.base);
            let of_links = links.iter().map(|own| motions.get(at(own)?).copied());
            Some((of_links.collect::<Option<Vec<_>>>()?, parked))
        });
        let mut there = vec![false; geom.handles.len()];
        for &x in links.iter().flat_map(|l| &l.unit) {
            there[x] = true;
        }
        for k in 0..links.len() {
            let own = &links[k];
            if own.found.off.is_empty() {
                continue;
            }
            let before_its_snap = |own: &Laden, backend: &mut _| {
                let link = (own.base, &own.unit[..], collars);
                with_collars_parked(geom, solved, search, backend, link, &own.found)
            };
            // (What hangs on the link is there when that is snapped on.)
            let mut parked = own.hangs.then(|| before_its_snap(own, backend));
            if let Some(found) = parked.take_if(|found| found.goes_on()) {
                links[k].found = found;
                continue;
            }
            let mark = backend.arena_mark();
            let beside = line.as_ref();
            let beside = beside.and_then(|to| in_the_line(geom, backend, to, (k, links), &there));
            let left = beside.and_then(|line| off_in_the_line(&line, search, backend, own, &there));
            // (What stood in the line is of no use for the next one.)
            let _ = backend.arena_truncate(mark);
            let is_first = left.is_none();
            if is_first {
                let found = parked.unwrap_or_else(|| before_its_snap(own, backend));
                match found.why() {
                    None => links[k].found = found,
                    Some(why) => loads.open.push(format!(
                        "{why}; that is with the lock collars of the link parked, as its snaps need \
                         them, and it is not shown to go on past the links beside its own when the \
                         chain is together, either"
                    )),
                }
            }
            there = left.unwrap_or(there);
            let own = &mut links[k];
            own.hangs = false;
            let pieces = own.found.off.iter();
            let bodies = pieces.flat_map(|&(Piece::Member(x, _) | Piece::Hardware(x, _))| {
                std::iter::once(x).chain(geom.aboard.on(x).iter().copied())
            });
            let load = (own.base, bodies.collect());
            match is_first {
                true => {
                    loads.first.push(own.base);
                    loads.before.push(load);
                }
                false => loads.later.push(load),
            }
        }
        loads
    }

    /// The chain of `ca`, where it is not shown to go together with all that is ever on it, as the
    /// steps have it: without what goes on when it is together. What then stands in the way on a link
    /// is no proof that there is no order: it is not shown to go on later, no more. `early`: what is
    /// in when the chain is.
    pub(super) fn snap_as_mounted(
        &self,
        geom: &LocatedGeom<'_>,
        solved: &SolveResult,
        (placements, early): (&Placements, &[bool]),
        ca: &mut ChainAssembly,
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<()> {
        type Absent<'a> = &'a [(usize, Vec<usize>)];
        let mut without = |ca: &mut ChainAssembly, absent: Absent| -> GeometryResult<()> {
            let mut on = early.to_vec();
            let bodies = absent.iter().flat_map(|(_, load)| load);
            bodies.for_each(|&x| on[x] = false);
            let (design, graph) = (geom.design, geom.graph);
            let on = geom.standing_fittings(&on);
            let on = hardware::on_members(design, graph, placements.clone(), &on);
            ca.snap_without(design, graph, solved, &on, absent, backend);
            Ok(())
        };
        if ca.unavailable.is_none() && !ca.snaps_together() && !self.later.is_empty() {
            without(ca, &self.later)?;
        }
        if ca.unavailable.is_some() || ca.snaps_together() || self.before.is_empty() {
            return Ok(());
        }
        let mut bare = ca.clone();
        without(&mut bare, &[&self.before[..], &self.later].concat())?;
        let snaps = ca.snaps.iter_mut().zip(&bare.snaps);
        for (step, bare) in snaps.chain(ca.locks.iter_mut().zip(&bare.locks)) {
            if step.status == Status::Fail && bare.status == Status::Pass {
                step.status = Status::Indeterminate;
                step.detail.push_str(
                    "; that is with what the links carry on them, which is not shown to go on \
                     past the links beside its own when the chain is together, either",
                );
            }
        }
        Ok(())
    }
}

/// `geom` with the bodies of `moved` moved, and nothing there but these and `own`, whose ways lead past
/// all of that.
fn placed<'g>(
    geom: &LocatedGeom<'g>,
    backend: &mut impl GeometryBackend,
    own: &[usize],
    moved: &[(usize, Transform)],
) -> Option<LocatedGeom<'g>> {
    let mut there = geom.clone();
    there.boxes = vec![geom.boxes[*own.first()?]; geom.boxes.len()];
    own.iter().for_each(|&x| there.boxes[x] = geom.boxes[x]);
    for &(x, to) in moved {
        there.handles[x] = crate::joint::apply_transform(backend, geom.handles[x], &to).ok()?;
        there.boxes[x] = crate::motion_check::moved_box(&geom.boxes[x], &to);
        there.sboxes[x] = super::trusted_box(&there.boxes[x]);
    }
    let reach = there.aboard.reach(&there.boxes);
    for &x in own {
        there.lead_past_everything(x, &reach[x], None);
    }
    Some(there)
}

/// `geom` with the chain in its straight line, seen from the `k`-th of its `links`, which stays where it
/// is with all that is on it: the other links with what is `there` on them are moved there (`motions`:
/// of each link into the line), and the collar that is still parked.
fn in_the_line<'g>(
    geom: &LocatedGeom<'g>,
    backend: &mut impl GeometryBackend,
    (motions, parked): &InLine,
    (k, links): (usize, &[Laden]),
    there: &[bool],
) -> Option<LocatedGeom<'g>> {
    let back = motions.get(k)?.inverse();
    let mut moved = Vec::new();
    for (i, (link, motion)) in links.iter().zip(motions).enumerate() {
        let to_line = (i != k).then(|| back.compose(motion));
        for &x in link.unit.iter().filter(|&&x| there[x]) {
            let park = parked.filter(|c| c.0 == x);
            let park = park.map(|(_, [x, y, z])| Transform::translation(x, y, z));
            let to = match (to_line, park) {
                (Some(to), Some(park)) => Some(to.compose(&park)),
                (to, park) => to.or(park),
            };
            moved.extend(to.map(|to| (x, to)));
        }
    }
    placed(geom, backend, &links[k].unit, &moved)
}

/// What is left of the state `there` when all that has a step of its own on the link `own` is off it,
/// each piece along its way past everything else in `line` ([`in_the_line`]). `None`: not shown, or a
/// piece has another way than a straight one.
fn off_in_the_line(
    line: &LocatedGeom<'_>,
    search: OrderSearch,
    backend: &mut impl GeometryBackend,
    own: &Laden,
    there: &[bool],
) -> Option<Vec<bool>> {
    let mut judge = Judge::new(line, search);
    let mut left = there.to_vec();
    for piece in &own.found.off {
        let way = piece.way()?;
        let past = line.with_own_reference(way.0, &left);
        if judge.along(line, backend, way, &past) != Status::Pass {
            return None;
        }
        left = line.without(way.0, &left);
    }
    Some(left)
}
