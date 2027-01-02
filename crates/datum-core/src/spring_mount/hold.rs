//! HELD closing members: a compression spring's release deferred to a later member.
//!
//! A spring closed by a straight axial compression ([`GeneralInstalled::axial_compression`])
//! pushes its closing member `b` away from its first seat `a` along the pose's `+Z`. In the
//! mounting order `b` goes in compressing the spring, and is then RELEASED: something must
//! take that push. Without holds the release happens at once, so `b` needs a fastened path
//! to `a` among the parts already in ([`Scene::secured`]). Often the part that takes the push
//! comes later: a yoke pressed against its coils is held by hand while the legs go in from
//! below, and only then rests on their shoulders. Here the release may wait for that part.
//!
//! The spring is RELEASED in a set of present parts when both seats are present and either
//! `b` has that fastened path to `a`, or every `slide` / `rail` of `b` runs along the push,
//! sits at its finished end stop against it, is measured engaged on its finished guide, and
//! goes to a part fastened to `a` — the slides / rails locking `b`'s spin (a keyed rail or
//! two round slides on distinct axis lines), and `b` measured bearing on one of those parts
//! in its end plane (the stop is material, not only a declared range end). Both conditions only grow with the present set, so in the mounting
//! order a spring stays released once it is: the HOLD runs from `b`'s insertion to the first
//! part whose insertion releases it, and the reverse (disassembly) search sees it begin at
//! that part's withdrawal. Whether a closing member is held is a function of the present set
//! alone, which keeps the search's memo of failed states exact.
//!
//! The hold is the closing member's, not a spring's. Springs that share a closing member and a
//! push share its end stops, but each has its own first seat, and a seat may be fastened to the
//! stops later than another (a loose stand that a clamp ties down last), and a printed leaf may
//! wait for the rail stop of the finished assembly: the member is let go only when the LAST of
//! its springs is released ([`mark_holds`]).
//!
//! Only a spring released in the FINISHED assembly may be held (else nothing ever takes the
//! push), at most [`MAX_HELD`] closing member is held at a time (one pair of hands), and a
//! printed coil's guide must be fastened to the first seat before the closing member compresses
//! the coil, exactly as without a hold (the hand holds the closing member, not the coil), so it
//! is in when the hold ends too.

use super::{Scene, SpringStep, AXIAL_EPS};
use crate::assembly::world_interface_frame;
use crate::diag::Diagnostic;
use crate::geom::GeometryBackend;
use crate::ir::ConnectorKind;
use std::collections::BTreeMap;

/// How many closing members may be held at once in the mounting order.
pub(crate) const MAX_HELD: usize = 1;

/// How far (mm) a slide / rail coordinate may lie from its range end for the end stop to
/// count as engaged in the finished pose.
const STOP_EPS: f64 = 1e-6;

/// How far apart (mm) two parallel round slides' axis lines must be to lock the closing
/// member's spin about them (the accepted geometry tolerance).
const SPIN_LOCK_MM: f64 = 1e-3;

/// Set [`SpringStep::held_until`] on the finished mounting `order`: a closing member is held
/// until the LAST of its springs is released, and every spring step of it says so — also one
/// released earlier or at once, whose own text would let the closing member go too soon. A
/// spring in `releases` (spring site → the member whose insertion releases it) is released
/// there. A leaf that opens onto its rail stop ([`SpringStep::release_at_stop`]) is released at
/// the end of the order, where that stop is proved; when it is the closing member's only
/// spring, its own step says that and nothing is marked.
pub(crate) fn mark_holds(
    steps: &mut [SpringStep],
    releases: &BTreeMap<usize, usize>,
    order: &[usize],
) {
    let released_at = |s: &SpringStep| {
        let shares = |o: &&SpringStep| o.closer == s.closer;
        if s.release_at_stop.is_some() && steps.iter().filter(shares).count() > 1 {
            return order.len().checked_sub(1);
        }
        let member = releases.get(&s.site)?;
        order.iter().position(|m| m == member)
    };
    // Closing member → where in the order its hold ends.
    let mut ends: BTreeMap<usize, usize> = BTreeMap::new();
    for s in steps.iter() {
        if let Some(at) = released_at(s) {
            let end = ends.entry(s.closer).or_insert(at);
            *end = at.max(*end);
        }
    }
    for s in steps {
        s.held_until = ends.get(&s.closer).and_then(|&at| order.get(at)).copied();
    }
}

impl Scene<'_> {
    /// Reaction at the stationary seat before the closer has made its fastening.
    /// Asked of a stated order only: the bearing it looks for is sufficient, far from
    /// necessary (one support under most of the seat), and the search would lose orders.
    pub(super) fn reaction(
        &self,
        backend: &mut impl GeometryBackend,
        before: &[bool],
        seat: usize,
        origin: [f64; 3],
        push: [f64; 3],
    ) -> Result<(), String> {
        let anchored = |m| {
            Self::present(before, m)
                && (m == 0 || self.of_the_place(m) || self.secured(before, m, 0))
        };
        if !crate::insertion::has_stated_order(self.design, self.graph) || anchored(seat) {
            return Ok(());
        }
        let mut supported = || -> Option<()> {
            let axis = push.iter().position(|v| (v.abs() - 1.).abs() <= 1e-12)?;
            let body = self.members.get(seat)?.handle;
            let bounds = backend.measure_bbox_tight(body).ok()?;
            let mut center = origin;
            center[axis] = if push[axis] > 0. {
                bounds.max[axis]
            } else {
                bounds.min[axis]
            };
            let [u, v] = [(axis + 1) % 3, (axis + 2) % 3];
            let room = |k: usize| (center[k] - bounds.min[k]).min(bounds.max[k] - center[k]);
            let radius = room(u).min(room(v));
            if radius <= 0. {
                return None;
            }
            // A line through the load outside the bearing would leave at least half
            // the inscribed disc on the unsupported side (areas in mm²).
            let area = (bounds.max[u] - bounds.min[u]) * (bounds.max[v] - bounds.min[v]);
            let needed = area - std::f64::consts::FRAC_PI_2 * radius * radius;
            self.members.iter().enumerate().find_map(|(m, support)| {
                if m == seat || !anchored(m) {
                    return None;
                }
                let (contact, _) = crate::spring_pose::seated_bearing(
                    backend,
                    body,
                    support.handle,
                    center,
                    push,
                    push,
                )
                .ok()??;
                (contact.is_finite() && contact > needed + 1e-6).then_some(())
            })
        };
        if supported().is_some() {
            return Ok(());
        }
        let names = crate::assembly::member_display_names(self.design, self.graph);
        Err(format!("the first seat {} has no verified support against the spring force while the closing member is pressed", crate::assembly::member_in_words(&names, seat)))
    }

    /// Decide once, on the finished assembly (`full`), which general springs may be held and
    /// which end stops take their push ([`Self::released`]).
    pub(crate) fn enable_holds(&mut self, backend: &mut impl GeometryBackend, full: &[bool]) {
        // The stops depend on the closing member and the push alone: springs sharing both
        // (the coils under one yoke) share one measurement.
        let mut known = BTreeMap::new();
        let mut stops = Vec::with_capacity(self.general.len());
        for i in 0..self.general.len() {
            let s = &self.general[i];
            let key = (s.pose.members.b, s.pose.frame.z_axis().map(f64::to_bits));
            let found = match known.get(&key) {
                Some(found) => Clone::clone(found),
                None => {
                    let found = self.end_stops(backend, i);
                    known.insert(key, found.clone());
                    found
                }
            };
            stops.push(found);
        }
        self.stops = stops;
        self.holdable = (0..self.general.len())
            .map(|i| self.general[i].axial_compression() && self.released(full, i))
            .collect();
    }

    /// The `slide` / `rail` partners of general spring `i`'s closing member that take its
    /// push at their finished end stops: every slide / rail of the closing member runs along
    /// the push, sits at the end of its range that resists it and is measured engaged in the
    /// finished geometry (its guide in its bore, both ways along the axis); together they lock
    /// the closing member's spin (a keyed rail, or two round slides on distinct axis lines);
    /// and the closing member's end face along the push bears (measured) on at least one of
    /// those partners. `None` when any of that fails or it has none.
    fn end_stops(&self, backend: &mut impl GeometryBackend, i: usize) -> Option<Vec<usize>> {
        let s = self.general.get(i)?;
        if !s.axial_compression() {
            return None;
        }
        let b = s.pose.members.b;
        let push = s.pose.frame.z_axis();
        let component = push.iter().position(|v| (v.abs() - 1.0).abs() <= 1e-12)?;
        let direction = push[component];
        let same = |x: [f64; 3], y: [f64; 3]| {
            x.into_iter()
                .zip(y)
                .all(|(p, q)| (p - q).abs() <= AXIAL_EPS)
        };
        let values = crate::mechanism::joint_values(self.design, self.graph, self.solved);
        let bounds: Vec<_> = self.members.iter().map(|m| Some(m.bounds)).collect();
        let mut partners = Vec::new();
        // The axis lines of the round `slide`s (each leaves the spin about itself free) and
        // whether a keyed `rail` locks the spin.
        let mut slide_axes: Vec<[f64; 3]> = Vec::new();
        let mut keyed = false;
        for e in self.graph.edges.iter().filter(|e| e.a == b || e.b == b) {
            let other = if e.b == b { e.a } else { e.b };
            let conn = self.design.connectors.get(e.connector)?;
            let (joint, rail) = match conn.kind {
                ConnectorKind::Slide { joint } => (joint, false),
                ConnectorKind::Rail { joint } => (joint, true),
                _ => continue,
            };
            let frame = world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)?;
            // The coordinate grows as `e.b` moves along the frame's +Z relative to `e.a`.
            let coordinate = frame.z_axis().map(|x| if e.b == b { x } else { -x });
            let toward_upper = if same(push, coordinate) {
                true
            } else if same(push, coordinate.map(|x| -x)) {
                false
            } else {
                return None;
            };
            let (start, end) = self.design.mech_joints.get(joint)?.range?;
            let at = *values.get(joint)?.as_ref()?.first()?;
            let left = if toward_upper { end - at } else { at - start };
            if !(left.is_finite() && left.abs() <= STOP_EPS) {
                return None;
            }
            // The guide must really hold the closing member sideways: the FINISHED guide
            // inside its bore (a rail's tenon in its groove), with engagement left both ways
            // along the axis — a declared `slide` alone proves no lateral restraint.
            let (against, along) = crate::retention::finished_guide_engagement(
                self.design,
                self.graph,
                self.solved,
                backend,
                (&self.handles, &bounds),
                e.connector,
            )?;
            if !(against > AXIAL_EPS && along > AXIAL_EPS) {
                return None;
            }
            if rail {
                keyed = true;
            } else {
                slide_axes.push(frame.trans);
            }
            partners.push((other, frame.trans));
        }
        if partners.is_empty() {
            return None;
        }
        // Released onto its stops alone, the closing member must not turn either: a keyed
        // rail, or two round slides on distinct (parallel) axis lines.
        let apart = |p: [f64; 3], q: [f64; 3]| {
            let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
            let t = d[0] * push[0] + d[1] * push[1] + d[2] * push[2];
            let r = [d[0] - t * push[0], d[1] - t * push[1], d[2] - t * push[2]];
            r[0].hypot(r[1]).hypot(r[2]) > SPIN_LOCK_MM
        };
        let spin_locked = keyed
            || slide_axes
                .iter()
                .enumerate()
                .any(|(k, &p)| slide_axes[k + 1..].iter().any(|&q| apart(p, q)));
        if !spin_locked {
            return None;
        }
        let closer = self.members.get(b)?;
        let bounds = backend.measure_bbox_tight(closer.handle).ok()?;
        let (_, face) = super::axial_bounds(&bounds, component, direction)?;
        let bears = partners.iter().any(|&(other, origin)| {
            let Some(stop) = self.members.get(other) else {
                return false;
            };
            let mut point = origin;
            point[component] = direction * face;
            crate::spring_pose::seated_bearing(
                backend,
                closer.handle,
                stop.handle,
                point,
                push,
                push,
            )
            .is_ok_and(|area| area.is_some())
        });
        let mut partners: Vec<usize> = partners.into_iter().map(|(o, _)| o).collect();
        partners.sort_unstable();
        partners.dedup();
        bears.then_some(partners)
    }

    /// Whether general spring `i`'s closing member bears, MEASURED, on end stop `other` with
    /// its end face along the push (at a `slide` / `rail` between them): the bearing
    /// [`Self::end_stops`] asks of at least one partner, here of this one (the CARRY needs
    /// it of every guide that pushes the closing member home, [`super::carry`]).
    pub(crate) fn bears_on_stop(
        &self,
        backend: &mut impl GeometryBackend,
        i: usize,
        other: usize,
    ) -> bool {
        let Some(s) = self.general.get(i) else {
            return false;
        };
        let b = s.pose.members.b;
        let push = s.pose.frame.z_axis();
        let Some(component) = push.iter().position(|v| (v.abs() - 1.0).abs() <= 1e-12) else {
            return false;
        };
        let direction = push[component];
        let (Some(closer), Some(stop)) = (self.members.get(b), self.members.get(other)) else {
            return false;
        };
        let Ok(bounds) = backend.measure_bbox_tight(closer.handle) else {
            return false;
        };
        let Some((_, face)) = super::axial_bounds(&bounds, component, direction) else {
            return false;
        };
        for e in self
            .graph
            .edges
            .iter()
            .filter(|e| (e.a == b && e.b == other) || (e.b == b && e.a == other))
        {
            let Some(conn) = self.design.connectors.get(e.connector) else {
                continue;
            };
            if !matches!(
                conn.kind,
                ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
            ) {
                continue;
            }
            let Some(frame) =
                world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)
            else {
                continue;
            };
            let mut point = frame.trans;
            point[component] = direction * face;
            if crate::spring_pose::seated_bearing(
                backend,
                closer.handle,
                stop.handle,
                point,
                push,
                push,
            )
            .is_ok_and(|area| area.is_some())
            {
                return true;
            }
        }
        false
    }

    /// Whether general spring `i` is installed and RELEASED in `present`: its closing member
    /// has a fastened path to its first seat, or every end stop that takes its push
    /// ([`Self::end_stops`]) is present and fastened to the first seat.
    pub(crate) fn released(&self, present: &[bool], i: usize) -> bool {
        let Some(s) = self.general.get(i) else {
            return false;
        };
        if !s.installed(present) {
            return false;
        }
        let (a, b) = (s.pose.members.a, s.pose.members.b);
        if self.secured(present, a, b) {
            return true;
        }
        let without = Self::without(present, b);
        self.stops
            .get(i)
            .and_then(Option::as_ref)
            .is_some_and(|stops| {
                stops
                    .iter()
                    .all(|&p| Self::present(present, p) && self.secured(&without, a, p))
            })
    }

    /// Whether general spring `i`'s closing member is HELD in `present`: it may be held, is
    /// installed, and is not released.
    pub(crate) fn held_spring(&self, present: &[bool], i: usize) -> bool {
        self.holdable.get(i).copied().unwrap_or(false)
            && self.general[i].installed(present)
            && !self.released(present, i)
    }

    /// The closing members held in `present` (distinct, ascending).
    pub(crate) fn held(&self, present: &[bool]) -> Vec<usize> {
        let mut held: Vec<usize> = (0..self.general.len())
            .filter(|&i| self.held_spring(present, i))
            .map(|i| self.general[i].pose.members.b)
            .collect();
        held.sort_unstable();
        held.dedup();
        held
    }

    pub(super) fn check_hands(
        &self,
        present: &[bool],
        pressing: Option<usize>,
    ) -> Result<(), Diagnostic> {
        let mut hands = self.held(present);
        for s in &self.general {
            let m = s.pose.members;
            if s.installed(present)
                && s.relaxed_leaf(&Self::without(present, m.b))
                && !self.secured(present, m.a, m.b)
            {
                hands.push(m.b);
            }
        }
        for s in &self.springs {
            let m = s.pose.members;
            if Self::installed(s, present) && !self.secured(present, m.a, m.b) {
                hands.push(m.b);
            }
        }
        hands.extend(pressing);
        hands.sort_unstable();
        hands.dedup();
        if hands.len() > MAX_HELD {
            if let Some(d) = self.unresolved(&format!(
                "more than {MAX_HELD} closing member would have to be held at once"
            )) {
                return Err(d);
            }
        }
        Ok(())
    }

    /// Whether the withdrawal from `present` to `after` BEGINS a hold (in the mounting
    /// order: the withdrawn parts going in end it) — a spring released before and held
    /// after. The search tries such withdrawals last, so a hold spans few steps.
    pub(crate) fn begins_hold(&self, present: &[bool], after: &[bool]) -> bool {
        (0..self.general.len()).any(|i| {
            self.holdable.get(i).copied().unwrap_or(false)
                && self.general[i].installed(after)
                && self.released(present, i)
                && !self.released(after, i)
        })
    }

    /// The hold transition of a withdrawal from `present` to `after`: the spring sites the
    /// withdrawn parts release when they go in (in the mounting order the hold of their
    /// closing member ends there), or why the withdrawal is not allowed: a printed coil's
    /// guide that is not fastened to the first seat at that release, or more than
    /// [`MAX_HELD`] closing member held at once.
    pub(crate) fn hold_transition(
        &self,
        present: &[bool],
        after: &[bool],
    ) -> Result<Vec<usize>, Diagnostic> {
        let mut releases = Vec::new();
        for (i, s) in self.general.iter().enumerate() {
            if !(self.holdable.get(i).copied().unwrap_or(false)
                && s.installed(after)
                && self.released(present, i)
                && !self.released(after, i))
            {
                continue;
            }
            let (a, b) = (s.pose.members.a, s.pose.members.b);
            if let Some(guide) = s.coil_guide() {
                if guide != a
                    && !(Self::present(present, guide)
                        && self.secured(&Self::without(present, b), guide, a))
                {
                    return Err(s.pose.diagnostic(
                        self.design,
                        "printed coil guide must be fixed to the first seat when the held closing member is released",
                        "W0832",
                    ));
                }
            }
            releases.push(s.pose.site.0);
        }
        self.check_hands(after, None)?;
        Ok(releases)
    }

    /// The printed coils whose guide is a third part: `(spring index, first seat, closing
    /// member, guide)` for each, the guide neither seat. The search compresses such a coil
    /// only when its closing member goes in onto the first seat with the guide already
    /// fastened to that seat (`general.rs` `axial_path`, held or not) — the GUIDE-FIRST
    /// rule the search's guide conflict ([`crate::insertion`]) proves impossible when the
    /// closing member cannot go in past the guide.
    pub(crate) fn third_part_coil_guides(&self) -> Vec<(usize, usize, usize, usize)> {
        self.general
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let (a, b) = (s.pose.members.a, s.pose.members.b);
                let g = s.guide_first()?;
                (g != b).then_some((i, a, b, g))
            })
            .collect()
    }

    /// The site of a printed coil installed in `present` whose guide is the third part `m`
    /// (neither of its seats), if any: `m` must not leave before the coil's closing member
    /// (`insertion.rs` `withdraw`).
    pub(crate) fn installed_coil_guided_by(&self, present: &[bool], m: usize) -> Option<usize> {
        self.general
            .iter()
            .find(|s| s.guide_first() == Some(m) && s.pose.members.b != m && s.installed(present))
            .map(|s| s.pose.site.0)
    }

    /// Whether the springs ask for member `m` as more than an obstacle, so that one may be installed with
    /// `m` there and not without it: it bears on `m`, or is guided or hooked on with it, or `m` is joined to
    /// a closing member that is let go onto a stop ([`Self::released`], [`Self::rail_release`]). (Where that
    /// opens to is on the way it goes in: what stands there is in its way before and after.)
    pub(crate) fn asks_for(&self, m: usize) -> bool {
        let coils = self.springs.iter();
        let coils = coils.map(|s| (s.pose.members.b, s.pose.guide.map(|g| g.member)));
        let general = self.general.iter();
        let general = general.map(|s| (s.pose.members.b, s.coil_guide()));
        let slides = |b: usize| {
            self.mates(b).any(|(_, kind)| {
                matches!(
                    kind,
                    ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
                )
            })
        };
        self.installs(m)
            || coils.chain(general).any(|(b, guide)| {
                guide == Some(m) || slides(b) && self.mates(b).any(|(o, _)| o == m)
            })
    }

    /// Whether a spring is put in or let go when member `m` goes in: it bears on it or is hooked on with it.
    pub(crate) fn installs(&self, m: usize) -> bool {
        self.is_spring_seat(m) || self.general.iter().any(|s| s.hooks_on_with(m))
    }

    /// Whether `m` comes out only after the closing member of a spring that is in, in the state `present`: it
    /// is its first seat, onto which that closes, or guides its coil ([`Self::installed_coil_guided_by`]).
    pub(crate) fn comes_after(&self, present: &[bool], m: usize) -> bool {
        self.installed_coil_guided_by(present, m).is_some()
            || self
                .general
                .iter()
                .any(|s| s.closes_axially() && s.pose.members.a == m && s.installed(present))
    }

    /// Whether a printed leaf stands relaxed on its host in the state `present`: its closing member is not in.
    pub(crate) fn a_leaf_stands_relaxed(&self, present: &[bool]) -> bool {
        self.general.iter().any(|s| s.relaxed_leaf(present))
    }

    /// What member `m` is joined to, and how.
    fn mates(&self, m: usize) -> impl Iterator<Item = (usize, ConnectorKind)> + '_ {
        self.graph.edges.iter().filter_map(move |e| {
            let other = match (e.a == m, e.b == m) {
                (true, _) => e.b,
                (_, true) => e.a,
                _ => return None,
            };
            Some((other, self.design.connectors.get(e.connector)?.kind))
        })
    }

    /// The first seats of the springs that closing member `b` closes along a straight axial
    /// path (`general.rs` `axial_path`: coils, disc / wave stacks, rings), ascending. None of
    /// them can leave while `b` is present: `axial_path` refuses every member but the
    /// closing one ("the floor … must precede the closing member"), a spring seat joins no
    /// group, and a seat moved as an attached reference may not change a spring's state.
    pub(crate) fn axial_first_seats(&self, b: usize) -> Vec<usize> {
        let mut seats: Vec<usize> = self
            .general
            .iter()
            .filter(|s| s.pose.members.b == b && s.closes_axially())
            .map(|s| s.pose.members.a)
            .collect();
        seats.sort_unstable();
        seats.dedup();
        seats
    }

    /// General spring `i`'s diagnostic with `why` and `code`.
    pub(crate) fn general_diagnostic(&self, i: usize, why: String, code: &str) -> Diagnostic {
        self.general[i].pose.diagnostic(self.design, why, code)
    }

    /// General spring `i`'s site number (`spring #n` in the reports).
    pub(crate) fn general_site(&self, i: usize) -> usize {
        self.general[i].pose.site.0
    }

    /// The index of the general spring at `site`.
    pub(super) fn general_index(&self, site: crate::spring::SpringSiteId) -> Option<usize> {
        self.general.iter().position(|s| s.pose.site == site)
    }
}
