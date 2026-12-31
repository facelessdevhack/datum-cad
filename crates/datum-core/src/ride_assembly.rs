//! # `ride_assembly` — how a ride's closed chain is PUT TOGETHER (W6b)
//!
//! A closed chain of retained snap joints is not assembled in its final pose (there every
//! link sits in two snaps: no part could be added one joint at a time). Physically it is
//! snapped together OPEN, one joint at a time, laid into the track, and closed with ONE
//! snap while the tensioner is at the slack end of its travel. This module proves that
//! sequence (it is the assembly of every ride's chain; the insertion-order search orders
//! the rest of the assembly — the structure — and puts the chain in LAST):
//!
//!  1. **Open chain** — link 0 alone, then each link `k = 1 … n-1` added by the single snap
//!     of joint `k` onto the free end, in the STRAIGHT layout (every joint at its neutral
//!     pose — inside every operating range): the new link (with the parts it carries)
//!     approaches along the joint's axis (a mover from its `+Z` side, a receiver from its
//!     `−Z` side) and passes the receiver's CERTIFIED interference region only (the snap,
//!     OV3), clear of every link already on the chain — the insertion search's sampled,
//!     box-gated sweep. Its force is the joint's own (`≤ max_insert`, the joint proof). Some of
//!     what a link carries may go on later, when the chain is together (the insertion search
//!     says what): where a snap is not clear with all of it, it is checked again without that.
//!  2. **Into the track** — by the ride's assembly argument ([`crate::ir::RideAssembly`]):
//!     - *laid in* (the default): every link, at its final (build-phase) pose, is lowered
//!       along its own `up` into the track: its sweep from above must clear the STRUCTURE
//!       (the track, the idler, the wheels, every other non-chain part; the chain moves as
//!       one body) — `E0764`;
//!     - *dropped in* (`drop_in(direction)`): the same along ONE declared direction (a track
//!       open on that side) — `E0764`;
//!     - *threaded* (`thread_from(entry [, direction])`, an ENCLOSED channel): each link is
//!       put in at the entry station (`E0764`) and the open chain is pulled along the path,
//!       head first, until the head is back at the entry — every link certified clear of
//!       the structure along the way (`E0765`) and every joint within its range (`E0766`),
//!       with the tensioner held at its slack end ([`crate::ride_motion::check_threading`]).
//!  3. **Closing snap** — at the tensioner's slack end the loop is shorter than the chain by
//!     the SLACK; closing the last joint (joint 0) lifts its mover out by the joint's
//!     insertion stroke (lip top + ball radius): the slack must give at least that (`E0762`,
//!     kernel-free at `datum check`, [`crate::ride::closing_check`]) AND there must be ROOM
//!     for it: at the closing station (the threading entry, else the build phase), the
//!     chain in its closed pose there and the idler at the slack end, the mover (with the
//!     parts it carries) is swept back along the receiver's snap axis by the stroke against
//!     the structure and the chain (the receiver carved by the snap's certified region, the
//!     mover's other joint partner left out — that joint tilts as the end is lifted): a
//!     collision is `E0767`.
//!
//! **Reuse (B9).** In the straight open layout a snap (or a collar's lock) sees the links in
//! its reach as a product of the joints between them, so steps whose WINDOW — the links from
//! the farthest one in reach up to the new one — has the same structural link kinds, with the
//! same parts in reach in the same roles, are one configuration and share one verdict (the
//! kinds are exact, construction-based; the bodies agree up to the rounding of the composed
//! placements). `DATUM_ASSEMBLY_PROFILE=1` prints every phase's time (and the reuse) on
//! stderr.
//!
//! **Locked joints (W5c).** A `snap_locked` joint's collar is PARKED on its socket (its
//! pre-assembly) when its link joins the open chain, and LOCKED right after its own
//! joint's snap, before the next link: the open chain is handled locked while it is built
//! and laid in (unlocked, a Ø14 PLA snap holds only ~0.2 N). Each lock is a step of its
//! own — the collar's slide from parked up to locked, through its certified detent, clear
//! of the open chain. The closing joint's collar stays parked through the lay-in (it is
//! swept parked, and is the closing station's PARKED collar in the `E0767` sweep) and
//! locks LAST — the final step of the sequence, after the closing snap — against the whole
//! assembly.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle, Placements};
use crate::insertion::Shares;
use crate::ir::{Design, RideAssembly};
use crate::ride::RideSetup;
use crate::ride_motion::{Carrier, ThreadCheck};

/// `DATUM_ASSEMBLY_PROFILE=1`: the chain assembly's phase timings on stderr (never the
/// report).
pub fn profiling() -> bool {
    std::env::var("DATUM_ASSEMBLY_PROFILE").is_ok_and(|v| v == "1")
}

/// Print one profile line (`label`, seconds since `t0`, and the process CPU seconds since
/// then when `t0` is a [`crate::profile::Stamp`] that read them) when profiling.
pub fn note(label: &str, t0: impl Into<crate::profile::Stamp>) {
    if profiling() {
        eprintln!("[assembly-profile] {label}: {}", t0.into().report());
    }
}

/// One step of a chain's assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainStep {
    /// The link (chain position).
    pub link: usize,
    /// Its member.
    pub member: usize,
    /// Pass / Fail (blocked) / Indeterminate.
    pub status: Status,
    /// What was shown.
    pub detail: String,
}

/// How a chain goes into its track, as it was proven ([`ChainAssembly::way`]).
#[derive(Clone, Debug, PartialEq)]
pub struct ChainWay {
    /// The ride (index into [`Design::rides`]).
    pub ride: usize,
    /// The links that get what they carry before they are snapped on; the others get theirs in
    /// the straight line beside the machine, when the chain is together.
    pub loaded: Vec<usize>,
    pub into: ChainInto,
}

/// See [`ChainWay`].
#[derive(Clone, Debug, PartialEq)]
pub enum ChainInto {
    /// The whole open chain at once, every link from its place in the closed chain's pose.
    Lowered(Vec<LinkWay>),
    /// Pulled along the track's path from an opening in it.
    Threaded {
        /// The station the links are put in at (arc length, mm).
        entry: f64,
        /// The unit world direction a link comes OUT at the entry along, when one was declared
        /// (else its own up there).
        out: Option<[f64; 3]>,
        /// The tensioner's travel meanwhile (mm).
        travel: f64,
        /// Joint 0's station when the pulling starts and when it ends (mm).
        window: (f64, f64),
    },
}

/// One link of a lowered chain.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkWay {
    /// The link's member and the parts it carries.
    pub members: Vec<usize>,
    /// The unit world direction it was swept OUT along (it goes in along the opposite), and how
    /// far (mm).
    pub out: [f64; 3],
    pub travel: f64,
}

/// A ride's chain assembly (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct ChainAssembly {
    /// The ride.
    pub ride: usize,
    /// The open-chain snaps (links 1 … n-1).
    pub snaps: Vec<ChainStep>,
    /// How the chain went into the track (the ride's assembly argument).
    pub mode: RideAssembly,
    /// The lay-in / drop-in of every link, or (threaded) each checked link's entry.
    pub lay_in: Vec<ChainStep>,
    /// The threading along the path (`thread_from`).
    pub thread: Option<ThreadCheck>,
    /// The closing snap's path (joint 0's mover over its stroke at the closing station).
    pub closing: Option<ChainStep>,
    /// W5c: the LOCK collars slid into their locks — each locked joint's right after its
    /// own open-chain snap, the closing joint's LAST (after the closing snap, at the
    /// closing station).
    pub locks: Vec<ChainStep>,
    /// Why the chain could not be checked at all, if so.
    pub unavailable: Option<String>,
    /// How the chain goes into the track (see [`Self::status`] for whether it can).
    pub way: Option<ChainWay>,
}

impl ChainAssembly {
    /// The worst status over the steps (an unavailable check is Indeterminate).
    /// For a threaded chain, a pass also requires the circulation certificate
    /// for the same assembly described on [`crate::ride_motion::check_threading`].
    pub fn status(&self) -> Status {
        if self.unavailable.is_some() {
            return Status::Indeterminate;
        }
        let thread = self
            .thread
            .as_ref()
            .map(|t| t.status())
            .unwrap_or(Status::Pass);
        self.snaps
            .iter()
            .chain(&self.lay_in)
            .chain(&self.closing)
            .chain(&self.locks)
            .map(|s| s.status)
            .fold(thread, crate::joint::worst)
    }

    /// Whether every snap of the open chain is shown, and every collar locked with one. (The one of
    /// link 0 is the closing joint's.)
    pub(crate) fn snaps_together(&self) -> bool {
        let locks = self.locks.iter().filter(|s| s.link != 0);
        let mut steps = self.snaps.iter().chain(locks);
        steps.all(|s| s.status == Status::Pass)
    }

    /// The open chain checked once more, without what is `absent` yet: links, each with those of its
    /// bodies (members and hardware, which is not in `fitted` either).
    pub(crate) fn snap_without(
        &mut self,
        design: &Design,
        graph: &AssemblyGraph,
        solved: &SolveResult,
        fitted: &Fitted,
        absent: &[(usize, Vec<usize>)],
        backend: &mut impl GeometryBackend,
    ) {
        let setups = crate::ride::setups(design, graph);
        let Some(Ok(s)) = setups.get(self.ride) else {
            return;
        };
        let carriers = crate::ride_motion::ride_groups(design, graph, s).carriers;
        let carriers = &carriers[..];
        match open_chain(design, graph, solved, fitted, backend, s, carriers, absent) {
            Ok((snaps, locks)) => {
                let closing = self.locks.drain(..).filter(|l| l.link == 0);
                self.locks = locks.into_iter().chain(closing).collect();
                self.snaps = snaps;
            }
            Err(why) => self.unavailable = Some(why),
        }
    }

    /// One line for the insertion-order detail / the assembly report.
    pub fn summary(&self, names: &[String]) -> String {
        if let Some(why) = &self.unavailable {
            return format!("ride #{}'s chain assembly not checked: {why}", self.ride);
        }
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        let mut bad: Vec<String> = self
            .snaps
            .iter()
            .chain(&self.lay_in)
            .chain(&self.closing)
            .chain(&self.locks)
            .filter(|s| s.status != Status::Pass)
            .map(|s| format!("{} {}", name(s.member), s.detail))
            .collect();
        if let Some(t) = &self.thread {
            bad.extend(thread_problems(t, names));
        }
        if bad.is_empty() {
            let into = match (&self.mode, &self.thread) {
                (RideAssembly::Thread { .. }, Some(t)) => thread_summary(t, names),
                (RideAssembly::DropIn { .. }, _) => format!(
                    "dropped into the track along the declared direction ({} links clear)",
                    self.lay_in.len()
                ),
                _ => format!(
                    "laid into the track along each link's up ({} links clear)",
                    self.lay_in.len()
                ),
            };
            let closing = match &self.closing {
                Some(c) => format!(" ({})", c.detail),
                None => String::new(),
            };
            // W5c: the collar locks (each right after its snap, the closing one last).
            let locks = self.locks.len();
            let snaps = self.snaps.len();
            if locks == 0 {
                format!(
                    "ride #{}'s chain: snapped together open one joint at a time ({} snaps, each \
                     clear), {into}, closed by one snap at the tensioner's slack end{closing}",
                    self.ride, snaps,
                )
            } else {
                format!(
                    "ride #{}'s chain: snapped together open one joint at a time ({} snaps, each \
                     clear, each joint's lock collar slid into its lock right after its snap), \
                     {into}, closed by one snap at the tensioner's slack end{closing} and its \
                     collar locked last ({} collar locks, each clear)",
                    self.ride, snaps, locks,
                )
            }
        } else {
            format!(
                "ride #{}'s chain cannot be assembled: {}",
                self.ride,
                bad.join("; ")
            )
        }
    }

    /// `E0763` (a snap blocked) / `E0764` (a lay-in / drop-in / threading entry blocked) /
    /// `E0765` (a threaded link collides along the path) / `E0766` (a joint out of range
    /// while threaded) / `W0750` (not measured).
    pub fn diagnostics(&self, design: &Design, names: &[String]) -> Vec<Diagnostic> {
        let span = design
            .rides
            .get(self.ride)
            .map(|r| r.span)
            .unwrap_or(crate::span::Span::new(0, 0));
        let mode_span = match &self.mode {
            RideAssembly::LayIn => span,
            RideAssembly::DropIn { span, .. } | RideAssembly::Thread { span, .. } => *span,
        };
        let into = match self.mode {
            RideAssembly::Thread { .. } => "put into the track at the entry",
            RideAssembly::DropIn { .. } => "dropped into the track",
            RideAssembly::LayIn => "laid into the track",
        };
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        let mut out = Vec::new();
        let closing: Vec<ChainStep> = self.closing.iter().cloned().collect();
        for (steps, code, what, at) in [
            (&self.snaps, "E0763", "snapped onto the open chain", span),
            (&self.lay_in, "E0764", into, mode_span),
            (&closing, "E0767", "snapped shut (the closing joint)", span),
            (
                &self.locks,
                "E0742",
                "locked (its joint's collar slid into its lock)",
                span,
            ),
        ] {
            let span = at;
            for s in steps {
                match s.status {
                    Status::Fail => out.push(
                        Diagnostic::error(
                            format!(
                                "link {} ({}) cannot be {what}: {}",
                                s.link,
                                name(s.member),
                                s.detail
                            ),
                            span,
                        )
                        .with_code(code),
                    ),
                    Status::Indeterminate => out.push(
                        Diagnostic::warning(
                            format!(
                                "link {} ({}) could not be shown to be {what}: {}",
                                s.link,
                                name(s.member),
                                s.detail
                            ),
                            span,
                        )
                        .with_code("W0750"),
                    ),
                    Status::Pass => {}
                }
            }
        }
        if let Some(t) = &self.thread {
            out.extend(thread_diagnostics(t, names, mode_span));
        }
        out
    }
}

/// A member's display name.
fn member_name(names: &[String], m: usize) -> String {
    names
        .get(m)
        .cloned()
        .unwrap_or_else(|| format!("part #{m}"))
}

/// The worst sampled extreme of a DOF report: the side nearer to (or beyond) its limit —
/// `(value, joint, phase)`.
fn worst_extreme(d: &crate::route::DofReport) -> (f64, usize, f64) {
    let (lo, hi) = d.limits;
    let up = hi - d.max.value;
    let down = if lo == f64::NEG_INFINITY {
        f64::INFINITY
    } else {
        d.min.value - lo
    };
    if up <= down {
        (d.max.value, d.max.index, d.max.phase)
    } else {
        (d.min.value, d.min.index, d.min.phase)
    }
}

/// The threading's one-line account (all clear).
fn thread_summary(t: &ThreadCheck, names: &[String]) -> String {
    let closest = t
        .pairs
        .iter()
        .filter(|(_, p)| p.min_sampled.is_finite())
        .min_by(|a, b| a.1.min_sampled.total_cmp(&b.1.min_sampled))
        .map(|(_, p)| {
            format!(
                "; closest {} mm: {} to {}",
                crate::joint::num(p.min_sampled),
                member_name(names, p.a),
                member_name(names, p.b)
            )
        })
        .unwrap_or_default();
    format!(
        "threaded in at the entry (s = {} mm; {} {} clear there) and pulled along the path \
         head first until the head is back at the entry, the tensioner held at its slack end \
         (t = {} mm). The chain was certified clear of the structure where it differs from the \
         circulation and at poses whose correspondence could not be certified. The check covers \
         the idler and wheels along the whole path ({} pairs{closest}). Every joint stayed in \
         range. The remaining poses use the required circulation clearance",
        crate::joint::num(t.entry),
        t.links.len(),
        {
            let mut x = "links (the head-most of each kind".to_string();
            if t.step > 1 {
                x.push_str(&format!(" per {}-tooth phase of the wheels", t.step));
            }
            for &(m, r) in &t.cores {
                x.push_str(&format!(
                    "; {} outside a {} mm core",
                    member_name(names, m),
                    crate::joint::num(r)
                ));
            }
            if !t.envelopes.is_empty() {
                let who: Vec<String> = t.envelopes.iter().map(|&m| member_name(names, m)).collect();
                if t.every_link {
                    x.push_str(&format!(
                        "; every link against {} at its real turn",
                        who.join(", ")
                    ));
                } else {
                    x.push_str(&format!(
                        "; {} by {} turning envelope, every link's entry at its real turn",
                        who.join(", "),
                        if who.len() == 1 { "its" } else { "their" }
                    ));
                }
            }
            x.push(')');
            x
        },
        crate::joint::num(t.travel),
        t.pairs.len()
    )
}

/// The threading's problems (empty when it passes), for the summary.
fn thread_problems(t: &ThreadCheck, names: &[String]) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(why) = &t.unavailable {
        out.push(format!("its threading was not checked: {why}"));
        return out;
    }
    if t.path_skipped {
        out.push(
            "its pull along the path is checked once the entry is clear (an entry is blocked)"
                .into(),
        );
    }
    for (r, p) in &t.pairs {
        match p.status {
            Status::Fail => out.push(format!(
                "link {r}'s {} collides with {} while threaded along the path (joint 0 at phase \
                 {} mm)",
                member_name(names, p.a),
                member_name(names, p.b),
                crate::joint::num(p.phase)
            )),
            Status::Indeterminate => out.push(format!(
                "link {r}'s {} could not be certified clear of {} while threaded",
                member_name(names, p.a),
                member_name(names, p.b)
            )),
            Status::Pass => {}
        }
    }
    match &t.ranges {
        Some(Ok(rep)) => match rep.verdict() {
            crate::route::Verdict::Fail => {
                out.push("a joint leaves its range while threaded".into())
            }
            crate::route::Verdict::Indeterminate => {
                out.push("the joint ranges while threaded could not be certified".into())
            }
            crate::route::Verdict::Pass => {}
        },
        Some(Err(e)) => out.push(format!("the threading motion could not be checked: {e}")),
        None => {}
    }
    out
}

/// `E0765` / `E0766` / `W0750` of a threading.
fn thread_diagnostics(
    t: &ThreadCheck,
    names: &[String],
    span: crate::span::Span,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    if let Some(why) = &t.unavailable {
        out.push(
            Diagnostic::warning(
                format!("the chain's threading could not be checked: {why}"),
                span,
            )
            .with_code("W0750"),
        );
        return out;
    }
    for (r, p) in &t.pairs {
        match p.status {
            Status::Fail => out.push(
                Diagnostic::error(
                    format!(
                        "threaded along the path from the entry (s = {} mm, tensioner at {} mm), \
                         link {r}'s {} runs into {} (joint 0 at phase {} mm): the channel does \
                         not let the open chain through there — widen it, or thread from \
                         another entry",
                        crate::joint::num(t.entry),
                        crate::joint::num(t.travel),
                        member_name(names, p.a),
                        member_name(names, p.b),
                        crate::joint::num(p.phase)
                    ),
                    span,
                )
                .with_code("E0765"),
            ),
            Status::Indeterminate => out.push(
                Diagnostic::warning(
                    format!(
                        "threaded along the path, link {r}'s {} could not be certified clear of \
                         {} (closest sampled {} mm at phase {} mm)",
                        member_name(names, p.a),
                        member_name(names, p.b),
                        crate::joint::num(p.min_sampled),
                        crate::joint::num(p.phase)
                    ),
                    span,
                )
                .with_code("W0750"),
            ),
            Status::Pass => {}
        }
    }
    match &t.ranges {
        Some(Ok(rep)) => {
            for rr in &rep.ranges {
                for (meas, d) in &rr.measures {
                    let (v, joint, phase) = worst_extreme(d);
                    let deg = crate::joint::deg;
                    let range = crate::ride::limit_text(d.limits);
                    match d.verdict {
                        crate::route::Verdict::Fail => out.push(
                            Diagnostic::error(
                                format!(
                                    "threaded along the path (tensioner at {} mm), joint \
                                     {joint} reaches {} {}° at phase {} mm, outside its \
                                     operating range ({} {range}): the open chain bends more \
                                     than the joint allows there",
                                    crate::joint::num(t.travel),
                                    meas.name(),
                                    deg(v),
                                    crate::joint::num(phase),
                                    meas.name()
                                ),
                                span,
                            )
                            .with_code("E0766"),
                        ),
                        crate::route::Verdict::Indeterminate => out.push(
                            Diagnostic::warning(
                                format!(
                                    "threaded along the path, the {} of joint {joint} could \
                                     not be certified within its range ({range}): sampled \
                                     worst {}°",
                                    meas.name(),
                                    deg(v)
                                ),
                                span,
                            )
                            .with_code("W0750"),
                        ),
                        crate::route::Verdict::Pass => {}
                    }
                }
            }
            if rep.verdict() == crate::route::Verdict::Indeterminate
                && !out.iter().any(|d| d.code.as_deref() == Some("W0750"))
            {
                out.push(
                    Diagnostic::warning(
                        "the threading motion could not be certified (refinement capped)"
                            .to_string(),
                        span,
                    )
                    .with_code("W0750"),
                );
            }
        }
        Some(Err(e)) => out.push(
            Diagnostic::warning(
                format!("the threading motion could not be checked: {e}"),
                span,
            )
            .with_code("W0750"),
        ),
        None => {}
    }
    out
}

/// Every chain member (each ride's links in chain order, each followed by the parts it
/// carries) — the members the insertion-order search leaves to [`check`].
pub fn chain_members(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    chain_links(design, graph).concat()
}

/// [`chain_members`], link by link: the link, then the parts it carries.
pub(crate) fn chain_links(design: &Design, graph: &AssemblyGraph) -> Vec<Vec<usize>> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<Vec<usize>> = Vec::new();
    for s in crate::ride::setups(design, graph).into_iter().flatten() {
        let carriers = crate::ride_motion::carriers(design, graph, &s);
        for (k, &l) in s.links.iter().enumerate() {
            let known = |m: usize| m == 0 || out.iter().flatten().any(|&x| x == m);
            if known(l) {
                continue;
            }
            let carried = (0..carriers.len())
                .filter(|&m| carriers[m] == Carrier::Link(k) && m != l && !known(m));
            let link = std::iter::once(l).chain(carried).collect();
            out.push(link);
        }
    }
    out
}

/// The STRAIGHT open layout (member placements): link 0 at `p0`, every next link at its joint's
/// neutral pose: `L_k = L_(k-1) ∘ F_prev ∘ F_next⁻¹`.
pub(crate) fn straight(s: &RideSetup, p0: Transform) -> Vec<Transform> {
    let mut layout = vec![p0];
    for rj in s.joints.iter().take(s.links.len()).skip(1) {
        let before = layout[layout.len() - 1];
        let next = rj.next_member_frame.inverse();
        layout.push(before.compose(&rj.prev_member_frame).compose(&next));
    }
    layout
}

/// An open chain in its straight line ([`in_line`]): the motion of every link, with what is on it,
/// from its place in the assembly, and the collar that is still parked there (the closing joint's),
/// with how far off its lock (world, in the assembly).
pub(crate) type InLine = (Vec<Transform>, Option<(usize, [f64; 3])>);

/// The open chain of `s`, snapped together beside the machine.
pub(crate) fn in_line(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    s: &RideSetup,
) -> Option<InLine> {
    let placed = s.links.iter().map(|&l| solved.placement(l));
    let placed: Vec<Transform> = placed.collect::<Option<_>>()?;
    let line = straight(s, *placed.first()?).into_iter().zip(&placed);
    let motions = line.map(|(l, p)| l.compose(&p.inverse())).collect();
    let collars = collars(design, graph, solved, s);
    let parked = collars.iter().find(|c| c.joint == 0);
    Some((motions, parked.map(|c| (c.member, c.park))))
}

/// The members where they are placed, and the hardware on them. (Each piece is a body of its own: it
/// may share less with what it passes than the part that carries it.)
#[derive(Clone, Debug)]
pub struct Fitted {
    pub(crate) members: Placements,
    /// Each piece of hardware, with the member it goes along with.
    pub(crate) hardware: Vec<(usize, Handle)>,
}

impl Fitted {
    /// The bodies of member `m`, itself first, each with whether it is hardware. `None`: it has none.
    pub(crate) fn of(&self, graph: &AssemblyGraph, m: usize) -> Option<Vec<(Handle, bool)>> {
        let own = crate::geom::placement_of(&self.members, graph.parts.get(m)?.shape)?;
        let on_it = self.hardware.iter().filter(|(member, _)| *member == m);
        let on_it = on_it.map(|&(_, piece)| (piece, true));
        Some(std::iter::once((own, false)).chain(on_it).collect())
    }

    /// The members, each one body with the hardware on it.
    pub(crate) fn as_one(
        &self,
        graph: &AssemblyGraph,
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<Placements> {
        let mut placements = self.members.clone();
        for &(m, piece) in &self.hardware {
            let shape = graph.parts[m].shape;
            for (_, body) in placements.iter_mut().filter(|(s, _)| *s == shape) {
                *body = backend.compound(&[*body, piece])?;
            }
        }
        Ok(placements)
    }
}

/// A body in one of the steps: its handle there, its box, and whether it is hardware.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Body {
    pub(crate) handle: Handle,
    pub(crate) bounds: Option<BBox>,
    pub(crate) hardware: bool,
}

impl Body {
    pub(crate) fn of(
        backend: &mut impl GeometryBackend,
        (handle, hardware): (Handle, bool),
    ) -> Body {
        let bounds = backend.measure_bbox(handle).ok();
        Body {
            handle,
            bounds: bounds.and_then(|b| crate::assembly_collision::trusted_box(&b)),
            hardware,
        }
    }

    pub(crate) fn moved(
        backend: &mut impl GeometryBackend,
        (handle, hardware): (Handle, bool),
        t: &Transform,
    ) -> Option<Body> {
        let there = crate::joint::apply_transform(backend, handle, t).ok()?;
        Some(Body::of(backend, (there, hardware)))
    }

    /// What it and `other` may share on a way.
    fn shares(&self, other: &Body) -> Shares {
        match self.hardware || other.hardware {
            true => Shares::HARDWARE,
            false => Shares::Contact,
        }
    }
}

/// [`Body::moved`] of all of `bodies`. `None`: one of them could not be placed.
fn all_moved(
    backend: &mut impl GeometryBackend,
    bodies: Vec<(Handle, bool)>,
    t: &Transform,
) -> Option<Vec<Body>> {
    let bodies = bodies.into_iter();
    bodies.map(|b| Body::moved(backend, b, t)).collect()
}

/// The retraction of a sweep of `moving` along `d`: the extent of every box along it.
fn retraction(moving: &Option<BBox>, others: &[Option<BBox>], d: [f64; 3]) -> f64 {
    let proj = |b: &BBox| {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &x in &[b.min[0], b.max[0]] {
            for &y in &[b.min[1], b.max[1]] {
                for &z in &[b.min[2], b.max[2]] {
                    let p = x * d[0] + y * d[1] + z * d[2];
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        }
        (lo, hi)
    };
    let Some(m) = moving else {
        return 200.0;
    };
    let (lo, _) = proj(m);
    let far = others
        .iter()
        .flatten()
        .chain(std::iter::once(m))
        .map(|b| proj(b).1)
        .fold(f64::NEG_INFINITY, f64::max);
    (far - lo).max(0.0) + crate::insertion::RETRACTION_MARGIN_MM
}

/// Sweep each `moving` body along `d` against each static; the worst status.
pub(crate) fn sweep(
    backend: &mut impl GeometryBackend,
    moving: &[Body],
    statics: &[Body],
    d: [f64; 3],
) -> Status {
    sweep_hit(backend, moving, statics, d).0
}

/// The verdict and the index of the first static body hit on the measured sweep.
fn sweep_hit(
    backend: &mut impl GeometryBackend,
    moving: &[Body],
    statics: &[Body],
    d: [f64; 3],
) -> (Status, Option<usize>) {
    let all: Vec<Option<BBox>> = moving.iter().chain(statics).map(|x| x.bounds).collect();
    let mut st = Status::Pass;
    for m in moving {
        let mb = &m.bounds;
        let r = retraction(mb, &all, d);
        let samples = crate::insertion::sample_count(r);
        for (si, stat) in statics.iter().enumerate() {
            let sb = &stat.bounds;
            let t0 = std::time::Instant::now();
            let s = crate::insertion::sweep_pair(
                backend,
                m.handle,
                mb.as_ref(),
                d,
                r,
                samples,
                stat.handle,
                sb.as_ref(),
                m.shares(stat),
            );
            if profiling() && t0.elapsed().as_secs_f64() > 2.0 {
                eprintln!(
                    "[assembly-profile]       sweep vs static #{si} ({s:?}): {:.1} s over {r:.0} mm, {samples} samples; boxes {mb:?} / {sb:?}",
                    t0.elapsed().as_secs_f64()
                );
            }
            st = crate::joint::worst(st, s);
            if st == Status::Fail {
                return (st, Some(si));
            }
        }
    }
    (st, None)
}

/// Prove every ride's chain assembly (see the module docs), lowering nothing: `placements`
/// are the members' placed handles at the build pose ([`crate::geom::lower_with_placements`]).
pub fn check(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> Vec<ChainAssembly> {
    let bare = Fitted {
        members: placements.clone(),
        hardware: Vec::new(),
    };
    check_fitted(design, graph, solved, bare, backend)
}

/// [`check`] with hardware on the members.
pub(crate) fn check_fitted(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    mut fitted: Fitted,
    backend: &mut impl GeometryBackend,
) -> Vec<ChainAssembly> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    // (The place the machine stands in is in no step's way: it is put together outside.)
    (fitted.members).retain(|(shape, _)| !design.is_place(*shape));
    let on_a_place = |m: usize| design.is_place(graph.parts[m].shape);
    fitted.hardware.retain(|&(m, _)| !on_a_place(m));
    let fitted = &fitted;
    let mut out = Vec::new();
    for s in crate::ride::setups(design, graph).into_iter().flatten() {
        let groups = crate::ride_motion::ride_groups(design, graph, &s);
        let carriers = &groups.carriers;
        out.push(check_ride(
            design,
            graph,
            solved,
            fitted,
            backend,
            (&s, carriers),
            &groups.wheel_idler,
        ));
    }
    out
}

/// The members that a ride's chain is put together of and into: its track, its links, and the collars that lock those to
/// each other.
pub(crate) fn own_members(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    s: &RideSetup,
) -> Vec<usize> {
    let collars = collars(design, graph, solved, s);
    let collars = collars.iter().map(|c| c.member);
    let own = std::iter::once(s.track_member).chain(s.links.iter().copied());
    own.chain(collars).collect()
}

/// [`check`] of one ride with nothing there but its [`own_members`]: not what a link carries, nor what stands on the
/// track or beside it.
pub(crate) fn check_alone(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    s: &RideSetup,
    backend: &mut impl GeometryBackend,
) -> ChainAssembly {
    let own = own_members(design, graph, solved, s);
    let is_own = |shape: &crate::ir::ShapeId| own.iter().any(|&m| graph.parts[m].shape == *shape);
    let mut alone = Fitted {
        members: placements.clone(),
        hardware: Vec::new(),
    };
    alone.members.retain(|(shape, _)| is_own(shape));
    let groups = crate::ride_motion::ride_groups(design, graph, s);
    let mut carriers = groups.carriers;
    for (m, carrier) in carriers.iter_mut().enumerate() {
        if !own.contains(&m) {
            // (So it is of no link's group, and has no body.)
            *carrier = Carrier::Static;
        }
    }
    check_ride(
        design,
        graph,
        solved,
        &alone,
        backend,
        (s, &carriers),
        &groups.wheel_idler,
    )
}

/// [`check_fitted`] of one ride.
fn check_ride(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    (s, carriers): (&RideSetup, &[Carrier]),
    wheel_idler: &[bool],
) -> ChainAssembly {
    let r = s.ride;
    let t0 = std::time::Instant::now();
    let mut ca = check_one(design, graph, solved, fitted, backend, r, s, carriers);
    note(&format!("ride #{r}: open chain + into the track"), t0);
    let t0 = std::time::Instant::now();
    if ca.unavailable.is_none() {
        let station = match &ca.mode {
            RideAssembly::Thread { entry, .. } => *entry,
            _ => design.rides[r].phase,
        };
        // W5c: the closing joint's collar — parked through the closing snap, locked
        // right after it (the sequence's last step).
        let collars = collars(design, graph, solved, s);
        let closing_collar = collars.iter().find(|c| c.joint == 0);
        let (closing, lock) = closing_step(
            design,
            graph,
            solved,
            fitted,
            backend,
            s,
            carriers,
            wheel_idler,
            station,
            closing_collar,
        );
        ca.closing = closing;
        ca.locks.extend(lock);
    }
    note(&format!("ride #{r}: closing snap + its lock"), t0);
    ca
}

/// The CLOSING SNAP's path (see the module docs, step 3): joint 0's mover, with the chain
/// closed at `station` and the idler at the slack end, swept back along the receiver's snap
/// axis by the joint's insertion stroke. `None` when there is no closing snap to check (no
/// joint spec / no closing check).
#[allow(clippy::too_many_arguments)]
fn closing_step(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    s: &RideSetup,
    carriers: &[Carrier],
    wheel_idler: &[bool],
    station: f64,
    collar: Option<&Collar>,
) -> (Option<ChainStep>, Option<ChainStep>) {
    let snap = closing_snap(
        design,
        graph,
        solved,
        fitted,
        backend,
        s,
        carriers,
        wheel_idler,
        station,
        collar,
    );
    let lock = collar.and_then(|c| {
        closing_lock(
            design,
            graph,
            solved,
            fitted,
            backend,
            s,
            carriers,
            wheel_idler,
            station,
            c,
        )
    });
    (snap, lock)
}

/// The closing station: the chain closed at `station`, the idler at the slack end — each
/// member's motion from its build pose there and the receiver's joint frame (world).
struct ClosingStation {
    motions: Vec<Transform>,
    recv_world: Transform,
}

#[allow(clippy::too_many_arguments)]
fn closing_station(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    s: &RideSetup,
    carriers: &[Carrier],
    wheel_idler: &[bool],
    station: f64,
) -> Result<ClosingStation, String> {
    let n = s.links.len();
    let spec = design.rides.get(s.ride).ok_or("internal: no ride")?;
    let rj = s.joints.first().ok_or("internal: no closing joint")?;
    let recv_k = if rj.mover_next { n - 1 } else { 0 };
    let build = s.place_at(spec.phase).map_err(|e| e.to_string())?;
    let check = crate::ride::closing_check(design, s, spec, build.pose.tension)
        .ok_or("no closing check")?;
    let track_world = solved
        .placement(s.track_member)
        .ok_or("the track is not placed")?;
    let mut placed = s
        .place_at(station)
        .map_err(|e| format!("the chain does not close there ({e})"))?;
    let d = s.track_frame.apply_dir(s.slide);
    placed.idler_offset = [
        check.slack_t * d[0],
        check.slack_t * d[1],
        check.slack_t * d[2],
    ];
    let thetas = crate::ride_motion::circulation_turns(s, &build.pose, &placed.pose);
    let motions = (0..graph.parts.len())
        .map(|m| {
            crate::ride_motion::member_motion(
                s,
                &track_world,
                &build,
                carriers[m],
                &placed,
                &thetas,
                wheel_idler,
            )
        })
        .collect();
    let recv_world = if rj.mover_next {
        track_world
            .compose(&placed.links[recv_k])
            .compose(&rj.prev_member_frame)
    } else {
        track_world
            .compose(&placed.links[recv_k])
            .compose(&rj.next_member_frame)
    };
    Ok(ClosingStation {
        motions,
        recv_world,
    })
}

/// W5c — the closing joint's LOCK (the sequence's last step): at the closing station,
/// after the closing snap, its collar slid from parked up into its lock through its
/// certified detent, against everything else there.
#[allow(clippy::too_many_arguments)]
fn closing_lock(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    s: &RideSetup,
    carriers: &[Carrier],
    wheel_idler: &[bool],
    station: f64,
    c: &Collar,
) -> Option<ChainStep> {
    let spec = design.joints.get(c.spec)?;
    let step = |status: Status, detail: String| ChainStep {
        link: 0,
        member: c.member,
        status,
        detail,
    };
    let at = match closing_station(design, graph, solved, s, carriers, wheel_idler, station) {
        Ok(x) => x,
        Err(why) => {
            return Some(step(
                Status::Indeterminate,
                format!("its collar's lock could not be measured: {why}"),
            ))
        }
    };
    let mark = backend.arena_mark();
    let place = |backend: &mut _, m: usize| -> Option<Vec<Body>> {
        all_moved(backend, fitted.of(graph, m)?, at.motions.get(m)?)
    };
    let st = match place(backend, c.member) {
        Some(locked) => {
            let mut others: Vec<(usize, Body)> = Vec::new();
            for m in (0..graph.parts.len()).filter(|&m| m != c.member) {
                let there = place(backend, m).into_iter().flatten();
                others.extend(there.map(|b| (m, b)));
            }
            lock_step(backend, spec, &at.recv_world, c, &locked, &others)
        }
        None => Status::Indeterminate,
    };
    let _ = backend.arena_truncate(mark);
    Some(step(
        st,
        lock_detail(
            st,
            c.travel,
            &format!(
                "the closed chain and the structure at s = {} mm, after the closing snap",
                crate::joint::num(station)
            ),
        ),
    ))
}

/// The closing snap's sweep (see [`closing_step`]).
#[allow(clippy::too_many_arguments)]
fn closing_snap(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    s: &RideSetup,
    carriers: &[Carrier],
    wheel_idler: &[bool],
    station: f64,
    collar: Option<&Collar>,
) -> Option<ChainStep> {
    let n = s.links.len();
    let nm = graph.parts.len();
    let spec = design.rides.get(s.ride)?;
    let rj = s.joints.first()?;
    let jspec = design.joints.get(rj.joint)?;
    let names = crate::assembly::member_display_names(design, graph);
    let name = |m: usize| {
        names
            .get(m)
            .cloned()
            .unwrap_or_else(|| format!("part #{m}"))
    };
    let (mover_k, recv_k, other_k) = if rj.mover_next {
        (0, n - 1, 1 % n)
    } else {
        (n - 1, 0, (n + n - 2) % n)
    };
    let step = |status: Status, detail: String| ChainStep {
        link: mover_k,
        member: s.links[mover_k],
        status,
        detail,
    };
    if !jspec.style.is_snap() {
        return Some(step(
            Status::Indeterminate,
            "a keyed closing joint's turn-and-push is not modelled (use a snap joint)".into(),
        ));
    }
    let build = s.place_at(spec.phase).ok()?;
    let check = crate::ride::closing_check(design, s, spec, build.pose.tension)?;
    let stroke = check.stroke;
    let unmeasured = |why: &str| {
        Some(step(
            Status::Indeterminate,
            format!("its closing snap could not be measured: {why}"),
        ))
    };
    let Some(track_world) = solved.placement(s.track_member) else {
        return unmeasured("the track is not placed");
    };
    // The chain closed at the closing station, the idler at the slack end.
    let mut placed = match s.place_at(station) {
        Ok(p) => p,
        Err(e) => return unmeasured(&format!("the chain does not close there ({e})")),
    };
    let d = s.track_frame.apply_dir(s.slide);
    placed.idler_offset = [
        check.slack_t * d[0],
        check.slack_t * d[1],
        check.slack_t * d[2],
    ];
    let thetas = crate::ride_motion::circulation_turns(s, &build.pose, &placed.pose);
    let motion = |m: usize| {
        crate::ride_motion::member_motion(
            s,
            &track_world,
            &build,
            carriers[m],
            &placed,
            &thetas,
            wheel_idler,
        )
    };
    let recv_world = if rj.mover_next {
        track_world
            .compose(&placed.links[recv_k])
            .compose(&rj.prev_member_frame)
    } else {
        track_world
            .compose(&placed.links[recv_k])
            .compose(&rj.next_member_frame)
    };
    // The mover withdraws along the receiver's +Z (it enters from that side).
    let withdraw = recv_world.z_axis();
    let resolver = design.manufacturing_resolver();
    let tol = |m: usize| {
        graph
            .parts
            .get(m)
            .and_then(|p| resolver.part(p.shape).fdm)
            .map(|x| crate::joint::size_tolerance(&x))
            .unwrap_or_else(|| crate::joint::size_tolerance(&jspec.sizing))
    };
    let deflection =
        crate::joint::snap_deflection(jspec, tol(s.links[mover_k]), tol(s.links[recv_k]));
    let mark = backend.arena_mark();
    let result = (|| -> Result<Option<usize>, String> {
        let region = crate::joint::certified_region(jspec, deflection, &recv_world, backend)
            .ok_or("the snap's certified interference region could not be built")?;
        // W5c: the closing joint's collar is still PARKED on its socket (it locks after).
        let moved = |backend: &mut _, m: usize| -> Option<Vec<Body>> {
            let to = match collar.filter(|c| c.member == m) {
                Some(c) => {
                    motion(m).compose(&Transform::translation(c.park[0], c.park[1], c.park[2]))
                }
                None => motion(m),
            };
            all_moved(backend, fitted.of(graph, m)?, &to)
        };
        let mut moving = Vec::new();
        for m in (0..nm).filter(|&m| carriers[m] == Carrier::Link(mover_k)) {
            moving.extend(moved(backend, m).ok_or("a mover body could not be placed")?);
        }
        let mut hit = None;
        for (m, c) in carriers.iter().enumerate().take(nm) {
            if matches!(c, Carrier::Link(k) if *k == mover_k || *k == other_k) {
                continue;
            }
            let mut st = Status::Pass;
            for mut still in moved(backend, m).into_iter().flatten() {
                if m == s.links[recv_k] && !still.hardware {
                    let c = backend
                        .cut(still.handle, region)
                        .map_err(|_| "the receiver could not be carved".to_string())?;
                    still = Body::of(backend, (c, false));
                }
                for body in &moving {
                    let samples = crate::insertion::sample_count(stroke);
                    let r = crate::insertion::sweep_pair(
                        backend,
                        body.handle,
                        body.bounds.as_ref(),
                        withdraw,
                        stroke,
                        samples,
                        still.handle,
                        still.bounds.as_ref(),
                        body.shares(&still),
                    );
                    st = crate::joint::worst(st, r);
                }
            }
            match st {
                Status::Fail => {
                    hit = Some(m);
                    break;
                }
                Status::Indeterminate => {
                    return Err(format!(
                        "the sweep against {} could not be measured",
                        name(m)
                    ))
                }
                Status::Pass => {}
            }
        }
        Ok(hit)
    })();
    let _ = backend.arena_truncate(mark);
    let at = crate::joint::num(station);
    let sk = crate::joint::num(stroke);
    Some(match result {
        Ok(None) => step(
            Status::Pass,
            format!(
                "at s = {at} mm its mover rises the {sk} mm insertion stroke along the snap axis \
                 clear of the structure and the chain"
            ),
        ),
        Ok(Some(m)) => step(
            Status::Fail,
            format!(
                "closing the chain at s = {at} mm (the tensioner at its slack end), joint 0's \
                 mover (link {mover_k}) cannot rise its {sk} mm insertion stroke along the snap \
                 axis: it runs into {} — give the closing station room above the joint (or \
                 close the chain elsewhere: the threading entry / the build phase)",
                name(m)
            ),
        ),
        Err(why) => step(
            Status::Indeterminate,
            format!("its closing snap could not be measured: {why}"),
        ),
    })
}

/// The steps of an open chain: its snaps, and the locks of the collars that go with them.
type OpenChain = (Vec<ChainStep>, Vec<ChainStep>);

/// The snaps (links `1 … n-1`) and the locks right after them (see the module docs, step 1), with
/// what is `absent` not on its link yet ([`ChainAssembly::snap_without`]), or why they could not be
/// checked at all.
#[allow(clippy::too_many_arguments)]
fn open_chain(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    s: &RideSetup,
    carriers: &[Carrier],
    absent: &[(usize, Vec<usize>)],
) -> Result<OpenChain, String> {
    let n = s.links.len();
    let place = |m: usize| solved.placement(m);
    let mut there = vec![true; carriers.len()];
    for &x in absent.iter().flat_map(|(_, bodies)| bodies) {
        if let Some(there) = there.get_mut(x) {
            *there = false;
        }
    }
    let group = |k: usize| {
        let mut on_it = link_group(s, carriers, k);
        on_it.retain(|&m| there[m]);
        on_it
    };
    let resolver = design.manufacturing_resolver();
    let tol = |m: usize, spec: &crate::joint::JointSpec| {
        graph
            .parts
            .get(m)
            .and_then(|p| resolver.part(p.shape).fdm)
            .map(|x| crate::joint::size_tolerance(&x))
            .unwrap_or_else(|| crate::joint::size_tolerance(&spec.sizing))
    };
    let Some(p0) = place(s.links[0]) else {
        return Err("link 0 is not placed".into());
    };
    let layout = straight(s, p0);
    // W5c — the chain's LOCK collars ([`collars`]): every collar is PARKED on its socket
    // (pre-assembly) when its link joins the open chain, and LOCKED (slid up through its
    // certified detent, [`lock_step`]) right after its own joint's snap, before the next
    // link — the open chain is then handled locked while it is built and laid in. The
    // closing joint's collar stays parked through the lay-in and locks LAST, after the
    // closing snap.
    let collars = collars(design, graph, solved, s);
    let collar_of = |m: usize| collars.iter().find(|c| c.member == m);
    // B9 — REUSE: in the straight layout a snap (and a lock) sees the links within its reach
    // as a product of the joints between them, so two steps whose WINDOW — the links from the
    // farthest one within reach up to the new one — has the same structural link kinds
    // ([`crate::ride_motion::link_kinds`]: exact, construction-based), with the same parts
    // in reach in the same roles, are the same configuration (congruent: the kernel sees the
    // same bodies, up to the rounding of the composed placements) and share one verdict.
    let canon = crate::joint::Canon::new(design);
    let (_, kinds) = crate::ride_motion::link_kinds(design, graph, s, carriers, &canon);
    let link_of = |m: usize| match carriers.get(m) {
        Some(Carrier::Link(k)) => Some(*k),
        _ => None,
    };
    let canon_of = |m: usize| graph.parts.get(m).and_then(|p| canon.id(p.shape));
    // (Links of one kind may differ in what is not on them yet. A load is on its link or is not, as a
    // whole.)
    let mut bare: Vec<Vec<String>> = vec![Vec::new(); n];
    for (link, bodies) in absent {
        let Some(of_link) = link_of(*link).and_then(|k| bare.get_mut(k)) else {
            continue;
        };
        of_link.extend(bodies.iter().map(|&x| match x < carriers.len() {
            true => canon_of(x).map_or(format!("only #{x}"), |id| format!("{id:?}")),
            false => "hardware".to_string(),
        }));
        of_link.sort();
    }
    let mut memo: std::collections::BTreeMap<String, Status> = Default::default();
    let mut reused = (0usize, 0usize);
    // A window key: the kinds of links `lo ..= k`, the reached parts as (k − link, canon,
    // role), sorted; `None` when a reached part is not on the chain (never shared).
    let window_key =
        |what: &str, k: usize, reached: &[(usize, &'static str)], extra: &str| -> Option<String> {
            let mut lo = k;
            let mut rel = Vec::with_capacity(reached.len());
            for &(m, role) in reached {
                let l = link_of(m)?;
                if l > k {
                    return None;
                }
                lo = lo.min(l);
                rel.push(format!("{}:{:?}:{role}", k - l, canon_of(m)?));
            }
            rel.sort();
            let (kinds, bare) = (&kinds[lo..=k], &bare[lo..=k]);
            Some(format!("{what}|{kinds:?}|{bare:?}|{extra}|{rel:?}"))
        };
    // The group of link k moved from the build pose to its layout pose, its collars
    // parked; plus each collar's LOCKED layout body (member → body).
    type OfMembers = Vec<(usize, Body)>;
    let at_layout = |backend: &mut _, k: usize| -> Option<(OfMembers, OfMembers)> {
        let pk = place(s.links[k])?;
        let delta = layout[k].compose(&pk.inverse());
        let mut v = Vec::new();
        let mut locked = Vec::new();
        for m in group(k) {
            for b in all_moved(backend, fitted.of(graph, m)?, &delta)? {
                match collar_of(m) {
                    Some(c) => {
                        let p = delta.apply_dir(c.park);
                        let park = Transform::translation(p[0], p[1], p[2]);
                        v.push((m, Body::moved(backend, (b.handle, b.hardware), &park)?));
                        locked.push((m, b));
                    }
                    None => v.push((m, b)),
                }
            }
        }
        Some((v, locked))
    };
    let mut locked_body: OfMembers = Vec::new();
    let mut snaps = Vec::new();
    let mut locks: Vec<ChainStep> = Vec::new();
    let mut chain: OfMembers = Vec::new();
    let mark = backend.arena_mark();
    match at_layout(backend, 0) {
        Some((g, l)) => {
            chain.extend(g);
            locked_body.extend(l);
        }
        None => return Err("a chain part could not be placed in the kernel".into()),
    }
    let t_open = std::time::Instant::now();
    for k in 1..n {
        let t_snap = std::time::Instant::now();
        let rj = &s.joints[k];
        let member = s.links[k];
        let step = |status: Status, detail: String| ChainStep {
            link: k,
            member,
            status,
            detail,
        };
        let Some(spec) = design.joints.get(rj.joint) else {
            snaps.push(step(
                Status::Indeterminate,
                "internal: no joint spec".into(),
            ));
            continue;
        };
        let Some((g, l)) = at_layout(backend, k) else {
            snaps.push(step(
                Status::Indeterminate,
                "the link could not be placed in the kernel".into(),
            ));
            continue;
        };
        locked_body.extend(l);
        if !spec.style.is_snap() {
            snaps.push(step(
                Status::Indeterminate,
                "a keyed joint's turn-and-push onto an open chain is not modelled (use snap \
                 joints for a ride's chain)"
                    .into(),
            ));
            chain.extend(g);
            continue;
        }
        // The receiver's joint frame (layout, world) and the snap direction.
        let (recv_world, recv_member, mover_member) = if rj.mover_next {
            (
                layout[k - 1].compose(&rj.prev_member_frame),
                s.links[k - 1],
                member,
            )
        } else {
            (
                layout[k].compose(&rj.next_member_frame),
                member,
                s.links[k - 1],
            )
        };
        let z = recv_world.z_axis();
        // The new link withdraws (is inserted from) along +Z if it is the mover, −Z if the
        // receiver.
        let d = if rj.mover_next {
            z
        } else {
            [-z[0], -z[1], -z[2]]
        };
        let deflection =
            crate::joint::snap_deflection(spec, tol(mover_member, spec), tol(recv_member, spec));
        let Some(region) = crate::joint::certified_region(spec, deflection, &recv_world, backend)
        else {
            snaps.push(step(
                Status::Indeterminate,
                "the snap's certified interference region could not be built".into(),
            ));
            chain.extend(g);
            continue;
        };
        // The parts in reach of this snap's sweep (by the sweep's own box gate), for REUSE.
        let all_boxes: Vec<Option<BBox>> = g.iter().chain(&chain).map(|x| x.1.bounds).collect();
        let mut reached: Vec<(usize, &'static str)> = Vec::new();
        for &(m, b) in &chain {
            let near = g.iter().any(|(_, mover)| {
                let mb = mover.bounds;
                let r = retraction(&mb, &all_boxes, d);
                match (mb, b.bounds) {
                    (Some(mb), Some(b)) => crate::insertion::sweep_window(
                        &mb,
                        &b,
                        d,
                        r,
                        crate::insertion::sample_count(r),
                    )
                    .is_some(),
                    _ => true,
                }
            });
            if near {
                let role = if b.hardware {
                    "hardware"
                } else if m == recv_member {
                    "recv"
                } else if collar_of(m).is_some_and(|c| c.joint != 0 && c.joint < k) {
                    "locked"
                } else if collar_of(m).is_some() {
                    "parked"
                } else {
                    "part"
                };
                reached.push((m, role));
            }
        }
        for &(m, b) in &g {
            let role = match (b.hardware, m == recv_member) {
                (true, _) => "new hardware",
                (_, true) => "new-recv",
                _ => "new",
            };
            reached.push((m, role));
        }
        let key = window_key(
            "snap",
            k,
            &reached,
            &format!("{}|{}", rj.joint, rj.mover_next),
        );
        if let Some(st) = key.as_ref().and_then(|x| memo.get(x)).copied() {
            reused.0 += 1;
            snaps.push(step(st, snap_detail(st, k)));
            chain.extend(g);
            note(&format!("  snap {k} ({st:?}, reused)"), t_snap);
            let t_lock = std::time::Instant::now();
            lock_now(
                backend,
                design,
                &collars,
                k,
                &recv_world,
                &mut locked_body,
                &mut chain,
                &mut locks,
                &mut memo,
                &mut reused.1,
                &window_key,
                &link_of,
            );
            note(&format!("  lock {k}"), t_lock);
            continue;
        }
        // Carve the receiver: the previous link's member (on the chain) or the new link's.
        let mut carve_failed = false;
        let mut carved = |backend: &mut _, bodies: &[(usize, Body)]| -> Vec<Body> {
            let mut out = Vec::new();
            for &(m, b) in bodies {
                if m != recv_member || b.hardware {
                    out.push(b);
                    continue;
                }
                match GeometryBackend::cut(backend, b.handle, region) {
                    Ok(c) => out.push(Body::of(backend, (c, false))),
                    Err(_) => carve_failed = true,
                }
            }
            out
        };
        let (moving, statics) = (carved(backend, &g), carved(backend, &chain));
        let st = if carve_failed {
            Status::Indeterminate
        } else {
            sweep(backend, &moving, &statics, d)
        };
        if let Some(key) = key {
            memo.insert(key, st);
        }
        snaps.push(step(st, snap_detail(st, k)));
        chain.extend(g);
        note(&format!("  snap {k} ({st:?})"), t_snap);
        let t_lock = std::time::Instant::now();
        // W5c: lock this joint's collar now (slid up from its parked position).
        lock_now(
            backend,
            design,
            &collars,
            k,
            &recv_world,
            &mut locked_body,
            &mut chain,
            &mut locks,
            &mut memo,
            &mut reused.1,
            &window_key,
            &link_of,
        );
        note(&format!("  lock {k}"), t_lock);
    }
    if profiling() {
        eprintln!(
            "[assembly-profile] reused verdicts: {} of {} snaps, {} of {} locks",
            reused.0,
            n.saturating_sub(1),
            reused.1,
            locks.len()
        );
    }
    note("open chain (every snap and lock)", t_open);
    let _ = backend.arena_truncate(mark);
    Ok((snaps, locks))
}

/// The members of link `k`'s group: the link and the parts it carries.
fn link_group(s: &RideSetup, carriers: &[Carrier], k: usize) -> Vec<usize> {
    (0..carriers.len())
        .filter(|&m| m == s.links[k] || carriers[m] == Carrier::Link(k))
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn check_one(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    fitted: &Fitted,
    backend: &mut impl GeometryBackend,
    r: usize,
    s: &RideSetup,
    carriers: &[Carrier],
) -> ChainAssembly {
    let n = s.links.len();
    let mode = design
        .rides
        .get(r)
        .map(|x| x.assembly.clone())
        .unwrap_or(RideAssembly::LayIn);
    let unavailable = |why: String| ChainAssembly {
        ride: r,
        snaps: Vec::new(),
        mode: mode.clone(),
        lay_in: Vec::new(),
        thread: None,
        closing: None,
        locks: Vec::new(),
        unavailable: Some(why),
        way: None,
    };
    let (snaps, locks) = match open_chain(design, graph, solved, fitted, backend, s, carriers, &[])
    {
        Ok(done) => done,
        Err(why) => return unavailable(why),
    };
    let place = |m: usize| solved.placement(m);
    let group = |k: usize| link_group(s, carriers, k);
    let collars = collars(design, graph, solved, s);
    // The closing joint's collar (joint 0): parked through the lay-in; it locks after the
    // closing snap ([`closing_lock`]).
    let closing = collars.iter().find(|c| c.joint == 0);
    // THREADED: each checked link put in at the entry, the open chain pulled along the path.
    if let RideAssembly::Thread {
        entry, direction, ..
    } = &mode
    {
        let t_thread = std::time::Instant::now();
        let tc = crate::ride_motion::check_threading(
            design, graph, solved, s, carriers, fitted, *entry, *direction, backend,
        );
        note("threading (entry, along the path, joint ranges)", t_thread);
        let names = crate::assembly::member_display_names(design, graph);
        let lay_in = tc
            .entries
            .iter()
            .map(|&(k, st)| ChainStep {
                link: k,
                member: s.links[k],
                status: st,
                detail: match st {
                    Status::Pass => "goes in at the entry, clear of the structure".into(),
                    Status::Fail => format!(
                        "put in at the entry (s = {} mm) {} it collides with {} — the channel \
                         must be open there",
                        crate::joint::num(*entry),
                        if direction.is_some() {
                            "along the declared direction"
                        } else {
                            "along its up"
                        },
                        match tc.entry_hits.iter().find(|h| h.0 == k) {
                            Some(&(_, m)) => format!(
                                "{}{}",
                                member_name(&names, m),
                                if matches!(carriers.get(m), Some(Carrier::Wheel(_))) {
                                    " (it turns with its wheel: there at that moment)"
                                } else {
                                    ""
                                }
                            ),
                            None => "the structure".to_string(),
                        }
                    ),
                    Status::Indeterminate => "its way in at the entry could not be measured".into(),
                },
            })
            .collect();
        let out = direction.and_then(|d| {
            let w = place(s.track_member)?.apply_dir(s.track_frame.apply_dir(d));
            Some(w.map(|x| -x))
        });
        let way = ChainWay {
            ride: r,
            loaded: Vec::new(),
            into: ChainInto::Threaded {
                entry: *entry,
                out,
                travel: tc.travel,
                window: tc.window,
            },
        };
        return ChainAssembly {
            ride: r,
            snaps,
            mode,
            lay_in,
            thread: Some(tc),
            closing: None,
            locks,
            unavailable: None,
            way: Some(way),
        };
    }
    // The lay-in: every link group at its final pose lowered along its up (or the declared
    // drop-in direction), against the structure (every non-chain member) at the build pose.
    let chain_set: Vec<usize> = (0..n).flat_map(group).collect();
    let mut statics: Vec<Body> = Vec::new();
    let mut owners = Vec::new();
    for m in (0..graph.parts.len()).filter(|m| !chain_set.contains(m)) {
        let there = fitted.of(graph, m).into_iter().flatten();
        statics.extend(there.map(|b| Body::of(backend, b)));
        owners.resize(statics.len(), m);
    }
    let mut lay_in = Vec::new();
    let mut ways = Vec::new();
    let t_lay = std::time::Instant::now();
    for k in 0..n {
        let member = s.links[k];
        let Some(pk) = place(member) else { continue };
        let up = match &mode {
            RideAssembly::DropIn { direction, .. } => match place(s.track_member) {
                Some(tw) => {
                    let w = tw.apply_dir(s.track_frame.apply_dir(*direction));
                    [-w[0], -w[1], -w[2]]
                }
                None => continue,
            },
            _ => pk.compose(&s.link_frames[k]).z_axis(),
        };
        let along = if matches!(mode, RideAssembly::DropIn { .. }) {
            "along the declared drop-in direction"
        } else {
            "along its up"
        };
        // (The closing joint's collar is still parked on its socket.)
        let mut moving: Vec<Body> = Vec::new();
        // (Of each member with what is on it.)
        let mut boxes: Vec<Option<BBox>> = Vec::new();
        for m in group(k) {
            let on_it = fitted.of(graph, m).into_iter().flatten();
            let there: Vec<Body> = match closing.filter(|c| c.member == m) {
                Some(c) => {
                    let park = Transform::translation(c.park[0], c.park[1], c.park[2]);
                    on_it
                        .filter_map(|b| Body::moved(backend, b, &park))
                        .collect()
                }
                None => on_it.map(|b| Body::of(backend, b)).collect(),
            };
            if !there.is_empty() {
                let bounds: Option<Vec<BBox>> = there.iter().map(|b| b.bounds).collect();
                let whole = |b: Vec<BBox>| {
                    let all: Vec<usize> = (0..b.len()).collect();
                    crate::insertion::box_union(&b, &all)
                };
                boxes.push(bounds.map(whole));
            }
            moving.extend(there);
        }
        let (st, hit) = sweep_hit(backend, &moving, &statics, up);
        let hit = hit
            .and_then(|i| owners.get(i))
            .filter(|_| crate::insertion::has_stated_order(design, graph));
        let still = statics.iter().map(|b| b.bounds);
        let all: Vec<Option<BBox>> = boxes.iter().copied().chain(still).collect();
        ways.push(LinkWay {
            members: group(k),
            out: up,
            travel: boxes
                .iter()
                .map(|b| retraction(b, &all, up))
                .fold(f64::INFINITY, f64::min),
        });
        lay_in.push(ChainStep {
            link: k,
            member,
            status: st,
            detail: match st {
                Status::Pass => format!("drops into the track {along}, clear of the structure"),
                Status::Fail if hit.is_some() => {
                    let names = crate::assembly::member_display_names(design, graph);
                    let who = hit.map(|&m| member_name(&names, m)).unwrap_or_default();
                    format!("lowered {along} it collides with {who} on the way in")
                }
                Status::Fail => format!(
                    "lowered {along} it collides with the structure (the track's channel / \
                     posts / wheels) on the way in{}",
                    if matches!(mode, RideAssembly::LayIn) {
                        " — an enclosed channel is threaded: `thread_from(entry)`"
                    } else {
                        ""
                    }
                ),
                Status::Indeterminate => "its drop-in path could not be measured".into(),
            },
        });
    }
    note(
        &format!("into the track ({} lay-in sweeps)", lay_in.len()),
        t_lay,
    );
    ChainAssembly {
        ride: r,
        snaps,
        mode,
        lay_in,
        thread: None,
        closing: None,
        locks,
        unavailable: None,
        way: Some(ChainWay {
            ride: r,
            loaded: Vec::new(),
            into: ChainInto::Lowered(ways),
        }),
    }
}

/// A snap step's words.
fn snap_detail(st: Status, k: usize) -> String {
    match st {
        Status::Pass => format!(
            "snaps onto link {} along its joint's axis, clear of the open chain",
            k - 1
        ),
        Status::Fail => format!(
            "its straight approach along joint {k}'s axis onto link {} collides with the open \
             chain (in the straight layout, every joint at its neutral pose)",
            k - 1
        ),
        Status::Indeterminate => "the snap path could not be measured".into(),
    }
}

/// The reuse key of a step's window ([`check_one`]): what, the step, the reached parts and
/// their roles, extra words.
type WindowKey<'a> = dyn Fn(&str, usize, &[(usize, &'static str)], &str) -> Option<String> + 'a;

/// Joint `k`'s collar locked right after its snap (W5c): its slide from parked up into its
/// lock against the open chain — reused from an identical window ([`check_one`]) — and the
/// chain then carries the LOCKED collar.
#[allow(clippy::too_many_arguments)]
fn lock_now(
    backend: &mut impl GeometryBackend,
    design: &Design,
    collars: &[Collar],
    k: usize,
    recv_world: &Transform,
    locked_body: &mut [(usize, Body)],
    chain: &mut [(usize, Body)],
    locks: &mut Vec<ChainStep>,
    memo: &mut std::collections::BTreeMap<String, Status>,
    reused: &mut usize,
    window_key: &WindowKey<'_>,
    link_of: &dyn Fn(usize) -> Option<usize>,
) {
    let Some(c) = collars.iter().find(|c| c.joint == k) else {
        return;
    };
    let _ = link_of;
    let locked = locked_body.iter().filter(|x| x.0 == c.member);
    let locked: Vec<Body> = locked.map(|x| x.1).collect();
    let (st, detail) = match (locked.is_empty(), design.joints.get(c.spec)) {
        (false, Some(spec)) => {
            // The parts in reach of the collar's slide (the lock step's own box gate).
            let z = recv_world.z_axis();
            let d = [-z[0], -z[1], -z[2]];
            let samples = crate::insertion::sample_count(c.travel);
            let mut reached: Vec<(usize, &'static str)> = vec![(c.member, "collar")];
            for &(m, b) in chain.iter() {
                if m == c.member {
                    continue;
                }
                let near = locked.iter().any(|l| match (l.bounds, b.bounds) {
                    (Some(lb), Some(b)) => {
                        crate::insertion::sweep_window(&lb, &b, d, c.travel, samples).is_some()
                    }
                    _ => true,
                });
                if near {
                    let role = if b.hardware {
                        "hardware"
                    } else if m == c.receiver {
                        "recv"
                    } else if collars
                        .iter()
                        .any(|x| x.member == m && x.joint != 0 && x.joint < k)
                    {
                        "locked"
                    } else if collars.iter().any(|x| x.member == m) {
                        "parked"
                    } else {
                        "part"
                    };
                    reached.push((m, role));
                }
            }
            let key = window_key("lock", k, &reached, &format!("{}|{}", c.spec, c.travel));
            let st = match key.as_ref().and_then(|x| memo.get(x)).copied() {
                Some(st) => {
                    *reused += 1;
                    st
                }
                None => {
                    let st = lock_step(backend, spec, recv_world, c, &locked, chain);
                    if let Some(key) = key {
                        memo.insert(key, st);
                    }
                    st
                }
            };
            let parked = chain.iter_mut().filter(|x| x.0 == c.member);
            for (there, now) in parked.zip(locked) {
                there.1 = now;
            }
            (st, lock_detail(st, c.travel, "the open chain"))
        }
        _ => (
            Status::Indeterminate,
            "its lock collar could not be placed in the kernel".to_string(),
        ),
    };
    locks.push(ChainStep {
        link: k,
        member: c.member,
        status: st,
        detail,
    });
}

/// W5c — a ride joint's LOCK collar (see [`check_one`]).
struct Collar {
    /// The ride joint (joint `k` joins link `k-1` and link `k`; 0 closes the loop).
    joint: usize,
    /// The collar's member.
    member: usize,
    /// The joint's receiver member (its detent is carved for the slide).
    receiver: usize,
    /// Index into [`Design::joints`].
    spec: usize,
    /// The slide from parked to locked (mm).
    travel: f64,
    /// The parking displacement at the build pose (world): `−travel` along the joint axis.
    park: [f64; 3],
}

/// Every locked ride joint's collar (joined with `joint(sock, ball, lock)`).
fn collars(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    s: &RideSetup,
) -> Vec<Collar> {
    let mut out = Vec::new();
    for (k, rj) in s.joints.iter().enumerate() {
        let Some(conn) = design.connectors.get(rj.connector) else {
            continue;
        };
        let Some(lk) = design.joints.get(rj.joint).and_then(|j| j.lock()) else {
            continue;
        };
        // The collar's connector: the same builder, recorded by the same `joint(...)` call
        // (it shares the joint's receiver interface); its graph edge runs receiver → collar.
        let Some(edge) = design.connectors.iter().enumerate().find_map(|(li, c)| {
            (c.kind.lock() == Some(rj.joint) && c.a == conn.a)
                .then(|| graph.edges.iter().find(|e| e.connector == li))
                .flatten()
        }) else {
            continue;
        };
        let Some(frame) =
            crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)
        else {
            continue;
        };
        let z = frame.z_axis();
        let t = lk.dims.travel;
        out.push(Collar {
            joint: k,
            member: edge.b,
            receiver: edge.a,
            spec: rj.joint,
            travel: t,
            park: [-t * z[0], -t * z[1], -t * z[2]],
        });
    }
    out
}

/// The LOCK STEP of a collar: from its locked body `locked` withdrawn DOWN its joint axis
/// by its travel (the reverse of sliding it up into the lock) against every body of
/// `others` but itself, the receiver's pawl bumps carved out (the CERTIFIED detent, the
/// only material the collar passes) — the same slide the insertion-order search checks.
fn lock_step(
    backend: &mut impl GeometryBackend,
    spec: &crate::joint::JointSpec,
    frame: &Transform,
    c: &Collar,
    locked: &[Body],
    others: &[(usize, Body)],
) -> Status {
    let z = frame.z_axis();
    let d = [-z[0], -z[1], -z[2]];
    let samples = crate::insertion::sample_count(c.travel);
    let mut st = Status::Pass;
    for &(m, mut still) in others {
        if m == c.member {
            continue;
        }
        if m == c.receiver && !still.hardware {
            match crate::joint::carve_detent(spec, frame, still.handle, backend) {
                Some(carved) => still = Body::of(backend, (carved, false)),
                None => return Status::Indeterminate,
            }
        }
        for body in locked {
            let s = crate::insertion::sweep_pair(
                backend,
                body.handle,
                body.bounds.as_ref(),
                d,
                c.travel,
                samples,
                still.handle,
                still.bounds.as_ref(),
                body.shares(&still),
            );
            st = crate::joint::worst(st, s);
            if st == Status::Fail {
                return st;
            }
        }
    }
    st
}

/// How a passing lock step's detail begins (the summary counts them).
const LOCK_STEP: &str = "locks its joint's collar";

/// The words of a lock step.
fn lock_detail(st: Status, travel: f64, against: &str) -> String {
    match st {
        Status::Pass => format!(
            "{LOCK_STEP} (slid up {} mm through its detent, clear of {against})",
            crate::joint::num(travel)
        ),
        Status::Fail => format!(
            "its joint's collar cannot slide up {} mm into its lock: the slide collides with              {against}",
            crate::joint::num(travel)
        ),
        Status::Indeterminate => "its collar's slide into the lock could not be measured".into(),
    }
}
