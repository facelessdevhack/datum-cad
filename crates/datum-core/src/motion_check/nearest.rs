//! How near the parts of a moving pair come to each other in a sweep, and where.
//!
//! The boxes sort out the samples that are farther apart than [`GAP_MM`], the collision meshes find
//! the nearest pose at and between the others, and the kernel measures the gap there: the number
//! told is always the kernel's, at the pose it names. The search between the samples follows the
//! lowest bound: a body that moves by `t` between two poses comes at most `t / 2` nearer than the
//! mean of the two gaps. Every step has a limit, so what is told is the smallest gap SEEN;
//! how small it may be where nothing was measured is told with it ([`Nearest::Seen::least`]).
//!
//! What the collision check has measured is taken over ([`Told`]). A body without a mesh of its own
//! is measured as that check measures it: a large one only where the other part moves
//! ([`KernelSide`]). The whole of a large one is measured only for a requirement.

use super::desk::{self, Alone, Desk};
use super::{
    box_gap, clip_reach, corner_travel, moved_box, pair_meshes, relative, travel_bound, KernelSide,
    PairMeshes, PairMotion, PairTask, Probe, Shown, CLIP_MARGIN_MM,
};
use crate::assembly::Transform;
use crate::collide::{judge_overlap, Verdict};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, PairMeasure, PairQuery, Placement};
use crate::ir::ShapeId;
use std::collections::{BTreeMap, BTreeSet};

/// Gaps from here on (mm) are not measured.
pub const GAP_MM: f64 = super::MOTION_DISTANCE_CAP_MM;
/// A pair nearer than this (mm) is worth a word whether or not a requirement names it.
pub const NEAR_MM: f64 = 1.0;
/// Gaps this near to each other (mm) are the same.
pub const SAME_MM: f64 = 1e-6;
/// The first sample this near (mm) to the smallest gap is the one that is told.
const LEVEL_MM: f64 = 1e-4;
/// Between the samples no smaller gain (mm) is looked for.
const GAIN_MM: f64 = 1e-3;
/// How far (mm) the meshes may tell a round part too near before more poses are measured.
const MESH_MM: f64 = 0.03;
/// The meshes are asked this much (mm) beyond [`GAP_MM`]: they tell a round part too near.
const MARGIN_MM: f64 = 0.1;
/// The most poses between the samples looked at for one pair, and in vain one after another.
const BETWEEN: usize = 40;
const IN_VAIN: usize = 10;
/// The most kernel measurements for a pair without meshes that a requirement names or that is
/// measured on a cut-out, and for one whose way turns back between its samples (a `couple` by a
/// table or a function: it is as near at several places, and the first of them is told), for any
/// other one, and those of all the pairs of a sweep that no requirement names.
const ALONE: usize = 96;
const FEW: usize = 24;
/// The same for a worm and its wheel, one of which takes seconds.
const SLOW: usize = 4;
const UNASKED: usize = 400;
/// For any pair where the meshes are switched off: the report is to say the same then.
const SWITCHED_OFF: usize = 512;
/// How often the way to the poses beside the nearest one is halved.
const CLOSER: usize = 8;
/// How many of the poses between the samples that the certificate of a pair measured are taken over,
/// the nearest first, and how many of those that it knows a bound of.
const FROM_PROOF: usize = 8;

/// Where a gap (mm) stands among others: two that are the same stand side by side, whatever their last digits say.
pub fn gap_rank(gap: f64) -> i64 {
    (gap / SAME_MM).round() as i64
}

/// What the certificate of a pair knows of one pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Looked {
    q: f64,
    /// The gap is not smaller.
    low: f64,
    /// The kernel's measurement.
    gap: Option<f64>,
}

impl Looked {
    /// The nearest of the poses `(driver value, lower bound, separation measured)`; `by_kernel`: it is
    /// the kernel that measured, not the meshes.
    pub(super) fn nearest(
        poses: impl Iterator<Item = (f64, f64, Option<f64>)>,
        by_kernel: bool,
    ) -> Vec<Looked> {
        let gap = |seen: Option<f64>| seen.filter(|g| by_kernel && g.is_finite());
        let (mut told, mut bounded): (Vec<Looked>, Vec<Looked>) = poses
            .map(|(q, low, seen)| Looked {
                q,
                low,
                gap: gap(seen),
            })
            .partition(|l| l.gap.is_some());
        for list in [&mut told, &mut bounded] {
            list.sort_by(|a, b| a.low.total_cmp(&b.low).then(a.q.total_cmp(&b.q)));
            list.truncate(FROM_PROOF);
        }
        told.extend(bounded);
        told
    }
}

/// The smallest gap of one pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Nearest {
    /// No gap was measured; it is not smaller than `least` (as [`Nearest::Seen::least`]).
    Unmeasured { least: f64 },
    /// At [`GAP_MM`] or more at every sample; on the whole travel, between the samples too, not
    /// smaller than `least` (as [`Nearest::Seen::least`], at most [`GAP_MM`]).
    Beyond { least: f64 },
    /// The smallest gap measured. ([`GAP_MM`] or more where a sample that may be nearer was not
    /// measured.)
    Seen {
        gap: f64,
        /// The driver value there, as the report counts it.
        at: f64,
        /// What is known of the rest of the travel, at and between the samples: the gap is not
        /// smaller than this (between samples that resolve how the pair moves).
        least: f64,
    },
}

impl Nearest {
    /// Lower bound on the gap in mm, including between resolved samples.
    pub fn least(self) -> f64 {
        match self {
            Self::Seen { least, .. } | Self::Beyond { least } | Self::Unmeasured { least } => {
                least.max(0.0)
            }
        }
    }
}

/// How near a moving pair comes.
#[derive(Clone, Debug, PartialEq)]
pub struct PairGap {
    pub a: usize,
    pub b: usize,
    /// What was measured of `a` / `b` beside the part as drawn, to be said after its name.
    pub with: [&'static str; 2],
    pub nearest: Nearest,
}

/// How near something comes to a screw or washer.
#[derive(Clone, Debug, PartialEq)]
pub struct FittedGap {
    /// Both, as the report names them.
    pub names: [String; 2],
    /// The smallest gap seen (mm), and the driver value there.
    pub gap: f64,
    pub at: f64,
}

/// What the collision check knows of a pair at one sample.
#[derive(Clone, Copy, Debug)]
pub(super) struct Sample {
    /// The gap is not smaller.
    low: f64,
    /// The kernel's measurement.
    gap: Option<f64>,
    /// The kernel could measure it.
    by_kernel: bool,
}

impl Sample {
    pub(super) fn of(probe: &Probe, by_kernel: bool) -> Sample {
        let (low, seen) = match *probe {
            Probe::Clear { bound, seen, .. } => (bound, seen),
            _ => (0.0, None),
        };
        Sample {
            low,
            gap: seen.filter(|g| by_kernel && g.is_finite()),
            by_kernel: by_kernel && matches!(probe, Probe::Clear { .. }),
        }
    }
}

/// What the collision check has found out about a pair.
#[derive(Default)]
pub(super) struct Told {
    /// Of every sample; empty where it stopped before.
    pub samples: Vec<Sample>,
    /// How it measures a still body that has no mesh of its own, and the meshes it does that with.
    pub kernel: Option<KernelSide>,
    pub meshes: Option<PairMeshes>,
}

/// A pair as the collision check leaves it.
pub(super) struct Checked {
    pub task: PairTask,
    pub told: Told,
}

impl Checked {
    /// A pair whose boxes alone keep it apart.
    pub(super) fn by_boxes(task: PairTask) -> Checked {
        Checked {
            task,
            told: Told::default(),
        }
    }
}

/// The moving pairs of a sweep, the smaller index first.
pub(super) type Left = BTreeMap<(usize, usize), Checked>;

/// One sweep as [`gaps`] reads it.
pub(super) struct Swept<'a> {
    pub path: &'a super::PathSweep<'a>,
    pub base: &'a [Option<Transform>],
    pub qs: &'a [f64],
    pub shown: Shown,
    /// The pairs a requirement names, the smaller index first.
    pub asked: &'a BTreeSet<(usize, usize)>,
    /// The pairs of parts that mesh on crossed shafts, the smaller index first.
    pub crossed: &'a BTreeSet<(usize, usize)>,
    /// [`PairGap::with`] of every member.
    pub with: &'a [&'static str],
}

/// A pose of a pair with what is known of the gap there.
#[derive(Clone, Copy)]
struct Node {
    q: f64,
    rel: Transform,
    /// The gap is not smaller.
    low: f64,
    /// The kernel's measurement.
    gap: Option<f64>,
    /// [`Pair::kernel`] has nothing to add here.
    spent: bool,
    /// One of the sweep's samples.
    sample: bool,
}

struct Pair {
    at: usize,
    task: PairTask,
    nodes: Vec<Node>,
    /// The meshes have been asked at the samples, up to [`GAP_MM`].
    judged: bool,
    /// What the certificate knows of the nearest poses.
    looked: Vec<Looked>,
    meshes: Option<PairMeshes>,
    /// Where one of the two has no mesh of its own.
    kernel: Option<KernelSide>,
    /// The whole bodies may be measured, however large.
    whole: bool,
    /// A `clearance` requirement names it.
    asked: bool,
}

type PoseAt<'a> = dyn FnMut(f64) -> Option<Vec<Option<Transform>>> + 'a;

/// How near every moving pair of the sweep comes. A pair that collides is left out: its
/// failure says where. The clips of `left` must be alive.
pub(super) fn gaps(
    backend: &mut impl GeometryBackend,
    s: &Swept<'_>,
    mut left: Left,
    found: &[PairMotion],
    pose_at: &mut PoseAt<'_>,
) -> Vec<PairGap> {
    let mut out: Vec<PairGap> = Vec::new();
    let mut open: Vec<Pair> = Vec::new();
    let mut pairs: Vec<(usize, usize)> = left.keys().copied().collect();
    pairs.extend(found.iter().map(|p| (p.a, p.b)));
    pairs.sort_unstable();
    pairs.dedup();
    for (a, b) in pairs {
        let listed = found.iter().find(|p| (p.a, p.b) == (a, b));
        let checked = left.remove(&(a, b));
        if listed.is_some_and(|p| p.status == Status::Fail) {
            continue;
        }
        let asked = s.asked.contains(&(a, b));
        out.push(PairGap {
            a,
            b,
            with: [a, b].map(|m| s.with.get(m).copied().unwrap_or_default()),
            nearest: Nearest::Unmeasured { least: 0.0 },
        });
        let Some(Checked { task, told }) = checked else {
            continue;
        };
        let qs = task.qs(s.qs);
        let nodes: Vec<Node> = (qs.iter().zip(task.rel.iter()))
            .filter_map(|(&q, r)| {
                let sample = true;
                let node = node(q, (*r)?, &task);
                Some(Node { sample, ..node })
            })
            .collect();
        if nodes.is_empty() || nodes.len() < qs.len() {
            continue;
        }
        let judged = told.samples.len() == qs.len();
        let mut pair = Pair {
            at: out.len() - 1,
            task,
            nodes,
            judged,
            looked: listed.map(|p| p.looked.clone()).unwrap_or_default(),
            meshes: told.meshes,
            kernel: told.kernel,
            whole: asked,
            asked,
        };
        if pair.judged {
            for (n, known) in pair.nodes.iter_mut().zip(&told.samples) {
                n.low = known.gap.unwrap_or(n.low.max(known.low));
                n.gap = known.gap;
                n.spent = known.by_kernel;
            }
        }
        if pair.lowest_between(s).is_none_or(|(_, low)| low >= GAP_MM) {
            out[pair.at].nearest = Nearest::Beyond { least: GAP_MM };
        } else {
            open.push(pair);
        }
    }
    for p in &mut open {
        p.equip(backend);
    }
    {
        use rayon::prelude::*;
        open.par_iter_mut().for_each(Pair::judge_samples);
    }
    for p in &mut open {
        for l in std::mem::take(&mut p.looked) {
            let k = p.nodes.partition_point(|n| n.q < l.q);
            if p.nodes.get(k).is_none_or(|n| n.q != l.q) {
                let Some(n) = p.posed(s, l.q, &mut Alone { backend, pose_at }) else {
                    continue;
                };
                p.nodes.insert(k, n);
            }
            p.nodes[k].low = p.nodes[k].low.max(l.low);
            if let Some(gap) = l.gap {
                p.is_at(k, gap);
            }
        }
    }
    // What a requirement names comes first, then the nearest.
    open.sort_by(|p, r| {
        let by = |p: &Pair| (!p.asked, p.lowest());
        let ((a, x), (b, y)) = (by(p), by(r));
        a.cmp(&b).then(x.total_cmp(&y)).then(p.at.cmp(&r.at))
    });
    let mut unasked = UNASKED;
    let mut open = std::collections::VecDeque::from(open);
    while !open.is_empty() {
        // As many as there are threads for, of those that no requirement names no more than have all that they may take of
        // what is left for these: so none of them hangs on what another one takes.
        let mut free = unasked;
        let mut now: Vec<(Pair, usize)> = Vec::new();
        while now.len() < rayon::current_num_threads() {
            let Some(p) = open.pop_front() else { break };
            let small = p.kernel.as_ref().is_some_and(|k| k.worth);
            let most = match p.meshes {
                _ if !crate::collide::enabled() => SWITCHED_OFF,
                None if p.asked || small => ALONE,
                _ if !p.asked && s.crossed.contains(&(out[p.at].a, out[p.at].b)) => SLOW,
                _ if s.path.bends(p.task.on[0], p.task.on[1]) => ALONE,
                _ => FEW,
            };
            if p.is_shared() && most > free && !now.is_empty() {
                open.push_front(p);
                break;
            }
            let most = if p.is_shared() { most.min(free) } else { most };
            free -= if p.is_shared() { most } else { 0 };
            now.push((p, most));
        }
        let search = |(p, most): &mut (Pair, usize), desk: &mut dyn Desk| {
            let began = std::time::Instant::now();
            let mut left = *most;
            let nearest = p.nearest(desk, s, &mut left);
            (nearest, *most - left, began.elapsed().as_secs_f64())
        };
        let found = desk::side_by_side(backend, pose_at, &mut now, &search);
        for ((p, most), (nearest, taken, seconds)) in now.iter().zip(found) {
            out[p.at].nearest = nearest;
            if p.is_shared() {
                unasked -= taken;
            }
            if seconds > 0.1 && crate::ride_assembly::profiling() {
                let of = &out[p.at];
                eprintln!(
                    "[assembly-profile]     motion gap #{} / #{} ({taken} of {most} measurements): {seconds:.3} s",
                    of.a, of.b
                );
            }
        }
    }
    out
}

fn node(q: f64, rel: Transform, task: &PairTask) -> Node {
    Node {
        q,
        rel,
        low: box_gap(&moved_box(&task.mbox, &rel), &task.sbox),
        gap: None,
        spent: false,
        sample: false,
    }
}

impl Pair {
    /// It takes its measurements from those of all pairs that no requirement names.
    fn is_shared(&self) -> bool {
        !self.asked && crate::collide::enabled()
    }

    fn lowest(&self) -> f64 {
        self.nodes
            .iter()
            .map(|n| n.low)
            .fold(f64::INFINITY, f64::min)
    }

    /// Where the gap may be smallest between two poses beside each other, and how small.
    fn lowest_between(&self, s: &Swept<'_>) -> Option<(usize, f64)> {
        let low = |w: &[Node]| {
            let [a, b] = self.task.on;
            if !s.path.bends(a, b) {
                // The motion runs evenly between the two poses, which bound the way.
                let way = travel_bound(&self.task.mbox, &w[0].rel, &w[1].rel);
                return (0.5 * (w[0].low + w[1].low - way)).max(0.0);
            }
            if s.path.may_move(a, b) {
                return 0.;
            }
            let way = (self.task.along(s.path, w[0].q, w[1].q)).map_or(f64::INFINITY, |t| t.travel);
            // Every pose between is within the whole way of both ends, and the two ways to them add up to it.
            let from_an_end = w[0].low.max(w[1].low) - way;
            from_an_end.max(0.5 * (w[0].low + w[1].low - way)).max(0.0)
        };
        let mut best: Option<(usize, f64)> = None;
        for (k, w) in self.nodes.windows(2).enumerate() {
            let low = low(w);
            if best.is_none_or(|(_, b)| low < b) {
                best = Some((k, low));
            }
        }
        best
    }

    /// The meshes, or how the kernel measures the pair without them, where the collision check has
    /// not left that.
    fn equip(&mut self, backend: &mut impl GeometryBackend) {
        if self.kernel.is_some() {
            return;
        }
        if crate::collide::enabled() {
            self.meshes = pair_meshes(backend, &self.task);
        }
        if self.meshes.as_ref().is_some_and(|m| m.within.is_none()) {
            self.whole = true;
            return;
        }
        let mut kernel = KernelSide::of(&self.task, self.meshes.is_some(), CLIP_MARGIN_MM);
        if kernel.worth && !kernel.cut(backend, &self.task) {
            self.meshes = None;
        }
        self.kernel = Some(kernel);
    }

    fn judge_samples(&mut self) {
        let Some(meshes) = &self.meshes else {
            return;
        };
        for n in &mut self.nodes {
            if !self.judged || n.low >= GAP_MM - MARGIN_MM {
                judge(meshes, &self.task, n);
            }
        }
    }

    /// The pair at driver value `q`, with what the meshes say of the gap.
    fn posed(&self, s: &Swept<'_>, q: f64, desk: &mut dyn Desk) -> Option<Node> {
        let [a, b] = self.task.on;
        let rel = relative(s.base, &desk.pose(q)?, a, b)?;
        let rel = if self.task.inv { rel.inverse() } else { rel };
        let mut n = node(q, rel, &self.task);
        if let Some(meshes) = &self.meshes {
            judge(meshes, &self.task, &mut n);
        }
        Some(n)
    }

    /// The nearest pose the kernel has measured, the first of them.
    fn best(&self) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for (k, n) in self.nodes.iter().enumerate() {
            if let Some(gap) = n.gap {
                if best.is_none_or(|(g, _)| gap < g - SAME_MM) {
                    best = Some((gap, k));
                }
            }
        }
        best.map(|(_, k)| k)
    }

    fn measured(&self) -> Option<f64> {
        self.nodes[self.best()?].gap
    }

    /// The kernel measured `gap` at node `k`: that bounds it at the others too.
    fn is_at(&mut self, k: usize, gap: f64) {
        let here = self.nodes[k].rel;
        for n in &mut self.nodes {
            let way = corner_travel(&self.task.mbox, &here, &n.rel);
            n.low = n.low.max(gap - way);
        }
        self.nodes[k].gap = Some(gap);
        self.nodes[k].low = gap;
    }

    /// The clip is `gap` away with the moving body at `here`: farther than it stands for the whole.
    fn is_beyond(&mut self, gap: f64, here: &Transform) {
        let task = &self.task;
        let Some((_, col)) = self.kernel.as_ref().and_then(|k| k.clip) else {
            return;
        };
        for n in &mut self.nodes {
            let reach = clip_reach(&moved_box(&task.mbox, &n.rel), &col);
            let way = corner_travel(&task.mbox, here, &n.rel);
            n.low = n.low.max(reach.min(gap - way));
        }
    }

    /// The kernel can tell more of `n`.
    fn is_open(&self, n: &Node) -> bool {
        n.gap.is_none() && (self.whole || !n.spent)
    }

    /// Asks the kernel about node `k`, first where the collision check does. `false`: it cannot
    /// measure.
    fn ask(&mut self, desk: &mut dyn Desk, k: usize, left: &mut usize) -> bool {
        let (rel, task) = (self.nodes[k].rel, &self.task);
        let near = match &mut self.kernel {
            Some(kernel) if !self.nodes[k].spent => desk.near(kernel, task, &rel),
            _ => None,
        };
        self.nodes[k].spent = true;
        let (still, reach) = match near {
            Some((None, reach)) => {
                self.nodes[k].low = self.nodes[k].low.max(reach);
                return true;
            }
            Some((Some(body), reach)) => (body, reach),
            None if self.whole => (task.s, f64::INFINITY),
            None => return true,
        };
        *left -= 1;
        let Some(gap) = desk.gap(task.m, still, &rel) else {
            return false;
        };
        if gap <= reach {
            self.is_at(k, gap);
        } else {
            self.nodes[k].low = self.nodes[k].low.max(reach);
            self.is_beyond(gap, &rel);
        }
        true
    }

    /// Measure the poses that may be nearest until no other can be nearer by more than `slack`, or
    /// than [`GAP_MM`]. `false`: a pose could not be measured, or `left` is used up before any was.
    fn measure(&mut self, desk: &mut dyn Desk, slack: f64, left: &mut usize) -> bool {
        loop {
            let limit = match self.measured() {
                Some(g) if g < GAP_MM - SAME_MM => g - slack,
                _ => GAP_MM - SAME_MM,
            };
            let mut next: Option<usize> = None;
            for (k, n) in self.nodes.iter().enumerate() {
                if self.is_open(n)
                    && n.low < limit
                    && next.is_none_or(|b| n.low < self.nodes[b].low - SAME_MM)
                {
                    next = Some(k);
                }
            }
            let Some(k) = next else { return true };
            if *left == 0 {
                return self.measured().is_some();
            }
            if !self.ask(desk, k, left) {
                return false;
            }
        }
    }

    /// Between the samples: where the bound is lowest.
    fn look_between(&mut self, desk: &mut dyn Desk, s: &Swept<'_>, left: &mut usize) {
        let meshed = self.meshes.is_some();
        let mut vain = 0;
        for _ in 0..BETWEEN {
            let best = self.lowest().min(GAP_MM);
            let Some((k, low)) = self.lowest_between(s) else {
                break;
            };
            if low >= best - GAIN_MM || vain == IN_VAIN || (!meshed && *left == 0) {
                break;
            }
            let q = 0.5 * (self.nodes[k].q + self.nodes[k + 1].q);
            let Some(n) = self.posed(s, q, desk) else {
                break;
            };
            self.nodes.insert(k + 1, n);
            if !meshed {
                let known = self.ask(desk, k + 1, left);
                let n = self.nodes[k + 1];
                if !known || n.gap.is_none() && n.low < best {
                    self.nodes.remove(k + 1);
                    break;
                }
            }
            let nearer = self.nodes[k + 1].low < best - GAIN_MM;
            vain = if nearer { 0 } else { vain + 1 };
        }
    }

    /// Where the cut-out says no more than how far it reaches: takes one that reaches [`GAP_MM`].
    fn reach_on(&mut self, desk: &mut dyn Desk) {
        let limit = self.measured().unwrap_or(GAP_MM).min(GAP_MM) - SAME_MM;
        let short = |n: &Node| n.spent && n.gap.is_none() && n.low < limit;
        if self.whole || !self.nodes.iter().any(short) {
            return;
        }
        let mut kernel = KernelSide::of(&self.task, false, GAP_MM);
        if !kernel.worth || desk.cut(&mut kernel, &self.task) {
            self.kernel = Some(kernel);
            for n in self.nodes.iter_mut().filter(|n| n.gap.is_none()) {
                n.spent = false;
            }
        }
    }

    /// The gap at driver value `q` as the kernel measures it, or a bound of it above `most`.
    fn at(
        &mut self,
        desk: &mut dyn Desk,
        s: &Swept<'_>,
        (q, most): (f64, f64),
        left: &mut usize,
    ) -> Option<f64> {
        let k = self.nodes.partition_point(|n| n.q < q);
        if self.nodes.get(k).is_none_or(|n| n.q != q) {
            let n = self.posed(s, q, desk)?;
            self.nodes.insert(k, n);
        }
        while self.nodes[k].low <= most && self.is_open(&self.nodes[k]) {
            if *left == 0 || !self.ask(desk, k, left) {
                return None;
            }
        }
        let n = &self.nodes[k];
        n.gap.or(Some(n.low).filter(|low| *low > most))
    }

    /// The nearest pose round the nearest sample, by halving the ways to the samples beside it: the
    /// same poses however that sample was found.
    fn look_beside(
        &mut self,
        desk: &mut dyn Desk,
        s: &Swept<'_>,
        left: &mut usize,
    ) -> Option<(f64, f64)> {
        let own = self.task.own.clone();
        let qs = own.as_ref().map_or(s.qs, |o| &o.qs);
        // (Measured or not: a node's bound is its gap then.)
        let samples = self.nodes.iter().filter(|n| n.sample);
        let (_, mut q) =
            samples
                .map(|n| (n.low, n.q))
                .reduce(|a, b| if b.0 < a.0 - SAME_MM { b } else { a })?;
        let mut gap = self.at(desk, s, (q, f64::INFINITY), left)?;
        let ends = loop {
            let k = qs.partition_point(|v| *v < q);
            let ends = [k.saturating_sub(1), (k + 1).min(qs.len() - 1)].map(|k| qs[k]);
            let before = q;
            for end in ends {
                match self.at(desk, s, (end, gap), left) {
                    Some(g) if g < gap - SAME_MM => (gap, q) = (g, end),
                    _ => {}
                }
            }
            if q == before {
                break ends;
            }
        };
        let [mut from, mut to] = ends;
        for _ in 0..CLOSER {
            let (middle, before) = (q, gap);
            let halves = [0.5 * (from + q), 0.5 * (q + to)];
            let mut level = true;
            for half in halves.into_iter().filter(|h| *h != middle) {
                let most = before + LEVEL_MM;
                let Some(g) = self.at(desk, s, (half, most), left) else {
                    return Some((gap, q));
                };
                level &= (g - before).abs() <= LEVEL_MM;
                if g < gap - SAME_MM {
                    (gap, q) = (g, half);
                }
            }
            if level {
                break;
            }
            [from, to] = match q {
                _ if q < middle => [from, middle],
                _ if q > middle => [middle, to],
                _ => halves,
            };
        }
        Some((gap, q))
    }

    /// The pose that is told: the first sample as near as the nearest pose, else that one.
    fn told(&mut self, desk: &mut dyn Desk, s: &Swept<'_>, left: &mut usize) -> Option<(f64, f64)> {
        let beside = self.look_beside(desk, s, left);
        let most = self.measured()? + LEVEL_MM;
        let own = self.task.own.clone();
        for &q in own.as_ref().map_or(s.qs, |o| &o.qs) {
            let gap = self.at(desk, s, (q, most), left);
            if let Some(gap) = gap.filter(|g| *g <= most) {
                return Some((gap, q));
            }
        }
        if let Some(told) = beside.filter(|b| b.0 <= most) {
            return Some(told);
        }
        let n = &self.nodes[self.best()?];
        Some((n.gap?, n.q))
    }

    fn nearest(&mut self, desk: &mut dyn Desk, s: &Swept<'_>, left: &mut usize) -> Nearest {
        let meshed = self.meshes.is_some();
        let mut known = meshed || self.measure(desk, GAIN_MM, left);
        if known {
            let near = |p: &Self| p.lowest_between(s).is_some_and(|(_, low)| low < NEAR_MM);
            if self.asked || near(self) {
                self.look_between(desk, s, left);
            }
            known = !meshed || self.measure(desk, MESH_MM, left);
        }
        if known {
            self.reach_on(desk);
            known = self.measure(desk, if meshed { MESH_MM } else { GAIN_MM }, left);
        }
        let told = if known && self.lowest() < GAP_MM - SAME_MM {
            self.told(desk, s, left)
        } else {
            None
        };
        let least = self
            .lowest_between(s)
            .map_or(self.lowest(), |(_, low)| low.min(self.lowest()));
        match told {
            _ if known && self.lowest() >= GAP_MM - SAME_MM => Nearest::Beyond {
                least: least.min(GAP_MM),
            },
            Some((gap, q)) => Nearest::Seen {
                gap,
                at: s.shown.value(q),
                least: least.min(gap),
            },
            None => Nearest::Unmeasured { least },
        }
    }
}

/// What the meshes say of a pose the boxes leave open.
fn judge(meshes: &PairMeshes, task: &PairTask, n: &mut Node) {
    if n.low >= GAP_MM {
        return;
    }
    // (The mesh of the solids alone stands for the still body inside this box.)
    let reach = meshes.within.map_or(f64::INFINITY, |col| {
        clip_reach(&moved_box(&task.mbox, &n.rel), &col)
    });
    if reach <= 0.0 {
        return;
    }
    let verdict = judge_overlap(
        &meshes.moving.moved(&n.rel),
        &meshes.still,
        super::MOTION_ALLOWANCE_MM3,
        GAP_MM + MARGIN_MM,
    );
    if let (Verdict::Apart(d), _) = verdict {
        n.low = n.low.max(d.min(reach));
    }
}

/// The gaps the kernel measures, each between a moving solid at a pose and a still one (`0`: they touch or overlap).
pub(super) fn kernel_gaps(
    backend: &mut impl GeometryBackend,
    of: &[(Handle, Handle, Transform)],
) -> Vec<Option<f64>> {
    let query = |(moving, still, rel): &(Handle, Handle, Transform)| {
        let (axis, angle) = rel.axis_angle()?;
        Some(PairQuery {
            a: *moving,
            a_at: Some(Placement {
                axis,
                angle,
                trans: rel.trans,
            }),
            b: *still,
            b_at: None,
            measure: PairMeasure::Separation,
        })
    };
    let queries: Vec<Option<PairQuery>> = of.iter().map(query).collect();
    let known: Vec<PairQuery> = queries.iter().flatten().cloned().collect();
    let mut answers = match known[..] {
        [] => Vec::new(),
        _ => backend.pair_queries_until(&known, &|_| false),
    }
    .into_iter();
    let gap = |query: Option<PairQuery>| {
        query?;
        let gap = answers.next()??.first.ok()?;
        (gap.is_finite() && gap >= -SAME_MM).then_some(gap.max(0.0))
    };
    queries.into_iter().map(gap).collect()
}

/// The pairs of members of `graph` that the `clearance` requirements hold apart, the smaller index
/// first, by the two shapes a requirement names.
pub fn required_gaps(
    design: &crate::ir::Design,
    graph: &crate::assembly::AssemblyGraph,
) -> BTreeMap<(ShapeId, ShapeId), BTreeSet<(usize, usize)>> {
    let mut out = BTreeMap::new();
    for p in design.obligations.iter().flat_map(|o| o.measurements()) {
        if p.metric == crate::ir::Metric::Clearance {
            out.entry((p.a, p.b))
                .or_insert_with(|| pairs_of(design, graph, &[], p).0);
        }
    }
    out
}

/// All pairs, including a member against itself, and whether both operands are represented in full.
pub(crate) fn pairs_of(
    design: &crate::ir::Design,
    graph: &crate::assembly::AssemblyGraph,
    external: &[ShapeId],
    p: &crate::ir::ObligationPredicate,
) -> (BTreeSet<(usize, usize)>, bool) {
    let of = |id| {
        let leaves = crate::assembly::leaf_members(design, id);
        let all: Vec<_> = graph
            .parts
            .iter()
            .map(|m| m.shape)
            .chain(external.iter().copied())
            .collect();
        let indices: Vec<_> = all
            .iter()
            .enumerate()
            .filter_map(|(i, m)| leaves.contains(m).then_some(i))
            .collect();
        let complete = !indices.is_empty() && leaves.iter().all(|l| all.contains(l));
        (indices, complete)
    };
    let ((a, one), (b, two)) = (of(p.a), of(p.b));
    let pairs = a
        .iter()
        .flat_map(|&x| b.iter().map(move |&y| (x.min(y), x.max(y))))
        .collect();
    (pairs, one && two)
}

pub(super) fn external_pairs(
    design: &crate::ir::Design,
    graph: &crate::assembly::AssemblyGraph,
    external: &[ShapeId],
) -> BTreeSet<(usize, usize)> {
    if external.is_empty() {
        return BTreeSet::new();
    }
    let mut pairs = BTreeSet::new();
    for p in design
        .obligations
        .iter()
        .filter(|o| o.always())
        .flat_map(|o| o.measurements())
    {
        if p.metric == crate::ir::Metric::Clearance {
            pairs.extend(
                pairs_of(design, graph, external, p)
                    .0
                    .into_iter()
                    .filter(|&(a, b)| a < graph.parts.len() && b >= graph.parts.len()),
            );
        }
    }
    pairs
}

/// All of [`required_gaps`] together.
pub(super) fn held_apart(
    design: &crate::ir::Design,
    graph: &crate::assembly::AssemblyGraph,
) -> BTreeSet<(usize, usize)> {
    required_gaps(design, graph)
        .into_values()
        .flatten()
        .collect()
}
