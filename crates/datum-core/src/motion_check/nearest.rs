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

use super::{
    box_gap, clip_reach, corner_travel, moved_box, pair_meshes, relative, travel_bound, KernelSide,
    PairMeshes, PairMotion, PairTask, Probe, Shown,
};
use crate::assembly::Transform;
use crate::collide::{judge_overlap, Verdict};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, PairMeasure, PairQuery, Placement};

/// Gaps from here on (mm) are not measured.
pub const GAP_MM: f64 = super::MOTION_DISTANCE_CAP_MM;
/// A pair nearer than this (mm) is reported whether or not a requirement names it.
pub const NEAR_MM: f64 = 1.0;
/// Gaps this near to each other (mm) are the same: the first pose of a level stretch is told.
const SAME_MM: f64 = 1e-6;
/// Between the samples no smaller gain (mm) is looked for.
const GAIN_MM: f64 = 1e-3;
/// How far (mm) the meshes may tell a round part too near before more poses are measured.
const MESH_MM: f64 = 0.03;
/// The meshes are asked this much (mm) beyond [`GAP_MM`]: they tell a round part too near.
const MARGIN_MM: f64 = 0.1;
/// The most poses between the samples looked at for one pair, and in vain one after another.
const BETWEEN: usize = 40;
const IN_VAIN: usize = 10;
/// The most kernel measurements for a pair that a requirement names and that has no meshes, for any
/// other one, and those of all the pairs of a sweep that no requirement names.
const ALONE: usize = 96;
const FEW: usize = 12;
const UNASKED: usize = 200;
/// How many of the poses between the samples that the certificate of a pair measured are taken over,
/// the nearest first, and how many of those that it knows a bound of.
const FROM_PROOF: usize = 8;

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
    /// At [`GAP_MM`] or more at every sample.
    Beyond,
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

/// How near a moving pair comes.
#[derive(Clone, Debug, PartialEq)]
pub struct PairGap {
    pub a: usize,
    pub b: usize,
    /// A `clearance` requirement names the pair.
    pub asked: bool,
    /// What was measured of `a` / `b` beside the part as drawn, to be said after its name.
    pub with: [&'static str; 2],
    pub nearest: Nearest,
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
pub(super) type Left = std::collections::BTreeMap<(usize, usize), Checked>;

/// One sweep as [`gaps`] reads it.
pub(super) struct Swept<'a> {
    pub base: &'a [Option<Transform>],
    pub qs: &'a [f64],
    pub shown: Shown,
    /// The pairs a requirement names, the smaller index first.
    pub asked: &'a [(usize, usize)],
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
}

struct Pair {
    at: usize,
    members: (usize, usize),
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
            asked,
            with: [a, b].map(|m| s.with.get(m).copied().unwrap_or_default()),
            nearest: Nearest::Unmeasured { least: 0.0 },
        });
        let Some(Checked { task, told }) = checked else {
            continue;
        };
        let nodes: Vec<Node> = (s.qs.iter().zip(&task.rel))
            .filter_map(|(&q, r)| Some(node(q, (*r)?, &task)))
            .collect();
        if nodes.is_empty() || nodes.len() < s.qs.len() {
            continue;
        }
        let mut pair = Pair {
            at: out.len() - 1,
            members: (a, b),
            task,
            nodes,
            judged: told.samples.len() == s.qs.len(),
            looked: listed.map(|p| p.looked.clone()).unwrap_or_default(),
            meshes: told.meshes,
            kernel: told.kernel,
            whole: asked,
        };
        if pair.judged {
            for (n, known) in pair.nodes.iter_mut().zip(&told.samples) {
                n.low = known.gap.unwrap_or(n.low.max(known.low));
                n.gap = known.gap;
                n.spent = known.by_kernel;
            }
        }
        if pair.lowest_between().is_none_or(|(_, low)| low >= GAP_MM) {
            out[pair.at].nearest = Nearest::Beyond;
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
                let Some(n) = p.posed(s, l.q, pose_at) else {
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
        let by = |p: &Pair| (!out[p.at].asked, p.lowest());
        let ((a, x), (b, y)) = (by(p), by(r));
        a.cmp(&b).then(x.total_cmp(&y)).then(p.at.cmp(&r.at))
    });
    let mut unasked = UNASKED;
    for mut p in open {
        let asked = out[p.at].asked;
        let mut left = match (asked, &p.meshes) {
            (true, None) => ALONE,
            (true, _) => FEW,
            _ => FEW.min(unasked),
        };
        let before = left;
        out[p.at].nearest = p.nearest(backend, s, asked, &mut left, pose_at);
        if !asked {
            unasked -= before - left;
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
    }
}

impl Pair {
    fn lowest(&self) -> f64 {
        self.nodes
            .iter()
            .map(|n| n.low)
            .fold(f64::INFINITY, f64::min)
    }

    /// Where the gap may be smallest between two poses beside each other, and how small.
    fn lowest_between(&self) -> Option<(usize, f64)> {
        let low = |w: &[Node]| {
            let way = travel_bound(&self.task.mbox, &w[0].rel, &w[1].rel);
            (0.5 * (w[0].low + w[1].low - way)).max(0.0)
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
        let mut kernel = KernelSide::of(&self.task, self.meshes.is_some());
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
    fn posed(&self, s: &Swept<'_>, q: f64, pose_at: &mut PoseAt<'_>) -> Option<Node> {
        let (a, b) = self.members;
        let rel = relative(s.base, &pose_at(q)?, a, b)?;
        let rel = if self.task.inv { rel.inverse() } else { rel };
        let mut n = node(q, rel, &self.task);
        if let Some(meshes) = &self.meshes {
            judge(meshes, &self.task, &mut n);
        }
        Some(n)
    }

    /// The first of the nearest poses the kernel has measured.
    fn measured(&self) -> Option<(f64, f64)> {
        let mut best: Option<(f64, f64)> = None;
        for n in &self.nodes {
            if let Some(gap) = n.gap {
                if best.is_none_or(|(g, _)| gap < g - SAME_MM) {
                    best = Some((gap, n.q));
                }
            }
        }
        best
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

    /// The kernel can tell more of `n`.
    fn is_open(&self, n: &Node) -> bool {
        n.gap.is_none() && (self.whole || !n.spent)
    }

    /// Asks the kernel about node `k`, first where the collision check does. `false`: it cannot
    /// measure.
    fn ask(&mut self, backend: &mut impl GeometryBackend, k: usize, left: &mut usize) -> bool {
        let (rel, task) = (self.nodes[k].rel, &self.task);
        let near = match &mut self.kernel {
            Some(kernel) if !self.nodes[k].spent => kernel.near(backend, task, &rel),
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
        let Some(gap) = kernel_gap(backend, task.m, still, &rel) else {
            return false;
        };
        if gap <= reach {
            self.is_at(k, gap);
        } else {
            self.nodes[k].low = self.nodes[k].low.max(reach);
        }
        true
    }

    /// Measure the poses that may be nearest until no other can be nearer by more than `slack`
    /// (or, where all are [`GAP_MM`] apart and `asked`, until none can be nearer than that).
    /// `false`: a pose could not be measured, or `left` is used up before any was.
    fn measure(
        &mut self,
        backend: &mut impl GeometryBackend,
        (slack, asked): (f64, bool),
        left: &mut usize,
    ) -> bool {
        loop {
            let limit = match self.measured() {
                Some((g, _)) if g < GAP_MM || !asked => g.min(GAP_MM) - slack,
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
            if !self.ask(backend, k, left) {
                return false;
            }
        }
    }

    /// Between the samples: where the bound is lowest.
    fn look_between(
        &mut self,
        backend: &mut impl GeometryBackend,
        s: &Swept<'_>,
        left: &mut usize,
        pose_at: &mut PoseAt<'_>,
    ) {
        let meshed = self.meshes.is_some();
        let mut vain = 0;
        for _ in 0..BETWEEN {
            let best = self.lowest().min(GAP_MM);
            let Some((k, low)) = self.lowest_between() else {
                break;
            };
            if low >= best - GAIN_MM || vain == IN_VAIN || (!meshed && *left == 0) {
                break;
            }
            let q = 0.5 * (self.nodes[k].q + self.nodes[k + 1].q);
            let Some(n) = self.posed(s, q, pose_at) else {
                break;
            };
            self.nodes.insert(k + 1, n);
            if !meshed {
                let known = self.ask(backend, k + 1, left);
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

    fn nearest(
        &mut self,
        backend: &mut impl GeometryBackend,
        s: &Swept<'_>,
        asked: bool,
        left: &mut usize,
        pose_at: &mut PoseAt<'_>,
    ) -> Nearest {
        let meshed = self.meshes.is_some();
        let mut known = meshed || self.measure(backend, (GAIN_MM, asked), left);
        if known {
            let near = |p: &Self| p.lowest_between().is_some_and(|(_, low)| low < NEAR_MM);
            if asked || near(self) {
                self.look_between(backend, s, left, pose_at);
            }
            known = !meshed || self.measure(backend, (MESH_MM, asked), left);
        }
        let least = self
            .lowest_between()
            .map_or(self.lowest(), |(_, low)| low.min(self.lowest()));
        match self.measured().filter(|_| known) {
            _ if known && self.lowest() >= GAP_MM - SAME_MM => Nearest::Beyond,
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

/// The gap the kernel measures between two solids (`0`: they touch or overlap).
fn kernel_gap(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    still: Handle,
    rel: &Transform,
) -> Option<f64> {
    let (axis, angle) = rel.axis_angle()?;
    let query = PairQuery {
        a: moving,
        a_at: Some(Placement {
            axis,
            angle,
            trans: rel.trans,
        }),
        b: still,
        b_at: None,
        measure: PairMeasure::Separation,
    };
    let answers = backend.pair_queries_until(&[query], &|_| false);
    let gap = *answers.first()?.as_ref()?.first.as_ref().ok()?;
    (gap.is_finite() && gap >= -SAME_MM).then_some(gap.max(0.0))
}

/// The members of `graph` that a `clearance` requirement holds apart, pair by pair.
pub(super) fn asked(
    design: &crate::ir::Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<(usize, usize)> {
    use crate::assembly::leaf_members;
    let mut out = Vec::new();
    for p in design
        .obligations
        .iter()
        .filter_map(|o| o.predicate.as_ref())
    {
        if p.metric != crate::ir::Metric::Clearance {
            continue;
        }
        let of = |s| -> Vec<usize> {
            let leaves = leaf_members(design, s);
            let here = |m: &usize| leaves.contains(&graph.parts[*m].shape);
            (0..graph.parts.len()).filter(here).collect()
        };
        let (a, b) = (of(p.a), of(p.b));
        out.extend(a.iter().flat_map(|&x| {
            b.iter()
                .filter(move |&&y| x != y)
                .map(move |&y| (x.min(y), x.max(y)))
        }));
    }
    out.sort_unstable();
    out.dedup();
    out
}
