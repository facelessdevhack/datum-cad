//! How near the parts of a moving pair come to each other in a sweep, and where.
//!
//! The boxes sort out the samples that are farther apart than [`GAP_MM`], the collision meshes find
//! the nearest pose at and between the others, and the kernel measures the gap there: the number
//! told is always the kernel's, at the pose it names. The search between the samples follows the
//! lowest bound: a body that moves by `t` between two poses comes at most `t / 2` nearer than the
//! mean of the two gaps. Every step has a limit, so what is told is the smallest gap SEEN;
//! how small it may be where nothing was measured is told with it ([`Nearest::Seen::least`]).

use super::{box_gap, corner_travel, moved_box, relative, travel_bound, PairMotion, Shown};
use crate::assembly::Transform;
use crate::collide::{judge_overlap, MeshInstance, Verdict};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle, PairMeasure, PairQuery, Placement};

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
/// The most kernel measurements for one pair without meshes, for one with them, and those of all
/// the pairs of a sweep that no requirement names.
const ALONE: usize = 96;
const AFTER_MESH: usize = 12;
const UNASKED: usize = 200;
/// How many of the poses that the certificate of a pair measured are taken over, the nearest first,
/// and how many of those that it knows a bound of.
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
    Unmeasured,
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

/// What the collision check has read off the meshes: for each pair it judged a lower bound of the
/// gap at every sample.
pub(super) type SampleLows = std::collections::BTreeMap<(usize, usize), Vec<f64>>;

/// One sweep as [`gaps`] reads it.
pub(super) struct Swept<'a> {
    pub handles: &'a [Option<Handle>],
    pub boxes: &'a [Option<BBox>],
    pub base: &'a [Option<Transform>],
    pub poses: &'a [&'a Vec<Option<Transform>>],
    pub qs: &'a [f64],
    pub shown: Shown,
    /// The pairs a requirement names, the smaller index first.
    pub asked: &'a [(usize, usize)],
    pub lows: &'a SampleLows,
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
}

struct Pair {
    at: usize,
    members: (usize, usize),
    moving: (Handle, BBox),
    still: (Handle, BBox),
    turned: bool,
    nodes: Vec<Node>,
    /// The meshes have been asked at the samples, up to [`GAP_MM`].
    judged: bool,
    /// What the certificate knows of the nearest poses.
    looked: Vec<Looked>,
    meshes: Option<(MeshInstance, MeshInstance)>,
}

type PoseAt<'a> = dyn FnMut(f64) -> Option<Vec<Option<Transform>>> + 'a;

/// How near every moving pair of the sweep comes. A pair that collides is left out: its
/// failure says where.
pub(super) fn gaps(
    backend: &mut impl GeometryBackend,
    s: &Swept<'_>,
    found: &[PairMotion],
    pose_at: &mut PoseAt<'_>,
) -> Vec<PairGap> {
    let n = s.handles.len();
    let mut out: Vec<PairGap> = Vec::new();
    let mut open: Vec<Pair> = Vec::new();
    for a in 0..n {
        for b in (a + 1)..n {
            let listed = found.iter().find(|p| (p.a, p.b) == (a, b));
            if listed.is_some_and(|p| p.status == Status::Fail) {
                continue;
            }
            let rel: Vec<Option<Transform>> =
                s.poses.iter().map(|p| relative(s.base, p, a, b)).collect();
            let moves = s.boxes[b].is_some_and(|b| {
                let mut from = Transform::IDENTITY;
                rel.iter().flatten().any(|r| {
                    let far = corner_travel(&b, &from, r) > 1e-6;
                    from = *r;
                    far
                })
            });
            if !moves && listed.is_none() {
                continue;
            }
            out.push(PairGap {
                a,
                b,
                asked: s.asked.contains(&(a, b)),
                with: [a, b].map(|m| s.with.get(m).copied().unwrap_or_default()),
                nearest: Nearest::Unmeasured,
            });
            let (Some(ha), Some(hb), Some(ba), Some(bb)) =
                (s.handles[a], s.handles[b], s.boxes[a], s.boxes[b])
            else {
                continue;
            };
            // The smaller one moves, as in the collision check.
            let volume = |b: &BBox| -> f64 { (0..3).map(|k| b.max[k] - b.min[k]).product() };
            let turned = volume(&ba) < volume(&bb);
            let (moving, still) = if turned {
                ((ha, ba), (hb, bb))
            } else {
                ((hb, bb), (ha, ba))
            };
            let nodes: Vec<Node> =
                s.qs.iter()
                    .zip(rel)
                    .filter_map(|(&q, r)| {
                        let r = if turned { r?.inverse() } else { r? };
                        Some(node(q, r, &moving.1, &still.1))
                    })
                    .collect();
            if nodes.is_empty() || nodes.len() < s.qs.len() {
                continue;
            }
            let mut nodes = nodes;
            let judged = s.lows.get(&(a, b)).filter(|l| l.len() == nodes.len());
            for (n, low) in nodes.iter_mut().zip(judged.into_iter().flatten()) {
                n.low = n.low.max(*low);
            }
            let pair = Pair {
                at: out.len() - 1,
                members: (a, b),
                moving,
                still,
                turned,
                nodes,
                judged: judged.is_some(),
                looked: listed.map(|p| p.looked.clone()).unwrap_or_default(),
                meshes: None,
            };
            if pair.lowest_between().is_none_or(|(_, low)| low >= GAP_MM) {
                out[pair.at].nearest = Nearest::Beyond;
            } else {
                open.push(pair);
            }
        }
    }
    if crate::collide::enabled() {
        for p in &mut open {
            p.meshes = backend
                .collision_mesh(p.moving.0)
                .zip(backend.collision_mesh(p.still.0));
        }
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
        let mut left = if p.meshes.is_some() {
            AFTER_MESH
        } else {
            ALONE
        };
        if !asked {
            left = left.min(unasked);
        }
        let before = left;
        out[p.at].nearest = p.nearest(backend, s, asked, &mut left, pose_at);
        if !asked {
            unasked -= before - left;
        }
    }
    out
}

fn node(q: f64, rel: Transform, moving: &BBox, still: &BBox) -> Node {
    Node {
        q,
        rel,
        low: box_gap(&moved_box(moving, &rel), still),
        gap: None,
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
            let way = travel_bound(&self.moving.1, &w[0].rel, &w[1].rel);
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

    fn judge_samples(&mut self) {
        let Some(meshes) = &self.meshes else {
            return;
        };
        for n in &mut self.nodes {
            if !self.judged || n.low >= GAP_MM - MARGIN_MM {
                judge(meshes, n);
            }
        }
    }

    /// The pair at driver value `q`, with what the meshes say of the gap.
    fn posed(&self, s: &Swept<'_>, q: f64, pose_at: &mut PoseAt<'_>) -> Option<Node> {
        let (a, b) = self.members;
        let rel = relative(s.base, &pose_at(q)?, a, b)?;
        let rel = if self.turned { rel.inverse() } else { rel };
        let mut n = node(q, rel, &self.moving.1, &self.still.1);
        if let Some(meshes) = &self.meshes {
            judge(meshes, &mut n);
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
            let way = corner_travel(&self.moving.1, &here, &n.rel);
            n.low = n.low.max(gap - way);
        }
        self.nodes[k].gap = Some(gap);
        self.nodes[k].low = gap;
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
                if n.gap.is_none()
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
            *left -= 1;
            let Some(gap) = kernel_gap(backend, self.moving.0, self.still.0, &self.nodes[k].rel)
            else {
                return false;
            };
            self.is_at(k, gap);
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
        if !meshed && !self.measure(backend, (GAIN_MM, asked), left) {
            return Nearest::Unmeasured;
        }
        // Between the samples: where the bound is lowest.
        let near = |p: &Self| p.lowest_between().is_some_and(|(_, low)| low < NEAR_MM);
        if asked || near(self) {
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
                let Some(mut n) = self.posed(s, q, pose_at) else {
                    break;
                };
                if !meshed {
                    *left -= 1;
                    n.gap = kernel_gap(backend, self.moving.0, self.still.0, &n.rel);
                    let Some(gap) = n.gap else { break };
                    n.low = gap;
                }
                vain = if n.low < best - GAIN_MM { 0 } else { vain + 1 };
                self.nodes.insert(k + 1, n);
            }
        }
        if meshed && !self.measure(backend, (MESH_MM, asked), left) {
            return Nearest::Unmeasured;
        }
        match self.measured() {
            _ if self.lowest() >= GAP_MM - SAME_MM => Nearest::Beyond,
            Some((gap, q)) => Nearest::Seen {
                gap,
                at: s.shown.value(q),
                least: self
                    .lowest_between()
                    .map_or(self.lowest(), |(_, low)| low.min(self.lowest()))
                    .min(gap),
            },
            None => Nearest::Unmeasured,
        }
    }
}

/// What the meshes say of a pose the boxes leave open.
fn judge((moving, still): &(MeshInstance, MeshInstance), n: &mut Node) {
    if n.low >= GAP_MM {
        return;
    }
    let verdict = judge_overlap(
        &moving.moved(&n.rel),
        still,
        super::MOTION_ALLOWANCE_MM3,
        GAP_MM + MARGIN_MM,
    );
    if let (Verdict::Apart(d), _) = verdict {
        n.low = n.low.max(d);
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
