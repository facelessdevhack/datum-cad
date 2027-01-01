//! One step: the quadratic program near a pose, and the loops closed again after it.

use std::collections::BTreeMap;

use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettings, DefaultSolver, IPSolver, NonnegativeConeT, SolverStatus, ZeroConeT,
};
use nalgebra::{DMatrix, DVector, Matrix3, RowDVector, Vector3};

use super::{
    Coordinates, Drag, Follower, Grab, Pose, Row, Scope, Sight, Unknowns, DEPENDENT, RANGE_SLACK,
};
use crate::assembly::Transform;
use crate::mechanism::{jacobian, levenberg_marquardt, FD_STEP};

/// A joint this near to the end of its range stands at the end.
pub(super) const AT_END: f64 = 1e-6;
/// The furthest one step moves an unknown, as a part of [`Drag::arm`]: 0.35 rad.
const STEP_LIMIT: f64 = 0.35;
/// A step in which nothing moves further than this (mm) is none.
const STILL: f64 = 1e-7;
/// How often a step that closes no loop or comes no nearer is halved.
const HALVINGS: usize = 10;
/// Closing the loops after a step starts so near that a few iterations do it, or none do.
const CLOSING_ITERATIONS: usize = 12;
/// Movement along the line of sight costs a little, or an arm drifts into the depth.
const DEPTH_COST: f64 = 1e-3;
/// Slopes come from differences over [`FD_STEP`]: below this they are rounding (mm per mm or rad).
const ROUNDING: f64 = 1e-5;

pub(super) enum Goal<'a> {
    /// The point to the line of sight.
    Point(&'a Grab, Sight),
    /// A row to a value, every other row of its blocks where it is.
    Value { row: &'a Row, value: f64 },
}

impl Goal<'_> {
    /// How far a pose is from it.
    pub(super) fn left(&self, pose: &Pose) -> f64 {
        match self {
            Goal::Point(grab, sight) => {
                aside(grab, sight, &pose.members).map_or(f64::INFINITY, |d| d.norm())
            }
            Goal::Value { row, value } => {
                let now = super::coordinate(&pose.coordinates, row.joint);
                now.map_or(f64::INFINITY, |now| (now - value).abs())
            }
        }
    }
}

/// From the line of sight to the point that is held, at a right angle to the line.
fn aside(grab: &Grab, sight: &Sight, members: &[Option<Transform>]) -> Option<Vector3<f64>> {
    let point = members
        .get(grab.member)
        .copied()
        .flatten()?
        .apply(grab.point);
    let along = Vector3::from(sight.direction).normalize();
    let from = Vector3::from(point) - Vector3::from(sight.from);
    Some(from - along * along.dot(&from))
}

/// The design near one pose, as a linear function of the unknowns `x` of a scope.
pub(super) struct Linear {
    /// How the closures of the loops change.
    pub(super) closures: DMatrix<f64>,
    /// How the first coordinate of each joint of the scope changes (as `x`: a turn times
    /// [`Drag::arm`]).
    pub(super) joints: BTreeMap<usize, RowDVector<f64>>,
}

impl Drag {
    /// Tangent in each coordinate per unit of the independent coordinate `of`.
    fn rates(&self, at: &Pose, of: (usize, usize)) -> Option<Coordinates> {
        let of = crate::ir::MotionRef {
            joint: of.0,
            component: of.1,
        };
        let rates = self.walk.rates(&at.coordinates, of, |c, rates| {
            c.tangent(&self.design, &at.coordinates, rates, None)
                .or(Some((0., false)))
        })?;
        Some(rates.0)
    }

    /// The geometry is differenced along the tangent of the current segment.
    pub(super) fn each_nudged(
        &self,
        at: &Pose,
        unknowns: &Unknowns,
        mut seen: impl FnMut(usize, f64, &[Option<Transform>], Option<&Coordinates>),
    ) {
        let mut q = at.coordinates.clone();
        let mut members = at.members.clone();
        for (k, (&of, reach)) in unknowns.of.iter().zip(&unknowns.reach).enumerate() {
            let both = (&at.members[..], &mut members[..]);
            if self.walk.couplings.is_empty() {
                self.walk
                    .nudged(&self.design, &mut q, (of, reach, FD_STEP), both, |m| {
                        seen(k, FD_STEP, m, None)
                    });
                continue;
            }
            let Some(rates) = self.rates(at, of) else {
                continue;
            };
            let scale = rates.iter().flatten().map(|v| v.abs()).fold(1., f64::max);
            if !scale.is_finite() {
                continue;
            }
            let step = FD_STEP / scale;
            for ((row, base), ds) in q.iter_mut().zip(&at.coordinates).zip(&rates) {
                for ((v, x), d) in row.iter_mut().zip(base).zip(ds) {
                    *v = x + d * step;
                }
            }
            self.walk.sample_edges(&self.design, &q, reach, both, |m| {
                seen(k, step, m, Some(&rates))
            });
        }
    }

    pub(super) fn linear(&self, at: &Pose, unknowns: &Unknowns, joints: &[usize]) -> Linear {
        let n = unknowns.len();
        let mut now = Vec::new();
        // By equation, the cut it is of.
        let mut of_cut = Vec::new();
        for (cut, c) in self.walk.cuts.iter().enumerate() {
            self.walk
                .loop_rows(&self.design, c, &at.coordinates, &at.members, &mut now);
            of_cut.resize(now.len(), cut);
        }
        let of = (&unknowns.of[..], &unknowns.reach[..]);
        let slopes = jacobian(&self.design, &self.walk, &at.coordinates, of, &now);
        let closures = DMatrix::from_fn(now.len(), n, |i, k| {
            let slope = slopes[i * n + k];
            if slope.abs() > ROUNDING && unknowns.loops[k].contains(&of_cut[i]) {
                slope / unknowns.weight[k]
            } else {
                0.0
            }
        });
        let mut out = BTreeMap::new();
        for &j in joints {
            let mut row = RowDVector::zeros(n);
            let m = self.design.motion_ref(j);
            if let Some(k) = unknowns
                .of
                .iter()
                .position(|&of| of == (m.joint, m.component))
            {
                row[k] = 1.0;
            }
            out.insert(j, row);
        }
        let followers: Vec<&Follower> = self
            .followers
            .iter()
            .filter(|f| {
                self.design
                    .motion_slots(f.joint)
                    .any(|s| joints.contains(&s))
            })
            .collect();
        if !followers.is_empty() {
            self.each_nudged(at, unknowns, |k, by, members, rates| {
                for f in &followers {
                    let before = &at.coordinates[f.joint];
                    let Some(moved) = self.read(f, members, Some(before)) else {
                        continue;
                    };
                    for (s, (v, value)) in self
                        .design
                        .motion_slots(f.joint)
                        .zip(moved.iter().zip(before))
                    {
                        if let Some(row) = out.get_mut(&s) {
                            let m = self.design.motion_ref(s);
                            if unknowns.of.contains(&(m.joint, m.component)) {
                                continue;
                            }
                            let change = rates
                                .filter(|_| self.walk.coupling(m).is_some())
                                .and_then(|r| m.get(r))
                                .copied()
                                .unwrap_or((v - value) / by);
                            let slope = change * self.weight(s);
                            if slope.abs() > ROUNDING {
                                row[k] = slope / unknowns.weight[k];
                            }
                        }
                    }
                }
            });
        }
        Linear {
            closures,
            joints: out,
        }
    }

    /// The equations that joints of one parameter keep one value.
    pub(super) fn alike(&self, linear: &Linear) -> Vec<RowDVector<f64>> {
        let mut out = Vec::new();
        for joints in &self.shared {
            let rows: Vec<_> = joints.iter().filter_map(|j| linear.joints.get(j)).collect();
            out.extend(rows.windows(2).map(|pair| pair[1] - pair[0]));
        }
        out
    }

    /// One step from `at` towards the goal; else the joints that hold it back.
    pub(super) fn step(
        &self,
        at: &Pose,
        scope: &Scope,
        goal: &Goal,
    ) -> Result<(Pose, Vec<usize>), Vec<usize>> {
        let n = scope.unknowns.len();
        let linear = self.linear(at, &scope.unknowns, &scope.joints);
        let mut h = DMatrix::from_diagonal(&DVector::from_column_slice(&scope.unknowns.cost));
        let mut equal: Vec<_> = linear.closures.row_iter().map(|r| r.into_owned()).collect();
        equal.extend(self.alike(&linear));
        let g = match goal {
            Goal::Point(grab, sight) => {
                let slope = self.point_slope(at, &scope.unknowns, grab);
                let along = Vector3::from(sight.direction).normalize();
                let on_screen =
                    Matrix3::identity() - along * along.transpose() * (1.0 - DEPTH_COST);
                h += slope.transpose() * on_screen * &slope;
                let aside = aside(grab, sight, &at.members).ok_or_else(Vec::new)?;
                slope.transpose() * aside
            }
            Goal::Value { row, value } => {
                for other in self.rows.iter().filter(|r| r.joint != row.joint) {
                    equal.extend(linear.joints.get(&other.joint).cloned());
                }
                let slope = &linear.joints[&row.joint];
                h += slope.transpose() * slope;
                let now = super::at(&at.coordinates, row.joint);
                slope.transpose() * ((now - value) * self.weight(row.joint))
            }
        };
        let equal = independent(equal);

        let limit = STEP_LIMIT * self.arm;
        let mut between = Vec::new();
        for k in 0..n {
            let mut row = RowDVector::zeros(n);
            row[k] = 1.0;
            between.push(Between {
                row,
                low: -limit,
                high: limit,
                joint: None,
            });
        }
        for &j in &scope.joints {
            if let Some((low, high)) = self.range(j) {
                let (now, w) = (super::at(&at.coordinates, j), self.weight(j));
                between.push(Between {
                    row: linear.joints[&j].clone(),
                    low: (low - now) * w,
                    high: (high - now) * w,
                    joint: Some(j),
                });
            }
        }
        let Ok((mut x, by)) = least(&h, &g, &equal, &between) else {
            return Err(Vec::new());
        };
        // What nothing pulls at stands still, to the last digit.
        for k in 0..n {
            if g[k] == 0.0 && h.column(k).sum() == h[(k, k)] && equal.iter().all(|r| r[k] == 0.0) {
                x[k] = 0.0;
            }
        }

        let before = goal.left(at);
        let mut part = 1.0;
        for _ in 0..HALVINGS {
            let mut x = &x * part;
            let inverted = match goal {
                Goal::Point(grab, sight) => {
                    self.pull_followers(at, scope, grab, sight, part, &mut x)
                }
                Goal::Value { .. } => Vec::new(),
            };
            if x.amax() < STILL
                && (self.design.couples.is_empty()
                    || linear
                        .joints
                        .values()
                        .all(|row| (row * &x)[0].abs() < STILL))
            {
                return Err(by);
            }
            let mut held = self.held(at, scope, goal, &linear, &x);
            for follower in inverted {
                held.remove(&follower);
            }
            if let Some(pose) = self.closed(at, scope, &x, held) {
                if goal.left(&pose) < before {
                    return Ok((pose, by));
                }
            }
            part /= 2.0;
        }
        Err(by)
    }

    fn pull_followers(
        &self,
        at: &Pose,
        scope: &Scope,
        grab: &Grab,
        sight: &Sight,
        part: f64,
        x: &mut DVector<f64>,
    ) -> Vec<usize> {
        let mut inverted = Vec::new();
        for (index, c) in self.walk.couplings.iter().enumerate() {
            let Some((i, m)) = c.prescribed else {
                continue;
            };
            let law = &self.design.couples[i].law;
            let from = at.coordinates[m.joint][m.component];
            let tangent = law.local_derivative(from, false);
            if !matches!(law, crate::mechanism::couple::Law::Formula(_))
                && !matches!(tangent, Some((_, true)))
            {
                continue;
            }
            inverted.push(c.follower.slot(&self.design));
            let Some(k) = scope
                .unknowns
                .of
                .iter()
                .position(|&jc| jc == (m.joint, m.component))
            else {
                continue;
            };
            if !self
                .walk
                .reach(c.follower.joint)
                .edges
                .iter()
                .any(|&e| self.walk.tree[e].child == grab.member)
            {
                continue;
            }
            let w = scope.unknowns.weight[k];
            let step = x[k] / w;
            let delta = || {
                let limit = STEP_LIMIT * self.arm;
                let reach = (limit / w).max(2. * step.abs());
                let range = self
                    .range(m.slot(&self.design))
                    .unwrap_or((from - reach, from + reach));
                let requested =
                    if let Some((slope, false)) = tangent.filter(|(s, _)| s.abs() >= ROUNDING) {
                        step * slope
                    } else {
                        let s = law
                            .bounds((from - FD_STEP).max(range.0), (from + FD_STEP).min(range.1))?
                            .slope;
                        if s.lo < 0. && s.hi > 0. {
                            return None;
                        }
                        self.follower_pull(at, grab, sight, index)? * part
                    };
                let goal = law.value(from)? + requested;
                let to = law.inverse(from, goal, range)?;
                Some(((to - from) * w).clamp(-limit, limit))
            };
            x[k] = delta().unwrap_or(0.);
        }
        inverted
    }

    /// Project the pointer onto the follower's own motion at a stationary input.
    fn follower_pull(&self, at: &Pose, grab: &Grab, sight: &Sight, index: usize) -> Option<f64> {
        let residual = aside(grab, sight, &at.members)?;
        let mut q = at.coordinates.clone();
        let m = self.walk.couplings.get(index)?.follower;
        *m.get_mut(&mut q)? += FD_STEP;
        self.walk.couple_from(&self.design, &mut q, index + 1)?;
        let mut members = at.members.clone();
        let mut tangent = None;
        self.walk.sample_edges(
            &self.design,
            &q,
            &self.walk.reach(m.joint),
            (&at.members, &mut members),
            |p| {
                tangent = aside(grab, sight, p).map(|d| (d - residual) / FD_STEP);
            },
        );
        let t = tangent?;
        (t.norm_squared() > ROUNDING * ROUNDING).then(|| -residual.dot(&t) / t.norm_squared())
    }

    /// How the point that is held moves with each unknown.
    pub(super) fn point_slope(&self, at: &Pose, unknowns: &Unknowns, grab: &Grab) -> DMatrix<f64> {
        let mut slope = DMatrix::zeros(3, unknowns.len());
        let place = |members: &[Option<Transform>]| {
            let member = members.get(grab.member).copied().flatten();
            member.map(|m| Vector3::from(m.apply(grab.point)))
        };
        let was = place(&at.members);
        self.each_nudged(at, unknowns, |k, step, members, _| {
            if let (Some(is), Some(was)) = (place(members), was) {
                let moved = (is - was) / step;
                let sure = moved.map(|v| if v.abs() > ROUNDING { v } else { 0.0 });
                slope.set_column(k, &(sure / unknowns.weight[k]));
            }
        });
        slope
    }

    /// The joints that have to stand at one value after the step `x`: at the end of their range
    /// where the step ends there, and for a value every row.
    fn held(
        &self,
        at: &Pose,
        scope: &Scope,
        goal: &Goal,
        linear: &Linear,
        x: &DVector<f64>,
    ) -> BTreeMap<usize, f64> {
        let after =
            |j: usize| super::at(&at.coordinates, j) + (&linear.joints[&j] * x)[0] / self.weight(j);
        let mut held = BTreeMap::new();
        for &j in &scope.joints {
            if let Some((low, high)) = self.range(j) {
                let after = after(j);
                let snap = if self.walk.leads(self.design.motion_ref(j)) {
                    0.0
                } else {
                    AT_END
                };
                if after <= low + snap {
                    held.insert(j, low);
                } else if after >= high - snap {
                    held.insert(j, high);
                }
            }
        }
        if let Goal::Value { row, value } = goal {
            for other in &self.rows {
                if scope.joints.contains(&other.joint) && other.joint != row.joint {
                    let now = super::at(&at.coordinates, other.joint);
                    held.extend(
                        other
                            .joints
                            .iter()
                            .map(|&j| (j, self.beside(other.joint, now, j))),
                    );
                }
            }
            // What the other costs left of the way is gone too, unless a limit ended the step.
            let (after, now) = (after(row.joint), super::at(&at.coordinates, row.joint));
            let near = (after - value).abs() <= 0.1 * (now - value).abs();
            let to = if near { *value } else { after };
            for &j in &row.joints {
                held.entry(j).or_insert(self.beside(row.joint, to, j));
            }
        }
        held
    }

    /// The pose `x` further than `at`, with every loop closed again, the `held` joints at their
    /// values, joints of one parameter at one value and every joint in its range.
    pub(super) fn closed(
        &self,
        at: &Pose,
        scope: &Scope,
        x: &DVector<f64>,
        mut held: BTreeMap<usize, f64>,
    ) -> Option<Pose> {
        let mut q = at.coordinates.clone();
        for (k, &(j, c)) in scope.unknowns.of.iter().enumerate() {
            q[j][c] += x[k] / scope.unknowns.weight[k];
        }
        let shared: Vec<&Vec<usize>> = (self.shared.iter())
            .filter(|joints| joints.iter().any(|j| scope.joints.contains(j)))
            .collect();
        // What came out past the end of a range is put at the end, and what a parameter shares at
        // one value. Each only makes more joints held.
        for _ in 0..3 {
            let pose = self.with_loops_closed(&q, at, scope, &held)?;
            let known = held.len();
            for &j in &scope.joints {
                if let Some((low, high)) = self.range(j) {
                    let now = super::at(&pose.coordinates, j);
                    if now < low - RANGE_SLACK || now > high + RANGE_SLACK {
                        held.entry(j).or_insert(now.clamp(low, high));
                    }
                }
            }
            for joints in &shared {
                let one = joints.iter().find_map(|&j| Some((j, *held.get(&j)?)));
                let (of, one) = one.unwrap_or((joints[0], super::at(&pose.coordinates, joints[0])));
                for &j in *joints {
                    held.entry(j).or_insert(self.beside(of, one, j));
                }
            }
            if held.len() == known {
                let kept = |(&j, &v): (&usize, &f64)| {
                    (super::at(&pose.coordinates, j) - v).abs() <= RANGE_SLACK && self.inside(j, v)
                };
                return held.iter().all(kept).then_some(pose);
            }
            q = pose.coordinates;
        }
        None
    }

    pub(super) fn inside(&self, joint: usize, value: f64) -> bool {
        (self.range(joint))
            .is_none_or(|(low, high)| (low - RANGE_SLACK..=high + RANGE_SLACK).contains(&value))
    }

    /// The compiler's own solver from `q`, with the `held` joints as its drivers.
    pub(super) fn with_loops_closed(
        &self,
        q: &Coordinates,
        near: &Pose,
        scope: &Scope,
        held: &BTreeMap<usize, f64>,
    ) -> Option<Pose> {
        let mut q = q.clone();
        let mut walk = std::borrow::Cow::Borrowed(&self.walk);
        for (&j, &v) in held {
            let m = self.design.motion_ref(j);
            super::set_at(&mut q, j, v);
            if let Some(cut) = self.walk.cuts.iter().position(|c| c.joint == Some(m.joint)) {
                *walk.to_mut().cuts[cut].at.get_mut(m.component)? = Some(v);
            }
        }
        if !scope.cuts.is_empty() {
            let free = scope.unknowns.only(|k| {
                let (joint, component) = scope.unknowns.of[k];
                let held = held
                    .contains_key(&crate::ir::MotionRef { joint, component }.slot(&self.design));
                !held && !scope.unknowns.loops[k].is_empty()
            });
            let of = (&free.of[..], &free.reach[..]);
            levenberg_marquardt(&self.design, &walk, &mut q, of, CLOSING_ITERATIONS);
            let open = self.how_open(&q);
            if (scope.cuts.iter())
                .any(|&c| !matches!(open[c].partial_cmp(&self.open[c]), Some(o) if o.is_le()))
            {
                return None;
            }
        }
        let mut pose = self.pose(q, Some(&near.coordinates))?;
        for (&j, &v) in held {
            // A follower was read back from its frames: the same number but for the last digits.
            let m = self.design.motion_ref(j);
            let read = &mut pose.coordinates[m.joint][m.component];
            if (*read - v).abs() <= RANGE_SLACK {
                *read = v;
            }
        }
        let placed = pose.members.iter().flatten().all(Transform::is_finite);
        placed.then_some(pose)
    }
}

/// `low <= row · x <= high`; `joint` when that is its range and not only the step limit.
struct Between {
    row: RowDVector<f64>,
    low: f64,
    high: f64,
    joint: Option<usize>,
}

/// The least of `½ xᵀ·h·x + g·x` with `equal · x = 0` and every `between`. Also the joints whose
/// range holds the solution back.
fn least(
    h: &DMatrix<f64>,
    g: &DVector<f64>,
    equal: &[RowDVector<f64>],
    between: &[Between],
) -> Result<(DVector<f64>, Vec<usize>), SolverStatus> {
    let n = h.ncols();
    let entries = |of: &mut dyn Iterator<Item = (usize, usize, f64)>, rows: usize| {
        let (mut i, mut j, mut v) = (Vec::new(), Vec::new(), Vec::new());
        for (row, column, value) in of.filter(|(_, _, value)| *value != 0.0) {
            i.push(row);
            j.push(column);
            v.push(value);
        }
        CscMatrix::new_from_triplets(rows, n, i, j, v)
    };
    let upper = (0..n).flat_map(|c| (0..=c).map(move |r| (r, c)));
    let p = entries(&mut upper.map(|(r, c)| (r, c, h[(r, c)])), n);

    let mut rows: Vec<RowDVector<f64>> = equal.to_vec();
    let mut limits = vec![0.0; equal.len()];
    for b in between {
        rows.push(b.row.clone());
        limits.push(b.high);
        rows.push(-&b.row);
        limits.push(-b.low);
    }
    let filled = (rows.iter().enumerate())
        .flat_map(|(i, row)| row.iter().enumerate().map(move |(k, v)| (i, k, *v)));
    let a = entries(&mut filled.collect::<Vec<_>>().into_iter(), rows.len());
    let cones = [
        ZeroConeT(equal.len()),
        NonnegativeConeT(rows.len() - equal.len()),
    ];
    let settings = DefaultSettings {
        // It would print to stdout, where a child process answers.
        verbose: false,
        // No time limit: a clock would make answers differ. This is far more than it takes.
        max_iter: 50,
        max_threads: 1,
        ..DefaultSettings::default()
    };
    let mut solver = DefaultSolver::new(&p, g.as_slice(), &a, &limits, &cones, settings)
        .map_err(|_| SolverStatus::Unsolved)?;
    solver.solve();
    let found = &solver.solution;
    if !matches!(
        found.status,
        SolverStatus::Solved | SolverStatus::AlmostSolved
    ) {
        return Err(found.status);
    }
    // A limit pushes back only where the solution lies on it.
    let push = &found.z[equal.len()..];
    let most = push.iter().fold(0.0, |m: f64, z| m.max(*z));
    let mut by: Vec<usize> = (between.iter().zip(push.chunks(2)))
        .filter(|(_, z)| most > 0.0 && z.iter().any(|z| *z > 1e-3 * most))
        .filter_map(|(b, _)| b.joint)
        .collect();
    by.dedup();
    Ok((DVector::from_column_slice(&found.x), by))
}

/// Rows of which none follows from the others, with the same solutions. Three guides of one
/// carriage give the same equations three times, but for the rounding, and that would hold the
/// carriage fast.
fn independent(rows: Vec<RowDVector<f64>>) -> Vec<RowDVector<f64>> {
    if rows.is_empty() {
        return rows;
    }
    let found = DMatrix::from_rows(&rows).transpose().col_piv_qr();
    let r = found.r();
    let size = |k: usize| r[(k, k)].abs();
    let count = (0..r.nrows().min(r.ncols()))
        .take_while(|&k| size(k) > DEPENDENT * size(0))
        .count();
    let mut order = RowDVector::from_fn(rows.len(), |_, k| k as f64);
    found.p().permute_columns(&mut order);
    let mut kept: Vec<usize> = order.iter().take(count).map(|k| *k as usize).collect();
    kept.sort_unstable();
    kept.into_iter().map(|k| rows[k].clone()).collect()
}
