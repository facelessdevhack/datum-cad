//! The joints of a machine as chains of rigid motions with a radius, and what each coordinate moves.

use super::number::{dot, up, Num, Rigid};
use super::{Why, SIZE};
use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::{Design, MechKind};
use crate::mechanism::{near_range, EdgeMotion, FastWalk};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

/// Rotation rows count as on this arm (mm), as in datum's solver.
pub(super) const ARM_MM: f64 = 10.0;
/// Axes this near to each other (mm, rad) count as one line that a body can spin about.
const ONE_LINE: (f64, f64) = (1e-10, 1e-13);

/// How far past its range a joint counts as inside (mm, rad), as for `E0777`.
pub(super) const ON_RANGE: f64 = 1e-7;

/// The one way a coordinate moves the frame behind it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    /// Along axis 0, 1 or 2.
    Along(usize),
    /// About axis 2.
    About,
}

/// Where a coordinate gets its value from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Source {
    /// The unknown of this index.
    Unknown(usize),
    /// A driven joint: [`Machine::drives`] of this index.
    Drive(usize),
    /// A joint nothing holds; it may stand anywhere up to this far from 0.
    Free { joint: usize, up_to: f64 },
}

#[derive(Clone, Debug)]
struct Link {
    before: Rigid,
    way: Motion,
    sign: f64,
    source: Source,
}

/// `before₀·move₀·before₁·move₁·…·last`.
#[derive(Clone, Debug)]
pub(super) struct Chain {
    links: Vec<Link>,
    last: Rigid,
}

/// How one coordinate of a chain moves its end: `d(end)/d(coordinate)`.
pub(super) struct Rate {
    pub(super) source: Source,
    pub(super) d: Rigid,
    /// The turn axis as the end sees it (zero for a travel).
    pub(super) turn: [Num; 3],
}

impl Chain {
    fn new() -> Chain {
        Chain {
            links: Vec::new(),
            last: Rigid::STILL,
        }
    }

    fn fixed(&mut self, r: &Rigid) {
        self.last = self.last.then(r);
    }

    fn moving(&mut self, way: Motion, sign: f64, source: Source) {
        let before = std::mem::replace(&mut self.last, Rigid::STILL);
        self.links.push(Link {
            before,
            way,
            sign,
            source,
        });
    }

    /// All its lengths one behind the other.
    fn reach(&self) -> f64 {
        let arm = |r: &Rigid| r.0.iter().map(|row| row[3].size()).sum::<f64>();
        let link = |l: &Link| match l.way {
            Motion::Along(_) => arm(&l.before) + SIZE.0,
            Motion::About => arm(&l.before),
        };
        self.links.iter().map(link).sum::<f64>() + arm(&self.last)
    }

    /// The end of the chain with each coordinate at `at(source)`, and its rates.
    pub(super) fn end(&self, at: impl Fn(Source) -> Num) -> (Rigid, Vec<Rate>) {
        let mut a = Rigid::STILL;
        let mut heads = Vec::with_capacity(self.links.len());
        for l in &self.links {
            a = a.then(&l.before);
            let q = at(l.source) * Num::exact(l.sign);
            match l.way {
                Motion::Along(k) => {
                    for row in &mut a.0 {
                        row[3] = row[3] + row[k] * q;
                    }
                }
                Motion::About => {
                    let (s, c) = q.sin_cos();
                    for row in &mut a.0 {
                        let [x, y, ..] = *row;
                        row[0] = dot([(x, c), (y, s)]);
                        row[1] = dot([(y, c), (x, -s)]);
                    }
                }
            }
            heads.push((a, q));
        }
        let end = a.then(&self.last);
        let mut rates = Vec::with_capacity(self.links.len());
        let mut b = self.last;
        for (l, (a, q)) in self.links.iter().zip(&heads).rev() {
            let sign = Num::exact(l.sign);
            let mut d = Rigid([[Num::ZERO; 4]; 3]);
            let mut turn = [Num::ZERO; 3];
            match l.way {
                Motion::Along(k) => {
                    for (to, row) in d.0.iter_mut().zip(&a.0) {
                        to[3] = row[k] * sign;
                    }
                    b.0[k][3] = b.0[k][3] + *q;
                }
                Motion::About => {
                    // d(turn about z) = turn · [z]×, and [z]×·b = (−b₁, b₀, 0) by rows.
                    for (to, row) in d.0.iter_mut().zip(&a.0) {
                        for (j, to) in to.iter_mut().enumerate() {
                            *to = dot([(row[1], b.0[0][j]), (row[0], -b.0[1][j])]) * sign;
                        }
                    }
                    turn = [0, 1, 2].map(|j| b.0[2][j] * sign);
                    let (s, c) = q.sin_cos();
                    for j in 0..4 {
                        let (x, y) = (b.0[0][j], b.0[1][j]);
                        b.0[0][j] = dot([(x, c), (y, -s)]);
                        b.0[1][j] = dot([(x, s), (y, c)]);
                    }
                }
            }
            rates.push(Rate {
                source: l.source,
                d,
                turn,
            });
            b = l.before.then(&b);
        }
        (end, rates)
    }
}

/// What must be zero for a chain to end where it starts: the shift, and the turn on [`ARM_MM`].
fn gap(m: &Rigid) -> [Num; 6] {
    let half = Num::exact(ARM_MM / 2.0);
    let r = &m.0;
    [
        r[0][3],
        r[1][3],
        r[2][3],
        (r[2][1] - r[1][2]) * half,
        (r[0][2] - r[2][0]) * half,
        (r[1][0] - r[0][1]) * half,
    ]
}

/// `t` as a rigid motion, its shift within [`SIZE`].
fn frame(t: &Transform) -> Result<Rigid, Why> {
    if t.trans.iter().any(|x| x.abs() > SIZE.0) {
        return Err(Why::Beyond);
    }
    Rigid::of(t).ok_or(Why::NoFrame)
}

/// A driven joint's coordinate as the way's own coordinate `t` goes on: `from + per·t`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Drive {
    pub(super) joint: usize,
    pub(super) from: f64,
    pub(super) per: f64,
}

/// A coordinate the loops decide.
#[derive(Clone, Copy, Debug)]
pub(super) struct Unknown {
    pub(super) joint: usize,
    way: Motion,
    /// `None` also for a pivot with room for a full turn: it is never past that.
    range: Option<(f64, f64)>,
}

/// Loops by their cut, each with its joints.
type Rings = Vec<(usize, BTreeSet<usize>)>;

/// The loops of a machine that its drives have a part in, and the coordinates in them.
pub(super) struct Machine<'a> {
    design: &'a Design,
    walk: FastWalk,
    parent: Vec<Option<usize>>,
    unknowns: Vec<Unknown>,
    first: BTreeMap<usize, usize>,
    /// The bodies that can spin on their own, each with its joints, and the joints that stand at 0
    /// for them.
    spinners: Vec<Vec<usize>>,
    spun: BTreeSet<usize>,
    body: Vec<usize>,
    pub(super) drives: Vec<Drive>,
    loops: Vec<(usize, Chain)>,
    /// What the gaps leave out: how far the spins that were given away move them.
    pub(super) hidden: f64,
}

/// The coordinates of a joint kind in the order they move, `None` for one with no straight or round
/// way of its own. A `slide` is round: it can turn.
fn ways(kind: MechKind) -> Option<&'static [Motion]> {
    match kind {
        MechKind::Pivot => Some(&[Motion::About]),
        MechKind::Slide => Some(&[Motion::Along(2), Motion::About]),
        MechKind::Rail => Some(&[Motion::Along(2)]),
        MechKind::Rest => Some(&[Motion::Along(0), Motion::Along(1), Motion::About]),
        MechKind::Flexure { .. } | MechKind::PathRail { .. } => None,
    }
}

fn root(of: &mut [usize], mut m: usize) -> usize {
    while of[m] != m {
        of[m] = of[of[m]];
        m = of[m];
    }
    m
}

impl<'a> Machine<'a> {
    /// `drives` are held or moved; every other joint in a loop goes where the loops put it.
    pub(super) fn new(
        design: &'a Design,
        graph: &AssemblyGraph,
        drives: Vec<Drive>,
    ) -> Result<Machine<'a>, Why> {
        let kind = |j: usize| design.mech_joints.get(j).map(|s| s.kind);
        let moves = |k: MechKind| ways(k).is_some() && k != MechKind::Rest;
        if let Some(d) = drives.iter().find(|d| !kind(d.joint).is_some_and(moves)) {
            return Err(Why::Untreated(d.joint));
        }
        let modeled = crate::mechanism::full_coords(design, &[]);
        let zero: Vec<Vec<f64>> = modeled.iter().map(|q| vec![0.0; q.len()]).collect();
        let walk = FastWalk::build(design, graph, &zero);
        let mut parent = vec![None; graph.len()];
        for (k, e) in walk.tree.iter().enumerate() {
            parent[e.child] = Some(k);
        }
        let mut m = Machine {
            design,
            parent,
            unknowns: Vec::new(),
            first: BTreeMap::new(),
            spinners: Vec::new(),
            spun: BTreeSet::new(),
            body: (0..graph.len()).collect(),
            drives,
            loops: Vec::new(),
            hidden: 0.0,
            walk,
        };
        for e in &m.walk.tree {
            if matches!(e.motion, EdgeMotion::Fixed(_)) {
                let (a, b) = (root(&mut m.body, e.parent), root(&mut m.body, e.child));
                m.body[b] = a;
            }
        }
        for k in 0..graph.len() {
            m.body[k] = root(&mut m.body, k);
        }
        // The others move on their own.
        let near = m.drives.iter().map(|d| d.joint).collect();
        let (cuts, _) = m.linked(near)?;
        m.give_away_spins(&cuts, &zero);
        for &(c, ref joints) in &cuts {
            for &j in joints {
                if m.settled(j) || m.first.contains_key(&j) {
                    continue;
                }
                m.first.insert(j, m.unknowns.len());
                let spec = &design.mech_joints[j];
                for (k, &way) in ways(spec.kind).ok_or(Why::Untreated(j))?.iter().enumerate() {
                    if (k == 0 && m.driven(j)) || (way == Motion::About && m.spun.contains(&j)) {
                        continue;
                    }
                    let range = spec.range.filter(|_| k == 0);
                    if range.is_some_and(|(lo, hi)| !(m.fits(j, lo) && m.fits(j, hi))) {
                        return Err(Why::Beyond);
                    }
                    let full = |r: &(f64, f64)| way == Motion::About && r.1 - r.0 >= TAU - ON_RANGE;
                    let range = range.filter(|r| !full(r));
                    m.unknowns.push(Unknown {
                        joint: j,
                        way,
                        range,
                    });
                }
            }
            let cut = &m.walk.cuts[c];
            let mut chain = Chain::new();
            match cut.joint {
                Some(j) => m.joint(&mut chain, j, false, false)?,
                None => {
                    let conn = &design.connectors[cut.connector];
                    let twist = crate::assembly::located_twist(design, conn, &[]);
                    chain.fixed(&frame(&twist)?.inverse());
                }
            }
            chain.fixed(&frame(&cut.f_a)?.inverse());
            m.route(&mut chain, cut.member_a, cut.member_b, &BTreeSet::new())?;
            chain.fixed(&frame(&cut.f_b)?);
            m.hidden = m.hidden.max(m.slip(&chain).0 + m.slip(&chain).1 * ARM_MM);
            m.loops.push((cut.connector, chain));
        }
        Ok(m)
    }

    /// The loops with joints that hang together with those of `near` by joints they share, by their
    /// cut, and all joints in them, `near` included.
    fn linked(&self, mut near: BTreeSet<usize>) -> Result<(Rings, BTreeSet<usize>), Why> {
        let mut left = Vec::new();
        for (c, cut) in self.walk.cuts.iter().enumerate() {
            let mut joints = self.joints_between(cut.member_a, cut.member_b)?;
            joints.extend(cut.joint);
            left.push((c, joints));
        }
        let mut out: Rings = Vec::new();
        loop {
            for c in &self.walk.couplings {
                if near.contains(&c.pivot) || near.contains(&c.rail) {
                    near.extend([c.pivot, c.rail]);
                }
            }
            let Some(i) = left.iter().position(|(_, of)| !of.is_disjoint(&near)) else {
                break;
            };
            let ring = left.remove(i);
            near.extend(&ring.1);
            out.push(ring);
        }
        out.sort_by_key(|(c, _)| *c);
        Ok((out, near))
    }

    /// The joints on the way from one member to another, and all that can have a say in where
    /// those stand.
    pub(super) fn reach(&self, a: usize, b: usize) -> Result<[BTreeSet<usize>; 2], Why> {
        let on_the_way = self.joints_between(a, b)?;
        let (_, all) = self.linked(on_the_way.clone())?;
        Ok([on_the_way, all])
    }

    /// Whether a value of joint `j` is within [`SIZE`].
    pub(super) fn fits(&self, j: usize, x: f64) -> bool {
        x.abs() <= if self.turns(j) { SIZE.1 } else { SIZE.0 }
    }

    pub(super) fn turns(&self, j: usize) -> bool {
        self.kind(j).is_some_and(MechKind::is_angular)
    }

    /// Whether all coordinates are.
    pub(super) fn within(&self, z: &[f64]) -> bool {
        let most = |u: &Unknown| {
            if u.way == Motion::About {
                SIZE.1
            } else {
                SIZE.0
            }
        };
        self.unknowns.iter().zip(z).all(|(u, x)| x.abs() <= most(u))
    }

    /// How far (mm, rad) the end of a chain is off by the spins that were given away: a body turned
    /// back about one of its axes instead of another is off by twice what lies between the two.
    pub(super) fn slip(&self, chain: &Chain) -> (f64, f64) {
        let n = self.spinners.len() as f64;
        let turn = 3.0 * ONE_LINE.1;
        (up(n * (3.0 * ONE_LINE.0 + turn * chain.reach())), n * turn)
    }

    fn kind(&self, j: usize) -> Option<MechKind> {
        self.design.mech_joints.get(j).map(|s| s.kind)
    }

    fn driven(&self, j: usize) -> bool {
        self.drives.iter().any(|d| d.joint == j)
    }

    /// Whether a drive leaves nothing open at joint `j`: a round `slide` can still turn.
    fn settled(&self, j: usize) -> bool {
        self.driven(j) && self.kind(j) != Some(MechKind::Slide)
    }

    /// The tree edges from `a` up to where the ways meet and down to `b`, `true` going down.
    fn edges(&self, a: usize, b: usize) -> Result<Vec<(usize, bool)>, Why> {
        let up = |mut m: usize| {
            let mut out = Vec::new();
            while let Some(Some(e)) = self.parent.get(m) {
                out.push(*e);
                m = self.walk.tree[*e].parent;
            }
            (out, m)
        };
        let ((mut from, r), (mut to, s)) = (up(a), up(b));
        if r != s {
            return Err(Why::Apart);
        }
        while from.last().is_some() && from.last() == to.last() {
            from.pop();
            to.pop();
        }
        let down = to.into_iter().rev().map(|e| (e, true));
        Ok(from.into_iter().map(|e| (e, false)).chain(down).collect())
    }

    fn joints_between(&self, a: usize, b: usize) -> Result<BTreeSet<usize>, Why> {
        let joint = |(e, _): (usize, bool)| match self.walk.tree[e].motion {
            EdgeMotion::Joint { joint, .. } => Some(joint),
            EdgeMotion::Fixed(_) => None,
        };
        Ok(self.edges(a, b)?.into_iter().filter_map(joint).collect())
    }

    /// A body whose joints in the loops all turn about one line, undriven and without a range, can
    /// spin about that line and nothing else moves: a pin between two bars. Its spin adds to one
    /// joint what it takes from the others, so one of them can stand at 0 without losing a pose.
    /// The joints put to 0 must not close a ring, nor join two bodies that cannot spin: then each
    /// can be brought to 0, one body after the other.
    fn give_away_spins(&mut self, cuts: &[(usize, BTreeSet<usize>)], zero: &[Vec<f64>]) {
        let placed = self.walk.place(self.design, zero);
        let mut sides: BTreeMap<usize, Vec<(usize, Transform)>> = BTreeMap::new();
        let mut ends: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        let mut meet = |j: usize, sites: [(usize, Transform); 2]| {
            if !cuts.iter().any(|(_, joints)| joints.contains(&j)) {
                return;
            }
            ends.insert(j, (self.body[sites[0].0], self.body[sites[1].0]));
            for (m, frame) in sites {
                if let Some(Some(p)) = placed.get(m) {
                    let side = sides.entry(self.body[m]).or_default();
                    side.push((j, p.compose(&frame)));
                }
            }
        };
        for e in &self.walk.tree {
            if let EdgeMotion::Joint {
                joint,
                f_from,
                f_to,
                ..
            } = e.motion
            {
                meet(joint, [(e.parent, f_from), (e.child, f_to)]);
            }
        }
        for (c, _) in cuts {
            let cut = &self.walk.cuts[*c];
            if let Some(j) = cut.joint {
                meet(j, [(cut.member_a, cut.f_a), (cut.member_b, cut.f_b)]);
            }
        }
        let spins = |j: usize| {
            let turns = matches!(self.kind(j), Some(MechKind::Pivot | MechKind::Slide));
            let ranged =
                self.kind(j) == Some(MechKind::Pivot) && self.design.mech_joints[j].range.is_some();
            turns && !ranged && !self.driven(j)
        };
        let one_line = |side: &[(usize, Transform)]| {
            let near = |e: &Transform, f: &Transform| {
                let r = e.inverse().compose(f);
                let off = r.trans[0].abs().max(r.trans[1].abs());
                off <= ONE_LINE.0 && r.rot[0][2].abs().max(r.rot[1][2].abs()) <= ONE_LINE.1
            };
            (side.iter()).all(|(_, e)| side.iter().all(|(_, f)| near(e, f)))
        };
        let mut group: Vec<usize> = (0..self.body.len()).collect();
        let mut still = vec![true; self.body.len()];
        let spinners: Vec<usize> = sides
            .iter()
            .filter(|(_, s)| s.len() > 1 && s.iter().all(|(j, _)| spins(*j)) && one_line(s))
            .map(|(b, _)| *b)
            .collect();
        for &b in &spinners {
            still[b] = false;
        }
        for b in spinners {
            let joints = sides[&b].iter().map(|(j, _)| *j).collect();
            self.spinners.push(joints);
            for (j, _) in &sides[&b] {
                let (a, c) = ends[j];
                let (a, c) = (root(&mut group, a), root(&mut group, c));
                if !self.spun.contains(j) && a != c && !(still[a] && still[c]) {
                    group[c] = a;
                    still[a] |= still[c];
                    self.spun.insert(*j);
                    break;
                }
            }
        }
    }

    /// Append joint `j`, its first side first where `forward`. `loose`: a body beside it spins.
    fn joint(&self, chain: &mut Chain, j: usize, forward: bool, loose: bool) -> Result<(), Why> {
        let kind = self.kind(j).ok_or(Why::Untreated(j))?;
        let list = ways(kind).ok_or(Why::Untreated(j))?;
        if let Some(c) = self.walk.couplings.iter().find(|c| c.pivot == j) {
            return Err(Why::Untreated(c.rail));
        }
        let drive = self.drives.iter().position(|d| d.joint == j);
        let mut next = self.first.get(&j).copied();
        let mut moves = Vec::new();
        for (k, &way) in list.iter().enumerate() {
            let source = match (drive.filter(|_| k == 0), &mut next) {
                (Some(d), _) => Source::Drive(d),
                (None, Some(_)) if way == Motion::About && self.spun.contains(&j) => continue,
                (None, Some(i)) => {
                    *i += 1;
                    Source::Unknown(*i - 1)
                }
                (None, None) => {
                    let range = self.design.mech_joints[j].range.filter(|_| k == 0);
                    let full = match way {
                        Motion::About => PI,
                        Motion::Along(_) => f64::INFINITY,
                    };
                    let up_to = range.map_or(full, |(lo, hi)| lo.abs().max(hi.abs()));
                    Source::Free { joint: j, up_to }
                }
            };
            moves.push((way, source));
        }
        if loose {
            moves.push((
                Motion::About,
                Source::Free {
                    joint: j,
                    up_to: PI,
                },
            ));
        }
        if !forward {
            moves.reverse();
        }
        let sign = if forward { 1.0 } else { -1.0 };
        for (way, source) in moves {
            chain.moving(way, sign, source);
        }
        Ok(())
    }

    fn route(
        &self,
        chain: &mut Chain,
        a: usize,
        b: usize,
        loose: &BTreeSet<usize>,
    ) -> Result<(), Why> {
        for (e, down) in self.edges(a, b)? {
            match &self.walk.tree[e].motion {
                EdgeMotion::Fixed(t) => {
                    let t = frame(t)?;
                    chain.fixed(&if down { t } else { t.inverse() });
                }
                EdgeMotion::Joint {
                    joint,
                    from_is_a,
                    f_from,
                    f_to,
                } => {
                    let (f, g) = if down { (f_from, f_to) } else { (f_to, f_from) };
                    chain.fixed(&frame(f)?);
                    self.joint(chain, *joint, *from_is_a == down, loose.contains(joint))?;
                    chain.fixed(&frame(g)?.inverse());
                }
            }
        }
        Ok(())
    }

    /// From the frame `a` on one member to the frame `b` on another. A spinning body that the way
    /// goes through by two of its joints moves nothing behind it: what it adds to one it takes from
    /// the other. With one of them alone its spin is a free coordinate.
    pub(super) fn between(&self, a: &super::Place, b: &super::Place) -> Result<Chain, Why> {
        let on_the_way = self.joints_between(a.member, b.member)?;
        let mut loose = BTreeSet::new();
        for joints in &self.spinners {
            let mut met = joints.iter().filter(|j| on_the_way.contains(j));
            if let (Some(&j), None) = (met.next(), met.next()) {
                loose.insert(j);
            }
        }
        let mut chain = Chain::new();
        chain.fixed(&frame(&a.frame)?.inverse());
        self.route(&mut chain, a.member, b.member, &loose)?;
        chain.fixed(&frame(&b.frame)?);
        Ok(chain)
    }

    /// The number of unknowns; the way's own coordinate `t` stands behind them.
    pub(super) fn size(&self) -> usize {
        self.unknowns.len()
    }

    pub(super) fn unknown(&self, i: usize) -> Option<Unknown> {
        self.unknowns.get(i).copied()
    }

    /// The range of unknown `i` in the turn that `x` is in, where datum reads it, with its joint.
    pub(super) fn range(&self, i: usize, x: f64) -> Option<(usize, (f64, f64))> {
        let u = self.unknowns.get(i)?;
        let (lo, hi) = u.range?;
        let turns = x - near_range(&self.design.mech_joints[u.joint], x);
        Some((u.joint, (lo + turns, hi + turns)))
    }

    pub(super) fn equations(&self) -> usize {
        6 * self.loops.len()
    }

    /// Whether a connector is a driven joint.
    pub(super) fn is_driven(&self, connector: usize) -> bool {
        let of = self.design.connectors.get(connector);
        of.and_then(|c| c.kind.mech_joint())
            .is_some_and(|j| self.driven(j))
    }

    /// The connector whose loop equation `row` belongs to.
    pub(super) fn connector(&self, row: usize) -> Option<usize> {
        self.loops.get(row / 6).map(|(c, _)| *c)
    }

    /// The loop that is turned by more than a quarter turn with the coordinates at `z`, or may be:
    /// its crosswise gaps say nothing then. `true`: it is, everywhere.
    pub(super) fn turned(&self, z: &[Num]) -> Option<(usize, bool)> {
        self.loops.iter().find_map(|(c, chain)| {
            let (end, _) = chain.end(|s| self.value(z, s));
            // 1 + 2·cos of the turn.
            let trace = end.0[0][0] + end.0[1][1] + end.0[2][2];
            (trace.low() <= 1.0).then_some((*c, trace.high() < 1.0))
        })
    }

    pub(super) fn value(&self, z: &[Num], s: Source) -> Num {
        match s {
            Source::Unknown(i) => z[i],
            Source::Drive(d) => {
                let d = &self.drives[d];
                Num::exact(d.from) + Num::exact(d.per) * z[self.size()]
            }
            // One without ends moves what is behind it, wherever it stands.
            Source::Free { up_to, .. } if up_to.is_finite() => Num::within(0.0, up_to),
            Source::Free { .. } => Num::ZERO,
        }
    }

    /// Which coordinate of `z` a rate belongs to, and how much of it.
    pub(super) fn column(&self, s: Source) -> Option<(usize, Num)> {
        match s {
            Source::Unknown(i) => Some((i, Num::ONE)),
            Source::Drive(d) => Some((self.size(), Num::exact(self.drives[d].per))),
            Source::Free { .. } => None,
        }
    }

    /// The gaps of the loops at `z` (unknowns, then `t`) and their rates, by rows, one column for
    /// each coordinate of `z`.
    pub(super) fn gaps(&self, z: &[Num]) -> (Vec<Num>, Vec<Num>) {
        let n = self.size() + 1;
        let mut f = Vec::with_capacity(self.equations());
        let mut jac = vec![Num::ZERO; self.equations() * n];
        for (l, (_, chain)) in self.loops.iter().enumerate() {
            let (end, rates) = chain.end(|s| self.value(z, s));
            f.extend(gap(&end));
            for rate in &rates {
                let Some((col, per)) = self.column(rate.source) else {
                    continue;
                };
                for (i, d) in gap(&rate.d).into_iter().enumerate() {
                    let at = &mut jac[(6 * l + i) * n + col];
                    *at = *at + d * per;
                }
            }
        }
        (f, jac)
    }
}
