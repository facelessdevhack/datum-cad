//! The joints of a machine as chains of rigid motions with a radius, and what each coordinate moves.

use super::holds::{one_line, Holds, Open};
use super::number::{dot, up, Num, Rigid};
use super::{Why, SIZE};
use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::{Design, MechKind, MotionRef};
use crate::mechanism::couple::Law;
use crate::mechanism::{near_component, EdgeMotion, FastWalk};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

/// Rotation rows count as on this arm (mm), as in datum's solver.
pub(super) const ARM_MM: f64 = 10.0;
/// Axes this near to each other (mm, rad) count as one line that a body can spin about.
pub(super) const ONE_LINE: (f64, f64) = (1e-10, 1e-13);

/// Two parts drawn this near (mm, sines) are drawn where a connector puts them.
const STILL: f64 = 1e-9;

/// Two places nearer to each other (mm) than this give no direction.
const APART: f64 = 1e-3;

/// How far past its range a joint counts as inside (mm, rad), as for `E0777`.
pub(super) const ON_RANGE: f64 = 1e-7;

use crate::joint_table::Motion;

/// Where a coordinate gets its value from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Source {
    /// The unknown of this index.
    Unknown(usize),
    /// A driven joint: [`Machine::drives`] of this index.
    Drive(usize),
    /// A drive through a sequence of prescribed motions, ending at `motion`.
    Follower { drive: usize, motion: MotionRef },
    /// What nothing holds: it may stand anywhere up to this far from 0. `by` names it.
    Free { by: Why, up_to: f64 },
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
            Motion::About(_) => arm(&l.before),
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
                    let k = k as usize;
                    for row in &mut a.0 {
                        row[3] = row[3] + row[k] * q;
                    }
                }
                Motion::About(k) => {
                    let k = k as usize;
                    let (u, v) = ((k + 1) % 3, (k + 2) % 3);
                    let (s, c) = q.sin_cos();
                    for row in &mut a.0 {
                        let (x, y) = (row[u], row[v]);
                        row[u] = dot([(x, c), (y, s)]);
                        row[v] = dot([(y, c), (x, -s)]);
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
                    let k = k as usize;
                    for (to, row) in d.0.iter_mut().zip(&a.0) {
                        to[3] = row[k] * sign;
                    }
                    b.0[k][3] = b.0[k][3] + *q;
                }
                Motion::About(k) => {
                    let k = k as usize;
                    let (u, v) = ((k + 1) % 3, (k + 2) % 3);
                    for (to, row) in d.0.iter_mut().zip(&a.0) {
                        for (j, to) in to.iter_mut().enumerate() {
                            *to = dot([(row[v], b.0[u][j]), (row[u], -b.0[v][j])]) * sign;
                        }
                    }
                    turn = [0, 1, 2].map(|j| b.0[k][j] * sign);
                    let (s, c) = q.sin_cos();
                    for j in 0..4 {
                        let (x, y) = (b.0[u][j], b.0[v][j]);
                        b.0[u][j] = dot([(x, c), (y, -s)]);
                        b.0[v][j] = dot([(x, s), (y, c)]);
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
    component: usize,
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
    holds: Holds,
    /// The members as drawn.
    placed: Vec<Option<Transform>>,
    pub(super) drives: Vec<Drive>,
    followers: BTreeMap<MotionRef, (usize, usize)>,
    loops: Vec<(usize, Chain)>,
    /// What the gaps leave out: how far the spins that were given away move them.
    pub(super) hidden: f64,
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
        let kind = |slot: usize| {
            design
                .mech_joints
                .get(design.motion_ref(slot).joint)
                .map(|s| s.kind)
        };
        let moves = |k: MechKind| k.table().ways().is_some() && !k.table().support;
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
        let placed = walk.place(design, &zero);
        let direct = |j: usize| drives.iter().position(|d| d.joint == j);
        let mut followers = BTreeMap::new();
        for c in &walk.couplings {
            let Some((i, leader)) = c.prescribed else {
                continue;
            };
            let source = followers
                .get(&leader)
                .map(|&(_, d)| d)
                .or_else(|| direct(leader.slot(design)));
            if let Some(d) = source {
                followers.insert(c.follower, (i, d));
            }
        }
        let driven =
            |j: usize| direct(j).is_some() || followers.contains_key(&design.motion_ref(j));
        let holds = Holds::of(design, graph, &walk, &placed, &driven);
        let mut m = Machine {
            design,
            holds,
            placed,
            parent,
            unknowns: Vec::new(),
            first: BTreeMap::new(),
            spinners: Vec::new(),
            spun: BTreeSet::new(),
            body: (0..graph.len()).collect(),
            drives,
            followers,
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
        let near = m
            .drives
            .iter()
            .map(|d| design.motion_ref(d.joint).joint)
            .collect();
        let (cuts, _) = m.linked(near)?;
        m.give_away_spins(&cuts);
        let mut as_drawn = m.body.clone();
        for &(c, ref joints) in &cuts {
            if m.says_nothing(c, &mut as_drawn) {
                continue;
            }
            for &j in joints {
                if m.settled(j) || m.first.contains_key(&j) {
                    continue;
                }
                m.first.insert(j, m.unknowns.len());
                let spec = &design.mech_joints[j];
                for (k, &way) in spec
                    .kind
                    .table()
                    .ways()
                    .ok_or(Why::Untreated(j))?
                    .iter()
                    .enumerate()
                {
                    let slot = MotionRef {
                        joint: j,
                        component: k,
                    }
                    .slot(design);
                    if m.driven(slot) || (way == Motion::About(2) && m.spun.contains(&j)) {
                        continue;
                    }
                    let range = spec.coordinate(k).range;
                    if range.is_some_and(|(lo, hi)| !(m.fits(slot, lo) && m.fits(slot, hi))) {
                        return Err(Why::Beyond);
                    }
                    let full = |r: &(f64, f64)| way.angular() && r.1 - r.0 >= TAU - ON_RANGE;
                    let range = range.filter(|r| !full(r));
                    m.unknowns.push(Unknown {
                        joint: j,
                        component: k,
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
                    let [a, b] = [cut.member_a, cut.member_b].map(|x| m.holds.group[x]);
                    if a != b && !m.pinned(cut.connector) {
                        return Err(Why::Unheld(cut.connector));
                    }
                    let twist = crate::assembly::located_twist(design, conn, &[]);
                    chain.fixed(&frame(&twist)?.inverse());
                }
            }
            chain.fixed(&frame(&cut.f_a)?.inverse());
            m.route(&mut chain, cut.member_a, cut.member_b, &BTreeSet::new())?;
            chain.fixed(&frame(&cut.f_b)?);
            // How far it is turned would have to be known.
            let open = |l: &Link| match l.source {
                Source::Free { by, .. } => matches!(by, Why::Unheld(_)).then_some(by),
                _ => None,
            };
            if let Some(why) = chain.links.iter().find_map(open) {
                return Err(why);
            }
            m.hidden = m.hidden.max(m.slip(&chain).0 + m.slip(&chain).1 * ARM_MM);
            m.loops.push((cut.connector, chain));
        }
        Ok(m)
    }

    /// Whether the loop of cut `c` only repeats one that is there: a second bolt between two parts
    /// that another one holds as drawn already. `as_drawn`: the bodies with what the loops so far
    /// join in one. (Where the parts are drawn apart there, it is a loop of its own.)
    fn says_nothing(&self, c: usize, as_drawn: &mut [usize]) -> bool {
        let cut = &self.walk.cuts[c];
        let [a, b] = [cut.member_a, cut.member_b];
        if cut.joint.is_some() || self.holds.group[a] != self.holds.group[b] {
            return false;
        }
        let [x, y] = [a, b].map(|m| root(as_drawn, self.body[m]));
        if x != y {
            as_drawn[y] = x;
            return false;
        }
        let at = |m: usize, f: &Transform| Some(self.placed[m]?.compose(f));
        let (Some(e), Some(f)) = (at(a, &cut.f_a), at(b, &cut.f_b)) else {
            return false;
        };
        let conn = &self.design.connectors[cut.connector];
        let twist = crate::assembly::located_twist(self.design, conn, &[]);
        let r = e.compose(&twist).inverse().compose(&f);
        let still = |i: usize, j: usize| (r.rot[i][j] - f64::from(u8::from(i == j))).abs() < STILL;
        r.trans.iter().all(|x| x.abs() < STILL) && (0..9).all(|k| still(k / 3, k % 3))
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
            for c in self.walk.couplings.iter().rev().chain(&self.walk.couplings) {
                let mut train = c.sources().chain([c.follower]).map(|m| m.joint);
                if train.any(|j| near.contains(&j)) {
                    near.extend(c.sources().chain([c.follower]).map(|m| m.joint));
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

    /// All joints that loops tie to joint `j`, itself included.
    pub(super) fn tied(&self, j: usize) -> Result<BTreeSet<usize>, Why> {
        Ok(self
            .linked(BTreeSet::from([self.design.motion_ref(j).joint]))?
            .1)
    }

    /// Whether the connectors give the member a place.
    pub(super) fn stands(&self, m: usize) -> bool {
        self.placed.get(m).is_some_and(Option::is_some)
    }

    /// Whether a value of joint `j` is within [`SIZE`].
    pub(super) fn fits(&self, j: usize, x: f64) -> bool {
        x.abs() <= if self.turns(j) { SIZE.1 } else { SIZE.0 }
    }

    pub(super) fn turns(&self, j: usize) -> bool {
        self.design.motion_angular(j)
    }

    /// Whether all coordinates are.
    pub(super) fn within(&self, z: &[f64]) -> bool {
        let most = |u: &Unknown| {
            if u.way.angular() {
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
        let n = (self.spinners.len() + self.holds.pins.len()) as f64;
        let turn = 3.0 * ONE_LINE.1;
        (up(n * (3.0 * ONE_LINE.0 + turn * chain.reach())), n * turn)
    }

    fn kind(&self, j: usize) -> Option<MechKind> {
        self.design.mech_joints.get(j).map(|s| s.kind)
    }

    fn driven(&self, j: usize) -> bool {
        self.drives.iter().any(|d| d.joint == j)
            || self.followers.contains_key(&self.design.motion_ref(j))
    }

    /// Whether a drive leaves nothing open at joint `j`: a round `slide` can still turn.
    fn settled(&self, j: usize) -> bool {
        self.kind(j).is_some_and(|kind| {
            let t = kind.table();
            !t.spin && !t.support && self.design.motion_slots(j).all(|s| self.driven(s))
        })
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
    fn give_away_spins(&mut self, cuts: &[(usize, BTreeSet<usize>)]) {
        let placed = &self.placed;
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
            let Some(table) = self.kind(j).map(MechKind::table) else {
                return false;
            };
            (table.spin || (table.axial_turn() && self.design.mech_joints[j].range.is_none()))
                && !self.driven(j)
        };
        let one_line = |side: &[(usize, Transform)]| {
            (side.iter()).all(|(_, e)| side.iter().all(|(_, f)| one_line(e, f)))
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
        let table = kind.table();
        let list = table.ways().ok_or(Why::Untreated(j))?;
        let mut next = self.first.get(&j).copied();
        let mut moves = Vec::new();
        for (k, &way) in list.iter().enumerate() {
            let motion = MotionRef {
                joint: j,
                component: k,
            };
            if let Some(&(_, drive)) = self.followers.get(&motion) {
                moves.push((way, Source::Follower { drive, motion }));
                continue;
            }
            if let Some(c) = self.walk.coupling(motion) {
                return Err(Why::Untreated(c.sources().next().map_or(j, |m| m.joint)));
            }
            let drive = self
                .drives
                .iter()
                .position(|d| d.joint == motion.slot(self.design));
            let source = match (drive, &mut next) {
                (Some(d), _) => Source::Drive(d),
                (None, Some(_)) if way == Motion::About(2) && self.spun.contains(&j) => continue,
                (None, Some(i)) => {
                    *i += 1;
                    Source::Unknown(*i - 1)
                }
                (None, None) => {
                    let range = self.design.mech_joints[j].coordinate(k).range;
                    let full = match way {
                        Motion::About(_) => PI,
                        Motion::Along(_) => f64::INFINITY,
                    };
                    let up_to = range.map_or(full, |(lo, hi)| lo.abs().max(hi.abs()));
                    Source::Free {
                        by: Why::Loose(j),
                        up_to,
                    }
                }
            };
            moves.push((way, source));
        }
        if loose {
            moves.push((
                Motion::About(2),
                Source::Free {
                    by: Why::Loose(j),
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
        let edges = self.edges(a, b)?;
        let fixed = |e: usize| matches!(self.walk.tree[e].motion, EdgeMotion::Fixed(_));
        let group = |m: usize| self.holds.group[m];
        let behind = |&(e, down): &(usize, bool)| {
            let e = &self.walk.tree[e];
            if down {
                e.child
            } else {
                e.parent
            }
        };
        // Up to here the way comes back to the group it is in: what is between stands as drawn.
        let (mut here, mut back) = (a, 0);
        for (k, &(e, down)) in edges.iter().enumerate() {
            if k >= back && fixed(e) {
                let run = edges[k..].iter().take_while(|(e, _)| fixed(*e));
                let same = run.map(behind).enumerate();
                let last = same.filter(|(_, m)| group(*m) == group(here)).last();
                back = last.map_or(k, |(i, _)| k + i + 1);
                if k >= back {
                    self.leave(chain, self.walk.tree[e].connector, here)?;
                }
            }
            here = behind(&(e, down));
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

    /// Whether a connector carries a pin: its turn moves only that.
    fn pinned(&self, connector: usize) -> bool {
        self.holds.pins.values().any(|c| *c == connector)
    }

    /// Append what connector `c` leaves open, seen from member `m` on one side of it.
    fn leave(&self, chain: &mut Chain, c: usize, m: usize) -> Result<(), Why> {
        match self.holds.open.get(&c) {
            Some(_) if self.pinned(c) => Ok(()),
            None => Ok(()),
            Some(Open::More) => Err(Why::Unheld(c)),
            Some(Open::Turn(line)) => self.turn(chain, c, line, m),
        }
    }

    fn turn(&self, chain: &mut Chain, c: usize, line: &Transform, m: usize) -> Result<(), Why> {
        let at = self.placed[m].ok_or(Why::Apart)?.inverse().compose(line);
        let by = Why::Unheld(c);
        chain.fixed(&frame(&at)?);
        chain.moving(Motion::About(2), 1.0, Source::Free { by, up_to: PI });
        chain.fixed(&frame(&at)?.inverse());
        Ok(())
    }

    /// What is open of a place on a pin, seen from anywhere else.
    fn on_pin(&self, chain: &mut Chain, m: usize, other: usize) -> Result<(), Why> {
        let of = |m: usize| self.holds.group[m];
        let pin = self.holds.pins.get(&of(m)).filter(|_| of(m) != of(other));
        match pin.and_then(|c| Some((c, self.holds.open.get(c)?))) {
            Some((&c, Open::Turn(line))) => self.turn(chain, c, line, m),
            _ => Ok(()),
        }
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
        self.on_pin(&mut chain, a.member, b.member)?;
        self.route(&mut chain, a.member, b.member, &loose)?;
        self.on_pin(&mut chain, b.member, a.member)?;
        chain.fixed(&frame(&b.frame)?);
        Ok(chain)
    }

    /// The unit vector from one place to another that stands to it as drawn, in the frame of the
    /// first. `Ok(None)`: they are not fixed to each other, or at one place.
    pub(super) fn line(
        &self,
        from: &super::Place,
        to: &super::Place,
    ) -> Result<Option<[f64; 3]>, Why> {
        if self.holds.group.get(from.member) != self.holds.group.get(to.member) {
            return Ok(None);
        }
        let (end, _) = self.between(from, to)?.end(|_| Num::ZERO);
        let way = [0, 1, 2].map(|i| end.0[i][3].c);
        let size = way.iter().map(|x| x * x).sum::<f64>().sqrt();
        Ok((size > APART).then(|| way.map(|x| x / size)))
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
        let m = MotionRef {
            joint: u.joint,
            component: u.component,
        };
        let turns = x - near_component(&self.design.mech_joints[m.joint], m.component, x);
        Some((m.slot(self.design), (lo + turns, hi + turns)))
    }

    pub(super) fn equations(&self) -> usize {
        6 * self.loops.len()
    }

    /// Whether a connector is a driven joint.
    pub(super) fn is_driven(&self, connector: usize) -> bool {
        let of = self.design.connectors.get(connector);
        of.and_then(|c| c.kind.mech_joint())
            .is_some_and(|j| self.design.motion_slots(j).any(|s| self.driven(s)))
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

    fn through(&self, mut motion: MotionRef, x: Num, apply: impl Fn(Num, &Law) -> Num) -> Num {
        let mut path = Vec::new();
        for _ in 0..self.followers.len() {
            let Some(&(i, _)) = self.followers.get(&motion) else {
                break;
            };
            let call = &self.design.couples[i];
            path.push(&call.law);
            motion = call.leader;
        }
        path.into_iter().rev().fold(x, apply)
    }

    pub(super) fn value(&self, z: &[Num], s: Source) -> Num {
        match s {
            Source::Unknown(i) => z[i],
            Source::Drive(d) => {
                let d = &self.drives[d];
                Num::exact(d.from) + Num::exact(d.per) * z[self.size()]
            }
            Source::Follower { drive, motion } => {
                let d = &self.drives[drive];
                let x = Num::exact(d.from) + Num::exact(d.per) * z[self.size()];
                self.through(motion, x, |q, law| match law {
                    Law::Ratio(r) => q * Num::exact(*r),
                    Law::Table(points) => {
                        let Some(value) = law.value(q.c) else {
                            return Num::within(0., f64::INFINITY);
                        };
                        let (_, speed) = table_rates(points);
                        let scale = points.iter().map(|p| p.1.abs()).fold(0., f64::max);
                        Num::within(value, up(speed * q.spread() + 16. * f64::EPSILON * scale))
                    }
                })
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
            Source::Follower { drive, motion } => {
                let rate =
                    self.through(
                        motion,
                        Num::exact(self.drives[drive].per),
                        |v, law| match law {
                            Law::Ratio(r) => v * Num::exact(*r),
                            Law::Table(points) => v * table_rates(points).0,
                        },
                    );
                Some((self.size(), rate))
            }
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

/// All slopes, including both one-sided slopes at a corner (follower units per leader unit).
fn table_rates(points: &[(f64, f64)]) -> (Num, f64) {
    let slopes = points.windows(2).map(crate::mechanism::couple::slope);
    let (a, b) = slopes.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), s| {
        (a.min(s), b.max(s))
    });
    let middle = a * 0.5 + b * 0.5;
    let speed = up(a.abs().max(b.abs()));
    (
        Num::within(
            middle,
            up((middle - a).max(b - middle) + 8. * f64::EPSILON * speed),
        ),
        speed,
    )
}
