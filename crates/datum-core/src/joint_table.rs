//! Motions in the first mate frame, applied in order. Displacements are mm, turns radians.

use crate::assembly::{ClaimKind, Transform};
use crate::ir::{ConnectorKind, Dof, DofSet, MechKind};
use crate::mechanism::{wrap_angle, ROT_SCALE_MM};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    Along(u8),
    About(u8),
}

use Motion::{About, Along};

impl Motion {
    pub fn named(name: &str) -> Option<Self> {
        [Along(0), Along(1), Along(2), About(0), About(1), About(2)]
            .into_iter()
            .find(|m| m.name() == name)
    }

    pub fn angular(self) -> bool {
        matches!(self, About(_))
    }

    pub fn axis(self) -> usize {
        match self {
            Along(i) | About(i) => i as usize,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Along(0) => "slide_x",
            Along(1) => "slide_y",
            Along(2) => "slide_z",
            About(0) => "turn_x",
            About(1) => "turn_y",
            About(2) => "turn_z",
            _ => "invalid axis",
        }
    }

    fn dof(self) -> Dof {
        Dof::ALL[self.axis() + if self.angular() { 3 } else { 0 }]
    }
}

/// Distinct local directions, in product order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Motions {
    list: [Motion; 6],
    len: u8,
}

impl Motions {
    const EMPTY: Self = Self { list: [Along(0); 6], len: 0 };

    pub fn new(list: &[Motion]) -> Option<Self> {
        if list.len() > 6 || list.iter().enumerate().any(|(i, m)| m.axis() > 2 || list[..i].contains(m)) {
            return None;
        }
        let mut out = Self::EMPTY;
        out.list[..list.len()].copy_from_slice(list);
        out.len = list.len() as u8;
        Some(out)
    }

    fn as_slice(&self) -> &[Motion] {
        &self.list[..self.len as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Law {
    Axes,
    Path,
    Flexure,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JointTable {
    ways: Motions,
    pub claim: Option<ClaimKind>,
    pub(crate) law: Law,
    pub(crate) support: bool,
    pub(crate) spin: bool,
}

impl MechKind {
    pub fn link_motions(self) -> Option<String> {
        let Self::Motions(_) = self else { return None };
        let table = self.table();
        let names = table.motions().iter().map(|m| m.name()).collect::<Vec<_>>();
        Some(if names.is_empty() {
            "rigid hold".into()
        } else {
            names.join(", ")
        })
    }

    pub fn connector(self, joint: usize) -> ConnectorKind {
        match self {
            Self::Pivot => ConnectorKind::Pivot { joint },
            Self::Slide => ConnectorKind::Slide { joint },
            Self::Rail => ConnectorKind::Rail { joint },
            Self::Rest => ConnectorKind::Rest { joint },
            Self::PathRail { .. } => ConnectorKind::PathRail { joint },
            Self::Flexure { .. } => ConnectorKind::Flexure { joint },
            Self::Motions(motions) => ConnectorKind::Motions { joint, motions },
        }
    }

    pub fn table(self) -> JointTable {
        self.connector(0).table()
    }

    pub fn angular(self, component: usize) -> bool {
        self.table().motions().get(component).is_some_and(|m| m.angular())
    }

    pub(crate) fn path(self) -> Option<usize> {
        match self {
            Self::PathRail { rail } => Some(rail),
            _ => None,
        }
    }
}

impl ConnectorKind {
    pub fn table(self) -> JointTable {
        let rigid = JointTable {
            ways: Motions::EMPTY,
            law: Law::Axes,
            claim: None,
            spin: false,
            support: false,
        };
        let axes = |list: &[Motion]| Motions::new(list).unwrap_or(Motions::EMPTY);
        let axial = Some(ClaimKind::Axial);
        match self {
            Self::Pivot { .. } => JointTable { ways: axes(&[About(2)]), claim: axial, ..rigid },
            Self::Slide { .. } => JointTable { ways: axes(&[Along(2), About(2)]), spin: true, claim: axial, ..rigid },
            Self::Rail { .. } => JointTable { ways: axes(&[Along(2)]), claim: axial, ..rigid },
            Self::PathRail { .. } => JointTable { ways: axes(&[Along(2)]), law: Law::Path, claim: Some(ClaimKind::Travel), ..rigid },
            Self::Flexure { .. } => JointTable { ways: axes(&[About(2)]), law: Law::Flexure, ..rigid },
            Self::Rest { .. } => JointTable { ways: axes(&[Along(0), Along(1), About(2)]), support: true, ..rigid },
            Self::Motions { motions, .. } => JointTable { ways: motions, ..rigid },
            _ => rigid,
        }
    }
}

impl JointTable {
    /// Intended coordinates, without the uncontrolled spin of a round guide.
    pub fn motions(&self) -> &[Motion] {
        &self.ways.as_slice()[..self.ways.len as usize - usize::from(self.spin)]
    }

    pub(crate) fn ways(&self) -> Option<&[Motion]> {
        (self.law == Law::Axes).then_some(self.ways.as_slice())
    }

    pub fn intended(self) -> DofSet {
        self.motions().iter().fold(DofSet::EMPTY, |set, m| set.with(m.dof()))
    }

    pub fn held(self) -> DofSet {
        let free = self.ways.as_slice().iter().fold(DofSet::EMPTY, |set, m| set.with(m.dof()));
        DofSet::ALL.difference(free)
    }

    pub(crate) fn periodic(self, component: usize) -> bool {
        self.law == Law::Axes && self.motions().get(component).is_some_and(|m| m.angular())
    }

    pub(crate) fn axial_turn(self) -> bool {
        self.law == Law::Axes && self.motions() == [About(2)]
    }

    /// The ordered product of the straight and rotary factors. For a path or a flexure use
    /// `mechanism::joint_motion` with its design instead.
    pub(crate) fn transform(self, q: &[f64]) -> Transform {
        let mut t = Transform::IDENTITY;
        for (&way, &v) in self.motions().iter().zip(q) {
            let k = way.axis();
            if way.angular() {
                let r = rotation(k, v);
                t = if t.rot == Transform::IDENTITY.rot {
                    Transform { rot: r.rot, trans: t.trans }
                } else {
                    t.compose(&r)
                };
            } else {
                for (d, row) in t.trans.iter_mut().zip(t.rot) {
                    *d += row[k] * v;
                }
            }
        }
        t
    }
}

pub(crate) fn rotation(k: usize, angle: f64) -> Transform {
    let (s, c) = angle.sin_cos();
    let mut t = Transform::IDENTITY;
    let (i, j) = ((k + 1) % 3, (k + 2) % 3);
    t.rot[i][i] = c;
    t.rot[j][j] = c;
    t.rot[i][j] = -s;
    t.rot[j][i] = s;
    t
}

const SINGULAR: f64 = 1e-10;

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
}

#[derive(Default)]
struct Local {
    slide: [f64; 3],
    turn: [f64; 3],
}

impl Local {
    fn value(&self, m: Motion) -> f64 {
        if m.angular() { self.turn[m.axis()] } else { self.slide[m.axis()] }
    }
}

impl JointTable {
    fn turn_axes(self) -> ([usize; 3], usize) {
        let mut axes = [0; 3];
        let mut n = 0;
        for m in self.ways.as_slice().iter().filter(|m| m.angular()) {
            axes[n] = m.axis();
            n += 1;
        }
        (axes, n)
    }

    /// The middle of three distinct turns is in (−π/2, π/2). At singular poses there is
    /// no unique set of coordinates to compare with the drivers or the stops.
    fn local(self, e: &Transform) -> Option<Local> {
        let mut q = Local { slide: e.trans, ..Local::default() };
        let r = e.rot;
        let ([i, j, k], turns) = self.turn_axes();
        let sign = if (i + 1) % 3 == j { 1.0 } else { -1.0 };
        match turns {
            0 => return Some(q),
            1 => {
                let (x, y) = ((i+1)%3, (i+2)%3);
                q.turn[i] = r[y][x].atan2(r[x][x]);
            }
            2 => {
                let k = 3-i-j;
                q.turn[i] = (sign*r[k][j]).atan2(r[j][j]);
                q.turn[j] = (sign*r[i][k]).atan2(r[i][i]);
            }
            _ => {
                let cos = r[i][i].hypot(r[i][j]);
                if cos <= SINGULAR { return None; }
                q.turn[i] = (-sign*r[j][k]).atan2(r[k][k]);
                q.turn[j] = (sign*r[i][k]).atan2(cos);
                q.turn[k] = (-sign*r[i][j]).atan2(r[i][i]);
            }
        }

        // Each slide is along its axis in the frame left by all preceding turns.
        let ways = self.ways.as_slice();
        let Some(last) = ways.iter().rposition(|m| !m.angular()) else { return Some(q) };
        if !ways[..last].iter().any(|m| m.angular()) { return Some(q); }
        let mut frame = Transform::IDENTITY;
        let mut axes = [[0.0; 3]; 3];
        let mut slides = [false; 3];
        for &m in &ways[..=last] {
            let a = m.axis();
            if m.angular() {
                frame = frame.compose(&rotation(a, q.turn[a]));
            } else {
                axes[a] = frame.rot.map(|row| row[a]);
                slides[a] = true;
            }
        }
        if slides.iter().filter(|s| **s).count() == 1 {
            q.slide = frame.inverse().apply_dir(e.trans);
            return Some(q);
        }
        if let Some(a) = slides.iter().position(|v| !v) {
            let n = cross(axes[(a+1)%3], axes[(a+2)%3]);
            let len = dot(n,n).sqrt();
            if len <= SINGULAR { return None; }
            axes[a] = n.map(|v| v/len);
        }
        let det = dot(axes[0], cross(axes[1], axes[2]));
        if det.abs() <= SINGULAR { return None; }
        q.slide = [0,1,2].map(|a| dot(e.trans, cross(axes[(a+1)%3], axes[(a+2)%3]))/det);
        Some(q)
    }

    /// Unit normal of a held row in the first mate frame, at the relative pose `e`.
    pub(crate) fn held_axis(self, e: &Transform, i: usize) -> Option<[f64; 3]> {
        let q = self.local(e)?;
        let unit = Transform::IDENTITY.rot;
        if i >= 3 {
            let ([a, _, _], turns) = self.turn_axes();
            let axis = unit[i - 3];
            return Some(if turns == 2 {
                rotation(a, q.turn[a]).apply_dir(axis)
            } else {
                axis
            });
        }
        let mut normal = [0.; 3];
        for (x, trans) in normal.iter_mut().zip(unit) {
            *x = self.local(&Transform { trans, ..*e })?.slide[i];
        }
        let length = dot(normal, normal).sqrt();
        (length > SINGULAR).then(|| normal.map(|v| v / length))
    }

    pub(crate) fn read(self, e: &Transform) -> Option<Vec<f64>> {
        let q = self.local(e)?;
        Some(self.motions().iter().map(|&m| q.value(m)).collect())
    }

    /// Rows of held translation, held rotation and then each driven coordinate in list order.
    /// A path has already taken its travel out of the error frame, a flexure its bend.
    pub(crate) fn components(self, e: &Transform, at: &[Option<f64>], out: &mut Vec<f64>) {
        let Some(q) = self.local(e) else {
            out.extend(std::iter::repeat_n(f64::INFINITY, self.held().count() as usize + at.iter().flatten().count()));
            return;
        };
        let held = self.held();
        for (i, d) in [Dof::Tx, Dof::Ty, Dof::Tz].into_iter().enumerate() {
            if self.law == Law::Path || held.contains(d) { out.push(q.slide[i]); }
        }
        let r = e.rot;
        let ([a,b,_], turns) = self.turn_axes();
        let scale = ROT_SCALE_MM;
        let skew = |i: usize, j: usize| (r[j][i]-r[i][j]) / 2.0 * scale;
        if turns == 1 || self.straight_guide() {
            let k = if turns == 1 { a } else { 2 };
            let (i,j) = ((k+1)%3,(k+2)%3);
            out.extend([r[i][k]*scale, r[j][k]*scale]);
            if turns == 0 { out.push(skew(i,j)); }
        } else if turns == 0 {
            out.extend([skew(1,2),skew(2,0),skew(0,1)]);
        } else if turns == 2 {
            out.push(r[a][b]*scale);
        }
        if self.law == Law::Path { return; }
        for (&way, target) in self.motions().iter().zip(at) {
            if let Some(v) = target {
                let x = q.value(way);
                out.push(if self.law == Law::Flexure { x*scale }
                    else if way.angular() { wrap_angle(x-v)*scale }
                    else { x-v });
            }
        }
    }

    fn straight_guide(self) -> bool {
        self.law == Law::Axes && self.ways.as_slice() == [Along(2)]
    }

    pub(crate) fn rows(self) -> (usize, usize) {
        if self.law == Law::Path { return (3,3); }
        let (_, turns) = self.turn_axes();
        (3 + turns - self.ways.len as usize, 3 - turns)
    }

    pub(crate) fn vectors(self) -> [(usize,usize); 2] {
        let (p,r) = self.rows();
        let r = if self.straight_guide() { 2 } else { r };
        [(0, if p > 1 { p } else { 0 }), (p, if r > 1 { r } else { 0 })]
    }

    /// Norms of the remaining translation and rotation, in mm and radians.
    pub(crate) fn residual(self, want: &Transform, got: &Transform) -> (f64,f64) {
        let d = [0,1,2].map(|i| got.trans[i]-want.trans[i]);
        let full = dot(d,d).sqrt();
        let e = want.inverse().compose(got);
        let Some((_,angle)) = e.axis_angle() else { return (full, f64::INFINITY); };
        if self.law != Law::Axes { return (full,angle); }
        let Some(q) = self.local(&e) else { return (full, f64::INFINITY); };
        let ([a,b,_], turns) = self.turn_axes();
        let tilt = |k: usize| dot(want.rot.map(|r| r[k]),got.rot.map(|r| r[k])).clamp(-1.0,1.0).acos();
        let ang = match turns {
            0 if self.straight_guide() => angle.max(tilt(2)),
            0 => angle,
            1 => tilt(a),
            2 => e.rot[a][b].abs().min(1.0).asin(),
            _ => 0.0,
        };
        let held = self.held();
        let offset = if self.rows().0 == 3 { full }
            else if self.ways.as_slice().first() == Some(&Along(2)) && self.rows().0 == 2 {
                let along = dot(d,want.z_axis());
                (full*full - along*along).max(0.0).sqrt()
            } else if self.support {
                dot(d,want.z_axis()).abs()
            } else {
                [Dof::Tx,Dof::Ty,Dof::Tz].iter().zip(q.slide).filter(|(d,_)| held.contains(**d)).map(|(_,x)| x*x).sum::<f64>().sqrt()
            };
        (offset,ang)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{Connector, Dof::*};

    #[test]
    fn existing_joints_keep_their_coordinates_freedoms_and_proofs() {
        let cases: &[(MechKind, ConnectorKind, &[Motion], &[Dof], Option<ClaimKind>)] = &[
            (MechKind::Pivot, ConnectorKind::Pivot { joint: 0 }, &[About(2)], &[Rz], Some(ClaimKind::Axial)),
            (MechKind::Slide, ConnectorKind::Slide { joint: 0 }, &[Along(2)], &[Tz, Rz], Some(ClaimKind::Axial)),
            (MechKind::Rail, ConnectorKind::Rail { joint: 0 }, &[Along(2)], &[Tz], Some(ClaimKind::Axial)),
            (MechKind::PathRail { rail: 0 }, ConnectorKind::PathRail { joint: 0 }, &[Along(2)], &[Tz], Some(ClaimKind::Travel)),
            (MechKind::Flexure { site: crate::spring::SpringSiteId(0) }, ConnectorKind::Flexure { joint: 0 }, &[About(2)], &[Rz], None),
            (MechKind::Rest, ConnectorKind::Rest { joint: 0 }, &[Along(0), Along(1), About(2)], &[Tx, Ty, Rz], None),
        ];
        for &(kind, connector, intended, free, claim) in cases {
            let table = kind.table();
            assert_eq!(table.motions(), intended);
            assert_eq!(table.claim, claim);
            assert_eq!(connector.table(), table);
            assert_eq!(connector.removed_dof(), DofSet::ALL.difference(DofSet::from_slice(free)));
            let intended = if kind == MechKind::Slide { &[Tz][..] } else { free };
            assert_eq!(Connector::default_intended_free(connector), DofSet::from_slice(intended));
        }
    }

    fn product(ways: &[Motion], q: &[f64]) -> Transform {
        let mut t = Transform::IDENTITY;
        for (&way, &v) in ways.iter().zip(q) {
            let part = match way {
                Along(axis) => {
                    let mut d = Transform::IDENTITY;
                    d.trans[axis as usize] = v;
                    d
                }
                About(axis) => {
                    let unit = [0, 1, 2].map(|i| f64::from(i == axis));
                    Transform::rotation(unit[0], unit[1], unit[2], v).expect("unit axis")
                }
            };
            t = t.compose(&part);
        }
        t
    }

    fn check(ways: &[Motion], q: &[f64]) {
        let table = MechKind::Motions(Motions::new(ways).expect("independent directions")).table();
        let expected = product(ways, q);
        let got = table.transform(q);
        for i in 0..3 {
            assert!((expected.trans[i] - got.trans[i]).abs() < 1e-9);
            for j in 0..3 {
                assert!((expected.rot[i][j] - got.rot[i][j]).abs() < 1e-9);
            }
        }
        let read = table.read(&expected).expect("regular pose");
        assert_eq!(read.len(), q.len());
        for (x, y) in read.iter().zip(q) {
            assert!((x - y).abs() < 1e-9, "{ways:?} gave {read:?}");
        }
        let rows = |t: &Transform| {
            let mut out = Vec::new();
            table.components(t, &[], &mut out);
            out
        };
        let base = rows(&expected);
        let n = 6 - ways.len();
        assert_eq!(base.len(), n);
        assert!(base.iter().all(|v| v.abs() < 1e-9));
        let mut jac = vec![0.0; n*6];
        for (col, axis) in [Along(0), Along(1), Along(2), About(0), About(1), About(2)].iter().enumerate() {
            let shifted = rows(&product(&[*axis], &[1e-6]).compose(&expected));
            for i in 0..n {
                jac[i * 6 + col] = (shifted[i] - base[i]) / 1e-6;
            }
        }
        if n > 0 {
            assert_eq!(crate::mechanism::numeric_rank(&jac, n, 6), n);
        }
    }

    #[test]
    fn ordered_motion_products_inverse_and_closure_rank() {
        check(&[Along(0), About(2)], &[4.0, -0.75]);
        let five = [Along(0), Along(2), About(0), About(1), About(2)];
        check(&five, &[2.0, 4.0, -2.0, 0.6, 2.4]);
        let table = MechKind::Motions(Motions::new(&five).expect("five")).table();
        let mut out = Vec::new();
        table.components(&Transform::translation(7.0, -3.0, 6.0), &[], &mut out);
        assert_eq!(out, [-3.0]);
        check(&[About(1), Along(0), About(0), Along(1)], &[0.3, -4.0, 0.5, 3.0]);
        check(&[], &[]);
    }

    #[test]
    fn all_ordered_subsets_have_independent_closure_rows() {
        let axes = [Along(0),Along(1),Along(2),About(0),About(1),About(2)];
        let mut lists = vec![Vec::new()];
        for _ in 0..6 {
            let mut next = Vec::new();
            for list in lists {
                for &m in &axes {
                    if list.contains(&m) { continue; }
                    let mut ways = list.clone();
                    ways.push(m);
                    let q = [0.2, -0.3, 0.4, -0.5, 0.6, -0.7];
                    check(&ways, &q[..ways.len()]);
                    next.push(ways);
                }
            }
            lists = next;
        }
    }

    #[test]
    fn every_order_of_three_turns_refuses_gimbal_lock() {
        for a in 0..3 {
            for b in 0..3 {
                if a == b { continue; }
                let ways = [About(a), About(b), About(3-a-b)];
                let table = MechKind::Motions(Motions::new(&ways).expect("three")).table();
                for sign in [-1.0, 1.0] {
                    check(&ways, &[2.4, sign * 80_f64.to_radians(), -1.7]);
                    assert!(table.read(&product(&ways, &[0.2, sign * std::f64::consts::FRAC_PI_2, 0.5])).is_none());
                }
            }
        }
        assert!(Motions::new(&[Along(3)]).is_none());
        assert!(Motions::new(&[About(0), About(0)]).is_none());
    }
}
