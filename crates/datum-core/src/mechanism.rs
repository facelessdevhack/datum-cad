//! MECHANISM joints — `pivot`, `slide`, `rail`, `rest` — and their joint coordinates.
//!
//! A mechanism joint is a located connector (two mate frames, like `glue` / `nest`) that
//! leaves a MOTION free on purpose. The motion is described by JOINT COORDINATES; at
//! coordinate `0` the two mate frames coincide (the MODELED pose — how the parts were
//! drawn):
//!
//! | kind    | coordinates | motion `K(q)` of the second operand's frame in the first's |
//! |---------|-------------|-------------------------------------------------------------|
//! | `pivot` | `θ` (rad)   | `Rz(θ)` — the hub turns about the axle's `+Z`              |
//! | `slide` | `s` (mm)    | `Tz(s)` — the carriage travels along the guide's `+Z`      |
//! | `rail`  | `s` (mm)    | `Tz(s)`                                                     |
//! | `rest`  | `x, y, θ`   | `Tx(x) · Ty(y) · Rz(θ)` — sliding on / turning on the support |
//!
//! A joint's pose is its `at` value (a DRIVER of the mechanism) or, without one, `0`;
//! the loop solver (`solve_coordinates`) moves the coordinates of the joints inside a
//! closed loop so every loop-closing connector is satisfied.
//!
//! Everything here is kernel-free, deterministic (fixed operation order, `Vec`s only)
//! and total (every loop is bounded).

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::Transform;
use crate::diag::{Diagnostic, Label};
use crate::ir::{ConnectorKind, Design, DofSet, MechKind, MotionRef};
use crate::joint_table::Law;
use crate::path_rail::ON_RACK_MM;

pub mod couple;
mod follow;
pub(crate) mod gears;
pub mod turning;
use crate::path_rail::seat::{NoTies, RackSeat, RackTies};
pub(crate) use follow::unsaid;
pub use follow::{Halt, Route, Stop};
use follow::{Leg, NotFollowed, Work};
use gears::Coupling;

/// Whether a joint's value is past an end of its range (mm or rad), the solver's rounding aside.
pub(crate) fn outside_range(v: f64, (lo, hi): (f64, f64)) -> bool {
    v < lo - 1e-6 || v > hi + 1e-6
}

/// The number of joint coordinates of a mechanism joint kind.
pub fn coordinate_count(kind: MechKind) -> usize {
    kind.table().motions().len()
}

/// The POSE coordinates of mechanism joint `j`: its `at` value, else `0` (the modeled
/// pose). A rest is always at its modeled in-plane pose.
pub fn pose_value(design: &Design, j: usize) -> Vec<f64> {
    let Some(spec) = design.mech_joints.get(j) else {
        return Vec::new();
    };
    spec.drivers().map(|v| v.unwrap_or(0.0)).collect()
}

/// The motion `K(q)` of mechanism joint `j` at coordinates `q`: the transform from the
/// first operand's mate frame to the second's (see the module table). A missing or
/// short coordinate vector reads as `0` (the modeled pose).
pub fn joint_motion(design: &Design, j: usize, q: &[f64]) -> Transform {
    let Some(spec) = design.mech_joints.get(j) else {
        return Transform::IDENTITY;
    };
    let table = spec.kind.table();
    let first = q.first().copied().unwrap_or(0.0);
    match table.law {
        Law::Axes => table.transform(q),
        Law::Flexure => crate::spring::flexure::for_joint(design, j)
            .map_or(Transform::IDENTITY, |hinge| hinge.motion(first)),
        Law::Path => spec
            .kind
            .path()
            .and_then(|i| design.path_rails.get(i))
            .map_or(Transform::IDENTITY, |r| r.motion(first)),
    }
}

/// The SHOWN value of joint `j`'s first coordinate `v`: a `rail_along`'s absolute arc length
/// (its coordinate is the travel from the modeled pose), every other joint's `v` itself.
pub fn shown_value(design: &Design, j: usize, v: f64) -> f64 {
    design
        .mech_joints
        .get(j)
        .and_then(|m| m.kind.path())
        .and_then(|rail| design.path_rails.get(rail))
        .map_or(v, |r| r.shown(v))
}

/// The value `v` of joint `j`'s first coordinate in the words of a report.
fn reported(design: &Design, j: usize, component: usize, v: f64) -> String {
    match design.mech_joints.get(j).map(|m| m.kind) {
        Some(kind) if kind.angular(component) => format!("{:.3}°", v.to_degrees()),
        Some(kind) if kind.path().is_some() => format!("s = {:.4}mm", shown_value(design, j, v)),
        _ => format!("{v:.4}mm"),
    }
}

/// A pure rotation by `angle` radians about `+Z`.
pub fn rot_z_transform(angle: f64) -> Transform {
    crate::joint_table::rotation(2, angle)
}

/// How far a loop-closing connector is from closed: the second operand's WORLD mate frame
/// `got` against the frame the first operand's side demands, `want = W_a ∘ K` (`K` the
/// connector's own motion — identity for a rigid kind; for a mechanism joint the free
/// motion is excluded by comparing only the CONSTRAINED directions).
///
/// Returns `(offset_mm, angle_rad)`:
/// - rigid kinds (a printed screw, a bond): the full origin offset and the full relative
///   rotation angle;
/// - `pivot`: the origin offset and the tilt between the two `+Z` axes (the turn is free);
/// - `slide`: the offset PERPENDICULAR to the axis (the travel is free) and the axis tilt;
/// - `rail`: as `slide`, plus the turn about the axis;
/// - `rest`: the offset ALONG the support normal (in-plane sliding is free) and the tilt
///   between the normals.
///
/// A relative rotation that is no proper rotation ([`Transform::axis_angle`] is `None`) has
/// no angle to read: it is `f64::INFINITY` (the loop never reads closed), never `0`.
pub fn closure_residual(kind: ConnectorKind, want: &Transform, got: &Transform) -> (f64, f64) {
    kind.table().residual(want, got)
}

/// Trace a `screw(...)` operand back to the printed-thread feature it was placed from,
/// through `move` / `rotate` only: its index in [`Design::threads`].
pub fn trace_thread(design: &Design, shape: crate::ir::ShapeId) -> Option<usize> {
    let mut cur = shape;
    for _ in 0..=design.shapes.len() {
        if let Some(k) = design.threads.iter().position(|t| t.shape == cur) {
            return Some(k);
        }
        let s = design.shapes.get(cur.0)?;
        match s.kind {
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. } => {
                cur = *s.inputs.first()?;
            }
            _ => return None,
        }
    }
    None
}

/// The diameter (mm) of interface `iface` for a fit check: its signature's `d: Length` field
/// when it has one (`Sitz { d: 7mm }`), else its locator's when that is a cylinder.
pub fn interface_diameter(design: &Design, iface: usize) -> Option<f64> {
    let i = design.interfaces.get(iface)?;
    if let crate::ir::Signature::Generic { fields, .. } = &i.signature {
        if let Some(q) = fields.get("d") {
            if q.dim == crate::units::Dimension::Length {
                return Some(q.value);
            }
        }
    }
    locator_diameter(design, iface)
}

/// The diameter (mm) of interface `iface`'s LOCATOR when it is a cylinder (through
/// `move` / `rotate`): a bore cutter, a pin, a guide rod. `None` otherwise.
pub fn locator_diameter(design: &Design, iface: usize) -> Option<f64> {
    let loc = design.interfaces.get(iface)?.locator?;
    let base = crate::history::strip_rigid_transforms(design, loc);
    match &design.shapes.get(base.0)?.kind {
        crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
        _ => None,
    }
}

/// The ENGAGED LENGTH of interface `iface` along its own frame's `+Z`: the axial extent
/// (`z0, z1`) of its LOCATOR solid in the frame (a pin's / guide's locator spans the
/// length a hub / carriage can ride on — a marker disc fused to a longer cylinder keeps the
/// disc's frame). `None` when the locator cannot be traced. This is the DECLARED length: the
/// slide-off proofs measure the finished pin / guide and bore instead (`retention::slide_off`) and
/// only quote it where those cannot be measured.
pub fn engaged_span(design: &Design, iface: usize) -> Option<(f64, f64)> {
    let i = design.interfaces.get(iface)?;
    let loc = i.locator?;
    let f = Transform::from_frame(&i.frame?);
    let bands = turn_envelope_bands(design, loc, &f).ok()?;
    let z0 = bands.iter().map(|b| b.z0).fold(f64::INFINITY, f64::min);
    let z1 = bands.iter().map(|b| b.z1).fold(f64::NEG_INFINITY, f64::max);
    (z0.is_finite() && z1.is_finite()).then_some((z0, z1))
}

/// How far (mm) the second operand of mechanism connector `ci` (the hub / carriage) can slide
/// along `dir` (`+1` = along the guide's `+Z`, `-1` = against it) before it leaves its pin /
/// guide: the overlap of the two locators' engaged spans, at the joint's coordinate `q` (a
/// slide's / rail's travel shifts the carriage). `None` when a span is unknown.
pub fn disengage_travel(design: &Design, ci: usize, q: f64, dir: f64) -> Option<f64> {
    let conn = design.connectors.get(ci)?;
    let (g0, g1) = engaged_span(design, conn.a)?;
    let (c0, c1) = engaged_span(design, conn.b)?;
    let shift = if conn.kind.table().ways().is_some()
        && conn.kind.table().intended().contains(crate::ir::Dof::Tz)
    {
        q
    } else {
        0.0
    };
    let (c0, c1) = (c0 + shift, c1 + shift);
    Some(if dir > 0.0 { g1 - c0 } else { c1 - g0 }.max(0.0))
}

/// The kernel-free CHECK-phase diagnostics of the mechanism joints: `W0770` for a pivot /
/// slide / rail whose radial play (half the diameter difference of its two locator
/// cylinders) is below the process's `running_clearance` (it may bind when printed).
pub fn check_diagnostics(design: &Design) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.mech_joints.is_empty() {
        return out;
    }
    let m = &design.manufacturing;
    let mut fdm = crate::process::FdmSettings::defaults();
    if m.default_process.as_deref() == Some("fdm") {
        fdm.apply(&m.default_settings);
    } else {
        return out;
    }
    let rc = fdm.running_clearance.value;
    for spec in &design.mech_joints {
        let Some((outer, inner)) = spec.fit else {
            continue;
        };
        let play = (outer - inner) / 2.0;
        if play + 1e-9 < rc {
            out.push(
                crate::diag::Diagnostic::warning(
                    format!(
                        "this `{}` has {:.3}mm radial play (bore Ø{:.3}mm on Ø{:.3}mm), below \
                         the process running clearance {:.3}mm: printed, it may bind. Open the \
                         bore or calibrate `running_clearance` with a coupon",
                        spec.kind.form(),
                        play,
                        outer,
                        inner,
                        rc
                    ),
                    spec.span,
                )
                .with_code("W0770"),
            );
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The loop solver: joint coordinates that close every loop
// ---------------------------------------------------------------------------

/// The characteristic length (mm) that weighs a rotation residual against a position
/// residual (an angle error of 1e-3 rad counts like 0.01 mm).
pub(crate) const ROT_SCALE_MM: f64 = 10.0;
/// Converged when every position residual is below this (mm) and every scaled rotation
/// residual too.
const CONVERGED_MM: f64 = 1e-9;
/// Finite-difference step of the Jacobian (mm or rad).
pub(crate) const FD_STEP: f64 = 1e-7;

/// A pose override for one joint coordinate: `(joint, component, value)` — the motion
/// sweep fixes a driver at each sampled value this way.
pub type CoordOverride = (usize, usize, f64);

/// The result of [`solve_pose`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseSolution {
    /// The coordinates per mechanism joint (see [`crate::assembly::SolveResult::coords`]).
    pub coords: Vec<Vec<f64>>,
    /// The number of free (solved) coordinates.
    pub unknowns: usize,
    /// The number of closure equations.
    pub equations: usize,
    /// The rank of the closure Jacobian at the solution (`unknowns − rank` free motions
    /// remain with every driver fixed).
    pub rank: usize,
    /// The largest residual left in mm. Rotations use a 10 mm arm for the
    /// geometric solve and a 1 mm arm for spring statics.
    pub residual: f64,
    /// Whether the solver converged (`residual` below `CONVERGED_MM`·10³). A loop that
    /// does not close is reported by `frame_diagnostics` (E0776) from the placement.
    pub converged: bool,
    /// Set when the linkage could not be FOLLOWED to these driver values: `coords` is then a
    /// pose the solver found, not one the linkage is known to get to ([`Self::reached`]).
    pub stop: Option<Stop>,
    /// A spring statics failure at this pose, when a force balance was requested.
    pub statics_diagnostic: Option<crate::diag::Diagnostic>,
    /// Where a force balance settled the machine: the coordinates `(joint, component)` that no
    /// spring, stop or load decides.
    pub neutral: Option<Vec<(usize, usize)>>,
}

impl PoseSolution {
    /// Whether the linkage gets to this pose from the one the parts are built in, and its loops
    /// are closed there: what a pose with moved drivers must be to be measured.
    pub fn reached(&self) -> bool {
        self.converged && self.stop.is_none()
    }
}

/// One tree edge of the fast walk.
#[derive(Clone, Debug)]
pub(crate) struct TreeEdge {
    pub(crate) connector: usize,
    pub(crate) parent: usize,
    pub(crate) child: usize,
    from_is_a: bool,
    /// For a mechanism joint: `(joint, from_is_a, F_parent, F_child)`; otherwise the fixed
    /// relative transform the regular walk derived.
    pub(crate) motion: EdgeMotion,
    /// Populated only by the statics walk.
    virtual_mate: Option<VirtualMate>,
}

#[derive(Clone, Debug)]
struct VirtualMate {
    parent_frame: Transform,
    start: usize,
    axes: &'static [VirtualAxis],
}

#[derive(Clone, Copy, Debug)]
enum VirtualAxis {
    Lift,
    NestLift,
    TiltX,
    TiltY,
    Spin,
}

impl VirtualAxis {
    fn motion(self, value: f64) -> Transform {
        let (s, c) = value.sin_cos();
        match self {
            Self::Lift | Self::NestLift => Transform::translation(0.0, 0.0, value),
            Self::TiltX => Transform {
                rot: [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
                trans: [0.0; 3],
            },
            Self::TiltY => Transform {
                rot: [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
                trans: [0.0; 3],
            },
            Self::Spin => rot_z_transform(value),
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) enum EdgeMotion {
    Joint {
        joint: usize,
        from_is_a: bool,
        f_from: Transform,
        f_to: Transform,
    },
    Fixed(Transform),
}

/// One loop-closing connector of the fast walk.
#[derive(Clone, Debug)]
pub(crate) struct CutEdge {
    pub(crate) connector: usize,
    kind: ConnectorKind,
    pub(crate) member_a: usize,
    pub(crate) member_b: usize,
    pub(crate) f_a: Transform,
    pub(crate) f_b: Transform,
    /// A rigid connector's own twist (a bayonet's lock), inverted: `E = K⁻¹·W_a⁻¹·W_b`.
    k_inv: Transform,
    /// The mechanism joint this cut is (index into [`Design::mech_joints`]), if any.
    pub(crate) joint: Option<usize>,
    /// A cut mechanism joint's driver value (its `at`, or the override that fixes it —
    /// see [`solve_pose`]), checked as an extra equation.
    pub(crate) at: Vec<Option<f64>>,
    hinge: Option<crate::spring::flexure::Hinge>,
    /// A loop-closing `rail_along`: its error is read past the travel its frames show
    /// (the projection onto its path), or past its driver.
    path: Option<crate::path_rail::PathRailSpec>,
}

impl CutEdge {
    /// The coordinates at placements `p`, near `guess` on a path.
    fn read_all(
        &self,
        design: &Design,
        j: usize,
        p: &[Option<Transform>],
        guess: f64,
    ) -> Option<Vec<f64>> {
        let a = p.get(self.member_a).copied()??.compose(&self.f_a);
        let b = p.get(self.member_b).copied()??.compose(&self.f_b);
        read_coordinates(design, j, &a.inverse().compose(&b), Some(guess))
    }

    fn error(&self, a: &Transform, b: &Transform) -> Transform {
        let e = self.k_inv.compose(&a.inverse()).compose(b);
        if let Some(path) = &self.path {
            let u = self
                .at
                .first()
                .copied()
                .flatten()
                .unwrap_or_else(|| path.coordinate(&e, e.trans[2]));
            return path.motion(u).inverse().compose(&e);
        }
        if let Some(hinge) = self.hinge {
            let q = self
                .at
                .first()
                .copied()
                .flatten()
                .unwrap_or_else(|| e.rot[1][0].atan2(e.rot[0][0]));
            hinge.motion(q).inverse().compose(&e)
        } else {
            e
        }
    }
}

/// The precomputed walk of one assembly graph: tree edges in visit order and the cuts.
#[derive(Clone, Debug)]
pub(crate) struct FastWalk {
    n: usize,
    /// Where the first member stands.
    ground: Transform,
    pub(crate) tree: Vec<TreeEdge>,
    pub(crate) cuts: Vec<CutEdge>,
    /// The joints that follow a train, set before every placement.
    pub(crate) couplings: Vec<Coupling>,
    coupling_fault: Option<Diagnostic>,
}

/// How the pinion of every `rack_drive` that `graph` couples sits on its rack in the placed pose `solved`, where its
/// geometry reads. (A pinion whose geometry does not read stays at its modeled angle; the check's `E0526` names why.)
fn seated_drives<'g>(
    design: &Design,
    graph: &'g crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<(usize, &'g RackTies, crate::path_rail::DriveGeometry)> {
    let sits = |seat: &'g RackSeat| {
        let ties = seat.tied()?;
        let pose = drive_pose(design, graph, solved, seat, ties).ok()?;
        let d = design.rack_drives.get(seat.drive)?;
        Some((
            seat.drive,
            ties,
            crate::path_rail::drive_geometry(d, &pose)?,
        ))
    };
    graph.racks.iter().filter_map(sits).collect()
}

/// The world frames a `rack_drive`'s geometry is read from in a placed pose (see
/// [`crate::path_rail::DrivePose`]); `Err` says why they cannot be read.
pub(crate) fn drive_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    seat: &RackSeat,
    ties: &RackTies,
) -> Result<crate::path_rail::DrivePose, String> {
    use crate::assembly::world_interface_frame;
    let d = design.rack_drives.get(seat.drive).ok_or("it is missing")?;
    // The frames of the two sides of a joint.
    let sides = |joint: usize| {
        let e = graph.joint_edge(design, joint)?;
        let c = design.connectors.get(e.connector)?;
        Some([
            world_interface_frame(design, graph, solved, c.a, e.a)?,
            world_interface_frame(design, graph, solved, c.b, e.b)?,
        ])
    };
    let teeth = |side: usize| {
        let (member, on) = seat.on[side].as_ref()?;
        Some(solved.placement(*member)?.compose(on.as_ref().ok()?))
    };
    let rack = teeth(0).ok_or("the rack is not placed")?;
    let gear_frame = teeth(1).ok_or("the pinion is not placed")?;
    let s = match crate::path_rail::of_joint(design, ties.rail) {
        Some(spec) if ties.on_path => {
            let [wa, wb] = sides(ties.rail).ok_or("the `rail_along`'s frames are not placed")?;
            let guess = ties.travel().get(&solved.coords).copied().unwrap_or(0.0);
            spec.shown(spec.coordinate(&wa.inverse().compose(&wb), guess))
        }
        _ => (d.nearest(&rack, gear_frame.trans)).ok_or("the path of the rack is undefined")?,
    };
    let frame = d
        .frames
        .frame(s)
        .ok_or("the path frame is undefined there")?;
    let [pivot_frame, _] = sides(ties.pivot).ok_or("the pinion's `pivot` frame is not placed")?;
    Ok(crate::path_rail::DrivePose {
        rack_frame: rack.compose(&frame),
        gear_frame,
        pivot_frame,
        pinion_is_hub: ties.pinion_is_hub,
        s,
    })
}

impl FastWalk {
    pub(crate) fn build(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        base: &[Vec<f64>],
    ) -> FastWalk {
        FastWalk::led_by(design, graph, base, &[])
    }

    /// [`FastWalk::build`], the pivots `set` by the caller before those that follow them in a train of
    /// gears.
    pub(crate) fn led_by(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        base: &[Vec<f64>],
        set: &[usize],
    ) -> FastWalk {
        Self::at(design, graph, base, Some(set)).0
    }

    /// The tree and its original placement. Train readers use `None` to read
    /// the gear equations themselves, before any follower is chosen.
    fn at(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        base: &[Vec<f64>],
        leaders: Option<&[usize]>,
    ) -> (Self, crate::assembly::SolveResult) {
        let n = graph.parts.len();
        let (solved, parent) = crate::assembly::walk_with(design, graph, base);
        // Visit order = BFS order of the regular walk: a member after its parent. Derive
        // it by depth (the parent chain length), ties in member order.
        let mut depth = vec![usize::MAX; n];
        if n > 0 {
            depth[0] = 0;
        }
        for _ in 0..n {
            let mut changed = false;
            for m in 0..n {
                if depth[m] != usize::MAX {
                    continue;
                }
                let Some(ei) = parent[m] else { continue };
                let e = &graph.edges[ei];
                let p = if e.a == m { e.b } else { e.a };
                if depth[p] != usize::MAX {
                    depth[m] = depth[p] + 1;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let mut order: Vec<usize> = (1..n).filter(|&m| depth[m] != usize::MAX).collect();
        order.sort_by_key(|&m| (depth[m], m));
        let mut tree = Vec::new();
        for m in order {
            let Some(ei) = parent[m] else { continue };
            let e = &graph.edges[ei];
            let p = if e.a == m { e.b } else { e.a };
            let conn = &design.connectors[e.connector];
            let motion = match conn.kind.mech_joint() {
                Some(j) => {
                    let from_is_a = e.a == p;
                    let (i_from, i_to) = if from_is_a {
                        (conn.a, conn.b)
                    } else {
                        (conn.b, conn.a)
                    };
                    let f_from = crate::assembly::interface_member_frame(
                        design,
                        i_from,
                        graph.parts[p].shape,
                    );
                    let f_to =
                        crate::assembly::interface_member_frame(design, i_to, graph.parts[m].shape);
                    match (f_from, f_to) {
                        (Ok(Some(f_from)), Ok(Some(f_to))) => EdgeMotion::Joint {
                            joint: j,
                            from_is_a,
                            f_from,
                            f_to,
                        },
                        _ => EdgeMotion::Fixed(relative(&solved, p, m)),
                    }
                }
                None => EdgeMotion::Fixed(relative(&solved, p, m)),
            };
            tree.push(TreeEdge {
                connector: e.connector,
                parent: p,
                child: m,
                from_is_a: e.a == p,
                motion,
                virtual_mate: None,
            });
        }
        let mut cuts = Vec::new();
        for &ci in &solved.redundant_connectors {
            let conn = &design.connectors[ci];
            if !crate::assembly::connector_is_located(design, conn) || conn.kind.ride().is_some() {
                continue;
            }
            let Some(e) = graph.edges.iter().find(|e| e.connector == ci) else {
                continue;
            };
            let fa =
                crate::assembly::interface_member_frame(design, conn.a, graph.parts[e.a].shape);
            let fb =
                crate::assembly::interface_member_frame(design, conn.b, graph.parts[e.b].shape);
            let (Ok(Some(f_a)), Ok(Some(f_b))) = (fa, fb) else {
                continue;
            };
            let k_inv = if conn.kind.mech_joint().is_some() {
                Transform::IDENTITY
            } else {
                crate::assembly::located_twist(design, conn, &[]).inverse()
            };
            let at = conn
                .kind
                .mech_joint()
                .and_then(|j| design.mech_joints.get(j))
                .map(|m| m.drivers().collect())
                .unwrap_or_default();
            cuts.push(CutEdge {
                connector: ci,
                kind: conn.kind,
                member_a: e.a,
                member_b: e.b,
                f_a,
                f_b,
                k_inv,
                joint: conn.kind.mech_joint(),
                at,
                hinge: conn
                    .kind
                    .mech_joint()
                    .and_then(|j| crate::spring::flexure::for_joint(design, j)),
                path: conn
                    .kind
                    .mech_joint()
                    .and_then(|j| crate::path_rail::of_joint(design, j))
                    .cloned(),
            });
        }
        let couplings = match leaders {
            Some(set) if !graph.racks.is_empty() || !graph.gears.is_empty() => {
                let order = gears::Order { design, set };
                gears::Train::of(design, graph, &tree, &solved).couplings(&order)
            }
            _ => Vec::new(),
        };
        // (The laws of the source order nothing among the gears: a reader of the equations has none of either.)
        let (couplings, coupling_fault) = match leaders {
            Some(_) => match gears::with_laws(design, graph, couplings) {
                Ok(ordered) => (ordered, None),
                Err(d) => (Vec::new(), Some(d)),
            },
            None => (couplings, None),
        };
        (
            FastWalk {
                n,
                ground: graph.ground_stands(),
                tree,
                cuts,
                couplings,
                coupling_fault,
            },
            solved,
        )
    }

    /// Member placements at coordinates `q`.
    pub(crate) fn place(&self, design: &Design, q: &[Vec<f64>]) -> Vec<Option<Transform>> {
        if self.couplings.is_empty() {
            return self.place_with_virtual(design, q, &[]);
        }
        let mut coupled = q.to_vec();
        if self.couple(design, &mut coupled).is_none() {
            return vec![None; self.n];
        }
        self.place_with_virtual(design, &coupled, &[])
    }

    fn place_with_virtual(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
    ) -> Vec<Option<Transform>> {
        let mut p: Vec<Option<Transform>> = vec![None; self.n];
        if self.n > 0 {
            p[0] = Some(self.ground);
        }
        for e in &self.tree {
            Self::place_edge(design, e, q, virtual_q, &mut p);
        }
        p
    }

    /// Independent coordinates before pose constraints, in solver order.
    pub(crate) fn coordinate_sources(&self, design: &Design) -> Vec<(usize, usize)> {
        let mut coordinates = Vec::new();
        for edge in &self.tree {
            if let EdgeMotion::Joint { joint, .. } = edge.motion {
                for k in 0..coordinate_count(design.mech_joints[joint].kind) {
                    coordinates.push((joint, k));
                }
            }
        }
        for c in &self.couplings {
            let Some((_, m)) = c.prescribed else {
                continue;
            };
            let coord = (m.joint, m.component);
            if self.cuts.iter().any(|cut| cut.joint == Some(m.joint))
                && !coordinates.contains(&coord)
            {
                coordinates.push(coord);
            }
        }
        coordinates.retain(|&(j, k)| {
            self.coupling(MotionRef {
                joint: j,
                component: k,
            })
            .is_none()
        });
        coordinates
    }

    pub(crate) fn leads(&self, motion: MotionRef) -> bool {
        self.couplings
            .iter()
            .any(|c| c.prescribed.is_some_and(|(_, m)| m == motion))
    }

    pub(crate) fn coupling(&self, motion: impl Into<MotionRef>) -> Option<&Coupling> {
        let motion = motion.into();
        self.couplings.iter().find(|c| c.follower == motion)
    }

    pub(crate) fn followers_of(&self, joint: usize) -> impl Iterator<Item = &Coupling> {
        self.couplings
            .iter()
            .filter(move |c| c.follower.joint == joint)
    }

    /// None if any follower cannot reach its position. The caller must discard that pose.
    pub(crate) fn couple(&self, design: &Design, q: &mut [Vec<f64>]) -> Option<()> {
        self.couple_from(design, q, 0)
    }

    /// Apply the remaining laws after a coordinate has been moved by hand.
    pub(crate) fn couple_from(
        &self,
        design: &Design,
        q: &mut [Vec<f64>],
        start: usize,
    ) -> Option<()> {
        if self.coupling_fault.is_some() {
            return None;
        }
        for c in self.couplings.get(start..)? {
            c.apply(design, q)?;
        }
        Some(())
    }

    /// Place one tree edge's child from its parent's placement in `p` (left unplaced when
    /// the parent is): the one step of [`Self::place_with_virtual`], shared with the
    /// statics walk's incremental samples so both compute the same numbers.
    fn place_edge(
        design: &Design,
        e: &TreeEdge,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        p: &mut [Option<Transform>],
    ) {
        {
            let Some(pp) = p[e.parent] else { return };
            let rel = match &e.motion {
                EdgeMotion::Fixed(t) => *t,
                EdgeMotion::Joint {
                    joint,
                    from_is_a,
                    f_from,
                    f_to,
                } => {
                    let k = joint_motion(
                        design,
                        *joint,
                        q.get(*joint).map(|v| v.as_slice()).unwrap_or(&[]),
                    );
                    let k = if *from_is_a { k } else { k.inverse() };
                    f_from.compose(&k).compose(&f_to.inverse())
                }
            };
            let rel = if let Some(mate) = &e.virtual_mate {
                let values = virtual_q.get(mate.start..).unwrap_or_default();
                let mut motion = Transform::IDENTITY;
                let mut moved = false;
                for (&axis, &value) in mate.axes.iter().zip(values) {
                    if value != 0.0 {
                        motion = motion.compose(&axis.motion(value));
                        moved = true;
                    }
                }
                if moved {
                    let motion = if e.from_is_a {
                        motion
                    } else {
                        motion.inverse()
                    };
                    mate.parent_frame
                        .compose(&motion)
                        .compose(&mate.parent_frame.inverse())
                        .compose(&rel)
                } else {
                    rel
                }
            } else {
                rel
            };
            p[e.child] = Some(pp.compose(&rel));
        }
    }

    /// The closure residual vector at coordinates `q` (mm; rotations scaled).
    pub(crate) fn residuals(&self, design: &Design, q: &[Vec<f64>]) -> Vec<f64> {
        let p = self.place(design, q);
        let mut r = Vec::new();
        for c in &self.cuts {
            self.loop_rows(design, c, q, &p, &mut r);
        }
        r
    }

    /// The closure equations of one loop, including prescribed coordinates across the cut.
    pub(crate) fn loop_rows(
        &self,
        design: &Design,
        cut: &CutEdge,
        q: &[Vec<f64>],
        p: &[Option<Transform>],
        rows: &mut Vec<f64>,
    ) -> bool {
        if !Self::cut_residuals(cut, p, rows) {
            return false;
        }
        let Some(j) = cut.joint.filter(|_| !design.couples.is_empty()) else {
            return true;
        };
        let mut targets = BTreeSet::new();
        for c in &self.couplings {
            let Some((_, leader)) = c.prescribed else {
                continue;
            };
            if c.follower.joint == j {
                targets.insert(c.follower.component);
            }
            if leader.joint == j && cut.at.get(leader.component).is_none_or(Option::is_none) {
                targets.insert(leader.component);
            }
        }
        if targets.is_empty() {
            return true;
        }
        let mut expected = q.to_vec();
        if self.couple(design, &mut expected).is_none() {
            rows.push(f64::INFINITY);
            return false;
        }
        let got = p[cut.member_a].zip(p[cut.member_b]).and_then(|(a, b)| {
            let rel = a.compose(&cut.f_a).inverse().compose(&b.compose(&cut.f_b));
            read_coordinates(design, j, &rel, expected[j].first().copied())
        });
        for k in targets {
            let delta = got
                .as_ref()
                .and_then(|v| v.get(k))
                .map_or(f64::INFINITY, |x| {
                    let d = x - expected[j][k];
                    if design.mech_joints[j].kind.angular(k) {
                        ROT_SCALE_MM * wrap_angle(d)
                    } else {
                        d
                    }
                });
            rows.push(delta);
        }
        true
    }

    fn backdrive_cuts(&self, design: &Design, q: &mut [Vec<f64>], unknowns: &[(usize, usize)]) {
        for c in &self.couplings {
            let Some((i, m)) = c.prescribed else {
                continue;
            };
            let law = &design.couples[i].law;
            if !matches!(law, couple::Law::Formula(_))
                || !unknowns.contains(&(m.joint, m.component))
            {
                continue;
            }
            let Some(cut) = self.cuts.iter().find(|e| e.joint == Some(c.follower.joint)) else {
                continue;
            };
            let Some(range) = design.motion_coordinate(m.slot(design)).range else {
                continue;
            };
            let placed = self.place(design, q);
            let Some(target) = cut
                .read_all(design, c.follower.joint, &placed, q[c.follower.joint][0])
                .and_then(|v| v.get(c.follower.component).copied())
            else {
                continue;
            };
            let from = q[m.joint][m.component];
            if let Some(x) = law.inverse(from, target, range) {
                q[m.joint][m.component] = x;
            }
        }
    }

    /// Append one cut's closure residuals at placements `p` to `r`; `false` (nothing
    /// appended) when one of its members is unplaced.
    pub(crate) fn cut_residuals(c: &CutEdge, p: &[Option<Transform>], r: &mut Vec<f64>) -> bool {
        let (Some(pa), Some(pb)) = (p[c.member_a], p[c.member_b]) else {
            return false;
        };
        let wa = pa.compose(&c.f_a);
        let wb = pb.compose(&c.f_b);
        let e = c.error(&wa, &wb);
        constrained_components(c.kind, &e, &c.at, r);
        true
    }

    /// Joints downstream in the ordered drive graph, including the starting joint.
    pub(crate) fn downstream(&self, joint: usize) -> BTreeSet<usize> {
        let mut out = BTreeSet::from([joint]);
        for c in &self.couplings {
            if c.sources().any(|m| out.contains(&m.joint)) {
                out.insert(c.follower.joint);
            }
        }
        out
    }

    /// The followers that go with the motion `of` alone, in the order of the train.
    fn followers(&self, of: MotionRef) -> Vec<MotionRef> {
        let mut out = vec![of];
        for c in &self.couplings {
            if c.sources().any(|m| out.contains(&m)) {
                out.push(c.follower);
            }
        }
        out.split_off(1)
    }

    /// What the coordinates of mechanism joint `joint` move: the tree edges they turn (with those of
    /// the pivots that follow it) and every edge below them (in walk order),
    /// and the cuts with a member among their children — every residual they can change.
    pub(crate) fn reach(&self, joint: usize) -> CoordinateReach {
        let driven = self.downstream(joint);
        self.reach_of(
            |e| matches!(e.motion, EdgeMotion::Joint { joint: j, .. } if driven.contains(&j)),
        )
    }

    fn reach_of(&self, turns: impl Fn(&TreeEdge) -> bool) -> CoordinateReach {
        let mut moved = vec![false; self.n];
        let mut edges = Vec::new();
        for (k, e) in self.tree.iter().enumerate() {
            if turns(e) || moved.get(e.parent).copied().unwrap_or(false) {
                if let Some(m) = moved.get_mut(e.child) {
                    *m = true;
                }
                edges.push(k);
            }
        }
        let at = |m: usize| moved.get(m).copied().unwrap_or(false);
        let cuts = (0..self.cuts.len())
            .filter(|&c| at(self.cuts[c].member_a) || at(self.cuts[c].member_b))
            .collect();
        CoordinateReach { edges, cuts }
    }

    /// The loops (cuts) that feel joint `joint` turn: one side of the cut is carried along and
    /// the other is not, or not by the same edge.
    pub(crate) fn felt_by(&self, joint: usize) -> Vec<usize> {
        let driven = self.downstream(joint);
        let mut felt: Vec<_> = self
            .cuts
            .iter()
            .map(|cut| {
                cut.joint.is_some_and(|j| {
                    driven.contains(&j)
                        && self.couplings.iter().any(|c| {
                            c.prescribed.is_some()
                                && (c.follower.joint == j || c.sources().any(|m| m.joint == j))
                        })
                })
            })
            .collect();
        for (k, e) in self.tree.iter().enumerate() {
            if !matches!(e.motion, EdgeMotion::Joint { joint: j, .. } if driven.contains(&j)) {
                continue;
            }
            let below = self.below(k);
            for (felt, c) in felt.iter_mut().zip(&self.cuts) {
                *felt |= below[c.member_a] != below[c.member_b];
            }
        }
        (0..felt.len()).filter(|&c| felt[c]).collect()
    }

    /// Which members hang on tree edge `k`.
    pub(crate) fn below(&self, k: usize) -> Vec<bool> {
        let mut below = vec![false; self.n];
        below[self.tree[k].child] = true;
        for e in &self.tree[k + 1..] {
            below[e.child] |= below[e.parent];
        }
        below
    }

    pub(crate) fn prescribed_turn(&self, design: &Design, j: MotionRef) -> bool {
        design.motion_angular(j.slot(design))
            && self
                .couplings
                .iter()
                .any(|c| c.prescribed.is_some() && (c.follower == j || c.follows(j)))
    }

    /// Per motion, whether to count whole turns, which the frames do not show.
    fn geared(&self, design: &Design) -> Vec<bool> {
        let mut geared = vec![false; design.slot_count()];
        for c in &self.couplings {
            for m in std::iter::once(c.follower).chain(c.sources()) {
                let turned = |e: &TreeEdge| matches!(e.motion,EdgeMotion::Joint {joint,..} if joint==m.joint);
                let slot = m.slot(design);
                if design.motion_angular(slot)
                    && (c.prescribed.is_some() || self.tree.iter().any(turned))
                {
                    // A rest has a single report row but a law can name its other motions.
                    geared.resize(geared.len().max(slot + 1), false);
                    geared[slot] = true;
                }
            }
        }
        geared
    }

    /// How far (mm) the pose `q` is from what its trains ask for: a pivot of `wanted` that follows and stands
    /// elsewhere, a coupled joint that closes a loop and stands in the parts otherwise than in `q`.
    fn off_train(&self, design: &Design, q: &[Vec<f64>], wanted: &[(MotionRef, f64)]) -> f64 {
        let is = |m: MotionRef| m.get(q).copied().unwrap_or(f64::INFINITY);
        if self.couplings.iter().any(|c| c.value(design, q).is_none()) {
            return f64::INFINITY;
        }
        let mut off = (wanted.iter())
            .filter(|(j, _)| self.coupling(*j).is_some())
            .fold(0.0, |m: f64, &(j, v)| m.max((is(j) - v).abs()));
        let tied = |j: usize| {
            self.couplings
                .iter()
                .any(|c| c.follower.joint == j || c.sources().any(|m| m.joint == j))
        };
        if self.cuts.iter().any(|c| c.joint.is_some_and(tied)) {
            let placed = self.place(design, q);
            let mut read = q.to_vec();
            for cut in &self.cuts {
                let Some(j) = cut.joint.filter(|&j| tied(j)) else {
                    continue;
                };
                let guess = MotionRef::from(j).get(q).copied().unwrap_or(0.0);
                let Some(values) = cut.read_all(design, j, &placed, guess) else {
                    return f64::INFINITY;
                };
                for (component, x) in values.into_iter().enumerate() {
                    if !self.prescribed_turn(
                        design,
                        MotionRef {
                            joint: j,
                            component,
                        },
                    ) {
                        read[j][component] = x;
                    }
                }
            }
            for c in &self.couplings {
                let stands = c.follower.get(&read).copied();
                let Some((requested, actual)) = c.value(design, &read).zip(stands) else {
                    return f64::INFINITY;
                };
                let delta = requested - actual;
                let turn = if !design.motion_angular(c.follower.slot(design)) {
                    delta
                } else {
                    wrap_angle(delta)
                };
                off = if turn.is_nan() {
                    f64::INFINITY
                } else {
                    off.max(turn.abs())
                };
            }
        }
        off * ROT_SCALE_MM
    }

    /// Show `seen` the placements with coordinate `c` of joint `j` moved `by` on from
    /// `q`: only what it reaches is placed again. `p` holds the placements at `q`, the same as
    /// `p0`, and does so again afterwards; so does `q`.
    pub(crate) fn nudged(
        &self,
        design: &Design,
        q: &mut [Vec<f64>],
        ((j, c), reach, by): ((usize, usize), &CoordinateReach, f64),
        (p0, p): (&[Option<Transform>], &mut [Option<Transform>]),
        seen: impl FnOnce(&[Option<Transform>]),
    ) -> bool {
        let Some(slot) = q.get_mut(j).and_then(|v| v.get_mut(c)) else {
            return false;
        };
        let saved = *slot;
        *slot = saved + by;
        let mut coupled;
        let moved = if self.couplings.is_empty() {
            &q[..]
        } else {
            coupled = q.to_vec();
            if self.couple(design, &mut coupled).is_none() {
                q[j][c] = saved;
                return false;
            }
            &coupled[..]
        };
        self.sample_edges(design, moved, reach, (p0, p), seen);
        q[j][c] = saved;
        true
    }

    /// Place only the edges reached by a perturbation with follower coordinates already supplied.
    pub(crate) fn sample_edges(
        &self,
        design: &Design,
        moved: &[Vec<f64>],
        reach: &CoordinateReach,
        (p0, p): (&[Option<Transform>], &mut [Option<Transform>]),
        seen: impl FnOnce(&[Option<Transform>]),
    ) {
        for &e in &reach.edges {
            Self::place_edge(design, &self.tree[e], moved, &[], p);
        }
        seen(p);
        for &e in &reach.edges {
            let child = self.tree[e].child;
            p[child] = p0[child];
        }
    }
}

/// A residual row that can carry an observable constraint effort.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StaticsConstraint {
    Closure,
    Driver { joint: usize, component: usize },
    NestLift { connector: usize },
    UnmodeledReaction { connector: usize },
}

/// The ordinary mechanism spanning tree and cut equations, augmented with
/// prescribed coordinates and virtual motions for suspect seated reactions.
pub(crate) struct StaticsWalk {
    walk: FastWalk,
    pub coordinates: Vec<(usize, usize)>,
    pub drivers: Vec<(usize, usize, f64)>,
    pub virtual_count: usize,
    /// The coordinates that a train or a `couple` sets, in its order. They are no unknowns: an independent coordinate
    /// carries them along at [`FastWalk::rates`], whatever law ties them to it.
    pub followers: Vec<MotionRef>,
    /// Per coordinate (independent ones, then virtual ones, then the followers): what it moves by itself, without what
    /// follows it.
    reach: Vec<CoordinateReach>,
}

impl StaticsWalk {
    /// Cuts leaving a shaft free to spin or a rack free to travel on parallel guides.
    fn free_bearings(
        design: &Design,
        placed: &[Option<Transform>],
        graph: &crate::assembly::AssemblyGraph,
        walk: &FastWalk,
        overrides: &[CoordOverride],
    ) -> BTreeSet<usize> {
        if walk.cuts.is_empty() || (graph.secondary_bearings.is_empty() && graph.racks.is_empty()) {
            return BTreeSet::new();
        }
        let axis =
            |member: usize, frame: &Transform| Some(placed.get(member).copied()??.compose(frame));
        let tol = crate::motion_infer::MateTol {
            angle: 1e-7,
            colinear: 1e-8,
            ..Default::default()
        };
        let fixed = crate::retention::bilateral_clusters(design, graph);
        let bodies = |a, b| {
            let (a, b) = (*fixed.get(a)?, *fixed.get(b)?);
            Some((usize::min(a, b), usize::max(a, b)))
        };
        let parallel = |cut: &CutEdge| -> Option<bool> {
            let ends = bodies(cut.member_a, cut.member_b)?;
            let side = axis(cut.member_a, &cut.f_a)?;
            let guides = crate::path_rail::seat::tied(graph).filter(|(_, t)| !t.on_path);
            for (_, t) in guides {
                let Some(e) = walk.tree.iter().find(
                    |e| matches!(e.motion, EdgeMotion::Joint { joint, .. } if joint == t.rail),
                ) else {
                    continue;
                };
                if bodies(e.parent, e.child)? == ends {
                    let EdgeMotion::Joint { f_from, .. } = &e.motion else {
                        return None;
                    };
                    let main = axis(e.parent, f_from)?;
                    return Some(
                        crate::path_rail::line_angle(main.z_axis(), side.z_axis()) <= tol.angle,
                    );
                }
            }
            None
        };
        walk.cuts
            .iter()
            .enumerate()
            .filter_map(|(i, cut)| {
                let held = cut.at.iter().any(Option::is_some)
                    || overrides.iter().any(|o| Some(o.0) == cut.joint);
                if matches!(
                    cut.kind,
                    ConnectorKind::Rail { .. } | ConnectorKind::Slide { .. }
                ) && !held
                    && parallel(cut) == Some(true)
                {
                    return Some(i);
                }
                let pivot = graph.secondary_bearings.get(&cut.connector)?;
                if matches!(cut.kind, ConnectorKind::Pivot { .. }) && held {
                    return None;
                }
                let e = walk.tree.iter().find(|e| e.connector == *pivot)?;
                let EdgeMotion::Joint { f_from, .. } = &e.motion else {
                    return None;
                };
                let shaft = axis(e.parent, f_from)?;
                let bearing = axis(cut.member_a, &cut.f_a)?;
                crate::motion_infer::axes_coaxial(
                    shaft.z_axis(),
                    shaft.trans,
                    bearing.z_axis(),
                    bearing.trans,
                    &tol,
                )
                .then_some(i)
            })
            .collect()
    }

    pub fn new(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        overrides: &[CoordOverride],
        source: crate::span::Span,
    ) -> Result<Self, Diagnostic> {
        // The geometric walk seats legacy mates as rigid transforms. Reject
        // freedoms without a statics coordinate or a seated reaction check.
        for edge in &graph.edges {
            let Some(conn) = design.connectors.get(edge.connector) else {
                continue;
            };
            let modeled = conn.kind.mech_joint().is_some()
                || matches!(
                    conn.kind,
                    ConnectorKind::Nested
                        | ConnectorKind::Dovetail { .. }
                        | ConnectorKind::Bolted { .. }
                        | ConnectorKind::BoltedWithWasher { .. }
                );
            let fixed = conn.removed_dof() == DofSet::ALL
                && conn.intended_free == DofSet::EMPTY
                && conn.kind.ride().is_none();
            if !modeled && !fixed {
                return Err(Diagnostic::error(
                    format!(
                        "spring statics cannot model the free motion of a {} connector",
                        conn.kind.name()
                    ),
                    conn.span,
                )
                .with_code("E0841")
                .with_label(Label::new(source, "statics declared here")));
            }
        }
        let set: Vec<_> = overrides
            .iter()
            .map(|&(joint, component, _)| MotionRef { joint, component }.slot(design))
            .collect();
        let (mut walk, solved) = FastWalk::at(design, graph, &drawn(design), Some(&set));
        if let Some(fault) = walk.coupling_fault.take() {
            return Err(fault);
        }
        let mut coordinates = Vec::new();
        let mut drivers = Vec::new();
        let driver = |joint, component, default| {
            overrides
                .iter()
                .rev()
                .find(|&&(j, c, _)| (j, c) == (joint, component))
                .map(|&(_, _, v)| v)
                .or(default)
        };
        let refuse = |why: String, at| {
            Diagnostic::error(why, at)
                .with_code("E0841")
                .with_label(Label::new(source, "statics declared here"))
        };
        let placed = |j: usize| {
            walk.tree
                .iter()
                .any(|e| matches!(e.motion, EdgeMotion::Joint { joint, .. } if joint == j))
        };
        let in_train = |joint: usize| {
            let teeth = walk.couplings.iter().filter(|c| c.prescribed.is_none());
            teeth
                .flat_map(|c| std::iter::once(c.follower).chain(c.sources()))
                .any(|m| m.joint == joint)
        };
        let ways = gears::RackWays::from_couplings(design, &walk.couplings);
        for (drive, ties) in crate::path_rail::seat::tied(graph) {
            let span = design.rack_drives.get(drive).map_or(source, |d| d.span);
            if !in_train(ties.pivot) || !in_train(ties.rail) {
                return Err(refuse(
                    "statics cannot determine how this pinion and carriage move together".into(),
                    span,
                ));
            }
            ways.checked_range(design, ties.travel(), span)?;
        }
        let free = Self::free_bearings(design, &solved.placements, graph, &walk, overrides);
        for (j, spec) in design.mech_joints.iter().enumerate() {
            if in_train(j)
                && (!placed(j)
                    || !walk.cuts.is_empty() && walk.felt_by(j).iter().any(|i| !free.contains(i)))
            {
                return Err(refuse(
                    "statics cannot resolve the load path through a linkage loop that closes through a gear or rack joint".into(),
                    spec.span,
                ));
            }
        }
        for c in &walk.couplings {
            let Some(spec) = design.mech_joints.get(c.follower.joint) else {
                continue;
            };
            let call = c.prescribed.and_then(|(i, _)| design.couples.get(i));
            if let Some(call) = call {
                if !placed(call.leader.joint) || !placed(call.follower.joint) {
                    return Err(refuse(
                        format!(
                            "statics cannot carry a load from {} to {}: one of them closes a linkage loop",
                            call.names[1], call.names[0]
                        ),
                        call.span,
                    ));
                }
            }
            let at = spec.coordinate(c.follower.component).at;
            if driver(c.follower.joint, c.follower.component, at).is_some() {
                let what = if call.is_some() {
                    "`couple`"
                } else {
                    "gear or rack"
                };
                return Err(refuse(
                    format!("statics cannot use a hold on a {what} follower. Put `at` on just the joint that drives the train"),
                    spec.span,
                ));
            }
        }
        let mut virtual_count = 0;
        for edge in &mut walk.tree {
            if let Some(conn) = design.connectors.get(edge.connector) {
                use VirtualAxis::*;
                let axes: &[_] = match conn.kind {
                    ConnectorKind::Nested => &[NestLift, Spin],
                    kind if kind.table().support => &[Lift, TiltX, TiltY],
                    ConnectorKind::Dovetail { .. } => &[Lift],
                    kind if kind.table().spin => &[Spin],
                    ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. } => {
                        &[Spin]
                    }
                    _ => &[],
                };
                if !axes.is_empty() {
                    let iface = if edge.from_is_a { conn.a } else { conn.b };
                    let frame = graph.parts.get(edge.parent).and_then(|p| {
                        crate::assembly::interface_member_frame(design, iface, p.shape)
                            .ok()
                            .flatten()
                    });
                    let Some(parent_frame) = frame else {
                        return Err(Diagnostic::error(
                            "spring statics requires a located connector frame",
                            conn.span,
                        )
                        .with_code("E0841")
                        .with_label(Label::new(source, "statics declared here")));
                    };
                    edge.virtual_mate = Some(VirtualMate {
                        parent_frame,
                        start: virtual_count,
                        axes,
                    });
                    virtual_count += axes.len();
                }
            }
            let EdgeMotion::Joint { joint, .. } = edge.motion else {
                continue;
            };
            let Some(spec) = design.mech_joints.get(joint) else {
                continue;
            };
            for c in 0..coordinate_count(spec.kind) {
                let follows = |by: &Coupling| {
                    by.follower
                        == MotionRef {
                            joint,
                            component: c,
                        }
                };
                if coordinates.contains(&(joint, c)) || walk.couplings.iter().any(follows) {
                    continue;
                }
                coordinates.push((joint, c));
                if !spec.kind.table().support {
                    if let Some(target) = driver(joint, c, spec.coordinate(c).at) {
                        drivers.push((joint, c, target));
                    }
                }
            }
        }
        for cut in &mut walk.cuts {
            if let Some(j) = cut.joint {
                if design
                    .mech_joints
                    .get(j)
                    .is_some_and(|s| !s.kind.table().support)
                {
                    for (c, a) in cut.at.iter_mut().enumerate() {
                        *a = driver(j, c, *a);
                    }
                }
            }
        }
        let followers: Vec<MotionRef> = walk.couplings.iter().map(|c| c.follower).collect();
        let own = |j: usize| {
            walk.reach_of(|e| matches!(e.motion, EdgeMotion::Joint { joint, .. } if joint == j))
        };
        let virtual_reach = (0..virtual_count).map(|v| {
            walk.reach_of(|e| {
                e.virtual_mate
                    .as_ref()
                    .is_some_and(|m| (m.start..m.start + m.axes.len()).contains(&v))
            })
        });
        let reach = (coordinates.iter().map(|&(j, _)| own(j)))
            .chain(virtual_reach)
            .chain(followers.iter().map(|m| own(m.joint)))
            .collect();
        Ok(Self {
            walk,
            coordinates,
            drivers,
            virtual_count,
            followers,
            reach,
        })
    }

    pub fn geared(&self) -> bool {
        !self.walk.couplings.is_empty()
    }

    /// Whether gears or racks carry loads in it, and whether a `couple` does.
    pub fn carried_by(&self) -> [bool; 2] {
        let couplings = &self.walk.couplings;
        [
            couplings.iter().any(|c| c.prescribed.is_none()),
            couplings.iter().any(|c| c.prescribed.is_some()),
        ]
    }

    /// The offsets for one difference of the motion `m` by itself: on a path both on the piece that ends where it
    /// stands (`before`) or begins there.
    pub fn offsets(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        m: MotionRef,
        h: f64,
        before: bool,
    ) -> Option<[f64; 2]> {
        let v = *m.get(q)?;
        let path = crate::path_rail::of_joint(design, m.joint);
        Some(path.map_or([-h, h], |r| r.frames.0.difference(r.shown(v), h, before).0))
    }

    /// The motion that coordinate `index` of [`Self::delta`] is; `None` for a virtual one.
    pub fn motion(&self, index: usize) -> Option<MotionRef> {
        match self.coordinates.get(index) {
            Some(&(joint, component)) => Some(MotionRef { joint, component }),
            None => index
                .checked_sub(self.coordinates.len() + self.virtual_count)
                .and_then(|k| self.followers.get(k).copied()),
        }
    }

    /// Where the followers of coordinate `index` stand among the coordinates of [`Self::delta`].
    fn followed_by(&self, index: usize) -> Vec<usize> {
        let first = self.coordinates.len() + self.virtual_count;
        if index >= self.coordinates.len() || self.followers.is_empty() {
            return Vec::new();
        }
        let of = self.motion(index).map(|m| self.walk.followers(m));
        let of = of.unwrap_or_default();
        (self.followers.iter().enumerate())
            .filter(|(_, m)| of.contains(m))
            .map(|(k, _)| first + k)
            .collect()
    }

    /// [`FastWalk::rates`] of the independent coordinate `index` at the coupled pose `q`.
    pub fn rates(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        index: usize,
        before: bool,
        needed: &BTreeSet<MotionRef>,
        slopes: &BTreeMap<MotionRef, f64>,
    ) -> Option<(Vec<Vec<f64>>, bool)> {
        let m = self.motion(index)?;
        let (rates, mut jumps) = self.walk.rates(q, m, |c, rates| {
            if !needed.contains(&c.follower) {
                return Some((0., false));
            }
            if let Some((_, leader)) = c.prescribed {
                if let Some(slope) = slopes.get(&c.follower) {
                    return Some((slope * leader.get(rates)?, false));
                }
            }
            c.tangent(design, q, rates, Some(before))
        })?;
        // The geometry itself jumps too where a path that one of them goes along has a joint.
        for m in std::iter::once(m).chain(self.followers.iter().copied()) {
            if *m.get(&rates)? != 0.0 {
                let path = crate::path_rail::of_joint(design, m.joint);
                let at = *m.get(q)?;
                jumps |= path.is_some_and(|r| r.frames.0.difference(r.shown(at), 0.0, before).1);
            }
        }
        Some((rates, jumps))
    }

    /// The `couple` whose law has no one slope at the pose `q` on either side: a function with a corner there.
    pub fn without_slope(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        needed: &BTreeSet<MotionRef>,
    ) -> Option<usize> {
        self.walk
            .couplings
            .iter()
            .filter(|c| needed.contains(&c.follower))
            .find_map(|c| {
                let (i, leader) = c.prescribed?;
                let law = &design.couples.get(i)?.law;
                law.derivative(*leader.get(q)?, false)
                    .is_none()
                    .then_some(i)
            })
    }

    /// How far along `direction` of the independent coordinates, whose train turns at `rates` with it, the pose `q` can go
    /// before a law or a rack ends, at most `most`.
    pub fn room(&self, design: &Design, q: &[Vec<f64>], rates: &[Vec<f64>], most: f64) -> f64 {
        let ends = self.walk.couplings.iter().filter_map(|c| {
            let m = match (c.prescribed, c.inverse) {
                (Some((_, leader)), _) => leader,
                (None, Some(_)) => c.follower,
                (None, None) => return None,
            };
            let (at, rate) = (*m.get(q)?, *m.get(rates)?);
            if rate == 0.0 {
                return None;
            }
            let range = design.motion_coordinate(m.slot(design)).range;
            let mut room = range.map_or(most, |(lo, hi)| {
                let end = if rate > 0. { hi } else { lo };
                ((end - at) / rate).max(0.)
            });
            if let Some((i, _)) = c.prescribed {
                let law = &design.couples.get(i)?.law;
                let knot = law.at_knot(at);
                let end = rate.signum() * f64::INFINITY;
                let mut knots = law.breakpoints(knot.min(end), knot.max(end));
                let next = if rate > 0. {
                    knots.next()
                } else {
                    knots.next_back()
                };
                if let Some(next) = next {
                    room = room.min(0.5 * (next - at) / rate);
                }
            }
            Some(room)
        });
        ends.fold(most, f64::min)
    }

    /// Expand the independent coordinates before placing or measuring any member.
    pub fn couple(&self, design: &Design, q: &mut [Vec<f64>]) -> Option<()> {
        self.walk.couple(design, q)
    }

    pub fn placements(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
    ) -> Vec<Option<Transform>> {
        self.walk.place_with_virtual(design, q, virtual_q)
    }

    /// Also validate the true constrained angles. The small-angle residual
    /// alone can vanish at an inadmissible half turn.
    pub fn closes(&self, placements: &[Option<Transform>]) -> bool {
        self.walk.cuts.iter().all(|c| {
            let a = placements.get(c.member_a).copied().flatten();
            let b = placements.get(c.member_b).copied().flatten();
            let (Some(a), Some(b)) = (a, b) else {
                return false;
            };
            let want = a.compose(&c.f_a).compose(&c.k_inv.inverse());
            let got = b.compose(&c.f_b);
            let (position, angle) = if c.hinge.is_some() || c.path.is_some() {
                closure_residual(c.kind, &Transform::IDENTITY, &c.error(&want, &got))
            } else {
                closure_residual(c.kind, &want, &got)
            };
            position <= 1e-3 && angle <= 1e-6
        })
    }

    pub fn constraints(
        &self,
        q: &[Vec<f64>],
        p: &[Option<Transform>],
        virtual_q: &[f64],
    ) -> Vec<(StaticsConstraint, f64)> {
        self.constraints_with_layout(q, p, virtual_q).0
    }

    /// [`Self::constraints`] with where each cut's rows are (`None`: a member is unplaced,
    /// so it has none) — the layout an incremental sample ([`Self::delta`]) rewrites.
    pub fn constraints_with_layout(
        &self,
        q: &[Vec<f64>],
        p: &[Option<Transform>],
        virtual_q: &[f64],
    ) -> (Vec<(StaticsConstraint, f64)>, ConstraintLayout) {
        let mut out = Vec::new();
        let mut rows = Vec::new();
        let mut cuts = Vec::with_capacity(self.walk.cuts.len());
        for c in &self.walk.cuts {
            let start = out.len();
            let placed = Self::cut_rows(c, p, &mut rows, &mut out);
            cuts.push(placed.then_some((start, out.len() - start)));
        }
        let tail = out.len();
        self.tail_rows(q, virtual_q, &mut out);
        (out, ConstraintLayout { cuts, tail })
    }

    /// The driver rows and the virtual mates' rows, after the cuts' (their count depends
    /// only on the walk's structure).
    fn tail_rows(
        &self,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        out: &mut Vec<(StaticsConstraint, f64)>,
    ) {
        for &(joint, component, at) in &self.drivers {
            if let Some(value) = q.get(joint).and_then(|row| row.get(component)) {
                out.push((StaticsConstraint::Driver { joint, component }, value - at));
            }
        }
        for edge in &self.walk.tree {
            let Some(mate) = &edge.virtual_mate else {
                continue;
            };
            let values = virtual_q.get(mate.start..).unwrap_or_default();
            for (&axis, &value) in mate.axes.iter().zip(values) {
                let connector = edge.connector;
                let kind = match axis {
                    VirtualAxis::NestLift => StaticsConstraint::NestLift { connector },
                    _ => StaticsConstraint::UnmodeledReaction { connector },
                };
                out.push((kind, value));
            }
        }
    }

    /// The rows of one cut at placements `p`, appended to `out`; `false` (nothing
    /// appended) when one of its members is unplaced.
    fn cut_rows(
        c: &CutEdge,
        p: &[Option<Transform>],
        rows: &mut Vec<f64>,
        out: &mut Vec<(StaticsConstraint, f64)>,
    ) -> bool {
        {
            let a = p.get(c.member_a).copied().flatten();
            let b = p.get(c.member_b).copied().flatten();
            let (Some(a), Some(b)) = (a, b) else {
                return false;
            };
            let e = c.error(&a.compose(&c.f_a), &b.compose(&c.f_b));
            rows.clear();
            constrained_components(c.kind, &e, &c.at, rows);
            for (i, &v) in rows.iter().enumerate() {
                let table = c.kind.table();
                let (p, r) = table.rows();
                let mut angular = i >= p;
                let kind = match (c.kind, c.joint, i) {
                    (ConnectorKind::Nested, _, 2) => StaticsConstraint::NestLift {
                        connector: c.connector,
                    },
                    (ConnectorKind::Dovetail { .. }, _, 2)
                    | (
                        ConnectorKind::Nested
                        | ConnectorKind::Bolted { .. }
                        | ConnectorKind::BoltedWithWasher { .. },
                        _,
                        5,
                    ) => StaticsConstraint::UnmodeledReaction {
                        connector: c.connector,
                    },
                    _ if table.support => StaticsConstraint::UnmodeledReaction {
                        connector: c.connector,
                    },
                    (_, Some(joint), _) if i >= p + r => {
                        let Some((component, _)) =
                            c.at.iter()
                                .enumerate()
                                .filter(|(_, a)| a.is_some())
                                .nth(i - p - r)
                        else {
                            return false;
                        };
                        angular = table.motions().get(component).is_some_and(|m| m.angular());
                        StaticsConstraint::Driver { joint, component }
                    }
                    _ => StaticsConstraint::Closure,
                };
                let scale = if angular { ROT_SCALE_MM } else { 1.0 };
                out.push((kind, v / scale));
            }
        }
        true
    }

    /// The members coordinate `index` (a joint coordinate of [`Self::coordinates`], or past
    /// them a virtual one) moves with all that follows it: the children of the tree edges below the edges they turn.
    pub fn moved_by(&self, index: usize) -> impl Iterator<Item = usize> + '_ {
        std::iter::once(index)
            .chain(self.followed_by(index))
            .filter_map(|i| self.reach.get(i))
            .flat_map(|r| r.edges.iter().map(|&e| self.walk.tree[e].child))
    }

    /// The joints whose own coordinate changes when `coordinates` do, ascending: those they are of,
    /// and one that closes a loop when one of them moves only one of its sides.
    pub fn joints_moved_by(&self, design: &Design, coordinates: &BTreeSet<usize>) -> Vec<usize> {
        let own = coordinates.iter().filter_map(|&i| self.coordinates.get(i));
        let parted = |a: usize, b: usize| {
            coordinates.iter().any(|&i| {
                let [a, b] = [a, b].map(|m| self.moved_by(i).any(|moved| moved == m));
                a != b
            })
        };
        let closing = (self.walk.cuts.iter())
            .filter(|c| parted(c.member_a, c.member_b))
            .filter_map(|c| c.joint)
            .flat_map(|j| design.motion_slots(j));
        let followers = (coordinates.iter())
            .flat_map(|&i| self.followed_by(i))
            .filter_map(|i| self.motion(i));
        let all: BTreeSet<usize> = own
            .map(|&(joint, component)| MotionRef { joint, component })
            .chain(followers)
            .map(|m| {
                if design.mech_joints[m.joint].kind.table().support {
                    m.joint
                } else {
                    m.slot(design)
                }
            })
            .chain(closing)
            .collect();
        all.into_iter().collect()
    }

    /// Whether the rows of [`Self::constraints`] can depend on coordinate `index` of [`Self::delta`] itself, or it can
    /// move one of the `watched` members: it is virtual (its own row), a driver (its own row), or it
    /// moves a member of a loop-closing cut or a watched one. A coordinate for which this is
    /// `false` moves only members no row reads — every row and every watched member's
    /// placement is the same, bit for bit, whatever its value (a placement is composed
    /// along the tree path from the root, and such a coordinate turns no edge on the path to
    /// any of them).
    pub fn observes(&self, index: usize, watched: &[bool]) -> bool {
        let Some(m) = self.motion(index) else {
            return true;
        };
        let Some(reach) = self.reach.get(index) else {
            return true;
        };
        (self.drivers.iter()).any(|&(j, c, _)| (j, c) == (m.joint, m.component))
            || !reach.cuts.is_empty()
            || reach.edges.iter().any(|&e| {
                self.walk
                    .tree
                    .get(e)
                    .is_none_or(|edge| watched.get(edge.child).copied().unwrap_or(true))
            })
    }

    /// Trace measured motions back to their inputs in reverse train order.
    pub fn with_followers(
        &self,
        seen: &[bool],
        asked: impl Iterator<Item = MotionRef>,
    ) -> BTreeSet<MotionRef> {
        let mut needed: BTreeSet<_> = seen
            .iter()
            .enumerate()
            .filter_map(|(i, &yes)| self.motion(i).filter(|_| yes))
            .chain(asked)
            .collect();
        for c in self.walk.couplings.iter().rev() {
            if needed.contains(&c.follower) {
                needed.extend(c.sources());
            }
        }
        needed
    }

    /// The placements and constraints after coordinate `index` (a joint coordinate of
    /// [`Self::coordinates`], or past them a virtual one, or past those one of [`Self::followers`]) alone moved, without
    /// what follows it, from the sample
    /// `base_p` / `base_rows` was taken at: `q` / `virtual_q` are the moved coordinates.
    /// Only the members below the edges that coordinate turns are placed again, and only
    /// the cuts between them measured again — the very computation of a full walk
    /// ([`Self::placements`], [`Self::constraints`]) for every number it can change, and
    /// the base's number for every other, so the result is identical to a full sample.
    pub fn delta(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        index: usize,
        (base_p, base_rows, layout): DeltaBase<'_>,
    ) -> (Vec<Option<Transform>>, Vec<(StaticsConstraint, f64)>) {
        let mut p = base_p.to_vec();
        let mut out = base_rows.to_vec();
        let Some(reach) = self.reach.get(index) else {
            let placements = self.placements(design, q, virtual_q);
            let constraints = self.constraints(q, &placements, virtual_q);
            return (placements, constraints);
        };
        for &e in &reach.edges {
            FastWalk::place_edge(design, &self.walk.tree[e], q, virtual_q, &mut p);
        }
        let mut rows = Vec::new();
        let mut cut_out = Vec::new();
        for &ci in &reach.cuts {
            let (Some(c), Some(Some((start, len)))) = (self.walk.cuts.get(ci), layout.cuts.get(ci))
            else {
                continue;
            };
            cut_out.clear();
            Self::cut_rows(c, &p, &mut rows, &mut cut_out);
            if cut_out.len() == *len {
                out[*start..start + len].copy_from_slice(&cut_out);
            }
        }
        out.truncate(layout.tail);
        self.tail_rows(q, virtual_q, &mut out);
        (p, out)
    }
}

/// A full statics sample a one-coordinate move starts from ([`StaticsWalk::delta`]): its
/// placements, its constraint rows and where they are.
pub(crate) type DeltaBase<'a> = (
    &'a [Option<Transform>],
    &'a [(StaticsConstraint, f64)],
    &'a ConstraintLayout,
);

/// Where a statics sample's constraint rows are: each cut's `(start, count)` (`None`:
/// unplaced, no rows), then from `tail` on the driver and virtual-mate rows.
#[derive(Clone, Debug, Default)]
pub(crate) struct ConstraintLayout {
    cuts: Vec<Option<(usize, usize)>>,
    tail: usize,
}

/// What one statics coordinate can move: the tree edges to place again (in walk order:
/// the subtrees below the edges it turns) and the cuts with a member among them.
#[derive(Clone, Debug, Default)]
pub(crate) struct CoordinateReach {
    pub(crate) edges: Vec<usize>,
    pub(crate) cuts: Vec<usize>,
}

/// The relative transform `P[a]⁻¹·P[b]` of two placed members (identity if unplaced).
fn relative(solved: &crate::assembly::SolveResult, a: usize, b: usize) -> Transform {
    match (solved.placement(a), solved.placement(b)) {
        (Some(pa), Some(pb)) => pa.inverse().compose(&pb),
        _ => Transform::IDENTITY,
    }
}

/// Append the constrained components of a closure error `e = W_a⁻¹·W_b` (the second
/// frame seen from the first) for a connector of `kind`: what must be zero for the loop
/// to close (positions in mm, rotations × `ROT_SCALE_MM`). A cut joint with a pose `at`
/// also pins its coordinate.
fn constrained_components(
    kind: ConnectorKind,
    e: &Transform,
    at: &[Option<f64>],
    out: &mut Vec<f64>,
) {
    kind.table().components(e, at, out);
}

/// Which rows of [`constrained_components`] are the components of one vector in the frame the
/// error is read in, with the corresponding frame axes.
fn row_vectors(kind: ConnectorKind) -> [(usize, &'static [usize]); 2] {
    kind.table().vectors()
}

/// An angle wrapped into `(−π, π]`.
pub(crate) fn wrap_angle(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let mut x = a % t;
    if x <= -std::f64::consts::PI {
        x += t;
    } else if x > std::f64::consts::PI {
        x -= t;
    }
    x
}

/// The ACTUAL coordinate values of every mechanism joint in a solved placement: a tree
/// joint's from `solved.coords`; a loop-closing (cut) joint's read back from its two
/// world frames (`E = W_a⁻¹·W_b`: a pivot's turn `atan2(E₁₀, E₀₀)`, a slide's / rail's
/// travel `E.z`, a rest's `(x, y, turn)`). `None` for a joint whose frames are unplaced.
/// Whole turns show only in a pivot of a train of gears ([`geared_pivots`]).
pub fn joint_values(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<Option<Vec<f64>>> {
    values_of(design, graph, solved, &geared_pivots(design, graph))
}

/// Per motion, whether a train or law uses it: its coordinate is then the
/// solver's own count, past any number of whole turns. Empty: there are none.
pub(crate) fn geared_pivots(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<bool> {
    if design.couples.is_empty() && graph.racks.is_empty() && graph.gears.is_empty() {
        return Vec::new();
    }
    let drawn = drawn(design);
    FastWalk::build(design, graph, &drawn).geared(design)
}

/// The coordinates of the modeled pose.
pub(crate) fn drawn(design: &Design) -> Vec<Vec<f64>> {
    (design.mech_joints.iter())
        .map(|m| vec![0.0; coordinate_count(m.kind)])
        .collect()
}

/// [`joint_values`] where the `geared` pivots are known.
pub(crate) fn values_of(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    geared: &[bool],
) -> Vec<Option<Vec<f64>>> {
    let mut out: Vec<Option<Vec<f64>>> = vec![None; design.mech_joints.len()];
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(j) = conn.kind.mech_joint() else {
            continue;
        };
        let (Some(wa), Some(wb)) = (
            crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a),
            crate::assembly::world_interface_frame(design, graph, solved, conn.b, e.b),
        ) else {
            continue;
        };
        let m = wa.inverse().compose(&wb);
        let coords = solved.coords.get(j);
        if coords.is_some_and(|q| !conn.kind.table().accepts(q)) {
            continue;
        }
        let guess = coords.and_then(|q| q.first().copied());
        let Some(mut read) = read_coordinates(design, j, &m, guess) else {
            continue;
        };
        for (component, x) in read.iter_mut().enumerate() {
            let m = MotionRef {
                joint: j,
                component,
            };
            if let (Some(true), Some(count)) = (geared.get(m.slot(design)), m.get(&solved.coords)) {
                if design
                    .couples
                    .iter()
                    .any(|c| c.leader == m || c.follower == m)
                {
                    *x = *count;
                    continue;
                }
                let turns = (count - *x) / std::f64::consts::TAU;
                *x += std::f64::consts::TAU * turns.round();
            }
        }
        out[j] = Some(read);
    }
    out
}

/// The coordinates of mechanism joint `j` read from the motion `m` between its two frames
/// ([`joint_motion`] the other way round). On a path the one near `guess`.
pub(crate) fn read_coordinates(
    design: &Design,
    j: usize,
    m: &Transform,
    guess: Option<f64>,
) -> Option<Vec<f64>> {
    let kind = design.mech_joints.get(j)?.kind;
    if let Some(rail) = kind.path() {
        let r = design.path_rails.get(rail)?;
        return Some(vec![r.coordinate(m, guess.unwrap_or(m.trans[2]))]);
    }
    kind.table().read(m)
}

/// A coordinate `x` of joint `spec` as its range has it: a pivot's turn is the same a full turn
/// further, so it is taken nearest to the middle of the range.
pub(crate) fn near_range(spec: &crate::ir::MechJoint, x: f64) -> f64 {
    near_component(spec, 0, x)
}

pub(crate) fn near_component(spec: &crate::ir::MechJoint, c: usize, x: f64) -> f64 {
    match spec.coordinate(c).range {
        Some((lo, hi)) if spec.kind.table().periodic(c) => {
            let mid = (lo + hi) / 2.0;
            mid + wrap_angle(x - mid)
        }
        _ => x,
    }
}

/// `E0777` for every ranged joint whose solved coordinate lies outside its range (a
/// dependent joint the drivers push past its stop), with the value.
pub fn range_diagnostics(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.mech_joints.is_empty() {
        return out;
    }
    // A rest holds by the part's weight: its support must face UP (the ground's +Z) within
    // 45°, else nothing keeps the part on it. That the solved part really TOUCHES its
    // support is measured with the kernel (`retention::prove_retention`, E0786): coincident
    // locator frames say nothing about where the solids are.
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(joint) = conn.kind.mech_joint().filter(|_| conn.kind.table().support) else {
            continue;
        };
        let Some(w) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)
        else {
            continue;
        };
        let up = w.z_axis()[2];
        if up < std::f64::consts::FRAC_1_SQRT_2 - 1e-9 {
            if let Some(spec) = design.mech_joints.get(joint) {
                out.push(
                    crate::diag::Diagnostic::error(
                        format!(
                            "this `rest` support faces {:.1}° away from up (the ground's +Z): \
                             a part only set down stays on a support that faces up within 45°. \
                             Fasten it (`screw`, `glue`, …) or turn the support's locator so its \
                             +Z points up out of the support",
                            up.clamp(-1.0, 1.0).acos().to_degrees()
                        ),
                        spec.span,
                    )
                    .with_code("E0775"),
                );
            }
        }
    }
    let geared = geared_pivots(design, graph);
    let is_geared = |joint, component| {
        geared
            .get(MotionRef { joint, component }.slot(design))
            .copied()
            .unwrap_or(false)
    };
    for (j, v) in (values_of(design, graph, solved, &geared).into_iter()).enumerate() {
        let spec = &design.mech_joints[j];
        let Some(v) = v else {
            if spec.kind.table().may_be_singular()
                && graph.edges.iter().any(|e| {
                    design
                        .connectors
                        .get(e.connector)
                        .and_then(|c| c.kind.mech_joint())
                        == Some(j)
                })
            {
                out.push(
                    Diagnostic::error(
                        "the joint coordinates are singular or the middle of three turns is outside -80° to 80°",
                        spec.span,
                    )
                    .with_code("E0626"),
                );
            }
            continue;
        };
        for (c, (&x, coordinate)) in v.iter().zip(spec.coordinates()).enumerate() {
            let Some((lo, hi)) = coordinate.range else {
                continue;
            };
            let x = if is_geared(j, c) {
                x
            } else {
                near_component(spec, c, x)
            };
            if x < lo - 1e-7 || x > hi + 1e-7 {
                let show = |v: f64| reported(design, j, c, v);
                let name = if spec.kind.table().motions().len() > 1 {
                    design.motion_name(
                        crate::ir::MotionRef {
                            joint: j,
                            component: c,
                        }
                        .slot(design),
                    )
                } else {
                    spec.kind.form().to_owned()
                };
                out.push(
                    crate::diag::Diagnostic::error(
                        format!(
                        "in this pose the `{}` is at {}, outside its range {} .. {}: the other \
                         {} push it past its stop",
                        name,
                        show(x),
                        show(lo),
                        show(hi),
                        match is_geared(j,c) {
                            true => "gears and racks of its train",
                            false => "joints of its loop",
                        }
                    ),
                        spec.span,
                    )
                    .with_code("E0777"),
                );
            }
        }
    }
    out
}

/// The `rack_drive`s that no EMITTED deliverable couples (pipeline, beside
/// [`crate::ride::emitted_diagnostics`]): `E0526`, the carriage's travel would turn the pinion
/// nowhere. Another deliverable that reuses some of the machine's parts beside the whole machine is
/// a partial view, not a split; an assembly that is built but never emitted couples nothing.
/// `graphs`: one per emitted root, nested sub-assemblies flattened. Deterministic (drive order, then
/// graph order).
pub(crate) fn split_drive_diagnostics(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for law in &design.couples {
        if !graphs
            .iter()
            .any(|g| law.in_graph(&couple::joints(design, g)))
        {
            out.push(law.conflict(
                "both motions must be in one emitted assembly",
                design.mech_joints[law.leader.joint].span,
            ));
        }
    }
    for (k, d) in design.rack_drives.iter().enumerate() {
        let seats = || {
            graphs
                .iter()
                .flat_map(|g| &g.racks)
                .filter(|s| s.drive == k)
        };
        // (What is wrong with one that has all joints is told where it is asked.)
        if seats().any(|s| matches!(s.ties, Ok(_) | Err(NoTies::Wrong(..)))) {
            continue;
        }
        let why = seats().find_map(|s| match (&s.ties, &s.on) {
            (Err(NoTies::Untied(why) | NoTies::Taken(why)), _) => Some(why.clone()),
            (Err(NoTies::Absent { joint: true }), [rack, _]) => {
                let rail = match design.path_rails.iter().any(|r| r.path == d.path) {
                    true => "its `rail_along`",
                    false => "the joint that goes along its rack",
                };
                let mut both = [rail, "the pinion's `pivot`"];
                if rack.is_none() {
                    both.reverse();
                }
                let [held, missing] = both;
                Some(format!(
                    "this assembly holds {held} but not {missing} (a part it joins is \
                     emitted as another deliverable, or left out of this one), and no emitted \
                     assembly holds both, so the carriage's travel turns the pinion nowhere: the \
                     two joints of a `rack_drive` must be in the same assembly — \
                     emit the track, the carriage and the pinion in one `assembly(..)`"
                ))
            }
            _ => None,
        });
        out.extend(why.map(|why| {
            Diagnostic::error(format!("`rack_drive`: {why}"), d.span).with_code("E0526")
        }));
    }
    out
}

/// The check of every `rack_drive` whose rack and pinion are in `graph`, in the placed pose
/// `solved` ([`crate::path_rail::drive_geometry`]): `E0526` when the pinion is not on the
/// rack's pitch line (its axis across the rack, on its pivot's axis, its centre at the pitch
/// point's `s`, each within [`ON_RACK_MM`] at the pinion's size; its centre the pitch radius
/// (+ half a module at most, − a quarter, its flanks clear of the rack's) from the pitch line, its face over
/// the rack's) or the carriage's range takes it off the rack's teeth
/// ([`crate::path_rail::RackDrive::off_teeth`]), `E0527` when its teeth do not mesh the
/// rack's in phase (a tooth further off the middle of its gap than the backlash its centre
/// offset leaves). A drive that `graph` does not have all of is left to the
/// pipeline's check over every emitted deliverable ([`split_drive_diagnostics`]: `E0526`
/// when no emitted assembly holds both).
pub fn rack_drive_diagnostics(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let ways = gears::RackWays::of(design, graph);
    for seat in &graph.racks {
        let Some(d) = design.rack_drives.get(seat.drive) else {
            continue;
        };
        let bad = |msg: String| {
            Diagnostic::error(format!("`rack_drive`: {msg}"), d.span).with_code("E0526")
        };
        let ties = match &seat.ties {
            Ok(ties) => ties,
            Err(NoTies::Wrong(why, at)) => {
                let mut wrong = bad(why.clone());
                wrong.span = at.unwrap_or(d.span);
                out.push(wrong);
                continue;
            }
            // A partial view, or a drive coupled nowhere. Which one depends on EVERY emitted
            // deliverable, so the pipeline decides it ([`split_drive_diagnostics`]): never skipped
            // silently.
            Err(NoTies::Absent { .. } | NoTies::Untied(_) | NoTies::Taken(_)) => continue,
        };
        let range = match ways.checked_range(design, ties.travel(), d.span) {
            Ok(range) => range,
            Err(error) => {
                out.push(error);
                continue;
            }
        };
        let pose = match drive_pose(design, graph, solved, seat, ties) {
            Ok(x) => x,
            Err(why) => {
                out.push(bad(why));
                continue;
            }
        };
        let Some(g) = crate::path_rail::drive_geometry(d, &pose) else {
            out.push(bad(format!(
                "the rack's pitch line cannot be evaluated at s = {:.4}mm",
                pose.s
            )));
            continue;
        };
        let m = d.module;
        let r = d.pitch_radius();
        // An angle counts by how far it moves the gear's farthest point.
        let (axis_mm, pivot_mm) = (g.axis_tilt * d.reach(), g.pivot_tilt * d.reach());
        if axis_mm > ON_RACK_MM {
            out.push(bad(format!(
                "the pinion's axis is {:.4}° off the rack's face-width direction (across the \
                 rack, perpendicular to its pitch line and to its teeth), {axis_mm:.4}mm at its \
                 teeth: they would not run along the rack's — turn the pinion so its axis lies \
                 along the rack's face width (within {ON_RACK_MM}mm)",
                g.axis_tilt.to_degrees()
            )));
            continue;
        }
        if pivot_mm > ON_RACK_MM || g.pivot_off > ON_RACK_MM {
            out.push(bad(format!(
                "the gear does not turn about its `pivot`: its axis is {:.4}° ({pivot_mm:.4}mm at \
                 its teeth) and {:.4}mm off the pivot's — the pivot's frames must sit on the \
                 gear's axis (within {ON_RACK_MM}mm)",
                g.pivot_tilt.to_degrees(),
                g.pivot_off
            )));
            continue;
        }
        if g.along.abs() > ON_RACK_MM {
            out.push(bad(format!(
                "the pinion's centre is {:.4}mm along the path from the rack's pitch point at the \
                 carriage's s = {:.4}mm: put the pinion at the same s as the pitch point (x, y, \
                 0) the rack was laid with",
                g.along, g.s
            )));
            continue;
        }
        if g.offset.abs() > 0.5 * m + 1e-9 {
            out.push(bad(format!(
                "the pinion's pitch circle (radius {r:.4}mm = module · teeth / 2) is {:.4}mm \
                 {} the rack's pitch line at s = {:.4}mm: its centre must sit the pitch radius \
                 from the pitch line along the teeth's direction (dx, dy), plus at most {:.4}mm \
                 (half a module) of backlash offset",
                g.offset.abs(),
                if g.offset > 0.0 { "clear of" } else { "into" },
                g.s,
                0.5 * m
            )));
            continue;
        }
        // A tooth reaches a module past the pitch line, a gap a quarter of one further.
        if -g.offset > 0.25 * m + ON_RACK_MM {
            out.push(bad(format!(
                "the pinion is pressed into the rack at s = {:.4}mm: its pitch circle reaches \
                 {:.4}mm past the rack's pitch line, more than the {:.4}mm (a quarter of the \
                 module) between the tips and the roots, so its teeth would cut into the rack's \
                 root whatever the backlash — move its centre away from the rack",
                g.s,
                -g.offset,
                0.25 * m
            )));
            continue;
        }
        if -g.backlash > 2.0 * ON_RACK_MM {
            let pinions = match d.gear_backlash {
                0.0 => String::new(),
                own => format!(" and the pinion's of {own:.4}mm"),
            };
            out.push(bad(format!(
                "the pinion is pressed into the rack at s = {:.4}mm: its pitch circle reaches \
                 {:.4}mm past the rack's pitch line, so its flanks overlap the rack teeth's by \
                 {:.4}mm (the rack's own backlash of {:.4}mm{pinions} counted) — move its centre away from \
                 the rack, or give `rack_along` more backlash",
                g.s, -g.offset, -g.backlash, d.rack_backlash
            )));
            continue;
        }
        if g.face_overlap <= 0.0 {
            out.push(bad(format!(
                "the pinion's face misses the rack's by {:.4}mm across the rack (its face width \
                 runs along the pinion's axis): move the pinion along its axis over the rack",
                -g.face_overlap
            )));
            continue;
        }
        let rail_joint = design.mech_joints.get(ties.rail);
        if let Some(range) = range {
            let [lo, hi] = crate::path_rail::teeth::way_of(ties, range);
            let half = d.pitch() / 2.0;
            let off = match d.off_teeth(&g, lo, hi) {
                None => None,
                Some(crate::path_rail::OffTeeth::Unreadable { s }) => Some(format!(
                    "the rack's pitch line cannot be evaluated at s = {s:.4}mm"
                )),
                // (Beside a straight rack: in the coordinate of the joint.)
                Some(crate::path_rail::OffTeeth::Off {
                    past_last, edge, ..
                }) if !ties.on_path => {
                    let form = rail_joint.map_or("rail", |m| m.kind.form());
                    let at = |s: f64| shown_value(design, ties.rail, ties.way * (s - ties.home));
                    let (from, to) = (at(lo).min(at(hi)), at(lo).max(at(hi)));
                    Some(format!(
                        "the range {from:.4}mm .. {to:.4}mm of the `{form}` takes the pinion off the rack: at \
                         {:.4}mm it passes the middle of the gap beyond the rack's {} tooth, where the rack ends — lay \
                         the rack's teeth over the whole way (`rack_along`'s s0 .. s1; a rack that is printed in pieces is one \
                         `rack_along`, cut apart), or end the range there",
                        at(edge),
                        if past_last { "last" } else { "first" }
                    ))
                }
                Some(crate::path_rail::OffTeeth::Off {
                    past_last: true,
                    edge,
                    ..
                }) => Some(format!(
                    "the carriage's range s = {lo:.4}mm .. {hi:.4}mm takes the pinion past the \
                     rack's last tooth (at s = {:.4}mm): {} its contact passes the middle of the \
                     gap after that tooth, where the rack ends (half a tooth pitch, {half:.4}mm, \
                     past it), and the range runs on to s = {hi:.4}mm — lay the rack's teeth \
                     over the whole travel (`rack_along`'s s0 .. s1; a rack that is printed in pieces is \
                     one `rack_along`, cut apart) or end the `rail_along`'s \
                     range by s = {edge:.4}mm",
                    d.rack_s1,
                    if edge <= lo + 1e-9 {
                        format!("from the range's start s = {lo:.4}mm")
                    } else {
                        format!("at s = {edge:.4}mm")
                    },
                )),
                Some(crate::path_rail::OffTeeth::Off {
                    past_last: false,
                    by,
                    edge,
                    ..
                }) => Some(format!(
                    "the carriage's range s = {lo:.4}mm .. {hi:.4}mm takes the pinion before the \
                     rack's first tooth (at s = {:.4}mm): at the range's start its contact lies \
                     {by:.4}mm of rolling before that tooth, more than half a tooth pitch \
                     ({half:.4}mm, the middle of the gap before it, where the rack ends), and {} \
                     — lay the rack's teeth over the whole travel (`rack_along`'s s0 .. s1) or \
                     start the `rail_along`'s range at s = {edge:.4}mm",
                    d.rack_s0,
                    if edge >= hi - 1e-9 {
                        "never reaches the rack inside the range".to_string()
                    } else {
                        format!("reaches the rack only at s = {edge:.4}mm")
                    },
                )),
                Some(crate::path_rail::OffTeeth::Shifted { excess, end, off }) => Some(format!(
                    "the rack goes all round its loop, but its teeth do not close: its last tooth \
                     (at s = {:.4}mm) stands {excess:.4}mm of rolling more than a tooth pitch \
                     before its first, so each lap shifts them by that against the pinion's. Over \
                     the carriage's range s = {lo:.4}mm .. {hi:.4}mm a rack tooth comes to sit \
                     {off:.4}mm off the middle of the pinion's gap (toward s = {end:.4}mm), more \
                     than the {:.4}mm the backlash leaves — size the loop so its pitch line rolls \
                     a whole number of tooth pitches a lap, leave more backlash, or keep the range \
                     to fewer laps",
                    d.rack_s1,
                    0.5 * g.backlash
                )),
            };
            if let Some(msg) = off {
                let mut diag = bad(msg);
                if let Some(m) = rail_joint {
                    diag = diag.with_label(Label::new(m.span, "the carriage's range"));
                }
                out.push(diag);
            }
        }
        if g.phase.abs() > g.play() {
            let pitch = d.pitch();
            out.push(
                Diagnostic::error(
                    format!(
                        "`rack_drive`: the pinion meshes the rack out of phase at s = {:.4}mm: a \
                         rack tooth sits {:.4}mm ({:.3} of a tooth pitch) off the middle of the \
                         pinion's gap, more than the {:.4}mm the backlash leaves{} — turn the \
                         pinion {:.4}° about its axis (or move the rack's first tooth s0 by \
                         {:.4}mm)",
                        g.s,
                        g.phase.abs(),
                        g.phase.abs() / pitch,
                        0.5 * g.backlash,
                        if g.phase.abs() > 0.35 * pitch {
                            ": a tooth on a tooth"
                        } else {
                            ""
                        },
                        (g.phase / r).to_degrees(),
                        g.phase
                    ),
                    d.span,
                )
                .with_code("E0527"),
            );
        }
    }
    out
}

/// Every mechanism joint's coordinates, filled from `coords` where given and the pose
/// value otherwise.
pub fn full_coords(design: &Design, coords: &[Vec<f64>]) -> Vec<Vec<f64>> {
    (0..design.mech_joints.len())
        .map(|j| match coords.get(j) {
            Some(q) if q.len() == coordinate_count(design.mech_joints[j].kind) => q.clone(),
            _ => pose_value(design, j),
        })
        .collect()
}

/// SOLVE the mechanism's joint coordinates for one pose: every joint with an `at` (and
/// every `overrides` entry) is a DRIVER held at its value; every other coordinate of a
/// spanning-tree joint is moved so every loop-closing connector closes. The drivers move from
/// the modeled pose to their `at` (the BUILT pose) and from there to their `overrides`, and the
/// linkage is followed on the way ([`follow`]), so that it does not end on another branch than
/// the one it is on. Each jump runs a damped Gauss-Newton (Levenberg-Marquardt) with a
/// finite-difference Jacobian and a dense in-crate solver. Bounded, deterministic.
pub fn solve_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    overrides: &[CoordOverride],
) -> PoseSolution {
    if crate::spring_statics::requested(design) {
        match crate::spring_statics::solve(design, graph, overrides) {
            Ok(Some(result)) => return result.pose,
            Ok(None) => {}
            Err(diagnostic) => {
                // Keep the actual geometric closure for diagnostics when
                // the physical equilibrium cannot be placed.
                let mut pose = solve_geometric_pose(design, graph, overrides);
                pose.converged = false;
                pose.statics_diagnostic = Some(diagnostic);
                return pose;
            }
        }
    }
    solve_geometric_pose(design, graph, overrides)
}

/// [`solve_pose`] with the driver of `route` at `v`.
pub fn solve_pose_on(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    route: &Route,
    v: f64,
) -> PoseSolution {
    let overrides = route.overrides(v);
    if crate::spring_statics::requested(design) {
        return solve_pose(design, graph, &overrides);
    }
    geometric_pose(design, graph, &overrides, Some(route))
}

pub(crate) fn solve_geometric_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    overrides: &[CoordOverride],
) -> PoseSolution {
    geometric_pose(design, graph, overrides, None)
}

/// `route`: the one whose [`Route::overrides`] these are.
fn fixed_coordinates(design: &Design) -> Vec<Vec<bool>> {
    design
        .mech_joints
        .iter()
        .map(|m| m.drivers().map(|a| a.is_some()).collect())
        .collect()
}

fn geometric_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    overrides: &[CoordOverride],
    route: Option<&Route>,
) -> PoseSolution {
    let drawn = drawn(design);
    let mut fixed = fixed_coordinates(design);
    let set: Vec<usize> = overrides
        .iter()
        .map(|&(joint, component, _)| MotionRef { joint, component }.slot(design))
        .collect();
    let walk = FastWalk::led_by(design, graph, &drawn, &set);
    // No pivot of a train is moved from where it was asked to be: such a pose is not reached.
    let judged = |mut pose: PoseSolution, wanted: &[(MotionRef, f64)]| {
        if !walk.couplings.is_empty() {
            let off = walk.off_train(design, &pose.coords, wanted);
            pose.residual = pose.residual.max(off);
            pose.converged &= off <= CONVERGED_MM * 1e3;
        }
        pose
    };
    let mut wanted: Vec<(MotionRef, f64)> = (walk.couplings.iter())
        .filter(|c| set.is_empty() || c.is_held(design, &set))
        .filter_map(|c| {
            Some((
                c.follower,
                design.motion_coordinate(c.follower.slot(design)).at?,
            ))
        })
        .collect();
    // The coordinate of a joint that closes a loop is read from the parts around it.
    let read = |q: &[Vec<f64>], all: &mut [Vec<f64>], which: &dyn Fn(usize, usize) -> bool| {
        let placed = walk.place(design, q);
        for cut in &walk.cuts {
            let Some(j) = cut.joint else { continue };
            if !(0..all[j].len()).any(|c| which(j, c)) {
                continue;
            }
            let guess = all[j].first().copied().unwrap_or(0.0);
            if let Some(read) = cut.read_all(design, j, &placed, guess) {
                for (c, (v, x)) in all[j].iter_mut().zip(read).enumerate() {
                    if which(j, c)
                        && !walk.prescribed_turn(
                            design,
                            MotionRef {
                                joint: j,
                                component: c,
                            },
                        )
                    {
                        *v = standing_at(&design.mech_joints[j], c, x);
                    }
                }
            }
        }
    };
    let to = full_coords(design, &[]);
    let mut first = drawn.clone();
    read(&drawn, &mut first, &|j, c| fixed[j][c]);
    let leg = Leg::new(design, &walk, fixed.clone(), first, to.clone());
    let mut work = Work::of_a_pose();
    let even = || leg.ramp(drawn.clone());
    let (mut built, stop) = match leg.follow(&drawn, &mut work, &even) {
        Ok(q) => (q, None),
        Err(end) => {
            let NotFollowed { s, why, beyond, .. } = end;
            let drivers = leg.drivers_of(&end.parting).into_iter();
            let at = drivers
                .flat_map(|j| (0..fixed[j].len()).map(move |c| (j, c)))
                .filter(|&(j, c)| fixed[j][c])
                .map(|(j, c)| (j, c, leg.driver(j, c, s)))
                .collect();
            (even(), Some(Stop { why, at, beyond }))
        }
    };
    if overrides.is_empty() {
        return judged(leg.solution(built, stop), &wanted);
    }

    // From a pose that does not close nothing can be followed: from the drawn one, then.
    let closed = leg.closes(&built) && walk.couple(design, &mut built).is_some();
    let mut from = if closed { built } else { drawn };
    let mut to = if closed { from.clone() } else { to };
    let tree = from.clone();
    read(&tree, &mut from, &|j, c| {
        let asked = overrides.iter().any(|&(k, i, _)| (k, i) == (j, c));
        asked && !(closed && fixed[j][c])
    });
    // (A pivot that gears turn, or that turns them, is not at the same place a whole turn on: they are elsewhere.)
    let counted =
        match design.couples.is_empty() && graph.gears.is_empty() && graph.racks.is_empty() {
            true => Vec::new(),
            false => walk.geared(design),
        };
    for &(j, c, v) in overrides {
        if let (Some(from), Some(to), Some(f)) = (
            from.get(j).and_then(|q| q.get(c)),
            to.get_mut(j).and_then(|q| q.get_mut(c)),
            fixed.get_mut(j).and_then(|q| q.get_mut(c)),
        ) {
            let m = MotionRef {
                joint: j,
                component: c,
            };
            let whole = counted.get(m.slot(design)).copied().unwrap_or(false);
            *to = if whole {
                v
            } else {
                asked(&design.mech_joints[j], c, *from, v)
            };
            *f = true;
            wanted.push((m, *to));
        }
    }
    let motion = |from: &[Vec<f64>], to: Vec<Vec<f64>>| {
        Leg::new(design, &walk, fixed.clone(), from.to_vec(), to)
    };
    let leg = motion(&from, to.clone());
    let even = || leg.ramp(from.clone());
    if !closed {
        return judged(leg.solution(even(), None), &wanted);
    }
    let mut work = Work::of_a_pose();
    // A long way goes on from its last mark.
    let mut marked = None;
    if let (Some(route), Some(&(j, c, _))) = (route, overrides.last()) {
        if let Some(q) = leg.even_jumps(&from, &mut work) {
            return judged(leg.solution(q, None), &wanted);
        }
        let mark = route.mark((from[j][c], to[j][c]), &from, |end| {
            let mut to = to.clone();
            to[j][c] = end;
            motion(&from, to)
        });
        marked = mark.map(|(at, mut q)| {
            q[j][c] = at;
            (motion(&q, to.clone()).at_once(), q)
        });
    }
    let (rest, start) = match &marked {
        Some((rest, q)) => (rest, q),
        None => (&leg, &from),
    };
    match rest.follow(start, &mut work, &even) {
        Ok(q) => judged(rest.solution(q, None), &wanted),
        Err(NotFollowed { s, why, beyond, .. }) => {
            let at = (overrides.iter())
                .map(|&(j, c, _)| (j, c, rest.driver(j, c, s)))
                .collect();
            judged(
                leg.solution(even(), Some(Stop { why, at, beyond })),
                &wanted,
            )
        }
    }
}

/// The coordinate of joint `spec` read as `x` off two frames: a pivot's turn shows there only up
/// to whole turns, so it is taken in its range.
fn standing_at(spec: &crate::ir::MechJoint, c: usize, x: f64) -> f64 {
    if holds(spec, c, x) {
        x
    } else {
        near_component(spec, c, x)
    }
}

/// The value `v` asked for of joint `spec`, which stands at `x`. A turn that is not in the range
/// was read off frames as well: the one next to `x` is meant.
fn asked(spec: &crate::ir::MechJoint, c: usize, x: f64, v: f64) -> f64 {
    let next = x + wrap_angle(v - x);
    let meant = match spec.coordinate(c).range {
        _ if !spec.kind.table().periodic(c) => true,
        Some(_) => holds(spec, c, v),
        None => (next - x).abs() > 1e-9,
    };
    if meant {
        v
    } else {
        next
    }
}

/// Whether `x` is in the range of joint `spec`.
fn holds(spec: &crate::ir::MechJoint, c: usize, x: f64) -> bool {
    (spec.coordinate(c).range).is_some_and(|(lo, hi)| x >= lo - 1e-9 && x <= hi + 1e-9)
}

/// The forward-difference Jacobian (row-major, `m × n`) of the residuals `r0` at `q`
/// (`walk.residuals(q)`), each unknown with its [`FastWalk::reach`].
///
/// A column moves one unknown: only the edges it reaches are placed again and only the
/// cuts it reaches measured again — the very computation of a full walk for every residual
/// it can change; every other residual is `r0`'s own, whose difference `(r − r) / h` is the
/// `+0` the column starts at. So a finite `r0` gives the full walk's Jacobian bit for bit
/// (a non-finite one, whose differences are NaN, takes the full walks).
pub(crate) fn jacobian(
    design: &Design,
    walk: &FastWalk,
    q: &[Vec<f64>],
    of: (&[(usize, usize)], &[CoordinateReach]),
    r0: &[f64],
) -> Vec<f64> {
    jacobian_by(design, walk, q, of, r0, FD_STEP)
}

/// [`jacobian`] with the difference taken over the step `by`. (A row that does not change is `+0`
/// for a step back as well.)
fn jacobian_by(
    design: &Design,
    walk: &FastWalk,
    q: &[Vec<f64>],
    (unknowns, reach): (&[(usize, usize)], &[CoordinateReach]),
    r0: &[f64],
    by: f64,
) -> Vec<f64> {
    let (m, n) = (r0.len(), unknowns.len());
    let mut jac = vec![0.0; m * n];
    // A table endpoint or a rack stop may only admit the inward difference.
    let step = |(j, k): (usize, usize)| {
        if walk.couplings.is_empty() {
            return by;
        }
        let mut trial = q.to_vec();
        trial[j][k] += by;
        if walk.couple(design, &mut trial).is_some() {
            by
        } else {
            -by
        }
    };
    let mut qq = q.to_vec();
    // (Without an unknown there is no column: the check below would call itself for ever.)
    if n > 0 && reach.len() == n && r0.iter().all(|v| v.is_finite()) {
        let p0 = walk.place(design, q);
        // Where each cut's residuals are in `r0` (`None`: unplaced, none).
        let mut layout = Vec::with_capacity(walk.cuts.len());
        let mut rows = Vec::new();
        for c in &walk.cuts {
            let start = rows.len();
            let placed = FastWalk::cut_residuals(c, &p0, &mut rows);
            layout.push(placed.then_some((start, rows.len() - start)));
        }
        if rows.len() == m {
            let mut p = p0.clone();
            let mut cut = Vec::new();
            for (k, (&unknown, reach)) in unknowns.iter().zip(reach).enumerate() {
                if reach.cuts.is_empty() {
                    continue;
                }
                let by = step(unknown);
                walk.nudged(design, &mut qq, (unknown, reach, by), (&p0, &mut p), |p| {
                    for &ci in &reach.cuts {
                        let (Some(edge), Some(Some((start, len)))) =
                            (walk.cuts.get(ci), layout.get(ci))
                        else {
                            continue;
                        };
                        cut.clear();
                        if FastWalk::cut_residuals(edge, p, &mut cut) && cut.len() == *len {
                            for (i, v) in cut.iter().enumerate() {
                                jac[(start + i) * n + k] = (v - r0[start + i]) / by + 0.0;
                            }
                        }
                    }
                });
            }
            // Debug builds check every column against the full walks.
            debug_assert!(
                jac.iter()
                    .zip(&jacobian_by(design, walk, q, (unknowns, &[]), r0, by))
                    .all(|(a, b)| a.to_bits() == b.to_bits()),
                "an incremental loop-solver Jacobian differs"
            );
            return jac;
        }
    }
    for (k, &(j, c)) in unknowns.iter().enumerate() {
        let by = step((j, c));
        let saved = qq[j][c];
        qq[j][c] = saved + by;
        let r1 = walk.residuals(design, &qq);
        qq[j][c] = saved;
        for i in 0..m.min(r1.len()) {
            jac[i * n + k] = (r1[i] - r0[i]) / by + 0.0;
        }
    }
    jac
}

/// Damped Gauss-Newton on the unknown coordinates (in place), at most `iterations` steps;
/// how many it took.
pub(crate) fn levenberg_marquardt(
    design: &Design,
    walk: &FastWalk,
    q: &mut [Vec<f64>],
    (unknowns, reach): (&[(usize, usize)], &[CoordinateReach]),
    iterations: usize,
) -> usize {
    let n = unknowns.len();
    walk.backdrive_cuts(design, q, unknowns);
    let mut r = walk.residuals(design, q);
    let mut cost: f64 = r.iter().map(|v| v * v).sum();
    let mut lambda = 1e-6;
    for taken in 0..iterations {
        if r.iter().all(|v| v.abs() <= CONVERGED_MM) {
            return taken;
        }
        let m = r.len();
        let jac = jacobian(design, walk, q, (unknowns, reach), &r);
        // Normal equations: (JᵀJ + λ·diag(JᵀJ) + ε) Δ = −Jᵀr.
        let mut jtj = vec![0.0; n * n];
        let mut jtr = vec![0.0; n];
        for i in 0..m {
            let row = &jac[i * n..(i + 1) * n];
            for a in 0..n {
                if row[a] == 0.0 {
                    continue;
                }
                jtr[a] += row[a] * r[i];
                for b in 0..n {
                    jtj[a * n + b] += row[a] * row[b];
                }
            }
        }
        let mut improved = false;
        for _ in 0..12 {
            let mut a = jtj.clone();
            for d in 0..n {
                a[d * n + d] += lambda * jtj[d * n + d] + 1e-12;
            }
            let rhs: Vec<f64> = jtr.iter().map(|v| -v).collect();
            let Some(delta) = solve_dense(&a, &rhs, n) else {
                lambda *= 10.0;
                continue;
            };
            let mut trial = q.to_vec();
            for (k, &(j, c)) in unknowns.iter().enumerate() {
                trial[j][c] += delta[k];
            }
            let reverses = walk.couplings.iter().any(|c| {
                let Some((i, m)) = c.prescribed else {
                    return false;
                };
                let law = &design.couples[i].law;
                if !matches!(law, couple::Law::Formula(_)) {
                    return false;
                }
                let (a, b) = (q[m.joint][m.component], trial[m.joint][m.component]);
                a != b
                    && (design
                        .motion_coordinate(m.slot(design))
                        .range
                        .is_some_and(|(lo, hi)| b < lo || b > hi)
                        || law
                            .bounds(a.min(b), a.max(b))
                            .is_none_or(|v| v.slope.lo < 0. && v.slope.hi > 0.))
            });
            if reverses {
                lambda *= 10.;
                continue;
            }
            let rt = walk.residuals(design, &trial);
            let ct: f64 = rt.iter().map(|v| v * v).sum();
            if ct.is_finite() && ct < cost {
                for (dst, src) in q.iter_mut().zip(trial) {
                    *dst = src;
                }
                r = rt;
                cost = ct;
                lambda = (lambda / 10.0).max(1e-12);
                improved = true;
                break;
            }
            lambda *= 10.0;
        }
        if !improved {
            return taken + 1;
        }
    }
    iterations
}

/// Solve the dense `n × n` system `a·x = b` (Gaussian elimination, partial pivoting).
/// `None` when singular.
pub(crate) fn solve_dense(a: &[f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut m = a.to_vec();
    let mut x = b.to_vec();
    for col in 0..n {
        let mut piv = col;
        for row in (col + 1)..n {
            if m[row * n + col].abs() > m[piv * n + col].abs() {
                piv = row;
            }
        }
        if m[piv * n + col].abs() < 1e-300 {
            return None;
        }
        if piv != col {
            for k in 0..n {
                m.swap(col * n + k, piv * n + k);
            }
            x.swap(col, piv);
        }
        let d = m[col * n + col];
        for row in (col + 1)..n {
            let f = m[row * n + col] / d;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                m[row * n + k] -= f * m[col * n + k];
            }
            x[row] -= f * x[col];
        }
    }
    for col in (0..n).rev() {
        let mut v = x[col];
        for k in (col + 1)..n {
            v -= m[col * n + k] * x[k];
        }
        x[col] = v / m[col * n + col];
        if !x[col].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// An unbounded coordinate used to place a member needs an independent
/// closure equation, with the drives at their chosen values.
pub(crate) fn loose_link(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Option<(usize, usize)> {
    if !graph.edges.iter().any(|e| {
        matches!(
            design.connectors[e.connector].kind,
            ConnectorKind::Motions { .. }
        ) && !solved.redundant_connectors.contains(&e.connector)
    }) {
        return None;
    }
    let walk = FastWalk::build(design, graph, &solved.coords);
    let mut unknowns = Vec::new();
    for e in &walk.tree {
        let EdgeMotion::Joint { joint, .. } = e.motion else {
            continue;
        };
        let spec = &design.mech_joints[joint];
        if matches!(spec.kind, MechKind::Motions(_)) {
            for i in 0..coordinate_count(spec.kind) {
                let c = spec.coordinate(i);
                let motion = MotionRef {
                    joint,
                    component: i,
                };
                if c.range.is_none() && c.at.is_none() && walk.coupling(motion).is_none() {
                    unknowns.push((joint, i));
                }
            }
        }
    }
    let first = unknowns.first().copied()?;
    let residuals = walk.residuals(design, &solved.coords);
    let (m, n) = (residuals.len(), unknowns.len());
    if m < n || m.checked_mul(n).is_none() {
        return Some(first);
    }
    let reach: Vec<_> = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
    let jac = jacobian(
        design,
        &walk,
        &solved.coords,
        (&unknowns, &reach),
        &residuals,
    );
    let rank = numeric_rank(&jac, m, n);
    if rank < n {
        Some(first)
    } else {
        None
    }
}

/// The numeric rank of a row-major `m × n` matrix (Gaussian elimination with full
/// column pivot search per step; tolerance relative to the largest entry).
pub(crate) fn numeric_rank(a: &[f64], m: usize, n: usize) -> usize {
    let mut w = a.to_vec();
    let scale = w.iter().fold(0.0_f64, |s, v| s.max(v.abs()));
    if scale == 0.0 {
        return 0;
    }
    let tol = scale * 1e-7;
    let mut rank = 0;
    let mut used = vec![false; m];
    for col in 0..n {
        let mut best = None;
        let mut best_v = tol;
        for row in 0..m {
            if !used[row] && w[row * n + col].abs() > best_v {
                best_v = w[row * n + col].abs();
                best = Some(row);
            }
        }
        let Some(p) = best else { continue };
        used[p] = true;
        rank += 1;
        for row in 0..m {
            if row == p {
                continue;
            }
            let f = w[row * n + col] / w[p * n + col];
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                w[row * n + k] -= f * w[p * n + k];
            }
        }
    }
    rank
}

// ---------------------------------------------------------------------------
// The CHECK VIEW: conservative, cheap geometry for the assembly checks
// ---------------------------------------------------------------------------

/// The design the assembly CHECKS run on (collision, insertion, motion, access) when it
/// has printed threads or screws — the same IR with:
///
/// - every `printed_thread` lowered as its MAJOR-diameter cylinder and every
///   `printed_thread_hole` cutter as its ROOT-diameter cylinder (one pitch outside the
///   entry to the depth). Both make the parts SUPERSETS of their real material (the
///   screw is never thinner, the hole never wider), so every collision / clearance
///   verdict is conservative — and helical B-splines are not booleaned hundreds of times.
///   A screw's engagement is proven analytically (`screw`), not by these cylinders.
/// - every SCREWED part (the part of a `screw` that turns, [`screwed_members`]: the thread
///   side unless `turning(…)` says otherwise) replaced, after lowering, by its
///   TURN ENVELOPE (`turn_envelope_bands`): its final angle is not controlled (a hex
///   head stops anywhere), so it is checked at every angle at once. So is what is fixed to it ([`turning`]).
///
/// The view keeps its deliverable explicit (`scope_root`), since rewritten thread
/// subtrees leave unreferenced nodes behind. Real geometry (exports, the retention
/// proofs) never uses it. Of the obligations, only the two forms a superset cannot pass
/// optimistically are measured on it — a lower bound on a clearance (`clearance(a, b) >=
/// x`) and an upper bound on a pair's interference (`interference(a, b) <= v`),
/// [`crate::discharge::conservative_on_check_view`]; every other obligation (volume /
/// mass / weight, FEM, the opposite bounds) is measured on the real parts
/// ([`crate::discharge::discharge_with_check_view`]). A design with no printed thread is
/// returned unchanged (byte-identical checks).
pub fn check_view(design: &Design) -> Design {
    view(design, false)
}

/// The SUBSET check view for the RETENTION proofs (is a part STOPPED by another one?):
/// supersets would be optimistic there, so every `printed_thread` lowers as its ROOT
/// cylinder up to where its tip chamfer cuts below the root, every `printed_thread_hole`
/// cutter as its MAJOR cylinder (one pitch outside the entry to the depth) fused with its
/// 45° entry countersink, and every screwed part as its TURN CORE (the material it keeps at
/// every angle, [`turn_core_bands`]) — each a subset of the real part, so a part proven
/// stopped by them is stopped by the real ones.
pub fn retention_view(design: &Design) -> Design {
    view(design, true)
}

fn view(design: &Design, subset: bool) -> Design {
    if design.threads.is_empty() {
        return design.clone();
    }
    let root = crate::history::assembly_root(design);
    let mut d = design.clone();
    d.scope_root = d.scope_root.or(root);
    d.check_view = true;
    d.view_subset = subset;
    for t in &design.threads {
        let r = crate::printed_thread::feature_radii(t);
        let q = crate::units::Quantity::mm;
        match t.kind {
            crate::ir::ThreadKind::Screw => {
                // The subset stops where the tip chamfer cuts below the root radius.
                let (rr, len) = if subset {
                    (r.bottom, screw_core_length(t))
                } else {
                    (r.major, t.length)
                };
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * rr),
                        height: q(len),
                    };
                    s.inputs.clear();
                }
            }
            crate::ir::ThreadKind::Hole => {
                if subset {
                    // The real cutter less its groove: the major-diameter rod one pitch
                    // outside the entry to the depth AND the 45° entry countersink —
                    // a superset of the real cutter (the part keeps less).
                    if let Some((rod, csk)) = hole_rod_and_countersink(&d, t, &r) {
                        if let Some(s) = d.shapes.get_mut(t.shape.0) {
                            s.inputs = vec![rod, csk];
                        }
                        continue;
                    }
                }
                // Reuse the builder's first child (a smaller id: inputs stay ordered) as
                // the cylinder, and turn the root into a translate one pitch outward.
                let Some(child) = d
                    .shapes
                    .get(t.shape.0)
                    .and_then(|s| s.inputs.first().copied())
                else {
                    continue;
                };
                // A cutter whose construction is not the builder's: on the subset view one
                // cylinder that holds the countersink too (its radius is at most major +
                // pitch).
                let rr = if subset { r.major + t.pitch } else { r.bottom };
                if let Some(c) = d.shapes.get_mut(child.0) {
                    c.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * rr),
                        height: q(t.length + t.pitch),
                    };
                    c.inputs.clear();
                }
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Translate {
                        dx: q(0.0),
                        dy: q(0.0),
                        dz: q(-t.pitch),
                    };
                    s.inputs = vec![child];
                }
            }
        }
    }
    d
}

/// How far along a printed SCREW thread (from its start, mm) its material reaches out to the
/// root radius all around: up to where the 45° tip chamfer of `printed_thread::build` cuts
/// below it (the tip face is `0.1 · pitch` inside the root, so the last `0.1 · pitch` is
/// thinner). The subset views keep the root cylinder only this far.
fn screw_core_length(t: &crate::ir::ThreadFeature) -> f64 {
    (t.length - 0.1 * t.pitch).max(0.0)
}

/// The rod and the entry countersink of a printed HOLE cutter as `printed_thread::build`
/// records it: `fuse(cut(rod, groove), countersink)`, the rod the major-diameter cylinder from
/// one pitch outside the entry to the depth, the countersink the 45° cone from radius
/// `major + pitch` one pitch outside the entry down into the hole. `None` when the IR is not
/// that construction.
fn hole_rod_and_countersink(
    d: &Design,
    t: &crate::ir::ThreadFeature,
    r: &crate::printed_thread::Radii,
) -> Option<(crate::ir::ShapeId, crate::ir::ShapeId)> {
    use crate::ir::ShapeKind as K;
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * (1.0 + b.abs());
    let root = d.shapes.get(t.shape.0)?;
    let (K::Fuse, [threaded, csk]) = (&root.kind, root.inputs.as_slice()) else {
        return None;
    };
    let cut = d.shapes.get(threaded.0)?;
    let (K::Cut, Some(&rod)) = (&cut.kind, cut.inputs.first()) else {
        return None;
    };
    let lowered_from = |id: crate::ir::ShapeId| -> Option<&crate::ir::Shape> {
        let s = d.shapes.get(id.0)?;
        match s.kind {
            K::Translate { dx, dy, dz }
                if dx.value == 0.0 && dy.value == 0.0 && near(dz.value, -t.pitch) =>
            {
                d.shapes.get(s.inputs.first()?.0)
            }
            _ => None,
        }
    };
    match lowered_from(rod)?.kind {
        K::Cylinder { diameter, height }
            if near(diameter.value, 2.0 * r.major) && near(height.value, t.length + t.pitch) => {}
        _ => return None,
    }
    match lowered_from(*csk)?.kind {
        K::Cone { base_diameter, .. } if near(base_diameter.value, 2.0 * (r.major + t.pitch)) => {}
        _ => return None,
    }
    Some((rod, *csk))
}

/// One coaxial band of a turn envelope, in the thread frame: radius `r` over `z0..z1`,
/// empty inside `r_in` (`0`: a solid band; a nut's band keeps its threaded bore empty).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnvelopeBand {
    pub z0: f64,
    pub z1: f64,
    pub r: f64,
    pub r_in: f64,
}

/// The TURN ENVELOPE of the solid `member` about the axis `frame` (a transform in the
/// member's own coordinates whose `+Z` is the turn axis): coaxial bands that together
/// contain every point the solid sweeps when it turns about that axis. Traced from the IR,
/// conservatively:
///
/// - `cylinder` / `cone` / `sphere` / an `extrude` of a rect, regular or polygon profile
///   whose axis is parallel to the turn axis: exactly its largest distance from the axis
///   (a vertex of the polygon, the rim of the disc) over its axial extent;
/// - any other placement of those, and a `box`: the box of its corners (the radial
///   distance is convex, so its maximum over a box is at a corner);
/// - `cut` / `shell` / `bore_hole`: the base (they only remove material) — a `cut` by a
///   `printed_thread_hole` cutter on the turn axis also keeps the hole's minor bore empty
///   (the cutter holds it at every angle: a nut turned on a stud never sweeps through the
///   stud); `intersect`: the first operand's bands, each clipped to the span and radius
///   every other operand's own bands hold ([`clip_bands`]) — the intersection lies inside
///   each of them, so a shape cut down out of a tall helper body is bounded where it
///   really is, not over the helper's whole length; `fuse` / `union`: every operand; a
///   fillet / chamfer: its base, each band grown by the radius along the axis (a concave
///   fillet adds material next to a step) and its kept-empty bore shrunk by it;
/// - a `printed_thread`: its major cylinder; a `printed_thread_hole` cutter: its major
///   cylinder and, one pitch outside its entry, its countersink's widest radius.
///
/// Anything else (a sweep, a loft, an import, a pattern, a mirror) cannot be bounded
/// here: `Err` with the reason, and the caller reports the turn as unchecked.
pub fn turn_envelope_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
) -> Result<Vec<EnvelopeBand>, String> {
    let bands = envelope_bands(design, member, frame, None)?;
    if bands.is_empty() {
        return Err("it has no solid primitive".into());
    }
    Ok(bands)
}

/// [`turn_envelope_bands`] with the subtree `exclude` (every occurrence of that shape in
/// the construction) left out — empty when nothing else is left.
fn envelope_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
    exclude: Option<crate::ir::ShapeId>,
) -> Result<Vec<EnvelopeBand>, String> {
    let to_axis = frame.inverse();
    let cap = 4 * design.shapes.len() + 16;
    let mut budget = cap;
    let mut bands = trace_envelope(
        design,
        member,
        Transform::IDENTITY,
        0.0,
        &to_axis,
        exclude,
        &mut budget,
        0,
    )?;
    // Each band is a kernel cylinder (and a cut, for a kept-empty bore) when the view is
    // built: bore splits may not multiply that work past the trace's own budget.
    if bands.len() > cap {
        return Err("its turn envelope splits into too many bands".into());
    }
    // Deterministic order (by z, then radius) — the trace order is a stack's.
    bands.sort_by(|a, b| {
        a.z0.total_cmp(&b.z0)
            .then(a.z1.total_cmp(&b.z1))
            .then(a.r.total_cmp(&b.r))
            .then(a.r_in.total_cmp(&b.r_in))
    });
    Ok(bands)
}

/// The bore a `cut` tool keeps empty at every angle about the turn axis: `(z0, z1, r)` in
/// the axis frame when the tool is a `printed_thread_hole` cutter (through `move` /
/// `rotate`) on the turn axis — its minor bore over its depth, where the cutter is solid
/// (the rod inside its groove's bottom). `None` for any other tool.
fn thread_hole_bore(
    design: &Design,
    tool: crate::ir::ShapeId,
    local: Transform,
    to_axis: &Transform,
) -> Option<(f64, f64, f64)> {
    use crate::ir::ShapeKind as K;
    let (mut id, mut local) = (tool, local);
    for _ in 0..=design.shapes.len() {
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            if t.kind != crate::ir::ThreadKind::Hole {
                return None;
            }
            let r = crate::printed_thread::feature_radii(t).bottom;
            let g = to_axis.compose(&local);
            let (z0, z1) = coaxial_span(&g, 0.0, t.length)?;
            // `coaxial_span` admits a tiny tilt / offset: shrink the bore by the cutter
            // axis's worst drift from the turn axis over its depth (plus a margin), so the
            // kept-empty bore is never wider than the cutter really is at every angle.
            let drift = [g.apply([0.0, 0.0, 0.0]), g.apply([0.0, 0.0, t.length])]
                .iter()
                .map(|c| (c[0] * c[0] + c[1] * c[1]).sqrt())
                .fold(0.0, f64::max);
            return Some((z0, z1, r - drift - 1e-4));
        }
        let shape = design.shapes.get(id.0)?;
        let next = *shape.inputs.first()?;
        local = match shape.kind {
            K::Translate { dx, dy, dz } => {
                local.compose(&Transform::translation(dx.value, dy.value, dz.value))
            }
            K::Rotate { ax, ay, az, angle } => local.compose(&Transform::rotation(
                ax.value,
                ay.value,
                az.value,
                angle.value,
            )?),
            _ => return None,
        };
        id = next;
    }
    None
}

/// `bands` with the bore `(z0, z1, r)` kept empty: each band split at the bore's ends, its
/// part along the bore emptied inside `r` (dropped when the bore holds all of it).
fn empty_bore(bands: Vec<EnvelopeBand>, (z0, z1, r): (f64, f64, f64)) -> Vec<EnvelopeBand> {
    const EPS: f64 = 1e-9;
    let mut out = Vec::with_capacity(bands.len() + 2);
    for b in bands {
        let (lo, hi) = (b.z0.max(z0), b.z1.min(z1));
        if hi - lo <= EPS || r <= b.r_in {
            out.push(b);
            continue;
        }
        if lo - b.z0 > EPS {
            out.push(EnvelopeBand { z1: lo, ..b });
        }
        if r < b.r - EPS {
            out.push(EnvelopeBand {
                z0: lo,
                z1: hi,
                r_in: r,
                ..b
            });
        }
        if b.z1 - hi > EPS {
            out.push(EnvelopeBand { z0: hi, ..b });
        }
    }
    out
}

/// One band `(z0, z1, r)` that holds every band of `bands` — whatever material they bound
/// lies inside it. `None` for no bands at all: they bound nothing, so they bound no
/// INTERSECTION either (the caller then leaves that operand out instead of emptying the
/// intersection on a trace that found no primitive).
fn bands_bound(bands: &[EnvelopeBand]) -> Option<(f64, f64, f64)> {
    let mut it = bands.iter();
    let first = it.next()?;
    let (mut z0, mut z1, mut r) = (first.z0, first.z1, first.r);
    for b in it {
        z0 = z0.min(b.z0);
        z1 = z1.max(b.z1);
        r = r.max(b.r);
    }
    Some((z0, z1, r))
}

/// `bands` clipped to the bound `(z0, z1, r)`: each band cut down to that span and radius,
/// dropped when nothing of it is left (its radius down inside its own kept-empty bore
/// included: the band then holds no material the bound keeps). Still a SUPERSET of an
/// intersection both bound.
fn clip_bands(bands: Vec<EnvelopeBand>, (z0, z1, r): (f64, f64, f64)) -> Vec<EnvelopeBand> {
    const EPS: f64 = 1e-9;
    bands
        .into_iter()
        .filter_map(|b| {
            let band = EnvelopeBand {
                z0: b.z0.max(z0),
                z1: b.z1.min(z1),
                r: b.r.min(r),
                r_in: b.r_in,
            };
            (band.z1 - band.z0 > EPS && band.r - band.r_in > EPS).then_some(band)
        })
        .collect()
}

/// How many on-axis thread-hole cuts may nest in one turned part ([`trace_envelope`]
/// recurses once per nested one); deeper is untraced (`W0771`), never a stack overflow.
const MAX_BORE_NESTING: usize = 32;

/// The envelope bands of the subtree `root` placed by `local` (member coordinates), its
/// bands grown by `grow` (the fillets above it), in the axis frame `to_axis`. `depth`: how
/// many on-axis thread-hole cuts enclose `root` ([`MAX_BORE_NESTING`]).
#[allow(clippy::too_many_arguments)]
fn trace_envelope(
    design: &Design,
    root: crate::ir::ShapeId,
    local: Transform,
    grow: f64,
    to_axis: &Transform,
    exclude: Option<crate::ir::ShapeId>,
    budget: &mut usize,
    depth: usize,
) -> Result<Vec<EnvelopeBand>, String> {
    use crate::ir::ShapeKind as K;
    if depth > MAX_BORE_NESTING {
        return Err("its threaded holes are nested too deeply to trace".into());
    }
    let mut bands: Vec<EnvelopeBand> = Vec::new();
    // (shape, its transform into member coordinates, the axial growth from fillets)
    let mut stack: Vec<(crate::ir::ShapeId, Transform, f64)> = vec![(root, local, grow)];
    while let Some((id, local, grow)) = stack.pop() {
        if *budget == 0 {
            return Err("the construction tree is too large to trace".into());
        }
        *budget -= 1;
        if Some(id) == exclude {
            continue;
        }
        let shape = design
            .shapes
            .get(id.0)
            .ok_or("a shape that was never built")?;
        let g = to_axis.compose(&local);
        let mut push_band = |z0: f64, z1: f64, r: f64| {
            bands.push(EnvelopeBand {
                z0: z0.min(z1) - grow,
                z1: z0.max(z1) + grow,
                r,
                r_in: 0.0,
            })
        };
        // A printed screw thread: its major cylinder (in its own builder frame). A hole
        // cutter: its major cylinder from one pitch outside the entry to the depth, and above
        // the entry its 45° countersink (radius up to major + pitch).
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            let r = crate::printed_thread::feature_radii(t).major;
            if t.kind == crate::ir::ThreadKind::Hole {
                let (a, b, rr) = disc_band(&g, r + t.pitch, -t.pitch, 0.0);
                push_band(a, b, rr);
            }
            let (a, b, rr) = disc_band(&g, r, 0.0, t.length);
            push_band(a, b, rr);
            continue;
        }
        let inputs = &shape.inputs;
        match &shape.kind {
            K::Translate { dx, dy, dz } => {
                let t = local.compose(&Transform::translation(dx.value, dy.value, dz.value));
                if let Some(&i) = inputs.first() {
                    stack.push((i, t, grow));
                }
            }
            K::Rotate { ax, ay, az, angle } => {
                let r = Transform::rotation(ax.value, ay.value, az.value, angle.value)
                    .ok_or("a rotate with a zero axis")?;
                if let Some(&i) = inputs.first() {
                    stack.push((i, local.compose(&r), grow));
                }
            }
            K::Cylinder { diameter, height } => {
                let (a, b, r) = disc_band(&g, diameter.value / 2.0, 0.0, height.value);
                push_band(a, b, r);
            }
            K::Cone {
                base_diameter,
                top_diameter,
                height,
            } => {
                let r = base_diameter.value.max(top_diameter.value) / 2.0;
                let (a, b, rr) = disc_band(&g, r, 0.0, height.value);
                push_band(a, b, rr);
            }
            K::Sphere { diameter } => {
                let c = g.apply([0.0, 0.0, 0.0]);
                let r = diameter.value / 2.0;
                push_band(c[2] - r, c[2] + r, (c[0] * c[0] + c[1] * c[1]).sqrt() + r);
            }
            K::Box { dx, dy, dz } => {
                let (x, y, z) = (dx.value, dy.value, dz.value);
                let (a, b, r) = corner_band(&g, &box_corners([0.0, 0.0, 0.0], [x, y, z]));
                push_band(a, b, r);
            }
            K::Extrude { profile, height } => {
                let h = height.value;
                let prof = design
                    .profiles
                    .get(profile.0)
                    .ok_or("a profile that was never built")?;
                match prof {
                    crate::ir::Profile::Circle { d } => {
                        let (a, b, r) = disc_band(&g, d.value / 2.0, 0.0, h);
                        push_band(a, b, r);
                    }
                    crate::ir::Profile::Rect { .. }
                    | crate::ir::Profile::Regular { .. }
                    | crate::ir::Profile::Polygon { .. } => {
                        let pts = crate::geom::profile_polygon(prof, shape.span)
                            .map_err(|d| d.message)?;
                        let mut corners = Vec::with_capacity(2 * pts.len());
                        for (x, y) in pts {
                            corners.push([x, y, 0.0]);
                            corners.push([x, y, h]);
                        }
                        let (a, b, r) = corner_band(&g, &corners);
                        push_band(a, b, r);
                    }
                    crate::ir::Profile::Text(text) => {
                        let b = text.bounds().ok_or("a text without letters")?;
                        let corners = box_corners([b.min.0, b.min.1, 0.0], [b.max.0, b.max.1, h]);
                        let (a, b, r) = corner_band(&g, &corners);
                        push_band(a, b, r);
                    }
                    _ => return Err("an extrude of a profile whose outline is not traced".into()),
                }
            }
            K::Union | K::Fuse => {
                for &i in inputs {
                    stack.push((i, local, grow));
                }
            }
            K::Cut | K::CutOpt => {
                // A thread hole cut on the turn axis keeps its bore empty in the base's bands
                // (the fillets above shrink it by their growth: they may fill a corner next
                // to it); every other tool only removes material.
                let Some(&base) = inputs.first() else {
                    continue;
                };
                let bores: Vec<(f64, f64, f64)> = inputs
                    .iter()
                    .skip(1)
                    .filter_map(|&tool| thread_hole_bore(design, tool, local, to_axis))
                    .map(|(z0, z1, r)| (z0 + grow, z1 - grow, r - grow))
                    .filter(|&(z0, z1, r)| z1 > z0 && r > 0.0)
                    .collect();
                if bores.is_empty() {
                    stack.push((base, local, grow));
                    continue;
                }
                let mut sub = trace_envelope(
                    design,
                    base,
                    local,
                    grow,
                    to_axis,
                    exclude,
                    budget,
                    depth + 1,
                )?;
                for bore in bores {
                    sub = empty_bore(sub, bore);
                }
                bands.extend(sub);
            }
            K::Intersect => {
                let Some(&base) = inputs.first() else {
                    continue;
                };
                // An intersection lies inside EVERY operand, not only the first: each
                // further operand's own envelope bounds it too ([`bands_bound`]), so the
                // first operand's bands are clipped to those bounds. Taking the first
                // operand alone is sound but can be wildly loose — a tall helper box
                // intersected down to a 2 mm block would otherwise bound the block over
                // the helper's whole length. An operand the tracer cannot bound (or whose
                // trace is empty: no bound at all) simply does not clip.
                let clips: Vec<(f64, f64, f64)> = if depth >= MAX_BORE_NESTING {
                    Vec::new()
                } else {
                    inputs
                        .iter()
                        .skip(1)
                        .filter_map(|&other| {
                            let traced = trace_envelope(
                                design,
                                other,
                                local,
                                grow,
                                to_axis,
                                exclude,
                                budget,
                                depth + 1,
                            );
                            bands_bound(traced.ok()?.as_slice())
                        })
                        .collect()
                };
                if clips.is_empty() {
                    stack.push((base, local, grow));
                    continue;
                }
                let mut sub = trace_envelope(
                    design,
                    base,
                    local,
                    grow,
                    to_axis,
                    exclude,
                    budget,
                    depth + 1,
                )?;
                for clip in clips {
                    sub = clip_bands(sub, clip);
                }
                bands.extend(sub);
            }
            K::BoreHole { .. } | K::Shell { .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow));
                }
            }
            K::Fillet { radius } | K::FilletIn { radius } | K::FilletEdges { radius, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow + radius.value));
                }
            }
            K::Chamfer { distance }
            | K::ChamferIn { distance }
            | K::ChamferEdges { distance, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow + distance.value));
                }
            }
            other => {
                return Err(format!(
                    "it contains a `{}` the envelope tracer cannot bound",
                    shape_kind_label(other)
                ))
            }
        }
    }
    Ok(bands)
}

/// The TURN CORE of the solid `member` about the axis `frame`: material it keeps at EVERY
/// angle of a turn about that axis — a subset of the solid (the retention proofs use it: a
/// part stopped by the core is stopped by the solid at any angle). Returned as `(keep,
/// remove)`: the core is the union of the `keep` bands minus the union of the `remove`
/// bands. Traced from the IR:
///
/// - a coaxial `cylinder` keeps its radius; a coaxial, centred `extrude` of a regular
///   profile its inscribed radius (a hex head: half its width across flats); a coaxial
///   circle extrude its radius — anything else keeps nothing (an omission only shrinks a
///   subset);
/// - `fuse` / `union`: every operand; `cut(a, b, …)`: `a`'s core minus the turn ENVELOPES
///   of the tools — nothing when a tool cannot be bounded; `bore_hole`: its blank's core
///   minus the coaxial bore — nothing when the bore is not on the turn axis; `intersect`,
///   patterns, sweeps …: nothing;
/// - a fillet / chamfer of radius `r`: its base's bands shortened by `r` at both ends;
/// - a `printed_thread`: its root cylinder up to where its tip chamfer cuts below the root.
pub fn turn_core_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
) -> (Vec<EnvelopeBand>, Vec<EnvelopeBand>) {
    let core = trace_core(design, member, frame);
    (core.keep, core.remove)
}

/// What is traced of a solid at every angle about an axis.
struct TracedCore {
    /// [`turn_core_bands`].
    keep: Vec<EnvelopeBand>,
    remove: Vec<EnvelopeBand>,
    /// Something the solid is made of was left out.
    left_out: bool,
    /// Where threads are in it: from where to where along the axis, and how far out. `None`: that is not known of all of them.
    threads: Option<Vec<(f64, f64, f64)>>,
}

fn trace_core(design: &Design, member: crate::ir::ShapeId, frame: &Transform) -> TracedCore {
    use crate::ir::ShapeKind as K;
    let mut left_out = false;
    let threads_in = |of: crate::ir::ShapeId| -> std::collections::BTreeSet<crate::ir::ShapeId> {
        let used = crate::dfm::reachable(design, &[of]).into_iter();
        used.filter(|id| design.threads.iter().any(|t| t.shape == *id))
            .collect()
    };
    // Those not come to yet, and whether one stands where that is not known.
    let mut unseen = threads_in(member);
    let mut lost = false;
    let mut threads: Vec<(f64, f64, f64)> = Vec::new();
    let to_axis = frame.inverse();
    let mut keep: Vec<EnvelopeBand> = Vec::new();
    let mut remove: Vec<EnvelopeBand> = Vec::new();
    let mut stack: Vec<(crate::ir::ShapeId, Transform, f64)> =
        vec![(member, Transform::IDENTITY, 0.0)];
    let mut budget = 4 * design.shapes.len() + 16;
    while let Some((id, local, shrink)) = stack.pop() {
        if budget == 0 {
            break;
        }
        budget -= 1;
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        let g = to_axis.compose(&local);
        let mut keep_disc = |r: f64, z0: f64, z1: f64| {
            let span = coaxial_span(&g, z0, z1).map(|(a, b)| (a + shrink, b - shrink));
            match span.filter(|(a, b)| b > a) {
                Some((z0, z1)) => keep.push(EnvelopeBand {
                    z0,
                    z1,
                    r,
                    r_in: 0.0,
                }),
                None => left_out = true,
            }
        };
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            let r = crate::printed_thread::feature_radii(t);
            let is_screw = t.kind == crate::ir::ThreadKind::Screw;
            if is_screw {
                keep_disc(r.bottom, 0.0, screw_core_length(t));
            }
            match coaxial_span(&g, 0.0, t.length).filter(|_| is_screw) {
                Some((z0, z1)) => threads.push((z0, z1, r.major)),
                None => lost = true,
            }
            unseen.remove(&id);
            continue;
        }
        let inputs = &shape.inputs;
        match &shape.kind {
            K::Translate { dx, dy, dz } => {
                if let Some(&i) = inputs.first() {
                    stack.push((
                        i,
                        local.compose(&Transform::translation(dx.value, dy.value, dz.value)),
                        shrink,
                    ));
                }
            }
            K::Rotate { ax, ay, az, angle } => {
                if let (Some(r), Some(&i)) = (
                    Transform::rotation(ax.value, ay.value, az.value, angle.value),
                    inputs.first(),
                ) {
                    stack.push((i, local.compose(&r), shrink));
                }
            }
            K::Cylinder { diameter, height } => keep_disc(diameter.value / 2.0, 0.0, height.value),
            K::Extrude { profile, height } => {
                let r = match design.profiles.get(profile.0) {
                    Some(crate::ir::Profile::Circle { d }) => Some(d.value / 2.0),
                    Some(crate::ir::Profile::Regular { across_flats, .. }) => {
                        Some(across_flats.value / 2.0)
                    }
                    _ => None,
                };
                match r {
                    Some(r) => keep_disc(r, 0.0, height.value),
                    None => left_out = true,
                }
            }
            K::Union | K::Fuse => {
                for &i in inputs {
                    stack.push((i, local, shrink));
                }
            }
            K::Cut | K::CutOpt => {
                // The tools' turn envelopes, in the same axis frame — checked BEFORE the
                // base is traced: a tool we cannot bound could remove anything, so this
                // subtree keeps nothing (its base is never pushed).
                let tool_frame = local.inverse().compose(frame);
                let mut tools = Vec::new();
                let mut bounded = true;
                for &tool in inputs.iter().skip(1) {
                    // Removed SOLID: a band's empty bore would leave material in a subset.
                    match turn_envelope_bands(design, tool, &tool_frame) {
                        Ok(b) => {
                            let cut = threads_in(tool);
                            if !cut.is_empty() {
                                threads.extend(b.iter().map(|b| (b.z0, b.z1, b.r)));
                                unseen.retain(|t| !cut.contains(t));
                            }
                            tools.extend(b.into_iter().map(|b| EnvelopeBand { r_in: 0.0, ..b }))
                        }
                        Err(_) => {
                            (bounded, left_out) = (false, true);
                            break;
                        }
                    }
                }
                if let (true, Some(&i)) = (bounded, inputs.first()) {
                    remove.extend(tools);
                    stack.push((i, local, shrink));
                }
            }
            K::BoreHole { bore } => {
                // `inputs[1]` is the bore's AXIS datum, not a cutter: the kernel drills a
                // coaxial Ø`bore` along the blank's own `+Z` through its origin, over the
                // blank's `+Z` extent plus a margin (`geom::lower_bore_hole`). Removed as that
                // band when the bore axis IS the turn axis; otherwise (or with an unknown
                // extent) this subtree keeps nothing.
                let cutter = inputs.first().and_then(|&blank| {
                    let (z0, z1) = crate::history::shape_z_interval(design, blank)?;
                    let margin = 1.0_f64.max((z1 - z0) * 0.1);
                    let (a, b) = coaxial_span(&g, z0 - margin, z1 + margin)?;
                    Some((blank, a, b))
                });
                if let Some((blank, a, b)) = cutter {
                    remove.push(EnvelopeBand {
                        z0: a,
                        z1: b,
                        r: bore.value / 2.0,
                        r_in: 0.0,
                    });
                    stack.push((blank, local, shrink));
                } else {
                    left_out = true;
                }
            }
            K::Fillet { radius } | K::FilletIn { radius } | K::FilletEdges { radius, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, shrink + radius.value));
                }
            }
            K::Chamfer { distance }
            | K::ChamferIn { distance }
            | K::ChamferEdges { distance, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, shrink + distance.value));
                }
            }
            // anything else keeps nothing (a subset by omission)
            _ => left_out = true,
        }
    }
    let ord = |a: &EnvelopeBand, b: &EnvelopeBand| {
        a.z0.total_cmp(&b.z0)
            .then(a.z1.total_cmp(&b.z1))
            .then(a.r.total_cmp(&b.r))
    };
    keep.sort_by(ord);
    remove.sort_by(ord);
    TracedCore {
        keep,
        remove,
        left_out,
        threads: (unseen.is_empty() && !lost).then_some(threads),
    }
}

/// The axial span `z0..z1` (local `+Z`) of a placement `g` in the axis frame, when its axis
/// IS the turn axis (parallel and through it); `None` otherwise.
fn coaxial_span(g: &Transform, z0: f64, z1: f64) -> Option<(f64, f64)> {
    let dir = g.apply_dir([0.0, 0.0, 1.0]);
    if dir[2].abs() < 1.0 - 1e-9 {
        return None;
    }
    let c0 = g.apply([0.0, 0.0, z0]);
    let c1 = g.apply([0.0, 0.0, z1]);
    if (c0[0] * c0[0] + c0[1] * c0[1]).sqrt() > 1e-6 {
        return None;
    }
    Some((c0[2].min(c1[2]), c0[2].max(c1[2])))
}

/// A short label of a shape kind for a diagnostic.
fn shape_kind_label(k: &crate::ir::ShapeKind) -> String {
    let dbg = format!("{k:?}");
    dbg.split([' ', '{', '('])
        .next()
        .unwrap_or("shape")
        .to_lowercase()
}

/// The band of a disc of radius `r` swept along its local `+Z` from `z0` to `z1`, placed
/// by `g` into the axis frame: exact when its axis is parallel to the turn axis (radius
/// = the centre's offset + `r`), else the band of its bounding box's corners.
fn disc_band(g: &Transform, r: f64, z0: f64, z1: f64) -> (f64, f64, f64) {
    let dir = g.apply_dir([0.0, 0.0, 1.0]);
    if dir[2].abs() >= 1.0 - 1e-9 {
        let c0 = g.apply([0.0, 0.0, z0]);
        let c1 = g.apply([0.0, 0.0, z1]);
        let off = (c0[0] * c0[0] + c0[1] * c0[1]).sqrt();
        return (c0[2].min(c1[2]), c0[2].max(c1[2]), off + r);
    }
    corner_band(g, &box_corners([-r, -r, z0], [r, r, z1]))
}

/// The 8 corners of the axis-aligned box `lo..hi`.
fn box_corners(lo: [f64; 3], hi: [f64; 3]) -> Vec<[f64; 3]> {
    let mut v = Vec::with_capacity(8);
    for &x in &[lo[0], hi[0]] {
        for &y in &[lo[1], hi[1]] {
            for &z in &[lo[2], hi[2]] {
                v.push([x, y, z]);
            }
        }
    }
    v
}

/// The band containing the convex hull of `points` (local coordinates) placed by `g`:
/// the largest radial distance of a point and the axial extent.
fn corner_band(g: &Transform, points: &[[f64; 3]]) -> (f64, f64, f64) {
    let mut z0 = f64::INFINITY;
    let mut z1 = f64::NEG_INFINITY;
    let mut r: f64 = 0.0;
    for p in points {
        let w = g.apply(*p);
        z0 = z0.min(w[2]);
        z1 = z1.max(w[2]);
        r = r.max((w[0] * w[0] + w[1] * w[1]).sqrt());
    }
    (z0, z1, r)
}

/// The parts of a design that TURN in a `screw` (their final angle is not controlled):
/// `(member index, its thread interface, connector)` — per `screw` connector whose parts are
/// assembly members, the thread's part (the default), the hole's part (`turning(hole)`: a
/// nut on a stud) or both (`turning(hole, thread)`), the thread's first.
pub fn screwed_members(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<(usize, usize, usize)> {
    let mut out = Vec::new();
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(k) = conn.kind.screw() else {
            continue;
        };
        let turns = design
            .screws
            .get(k)
            .map_or(crate::ir::ScrewTurning::Thread, crate::ir::ScrewSpec::turns);
        // `conn.a` is the hole interface, `conn.b` the thread's; `e.a` / `e.b` their members
        // (edges keep operand order).
        if turns.thread() {
            out.push((e.b, conn.b, e.connector));
        }
        if turns.hole() {
            out.push((e.a, conn.a, e.connector));
        }
    }
    out
}

/// `W0772` (warning, kernel-free): a `screw` that declares no `turning(…)` while its
/// THREAD's part — the one the assembly views turn by default — is HELD against turning and
/// its HOLE's part is not: a nut screwed onto a fixed stud. Held = the ground part, or fixed
/// to it through connectors that each hold all six DOF (a panel mount, a bond, a lock …;
/// never a screw — its angle is the uncontrolled one — nor a ride link, which travels).
/// Only a hint: the default stays what is checked; `turning(hole)` turns the nut,
/// `turning(thread)` confirms the default and silences it. The mirror case — `turning(hole)`
/// on a HELD hole part while the thread's part is free, so the part that really turns is
/// never swept — gets the same hint (`turning(hole, thread)` silences it). Once per screw,
/// across the deliverable `graphs`.
pub fn screw_turning_hints(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.screws.is_empty() {
        return out;
    }
    let mut hinted: Vec<usize> = Vec::new();
    for g in graphs {
        let held = held_against_turning(design, g);
        let names = crate::assembly::member_display_names(design, g);
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        for e in &g.edges {
            let Some(conn) = design.connectors.get(e.connector) else {
                continue;
            };
            let Some(spec) = conn.kind.screw().and_then(|k| design.screws.get(k)) else {
                continue;
            };
            if hinted.contains(&e.connector) {
                continue;
            }
            // (the part this screw turns, the other part); `turning(thread)` / `turning(hole,
            // thread)` are explicit and checked as written.
            let (turned, other) = match spec.turning {
                None => (e.b, e.a),
                Some(crate::ir::ScrewTurning::Hole) => (e.a, e.b),
                Some(_) => continue,
            };
            let (Some(Some(why)), Some(None)) = (held.get(turned), held.get(other)) else {
                continue;
            };
            hinted.push(e.connector);
            let (turned_name, other_name) = (name(turned), name(other));
            let why = match why {
                None => format!("`{turned_name}` is the ground part (the assembly's first member)"),
                Some(kind) => {
                    format!("`{turned_name}` is fixed to the ground part (by its {kind})")
                }
            };
            let message = if spec.turning.is_none() {
                format!(
                    "this `screw` turns the thread's part `{turned_name}` (the default), but {why} \
                     and cannot turn, while the hole's part `{other_name}` is not held against \
                     turning: if `{other_name}` is the part that turns (a nut on a stud), name the \
                     placed hole cutter as the third argument, `screw(hole, thread, \
                     turning(hole))` — the assembly checks then sweep `{other_name}` through every \
                     angle instead of `{turned_name}` (`turning(thread)` confirms the default and \
                     silences this)"
                )
            } else {
                format!(
                    "this `screw` turns the hole's part `{turned_name}` (`turning(hole)`), but {why} \
                     and cannot turn, while the thread's part `{other_name}` is not held against \
                     turning: the assembly checks never sweep `{other_name}` through its angles — \
                     if it is the part that turns (a screw into a fixed part), drop `turning(hole)`, \
                     or write `turning(hole, thread)` to sweep both (which silences this)"
                )
            };
            out.push(crate::diag::Diagnostic::warning(message, spec.span).with_code("W0772"));
        }
    }
    out
}

/// Per member of `g`: `Some(how)` when it is held against turning — `Some(None)` the ground
/// part, `Some(Some(kind))` fixed to it through connectors that each hold all six DOF (no
/// screw, no ride link), `kind` naming the last one; `None` otherwise.
fn held_against_turning(
    design: &Design,
    g: &crate::assembly::AssemblyGraph,
) -> Vec<Option<Option<&'static str>>> {
    let n = g.parts.len();
    let mut held: Vec<Option<Option<&'static str>>> = vec![None; n];
    if n == 0 {
        return held;
    }
    held[0] = Some(None);
    let mut stack = vec![0usize];
    while let Some(m) = stack.pop() {
        for e in &g.edges {
            let Some(c) = design.connectors.get(e.connector) else {
                continue;
            };
            let rigid = c.kind.screw().is_none()
                && c.kind.ride().is_none()
                && c.kind.removed_dof() == crate::ir::DofSet::ALL
                && c.intended_free == crate::ir::DofSet::EMPTY;
            if !rigid {
                continue;
            }
            let other = if e.a == m {
                e.b
            } else if e.b == m {
                e.a
            } else {
                continue;
            };
            if other < n && held[other].is_none() {
                held[other] = Some(Some(c.kind.name()));
                stack.push(other);
            }
        }
    }
    held
}

/// A SCREWED part an assembly view could not turn (`W0771`): the check view could not
/// bound its turn envelope, or the retention view could not build its turn core. Its placed
/// handle stays the real part at its modeled angle — neither a superset nor a subset of
/// the part at every angle — so no verdict of the view that reads it may pass on it: its
/// collision / motion pairs, the insertion order, its retention claims (and the claims it
/// would stop), the fastener accesses and the obligations that read it are INDETERMINATE.
#[derive(Clone, Debug, PartialEq)]
pub struct UntracedTurn {
    /// The screwed part's member index (of the view's assembly graph).
    pub member: usize,
    /// Its shape.
    pub shape: crate::ir::ShapeId,
    /// Its display name ([`crate::assembly::member_display_names`]).
    pub name: String,
    /// Why it could not be turned.
    pub why: String,
    /// `true` on the retention (subset) view: its turn CORE; else its turn ENVELOPE.
    pub core: bool,
    /// Whether it is the part with the thread; else it turns with that one, or beside it.
    pub own: bool,
}

impl UntracedTurn {
    /// How the part was measured, for a verdict's detail line (names the part and `W0771`).
    pub fn note(&self) -> String {
        let what = if self.core {
            "turn core"
        } else {
            "turn envelope"
        };
        if !self.own {
            return format!(
                "a printed screw turns part #{} `{}` against the others, and it is there at its modeled \
                 angle only ({})",
                self.member, self.name, self.why
            );
        }
        format!(
            "screwed part #{} `{}` stands at its modeled angle only (its {what} cannot be built: \
             {}; W0771)",
            self.member, self.name, self.why
        )
    }

    /// The `W0771` warning, at the screwed part's construction.
    pub fn warning(&self, design: &Design) -> crate::diag::Diagnostic {
        let consequence = if self.core {
            "it is not counted as a stop, and neither its own retention nor a claim it would \
             hold is proven (INDETERMINATE)"
        } else {
            "its collisions, its moving pairs, the insertion order, the fastener accesses and \
             the obligations that read it are checked at the modeled angle only and left \
             INDETERMINATE, never passed"
        };
        let what = if self.core {
            "turn core"
        } else {
            "turn envelope"
        };
        crate::diag::Diagnostic::warning(
            format!(
                "the {what} of {}part #{} `{}` cannot be built ({}): {consequence}",
                if self.own { "screwed " } else { "" },
                self.member,
                self.name,
                self.why
            ),
            design
                .shapes
                .get(self.shape.0)
                .map(|s| s.span)
                .unwrap_or(crate::span::Span::new(0, 0)),
        )
        .with_code("W0771")
    }
}

/// The [`UntracedTurn`] note of whichever of `members` is untraced (the first), if any.
pub fn untraced_note(untraced: &[UntracedTurn], members: &[usize]) -> Option<String> {
    untraced
        .iter()
        .find(|u| members.contains(&u.member))
        .map(UntracedTurn::note)
}

/// Replace the placed handle of every member that a printed screw turns, or that is fixed to one of these
/// ([`turning::Turns`]), by its turn envelope (`check_view` designs only; its turn core on the retention view): what it is
/// for all that does not turn with it. Returns how the members stand to each other, and those whose envelope / core could
/// not be traced: they stay at their modeled angle (`W0771`, see [`UntracedTurn`]).
pub fn substitute_turn_envelopes(
    design: &Design,
    backend: &mut impl crate::geom::GeometryBackend,
    placements: &mut crate::geom::Placements,
) -> (turning::Standing, Vec<UntracedTurn>) {
    match design.check_view && !design.screws.is_empty() {
        true => turning::Standing::build(design, backend, placements),
        false => Default::default(),
    }
}

/// A band read off a mesh is one of its own where it is so much (mm) wider than those that were traced.
const WIDER_MM: f64 = 0.1;

/// What the solid `member` keeps at every angle about the axis `frame` ([`turn_core_bands`]), standing at `world`,
/// where it is drawn as `solid`: what cannot be traced of it is read off that. `None`: nothing.
fn build_turn_core(
    design: &Design,
    (member, solid): (crate::ir::ShapeId, Option<crate::geom::Handle>),
    (frame, world): (&Transform, &Transform),
    backend: &mut impl crate::geom::GeometryBackend,
) -> crate::geom::GeometryResult<Option<crate::geom::Handle>> {
    let core = trace_core(design, member, frame);
    let (keep, remove) = (core.keep, core.remove);
    let mut more = match solid.filter(|_| core.left_out) {
        Some(solid) => turning::kept_bands(backend, solid, world),
        None => Vec::new(),
    };
    if !design.view_subset {
        // (There a thread is drawn without its groove, which is somewhere else at each angle.)
        let threads = core.threads.map(|t| t.into_iter().fold(more, empty_bore));
        more = threads.unwrap_or_default();
    }
    more.retain(|b| {
        let known = |k: &EnvelopeBand| k.z0 <= b.z0 && b.z1 <= k.z1 && b.r <= k.r + WIDER_MM;
        !keep.iter().any(known)
    });
    let mut parts = Vec::new();
    if !keep.is_empty() {
        let core = build_bands(backend, &keep, world)?;
        parts.push(match remove.is_empty() {
            true => core,
            false => {
                let gone = build_bands(backend, &remove, world)?;
                backend.cut(core, gone)?
            }
        });
    }
    if !more.is_empty() {
        parts.push(build_bands(backend, &more, world)?);
    }
    match parts[..] {
        [] => Ok(None),
        [only] => Ok(Some(only)),
        _ => backend.fuse_many(&parts).map(Some),
    }
}

/// Build envelope `bands` (in an axis frame) as one solid placed at `world`.
pub fn build_bands(
    backend: &mut impl crate::geom::GeometryBackend,
    bands: &[EnvelopeBand],
    world: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let mut parts = Vec::with_capacity(bands.len());
    for b in bands {
        let h = (b.z1 - b.z0).max(1e-3);
        let c = backend.cylinder(2.0 * b.r.max(1e-3), h)?;
        let c = if b.r_in > 1e-6 {
            // The empty bore, a little longer than the band (no coplanar end faces).
            let bore = backend.cylinder(2.0 * b.r_in, h + 0.02)?;
            let bore = backend.translate(bore, 0.0, 0.0, -0.01)?;
            backend.cut(c, bore)?
        } else {
            c
        };
        parts.push(backend.translate(c, 0.0, 0.0, b.z0)?);
    }
    let solid = if parts.len() == 1 {
        parts[0]
    } else {
        backend.fuse_many(&parts)?
    };
    place(backend, solid, world)
}

/// Place a handle by a rigid transform (rotation first, then translation). A transform whose
/// rotation is no proper rotation ([`Transform::axis_angle`] is `None`: non-finite, not
/// orthonormal, or a reflection — a half turn is a proper rotation and is placed) is an
/// error, never placed unrotated.
pub fn place(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    tf: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let Some((axis, angle)) = tf.axis_angle() else {
        return Err(crate::geom::GeometryError::new(
            "a placement is not a proper rotation (non-finite or non-orthonormal matrix)",
        ));
    };
    backend.locate(h, axis, angle, tf.trans)
}

/// The THREAD ZONE of `screw` connector `ci` in world coordinates: a cylinder on the
/// screw's major diameter (+0.05 mm) from one pitch outside the hole's entry to its
/// depth. A screw and its hole part may overlap ONLY inside it (the engaged threads), and
/// there only by the screw's thread ([`thread_exemption`]); anything outside is a collision
/// (a shoulder too long, a head sunk into the part).
pub fn thread_zone(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    ci: usize,
) -> Option<crate::geom::Handle> {
    let conn = design.connectors.get(ci)?;
    let spec = design.screws.get(conn.kind.screw()?)?;
    let hole = design.threads.get(spec.hole)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let world = crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)?;
    let r = thread_zone_radius(design, ci)?;
    let c = backend.cylinder(2.0 * r, hole.length + hole.pitch).ok()?;
    let c = backend.translate(c, 0.0, 0.0, -hole.pitch).ok()?;
    place(backend, c, &world).ok()
}

/// How far (mm) inside the hole's minor bore the [`thread_exemption`] stops: the thread's
/// core within it is checked against the hole part like any material.
const THREAD_CORE_MARGIN_MM: f64 = 0.05;
/// The radial margin (mm) around the screw's other material that the [`thread_exemption`]
/// leaves out.
const REST_MARGIN_MM: f64 = 0.05;

/// The material of the SCREWED part of `screw` connector `ci` besides its thread feature:
/// the part's turn-envelope bands ([`turn_envelope_bands`]) in its thread frame (`+Z` into
/// the hole, `z = 0` at the hole's entry once screwed in), with the placed thread operand
/// left out — empty when the part is its thread alone. `Err` when it cannot be bounded.
pub fn screw_rest_bands(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    ci: usize,
) -> Result<Vec<EnvelopeBand>, String> {
    let conn = design.connectors.get(ci).ok_or("no such connector")?;
    let spec = conn
        .kind
        .screw()
        .and_then(|k| design.screws.get(k))
        .ok_or("not a printed screw")?;
    let edge = graph
        .edges
        .iter()
        .find(|e| e.connector == ci)
        .ok_or("the screw joins no assembly member")?;
    let part = graph
        .parts
        .get(edge.b)
        .ok_or("the screwed part is no assembly member")?;
    let frame = match crate::assembly::interface_member_frame(design, conn.b, part.shape) {
        Ok(Some(f)) => f,
        _ => return Err("its thread frame cannot be derived".into()),
    };
    envelope_bands(design, part.shape, &frame, Some(spec.thread_shape))
}

/// Where a `screw` connector's screw and hole part may overlap ([`thread_exemption`]).
#[derive(Clone, Debug)]
pub struct ThreadExemption {
    /// The [`thread_zone`] (world).
    pub zone: crate::geom::Handle,
    /// The zone without the thread's core (inside the hole's minor bore, less
    /// [`THREAD_CORE_MARGIN_MM`]) and without every place the screw's other material
    /// ([`screw_rest_bands`]) takes on its way in along the axis (world, fixed to the hole
    /// part): only the screw's THREAD teeth meet the hole's thread there.
    pub region: crate::geom::Handle,
    /// `Some(why)` when the screw's other material cannot be bounded: `region` then keeps
    /// the whole zone ring, and an overlap inside it is NOT proven to be the thread's.
    pub unbounded: Option<String>,
    /// `region` is the screw's way OUT (and across): its other material passes everything
    /// below its top. Moving DEEPER into the hole it passes everything above its bottom
    /// instead — this is the zone without the core and without those places (world, fixed to
    /// the hole part; `region` itself when the screw has no other material). `None`: nothing
    /// of the zone is exempt that way (that material covers the whole zone ring, or the
    /// region could not be built) — the screw is judged against the whole hole part.
    pub deeper: Option<crate::geom::Handle>,
}

/// The overlap a `screw` connector `ci` justifies: its screw and hole part may overlap only
/// where the screw's THREAD feature meets the hole's thread — inside the [`thread_zone`],
/// outside the hole's minor bore (the thread's core meets nothing of a hole that is really
/// bored), and never where the screw's OTHER material is (a groove filled up, a collar fused
/// onto the thread) or passes on its way in along the axis. `None` when it cannot be built.
/// A screw withdrawn DEEPER through its hole has its own region ([`ThreadExemption::deeper`]):
/// its other material then passes the zone above it, not below it.
pub fn thread_exemption(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    ci: usize,
) -> Option<ThreadExemption> {
    let conn = design.connectors.get(ci)?;
    let spec = design.screws.get(conn.kind.screw()?)?;
    let hole = design.threads.get(spec.hole)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let hole_frame = crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)?;
    let zone = thread_zone(design, graph, solved, backend, ci)?;
    // The zone spans `-pitch .. depth`; every tool reaches 1 mm past it at the entry.
    let start = -hole.pitch - 1.0;
    let r_in =
        (crate::printed_thread::feature_radii(hole).bottom - THREAD_CORE_MARGIN_MM).max(1e-3);
    let core = backend
        .cylinder(2.0 * r_in, hole.length + hole.pitch + 2.0)
        .ok()?;
    let core = backend.translate(core, 0.0, 0.0, start).ok()?;
    let core = place(backend, core, &hole_frame).ok()?;
    let mut tools = vec![core];
    let end = hole.length + 1.0;
    // The deeper way: `Ok(spans)` of the other material's passage (radius, from z), `Err(())`
    // when it covers the whole zone ring.
    let mut deeper: Result<Vec<(f64, f64)>, ()> = Ok(Vec::new());
    let mut thread_frame = None;
    let unbounded = match screw_rest_bands(design, graph, ci) {
        Ok(bands) => {
            // The rest is placed where the screw is (its own thread frame).
            let frame =
                crate::assembly::world_interface_frame(design, graph, solved, conn.b, edge.b)?;
            let mut rest = Vec::new();
            for b in bands.iter().filter(|b| b.z1 > -hole.pitch + 1e-6) {
                // It goes in along +Z: it passes everything below its top.
                let top = b.z1.min(end);
                let c = backend
                    .cylinder(2.0 * (b.r + REST_MARGIN_MM), top - start)
                    .ok()?;
                rest.push(backend.translate(c, 0.0, 0.0, start).ok()?);
            }
            if !rest.is_empty() {
                let r = if rest.len() == 1 {
                    rest[0]
                } else {
                    backend.fuse_many(&rest).ok()?
                };
                tools.push(place(backend, r, &frame).ok()?);
            }
            // Deeper (+Z) it passes everything above its bottom, up to the zone's end.
            let zone_r = thread_zone_radius(design, ci).unwrap_or(f64::INFINITY);
            let coincide = frames_coincide(&frame, &hole_frame);
            for b in &bands {
                let from = b.z0.max(start);
                if from >= end {
                    continue;
                }
                let r = b.r + REST_MARGIN_MM;
                if coincide && r >= zone_r && from <= -hole.pitch {
                    deeper = Err(());
                    break;
                }
                if let Ok(spans) = deeper.as_mut() {
                    spans.push((r, from));
                }
            }
            thread_frame = Some(frame);
            None
        }
        Err(why) => Some(why),
    };
    let tool = if tools.len() == 1 {
        tools[0]
    } else {
        backend.fuse_many(&tools).ok()?
    };
    let region = backend.cut(zone, tool).ok()?;
    let deeper = match (deeper, thread_frame) {
        // No other material (or it cannot be bounded: `region` keeps the whole ring).
        (Ok(spans), _) if spans.is_empty() => Some(region),
        (Ok(spans), Some(frame)) => (|| -> crate::geom::GeometryResult<crate::geom::Handle> {
            let mut rest = Vec::with_capacity(spans.len());
            for (r, from) in spans {
                let c = backend.cylinder(2.0 * r, end - from)?;
                rest.push(backend.translate(c, 0.0, 0.0, from)?);
            }
            let r = if rest.len() == 1 {
                rest[0]
            } else {
                backend.fuse_many(&rest)?
            };
            let r = place(backend, r, &frame)?;
            let tool = backend.fuse_many(&[core, r])?;
            backend.cut(zone, tool)
        })()
        .ok(),
        _ => None,
    };
    Some(ThreadExemption {
        zone,
        region,
        unbounded,
        deeper,
    })
}

/// The radius (mm) of `screw` connector `ci`'s [`thread_zone`].
fn thread_zone_radius(design: &Design, ci: usize) -> Option<f64> {
    let spec = design
        .screws
        .get(design.connectors.get(ci)?.kind.screw()?)?;
    let (hole, thread) = (
        design.threads.get(spec.hole)?,
        design.threads.get(spec.thread)?,
    );
    Some(
        crate::printed_thread::feature_radii(thread)
            .major
            .max(crate::printed_thread::feature_radii(hole).bottom)
            + 0.05,
    )
}

/// Whether two placed frames are the same (within 1 nm and 1e-9 per rotation entry).
fn frames_coincide(a: &Transform, b: &Transform) -> bool {
    (0..3).all(|i| {
        (a.trans[i] - b.trans[i]).abs() <= 1e-6
            && (0..3).all(|j| (a.rot[i][j] - b.rot[i][j]).abs() <= 1e-9)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a loop through a pinion that its `rail_along` turns is closed: a slider on a
    // link from the pinion's crank can be put anywhere the crank lets it; fails_when=the slope of
    // the travel does not turn the pinion with it: the design is refused with `E0776` (a debug
    // build stops at the solver's check of its slopes before that).
    #[test]
    fn a_loop_through_a_driven_pinion_closes() {
        let drive = include_str!("../../../examples/path_rail_drive.datum");
        for at in ["1mm", "2mm", "3mm", "-2mm"] {
            let parts = format!(
                r#"
    let link = on_path(move(box(5mm, 6mm, 7mm), 0mm, 40mm, 0mm), path, home); link.name = "link";
    let slider = on_path(move(box(5mm, 6mm, 8mm), 0mm, 60mm, 0mm), path, home); slider.name = "slider";
    let ma = on_path(up_marker(10.25mm, 30mm), path, home);
    let mb = on_path(move(up_marker(5.25mm, 30mm), 0mm, 0mm, 20mm), path, home);
    let mc = on_path(move(cylinder(6mm, 4mm, datum_z()), 5.25mm, 30mm, 20mm), path, home);
    pivot(provide(pinion.crank, Seat {{ d: 3mm }}, ma), provide(link.a, Seat {{ d: 3.6mm }}, ma));
    pivot(provide(link.b, Seat {{ d: 3mm }}, mb), provide(slider.b, Seat {{ d: 3.6mm }}, mb));
    rail(provide(carriage.guide, Seat {{ d: 6mm }}, mc), provide(slider.guide, Seat {{ d: 6.6mm }}, mc), -4.5mm, 4.5mm, {at});
    let stop = on_path("#
            );
            let source = drive
                .replace("let stop = on_path(", &parts)
                .replace("cap, stop);", "cap, stop, link, slider);");
            let result = crate::pipeline::compile(&source);
            assert!(result.accepted(), "{at}: {:#?}", result.diagnostics);
        }
    }

    #[test]
    fn residual_ignores_each_joints_free_motion() {
        let want = Transform::IDENTITY;
        // A slide's travel and spin are free; a lateral shift is not.
        let travelled = Transform::translation(0.0, 0.0, 7.0).compose(&rot_z_transform(0.4));
        assert!(closure_residual(ConnectorKind::Slide { joint: 0 }, &want, &travelled).0 < 1e-12);
        let shifted = Transform::translation(0.5, 0.0, 7.0);
        assert!(
            (closure_residual(ConnectorKind::Slide { joint: 0 }, &want, &shifted).0 - 0.5).abs()
                < 1e-12
        );
        // A rail also holds the spin.
        assert!(closure_residual(ConnectorKind::Rail { joint: 0 }, &want, &travelled).1 > 0.39);
        // A pivot's turn is free, its axial position is not.
        assert!(
            closure_residual(
                ConnectorKind::Pivot { joint: 0 },
                &want,
                &rot_z_transform(1.0)
            )
            .0 < 1e-12
        );
        assert!(
            (closure_residual(ConnectorKind::Pivot { joint: 0 }, &want, &travelled).0 - 7.0).abs()
                < 1e-12
        );
        // A rest may slide and turn in its plane, not sink.
        let moved = Transform::translation(3.0, -2.0, 0.0).compose(&rot_z_transform(0.3));
        assert!(closure_residual(ConnectorKind::Rest { joint: 0 }, &want, &moved).0 < 1e-12);
        assert!(
            (closure_residual(
                ConnectorKind::Rest { joint: 0 },
                &want,
                &Transform::translation(0.0, 0.0, -0.2)
            )
            .0 - 0.2)
                .abs()
                < 1e-12
        );
        // A rigid connection compares everything.
        assert!(
            closure_residual(
                ConnectorKind::Screw { screw: 0 },
                &want,
                &rot_z_transform(0.1)
            )
            .1 > 0.09
        );
    }

    /// A transform whose rotation is no proper rotation (scaled: not orthonormal).
    fn not_a_rotation() -> Transform {
        Transform {
            rot: [[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 1.0]],
            trans: [1.0, 2.0, 3.0],
        }
    }

    // Value: protects=a placement or a closure whose rotation is no proper rotation is never
    // read as the identity — `place` refuses it and the closure residual is infinite (the loop
    // never reads closed), while a half turn (axis read from the diagonal) is still placed;
    // fails_when=`axis_angle() == None` falls back to `(+Z, 0)`, so an envelope / core / thread
    // zone is built unrotated and a rigid loop with a garbage rotation reads 0 rad apart;
    // why_new=no test fed a non-orthonormal transform to either; seam=none; no_claim=how such a
    // transform arises (the solver keeps rotations orthonormal)
    /// A hex-head bolt (`printed_thread(6mm, 1mm, 5mm)` under a shoulder) screwed into a
    /// printed hole of a block (`mechanism_assembly.rs`' `SCREW`).
    const SCREW: &str = r#"
        struct Axle { d: Length }
        fn main() {
            process fdm;
            let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
            let block = cut(box(20mm, 20mm, 12mm), hole);
            let thread = printed_thread(6mm, 1mm, 5mm);
            let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
            let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
            screw(hole, thread);
            let demo = assembly(block, bolt);
            emit demo;
        }
    "#;

    /// The `(kind, translate dz, input)` of a translated primitive.
    fn translated(d: &Design, id: crate::ir::ShapeId) -> (crate::ir::ShapeKind, f64) {
        let s = &d.shapes[id.0];
        let crate::ir::ShapeKind::Translate { dz, .. } = s.kind else {
            panic!("not a translate: {:?}", s.kind);
        };
        (d.shapes[s.inputs[0].0].kind.clone(), dz.value)
    }

    // Value: protects=the retention (SUBSET) view keeps no material the real parts lack: a
    // screw's root cylinder and core end where the 45° tip chamfer cuts below the root
    // (length − 0.1·pitch), a hole cutter keeps its entry countersink, and a hole cutter's turn
    // envelope holds that countersink; fails_when=the screw stays a root cylinder over its full
    // length and the hole cutter a bare major cylinder (the countersink's ring of the part, out
    // to major + pitch above the entry, stays material), so a stop can be credited on material
    // the real parts do not have; why_new=the subset view was only checked to be thinner
    // radially; seam=the cutter's IR (`printed_thread::build`); no_claim=the kernel booleans
    #[test]
    fn the_subset_view_keeps_neither_the_screw_tip_nor_the_hole_countersink() {
        use crate::ir::{ShapeKind as K, ThreadKind};
        let r = crate::pipeline::compile(SCREW);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let screw = d
            .threads
            .iter()
            .find(|t| t.kind == ThreadKind::Screw)
            .unwrap()
            .clone();
        let hole = d
            .threads
            .iter()
            .find(|t| t.kind == ThreadKind::Hole)
            .unwrap()
            .clone();
        let rs =
            crate::printed_thread::radii(crate::printed_thread::Kind::Screw, screw.d, screw.pitch);
        let rh =
            crate::printed_thread::radii(crate::printed_thread::Kind::Hole, hole.d, hole.pitch);
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;

        let sub = retention_view(&d);
        let K::Cylinder { diameter, height } = sub.shapes[screw.shape.0].kind else {
            panic!("{:?}", sub.shapes[screw.shape.0].kind);
        };
        assert!(
            near(diameter.value, 2.0 * rs.bottom) && near(height.value, 4.9),
            "{diameter:?} {height:?}"
        );
        let root = &sub.shapes[hole.shape.0];
        assert_eq!(root.kind, K::Fuse);
        assert_eq!(root.inputs.len(), 2);
        match translated(&sub, root.inputs[0]) {
            (K::Cylinder { diameter, height }, dz) => {
                assert!(
                    near(diameter.value, 2.0 * rh.major)
                        && near(height.value, 9.0)
                        && near(dz, -1.0)
                )
            }
            other => panic!("{other:?}"),
        }
        match translated(&sub, root.inputs[1]) {
            (K::Cone { base_diameter, .. }, dz) => {
                assert!(near(base_diameter.value, 2.0 * (rh.major + 1.0)) && near(dz, -1.0))
            }
            other => panic!("{other:?}"),
        }
        // The superset check view keeps the screw's full length.
        let sup = check_view(&d);
        let K::Cylinder { height, .. } = sup.shapes[screw.shape.0].kind else {
            panic!()
        };
        assert!(near(height.value, 5.0));

        // The bolt's turn core ends 0.1 mm before its thread does; the hole cutter's turn
        // envelope holds the countersink above the entry.
        let g = crate::assembly::build_graph(&d);
        let (keep, _) = turn_core_bands(&d, g.parts[1].shape, &Transform::IDENTITY);
        let top = keep.iter().map(|b| b.z1).fold(f64::NEG_INFINITY, f64::max);
        assert!(near(top, 4.9), "{keep:?}");
        let env = turn_envelope_bands(&d, hole.shape, &Transform::IDENTITY).expect("traceable");
        assert!(
            env.iter()
                .any(|b| b.z0 <= -1.0 + 1e-9 && b.r >= rh.major + 1.0 - 1e-9),
            "{env:?}"
        );
    }

    /// A printed M8 hex nut turned onto a stud fused onto a block (`turning(hole)`). The
    /// block also carries a guide block bounded as an `intersect` whose FIRST operand is a
    /// 400 mm helper body — the block itself sits 10 mm below the stud, 2 mm high
    /// (`hardware/hochhaus-verschalung`'s `pf_bodenfuehrung`, a feature 100 mm from the
    /// stud, is built that way).
    const NUT_ON_INTERSECTED_STUD: &str = r#"
        fn main() {
            process fdm;
            let thread = printed_thread(8mm, 1.25mm, 5mm);
            let helper = move(box(12mm, 12mm, 400mm), -6mm, -6mm, -200mm);
            let limit = move(box(12mm, 12mm, 2mm), -6mm, -6mm, -12mm);
            let stud = fuse(move(box(20mm, 20mm, 12mm), -10mm, -10mm, -12mm), intersect(helper, limit),
                            move(cylinder(6.6mm, 0.22mm, datum_z()), 0mm, 0mm, -0.21mm), thread);
            let hole = printed_thread_hole(8mm, 1.25mm, 5mm);
            let nut = cut(extrude(regular_profile(6, 13mm), 4mm, datum_z()), hole);
            screw(hole, thread, turning(hole));
            let demo = assembly(stud, nut);
            emit demo;
        }
    "#;

    // Value: protects=an `intersect` is bounded where its operands MEET, so a body cut out of a
    // tall helper does not put the screwed part's material over the whole thread zone (the
    // thread-zone exemption is then cut away to nothing and the engaged thread of a seated
    // printed pair reads as a hard collision); fails_when=`K::Intersect` is traced through its
    // first operand alone — the 400 mm helper then bounds the 2 mm guide block over its whole
    // length and a band wider than the zone reaches past the hole's entry; why_new=no test
    // traced an envelope through an `intersect` whose first operand is far larger than the
    // result; seam=none (pure IR tracing); no_claim=the exact envelope of an intersection (each
    // operand only bounds the result)
    #[test]
    fn an_intersects_envelope_is_bounded_where_its_operands_meet() {
        let r = crate::pipeline::compile(NUT_ON_INTERSECTED_STUD);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = crate::assembly::build_graph(&d);
        let zone_r = thread_zone_radius(&d, 0).expect("a printed screw");
        let bands = screw_rest_bands(&d, &g, 0).expect("the stud's part is bounded");
        // Nothing of the stud's part besides its thread stands inside the thread zone above
        // the hole's entry: the block ends at the entry, the neck is thinner than the zone,
        // and the guide block is bounded 10 mm below it.
        assert!(
            bands
                .iter()
                .all(|b| b.z1 <= 1e-6 || b.r < zone_r - REST_MARGIN_MM),
            "{bands:?} (zone radius {zone_r})"
        );
        // It is still bounded where it really is: the guide block's own band.
        assert!(
            bands
                .iter()
                .any(|b| (b.z0 + 12.0).abs() < 1e-6 && (b.z1 + 10.0).abs() < 1e-6),
            "{bands:?}"
        );
    }

    #[test]
    fn a_rotation_that_is_no_rotation_is_never_the_identity() {
        use crate::geom::{GeometryBackend, StubBackend};
        let mut b = StubBackend::new();
        let c = b.cylinder(4.0, 2.0).expect("stub cylinder");
        let err = place(&mut b, c, &not_a_rotation()).expect_err("a scaled matrix is refused");
        assert!(
            err.message.contains("not a proper rotation"),
            "{}",
            err.message
        );
        let half = Transform::rotation(1.0, 0.0, 0.0, std::f64::consts::PI).expect("half turn");
        assert!(half.axis_angle().is_some());
        assert!(
            place(&mut b, c, &half).is_ok(),
            "a half turn is a proper rotation"
        );
        let want = Transform::IDENTITY;
        for kind in [
            ConnectorKind::Screw { screw: 0 },
            ConnectorKind::Glued,
            ConnectorKind::Pivot { joint: 0 },
            ConnectorKind::Slide { joint: 0 },
            ConnectorKind::Rail { joint: 0 },
            ConnectorKind::Rest { joint: 0 },
        ] {
            let (_, ang) = closure_residual(kind, &want, &not_a_rotation());
            assert!(ang.is_infinite(), "{kind:?}: {ang}");
        }
        // A real half turn keeps its angle.
        let (_, ang) = closure_residual(ConnectorKind::Glued, &want, &half);
        assert!((ang - std::f64::consts::PI).abs() < 1e-9, "{ang}");
    }

    /// A parallelogram four-bar (`mechanism_assembly.rs`' `FOURBAR`): two cranks on ground
    /// pins, a coupler on their far pins — the fourth pivot closes the loop.
    const FOURBAR: &str = r#"
        struct Pin { d: Length }
        fn crank() -> (Solid, Solid, Solid) {
            let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
            let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
            let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
            return (fuse(bar, pin), bore, pin);
        }
        fn main() {
            process fdm;
            let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
            let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
            let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
            let (k1, b1, p1) = crank();
            let (k2, b2, p2) = crank();
            let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
            let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
            let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
            pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1));
            pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
            pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
            pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
            let linkage = assembly(base, k1, k2, koppel);
            emit linkage;
        }
    "#;

    // Value: protects=the loop solver's Jacobian, whose columns re-place only the edges their
    // unknown reaches and re-measure only the cuts it reaches, is the full walks' forward
    // differences bit for bit — at the modeled pose and at open, perturbed poses;
    // fails_when=a column misses an edge or a cut its unknown moves, keeps a placement of an
    // earlier column, or writes a residual at the wrong row; why_new=the incremental columns
    // are new; seam=none; no_claim=the solve's convergence (`mechanism_assembly.rs`)
    #[test]
    fn the_incremental_loop_jacobian_is_the_full_walks_bit_for_bit() {
        let r = crate::pipeline::compile(FOURBAR);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = crate::assembly::build_graph(&d);
        let zero: Vec<Vec<f64>> = d
            .mech_joints
            .iter()
            .map(|j| vec![0.0; coordinate_count(j.kind)])
            .collect();
        let walk = FastWalk::build(&d, &g, &zero);
        assert!(!walk.cuts.is_empty(), "the four-bar closes a loop");
        let mut unknowns = Vec::new();
        for e in &walk.tree {
            if let EdgeMotion::Joint { joint, .. } = e.motion {
                for c in 0..coordinate_count(d.mech_joints[joint].kind) {
                    if !unknowns.contains(&(joint, c)) {
                        unknowns.push((joint, c));
                    }
                }
            }
        }
        let reach: Vec<_> = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        for turn in [0.0, 0.3, -1.1] {
            let mut q = zero.clone();
            for (k, &(j, c)) in unknowns.iter().enumerate() {
                q[j][c] = turn * (k as f64 + 1.0) / 3.0;
            }
            let r0 = walk.residuals(&d, &q);
            assert!(r0.iter().all(|v| v.is_finite()));
            let fast = jacobian(&d, &walk, &q, (&unknowns, &reach), &r0);
            let full = jacobian(&d, &walk, &q, (&unknowns, &[]), &r0);
            assert_eq!(bits(&fast), bits(&full), "turn {turn}");
            assert!(fast.iter().any(|v| *v != 0.0), "turn {turn}");
        }
    }
}
