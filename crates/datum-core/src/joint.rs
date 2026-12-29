//! Retained joints: the `ball_joint(...)` / `hinge_joint(...)` builders and their proofs.
//!
//! The JOINT FRAME has its origin at the ball's centre, or midway along the hinge's axis. `+Z` is the
//! opening axis: the mover comes out along it. The mover attaches to its part on the `+Z` side, the
//! receiver on the `-Z` side. A hinge turns about `+X`.
//!
//! Lengths are in mm, angles in rad, forces in N; a strain is a fraction. [estimated] marks a value without
//! a measurement or a source.

use std::cell::Cell;

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::discharge::{nothing_outside, Status};
use crate::ir::{Design, ShapeId};
use crate::material::Material;
use crate::process::FdmSettings;
use crate::profile::Stamp;
use crate::ride_assembly::note;
use crate::span::Span;
use crate::units::Quantity;

mod surface;
use surface::{Side, SurfaceProof};

/// In extrusion lines, on a width (both sides together).
pub const RETENTION_MARGIN_LINES: f64 = 2.0;

/// Of the ball's diameter [estimated].
pub const NECK_MIN_FRACTION: f64 = 0.3;

/// Of the ball's diameter.
pub const NECK_MAX_FRACTION: f64 = 0.6;

/// The width of arc that a finger aims at, on its inner face.
pub const FINGER_ARC_MM: f64 = 3.0;

pub const MAX_JOINT_SIZE_MM: f64 = 500.0;

pub const MAX_JOINT_FORCE_N: f64 = 10_000.0;

/// Of the permissible strain.
pub const SIZING_STRAIN_MARGIN: f64 = 0.8;

/// Of the required hold.
pub const SIZING_HOLD_MARGIN: f64 = 1.25;

/// Of the largest insertion force.
pub const SIZING_INSERT_MARGIN: f64 = 0.8;

/// In ball / pin diameters, and 10 mm more.
pub const FINGER_LENGTH_CAP_D: f64 = 6.0;

/// In shell depths.
pub const FINGER_THICKNESS_CAP_SHELLS: f64 = 6.0;

/// Upper bound [estimated].
pub const MU_MAX: f64 = 0.6;

pub const LEAD_ANGLE_DEG: f64 = 45.0;

/// Of Young's modulus [estimated].
pub const SECANT_FACTOR: f64 = 0.8;

/// By hand [estimated].
pub const MAX_INSERTION_FORCE_N: f64 = 50.0;

/// [estimated]
pub const DEFAULT_HOLD_N: f64 = 0.5;

/// Rounding allowed on a margin that the sizing makes exactly zero.
pub const EXACT_EPS: f64 = 1e-9;

/// Boxes per proof; when they run out it is INDETERMINATE.
pub const CERTIFY_BUDGET: usize = 20_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// Tilts in any direction, and twists about its neck.
    Ball,
    Hinge,
    /// Its range is its fit play, a [`JointRange::Ball`].
    Tongue,
}

impl JointKind {
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Ball => "ball",
            JointKind::Hinge => "hinge",
            JointKind::Tongue => "tongue",
        }
    }

    /// (mover, receiver)
    pub fn feature_names(self) -> (&'static str, &'static str) {
        match self {
            JointKind::Ball => ("ball", "socket"),
            JointKind::Hinge => ("pin", "barrel"),
            JointKind::Tongue => ("tongue", "seat"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointStyle {
    Keyed,
    Snap { repeated: bool },
}

impl JointStyle {
    pub fn ident(self) -> &'static str {
        match self {
            JointStyle::Keyed => "keyed",
            JointStyle::Snap { repeated: false } => "snap",
            JointStyle::Snap { repeated: true } => "snap_repeated",
        }
    }

    pub fn from_ident(s: &str) -> Option<JointStyle> {
        match s {
            "keyed" => Some(JointStyle::Keyed),
            "snap" => Some(JointStyle::Snap { repeated: false }),
            "snap_repeated" => Some(JointStyle::Snap { repeated: true }),
            _ => None,
        }
    }

    pub fn is_snap(self) -> bool {
        matches!(self, JointStyle::Snap { .. })
    }
}

pub const STYLE_IDENTS: [&str; 3] = ["keyed", "snap", "snap_repeated"];

/// From the neutral (placed) pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointRange {
    /// `twist >= π`: unlimited.
    Ball {
        /// In any direction, `[0, π/2)`.
        tilt: f64,
        /// Either way, `[0, π]`.
        twist: f64,
    },
    /// About the joint's `+X`; `hi - lo <= 2π`.
    Hinge { lo: f64, hi: f64 },
}

impl JointRange {
    pub fn describe(&self) -> String {
        match *self {
            JointRange::Ball { tilt, twist } => {
                if twist >= std::f64::consts::PI - 1e-12 {
                    format!("tilt ≤ {}°, twist unlimited", deg(tilt))
                } else {
                    format!("tilt ≤ {}°, twist ±{}°", deg(tilt), deg(twist))
                }
            }
            JointRange::Hinge { lo, hi } => format!("{}°..{}°", deg(lo), deg(hi)),
        }
    }
}

/// In the joint frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDims {
    /// Of the ball / pin, nominal.
    pub d: f64,
    /// Of the cavity / bore.
    pub cavity_d: f64,
    /// Keyed: the slot's width. Snap: the hooks' opening (a ball's diameter, a hinge's gap).
    pub opening: f64,
    /// Keyed ball: the slot along `Y`. Hinge: the barrel / clip along the axis. Snap ball: 0.
    pub length: f64,
    /// Across the flats (`d` for snap).
    pub flats: f64,
    /// Keyed hinge: the hinge angle at which the flats' normal is `+Z`. 0 otherwise.
    pub flat_angle: f64,
    /// Hinge: 0.
    pub neck_d: f64,
    /// `z` of the lip's top.
    pub lip_top: f64,
    /// Snap: `z` of the hooks' lower edge, where the feature bears when it is pulled out.
    pub hook_z: f64,
    /// `z` of the plane where the mover meets its part.
    pub mover_top: f64,
    /// How far the receiver's bottom is below the centre (> 0).
    pub receiver_bottom: f64,
    /// Outer, across `Y`.
    pub receiver_width: f64,
    /// Hinge: between the cheeks' inner faces. Ball: 0.
    pub cheek_gap: f64,
    /// Snap: fingers (ball) / jaws (hinge: 2). Keyed: 0.
    pub fingers: u32,
    /// Radial.
    pub finger_t: f64,
    /// From the root to the hook's lower edge.
    pub finger_len: f64,
    /// Snap ball: the inner radius. Hinge: 0.
    pub finger_ri: f64,
    /// Snap ball. Hinge: 0.
    pub finger_half_angle: f64,
    /// Snap hinge: along the axis. Ball: 0.
    pub finger_b: f64,
    /// `z` of the root.
    pub finger_root: f64,
    /// Between the fingers, and between them and the rigid seat.
    pub slit: f64,
    /// Keyed: 0.
    pub sized_strain: f64,
}

#[derive(Clone, PartialEq)]
pub struct JointSpec {
    pub kind: JointKind,
    pub style: JointStyle,
    pub range: JointRange,
    pub hold: f64,
    /// False: `hold` is [`DEFAULT_HOLD_N`], not derived from a load.
    pub hold_set: bool,
    pub max_insert: f64,
    /// `None`: the most demanding FDM filament.
    pub sized_for: Option<&'static Material>,
    /// The design's settings; a part may be printed with others.
    pub sizing: FdmSettings,
    pub dims: JointDims,
    /// In the joint frame.
    pub mover: ShapeId,
    /// In the joint frame.
    pub receiver: ShapeId,
    pub span: Span,
    pub ext: crate::joint_lock::JointExt,
}

impl std::fmt::Debug for JointSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let JointSpec {
            kind,
            style,
            range,
            hold,
            hold_set,
            max_insert,
            sized_for,
            sizing,
            dims,
            mover,
            receiver,
            span,
            ext,
        } = self;
        let mut d = f.debug_struct("JointSpec");
        d.field("kind", kind)
            .field("style", style)
            .field("range", range)
            .field("hold", hold)
            .field("hold_set", hold_set)
            .field("max_insert", max_insert)
            .field("sized_for", sized_for)
            .field("sizing", sizing)
            .field("dims", dims)
            .field("mover", mover)
            .field("receiver", receiver)
            .field("span", span);
        if !ext.is_empty() {
            d.field("ext", ext);
        }
        d.finish()
    }
}

impl JointSpec {
    pub fn lock(&self) -> Option<&crate::joint_lock::LockSpec> {
        self.ext.lock.as_ref()
    }

    pub fn tongue(&self) -> Option<&crate::joint_tongue::TongueSpec> {
        self.ext.tongue.as_ref()
    }

    pub fn style_ident(&self) -> &'static str {
        if self.ext.lock.is_some() || self.ext.tongue.is_some() {
            "snap_locked"
        } else {
            self.style.ident()
        }
    }

    /// (mover, receiver)
    pub fn feature_names(&self) -> (&'static str, &'static str) {
        if self.ext.peg {
            ("peg", "socket")
        } else {
            self.kind.feature_names()
        }
    }

    pub fn label(&self) -> String {
        match self.kind {
            JointKind::Ball => format!(
                "{} {} Ø{}mm",
                if self.ext.peg {
                    "peg"
                } else {
                    self.kind.name()
                },
                self.style_ident(),
                num(self.dims.d)
            ),
            JointKind::Hinge => format!(
                "{} {} Ø{}mm × {}mm",
                self.kind.name(),
                self.style.ident(),
                num(self.dims.d),
                num(self.dims.length)
            ),
            JointKind::Tongue => format!("tongue {} {}mm", self.style_ident(), num(self.dims.d)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointSide {
    /// The ball / pin, the connector's second operand.
    Mover,
    /// The socket / barrel, the first operand.
    Receiver,
    /// The collar, the third operand.
    Lock,
}

pub fn deg(rad: f64) -> String {
    num(rad.to_degrees())
}

pub fn num(v: f64) -> String {
    if !v.is_finite() {
        return format!("{v}");
    }
    let r = (v * 1000.0).round() / 1000.0;
    let r = if r == 0.0 { 0.0 } else { r };
    let s = format!("{r:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

pub fn pct(v: f64) -> String {
    format!("{}%", num(v * 100.0))
}

/// ± on a printed size.
pub fn size_tolerance(s: &FdmSettings) -> f64 {
    s.xy_tolerance.value.max(s.z_tolerance.value)
}

/// The thinnest printable wall.
pub fn shell(s: &FdmSettings) -> f64 {
    s.perimeters.value * s.line_width.value
}

/// On a width.
pub fn retention_margin(s: &FdmSettings) -> f64 {
    RETENTION_MARGIN_LINES * s.line_width.value
}

/// `(I, c)`: the second moment of area, and the distance to the extreme fibre, of an annular sector with the
/// half-angle `th`, bent radially.
pub fn ring_segment(ri: f64, ro: f64, th: f64) -> (f64, f64) {
    let area = th * (ro * ro - ri * ri);
    let ybar = 2.0 * th.sin() * (ro.powi(3) - ri.powi(3)) / (3.0 * area);
    let i0 = (ro.powi(4) - ri.powi(4)) / 4.0 * (th + th.sin() * th.cos());
    let ic = i0 - area * ybar * ybar;
    let c = (ro - ybar).max(ybar - ri * th.cos());
    (ic, c)
}

/// Across the layers; without a material the least of all FDM filaments.
pub fn design_strain(style: JointStyle, material: Option<&'static Material>) -> Option<f64> {
    let repeated = matches!(style, JointStyle::Snap { repeated: true });
    match material {
        Some(m) => m.snap_strain(repeated, true).map(|q| q.value),
        None => crate::material::MATERIALS
            .iter()
            .filter(|m| m.fdm_filament())
            .filter_map(|m| m.snap_strain(repeated, true).map(|q| q.value))
            .fold(None, |acc: Option<f64>, v| {
                Some(acc.map_or(v, |a| a.min(v)))
            }),
    }
}

/// mm, N.
#[derive(Clone, Copy, Debug)]
pub struct JointRequest {
    pub kind: JointKind,
    pub d: f64,
    /// Hinge only.
    pub width: f64,
    pub range: JointRange,
    pub style: JointStyle,
    pub material: Option<&'static Material>,
    /// Snap only.
    pub hold: Option<f64>,
    /// Snap only.
    pub max_insert: Option<f64>,
}

impl JointRequest {
    pub fn range_describe(&self) -> String {
        self.range.describe()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct JointBuildError {
    pub code: &'static str,
    pub message: String,
}

pub(crate) fn bad_arg(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0720",
        message,
    }
}

pub(crate) fn infeasible(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0722",
        message,
    }
}

pub fn validate_request(r: &JointRequest) -> Result<(), JointBuildError> {
    if !(r.d.is_finite() && r.d > 0.0 && r.d <= MAX_JOINT_SIZE_MM) {
        return Err(bad_arg(format!(
            "the {} diameter must be in (0mm, {}mm] (a printed joint), found {}mm",
            r.kind.name(),
            num(MAX_JOINT_SIZE_MM),
            num(r.d)
        )));
    }
    if r.kind == JointKind::Hinge
        && !(r.width.is_finite() && r.width > 0.0 && r.width <= 4.0 * MAX_JOINT_SIZE_MM)
    {
        return Err(bad_arg(format!(
            "the hinge width (barrel length) must be in (0mm, {}mm], found {}mm",
            num(4.0 * MAX_JOINT_SIZE_MM),
            num(r.width)
        )));
    }
    match r.range {
        JointRange::Ball { tilt, twist } => {
            if !(tilt.is_finite() && (0.0..std::f64::consts::FRAC_PI_2).contains(&tilt)) {
                return Err(bad_arg(format!(
                    "the ball tilt must be in [0°, 90°), found {}°",
                    deg(tilt)
                )));
            }
            if !(twist.is_finite() && (0.0..=std::f64::consts::TAU + 1e-12).contains(&twist)) {
                return Err(bad_arg(format!(
                    "the ball twist must be in [0°, 360°] (the largest twist either way; 180° \
                     or more is unlimited), found {}°",
                    deg(twist)
                )));
            }
        }
        JointRange::Hinge { lo, hi } => {
            if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                return Err(bad_arg(format!(
                    "the hinge range must be `lo < hi`, found {}°..{}°",
                    deg(lo),
                    deg(hi)
                )));
            }
            if hi - lo > std::f64::consts::TAU + 1e-12 {
                return Err(bad_arg(format!(
                    "the hinge range spans {}°, more than a full turn (360°)",
                    deg(hi - lo)
                )));
            }
        }
    }
    if r.style == JointStyle::Keyed
        && (r.material.is_some() || r.hold.is_some() || r.max_insert.is_some())
    {
        return Err(bad_arg(
            "a keyed joint is sized by geometry alone; the material / hold-force arguments \
             apply to `snap` joints — drop them"
                .to_string(),
        ));
    }
    if let Some(m) = r.material {
        if !m.fdm_filament() {
            return Err(bad_arg(format!(
                "a snap joint is sized for an FDM filament (pla, petg, abs); `{}` is not one",
                m.ident
            )));
        }
    }
    if let Some(h) = r.hold {
        if !(h.is_finite() && h > 0.0 && h <= MAX_JOINT_FORCE_N) {
            return Err(bad_arg(format!(
                "the required hold (pull-out) force must be in (0N, {}N], found {}N",
                num(MAX_JOINT_FORCE_N),
                num(h)
            )));
        }
    }
    if let Some(f) = r.max_insert {
        if !(f.is_finite() && f > 0.0 && f <= MAX_JOINT_FORCE_N) {
            return Err(bad_arg(format!(
                "the largest insertion force must be in (0N, {}N], found {}N",
                num(MAX_JOINT_FORCE_N),
                num(f)
            )));
        }
    }
    Ok(())
}

/// `half`: half the opening. The lip reaches up to `z_top`.
pub(crate) fn neck_for_tilt(half: f64, z_top: f64, tilt: f64, tol: f64, rc: f64) -> f64 {
    let z = z_top + tol / 2.0;
    2.0 * tilt.cos() * (half - tol / 2.0 - rc - z * tilt.tan()) - tol
}

pub fn size_joint(
    r: &JointRequest,
    s: &FdmSettings,
    fuel: &mut u64,
) -> Result<JointDims, JointBuildError> {
    validate_request(r)?;
    if r.kind == JointKind::Tongue {
        return Err(bad_arg(
            "a tongue snap is built by `tongue_joint(t, plate, snap_locked …)`".to_string(),
        ));
    }
    let rc = s.running_clearance.value;
    let gpi = s.print_in_place_clearance.value;
    let tol = size_tolerance(s);
    let sd = shell(s);
    let lw = s.line_width.value;
    let m = retention_margin(s);
    let d = r.d;
    let rr = d / 2.0;
    let cavity_d = d + 2.0 * rc;
    let rcav = cavity_d / 2.0;
    let mut dims = JointDims {
        d,
        cavity_d,
        opening: 0.0,
        length: 0.0,
        flats: d,
        flat_angle: 0.0,
        neck_d: 0.0,
        lip_top: 0.0,
        hook_z: 0.0,
        mover_top: 0.0,
        receiver_bottom: 0.0,
        receiver_width: 0.0,
        cheek_gap: 0.0,
        fingers: 0,
        finger_t: 0.0,
        finger_len: 0.0,
        finger_ri: 0.0,
        finger_half_angle: 0.0,
        finger_b: 0.0,
        finger_root: 0.0,
        slit: 0.0,
        sized_strain: 0.0,
    };
    let opening = d - 2.0 * tol - m;
    if opening <= 2.0 * lw {
        return Err(infeasible(format!(
            "a Ø{}mm {} is too small for this process: the retaining opening would be {}mm \
             (Ø − 2 × tolerance {}mm − margin {}mm); use a {} of at least Ø{}mm or a finer \
             process (smaller `xy_tolerance` / `line_width`)",
            num(d),
            r.kind.name(),
            num(opening),
            num(tol),
            num(m),
            r.kind.name(),
            num(2.0 * tol + m + 2.0 * lw + 0.5)
        )));
    }
    dims.opening = opening;
    let tilt = match r.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => 0.0,
    };
    let keyed =
        if r.style == JointStyle::Keyed {
            let (escape_inside, g) = match r.range {
                JointRange::Ball { tilt, twist } => (
                    twist >= std::f64::consts::FRAC_PI_2,
                    (tilt + twist).min(std::f64::consts::FRAC_PI_2).sin(),
                ),
                JointRange::Hinge { lo, hi } => (
                    hi - lo >= std::f64::consts::PI,
                    ((hi - lo) / 2.0).min(std::f64::consts::FRAC_PI_2).sin(),
                ),
            };
            let g = if escape_inside { 0.0 } else { g };
            let feasible = |slot: f64| -> bool {
                let wf = slot - 2.0 * tol - 2.0 * rc;
                wf > 2.0 * lw && flatted_width_at(d - tol, wf - tol, g) >= slot + tol + m - 1e-9
            };
            let lo_slot = 2.0 * lw;
            let step = ((opening - lo_slot) / SLOT_STEPS as f64).max(0.01);
            let mut slot = opening;
            while slot > lo_slot && !feasible(slot) {
                spend(fuel)?;
                slot -= step;
            }
            if !feasible(slot) {
                let what = match r.range {
                    JointRange::Ball { .. } => "twist + tilt",
                    JointRange::Hinge { .. } => "range",
                };
                return Err(infeasible(format!(
                "a keyed Ø{}mm {} cannot keep its full width across the slot over its operating \
                 {what} ({}): its flats would turn too far across the slot; narrow the range, \
                 use a larger {}, or `snap`",
                num(d),
                r.kind.name(),
                r.range_describe(),
                if r.kind == JointKind::Ball { "ball" } else { "pin" }
            )));
            }
            Some((slot, slot - 2.0 * tol - 2.0 * rc))
        } else {
            None
        };
    let (opening, keyed_flats) = match keyed {
        Some((slot, wf)) => (slot, wf),
        None => (opening, d),
    };
    dims.opening = opening;
    match (r.kind, r.style) {
        (JointKind::Ball, JointStyle::Keyed) => {
            let flats = keyed_flats;
            let length = d + 2.0 * tol + 2.0 * rc;
            let t_h = (2.0 * sd).max(0.15 * d);
            let rh = rcav + t_h;
            let z_slot = (rcav * rcav - opening * opening / 4.0).max(0.0).sqrt();
            let z_top = z_slot + sd;
            let n_max = neck_for_tilt(opening / 2.0, z_top, tilt, tol, rc);
            let neck = n_max.min(NECK_MAX_FRACTION * d).min(flats);
            let n_min = (NECK_MIN_FRACTION * d).max(2.0 * sd);
            if neck < n_min {
                return Err(infeasible(tilt_message(r, neck, n_min, |t| {
                    neck_for_tilt(opening / 2.0, z_top, t, tol, rc)
                        .min(NECK_MAX_FRACTION * d)
                        .min(flats)
                        >= n_min
                })));
            }
            dims.flats = flats;
            dims.length = length;
            dims.neck_d = neck;
            dims.lip_top = z_top;
            dims.mover_top = z_top * tilt.cos() + rh * tilt.sin() + 2.0 * rc;
            dims.receiver_bottom = rcav + t_h;
            dims.receiver_width = 2.0 * rh;
        }
        (JointKind::Ball, JointStyle::Snap { .. }) => {
            let ro_hook = opening / 2.0;
            if ro_hook <= rr / std::f64::consts::SQRT_2 {
                return Err(infeasible(format!(
                    "the snap socket's hook opening (Ø{}mm) is too narrow for a Ø{}mm ball: the \
                     ball would bear on the hook face, not its edge (the validated model); use \
                     a larger ball or a finer process",
                    num(opening),
                    num(d)
                )));
            }
            let r_cup = rcav + sd;
            let r_i = r_cup + gpi;
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let z_top = hook_z + 1.5 * sd;
            let mut n = ((std::f64::consts::TAU * r_i / FINGER_ARC_MM).floor() as u32).clamp(4, 16);
            n -= n % 2;
            let slit = (2.0 * gpi).max(lw);
            if std::f64::consts::PI / n as f64 - (slit / 2.0) / r_i <= 0.0 {
                return Err(infeasible(format!(
                    "the snap socket's fingers would be thinner than their slits (Ø{}mm ball); \
                     use a larger ball",
                    num(d)
                )));
            }
            let n_max = neck_for_tilt(ro_hook, z_top, tilt, tol, rc);
            let neck = n_max.min(NECK_MAX_FRACTION * d);
            let n_min = (NECK_MIN_FRACTION * d).max(2.0 * sd);
            if neck < n_min {
                return Err(infeasible(tilt_message(r, neck, n_min, |t| {
                    neck_for_tilt(ro_hook, z_top, t, tol, rc).min(NECK_MAX_FRACTION * d) >= n_min
                })));
            }
            let probe = JointDims {
                fingers: n,
                finger_ri: r_i,
                hook_z,
                slit,
                ..dims
            };
            let (t_f, len, eps) = size_fingers(r, s, &probe, JointKind::Ball, fuel)?;
            let r_o = r_i + t_f;
            let half_angle = std::f64::consts::PI / n as f64 - (slit / 2.0) / r_o;
            let cup_floor = -(rcav + sd);
            let root = (hook_z - len).min(cup_floor);
            dims.hook_z = hook_z;
            let z_cup = seat_top(r.style, &dims, s);
            if z_cup < -0.5 * rr {
                return Err(infeasible(format!(
                    "the snap socket's seat cannot hold a Ø{}mm ball below its hooks with a \
                     {}mm print-in-place gap; use a larger ball",
                    num(d),
                    num(gpi)
                )));
            }
            dims.neck_d = neck;
            dims.lip_top = z_top;
            dims.fingers = n;
            dims.finger_t = t_f;
            dims.finger_len = hook_z - root;
            dims.finger_ri = r_i;
            dims.finger_half_angle = half_angle;
            dims.finger_root = root;
            dims.slit = slit;
            dims.sized_strain = eps;
            dims.mover_top = z_top * tilt.cos() + r_o * tilt.sin() + 2.0 * rc;
            dims.receiver_bottom = -(root - 2.0 * sd);
            dims.receiver_width = 2.0 * r_o;
        }
        (JointKind::Hinge, JointStyle::Keyed) => {
            let (lo, hi) = match r.range {
                JointRange::Hinge { lo, hi } => (lo, hi),
                JointRange::Ball { .. } => (0.0, 0.0),
            };
            let flats = keyed_flats;
            let t_h = (2.0 * sd).max(0.2 * d);
            let dh = cavity_d + 2.0 * t_h;
            dims.flats = flats;
            dims.flat_angle = (lo + hi) / 2.0;
            dims.length = r.width;
            dims.lip_top = dh / 2.0;
            dims.cheek_gap = r.width + 2.0 * rc;
            dims.mover_top = dh / 2.0 + 2.0 * rc;
            dims.receiver_bottom = dh / 2.0 + t_h;
            dims.receiver_width = dh;
            if flats < 2.0 * lw {
                return Err(infeasible(format!(
                    "a Ø{}mm keyed pin would keep only {}mm across its flats; use a pin of at \
                     least Ø{}mm",
                    num(d),
                    num(flats),
                    num(d + 2.0 * lw - flats + 0.5)
                )));
            }
        }
        (JointKind::Hinge, JointStyle::Snap { .. }) => {
            let ro_hook = opening / 2.0;
            if ro_hook <= rr / std::f64::consts::SQRT_2 {
                return Err(infeasible(format!(
                    "the snap clip's jaw gap ({}mm) is too narrow for a Ø{}mm pin: the pin would \
                     bear on the hook face, not its edge (the validated model); use a larger pin \
                     or a finer process",
                    num(opening),
                    num(d)
                )));
            }
            let t_s = sd;
            let y_ji = rcav + t_s + gpi;
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let z_top = hook_z + 1.5 * sd;
            let probe = JointDims {
                fingers: 2,
                finger_b: r.width,
                finger_ri: y_ji,
                hook_z,
                ..dims
            };
            let (t_j, len, eps) = size_fingers(r, s, &probe, JointKind::Hinge, fuel)?;
            let cradle_floor = -(rcav + sd);
            let root = (hook_z - len).min(cradle_floor);
            dims.hook_z = hook_z;
            let z_cradle = seat_top(r.style, &dims, s);
            if z_cradle < -0.5 * rr {
                return Err(infeasible(format!(
                    "the snap clip's cradle cannot hold a Ø{}mm pin below its hooks with a {}mm \
                     print-in-place gap; use a larger pin",
                    num(d),
                    num(gpi)
                )));
            }
            dims.length = r.width;
            dims.lip_top = z_top;
            dims.fingers = 2;
            dims.finger_t = t_j;
            dims.finger_len = hook_z - root;
            dims.finger_b = r.width;
            dims.finger_ri = y_ji;
            dims.finger_root = root;
            dims.slit = gpi;
            dims.sized_strain = eps;
            dims.cheek_gap = r.width + 2.0 * rc;
            let dh = 2.0 * (y_ji + t_j);
            dims.mover_top = (dh / 2.0).hypot(z_top) + 2.0 * rc;
            dims.receiver_bottom = -(root - 2.0 * sd);
            dims.receiver_width = dh;
        }
        (JointKind::Tongue, _) => {}
    }
    Ok(dims)
}

/// `(wall thickness, beam length from the root to the hook's lower edge, design strain)`
fn size_fingers(
    r: &JointRequest,
    s: &FdmSettings,
    probe: &JointDims,
    kind: JointKind,
    fuel: &mut u64,
) -> Result<(f64, f64, f64), JointBuildError> {
    let tol = size_tolerance(s);
    let sd = shell(s);
    let eps = design_strain(r.style, r.material).ok_or_else(|| {
        infeasible("no permissible snap strain is tabulated for the sizing material".into())
    })?;
    let moduli = crate::material::MATERIALS
        .iter()
        .filter(|m| m.fdm_filament())
        .map(|m| m.mechanical.youngs_modulus.value);
    let (e, e_ins) = match r.material {
        Some(m) => (
            m.mechanical.youngs_modulus.value,
            m.mechanical.youngs_modulus.value,
        ),
        None => (
            moduli.clone().fold(f64::INFINITY, f64::min),
            moduli.fold(0.0, f64::max),
        ),
    };
    let hold = r.hold.unwrap_or(DEFAULT_HOLD_N);
    let numbers = |t: f64, len: f64| -> FingerNumbers {
        let mut dm = *probe;
        dm.finger_t = t;
        dm.finger_len = len;
        let mut f = snap_numbers_with(&dm, kind, tol, tol, e);
        f.insertion *= e_ins / e;
        f
    };
    let max_insert = r.max_insert.unwrap_or(MAX_INSERTION_FORCE_N);
    let eps_s = SIZING_STRAIN_MARGIN * eps;
    let hold_s = SIZING_HOLD_MARGIN * hold;
    let insert_s = SIZING_INSERT_MARGIN * max_insert;
    let fits = |f: &FingerNumbers| f.strain.is_finite() && f.strain <= eps_s;
    let l_cap = FINGER_LENGTH_CAP_D * r.d + 10.0;
    let t_cap = FINGER_THICKNESS_CAP_SHELLS * sd;
    let mut len = 2.0 * sd + tol;
    let mut best_force = 0.0_f64;
    while len <= l_cap {
        spend(fuel)?;
        if fits(&numbers(sd, len)) {
            let (mut lo, mut hi) = (sd, t_cap);
            if fits(&numbers(hi, len)) {
                lo = hi;
            } else {
                for _ in 0..40 {
                    let mid = (lo + hi) / 2.0;
                    if fits(&numbers(mid, len)) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
            }
            let t_max = lo;
            best_force = best_force.max(numbers(t_max, len).pullout);
            if numbers(t_max, len).pullout >= hold_s {
                let (mut a, mut b) = (sd, t_max);
                if numbers(a, len).pullout < hold_s {
                    for _ in 0..40 {
                        let mid = (a + b) / 2.0;
                        if numbers(mid, len).pullout >= hold_s {
                            b = mid;
                        } else {
                            a = mid;
                        }
                    }
                } else {
                    b = a;
                }
                let t = ((b * 100.0).ceil() / 100.0).max(sd);
                let f = numbers(t, len);
                if fits(&f) && f.pullout >= hold_s && f.insertion <= insert_s {
                    return Ok((t, len, eps));
                }
            }
        }
        len *= 1.03;
    }
    let material_hint = if r.material.is_none() {
        "name the fingers' material (`…, snap, pla)` — unnamed, the fingers must hold with the \
         softest filament and press in with the stiffest)"
    } else {
        "size it for a stiffer material"
    };
    Err(infeasible(format!(
        "a Ø{}mm snap {} cannot stay within the {} permissible snap strain, hold {}N and \
         still press together by hand (≤ {}N: the sizing keeps {}% of the {}N limit as \
         margin; its fingers reach at most {}N of hold within {}mm): lower the required \
         hold, raise `max_insert`, {material_hint}, use a larger {} or `keyed`",
        num(r.d),
        kind.name(),
        pct(eps),
        num(hold),
        num(insert_s),
        num(100.0 * (1.0 - SIZING_INSERT_MARGIN)),
        num(max_insert),
        num(best_force),
        num(l_cap),
        if kind == JointKind::Ball {
            "ball"
        } else {
            "pin"
        }
    )))
}

const SLOT_STEPS: usize = 400;

pub(crate) fn spend(fuel: &mut u64) -> Result<(), JointBuildError> {
    if *fuel == 0 {
        return Err(JointBuildError {
            code: "E0300",
            message: "evaluation budget exceeded while sizing a joint".into(),
        });
    }
    *fuel -= 1;
    Ok(())
}

pub(crate) fn tilt_message(
    r: &JointRequest,
    neck: f64,
    n_min: f64,
    feasible: impl Fn(f64) -> bool,
) -> String {
    let tilt = match r.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => 0.0,
    };
    let (mut lo, mut hi) = (0.0_f64, tilt);
    if !feasible(0.0) {
        return format!(
            "a Ø{}mm {} ball cannot be retained with any neck of at least Ø{}mm for this \
             process; use a larger ball",
            num(r.d),
            r.style.ident(),
            num(n_min)
        );
    }
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if feasible(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    format!(
        "a tilt of {}° leaves a Ø{}mm ball only a Ø{}mm neck (needs at least Ø{}mm): reduce the \
         tilt to at most {}° or use a larger ball",
        deg(tilt),
        num(r.d),
        num(neck.max(0.0)),
        num(n_min),
        num((lo.to_degrees() * 10.0).floor() / 10.0)
    )
}

pub(crate) struct Ir<'d> {
    pub(crate) design: &'d mut Design,
    pub(crate) span: Span,
    pub(crate) axis: Option<ShapeId>,
}

impl Ir<'_> {
    pub(crate) fn z_axis(&mut self) -> ShapeId {
        if let Some(a) = self.axis {
            return a;
        }
        let a = crate::geom_stub::datum_z(self.design, self.span);
        self.axis = Some(a);
        a
    }
    pub(crate) fn sphere(&mut self, d: f64) -> ShapeId {
        self.design.add_shape(
            crate::ir::ShapeKind::Sphere {
                diameter: Quantity::mm(d),
            },
            self.span,
            Vec::new(),
        )
    }
    /// Along `+Z`, from `z = 0`.
    pub(crate) fn cyl(&mut self, d: f64, h: f64) -> ShapeId {
        let axis = self.z_axis();
        crate::geom_stub::cylinder(
            self.design,
            Quantity::mm(d),
            Quantity::mm(h),
            axis,
            self.span,
        )
    }
    pub(crate) fn boxed(&mut self, x: (f64, f64), y: (f64, f64), z: (f64, f64)) -> ShapeId {
        let b = crate::geom_stub::box3(
            self.design,
            Quantity::mm(x.1 - x.0),
            Quantity::mm(y.1 - y.0),
            Quantity::mm(z.1 - z.0),
            self.span,
        );
        self.mv(b, x.0, y.0, z.0)
    }
    pub(crate) fn mv(&mut self, s: ShapeId, dx: f64, dy: f64, dz: f64) -> ShapeId {
        crate::geom_stub::translate_shape(
            self.design,
            s,
            Quantity::mm(dx),
            Quantity::mm(dy),
            Quantity::mm(dz),
            self.span,
        )
    }
    pub(crate) fn rot(&mut self, s: ShapeId, axis: [f64; 3], angle: f64) -> ShapeId {
        crate::geom_stub::rotate_shape(
            self.design,
            s,
            Quantity::ratio(axis[0]),
            Quantity::ratio(axis[1]),
            Quantity::ratio(axis[2]),
            Quantity::rad(angle),
            self.span,
        )
    }
    pub(crate) fn cut(&mut self, a: ShapeId, b: ShapeId) -> ShapeId {
        crate::geom_stub::cut(self.design, a, b, self.span)
    }
    pub(crate) fn intersect(&mut self, a: ShapeId, b: ShapeId) -> ShapeId {
        crate::geom_stub::intersect(self.design, a, b, self.span)
    }
    pub(crate) fn fuse(&mut self, parts: &[ShapeId]) -> ShapeId {
        if parts.len() == 1 {
            return parts[0];
        }
        crate::geom_stub::fuse(self.design, parts, self.span)
    }
    pub(crate) fn polygon(&mut self, pts: &[(f64, f64)]) -> crate::ir::ProfileId {
        crate::geom_stub::polygon_profile(
            self.design,
            pts.iter()
                .map(|&(x, y)| (Quantity::mm(x), Quantity::mm(y)))
                .collect(),
        )
    }
    pub(crate) fn outline(&mut self, pts: &[OPt]) -> crate::ir::ProfileId {
        let q = |(x, y): (f64, f64)| (Quantity::mm(x), Quantity::mm(y));
        crate::geom_stub::outline_profile(
            self.design,
            pts.iter()
                .map(|&(at, through)| crate::ir::OutlineVertex {
                    at: q(at),
                    arc_through: through.map(q),
                })
                .collect(),
        )
    }
    /// `axis_offset`: of the axis from the profile's origin.
    fn revolve_id(&mut self, p: crate::ir::ProfileId, angle: f64, axis_offset: f64) -> ShapeId {
        self.design.add_shape(
            crate::ir::ShapeKind::RevolveProfile {
                profile: p,
                angle: Quantity::rad(angle),
                axis_offset: Quantity::mm(axis_offset),
            },
            self.span,
            Vec::new(),
        )
    }
    /// `(r, z)` points, a full turn about `+Z`.
    pub(crate) fn revolve(&mut self, pts: &[(f64, f64)]) -> ShapeId {
        let p = self.polygon(pts);
        self.revolve_id(p, std::f64::consts::TAU, 0.0)
    }
    /// `(r, z)` points, from the `+X` half-plane counter-clockwise.
    pub(crate) fn revolve_part(&mut self, pts: &[(f64, f64)], angle: f64) -> ShapeId {
        let p = self.polygon(pts);
        self.revolve_id(p, angle, 0.0)
    }
    /// `(r, z)` points, from the `+X` half-plane counter-clockwise.
    pub(crate) fn revolve_outline(&mut self, pts: &[OPt], angle: f64) -> ShapeId {
        let p = self.outline(pts);
        self.revolve_id(p, angle, 0.0)
    }
    /// Its centre circle lies in `z = 0`.
    pub(crate) fn torus(&mut self, major: f64, minor: f64) -> ShapeId {
        let p = self.outline(&[
            ((minor, 0.0), Some((0.0, minor))),
            ((-minor, 0.0), Some((0.0, -minor))),
        ]);
        self.revolve_id(p, std::f64::consts::TAU, major)
    }
    /// Along `+X`.
    pub(crate) fn cyl_x(&mut self, d: f64, x0: f64, x1: f64) -> ShapeId {
        let c = self.cyl(d, x1 - x0);
        let r = self.rot(c, [0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2);
        self.mv(r, x0, 0.0, 0.0)
    }
    /// `(y, z)` points, along `+X`.
    pub(crate) fn extrude_x(&mut self, pts: &[(f64, f64)], x0: f64, x1: f64) -> ShapeId {
        let p = self.polygon(pts);
        self.extrude_x_id(p, x0, x1)
    }
    /// `(y, z)` points, along `+X`.
    pub(crate) fn extrude_x_outline(&mut self, pts: &[OPt], x0: f64, x1: f64) -> ShapeId {
        let p = self.outline(pts);
        self.extrude_x_id(p, x0, x1)
    }
    fn extrude_x_id(&mut self, p: crate::ir::ProfileId, x0: f64, x1: f64) -> ShapeId {
        let axis = self.z_axis();
        let e = crate::geom_stub::extrude(self.design, p, Quantity::mm(x1 - x0), axis, self.span);
        // The section's (x, y, z) become the joint's (y, z, x).
        let s3 = 1.0 / 3.0_f64.sqrt();
        let r = self.rot(e, [s3, s3, s3], 2.0 * std::f64::consts::PI / 3.0);
        self.mv(r, x0, 0.0, 0.0)
    }
}

/// A vertex, and a point of the edge to the next one when that is an arc.
pub(crate) type OPt = ((f64, f64), Option<(f64, f64)>);

/// Of the shorter arc about `c`.
pub(crate) fn arc_mid(c: (f64, f64), p: (f64, f64), q: (f64, f64)) -> (f64, f64) {
    let r = (p.0 - c.0).hypot(p.1 - c.1);
    let a0 = (p.1 - c.1).atan2(p.0 - c.0);
    let a1 = (q.1 - c.1).atan2(q.0 - c.0);
    let mut d = a1 - a0;
    if d > std::f64::consts::PI {
        d -= std::f64::consts::TAU;
    } else if d < -std::f64::consts::PI {
        d += std::f64::consts::TAU;
    }
    let a = a0 + d / 2.0;
    (c.0 + r * a.cos(), c.1 + r * a.sin())
}

/// Without repeated vertices; a dropped one hands on its outgoing edge.
pub(crate) fn clean_outline(pts: &[OPt]) -> Vec<OPt> {
    let same = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9;
    let mut out: Vec<OPt> = Vec::with_capacity(pts.len());
    for &(p, through) in pts {
        match out.last_mut() {
            Some(last) if same(last.0, p) => last.1 = through,
            _ => out.push((p, through)),
        }
    }
    if out.len() > 1 && same(out[0].0, out[out.len() - 1].0) {
        out.pop();
    }
    out
}

/// `(mover, receiver)` in the joint frame.
pub fn build_features(
    design: &mut Design,
    r: &JointRequest,
    s: &FdmSettings,
    dims: &JointDims,
    span: Span,
) -> (ShapeId, ShapeId) {
    let mut ir = Ir {
        design,
        span,
        axis: None,
    };
    let rc = s.running_clearance.value;
    let gpi = s.print_in_place_clearance.value;
    let sd = shell(s);
    let d = dims.d;
    let rr = d / 2.0;
    let rcav = dims.cavity_d / 2.0;
    match (r.kind, r.style) {
        (JointKind::Ball, JointStyle::Keyed) => {
            let ball = ir.sphere(d);
            let neck = ir.cyl(dims.neck_d, dims.mover_top);
            let body = ir.fuse(&[ball, neck]);
            let w = dims.flats / 2.0;
            let big = rr + 1.0;
            let fa = ir.boxed((-big, big), (w, big), (-big, big));
            let fb = ir.boxed((-big, big), (-big, -w), (-big, big));
            let flats = ir.fuse(&[fa, fb]);
            let mover = ir.cut(body, flats);
            let t_h = dims.receiver_bottom - rcav;
            let rh = dims.receiver_width / 2.0;
            let housing = ir.revolve(&[
                (0.0, -dims.receiver_bottom),
                (rh, -dims.receiver_bottom),
                (rh, dims.lip_top),
                (0.0, dims.lip_top),
            ]);
            let _ = t_h;
            let cavity = ir.sphere(dims.cavity_d);
            let hollow = ir.cut(housing, cavity);
            let slot = ir.boxed(
                (-dims.opening / 2.0, dims.opening / 2.0),
                (-dims.length / 2.0, dims.length / 2.0),
                (0.0, dims.lip_top + 1.0),
            );
            let receiver = ir.cut(hollow, slot);
            (mover, receiver)
        }
        (JointKind::Ball, JointStyle::Snap { .. }) => {
            let ball = ir.sphere(d);
            let neck = ir.cyl(dims.neck_d, dims.mover_top);
            let mover = ir.fuse(&[ball, neck]);
            let ro_hook = dims.opening / 2.0;
            let r_cup = rcav + sd;
            let r_i = dims.finger_ri;
            let r_o = r_i + dims.finger_t;
            let ch = 0.5 * sd;
            let z_top = dims.lip_top;
            let z_h = dims.hook_z;
            let z_u = z_h - (r_i - ro_hook);
            let root = dims.finger_root;
            let z_bb = -dims.receiver_bottom;
            let z_cup = seat_top(r.style, dims, s);
            let body = ir.revolve(&[
                (0.0, z_bb),
                (r_o, z_bb),
                (r_o, z_top),
                (ro_hook + ch, z_top),
                (ro_hook, z_top - ch),
                (ro_hook, z_h),
                (r_i, z_u),
                (r_i, root),
                (r_cup, root),
                (r_cup, z_cup),
                (0.0, z_cup),
            ]);
            let cavity = ir.sphere(dims.cavity_d);
            let hollow = ir.cut(body, cavity);
            let w = dims.slit / 2.0;
            let mut slits = Vec::new();
            for k in 0..dims.fingers {
                let a = ir.boxed((-w, w), (r_cup + gpi / 2.0, r_o + 1.0), (root, z_top + 1.0));
                let b = ir.boxed((-w, w), (0.0, r_o + 1.0), (z_cup + gpi / 2.0, z_top + 1.0));
                let ab = ir.fuse(&[a, b]);
                let ang = std::f64::consts::TAU * k as f64 / dims.fingers as f64;
                let placed = if k == 0 {
                    ab
                } else {
                    ir.rot(ab, [0.0, 0.0, 1.0], ang)
                };
                slits.push(placed);
            }
            let tool = ir.fuse(&slits);
            let receiver = ir.cut(hollow, tool);
            (mover, receiver)
        }
        (JointKind::Hinge, style) => {
            let w = dims.length;
            let t_ch = (2.0 * sd).max(0.25 * d);
            let half_gap = dims.cheek_gap / 2.0;
            let x_out = half_gap + t_ch;
            let pin_round = ir.cyl_x(d, -x_out, x_out);
            let pin = if style == JointStyle::Keyed {
                let wf = dims.flats / 2.0;
                let big = rr + 1.0;
                let fa = ir.boxed((-x_out - 1.0, x_out + 1.0), (-big, big), (wf, big));
                let fb = ir.boxed((-x_out - 1.0, x_out + 1.0), (-big, big), (-big, -wf));
                let f = ir.fuse(&[fa, fb]);
                let f = if dims.flat_angle == 0.0 {
                    f
                } else {
                    ir.rot(f, [1.0, 0.0, 0.0], -dims.flat_angle)
                };
                ir.cut(pin_round, f)
            } else {
                pin_round
            };
            let r_ch = dims.receiver_width / 2.0;
            let mut parts = vec![pin];
            for side in [1.0_f64, -1.0] {
                let (x0, x1) = if side > 0.0 {
                    (half_gap, x_out)
                } else {
                    (-x_out, -half_gap)
                };
                let disc = ir.cyl_x(2.0 * r_ch, x0, x1);
                let arm = ir.boxed((x0, x1), (-r_ch, r_ch), (0.0, dims.mover_top));
                parts.push(disc);
                parts.push(arm);
            }
            let mover = ir.fuse(&parts);
            let receiver = if style == JointStyle::Keyed {
                let dh = dims.receiver_width;
                let barrel = ir.cyl_x(dh, -w / 2.0, w / 2.0);
                let foot = ir.boxed(
                    (-w / 2.0, w / 2.0),
                    (-dh / 2.0, dh / 2.0),
                    (-dims.receiver_bottom, 0.0),
                );
                let body = ir.fuse(&[barrel, foot]);
                let bore = ir.cyl_x(dims.cavity_d, -w / 2.0 - 1.0, w / 2.0 + 1.0);
                let hollow = ir.cut(body, bore);
                let slot = ir.boxed(
                    (-w / 2.0 - 1.0, w / 2.0 + 1.0),
                    (-dims.opening / 2.0, dims.opening / 2.0),
                    (0.0, dh / 2.0 + 1.0),
                );
                ir.cut(hollow, slot)
            } else {
                let ro_hook = dims.opening / 2.0;
                let y_c = rcav + sd;
                let y_ji = y_c + gpi;
                let y_jo = y_ji + dims.finger_t;
                let ch = 0.5 * sd;
                let z_top = dims.lip_top;
                let z_h = dims.hook_z;
                let z_u = z_h - (y_ji - ro_hook);
                let root = dims.finger_root;
                let z_bb = -dims.receiver_bottom;
                let z_cr = seat_top(style, dims, s);
                let section = [
                    (-y_jo, z_bb),
                    (y_jo, z_bb),
                    (y_jo, z_top),
                    (ro_hook + ch, z_top),
                    (ro_hook, z_top - ch),
                    (ro_hook, z_h),
                    (y_ji, z_u),
                    (y_ji, root),
                    (y_c, root),
                    (y_c, z_cr),
                    (-y_c, z_cr),
                    (-y_c, root),
                    (-y_ji, root),
                    (-y_ji, z_u),
                    (-ro_hook, z_h),
                    (-ro_hook, z_top - ch),
                    (-ro_hook - ch, z_top),
                    (-y_jo, z_top),
                ];
                let clip = ir.extrude_x(&section, -w / 2.0, w / 2.0);
                let bore = ir.cyl_x(dims.cavity_d, -w / 2.0 - 1.0, w / 2.0 + 1.0);
                ir.cut(clip, bore)
            };
            let _ = rc;
            (mover, receiver)
        }
        (JointKind::Tongue, _) => {
            let a = ir.boxed((0.0, sd), (0.0, sd), (0.0, sd));
            let b = ir.boxed((0.0, sd), (0.0, sd), (-sd, 0.0));
            (a, b)
        }
    }
}

/// Carries the joint frame of `base` into the coordinates of `placed`.
pub fn placed_joint_frame(
    design: &Design,
    base: ShapeId,
    placed: ShapeId,
) -> Result<Transform, String> {
    let f_base = crate::history::construction_frame(design, base)?;
    let f_placed = crate::history::construction_frame(design, placed)?;
    Ok(Transform::from_frame(&f_placed).compose(&Transform::from_frame(&f_base).inverse()))
}

/// `(index into Design::joints, side)`; through `move` / `rotate` only.
pub fn trace_feature(design: &Design, shape: ShapeId) -> Option<(usize, JointSide)> {
    let mut cur = shape;
    for _ in 0..=design.shapes.len() {
        for (k, j) in design.joints.iter().enumerate() {
            if j.mover == cur {
                return Some((k, JointSide::Mover));
            }
            if j.receiver == cur {
                return Some((k, JointSide::Receiver));
            }
            if j.lock().is_some_and(|l| l.shape == cur) {
                return Some((k, JointSide::Lock));
            }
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

/// `None`: the lock of a joint without one.
pub fn side_shape(spec: &JointSpec, side: JointSide) -> Option<ShapeId> {
    match side {
        JointSide::Mover => Some(spec.mover),
        JointSide::Receiver => Some(spec.receiver),
        JointSide::Lock => spec.lock().map(|l| l.shape),
    }
}

pub fn side_name(spec: &JointSpec, side: JointSide) -> &'static str {
    let (m, r) = spec.feature_names();
    match side {
        JointSide::Mover => m,
        JointSide::Receiver => r,
        JointSide::Lock => "lock",
    }
}

/// Of the evenly loaded contact patch about the contact direction [estimated].
pub const BEARING_HALF_ANGLE_DEG: f64 = 45.0;

/// Of the sizing `running_clearance`, to either side of the contact surface.
pub const BEARING_BAND_CLEARANCE: f64 = 0.5;

pub const BEARING_BAND_MIN_MM: f64 = 0.02;

/// `z` of the top of the rigid seat, in the joint frame.
pub fn seat_top(style: JointStyle, dims: &JointDims, s: &FdmSettings) -> f64 {
    match style {
        JointStyle::Keyed => 0.0,
        JointStyle::Snap { .. } => {
            let r_seat = dims.cavity_d / 2.0 + shell(s);
            (dims.hook_z + dims.opening / 2.0
                - r_seat
                - std::f64::consts::SQRT_2 * s.print_in_place_clearance.value
                - 1e-3)
                .min(0.0)
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Bearing {
    /// Index into [`Design::joints`].
    pub joint: usize,
    pub side: JointSide,
    /// In the part's frame.
    pub centre: [f64; 3],
    /// From the joint's centre, in the joint frame (unit).
    pub contact: [f64; 3],
    /// The same in the part's frame.
    pub contact_part: [f64; 3],
    /// Of the contact surface.
    pub radius: f64,
    /// A solid that selects the patch, in the part's frame.
    pub region: ShapeId,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TensionBearings {
    /// At `a`.
    pub fixture: Bearing,
    /// At `b`.
    pub force: Bearing,
    /// From `a` to `b`, in the part's frame (unit).
    pub direction: [f64; 3],
    /// In the part's frame.
    pub force_vector: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TensionArg {
    A,
    B,
    Tension,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TensionError {
    pub code: &'static str,
    pub message: String,
    pub at: TensionArg,
}

/// Through booleans (not a cut's tool), fillets, chamfers and shells; not through a `move`, `rotate`, `mirror`
/// or pattern, which change the frame.
pub fn part_contains(design: &Design, part: ShapeId, feature: ShapeId) -> bool {
    use crate::ir::ShapeKind as K;
    let mut seen = vec![false; design.shapes.len()];
    let mut stack = vec![part];
    while let Some(id) = stack.pop() {
        if id == feature {
            return true;
        }
        let Some(s) = design.shapes.get(id.0) else {
            continue;
        };
        if std::mem::replace(&mut seen[id.0], true) {
            continue;
        }
        match s.kind {
            K::Union | K::Fuse | K::Intersect => stack.extend(s.inputs.iter().copied()),
            K::Cut
            | K::CutOpt
            | K::Fillet { .. }
            | K::Chamfer { .. }
            | K::FilletIn { .. }
            | K::ChamferIn { .. }
            | K::FilletEdges { .. }
            | K::ChamferEdges { .. }
            | K::Shell { .. } => stack.extend(s.inputs.first().copied()),
            _ => {}
        }
    }
    false
}

/// In the order they apply; `None` when `placed` is not `base` moved and rotated.
fn placement_chain(
    design: &Design,
    base: ShapeId,
    placed: ShapeId,
) -> Option<Vec<crate::ir::ShapeKind>> {
    let mut chain = Vec::new();
    let mut cur = placed;
    for _ in 0..=design.shapes.len() {
        if cur == base {
            chain.reverse();
            return Some(chain);
        }
        let s = design.shapes.get(cur.0)?;
        match s.kind {
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. } => {
                chain.push(s.kind.clone());
                cur = *s.inputs.first()?;
            }
            _ => return None,
        }
    }
    None
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    (n.is_finite() && n > 1e-12).then(|| [v[0] / n, v[1] / n, v[2] / n])
}

/// `f`: the direction of the force on the part, in its frame (unit).
fn bearing(
    design: &mut Design,
    k: usize,
    side: JointSide,
    placed: ShapeId,
    f: [f64; 3],
    (label, at): (&str, TensionArg),
    span: Span,
) -> Result<Bearing, TensionError> {
    let bad = |code: &'static str, message: String| TensionError { code, message, at };
    let spec = design.joints[k].clone();
    if spec.kind == JointKind::Tongue {
        return Err(bad(
            "E0813",
            format!(
                "`{label}` is a tongue snap's feature: a tongue joint is a rigid attachment, not                  a chain joint — load its part with `load_case` and an explicit `force`"
            ),
        ));
    }
    let base = match side {
        JointSide::Mover => spec.mover,
        JointSide::Receiver => spec.receiver,
        JointSide::Lock => {
            return Err(bad(
                "E0813",
                format!(
                    "`{label}` is a joint's lock collar, which carries no chain tension: pass the \
                     placed socket or ball the tension runs through"
                ),
            ))
        }
    };
    let frame = placed_joint_frame(design, base, placed).map_err(|e| {
        bad(
            "E0813",
            format!("the joint frame of `{label}` cannot be derived: {e}"),
        )
    })?;
    let chain = placement_chain(design, base, placed).ok_or_else(|| {
        bad(
            "E0813",
            format!("`{label}` is not a joint feature placed by `move` / `rotate` only"),
        )
    })?;
    let r = frame.rot;
    let fj = [
        r[0][0] * f[0] + r[1][0] * f[1] + r[2][0] * f[2],
        r[0][1] * f[0] + r[1][1] * f[1] + r[2][1] * f[2],
        r[0][2] * f[0] + r[1][2] * f[1] + r[2][2] * f[2],
    ];
    let sign = if side == JointSide::Receiver {
        1.0
    } else {
        -1.0
    };
    let mut w = [sign * fj[0], sign * fj[1], sign * fj[2]];
    let (mover_name, receiver_name) = spec.kind.feature_names();
    let feature = if side == JointSide::Mover {
        mover_name
    } else {
        receiver_name
    };
    if spec.kind == JointKind::Hinge {
        if w[0].abs() > 1e-6 {
            return Err(bad(
                "E0814",
                format!(
                    "the tension pulls the hinge {feature} `{label}` along its axis ({}° out \
                     of the plane across the pin): a hinge bears a load across its pin, its \
                     cheeks are not a thrust bearing; orient the hinges so the chain pulls \
                     across their axes (joint `+X` perpendicular to the line between the joint \
                     centres)",
                    deg(w[0].abs().min(1.0).asin())
                ),
            ));
        }
        w = unit([0.0, w[1], w[2]]).unwrap_or([0.0, 0.0, -1.0]);
    }
    let dm = spec.dims;
    let s = spec.sizing;
    let rcav = dm.cavity_d / 2.0;
    let seat = seat_top(spec.style, &dm, &s);
    if w[2] * rcav > seat + 1e-9 {
        let above = w[2].clamp(-1.0, 1.0).asin() - (seat / rcav).clamp(-1.0, 1.0).asin();
        let through = match spec.style {
            JointStyle::Keyed => "its slot, which bears nothing".to_string(),
            JointStyle::Snap { .. } => format!(
                "its elastic hooks, which hold only the snap pull-out force (the `hold` of \
                 {}N), not a chain tension",
                num(spec.hold)
            ),
        };
        return Err(bad(
            "E0814",
            format!(
                "the tension pulls the {feature} `{label}` toward its joint's OPENING: the \
                 contact lies {}° above the rim of the {} seat (joint frame `+Z` is the \
                 opening axis), so the load would go through {through}; orient the joint so \
                 the chain pulls ACROSS its opening axis (as a chain of hanging balls does: \
                 the opening up, the pull horizontal) or into its seat",
                deg(above),
                spec.kind.name()
            ),
        ));
    }
    let radius = if side == JointSide::Receiver {
        rcav
    } else {
        dm.d / 2.0
    };
    let band = (BEARING_BAND_CLEARANCE * s.running_clearance.value).max(BEARING_BAND_MIN_MM);
    let phi = BEARING_HALF_ANGLE_DEG.to_radians();
    let mut ir = Ir {
        design,
        span,
        axis: None,
    };
    let e = radius + band + 1.0;
    let shell = match spec.kind {
        JointKind::Ball => {
            let outer = ir.sphere(2.0 * (radius + band));
            let inner = ir.sphere(2.0 * (radius - band));
            ir.cut(outer, inner)
        }
        JointKind::Hinge | JointKind::Tongue => {
            let half = dm.length / 2.0;
            let outer = ir.cyl_x(2.0 * (radius + band), -half, half);
            let inner = ir.cyl_x(2.0 * (radius - band), -half - 1.0, half + 1.0);
            ir.cut(outer, inner)
        }
    };
    // {p · w ≥ radius · cos φ}
    let slab = ir.boxed((-e, e), (-e, e), (radius * phi.cos(), e));
    let axis = [-w[1], w[0], 0.0];
    let cap = if axis[0].hypot(axis[1]) > 1e-12 {
        ir.rot(slab, axis, w[2].clamp(-1.0, 1.0).acos())
    } else if w[2] > 0.0 {
        slab
    } else {
        ir.rot(slab, [1.0, 0.0, 0.0], std::f64::consts::PI)
    };
    let below = ir.boxed((-e, e), (-e, e), (-e, seat + band));
    let patch = ir.intersect(shell, cap);
    let mut region = ir.intersect(patch, below);
    for kind in chain {
        region = design.add_shape(kind, span, vec![region]);
    }
    let contact_part = [
        r[0][0] * w[0] + r[0][1] * w[1] + r[0][2] * w[2],
        r[1][0] * w[0] + r[1][1] * w[1] + r[1][2] * w[2],
        r[2][0] * w[0] + r[2][1] * w[1] + r[2][2] * w[2],
    ];
    Ok(Bearing {
        joint: k,
        side,
        centre: frame.trans,
        contact: w,
        contact_part,
        radius,
        region,
    })
}

/// `a` is held, `b` is pulled away from it with `tension` (N, > 0). Both are placed builder features, fused into
/// `part` in its own frame. `labels`: the arguments' names, for messages.
pub fn tension_bearings(
    design: &mut Design,
    part: ShapeId,
    a: ShapeId,
    b: ShapeId,
    tension: f64,
    labels: (&str, &str),
    span: Span,
) -> Result<TensionBearings, TensionError> {
    if !(tension.is_finite() && tension > 0.0) {
        return Err(TensionError {
            code: "E0803",
            message: format!(
                "the chain tension must be a positive force, got {}N (a chain only pulls; \
                 model a push with `load_case`)",
                num(tension)
            ),
            at: TensionArg::Tension,
        });
    }
    let traced = |x: ShapeId, label: &str, at: TensionArg| {
        trace_feature(design, x).ok_or_else(|| TensionError {
            code: "E0813",
            message: format!(
                "`{label}` is not a joint feature: pass the PLACED feature of a \
                 `ball_joint` / `hinge_joint` (e.g. `let rear = move(j.socket, …);`, fused \
                 into the part), not the part or another solid"
            ),
            at,
        })
    };
    let (ka, sa) = traced(a, labels.0, TensionArg::A)?;
    let (kb, sb) = traced(b, labels.1, TensionArg::B)?;
    for (x, label, at) in [(a, labels.0, TensionArg::A), (b, labels.1, TensionArg::B)] {
        if !part_contains(design, part, x) {
            return Err(TensionError {
                code: "E0813",
                message: format!(
                    "`{label}` is not material of the loaded part: fuse the placed feature \
                     into it in the part's own frame (a feature reached only through a later \
                     `move` / `rotate`, or a cut's tool, does not count)"
                ),
                at,
            });
        }
    }
    let frame_of = |x: ShapeId, k: usize, side: JointSide, label: &str, at: TensionArg| {
        let spec = &design.joints[k];
        let base = side_shape(spec, side).unwrap_or(spec.receiver);
        placed_joint_frame(design, base, x).map_err(|e| TensionError {
            code: "E0813",
            message: format!("the joint frame of `{label}` cannot be derived: {e}"),
            at,
        })
    };
    let ca = frame_of(a, ka, sa, labels.0, TensionArg::A)?.trans;
    let cb = frame_of(b, kb, sb, labels.1, TensionArg::B)?.trans;
    let gap = [cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2]];
    let u = unit(gap)
        .filter(|_| (gap[0] * gap[0] + gap[1] * gap[1] + gap[2] * gap[2]).sqrt() > 1e-6)
        .ok_or_else(|| TensionError {
            code: "E0813",
            message: format!(
                "`{}` and `{}` share one joint centre: a tension runs between the part's TWO \
                 joints (the one it is held by and the one it is pulled by)",
                labels.0, labels.1
            ),
            at: TensionArg::B,
        })?;
    let fixture = bearing(
        design,
        ka,
        sa,
        a,
        [-u[0], -u[1], -u[2]],
        (labels.0, TensionArg::A),
        span,
    )?;
    let force = bearing(design, kb, sb, b, u, (labels.1, TensionArg::B), span)?;
    Ok(TensionBearings {
        fixture,
        force,
        direction: u,
        force_vector: [tension * u[0], tension * u[1], tension * u[2]],
    })
}

pub fn error(code: &str, message: impl Into<String>, span: Span) -> Diagnostic {
    Diagnostic::error(message, span).with_code(code)
}

pub fn worst(a: Status, b: Status) -> Status {
    match (a, b) {
        (Status::Fail, _) | (_, Status::Fail) => Status::Fail,
        (Status::Indeterminate, _) | (_, Status::Indeterminate) => Status::Indeterminate,
        _ => Status::Pass,
    }
}

pub fn assembly_step_text(spec: &JointSpec, who: &str, onto: &str) -> String {
    let (m, r) = spec.kind.feature_names();
    match (spec.kind, spec.style) {
        (JointKind::Ball, JointStyle::Keyed) => format!(
            "Join {who} and {onto} at their keyed ball joint: twist the ball 90° about its neck \
             so its flats line up with the socket's slot, push it in, then turn it back into its \
             range (it comes apart only at that twist)."
        ),
        (JointKind::Hinge, JointStyle::Keyed) => format!(
            "Join {who} and {onto} at their keyed hinge: turn the {m} to {}° so its flats line \
             up with the {r}'s slot, push it in, then turn it back into its {} range (it comes \
             apart only at that angle).",
            deg(keyed_hinge_assembly_angle(spec)),
            spec.range.describe()
        ),
        (JointKind::Tongue, _) => format!(
            "Snap {who} and {onto} together: push the tongue straight up through the {r}'s slot \
             until both hooks click into its hole (tongue snap_locked — locked by its own \
             geometry, no lock part)."
        ),
        (_, JointStyle::Snap { .. }) if spec.lock().is_some() => format!(
            "Snap {who} and {onto} together: with the {r}'s lock collar parked at its base, \
             press the {} straight into the {r} until its fingers spring back over it ({} \
             snap_locked) — then slide the collar up to lock it.",
            spec.feature_names().0,
            if spec.ext.peg {
                "peg"
            } else {
                spec.kind.name()
            }
        ),
        (_, JointStyle::Snap { .. }) => format!(
            "Snap {who} and {onto} together: press the {m} straight into the {r} until its \
             fingers spring back over it ({} {}).",
            spec.kind.name(),
            spec.style.ident()
        ),
    }
}

/// `who`: the collar.
pub fn lock_step_text(spec: &JointSpec, who: &str, onto: &str) -> String {
    let travel = spec.lock().map(|l| l.dims.travel).unwrap_or(0.0);
    format!(
        "Lock {who} on {onto}: BEFORE the {m} goes in, push the collar down over the socket's \
         finger tips (pockets over the pawls) until it rests on the flange; AFTER the snap, \
         slide it up {}mm until it clicks over the detent bumps and stops at the ledges \
         (locked: the {m} is then held by the hooks' strength).",
        num(travel),
        m = spec.feature_names().0
    )
}

/// On the side nearer to the neutral pose.
pub fn keyed_hinge_assembly_angle(spec: &JointSpec) -> f64 {
    let c = spec.dims.flat_angle;
    let a = c + std::f64::consts::FRAC_PI_2;
    let b = c - std::f64::consts::FRAC_PI_2;
    if a.abs() <= b.abs() {
        a
    } else {
        b
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Certified {
    /// Holds in the whole box.
    Pass {
        /// Proven.
        lower_bound: f64,
        /// Sampled.
        worst: f64,
        at: [f64; 3],
    },
    /// A sampled point is below the threshold.
    Fail { value: f64, at: [f64; 3] },
    /// The budget ran out.
    Indeterminate { worst: f64, evaluated: usize },
}

/// Proves `f >= threshold` in a box. `lower(centre, ρ, f(centre))` must be a lower bound of `f` over a box whose
/// points are all within `ρ = radius(half widths, centre)` of its centre. Rounding is allowed: 1e-9, of a threshold above 1
/// 1e-9 of it.
pub fn certify_min(
    lo: [f64; 3],
    hi: [f64; 3],
    threshold: f64,
    mut lower: impl FnMut(&[f64; 3], f64, f64) -> f64,
    radius: impl Fn(&[f64; 3], &[f64; 3]) -> f64,
    mut f: impl FnMut(&[f64; 3]) -> f64,
    budget: usize,
) -> Certified {
    let mut stack: Vec<([f64; 3], [f64; 3])> = vec![(lo, hi)];
    let mut evaluated = 0usize;
    let mut proven = f64::INFINITY;
    let threshold_lo = threshold - 1e-9 * threshold.abs().max(1.0);
    let mut worst = f64::INFINITY;
    let mut worst_at = lo;
    while let Some((a, b)) = stack.pop() {
        if evaluated >= budget {
            return Certified::Indeterminate { worst, evaluated };
        }
        evaluated += 1;
        let c = [
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
        ];
        let h = [
            (b[0] - a[0]) / 2.0,
            (b[1] - a[1]) / 2.0,
            (b[2] - a[2]) / 2.0,
        ];
        let v = f(&c);
        if !v.is_finite() {
            return Certified::Indeterminate { worst, evaluated };
        }
        if v < worst {
            worst = v;
            worst_at = c;
        }
        if v < threshold_lo {
            return Certified::Fail { value: v, at: c };
        }
        let rho = radius(&h, &c);
        let bound = lower(&c, rho, v);
        if bound >= threshold_lo {
            proven = proven.min(bound);
            continue;
        }
        let mut best = 0usize;
        let mut best_r = f64::INFINITY;
        for k in 0..3 {
            if h[k] <= 0.0 {
                continue;
            }
            let mut hh = h;
            hh[k] /= 2.0;
            let r = radius(&hh, &c);
            if r < best_r {
                best_r = r;
                best = k;
            }
        }
        if !best_r.is_finite() {
            return Certified::Indeterminate { worst, evaluated };
        }
        let mut b1 = b;
        b1[best] = c[best];
        let mut a2 = a;
        a2[best] = c[best];
        stack.push((a2, b));
        stack.push((a, b1));
    }
    Certified::Pass {
        lower_bound: if proven.is_finite() { proven } else { worst },
        worst,
        at: worst_at,
    }
}

/// `(half widths, centre)` → rad
pub type PoseRadius = fn(&[f64; 3], &[f64; 3]) -> f64;

/// Parameters: the tilt, its direction, the twist.
pub fn ball_pose_radius(h: &[f64; 3], c: &[f64; 3]) -> f64 {
    let phi_max = c[0] + h[0];
    h[0] + phi_max * h[1] + h[2]
}

/// By rows: the twist about the mover's axis, then the tilt by `phi` toward `psi`.
pub fn ball_pose(phi: f64, psi: f64, tau: f64) -> [[f64; 3]; 3] {
    let swing = Transform::rotation(-psi.sin(), psi.cos(), 0.0, phi)
        .unwrap_or(Transform::IDENTITY)
        .rot;
    let twist = Transform::rotation(0.0, 0.0, 1.0, tau)
        .unwrap_or(Transform::IDENTITY)
        .rot;
    matmul(&swing, &twist)
}

fn matmul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

/// `cos_a`: |n·u| of unit vectors.
pub fn flatted_width_at(d: f64, w: f64, cos_a: f64) -> f64 {
    let cos_a = cos_a.clamp(0.0, 1.0);
    let cos_b = (w / d).clamp(0.0, 1.0);
    if cos_a <= cos_b {
        return d;
    }
    d * (cos_a.acos() - cos_b.acos()).cos()
}

/// Along `u`, of a ball with two flats `w` apart whose normal is `n` (both unit).
pub fn flatted_width(d: f64, w: f64, n: [f64; 3], u: [f64; 3]) -> f64 {
    flatted_width_at(d, w, (n[0] * u[0] + n[1] * u[1] + n[2] * u[2]).abs())
}

/// `(tilt, its direction, twist)`: the inverse of [`ball_pose`].
pub fn swing_twist(r: &[[f64; 3]; 3]) -> (f64, f64, f64) {
    let a = [r[0][2], r[1][2], r[2][2]];
    let tilt = a[2].clamp(-1.0, 1.0).acos();
    let psi = if tilt < 1e-12 { 0.0 } else { a[1].atan2(a[0]) };
    let swing = ball_pose(tilt, psi, 0.0);
    let st = [
        [swing[0][0], swing[1][0], swing[2][0]],
        [swing[0][1], swing[1][1], swing[2][1]],
        [swing[0][2], swing[1][2], swing[2][2]],
    ];
    let tw = matmul(&st, r);
    let tau = tw[1][0].atan2(tw[0][0]);
    (tilt, psi, tau)
}

/// How far inside the range, negative outside. `r`: the mover's rotation in the joint frame.
pub fn range_margin(spec: &JointSpec, r: &[[f64; 3]; 3]) -> f64 {
    match spec.range {
        JointRange::Ball { tilt, twist } => {
            let (t, _, tau) = swing_twist(r);
            let tw = if twist >= std::f64::consts::PI {
                f64::INFINITY
            } else {
                twist - tau.abs()
            };
            (tilt - t).min(tw)
        }
        JointRange::Hinge { lo, hi } => {
            let a = r[2][1].atan2(r[1][1]);
            let mid = (lo + hi) / 2.0;
            let k = ((mid - a) / std::f64::consts::TAU).round();
            let a = a + k * std::f64::consts::TAU;
            (a - lo).min(hi - a)
        }
    }
}

#[derive(Clone, Debug)]
pub struct JointSite {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Index into [`Design::joints`].
    pub joint: usize,
    /// The graph (index into those given to [`joint_sites_over`]) of which [`Self::receiver`] and [`Self::mover`] are
    /// members.
    pub scope: usize,
    /// `None`: not in the graph.
    pub receiver: Option<usize>,
    /// `None`: not in the graph.
    pub mover: Option<usize>,
    /// (receiver, mover)
    pub names: (String, String),
    pub receiver_mfg: crate::ir::PartManufacturing,
    pub mover_mfg: crate::ir::PartManufacturing,
    /// The joint's `+Z` in the receiver part's frame.
    pub receiver_axis: Option<[f64; 3]>,
    /// The joint's `+X` in the mover part's frame.
    pub mover_x: Option<[f64; 3]>,
    pub lock: Option<LockSite>,
    pub span: Span,
}

#[derive(Clone, Debug)]
pub struct LockSite {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Index into the assembly graph.
    pub member: Option<usize>,
    pub name: String,
    pub mfg: crate::ir::PartManufacturing,
    /// The joint's `+Z` in the collar part's frame.
    pub axis: Option<[f64; 3]>,
}

pub fn joint_sites(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<JointSite> {
    joint_sites_over(design, std::slice::from_ref(graph))
}

/// One per emitted shape, the design's inferred root first; without any, that of the inferred root.
pub fn deliverable_graphs(
    design: &Design,
    roots: &[ShapeId],
) -> Vec<crate::assembly::AssemblyGraph> {
    deliverables(design, roots)
        .into_iter()
        .map(|(_, g)| g)
        .collect()
}

/// With the root of each.
fn deliverables(
    design: &Design,
    roots: &[ShapeId],
) -> Vec<(Option<ShapeId>, crate::assembly::AssemblyGraph)> {
    let mut seen = std::collections::BTreeSet::new();
    let mut ordered: Vec<ShapeId> = roots.iter().copied().filter(|r| seen.insert(*r)).collect();
    if let Some(root) = crate::history::assembly_root(design) {
        if let Some(i) = ordered.iter().position(|&r| r == root) {
            let r = ordered.remove(i);
            ordered.insert(0, r);
        }
    }
    if ordered.is_empty() {
        return vec![(None, crate::assembly::build_graph(design))];
    }
    ordered
        .into_iter()
        .map(|r| (Some(r), crate::assembly::build_graph_for(design, r)))
        .collect()
}

/// Each joint in the first graph that joins two of its members; one that no graph joins has no members.
pub fn joint_sites_over(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<JointSite> {
    let resolver = design.manufacturing_resolver();
    let names: Vec<Vec<String>> = graphs
        .iter()
        .map(|g| crate::assembly::member_display_names(design, g))
        .collect();
    let mut out = Vec::new();
    for (ci, conn) in design.connectors.iter().enumerate() {
        let Some(k) = conn.kind.joint() else { continue };
        let found = graphs
            .iter()
            .enumerate()
            .find_map(|(gi, g)| g.edges.iter().find(|e| e.connector == ci).map(|e| (gi, e)));
        let scope = found.map(|(gi, _)| gi).unwrap_or(0);
        let empty = crate::assembly::AssemblyGraph::default();
        let graph = graphs.get(scope).unwrap_or(&empty);
        let no_names = Vec::new();
        let names = names.get(scope).unwrap_or(&no_names);
        let (recv, mov) = match found {
            Some((_, e)) => (Some(e.a), Some(e.b)),
            None => (None, None),
        };
        let shape_of = |m: Option<usize>, iface: usize| -> ShapeId {
            m.and_then(|m| graph.parts.get(m).map(|p| p.shape))
                .or_else(|| design.interfaces.get(iface).map(|i| i.face.shape))
                .unwrap_or(ShapeId(0))
        };
        let rs = shape_of(recv, conn.a);
        let ms = shape_of(mov, conn.b);
        let name = |m: Option<usize>, fallback: &str| -> String {
            m.and_then(|m| names.get(m).cloned())
                .unwrap_or_else(|| fallback.to_string())
        };
        let receiver_axis = crate::assembly::interface_member_frame(design, conn.a, rs)
            .ok()
            .flatten()
            .map(|t| t.z_axis());
        let mover_x = crate::assembly::interface_member_frame(design, conn.b, ms)
            .ok()
            .flatten()
            .map(|t| t.apply_dir([1.0, 0.0, 0.0]));
        let lock = design
            .connectors
            .iter()
            .enumerate()
            .find(|(_, c)| c.kind.lock() == Some(k) && c.a == conn.a)
            .map(|(li, lc)| {
                let edge = graph.edges.iter().find(|e| e.connector == li);
                let member = edge.map(|e| e.b);
                let ls = shape_of(member, lc.b);
                LockSite {
                    connector: li,
                    member,
                    name: name(member, "the lock collar"),
                    mfg: resolver.part(ls),
                    axis: crate::assembly::interface_member_frame(design, lc.b, ls)
                        .ok()
                        .flatten()
                        .map(|t| t.z_axis()),
                }
            });
        out.push(JointSite {
            connector: ci,
            joint: k,
            scope,
            receiver: recv,
            mover: mov,
            names: (
                name(recv, "the receiving part"),
                name(mov, "the moving part"),
            ),
            receiver_mfg: resolver.part(rs),
            mover_mfg: resolver.part(ms),
            receiver_axis,
            mover_x,
            lock,
            span: conn.span,
        });
    }
    out
}

#[derive(Clone, Debug, PartialEq)]
pub struct ProofLine {
    pub status: Status,
    /// In mm where `detail` says nothing else.
    pub margin: Option<f64>,
    pub detail: String,
    /// Empty unless it failed.
    pub code: &'static str,
    pub fix: String,
}

impl ProofLine {
    pub(crate) fn pass(margin: Option<f64>, detail: String) -> ProofLine {
        ProofLine {
            status: Status::Pass,
            margin,
            detail,
            code: "",
            fix: String::new(),
        }
    }
    pub(crate) fn fail(
        code: &'static str,
        margin: Option<f64>,
        detail: String,
        fix: String,
    ) -> ProofLine {
        ProofLine {
            status: Status::Fail,
            margin,
            detail,
            code,
            fix,
        }
    }
    pub(crate) fn indeterminate(detail: String, fix: String) -> ProofLine {
        ProofLine {
            status: Status::Indeterminate,
            margin: None,
            detail,
            code: "W0721",
            fix,
        }
    }
    pub(crate) fn not_run(why: &str) -> ProofLine {
        ProofLine::indeterminate(format!("not run: {why}"), String::new())
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Escape {
    /// `twisted 90° about the neck`
    pub pose: String,
    /// `beyond ±58.9° twist`
    pub lost: String,
    /// From the operating range.
    pub distance: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticProof {
    /// Why the proofs did not run.
    pub setup: Option<ProofLine>,
    pub assembleable: ProofLine,
    pub retained: ProofLine,
    pub free: ProofLine,
    /// Keyed only.
    pub escape: Option<Escape>,
    /// Snap only.
    pub snap: Option<SnapNumbers>,
    /// Ball only.
    pub reach: Option<Reach>,
    /// Only with the collar joined.
    pub lock: Option<ProofLine>,
    /// Locked joints only.
    pub locked: Option<crate::joint_lock::LockProofNumbers>,
    /// Tongues only.
    pub tongue: Option<crate::joint_tongue::TongueNumbers>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Reach {
    /// The largest tilt before the neck touches the rim, worst case.
    pub stop: f64,
    /// What the joint does up to that tilt (`comes apart when …`, `may come apart …`); `None`: it holds.
    pub escape: Option<String>,
}

impl AnalyticProof {
    pub fn status(&self) -> Status {
        let mut s = Status::Pass;
        if let Some(l) = &self.setup {
            s = worst(s, l.status);
        }
        for l in [&self.assembleable, &self.retained, &self.free] {
            s = worst(s, l.status);
        }
        if let Some(l) = &self.lock {
            s = worst(s, l.status);
        }
        s
    }

    pub fn voided(mut self, by: &ProofLine) -> Self {
        let detail = format!(
            "NOT CERTIFIED — the joint's features are not the builder's in these parts \
             ({}: see `intact`); the analytic model describes the builder's features only",
            by.code
        );
        for l in [&mut self.assembleable, &mut self.retained, &mut self.free]
            .into_iter()
            .chain(self.lock.as_mut())
        {
            if l.status == Status::Pass {
                *l = ProofLine::fail(by.code, None, detail.clone(), by.fix.clone());
            }
        }
        self
    }
}

struct Tol {
    /// Of the mover, ± on a size.
    tm: f64,
    /// Of the receiver.
    tr: f64,
    /// The retention margin on the width.
    m: f64,
}

pub fn prove_analytic(spec: &JointSpec, site: &JointSite) -> AnalyticProof {
    let (rname, mname) = (&site.names.0, &site.names.1);
    let blank = |why: &str| AnalyticProof {
        setup: None,
        assembleable: ProofLine::not_run(why),
        retained: ProofLine::not_run(why),
        free: ProofLine::not_run(why),
        escape: None,
        snap: None,
        reach: None,
        lock: None,
        locked: None,
        tongue: None,
    };
    let (Some(rs), Some(ms)) = (site.receiver_mfg.fdm, site.mover_mfg.fdm) else {
        let who = if site.receiver_mfg.fdm.is_none() {
            rname
        } else {
            mname
        };
        let mut p = blank("no FDM settings");
        p.setup = Some(ProofLine::fail(
            "E0725",
            None,
            format!(
                "the {} joint's part `{who}` has no FDM process, so its fits cannot be \
                 checked (joints are sized from the FDM settings)",
                spec.kind.name()
            ),
            "declare `process fdm;` (optionally with settings) as the first statement of `fn \
             main`, or give the part `part.process = fdm;`"
                .to_string(),
        ));
        return p;
    };
    let tol = Tol {
        tm: size_tolerance(&ms),
        tr: size_tolerance(&rs),
        m: retention_margin(&rs),
    };
    let mut escape = None;
    let mut snap = None;
    let free = prove_free(spec, &tol);
    let reach = reach_of(spec, &tol);
    let (assembleable, retained, setup) = match spec.style {
        JointStyle::Keyed => {
            let (a, r, e) = prove_keyed(spec, &tol, rname, mname);
            escape = e;
            (a, r, None)
        }
        JointStyle::Snap { repeated } => {
            let Some(mat) = site.receiver_mfg.material else {
                let mut p = blank("no material");
                p.setup = Some(ProofLine::fail(
                    "E0726",
                    None,
                    format!(
                        "the snap {} joint's fingers are on `{rname}`, which has no material: \
                         the recoverable snap strain and the forces depend on it",
                        spec.kind.name()
                    ),
                    format!("give it a material: `{rname}.material = petg;` (or pla / abs)"),
                ));
                return p;
            };
            let up = site.receiver_mfg.print_up;
            let across = site
                .receiver_axis
                .map(|z| (z[0] * up[0] + z[1] * up[1] + z[2] * up[2]).abs() > 1e-6)
                .unwrap_or(true);
            if let Some(lk) = spec.lock() {
                return prove_locked_analytic(spec, site, &tol, mat, across, lk, free, reach);
            }
            if let Some(ts) = spec.tongue() {
                let up = site.receiver_mfg.print_up;
                let seat_upright = site
                    .receiver_axis
                    .map(|z| z[0] * up[0] + z[1] * up[1] + z[2] * up[2] <= -1.0 + 1e-6)
                    .unwrap_or(false);
                let mup = site.mover_mfg.print_up;
                let tongue_flat = site
                    .mover_x
                    .map(|x| (x[0] * mup[0] + x[1] * mup[1] + x[2] * mup[2]).abs() >= 1.0 - 1e-6)
                    .unwrap_or(false);
                return crate::joint_tongue::prove_tongue(
                    spec,
                    ts,
                    tol.tm,
                    tol.tr,
                    mat,
                    site.mover_mfg.material,
                    across,
                    seat_upright,
                    tongue_flat,
                    rname,
                );
            }
            snap = snap_numbers(spec, tol.tm, tol.tr, mat, repeated, across);
            prove_snap(spec, &tol, mat, repeated, across, rname)
        }
    };
    AnalyticProof {
        setup,
        assembleable,
        retained,
        free,
        escape,
        snap,
        reach,
        lock: None,
        locked: None,
        tongue: None,
    }
}

#[allow(clippy::too_many_arguments)]
fn prove_locked_analytic(
    spec: &JointSpec,
    site: &JointSite,
    tol: &Tol,
    mat: &'static Material,
    across: bool,
    lk: &crate::joint_lock::LockSpec,
    free: ProofLine,
    reach: Option<Reach>,
) -> AnalyticProof {
    use crate::joint_lock as jl;
    let rname = &site.names.0;
    let ld = &lk.dims;
    let reach = if spec.ext.peg { None } else { reach };
    let share = ld.hook_fingers as f64 / spec.dims.fingers.max(1) as f64;
    let snap = snap_numbers(spec, tol.tm, tol.tr, mat, false, across).map(|mut sn| {
        sn.insertion_force *= share;
        sn.pullout_force *= share;
        sn
    });
    let free0 = free.clone();
    let base = |setup: Option<ProofLine>| AnalyticProof {
        setup: setup.clone(),
        assembleable: setup.clone().unwrap_or_else(|| ProofLine::not_run("setup")),
        retained: setup.clone().unwrap_or_else(|| ProofLine::not_run("setup")),
        free: free0.clone(),
        escape: None,
        snap,
        reach: reach.clone(),
        lock: None,
        locked: None,
        tongue: None,
    };
    let Some(sn) = snap else {
        let line = ProofLine::indeterminate(
            format!(
                "`{}` tabulates no permissible snap strain, so the finger sizing cannot be proven                  analytically",
                mat.ident
            ),
            "print the socket in pla / petg / abs".to_string(),
        );
        return base(Some(line));
    };
    let (assembleable, elastic_retained, _) =
        prove_snap_with(spec, tol, mat, false, across, rname, sn);
    let free = if spec.ext.peg {
        let keys = jl::prove_peg_keys(
            &spec.dims,
            ld,
            jl::LockTol {
                tm: tol.tm,
                tr: tol.tr,
                tl: tol.tr,
            },
        );
        if keys.status == Status::Pass && free.status == Status::Pass {
            let margin = match (free.margin, keys.margin) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            ProofLine::pass(margin, format!("{}; {}", free.detail, keys.detail))
        } else if keys.status != Status::Pass {
            keys
        } else {
            free
        }
    } else {
        free
    };
    let Some(ls) = &site.lock else {
        return AnalyticProof {
            assembleable,
            retained: elastic_retained,
            free,
            ..base(None)
        };
    };
    let (Some(lfdm), Some(lmat)) = (ls.mfg.fdm, ls.mfg.material) else {
        let (code, what) = if ls.mfg.fdm.is_none() {
            ("E0725", "no FDM process")
        } else {
            ("E0726", "no material")
        };
        let line = ProofLine::fail(
            code,
            None,
            format!(
                "the lock collar `{}` of this {} has {what}: its fits and hoop strength depend on                  it",
                ls.name,
                spec.label()
            ),
            format!(
                "give it `process fdm;` (the design default) and a material: `{}.material = pla;`",
                ls.name
            ),
        );
        let mut p = base(Some(line));
        p.free = free;
        return p;
    };
    let tl = size_tolerance(&lfdm);
    let lup = ls.mfg.print_up;
    let lock_across = ls
        .axis
        .map(|z| (z[0] * lup[0] + z[1] * lup[1] + z[2] * lup[2]).abs() < 1.0 - 1e-6)
        .unwrap_or(true);
    let mats = jl::LockMats {
        recv: jl::StrengthProps::of(mat),
        lock: jl::StrengthProps::of(lmat),
        mover: site
            .mover_mfg
            .material
            .map(jl::StrengthProps::of)
            .unwrap_or_else(jl::StrengthProps::weakest_filament),
        across,
        lock_across,
    };
    let (lock_line, locked_retained, numbers) = jl::prove_lock(
        spec,
        ld,
        jl::LockTol {
            tm: tol.tm,
            tr: tol.tr,
            tl,
        },
        &mats,
        mat,
        tol.m,
        reach.as_ref().map(|r| r.stop),
        {
            let up = site.receiver_mfg.print_up;
            site.receiver_axis
                .map(|z| (z[0] * up[0] + z[1] * up[1] + z[2] * up[2]).abs() >= 1.0 - 1e-6)
                .unwrap_or(false)
        },
        rname,
    );
    AnalyticProof {
        setup: None,
        assembleable,
        retained: locked_retained,
        free,
        escape: None,
        snap,
        reach,
        lock: Some(lock_line),
        locked: Some(numbers),
        tongue: None,
    }
}

/// The width of a pose that cannot be reached: beyond any real one.
const UNREACHABLE: f64 = 1.0e9;

/// `None`: a hinge.
fn reach_of(spec: &JointSpec, t: &Tol) -> Option<Reach> {
    let JointRange::Ball { tilt, twist } = spec.range else {
        return None;
    };
    let dm = &spec.dims;
    let z = (dm.lip_top - t.tr / 2.0).max(0.0);
    let n = (dm.neck_d - t.tm).max(0.0) / 2.0;
    let (hx, hy) = match spec.style {
        JointStyle::Keyed => ((dm.opening + t.tr) / 2.0, (dm.length + t.tr) / 2.0),
        JointStyle::Snap { .. } => ((dm.opening + t.tr) / 2.0, (dm.opening + t.tr) / 2.0),
    };
    let clears = |phi: f64, psi: f64| -> bool {
        let a = [phi.sin() * psi.cos(), phi.sin() * psi.sin(), phi.cos()];
        if a[2] <= 1e-9 {
            return false;
        }
        let ext = |ai: f64, half: f64| {
            z * ai.abs() / a[2] + n * (ai * ai + a[2] * a[2]).sqrt() / a[2] <= half
        };
        match spec.style {
            JointStyle::Keyed => ext(a[0], hx) && ext(a[1], hy),
            JointStyle::Snap { .. } => z * phi.tan() + n / phi.cos() <= hx,
        }
    };
    let stop_toward = |psi: f64| -> f64 {
        let (mut lo, mut hi) = (tilt.min(1.5), 1.55_f64);
        if !clears(lo, psi) {
            return lo;
        }
        if clears(hi, psi) {
            return hi;
        }
        for _ in 0..50 {
            let mid = (lo + hi) / 2.0;
            if clears(mid, psi) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    let [x, y] = [0.0, std::f64::consts::FRAC_PI_2].map(stop_toward);
    let stop = match spec.style {
        JointStyle::Keyed => x.tan().hypot(y.tan()).atan(),
        JointStyle::Snap { .. } => x,
    };
    let mut escape = None;
    if spec.style == JointStyle::Keyed && stop > tilt {
        let tw = twist.min(std::f64::consts::FRAC_PI_2 - 1e-6);
        let d_min = dm.d - t.tm;
        let w_min = dm.flats - t.tm;
        let threshold = dm.opening + t.tr + t.m;
        let cert = certify_min_focused(
            [0.0, 0.0, -tw],
            [stop, std::f64::consts::TAU, tw],
            threshold,
            |c: &[f64; 3], rho: f64, _v: f64| {
                let r = ball_pose(c[0], c[1], c[2]);
                let past = |i: usize, most: f64| {
                    r[i][2].abs() * most.cos() - r[2][2] * most.sin()
                        > rho.min(std::f64::consts::FRAC_PI_2).sin()
                };
                if past(0, x) || past(1, y) {
                    return UNREACHABLE;
                }
                let nearest = (r[0][1].abs().min(1.0).acos() - rho).max(0.0);
                flatted_width_at(d_min, w_min, nearest.cos())
            },
            ball_pose_radius,
            |p: &[f64; 3]| {
                if !clears(p[0], p[1]) {
                    return UNREACHABLE;
                }
                let r = ball_pose(p[0], p[1], p[2]);
                flatted_width(d_min, w_min, [r[0][1], r[1][1], r[2][1]], [1.0, 0.0, 0.0])
            },
            CERTIFY_BUDGET,
        );
        escape = match cert {
            Certified::Fail { at, .. } => Some(format!(
                "comes apart when tilted {}° toward {}° with {}° of twist (reachable: the neck only meets the \
                 rim at {}°)",
                deg(at[0]),
                deg(at[1]),
                deg(at[2]),
                deg(stop)
            )),
            Certified::Indeterminate { .. } => Some(format!(
                "may come apart beyond the {}° operating tilt (retention up to the {}° stop could \
                 not be decided)",
                deg(tilt),
                deg(stop)
            )),
            Certified::Pass { .. } => None,
        };
    }
    Some(Reach { stop, escape })
}

fn prove_free(spec: &JointSpec, t: &Tol) -> ProofLine {
    let dm = &spec.dims;
    let bind = ((dm.cavity_d - t.tr) - (dm.d + t.tm)) / 2.0;
    let mut parts = vec![(bind, "radial clearance in the cavity".to_string())];
    match spec.range {
        JointRange::Ball { tilt, .. } => {
            let half = match spec.style {
                JointStyle::Keyed => (dm.opening - t.tr) / 2.0,
                JointStyle::Snap { .. } => (dm.opening - t.tr) / 2.0,
            };
            let z = dm.lip_top + t.tr / 2.0;
            let reach = z * tilt.tan() + (dm.neck_d + t.tm) / (2.0 * tilt.cos());
            parts.push((
                half - reach,
                format!("neck clearance in the opening at {}° tilt", deg(tilt)),
            ));
        }
        JointRange::Hinge { .. } => {
            let axial = ((dm.cheek_gap - t.tm) - (dm.length + t.tr)) / 2.0;
            parts.push((axial, "axial clearance between the cheeks".to_string()));
        }
    }
    if spec.style.is_snap() {
        let edge = ((dm.opening - t.tr) / 2.0).hypot(dm.hook_z);
        parts.push((
            edge - (dm.d + t.tm) / 2.0,
            "clearance under the hooks when seated".to_string(),
        ));
    }
    let (m, what) = parts
        .iter()
        .cloned()
        .fold((f64::INFINITY, String::new()), |acc, p| {
            if p.0 < acc.0 {
                p
            } else {
                acc
            }
        });
    let detail = format!(
        "{} {}mm (worst case: feature +{}mm, receiver −{}mm)",
        what,
        num(m),
        num(t.tm),
        num(t.tr)
    );
    if m >= -EXACT_EPS {
        ProofLine::pass(Some(m), detail)
    } else {
        let fix = if what.starts_with("neck") {
            "reduce the tilt (the builder sized the neck for the design-level tolerance), or \
             print this part with a smaller `xy_tolerance`"
                .to_string()
        } else {
            "the parts are printed less accurately than the joint was sized for: raise \
             `running_clearance` in `process fdm { … }` or lower the parts' `xy_tolerance` / \
             `z_tolerance`"
                .to_string()
        };
        ProofLine::fail("E0733", Some(m), format!("NOT FREE: {detail}"), fix)
    }
}

fn prove_keyed(
    spec: &JointSpec,
    t: &Tol,
    rname: &str,
    mname: &str,
) -> (ProofLine, ProofLine, Option<Escape>) {
    let dm = &spec.dims;
    let d_min = dm.d - t.tm;
    let w_min = dm.flats - t.tm;
    let need = (dm.opening + t.tr) + t.m;
    let mut asm = vec![(
        (dm.opening - t.tr) - (dm.flats + t.tm),
        "flats through the slot",
    )];
    if spec.kind == JointKind::Ball {
        asm.push(((dm.length - t.tr) - (dm.d + t.tm), "ball along the slot"));
        asm.push((
            (dm.opening - t.tr) - (dm.neck_d + t.tm),
            "neck through the slot",
        ));
    }
    let (am, awhat) =
        asm.iter().cloned().fold(
            (f64::INFINITY, ""),
            |acc, p| if p.0 < acc.0 { p } else { acc },
        );
    let (pose_words, range_has_escape) = match spec.range {
        JointRange::Ball { twist, .. } => (
            "twisted 90° about the neck".to_string(),
            twist >= std::f64::consts::FRAC_PI_2,
        ),
        JointRange::Hinge { lo, hi } => (
            format!("turned to {}°", deg(keyed_hinge_assembly_angle(spec))),
            hi - lo >= std::f64::consts::PI,
        ),
    };
    let assembleable = if am >= -EXACT_EPS {
        ProofLine::pass(
            Some(am),
            format!(
                "at the assembly pose ({pose_words}) the {awhat} clears by {}mm (worst case)",
                num(am)
            ),
        )
    } else {
        ProofLine::fail(
            "E0727",
            Some(am),
            format!(
                "NOT ASSEMBLEABLE: at the assembly pose ({pose_words}) the {awhat} interferes by \
                 {}mm at worst-case tolerances",
                num(-am)
            ),
            "the parts are printed less accurately than the joint was sized for: lower the \
             parts' `xy_tolerance` / `z_tolerance`, or size the joint with the same settings \
             (`process fdm { … }`)"
                .to_string(),
        )
    };
    let threshold = need;
    let (cert, lost_at) = match spec.range {
        JointRange::Ball { tilt, twist } => {
            let tw = twist.min(std::f64::consts::PI);
            let f = |p: &[f64; 3]| -> f64 {
                let r = ball_pose(p[0], p[1], p[2]);
                let n = [r[0][1], r[1][1], r[2][1]];
                flatted_width(d_min, w_min, n, [1.0, 0.0, 0.0])
            };
            let lower = |c: &[f64; 3], rho: f64, _v: f64| -> f64 {
                let r = ball_pose(c[0], c[1], c[2]);
                let g = (r[0][1].abs() + rho).min(1.0);
                flatted_width_at(d_min, w_min, g)
            };
            let cert = certify_min(
                [0.0, 0.0, -tw],
                [tilt, std::f64::consts::TAU, tw],
                threshold,
                lower,
                ball_pose_radius,
                f,
                CERTIFY_BUDGET,
            );
            let lost = bisect_loss(
                |tau| flatted_width(d_min, w_min, [-tau.sin(), tau.cos(), 0.0], [1.0, 0.0, 0.0]),
                threshold,
            );
            (cert, lost)
        }
        JointRange::Hinge { lo, hi } => {
            let c = dm.flat_angle;
            let f = |p: &[f64; 3]| -> f64 {
                let a = p[0] - c;
                flatted_width(d_min, w_min, [0.0, -a.sin(), a.cos()], [0.0, 1.0, 0.0])
            };
            let lower = |p: &[f64; 3], rho: f64, _v: f64| -> f64 {
                let g = ((p[0] - c).sin().abs() + rho).min(1.0);
                flatted_width_at(d_min, w_min, g)
            };
            let cert = certify_min(
                [lo, 0.0, 0.0],
                [hi, 0.0, 0.0],
                threshold,
                lower,
                |h, _| h[0],
                f,
                CERTIFY_BUDGET,
            );
            let lost = bisect_loss(
                |a| flatted_width(d_min, w_min, [0.0, -a.sin(), a.cos()], [0.0, 1.0, 0.0]),
                threshold,
            );
            (cert, lost)
        }
    };
    let pose_text = |p: &[f64; 3]| -> String {
        match spec.kind {
            JointKind::Ball | JointKind::Tongue => format!(
                "tilt {}° toward {}°, twist {}°",
                deg(p[0]),
                deg(p[1]),
                deg(p[2])
            ),
            JointKind::Hinge => format!("angle {}°", deg(p[0])),
        }
    };
    let escape_fix = match spec.kind {
        JointKind::Ball | JointKind::Tongue => format!(
            "limit the twist to less than {}° (retention is lost there), or use `snap` (or a \
             retaining part) if the joint must turn further",
            deg(lost_at)
        ),
        JointKind::Hinge => format!(
            "keep the range within ±{}° of its middle ({}°), or use `snap` (or a retaining \
             part) for a wider range",
            deg(lost_at),
            deg(dm.flat_angle)
        ),
    };
    let retained =
        if range_has_escape {
            ProofLine::fail(
                "E0731",
                None,
                format!(
                    "NOT RETAINED: the keyed {} joint between `{rname}` and `{mname}` comes apart \
                 {pose_words} — and that escape pose lies INSIDE its operating range ({}), so \
                 it falls apart in normal use",
                    spec.kind.name(),
                    spec.range.describe()
                ),
                escape_fix.clone(),
            )
        } else {
            match cert {
                Certified::Pass {
                    lower_bound,
                    worst,
                    at,
                } => ProofLine::pass(
                    Some(lower_bound - (threshold - t.m)),
                    format!(
                        "over the whole operating set ({}) the width across the slot stays ≥ {}mm \
                     (proven, Lipschitz-bounded; tightest sampled {}mm at {}) against the {}mm \
                     opening — margin {}mm ≥ {}mm needed",
                        spec.range.describe(),
                        num(lower_bound),
                        num(worst),
                        pose_text(&at),
                        num(dm.opening + t.tr),
                        num(lower_bound - (dm.opening + t.tr)),
                        num(t.m)
                    ),
                ),
                Certified::Fail { value, at } => ProofLine::fail(
                    "E0730",
                    Some(value - (dm.opening + t.tr)),
                    format!(
                    "NOT RETAINED: at {} the {}'s width across the slot is {}mm, only {}mm over \
                     the {}mm opening (worst case) — needs ≥ {}mm",
                    pose_text(&at),
                    if spec.kind == JointKind::Ball { "ball" } else { "pin" },
                    num(value),
                    num(value - (dm.opening + t.tr)),
                    num(dm.opening + t.tr),
                    num(t.m)
                ),
                    escape_fix.clone(),
                ),
                Certified::Indeterminate { worst, evaluated } => ProofLine::indeterminate(
                    format!(
                    "retention could not be decided within {evaluated} sampled poses (tightest \
                     width {}mm)",
                    num(worst)
                ),
                    "narrow the operating range slightly".to_string(),
                ),
            }
        };
    let escape = match spec.range {
        JointRange::Ball { twist, .. } => Some(Escape {
            pose: pose_words.clone(),
            lost: format!("beyond ±{}° twist", deg(lost_at)),
            distance: lost_at - twist.min(std::f64::consts::PI),
        }),
        JointRange::Hinge { lo, hi } => {
            let c = dm.flat_angle;
            Some(Escape {
                pose: pose_words.clone(),
                lost: format!("outside {}°..{}°", deg(c - lost_at), deg(c + lost_at)),
                distance: ((c + lost_at) - hi).min(lo - (c - lost_at)),
            })
        }
    };
    (assembleable, retained, escape)
}

/// `width` must fall with the angle; `π/2` when it stays above `threshold`.
fn bisect_loss(width: impl Fn(f64) -> f64, threshold: f64) -> f64 {
    if width(std::f64::consts::FRAC_PI_2) >= threshold {
        return std::f64::consts::FRAC_PI_2;
    }
    if width(0.0) < threshold {
        return 0.0;
    }
    let (mut lo, mut hi) = (0.0_f64, std::f64::consts::FRAC_PI_2);
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if width(mid) >= threshold {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapNumbers {
    /// Radial.
    pub deflection: f64,
    pub strain: f64,
    pub permissible: f64,
    /// Upper bound.
    pub insertion_force: f64,
    /// Lower bound.
    pub pullout_force: f64,
}

/// `tm`, `tr`: ± on the sizes of the feature and the receiver. `None`: the material has no permissible snap strain.
pub fn snap_numbers(
    spec: &JointSpec,
    tm: f64,
    tr: f64,
    mat: &Material,
    repeated: bool,
    across: bool,
) -> Option<SnapNumbers> {
    let permissible = mat.snap_strain(repeated, across)?.value;
    let e = mat.mechanical.youngs_modulus.value;
    let f = snap_numbers_with(&spec.dims, spec.kind, tm, tr, e);
    Some(SnapNumbers {
        deflection: f.deflection,
        strain: f.strain,
        permissible,
        insertion_force: f.insertion,
        pullout_force: f.pullout,
    })
}

/// `(I, c, area)` of a finger at its thickest and widest (`upper`), or at its thinnest and narrowest.
pub(crate) fn section_worst(
    dm: &JointDims,
    kind: JointKind,
    tr: f64,
    upper: bool,
) -> (f64, f64, f64) {
    let sign = if upper { 1.0 } else { -1.0 };
    let t = (dm.finger_t + sign * tr).max(1e-6);
    match kind {
        JointKind::Ball => {
            let n_f = dm.fingers.max(1) as f64;
            let ro = dm.finger_ri + t;
            let r_slit = if upper { ro } else { dm.finger_ri };
            let half = (std::f64::consts::PI / n_f - (dm.slit / 2.0) / r_slit).max(1e-6);
            let (i, c) = ring_segment(dm.finger_ri, ro, half);
            (i, c, half * (ro * ro - dm.finger_ri * dm.finger_ri))
        }
        JointKind::Hinge | JointKind::Tongue => {
            let b = (dm.finger_b + sign * tr).max(1e-6);
            (b * t.powi(3) / 12.0, t / 2.0, b * t)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FingerNumbers {
    /// Radial.
    pub deflection: f64,
    pub strain: f64,
    /// Upper bound.
    pub insertion: f64,
    /// Lower bound.
    pub pullout: f64,
}

/// Worst case for `tm` (feature) and `tr` (receiver); `e` in MPa. The model: a cantilever of constant section with a
/// radial force `P` and an axial force `k·P` at the hook's edge, `ecc` off its centreline. The strain is NaN
/// where the model does not hold.
pub fn snap_numbers_with(
    dm: &JointDims,
    kind: JointKind,
    tm: f64,
    tr: f64,
    e: f64,
) -> FingerNumbers {
    let n = dm.fingers as f64;
    let delta = ((dm.d + tm) - (dm.opening - tr)) / 2.0;
    let (i_max, c_max, a_max) = section_worst(dm, kind, tr, true);
    let (i_min, _, _) = section_worst(dm, kind, tr, false);
    let l_min = (dm.finger_len - tr).max(1e-6);
    let l_max = dm.finger_len + tr;
    let ecc = ((dm.finger_ri + (dm.finger_t + tr) / 2.0) - (dm.opening - tr) / 2.0).max(0.0);
    let (rmax, romin) = ((dm.d + tm) / 2.0, ((dm.opening - tr) / 2.0).max(1e-6));
    let tan_first = if romin > rmax / std::f64::consts::SQRT_2 {
        (rmax * rmax - romin * romin).max(0.0).sqrt() / romin
    } else {
        LEAD_ANGLE_DEG
            .to_radians()
            .tan()
            .max((rmax * rmax - romin * romin).max(0.0).sqrt() / romin)
    };
    if MU_MAX * tan_first >= 1.0 {
        return FingerNumbers {
            deflection: delta,
            strain: f64::NAN,
            insertion: f64::NAN,
            pullout: 0.0,
        };
    }
    let k_ins = (MU_MAX + tan_first) / (1.0 - MU_MAX * tan_first);
    let closing = 1.5 * k_ins * ecc / l_min;
    let (strain, insertion) = if closing >= 0.9 {
        (f64::NAN, f64::NAN)
    } else {
        let p = 3.0 * e * i_max * delta / (l_min.powi(3) * (1.0 - closing));
        let bend =
            3.0 * delta * c_max / (l_min * l_min) * (1.0 - k_ins * ecc / l_min) / (1.0 - closing);
        let axial = k_ins * p / (e * a_max);
        (bend + axial, n * k_ins * p)
    };
    let r = (dm.d - tm) / 2.0;
    let ro = (dm.opening + tr) / 2.0;
    let k_min = 3.0 * e * SECANT_FACTOR * i_min / l_max.powi(3);
    let mut pullout: f64 = 0.0;
    if r > ro {
        let z0 = (r * r - ro * ro).sqrt();
        for i in 1..200 {
            let z = z0 * i as f64 / 200.0;
            let rc = (r * r - z * z).sqrt();
            let def = rc - ro;
            if def <= 0.0 {
                continue;
            }
            let tan_a = z / rc;
            let opening = 1.0 + 1.5 * tan_a * ecc / l_max;
            pullout = pullout.max(n * k_min * def * tan_a / opening);
        }
    }
    FingerNumbers {
        deflection: delta,
        strain,
        insertion,
        pullout,
    }
}

pub fn hold_note(spec: &JointSpec) -> &'static str {
    if spec.hold_set {
        ""
    } else {
        " (default, not derived from loads)"
    }
}

/// (assembleable, retained, setup)
fn prove_snap(
    spec: &JointSpec,
    t: &Tol,
    mat: &'static Material,
    repeated: bool,
    across: bool,
    rname: &str,
) -> (ProofLine, ProofLine, Option<ProofLine>) {
    let Some(sn) = snap_numbers(spec, t.tm, t.tr, mat, repeated, across) else {
        let why = format!(
            "`{}` tabulates no permissible snap strain, so the finger sizing cannot be proven \
             analytically",
            mat.ident
        );
        let line = ProofLine::indeterminate(
            why.clone(),
            "print the fingers' part in pla / petg / abs, or check the fingers with FEM \
             (`datum simulate`)"
                .to_string(),
        );
        return (line.clone(), line.clone(), Some(line));
    };
    prove_snap_with(spec, t, mat, repeated, across, rname, sn)
}

fn prove_snap_with(
    spec: &JointSpec,
    t: &Tol,
    mat: &'static Material,
    repeated: bool,
    across: bool,
    rname: &str,
    sn: SnapNumbers,
) -> (ProofLine, ProofLine, Option<ProofLine>) {
    let dm = &spec.dims;
    let bearing = spec.lock().map_or(dm.fingers, |l| l.dims.hook_fingers);
    let layer = if across {
        "across layers"
    } else {
        "in the layer plane"
    };
    let count = if repeated {
        "repeated assembly"
    } else {
        "assembled once"
    };
    let geometry = match spec.kind {
        JointKind::Ball => "ring-segment fingers",
        JointKind::Hinge => "rectangular jaws",
        JointKind::Tongue => "rectangular arms",
    };
    let assembleable = if !(sn.strain.is_finite() && sn.insertion_force.is_finite()) {
        ProofLine::indeterminate(
            "the hook edge sits too far inside the fingers for the validated cantilever model \
             (the axial load's moment dominates)"
                .to_string(),
            "use a larger joint (longer fingers)".to_string(),
        )
    } else if sn.strain > sn.permissible * (1.0 + 1e-9) {
        let fix = if across {
            format!(
                "print `{rname}` with the joint axis in the layer plane (the fingers then bend \
                 along the layers), size the joint for `{}` (`… snap, {} )`), use a larger \
                 joint (longer fingers), or `keyed`",
                mat.ident, mat.ident
            )
        } else {
            "use a larger joint (longer fingers), a material with a higher permissible snap \
             strain, `snap` (assembled once) instead of `snap_repeated`, or `keyed`"
                .to_string()
        };
        ProofLine::fail(
            "E0728",
            Some(sn.permissible - sn.strain),
            format!(
                "NOT ASSEMBLEABLE: the {} {geometry} of `{rname}` bend {} while the {} passes \
                 ({}mm deflection, worst case) — more than the {} permissible recoverable \
                 strain of {} ({layer}, {count})",
                bearing,
                pct(sn.strain),
                if spec.kind == JointKind::Ball {
                    "ball"
                } else {
                    "pin"
                },
                num(sn.deflection),
                pct(sn.permissible),
                mat.ident
            ),
            fix,
        )
    } else if sn.insertion_force > spec.max_insert {
        ProofLine::fail(
            "E0729",
            Some(spec.max_insert - sn.insertion_force),
            format!(
                "NOT ASSEMBLEABLE by hand: pressing the joint together needs up to {}N (worst \
                 case), more than {}N",
                num(sn.insertion_force),
                num(spec.max_insert)
            ),
            "use a softer material, a larger joint (longer, more flexible fingers), or `keyed`"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(sn.permissible - sn.strain),
            format!(
                "{} {geometry}: strain {} ≤ {} permissible ({}, {layer}, {count}); insertion \
                 ≤ {}N ≤ {}N",
                bearing,
                pct(sn.strain),
                pct(sn.permissible),
                mat.ident,
                num(sn.insertion_force),
                num(spec.max_insert)
            ),
        )
    };
    let overlap = (dm.d - t.tm) - (dm.opening + t.tr);
    let retained =
        if overlap < t.m - EXACT_EPS {
            ProofLine::fail(
                "E0730",
                Some(overlap - t.m),
                format!(
                "NOT RETAINED: the {} (Ø{}mm worst case) overhangs the {}mm opening by only {}mm \
                 — needs ≥ {}mm",
                if spec.kind == JointKind::Ball { "ball" } else { "pin" },
                num(dm.d - t.tm),
                num(dm.opening + t.tr),
                num(overlap),
                num(t.m)
            ),
                "the parts are printed less accurately than the joint was sized for: lower the \
             parts' `xy_tolerance` / `z_tolerance`, or size the joint with the same settings"
                    .to_string(),
            )
        } else if sn.pullout_force < spec.hold * (1.0 - 1e-9) {
            ProofLine::fail(
                "E0732",
                Some(sn.pullout_force - spec.hold),
                format!(
                    "NOT RETAINED firmly enough: pulling the joint apart needs only ≥ {}N (proven \
                 lower bound), less than the required {}N{}",
                    num(sn.pullout_force),
                    num(spec.hold),
                    hold_note(spec)
                ),
                "use a larger joint, a stiffer material, or a lower required hold force (the \
             builder's `hold` argument)"
                    .to_string(),
            )
        } else {
            ProofLine::pass(
                Some(overlap - t.m),
                format!(
                "overhang {}mm ≥ {}mm needed at every pose (rotation-invariant); pull-out ≥ {}N \
                 (proven lower bound) ≥ {}N required{}",
                num(overlap),
                num(t.m),
                num(sn.pullout_force),
                num(spec.hold),
                hold_note(spec)
            ),
            )
        };
    (assembleable, retained, None)
}

pub fn analytic_diagnostics(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let empty = crate::assembly::AssemblyGraph::default();
    for site in joint_sites_over(design, graphs) {
        let graph = graphs.get(site.scope).unwrap_or(&empty);
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        if site.receiver.is_none() || site.mover.is_none() {
            out.push(error(
                "E0723",
                format!(
                    "this {} joint does not join two members of the emitted assembly: fuse the \
                     placed `{}` and `{}` into two different parts and emit them together \
                     (`emit assembly(a, b);`)",
                    spec.kind.name(),
                    spec.kind.feature_names().1,
                    spec.kind.feature_names().0
                ),
                site.span,
            ));
            continue;
        }
        if let Some(ls) = &site.lock {
            if ls.member.is_none() || ls.member == site.receiver || ls.member == site.mover {
                out.push(error(
                    "E0723",
                    format!(
                        "the lock collar of this {} is not its own member of the emitted \
                         assembly: place `j.lock` as a part by itself (`let lock = move(j.lock, \
                         …);`, with a material) and emit it with the jointed parts \
                         (`emit assembly(a, b, lock);`)",
                        spec.label()
                    ),
                    site.span,
                ));
                continue;
            }
        }
        let proof = prove_analytic(spec, &site);
        out.extend(proof_diagnostics(spec, &site, &proof));
        if spec.style.is_snap() && !spec.hold_set {
            if let Some(z) = world_opening_axis(design, graph, &site) {
                if z[2].abs() >= VERTICAL_COS {
                    out.push(
                        Diagnostic::warning(
                            format!(
                                "{} joint `{}` ⟵ `{}`: its pull-out axis is vertical (it is \
                                 pulled apart along gravity), yet only the DEFAULT hold of {}N \
                                 is required — not derived from any load. Set `hold` (the \
                                 builder's 6th argument) from the real load, e.g. the weight \
                                 hanging below the joint with a safety factor",
                                spec.label(),
                                site.names.0,
                                site.names.1,
                                num(spec.hold)
                            ),
                            site.span,
                        )
                        .with_code("W0722"),
                    );
                }
            }
        }
    }
    out.extend(unjoined_features(design, graphs));
    out
}

/// cos 30°
const VERTICAL_COS: f64 = 0.866_025_403_784_438_6;

/// In the world.
fn world_opening_axis(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    site: &JointSite,
) -> Option<[f64; 3]> {
    let solved = crate::assembly::solve(design, graph);
    let conn = design.connectors.get(site.connector)?;
    let w = crate::assembly::world_interface_frame(design, graph, &solved, conn.a, site.receiver?)?;
    Some(w.z_axis())
}

fn unjoined_features(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    unjoined_scan(design, graphs)
        .into_iter()
        .map(|(d, _)| d)
        .collect()
}

/// With the builder (index into [`Design::joints`]) and the side of each `W0723`.
fn unjoined_scan(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<(Diagnostic, Option<(usize, JointSide)>)> {
    let joined: Vec<ShapeId> = design
        .connectors
        .iter()
        .filter(|c| c.kind.joint().is_some() || c.kind.lock().is_some())
        .flat_map(|c| [c.a, c.b])
        .filter_map(|i| design.interfaces.get(i).map(|x| x.face.shape))
        .collect();
    let mut used = vec![false; design.shapes.len()];
    for s in &design.shapes {
        let placement = matches!(
            s.kind,
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. }
        );
        if !placement {
            for i in &s.inputs {
                if let Some(u) = used.get_mut(i.0) {
                    *u = true;
                }
            }
        }
    }
    let mut loose: Vec<(usize, JointSide, ShapeId)> = Vec::new();
    for (i, s) in design.shapes.iter().enumerate() {
        // (A part in its seat inside a group is that part.)
        let built = design.seated.get(&s.id).unwrap_or(&s.id);
        if !used[i] || joined.contains(built) {
            continue;
        }
        if let Some((k, side)) = trace_feature(design, s.id) {
            loose.push((k, side, s.id));
        }
    }
    if loose.is_empty() {
        return Vec::new();
    }
    let solved: Vec<crate::assembly::SolveResult> = graphs
        .iter()
        .map(|g| crate::assembly::solve(design, g))
        .collect();
    let world = |g: usize, k: usize, side: JointSide, shape: ShapeId| -> Option<Transform> {
        let spec = design.joints.get(k)?;
        let base = side_shape(spec, side)?;
        let local = placed_joint_frame(design, base, shape).ok()?;
        crate::assembly::shape_world_frame(design, graphs.get(g)?, solved.get(g)?, shape, &local)
    };
    let coincide = |a: (usize, JointSide, ShapeId), b: (usize, JointSide, ShapeId)| -> bool {
        (0..graphs.len()).any(|g| {
            let (Some(fa), Some(fb)) = (world(g, a.0, a.1, a.2), world(g, b.0, b.1, b.2)) else {
                return false;
            };
            let gap = (0..3)
                .map(|i| (fa.trans[i] - fb.trans[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            gap <= 1e-3
        })
    };
    let mut paired = vec![false; loose.len()];
    let mut out = Vec::new();
    for a in 0..loose.len() {
        for b in 0..loose.len() {
            let ((ka, sa, _), (kb, sb, _)) = (loose[a], loose[b]);
            if ka != kb || sa != JointSide::Receiver || sb != JointSide::Mover {
                continue;
            }
            if coincide(loose[a], loose[b]) {
                paired[a] = true;
                paired[b] = true;
                let spec = &design.joints[ka];
                let (mn, rn) = spec.feature_names();
                out.push((
                    error(
                        "E0738",
                        format!(
                            "a `{mn}` sits in a `{rn}` of this {} (the same joint centre in the \
                             assembly) but they are never joined: the pair is never proven (it \
                             could fall apart). Join the placed features with \
                             `joint({rn}_feature, {mn}_feature);`",
                            spec.label()
                        ),
                        spec.span,
                    ),
                    None,
                ));
            }
        }
    }
    for (i, &(k, side, _)) in loose.iter().enumerate() {
        if paired[i] {
            continue;
        }
        let Some(spec) = design.joints.get(k) else {
            continue;
        };
        out.push((
            Diagnostic::warning(
                format!(
                    "a placed `{}` of this {} is built into a part but never joined with \
                     `joint(...)`, so the joint is not proven in this design: INDETERMINATE — \
                     `build -o` / `export` / `assembly -o` write nothing (exit 3) unless \
                     `--allow-indeterminate`. Join it, or drop the feature",
                    side_name(spec, side),
                    spec.label()
                ),
                spec.span,
            )
            .with_code("W0723"),
            Some((k, side)),
        ));
    }
    out
}

fn unjoined_report(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<UnjoinedFeature> {
    unjoined_scan(design, graphs)
        .into_iter()
        .filter_map(|(d, at)| {
            let (k, side) = at?;
            let spec = design.joints.get(k)?;
            Some(UnjoinedFeature {
                feature: side_name(spec, side),
                label: spec.label(),
                diagnostic: d,
            })
        })
        .collect()
}

pub fn proof_diagnostics(
    spec: &JointSpec,
    site: &JointSite,
    proof: &AnalyticProof,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let head = format!(
        "{} joint `{}` ⟵ `{}`",
        spec.label(),
        site.names.0,
        site.names.1
    );
    let mut lines: Vec<&ProofLine> = Vec::new();
    if let Some(s) = &proof.setup {
        lines.push(s);
    } else {
        lines.extend([&proof.assembleable, &proof.retained, &proof.free]);
        lines.extend(proof.lock.as_ref());
    }
    let mut seen_indeterminate = false;
    for l in lines {
        match l.status {
            Status::Fail => out.push(error(
                l.code,
                format!("{head}: {}. Fix: {}", l.detail, l.fix),
                site.span,
            )),
            Status::Indeterminate if !seen_indeterminate => {
                seen_indeterminate = true;
                let fix = if l.fix.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", l.fix)
                };
                out.push(
                    Diagnostic::warning(
                        format!("{head}: proof INDETERMINATE — {}{fix}", l.detail),
                        site.span,
                    )
                    .with_code("W0721"),
                );
            }
            _ => {}
        }
    }
    if spec.ext.peg {
        if let JointRange::Ball { tilt, twist } = spec.range {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: the peg is held within its fit play — up to {}° of tilt and ±{}° \
                         of twist at worst-case tolerances (its key fins in their slots); every \
                         proof covers that play (free motion, the collar), but the part is not \
                         clamped: a paddle on it can rock by that much",
                        deg(tilt),
                        deg(twist)
                    ),
                    site.span,
                )
                .with_code("W0725"),
            );
        }
    }
    if let (Some(ts), JointRange::Ball { tilt, twist }) = (spec.tongue(), spec.range) {
        let axial = proof.tongue.map_or(ts.dims.up_play, |n| n.axial);
        out.push(
            Diagnostic::warning(
                format!(
                    "{head}: the tongue is held within its fit play — up to {}° of tilt, ±{}° of \
                     twist and {}mm along its axis at worst-case tolerances (the slot, the posts' \
                     grooves, the hooks and the ceilings); every proof covers that play, but the \
                     part is not clamped: a paddle on it can rock by that much",
                    deg(tilt),
                    deg(twist),
                    num(axial)
                ),
                site.span,
            )
            .with_code("W0725"),
        );
    }
    if spec.lock().is_some() && proof.setup.is_none() && proof.lock.is_none() {
        let elastic = proof.snap.map(|s| s.pullout_force).unwrap_or(0.0);
        out.push(
            Diagnostic::warning(
                format!(
                    "{head}: UNLOCKED — its lock collar (`j.lock`) is not joined, so the joint is \
                     the elastic snap only: pull-out ≥ {}N (proven, elastic), not the locked hold. \
                     Place the collar and pass it as `joint`'s third operand: `joint(sock, {}, \
                     lock);`",
                    num(elastic),
                    spec.feature_names().0
                ),
                site.span,
            )
            .with_code("W0724"),
        );
    }
    if proof.status() != Status::Fail {
        if let Some(e) = proof.reach.as_ref().and_then(|r| r.escape.as_ref()) {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: retention is CONDITIONAL — it {e}; the \
                         operating range ({}) is proven, but nothing stops the neck before \
                         that pose. Narrow the slot side's reach (a stop on the part) or use \
                         `snap`",
                        spec.range.describe()
                    ),
                    site.span,
                )
                .with_code("W0720"),
            );
        }
    }
    if proof.status() != Status::Fail {
        if let Some(e) = &proof.escape {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: retention is CONDITIONAL — it comes apart if {} (retention is \
                         lost {}, {}° past the {} operating range). Inside the range it is \
                         proven retained; off the track it can come apart by hand. Use `snap` \
                         (or a retaining part) where the parts must survive handling",
                        e.pose,
                        e.lost,
                        deg(e.distance.max(0.0)),
                        spec.range.describe()
                    ),
                    site.span,
                )
                .with_code("W0720"),
            );
        }
    }
    out
}

/// Boxes per pair of bodies.
pub const KERNEL_FREE_BUDGET: usize = 400;

pub const CROSS_CHECK_STEP_MM: f64 = 0.45;

pub const KERNEL_CONTACT_MM: f64 = 1e-3;

#[derive(Clone, Debug, PartialEq)]
pub struct KernelProof {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    pub intact: ProofLine,
    pub attached: ProofLine,
    pub cross_check: ProofLine,
    pub free_bodies: ProofLine,
}

/// Rotations in the joint frame, and their words.
fn probe_poses(spec: &JointSpec) -> Vec<([[f64; 3]; 3], String)> {
    let mut out = Vec::new();
    match spec.range {
        JointRange::Ball { tilt, twist } => {
            out.push((ball_pose(0.0, 0.0, 0.0), "the neutral pose".to_string()));
            let tw = twist.min(std::f64::consts::FRAC_PI_2);
            let mut poses: Vec<(f64, f64, f64)> = Vec::new();
            for k in 0..8 {
                let psi = std::f64::consts::TAU * k as f64 / 8.0;
                if tilt > 0.0 || k == 0 {
                    poses.push((tilt, psi, 0.0));
                }
                if tw > 0.0 && k % 2 == 0 {
                    poses.push((tilt, psi, if k % 4 == 0 { tw } else { -tw }));
                }
            }
            for (phi, psi, tau) in poses {
                out.push((
                    ball_pose(phi, psi, tau),
                    format!(
                        "tilt {}° toward {}°, twist {}°",
                        deg(phi),
                        deg(psi),
                        deg(tau)
                    ),
                ));
            }
        }
        JointRange::Hinge { lo, hi } => {
            let mid = if lo <= 0.0 && 0.0 <= hi {
                0.0
            } else {
                (lo + hi) / 2.0
            };
            for a in [lo, mid, hi] {
                let r = Transform::rotation(1.0, 0.0, 0.0, a)
                    .unwrap_or(Transform::IDENTITY)
                    .rot;
                out.push((r, format!("angle {}°", deg(a))));
            }
        }
    }
    out
}

/// In the world: `W r W⁻¹`, with `W` the rotation of the joint frame.
fn joint_turn(w: &Transform, r: &[[f64; 3]; 3]) -> Transform {
    let wr = matmul(&w.rot, r);
    let wt = [
        [w.rot[0][0], w.rot[1][0], w.rot[2][0]],
        [w.rot[0][1], w.rot[1][1], w.rot[2][1]],
        [w.rot[0][2], w.rot[1][2], w.rot[2][2]],
    ];
    Transform {
        rot: matmul(&wr, &wt),
        trans: [0.0; 3],
    }
}

/// About the joint's centre.
fn turn_in_joint(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    w: &Transform,
    r: &[[f64; 3]; 3],
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    match joint_turn(w, r).axis_angle() {
        Some((_, angle)) if angle.abs() < 1e-12 => Ok(h),
        Some((axis, angle)) => {
            crate::insertion::rotate_about_axis(backend, h, axis, w.trans, angle)
        }
        None => Err(crate::geom::GeometryError::new(
            "a joint pose is not a proper rotation",
        )),
    }
}

pub fn apply_transform(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    t: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let rotated = match t.axis_angle() {
        Some((_, a)) if a.abs() < 1e-12 => h,
        Some((axis, a)) => backend.rotate(h, axis[0], axis[1], axis[2], a)?,
        None => {
            return Err(crate::geom::GeometryError::new(
                "a placement is not a proper rotation",
            ))
        }
    };
    if t.trans == [0.0; 3] {
        Ok(rotated)
    } else {
        backend.translate(rotated, t.trans[0], t.trans[1], t.trans[2])
    }
}

/// `iface`: the joint's interface on the feature.
pub fn world_feature(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    member: usize,
    iface: usize,
) -> Option<crate::geom::Handle> {
    let i = design.interfaces.get(iface)?;
    let member_shape = graph.parts.get(member)?.shape;
    let place = solved.placement(member)?;
    let in_member = crate::assembly::interface_member_frame(design, iface, member_shape)
        .ok()
        .flatten()?;
    let path = in_member.compose(&Transform::from_frame(&i.frame?).inverse());
    let (h, _) = crate::geom::lower_shape_to(design, backend, i.face.shape).ok()?;
    apply_transform(backend, h, &place.compose(&path)).ok()
}

/// The farthest corner.
pub fn reach_from(o: [f64; 3], b: &crate::geom::BBox) -> f64 {
    let mut r: f64 = 0.0;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                r = r.max(((x - o[0]).powi(2) + (y - o[1]).powi(2) + (z - o[2]).powi(2)).sqrt());
            }
        }
    }
    r
}

/// `graph` is `design`'s root graph. For another deliverable, pass a design scoped to it
/// ([`Design::scoped_to`]).
pub fn prove_kernel(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    analytic: &[(JointSite, AnalyticProof)],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> Vec<KernelProof> {
    let mut out = Vec::new();
    if analytic.is_empty() {
        return out;
    }
    let t_all = Stamp::now();
    let lowered = crate::geom::lower_with_placements(design, backend);
    profile("lower", t_all);
    let placements = match lowered {
        Ok((_, p)) => p,
        Err(diags) => {
            let why = diags
                .first()
                .map(|d| d.message.clone())
                .unwrap_or_else(|| "geometry could not be built".into());
            for (site, _) in analytic {
                out.push(KernelProof {
                    connector: site.connector,
                    intact: ProofLine::indeterminate(why.clone(), String::new()),
                    attached: ProofLine::indeterminate(why.clone(), String::new()),
                    cross_check: ProofLine::indeterminate(why.clone(), String::new()),
                    free_bodies: ProofLine::indeterminate(why.clone(), String::new()),
                });
            }
            return out;
        }
    };
    let canon = if options.memo {
        Some(Canon::new(design))
    } else {
        None
    };
    let mut first: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    let mut distinct: Vec<&(JointSite, AnalyticProof)> = Vec::new();
    let mut verdict_of: Vec<usize> = Vec::new();
    for joint in analytic {
        let key = canon
            .as_ref()
            .and_then(|c| memo_key(design, graph, c, &joint.0, &joint.1));
        let new = distinct.len();
        let k = key.map_or(new, |key| *first.entry(key).or_insert(new));
        if k == new {
            distinct.push(joint);
        }
        verdict_of.push(k);
    }
    let t0 = Stamp::now();
    let placed = distinct
        .iter()
        .map(|(site, proof)| place_joint(design, graph, solved, site, proof, &placements, backend))
        .collect();
    profile("features", t0);
    let proofs = prove_placed(design, graph, backend, placed);
    for ((site, _), k) in analytic.iter().zip(verdict_of) {
        out.extend(proofs.get(k).map(|proof| KernelProof {
            connector: site.connector,
            ..proof.clone()
        }));
    }
    note(
        &format!(
            "  joint proofs: {} joints, {} proven in the kernel, {} reused",
            analytic.len(),
            distinct.len(),
            analytic.len() - distinct.len()
        ),
        t_all,
    );
    out
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KernelOptions {
    /// Prove equal joints once.
    pub memo: bool,
}

impl Default for KernelOptions {
    fn default() -> Self {
        KernelOptions { memo: true }
    }
}

/// Two shapes have one id when they are the same construction with the same parameters.
pub struct Canon {
    ids: Vec<usize>,
}

impl Canon {
    pub fn new(design: &Design) -> Canon {
        let mut table: std::collections::BTreeMap<String, usize> =
            std::collections::BTreeMap::new();
        let mut ids: Vec<usize> = Vec::with_capacity(design.shapes.len());
        for (i, s) in design.shapes.iter().enumerate() {
            let mut inputs = Vec::with_capacity(s.inputs.len());
            let mut forward = false;
            for x in &s.inputs {
                match ids.get(x.0) {
                    Some(&c) if x.0 < i => inputs.push(c),
                    _ => forward = true,
                }
            }
            let key = if forward {
                format!("#unique{i}")
            } else {
                format!("{}|{:?}", canon_kind(design, &s.kind), inputs)
            };
            let n = table.len();
            ids.push(*table.entry(key).or_insert(n));
        }
        Canon { ids }
    }

    pub fn id(&self, shape: ShapeId) -> Option<usize> {
        self.ids.get(shape.0).copied()
    }
}

fn canon_profile(design: &Design, id: crate::ir::ProfileId, depth: usize) -> String {
    if depth > 64 {
        return format!("#deep{}", id.0);
    }
    match design.profiles.get(id.0) {
        Some(crate::ir::Profile::Offset { base, distance }) => {
            format!(
                "Offset({},{distance:?})",
                canon_profile(design, *base, depth + 1)
            )
        }
        Some(crate::ir::Profile::Fillet { base, radii }) => {
            format!(
                "Fillet({},{radii:?})",
                canon_profile(design, *base, depth + 1)
            )
        }
        Some(p) => format!("{p:?}"),
        None => format!("#missing{}", id.0),
    }
}

fn canon_kind(design: &Design, kind: &crate::ir::ShapeKind) -> String {
    use crate::ir::ShapeKind as K;
    match kind {
        K::Extrude { profile, height } => {
            format!("Extrude({},{height:?})", canon_profile(design, *profile, 0))
        }
        K::RevolveProfile {
            profile,
            angle,
            axis_offset,
        } => format!(
            "RevolveProfile({},{angle:?},{axis_offset:?})",
            canon_profile(design, *profile, 0)
        ),
        K::Sweep { profile, path } => format!(
            "Sweep({},{:?})",
            canon_profile(design, *profile, 0),
            design.paths.get(path.0)
        ),
        K::SweepSections { profiles, path } => format!(
            "SweepSections({:?},{:?})",
            profiles
                .iter()
                .map(|p| canon_profile(design, *p, 0))
                .collect::<Vec<_>>(),
            design.paths.get(path.0)
        ),
        K::PlacedLoft { sections } => format!(
            "PlacedLoft({:?})",
            sections
                .iter()
                .map(|s| (canon_profile(design, s.profile, 0), s.origin, s.rotation))
                .collect::<Vec<_>>()
        ),
        K::Loft { profiles, height } => format!(
            "Loft({:?},{height:?})",
            profiles
                .iter()
                .map(|p| canon_profile(design, *p, 0))
                .collect::<Vec<_>>()
        ),
        K::ImportedSolid { asset } | K::ImportedAssembly { asset } => {
            format!(
                "Import({:?},{:?})",
                kind_tag(kind),
                design.imported_assets.get(asset.0)
            )
        }
        other => format!("{other:?}"),
    }
}

fn kind_tag(kind: &crate::ir::ShapeKind) -> &'static str {
    match kind {
        crate::ir::ShapeKind::ImportedAssembly { .. } => "assembly",
        _ => "solid",
    }
}

/// `None`: the joint is proven on its own.
fn memo_key(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    canon: &Canon,
    site: &JointSite,
    proof: &AnalyticProof,
) -> Option<String> {
    let (rm, mm) = (site.receiver?, site.mover?);
    let rs = graph.parts.get(rm)?.shape;
    let ms = graph.parts.get(mm)?.shape;
    let conn = design.connectors.get(site.connector)?;
    let spec = design.joints.get(site.joint)?;
    let fr = crate::assembly::interface_member_frame(design, conn.a, rs).ok()??;
    let fm = crate::assembly::interface_member_frame(design, conn.b, ms).ok()??;
    let mfg = |m: &crate::ir::PartManufacturing| {
        format!(
            "{:?}|{:?}|{:?}",
            m.fdm,
            m.material.map(|x| x.ident),
            m.print_up
        )
    };
    let lock = match &site.lock {
        None => String::new(),
        Some(ls) => {
            let lm = ls.member?;
            let lshape = graph.parts.get(lm)?.shape;
            let lc = design.connectors.get(ls.connector)?;
            let fl = crate::assembly::interface_member_frame(design, lc.b, lshape).ok()??;
            format!("|lock:{}|{:?}|{}", canon.id(lshape)?, fl, mfg(&ls.mfg))
        }
    };
    let ext = if spec.ext.is_empty() {
        String::new()
    } else {
        format!("|{:?}|{:?}", spec.ext.peg, spec.ext.lock.map(|l| l.dims))
    };
    Some(format!(
        "{}|{}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{}|{}|{}|{}{ext}{lock}",
        canon.id(rs)?,
        canon.id(ms)?,
        fr,
        fm,
        spec.kind,
        spec.style,
        spec.range,
        spec.dims,
        proof.retained.status,
        mfg(&site.receiver_mfg),
        mfg(&site.mover_mfg),
        spec.max_insert,
        spec.hold
    ))
}

struct PlacedJoint<'a> {
    spec: &'a JointSpec,
    proof: &'a AnalyticProof,
    /// The joint frame in the world.
    w: Transform,
    /// Whole parts.
    receiver: crate::geom::Handle,
    mover: crate::geom::Handle,
    /// `None`: a feature could not be placed.
    parts: Option<JointParts>,
}

struct JointParts {
    receiver: JointPart,
    mover: JointPart,
    /// `Some(None)`: there is one, and it could not be placed.
    collar: Option<Option<JointPart>>,
}

impl JointParts {
    fn iter(&self) -> impl Iterator<Item = &JointPart> {
        [&self.receiver, &self.mover]
            .into_iter()
            .chain(self.collar.iter().flatten())
    }

    fn iter_mut(&mut self) -> impl Iterator<Item = &mut JointPart> {
        [&mut self.receiver, &mut self.mover]
            .into_iter()
            .chain(self.collar.iter_mut().flatten())
    }
}

struct JointPart {
    side: JointSide,
    /// In the world.
    part: crate::geom::Handle,
    /// As the part holds it.
    feature: crate::geom::Handle,
    /// The volume (mm³) that the feature shares with the part.
    inside: Result<f64, String>,
    /// The part without the feature.
    rest: Rest,
    /// The member, and the pose of its frame in `part`.
    member: usize,
    pose: Transform,
    mesh: Option<crate::collide::MeshInstance>,
    /// Of the mover's `rest`.
    rest_mesh: Option<crate::collide::MeshInstance>,
    settings: FdmSettings,
    material: Option<&'static Material>,
}

fn place_joint<'a>(
    design: &'a Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    site: &JointSite,
    proof: &'a AnalyticProof,
    placements: &crate::geom::Placements,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Result<PlacedJoint<'a>, &'static str> {
    let (Some(rm), Some(mm)) = (site.receiver, site.mover) else {
        return Err("the joint's parts are not members of the emitted assembly");
    };
    let spec = design
        .joints
        .get(site.joint)
        .ok_or("internal: missing joint spec")?;
    let conn = design
        .connectors
        .get(site.connector)
        .ok_or("internal: missing connector")?;
    let whole = |member: usize| {
        let part = graph.parts.get(member)?;
        crate::geom::placement_of(placements, part.shape)
    };
    let pose = |member: usize| solved.placement(member).unwrap_or(Transform::IDENTITY);
    let (Some(s_h), Some(m_h)) = (whole(rm), whole(mm)) else {
        return Err("a jointed part did not lower to a measurable solid");
    };
    let w = crate::assembly::world_interface_frame(design, graph, solved, conn.a, rm)
        .ok_or("the joint's world frame could not be derived")?;
    let f_m = world_feature(design, graph, solved, backend, mm, conn.b);
    let f_s = world_feature(design, graph, solved, backend, rm, conn.a);
    let wm = crate::assembly::world_interface_frame(design, graph, solved, conn.b, mm)
        .ok_or("the joint's world frame could not be derived")?;
    let delta = w.compose(&wm.inverse());
    let neutral = delta.rot_is_identity_within(1e-9) && delta.trans.iter().all(|v| v.abs() <= 1e-6);
    let (m_h, f_m) = if neutral {
        (m_h, f_m)
    } else {
        let h = apply_transform(backend, m_h, &delta)
            .map_err(|_| "the articulated joint could not be brought to neutral")?;
        (
            h,
            f_m.and_then(|f| apply_transform(backend, f, &delta).ok()),
        )
    };
    let part = |side, member, part, feature, mfg: &crate::ir::PartManufacturing| JointPart {
        side,
        part,
        feature,
        inside: Err("the overlap was not measured".into()),
        rest: Err("the difference was not built".into()),
        member,
        pose: pose(member),
        mesh: None,
        rest_mesh: None,
        settings: mfg.fdm.unwrap_or(spec.sizing),
        material: mfg.material,
    };
    let collar = site.lock.as_ref().and_then(|ls| {
        let lm = ls.member?;
        let lc = design.connectors.get(ls.connector)?;
        let l_h = whole(lm)?;
        let f_l = world_feature(design, graph, solved, backend, lm, lc.b);
        Some(f_l.map(|f_l| part(JointSide::Lock, lm, l_h, f_l, &ls.mfg)))
    });
    let parts = f_s.zip(f_m).map(|(f_s, f_m)| JointParts {
        receiver: part(JointSide::Receiver, rm, s_h, f_s, &site.receiver_mfg),
        mover: JointPart {
            pose: if neutral {
                pose(mm)
            } else {
                delta.compose(&pose(mm))
            },
            ..part(JointSide::Mover, mm, m_h, f_m, &site.mover_mfg)
        },
        collar,
    });
    Ok(PlacedJoint {
        spec,
        proof,
        w,
        receiver: s_h,
        mover: m_h,
        parts,
    })
}

/// `Err`: why it could not be placed.
type Placed<'a> = Result<PlacedJoint<'a>, &'static str>;

fn prove_placed(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    backend: &mut impl crate::geom::GeometryBackend,
    mut joints: Vec<Placed>,
) -> Vec<KernelProof> {
    let t0 = Stamp::now();
    measure_parts(design, graph, backend, &mut joints);
    profile("rests + meshes", t0);
    let t0 = Stamp::now();
    let intact = prove_intact(backend, &joints);
    profile("integrity", t0);
    joints
        .iter()
        .zip(intact)
        .map(|(joint, intact)| {
            let not = |why: &str| ProofLine::indeterminate(why.to_string(), String::new());
            let (attached, cross_check, free_bodies) = match joint {
                Err(why) => (not(why), not(why), not(why)),
                Ok(joint) => {
                    let t0 = Stamp::now();
                    let attached = prove_attached(backend, joint, &intact);
                    profile("attachment", t0);
                    let t0 = Stamp::now();
                    let cross_check = cross_check(backend, joint);
                    profile("cross-check", t0);
                    let t0 = Stamp::now();
                    let free_bodies = prove_bodies_free(backend, joint);
                    profile("free bodies", t0);
                    (attached, cross_check, free_bodies)
                }
            };
            KernelProof {
                connector: 0,
                intact,
                attached,
                cross_check,
                free_bodies,
            }
        })
        .collect()
}

fn measure_parts(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    backend: &mut impl crate::geom::GeometryBackend,
    joints: &mut [Placed],
) {
    let mut parts: Vec<&mut JointPart> = joints
        .iter_mut()
        .flatten()
        .filter_map(|j| j.parts.as_mut())
        .flat_map(JointParts::iter_mut)
        .collect();
    let pairs: Vec<_> = parts.iter().map(|p| (p.part, p.feature)).collect();
    for (part, (inside, rest)) in parts.iter_mut().zip(part_rests(backend, &pairs)) {
        (part.inside, part.rest) = (inside, rest);
    }
    if !crate::collide::enabled() {
        return;
    }
    if !design.imported_assets.is_empty() {
        let placed = parts.iter().map(|p| p.part).collect();
        let meshes = mesh_with_rests(backend, placed, &mut parts);
        for (part, mesh) in parts.into_iter().zip(meshes) {
            part.mesh = mesh;
        }
        return;
    }
    let members: std::collections::BTreeSet<usize> = parts.iter().map(|p| p.member).collect();
    let lowered: Vec<(usize, crate::geom::Handle)> = members
        .into_iter()
        .filter_map(|m| {
            let shape = graph.parts.get(m)?.shape;
            let (h, _) = crate::geom::lower_shape_to(design, backend, shape).ok()?;
            Some((m, h))
        })
        .collect();
    let handles = lowered.iter().map(|&(_, h)| h).collect();
    let meshes: std::collections::BTreeMap<usize, _> = lowered
        .iter()
        .map(|&(m, _)| m)
        .zip(mesh_with_rests(backend, handles, &mut parts))
        .collect();
    for part in parts {
        let mesh = meshes.get(&part.member).and_then(Option::as_ref);
        part.mesh = mesh.map(|m| m.moved(&part.pose));
        if profiling() {
            let size = mesh.map(|m| (m.mesh.triangle_count(), m.mesh.deviation));
            eprintln!(
                "[joint-profile]   mesh of the {:?} (triangles, deviation): {size:?}",
                part.side
            );
        }
    }
}

/// With the mesh of each mover's rest put into its part.
fn mesh_with_rests(
    backend: &mut impl crate::geom::GeometryBackend,
    mut handles: Vec<crate::geom::Handle>,
    parts: &mut [&mut JointPart],
) -> Vec<Option<crate::collide::MeshInstance>> {
    let count = handles.len();
    let mut rests = Vec::new();
    for part in parts.iter_mut().filter(|p| p.side == JointSide::Mover) {
        if let Ok(Some(rest)) = part.rest {
            handles.push(rest);
            rests.push(&mut part.rest_mesh);
        }
    }
    let mut meshes = backend.collision_meshes(&handles);
    for (slot, mesh) in rests
        .into_iter()
        .zip(meshes.split_off(count.min(meshes.len())))
    {
        *slot = mesh;
    }
    meshes
}

fn unplaced() -> ProofLine {
    ProofLine::indeterminate(
        "the joint features could not be placed in the kernel".into(),
        String::new(),
    )
}

fn unplaced_lock() -> ProofLine {
    ProofLine::indeterminate(
        "the lock collar could not be placed in the kernel".into(),
        String::new(),
    )
}

fn prove_intact(
    backend: &mut impl crate::geom::GeometryBackend,
    joints: &[Placed],
) -> Vec<ProofLine> {
    let mut queries = Vec::new();
    let mut common = |a, b| {
        queries.push(crate::geom::PairQuery {
            a,
            a_at: None,
            b,
            b_at: None,
            measure: crate::geom::PairMeasure::CommonVolume,
        });
    };
    let mut zones: Vec<Vec<Zone>> = Vec::new();
    for joint in joints {
        let mut own = Vec::new();
        if let Ok(PlacedJoint {
            spec,
            w,
            parts: Some(parts),
            ..
        }) = joint
        {
            for part in [&parts.receiver, &parts.mover] {
                own.push(Zone::keep_out(backend, spec, w, part));
                if let Some(lk) = spec.lock() {
                    own.push(Zone::lock_path(backend, spec, &lk.dims, w, part));
                }
            }
            own.iter()
                .flat_map(Zone::pairs)
                .for_each(|(rest, k)| common(rest, k));
        }
        zones.push(own);
    }
    let mut overlaps = backend
        .pair_queries(&queries)
        .into_iter()
        .map(|a| a.first.map_err(|e| e.to_string()));
    let mut take = |n: usize| -> Vec<Result<f64, String>> { overlaps.by_ref().take(n).collect() };
    joints
        .iter()
        .zip(&zones)
        .map(|(joint, zones)| {
            let joint = match joint {
                Ok(joint) => joint,
                Err(why) => return ProofLine::indeterminate(why.to_string(), String::new()),
            };
            let Some(parts) = &joint.parts else {
                return unplaced();
            };
            let in_zones: Vec<_> = zones.iter().map(|z| take(z.pairs().count())).collect();
            let mut kept = Vec::new();
            for part in parts.iter() {
                match feature_intact(backend, joint.spec, part) {
                    Ok(x) => kept.push(x),
                    Err(line) => return line,
                }
            }
            if matches!(parts.collar, Some(None)) {
                return unplaced_lock();
            }
            for (zone, overlaps) in zones.iter().zip(in_zones) {
                if let Some(line) = zone.blocked(backend, joint.spec, overlaps) {
                    return line;
                }
            }
            let [(lost_r, tol_r), (lost_m, tol_m), ..] = kept[..] else {
                return unplaced();
            };
            let (m, r) = joint.spec.feature_names();
            ProofLine::pass(
                Some(tol_r.min(tol_m) - lost_r.max(lost_m)),
                format!(
                    "both features are intact (the {r} lost {}mm³, the {m} {}mm³ — within \
                     {}mm³, a quarter of one extrusion voxel) and no other material occupies \
                     the joint's keep-out space (flex room, cavity, insertion path) on either \
                     side",
                    num(lost_r),
                    num(lost_m),
                    num(tol_r.min(tol_m))
                ),
            )
        })
        .collect()
}

fn prove_attached(
    backend: &mut impl crate::geom::GeometryBackend,
    joint: &PlacedJoint,
    intact: &ProofLine,
) -> ProofLine {
    let Some(parts) = &joint.parts else {
        return unplaced();
    };
    let intact = intact.status == Status::Pass;
    let mut margin = f64::INFINITY;
    let mut details = Vec::new();
    let lines: Vec<_> = parts
        .iter()
        .map(|p| feature_attached(backend, joint.spec, p, intact))
        .collect();
    for line in lines {
        match line {
            Ok((m, detail)) => {
                margin = margin.min(m);
                details.push(detail);
            }
            Err(line) => return line,
        }
    }
    ProofLine::pass(Some(margin), details.join("; "))
}

fn prove_bodies_free(
    backend: &mut impl crate::geom::GeometryBackend,
    joint: &PlacedJoint,
) -> ProofLine {
    let PlacedJoint { spec, proof, w, .. } = joint;
    let Some(parts) = &joint.parts else {
        return unplaced();
    };
    let fb = free_bodies(backend, spec, w, &parts.receiver, &parts.mover, None, None);
    let collar = match &parts.collar {
        Some(collar) if fb.status != Status::Fail => collar,
        _ => return fb,
    };
    let Some(collar) = collar else {
        return unplaced_lock();
    };
    let mut reach_spec = (*spec).clone();
    if let (Some(r), JointRange::Ball { tilt, twist }) = (proof.reach.as_ref(), spec.range) {
        reach_spec.range = JointRange::Ball {
            tilt: r.stop.max(tilt),
            twist,
        };
    }
    let spec = &reach_spec;
    let exempt = spec
        .lock()
        .and_then(|lk| lock_feature_exempt(backend, spec, &lk.dims, w));
    let hull = spec.lock().and_then(|lk| collar_hull(backend, &lk.dims, w));
    let fl = free_bodies(backend, spec, w, collar, &parts.mover, exempt, hull);
    match fl.status {
        Status::Pass if fb.status == Status::Pass => ProofLine::pass(
            fb.margin,
            format!("{}; and clear of the lock collar's part", fb.detail),
        ),
        Status::Pass => fb,
        _ => ProofLine {
            detail: format!("against the lock collar's part: {}", fl.detail),
            ..fl
        },
    }
}

/// `None`: nothing is left.
type Rest = Result<Option<crate::geom::Handle>, String>;

/// `whole \ feature`; `None` when nothing is left. An error when it and what the two share do not add up to the part.
pub(crate) fn part_rest(
    backend: &mut impl crate::geom::GeometryBackend,
    whole: crate::geom::Handle,
    feat: crate::geom::Handle,
) -> Rest {
    part_rests(backend, &[(whole, feat)]).pop().map_or_else(
        || Err("the difference was not built".into()),
        |(_, rest)| rest,
    )
}

/// Of `(whole, feature)` pairs, each behind the volume (mm³) that the two share.
fn part_rests(
    backend: &mut impl crate::geom::GeometryBackend,
    pairs: &[(crate::geom::Handle, crate::geom::Handle)],
) -> Vec<(Result<f64, String>, Rest)> {
    let overlaps: Vec<_> = pairs
        .iter()
        .map(|&(whole, feat)| crate::geom::PairQuery {
            a: feat,
            a_at: None,
            b: whole,
            b_at: None,
            measure: crate::geom::PairMeasure::CommonVolume,
        })
        .collect();
    let overlaps = backend.pair_queries(&overlaps);
    let jobs: Vec<_> = pairs
        .iter()
        .map(|&(whole, feat)| (crate::geom::BooleanOp::Cut, whole, feat))
        .collect();
    let cuts = backend.booleans(&jobs);
    pairs
        .iter()
        .zip(overlaps.into_iter().zip(cuts))
        .map(|(&(whole, _), (overlap, cut))| {
            let inside = overlap.first.map_err(|e| e.to_string());
            let rest = match &inside {
                Ok(inside) => rest_of(backend, whole, *inside, cut).map_err(|e| e.to_string()),
                Err(e) => Err(e.clone()),
            };
            (inside, rest)
        })
        .collect()
}

/// `cut`: `whole \ feature`. `inside`: the volume (mm³) that the two share.
fn rest_of(
    backend: &mut impl crate::geom::GeometryBackend,
    whole: crate::geom::Handle,
    inside: f64,
    cut: crate::geom::GeometryResult<crate::geom::Handle>,
) -> crate::geom::GeometryResult<Option<crate::geom::Handle>> {
    use crate::discharge::{adds_up, body_volume, WELD_IT};
    use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
    let volume = body_volume(backend, whole)?;
    match cut {
        Ok(h) => {
            let sum = backend.volume(h)?;
            let empty = sum <= 1e-6;
            let left = if empty {
                (sum, sum)
            } else {
                body_volume(backend, h)?
            };
            let lost = empty && volume.1 - inside > MOTION_CLEARANCE_ALLOWANCE;
            if lost || !adds_up(left, inside, volume) {
                return Err(crate::geom::GeometryError::new(format!(
                    "the rest of the part cannot be told from its joint feature ({}mm³ and the \
                     feature's {}mm³ are not the part's {}mm³): {WELD_IT}",
                    num(left.1),
                    num(inside),
                    num(volume.1)
                )));
            }
            Ok((!empty).then_some(h))
        }
        Err(e) => {
            let eps = (1e-6 * volume.1.max(1.0)).min(MOTION_CLEARANCE_ALLOWANCE);
            match nothing_outside(backend, whole, inside, eps)? {
                true => Ok(None),
                false => Err(e),
            }
        }
    }
}

/// mm³
const KEEP_OUT_TOL: f64 = 0.01;

/// Where that side's part may have nothing but its joint feature; placed by `w`.
fn keep_out_solids(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    side: JointSide,
) -> Option<Vec<crate::geom::Handle>> {
    let dm = &spec.dims;
    let c = spec.sizing.running_clearance.value;
    let tol = size_tolerance(&spec.sizing);
    let flex = if spec.style.is_snap() {
        snap_deflection(spec, tol, tol) + c
    } else {
        c
    };
    let cyl_z = |backend: &mut _, r: f64, z0: f64, z1: f64| -> Option<crate::geom::Handle> {
        let h = crate::geom::GeometryBackend::cylinder(backend, 2.0 * r, z1 - z0).ok()?;
        crate::geom::GeometryBackend::translate(backend, h, 0.0, 0.0, z0).ok()
    };
    let boxed = |backend: &mut _,
                 x: (f64, f64),
                 y: (f64, f64),
                 z: (f64, f64)|
     -> Option<crate::geom::Handle> {
        let h =
            crate::geom::GeometryBackend::box3(backend, x.1 - x.0, y.1 - y.0, z.1 - z.0).ok()?;
        crate::geom::GeometryBackend::translate(backend, h, x.0, y.0, z.0).ok()
    };
    let path_top = dm.mover_top;
    let mut out = Vec::new();
    if let Some(ts) = spec.tongue() {
        return match side {
            JointSide::Receiver => crate::joint_tongue::keep_out_receiver(backend, &ts.dims, c),
            JointSide::Mover => crate::joint_tongue::keep_out_mover(backend, &ts.dims, c),
            JointSide::Lock => Some(out),
        };
    }
    if side == JointSide::Lock {
        return Some(out);
    }
    if let (Some(lk), JointSide::Mover) = (spec.lock(), side) {
        let r_out = (dm.finger_ri + dm.finger_t + flex).max(lk.dims.r_outer + c);
        let top = dm.lip_top.max(lk.dims.z_collar[2] + c).min(path_top);
        out.push(cyl_z(backend, r_out, -dm.receiver_bottom, top)?);
        return Some(out);
    }
    match (spec.kind, spec.style, side) {
        (JointKind::Ball, JointStyle::Snap { .. }, JointSide::Receiver) => {
            let r_out = dm.finger_ri + dm.finger_t + flex;
            out.push(cyl_z(backend, r_out, dm.finger_root, dm.lip_top + c)?);
            out.push(crate::geom::GeometryBackend::sphere(backend, dm.cavity_d).ok()?);
            out.push(cyl_z(backend, dm.cavity_d / 2.0, dm.lip_top, path_top)?);
        }
        (JointKind::Ball, JointStyle::Keyed, JointSide::Receiver) => {
            out.push(crate::geom::GeometryBackend::sphere(backend, dm.cavity_d).ok()?);
            out.push(boxed(
                backend,
                (-dm.opening / 2.0, dm.opening / 2.0),
                (-dm.length / 2.0, dm.length / 2.0),
                (0.0, path_top),
            )?);
        }
        (JointKind::Ball, style, JointSide::Mover) => {
            let r_out = match style {
                JointStyle::Snap { .. } => dm.finger_ri + dm.finger_t + flex,
                JointStyle::Keyed => dm.receiver_width / 2.0 + c,
            };
            out.push(cyl_z(backend, r_out, -dm.receiver_bottom, dm.lip_top)?);
        }
        (JointKind::Hinge, style, side) => {
            let w = dm.length / 2.0;
            let half_y = match style {
                JointStyle::Snap { .. } => dm.finger_ri + dm.finger_t + flex,
                JointStyle::Keyed => dm.receiver_width / 2.0 + c,
            };
            let bore = |backend: &mut _| -> Option<crate::geom::Handle> {
                let b =
                    crate::geom::GeometryBackend::cylinder(backend, dm.cavity_d, 2.0 * w).ok()?;
                let b = crate::geom::GeometryBackend::rotate(
                    backend,
                    b,
                    0.0,
                    1.0,
                    0.0,
                    std::f64::consts::FRAC_PI_2,
                )
                .ok()?;
                crate::geom::GeometryBackend::translate(backend, b, -w, 0.0, 0.0).ok()
            };
            match (style, side) {
                (JointStyle::Snap { .. }, JointSide::Receiver) => {
                    out.push(boxed(
                        backend,
                        (-w, w),
                        (-half_y, half_y),
                        (dm.finger_root, dm.lip_top + c),
                    )?);
                    out.push(bore(backend)?);
                    let r = dm.cavity_d / 2.0;
                    out.push(boxed(backend, (-w, w), (-r, r), (dm.lip_top, path_top))?);
                }
                (JointStyle::Keyed, JointSide::Receiver) => {
                    out.push(bore(backend)?);
                    let o = dm.opening / 2.0;
                    out.push(boxed(backend, (-w, w), (-o, o), (0.0, path_top))?);
                }
                (_, JointSide::Mover) => {
                    out.push(boxed(
                        backend,
                        (-w, w),
                        (-half_y, half_y),
                        (-dm.receiver_bottom, dm.lip_top),
                    )?);
                }
                (_, JointSide::Lock) => {}
            }
        }
        (JointKind::Ball, _, JointSide::Lock) | (JointKind::Tongue, _, _) => {}
    }
    Some(out)
}

/// ` around x …`, for a message.
fn place_of(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::GeometryResult<crate::geom::Handle>,
) -> String {
    h.ok()
        .and_then(|h| backend.measure_bbox(h).ok())
        .map(|b| {
            format!(
                " around x {}..{}, y {}..{}, z {}..{} mm",
                num(b.min[0]),
                num(b.max[0]),
                num(b.min[1]),
                num(b.max[1]),
                num(b.min[2]),
                num(b.max[2])
            )
        })
        .unwrap_or_default()
}

/// A space of the joint that a part must leave free.
struct Zone {
    side: JointSide,
    /// The collar's travel, else the keep-out space.
    lock_path: bool,
    /// The part's rest and the solids of the space; `None`: there is no rest.
    space: Result<Option<(crate::geom::Handle, Vec<crate::geom::Handle>)>, String>,
}

impl Zone {
    fn keep_out(
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        w: &Transform,
        part: &JointPart,
    ) -> Zone {
        let side = part.side;
        Zone {
            side,
            lock_path: false,
            space: Self::space(backend, w, part, |b| {
                keep_out_solids(b, spec, side).ok_or("the keep-out space could not be built")
            }),
        }
    }

    fn lock_path(
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        ld: &crate::joint_lock::LockDims,
        w: &Transform,
        part: &JointPart,
    ) -> Zone {
        let c = spec.sizing.running_clearance.value;
        Zone {
            side: part.side,
            lock_path: true,
            space: Self::space(backend, w, part, |b| {
                crate::joint_lock::lock_envelope(b, &spec.dims, ld, c)
                    .map(|envelope| vec![envelope])
                    .ok_or("the lock's travel envelope could not be built")
            }),
        }
    }

    fn space<B: crate::geom::GeometryBackend>(
        backend: &mut B,
        w: &Transform,
        part: &JointPart,
        build: impl FnOnce(&mut B) -> Result<Vec<crate::geom::Handle>, &'static str>,
    ) -> Result<Option<(crate::geom::Handle, Vec<crate::geom::Handle>)>, String> {
        let Some(rest) = part.rest.clone()? else {
            return Ok(None);
        };
        let placed: Result<Vec<_>, _> = build(backend)?
            .into_iter()
            .map(|k| apply_transform(backend, k, w))
            .collect();
        Ok(Some((rest, placed.map_err(|e| e.to_string())?)))
    }

    fn pairs(&self) -> impl Iterator<Item = (crate::geom::Handle, crate::geom::Handle)> + '_ {
        self.space
            .iter()
            .flatten()
            .flat_map(|(rest, solids)| solids.iter().map(|&k| (*rest, k)))
    }

    /// `overlaps`: the volumes of [`Self::pairs`].
    fn blocked(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        overlaps: Vec<Result<f64, String>>,
    ) -> Option<ProofLine> {
        let whose = side_name(spec, self.side);
        let unmeasured = |e: &str| {
            let what = if self.lock_path {
                "lock path unmeasured"
            } else {
                "keep-out space unmeasured"
            };
            Some(ProofLine::indeterminate(
                format!("{what}: {e}"),
                String::new(),
            ))
        };
        let (rest, solids) = match &self.space {
            Ok(Some((rest, solids))) => (*rest, solids),
            Ok(None) => return None,
            Err(e) => return unmeasured(e),
        };
        for (&k, overlap) in solids.iter().zip(overlaps) {
            let v = match overlap {
                Ok(v) if v <= KEEP_OUT_TOL => continue,
                Ok(v) => v,
                Err(e) => return unmeasured(&e),
            };
            let blocking = backend.intersect(rest, k);
            let place = place_of(backend, blocking);
            return Some(if self.lock_path {
                ProofLine::fail(
                    "E0742",
                    Some(-v),
                    format!(
                        "LOCK BLOCKED: {}mm³ of the {whose}'s part (not the joint feature){place} lies in \
                         the lock collar's travel path (from its parked position on the flange up to \
                         its locked position over the finger tips) — the collar cannot be parked or \
                         locked",
                        num(v)
                    ),
                    "keep the part's other material out of the ring around the socket the collar slides \
                     in (radius up to `j.receiver_width / 2` + the running clearance, from the flange to \
                     the collar's top)"
                        .to_string(),
                )
            } else {
                ProofLine::fail(
                    "E0739",
                    Some(-v),
                    format!(
                        "material ADDED into the joint's keep-out space on the {whose} side: {}mm³ of the \
                         part (not the joint feature){place} occupies the {} — the joint's proofs no \
                         longer describe the part",
                        num(v),
                        if spec.style.is_snap() {
                            "fingers' flex room / cavity / insertion path"
                        } else {
                            "cavity / slot / insertion path"
                        }
                    ),
                    "keep the part's other material out of the joint's space (do not fuse collars, \
                     posts or bodies into the socket / barrel or the room its fingers flex into)"
                        .to_string(),
                )
            });
        }
        None
    }
}

/// A region of the world that the mover's feature never enters; `None`: no such bound.
fn lock_feature_exempt(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    ld: &crate::joint_lock::LockDims,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let dm = &spec.dims;
    let tol = size_tolerance(&spec.sizing).max(1.0);
    let c = spec.sizing.running_clearance.value;
    let tilt = match spec.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => return None,
    };
    let top = ld.z_collar[2];
    let r_in = ld.r_outer + c;
    let neck = (top + tol) * tilt.tan() + (dm.neck_d + tol) / (2.0 * tilt.cos());
    let ball = (dm.d + tol) / 2.0;
    let fins = if spec.ext.peg { ld.fin[1] + tol } else { 0.0 };
    let reach = neck.max(ball).max(fins);
    if reach.is_nan() || reach >= r_in {
        return None;
    }
    let big = 1.0e4;
    let outer = backend.cylinder(2.0 * big, big).ok()?;
    let inner = backend.cylinder(2.0 * r_in, big + 2.0).ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let ring = backend.cut(outer, inner).ok()?;
    let ring = backend.translate(ring, 0.0, 0.0, top - big).ok()?;
    apply_transform(backend, ring, w).ok()
}

/// Of one extrusion voxel (`layer_height × line_width²`).
pub const INTACT_VOXEL_FRACTION: f64 = 0.25;

/// mm³
pub fn integrity_tolerance(s: &FdmSettings) -> f64 {
    INTACT_VOXEL_FRACTION * s.layer_height.value * s.line_width.value * s.line_width.value
}

/// `Ok((lost, tolerance))` in mm³.
fn feature_intact(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    part: &JointPart,
) -> Result<(f64, f64), ProofLine> {
    let what = side_name(spec, part.side);
    let volume = backend.volume(part.feature).map_err(|e| e.to_string());
    let (v, c) = match volume.and_then(|v| Ok((v, part.inside.clone()?))) {
        Ok(x) => x,
        Err(e) => {
            return Err(ProofLine::indeterminate(
                format!("feature integrity unmeasured: {e}"),
                String::new(),
            ))
        }
    };
    let lost = (v - c).max(0.0);
    let tol = integrity_tolerance(&part.settings);
    if lost <= tol {
        return Ok((lost, tol));
    }
    let gone = backend.cut(part.feature, part.part);
    let place = place_of(backend, gone);
    Err(ProofLine::fail(
        "E0736",
        Some(-lost),
        format!(
            "the joint's {what} is NOT INTACT in its part: {}mm³ of it is missing{place} \
             (more than the {}mm³ round-off allowance) — a later `cut` or trim altered the \
             joint, so none of its proofs apply",
            num(lost),
            num(tol)
        ),
        "cut / trim the part so the placed joint feature stays whole (keep clear of the \
         socket, its fingers and lips), or move the feature"
            .to_string(),
    ))
}

/// To either side.
pub const ATTACH_MIN_SHELLS: f64 = 2.0;

/// On the strength across the layers [estimated].
pub const ATTACH_SAFETY: f64 = 2.0;

/// mm² of the face that is fused to the part.
pub fn attachment_face_area(spec: &JointSpec, side: JointSide) -> f64 {
    let dm = &spec.dims;
    match (spec.kind, side) {
        (JointKind::Ball, JointSide::Mover) => std::f64::consts::PI * (dm.neck_d / 2.0).powi(2),
        (JointKind::Ball, JointSide::Receiver) => {
            std::f64::consts::PI * (dm.receiver_width / 2.0).powi(2)
        }
        (JointKind::Hinge, JointSide::Mover) => {
            let t_ch = (2.0 * shell(&spec.sizing)).max(0.25 * dm.d);
            2.0 * t_ch * dm.receiver_width
        }
        (JointKind::Hinge, JointSide::Receiver) => dm.length * dm.receiver_width,
        (JointKind::Tongue, JointSide::Mover) => {
            spec.tongue().map_or(0.0, |t| t.dims.t * t.dims.width)
        }
        (JointKind::Tongue, JointSide::Receiver) => spec.tongue().map_or(0.0, |t| {
            let (sx, sy) = t.dims.slot_half();
            4.0 * (t.dims.half_x * t.dims.half_y - sx * sy)
        }),
        (_, JointSide::Lock) => spec.lock().map_or(0.0, |l| {
            std::f64::consts::PI * (l.dims.r_outer.powi(2) - l.dims.r_bore.powi(2))
        }),
    }
}

/// mm², and the reason in words.
pub fn attachment_required(
    spec: &JointSpec,
    side: JointSide,
    settings: &FdmSettings,
    material: Option<&'static Material>,
) -> (f64, String) {
    let a_print = (ATTACH_MIN_SHELLS * shell(settings)).powi(2);
    if side == JointSide::Lock {
        let face = attachment_face_area(spec, side);
        return if face < a_print {
            (face, format!("its whole bottom face, {}mm²", num(face)))
        } else {
            (
                a_print,
                format!(
                    "{}mm²: two shells ({}mm) each way",
                    num(a_print),
                    num(ATTACH_MIN_SHELLS * shell(settings))
                ),
            )
        };
    }
    let (sigma, mat) = match material.filter(|m| m.fdm_filament()) {
        Some(m) => (m.mechanical.tensile_strength_z.value, m.ident),
        None => crate::material::MATERIALS
            .iter()
            .filter(|m| m.fdm_filament())
            .map(|m| (m.mechanical.tensile_strength_z.value, m.ident))
            .fold((f64::INFINITY, "fdm"), |a, b| if b.0 < a.0 { b } else { a }),
    };
    let force = spec.max_insert.max(spec.hold);
    let a_load = ATTACH_SAFETY * force / sigma;
    let face = attachment_face_area(spec, side);
    let floor = a_print.max(a_load);
    if face < floor {
        (
            face,
            format!(
                "its whole designed attachment face, {}mm² (smaller than the {}mm² floor)",
                num(face),
                num(floor)
            ),
        )
    } else if a_load >= a_print {
        (
            a_load,
            format!(
                "{}mm²: {}N at half the {}MPa across-layer strength of {mat}",
                num(a_load),
                num(force),
                num(sigma)
            ),
        )
    } else {
        (
            a_print,
            format!(
                "{}mm²: two shells ({}mm) each way",
                num(a_print),
                num(ATTACH_MIN_SHELLS * shell(settings))
            ),
        )
    }
}

/// `Ok((margin in mm², detail))`. `intact`: both features are whole. It names the side, not the part: equal joints
/// share the verdict.
fn feature_attached(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    a: &JointPart,
    intact: bool,
) -> Result<(f64, String), ProofLine> {
    let (mname, rname) = spec.feature_names();
    let (what, role, face, body) = if a.side == JointSide::Lock {
        (
            "lock",
            "the lock collar's part",
            "bottom face",
            "outer wall",
        )
    } else if a.side == JointSide::Mover {
        (
            mname,
            "the moving part",
            "top face (`z = j.mover_top` above the joint centre)",
            "top face at `j.mover_top`",
        )
    } else {
        (
            rname,
            "the receiving part",
            "base (`z = -j.receiver_bottom` below the joint centre)",
            "base at `-j.receiver_bottom`",
        )
    };
    let res = (|| -> Result<Result<(f64, String), ProofLine>, String> {
        let pieces = backend
            .connected_pieces(a.part)
            .map_err(|e| e.to_string())?;
        if pieces == 0 {
            return Err("the part holds no material".into());
        }
        if pieces > 1 {
            return Ok(Err(ProofLine::fail(
                "E0740",
                None,
                format!(
                    "NOT ATTACHED: the {what}'s part ({role}) is {pieces} separate pieces of \
                     material — printed, a piece that touches the rest nowhere (or only along \
                     an edge or at a point) falls off, and a joint feature floating free of its \
                     part retains nothing"
                ),
                format!(
                    "fuse the {what} into the body of its part (place it so its {face} meets \
                     the body), or remove the stray piece"
                ),
            )));
        }
        let (need, why) = attachment_required(spec, a.side, &a.settings, a.material);
        let Some(rest) = a.rest.clone()? else {
            return Ok(Ok((
                f64::INFINITY,
                format!("the {what}'s part is one piece: the {what} alone"),
            )));
        };
        if !intact {
            return Err(format!(
                "the {what}'s contact with the rest of its part is not measured on an altered \
                 feature (see `intact`)"
            ));
        }
        let too_small = |contact: f64, how: String| {
            ProofLine::fail(
                "E0741",
                Some(contact - need),
                format!(
                    "NOT ATTACHED: the {what} ({role}) {how} — it needs at least {why}; a \
                     hairline joint feature breaks off its part before the joint comes apart"
                ),
                format!(
                    "fuse the {what} onto the body of its part over its {body} (or embed it \
                     deeper), so the interface carries the joint's load"
                ),
            )
        };
        let not_told = |backend: &mut _, why: String| {
            let most = crate::discharge::contact_at_most(backend, rest, a.feature);
            let most = most.filter(|most| *most < need * (1.0 - 1e-6)).ok_or(why)?;
            let how = format!(
                "touches the rest of its part over no more than {}mm²",
                num(most)
            );
            Ok(Err(too_small(most, how)))
        };
        if let Err(e) = crate::discharge::volume_of_solids_apart(backend, a.part) {
            return not_told(backend, e.to_string());
        }
        let af = backend.surface_area(a.feature).map_err(|e| e.to_string())?;
        let ar = backend.surface_area(rest).map_err(|e| e.to_string())?;
        let ap = backend.surface_area(a.part).map_err(|e| e.to_string())?;
        let contact = (af + ar - ap) / 2.0;
        let slack = 1e-6 * (af + ar + ap).max(1.0);
        if !(contact.is_finite() && contact >= -slack && contact <= af.min(ar) + slack) {
            return Err(format!(
                "the {what}'s contact area with the rest of its part measured inconsistently \
                 ({}mm²)",
                num(contact)
            ));
        }
        let contact = contact.max(0.0);
        let told = (contact, slack);
        match crate::discharge::contact_is_enough(backend, a.part, a.feature, told, need) {
            Err(why) => return not_told(backend, why),
            Ok(false) => {
                let how = if contact <= slack {
                    "shares NO face with the rest of its part (a gap, or contact only along an edge \
                     or at a point)"
                        .to_string()
                } else {
                    format!("touches the rest of its part over only {}mm²", num(contact))
                };
                return Ok(Err(too_small(contact, how)));
            }
            Ok(true) => {}
        }
        Ok(Ok((
            contact - need,
            format!(
                "the {what}'s part is one piece and the {what} is fused to the rest over {}mm² \
                 (≥ {why})",
                num(contact)
            ),
        )))
    })();
    match res {
        Ok(x) => x,
        Err(e) => Err(ProofLine::indeterminate(
            format!("attachment of the {what} to its part unmeasured: {e}"),
            String::new(),
        )),
    }
}

/// `DATUM_JOINT_PROFILE=1`: times on stderr.
fn profile(what: &str, t0: Stamp) {
    if profiling() {
        eprintln!("[joint-profile] {what}: {}", t0.report());
    }
}

fn profiling() -> bool {
    std::env::var("DATUM_JOINT_PROFILE").is_ok_and(|v| v == "1")
}

/// A box in the world around the two features.
fn joint_region(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let dm = &spec.dims;
    let half_y = dm.receiver_width / 2.0 + 2.0;
    let half_x = match spec.kind {
        JointKind::Ball => half_y,
        JointKind::Hinge => (dm.cheek_gap / 2.0 + dm.d + 2.0).max(half_y),
        JointKind::Tongue => (dm.length / 2.0 + 2.0).max(half_y),
    };
    let z0 = -dm.receiver_bottom - 1.0;
    let z1 = dm.mover_top + 1.0;
    let b = backend.box3(2.0 * half_x, 2.0 * half_y, z1 - z0).ok()?;
    let b = backend.translate(b, -half_x, -half_y, z0).ok()?;
    apply_transform(backend, b, w).ok()
}

const FIRST_LIFT_MM: f64 = 0.05;

struct Probe {
    /// In the joint frame.
    rot: [[f64; 3]; 3],
    words: String,
    /// In the world.
    axis: [f64; 3],
    /// The lift at which a retained feature must overlap the receiver.
    decisive: f64,
    /// Whether an overlap at the pose itself is looked for, too.
    check_rest: bool,
}

impl Probe {
    /// `false` proves nothing.
    fn mesh_blocks(
        &self,
        w: &Transform,
        s: &crate::collide::MeshInstance,
        m: &crate::collide::MeshInstance,
        step: f64,
    ) -> bool {
        use crate::collide::{judge_quick, proves_overlap, Quick, Verdict};
        // x ↦ R x + (o − R o)
        let mut pose = joint_turn(w, &self.rot);
        let turned = pose.apply(w.trans);
        pose.trans = std::array::from_fn(|k| w.trans[k] - turned[k]);
        let posed = m.moved(&pose);
        if self.check_rest
            && !matches!(
                judge_quick(&posed, s, crate::insertion::MOTION_CLEARANCE_ALLOWANCE, 1.0),
                Quick::Done(Verdict::Apart(_))
            )
        {
            return false;
        }
        let blocked_at = |lift: f64| {
            let lifted = posed.moved(&Transform {
                trans: self.axis.map(|a| a * lift),
                ..Transform::IDENTITY
            });
            proves_overlap(&lifted, s, crate::assembly_collision::PRESS_FIT_ALLOWANCE)
        };
        let swept = |part: f64| {
            let steps = (part * self.decisive - FIRST_LIFT_MM) / step;
            FIRST_LIFT_MM + step * steps.round().max(0.0)
        };
        [self.decisive, swept(0.5), swept(0.25), swept(0.75)]
            .into_iter()
            .any(blocked_at)
    }

    /// `Ok(false)`: the mover clears the receiver. `Err`: unmeasured.
    fn lift(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        w: &Transform,
        s: crate::geom::Handle,
        m: crate::geom::Handle,
        step: f64,
    ) -> Result<bool, String> {
        let Probe {
            rot,
            words,
            axis,
            decisive,
            check_rest,
        } = self;
        let posed = turn_in_joint(backend, m, w, rot).map_err(|e| e.to_string())?;
        if *check_rest {
            let v0 = backend.common_volume(posed, s).map_err(|e| e.to_string())?;
            if v0 > crate::insertion::MOTION_CLEARANCE_ALLOWANCE {
                return Err(format!("the parts already overlap at {words}"));
            }
        }
        let lifted = backend
            .translate(
                posed,
                axis[0] * decisive,
                axis[1] * decisive,
                axis[2] * decisive,
            )
            .map_err(|e| e.to_string())?;
        let v = backend
            .common_volume(lifted, s)
            .map_err(|e| e.to_string())?;
        if v > crate::assembly_collision::PRESS_FIT_ALLOWANCE {
            return Ok(true);
        }
        let sb = backend.measure_bbox(s).map_err(|e| e.to_string())?;
        let mb = backend.measure_bbox(posed).map_err(|e| e.to_string())?;
        let proj = |b: &crate::geom::BBox| -> (f64, f64) {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for &x in &[b.min[0], b.max[0]] {
                for &y in &[b.min[1], b.max[1]] {
                    for &z in &[b.min[2], b.max[2]] {
                        let p = x * axis[0] + y * axis[1] + z * axis[2];
                        lo = lo.min(p);
                        hi = hi.max(p);
                    }
                }
            }
            (lo, hi)
        };
        let travel = proj(&sb).1 - proj(&mb).0 + 1.0;
        let (hits, tainted) = crate::retention::lift_sweep(
            backend,
            posed,
            &mb,
            *axis,
            &[(0, s, sb)],
            FIRST_LIFT_MM,
            travel,
            step,
            true,
        );
        if !hits.is_empty() {
            return Ok(true);
        }
        if tainted {
            return Err(format!("a lift sample at {words} could not be measured"));
        }
        Ok(false)
    }
}

fn cross_check(backend: &mut impl crate::geom::GeometryBackend, joint: &PlacedJoint) -> ProofLine {
    let PlacedJoint { spec, proof, w, .. } = joint;
    let (s_h, m_h) = (joint.receiver, joint.mover);
    let step = (shell(&spec.sizing) / 2.0).clamp(0.05, CROSS_CHECK_STEP_MM);
    let decisive = spec.dims.lip_top.max(0.5);
    let mut probes: Vec<Probe> = probe_poses(spec)
        .into_iter()
        .enumerate()
        .map(|(i, (rot, words))| Probe {
            rot,
            words,
            axis: w.z_axis(),
            decisive,
            check_rest: i == 0,
        })
        .collect();
    let poses = probes.len();
    let lateral = spec.dims.cavity_d / 2.0 + spec.dims.d / 4.0;
    for i in -1i32..=1 {
        for j in -1i32..=1 {
            for k in -1i32..=1 {
                if (i, j, k) == (0, 0, 0) {
                    continue;
                }
                let l = ((i * i + j * j + k * k) as f64).sqrt();
                let u = [i as f64 / l, j as f64 / l, k as f64 / l];
                probes.push(Probe {
                    rot: ball_pose(0.0, 0.0, 0.0),
                    words: format!("the neutral pose, pulled toward ({i}, {j}, {k})"),
                    axis: w.apply_dir(u),
                    decisive: lateral,
                    check_rest: false,
                });
            }
        }
    }
    let meshes = joint
        .parts
        .as_ref()
        .and_then(|p| p.receiver.mesh.as_ref().zip(p.mover.mesh.as_ref()));
    let proven: Vec<bool> = {
        use rayon::prelude::*;
        probes
            .par_iter()
            .map(|probe| meshes.is_some_and(|(s, m)| probe.mesh_blocks(w, s, m, step)))
            .collect()
    };
    let mut clipped = None;
    let mut blocked = [0usize; 2];
    let mut unblocked: Option<String> = None;
    let mut unmeasured: Option<String> = None;
    for (i, (probe, proven)) in probes.into_iter().zip(proven).enumerate() {
        let res = if proven {
            Ok(true)
        } else {
            if profiling() {
                eprintln!("[joint-profile] cross-check in the kernel: {}", probe.words);
            }
            let clipped = *clipped.get_or_insert_with(|| {
                let region = joint_region(backend, spec, w)?;
                let sc = backend.intersect(s_h, region).ok()?;
                let mc = backend.intersect(m_h, region).ok()?;
                Some((sc, mc))
            });
            let mark = backend.arena_mark();
            let mut res = match clipped {
                Some((sc, mc)) => probe.lift(backend, w, sc, mc, step),
                None => Ok(false),
            };
            let _ = backend.arena_truncate(mark);
            if res != Ok(true) {
                res = probe.lift(backend, w, s_h, m_h, step);
                let _ = backend.arena_truncate(mark);
            }
            res
        };
        match res {
            Ok(true) => blocked[usize::from(i >= poses)] += 1,
            Ok(false) => {
                unblocked.get_or_insert(probe.words);
            }
            Err(e) => {
                unmeasured.get_or_insert(e);
            }
        }
    }
    let [blocked, directions] = blocked;
    let analytic_retained = proof.retained.status == Status::Pass;
    if let Some(pose) = unblocked {
        if analytic_retained {
            let (m, r) = spec.kind.feature_names();
            return ProofLine::fail(
                "E0735",
                None,
                format!(
                    "the kernel DISAGREES with the retention proof: at {pose} the real {m} pulls \
                     straight out of its {r} along the opening axis without touching it — \
                     something in the built geometry (a later `cut`, a missing lip) opens the \
                     joint"
                ),
                "do not cut or fuse over the joint features after placing them; keep the \
                 builder's socket / barrel intact around its opening"
                    .to_string(),
            );
        }
        return ProofLine::indeterminate(
            format!("straight extraction is NOT blocked at {pose} (the analytic proof failed too)"),
            String::new(),
        );
    }
    if let Some(e) = unmeasured {
        return ProofLine::indeterminate(format!("cross-check unmeasured: {e}"), String::new());
    }
    ProofLine::pass(
        None,
        format!(
            "extraction is blocked along the opening axis at all {blocked} probed operating \
             poses and in all {directions} directions at the neutral pose (agrees with the \
             retention proof)"
        ),
    )
}

/// `mesh`: of a body that contains `h`.
#[derive(Clone)]
struct Fixed {
    h: crate::geom::Handle,
    mesh: Option<crate::collide::MeshInstance>,
}

/// A connected region (in the twist frame) that holds a moving piece at every pose of the operating set.
trait Envelope {
    /// A lower bound of the distance of `p` from the region.
    fn distance(&self, p: [f64; 3]) -> f64;

    /// A point of the region.
    fn witness(&self) -> [f64; 3];

    fn solid(&self, backend: &mut impl crate::geom::GeometryBackend)
        -> Option<crate::geom::Handle>;

    /// `false` proves nothing. Every distance takes one of `looks`.
    fn clear_by_mesh(
        &self,
        frame: &Transform,
        mesh: &crate::collide::MeshInstance,
        looks: &Cell<usize>,
    ) -> bool {
        let local = frame.inverse();
        crate::collide::clear_of_region(mesh, KERNEL_CONTACT_MM, frame.apply(self.witness()), |p| {
            let Some(left) = looks.get().checked_sub(1) else {
                return f64::NAN;
            };
            looks.set(left);
            self.distance(local.apply(p))
        })
    }

    fn clear_by_kernel(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        frame: &Transform,
        fixed: crate::geom::Handle,
    ) -> bool {
        let mark = backend.arena_mark();
        let clear = self
            .solid(backend)
            .and_then(|solid| apply_transform(backend, solid, frame).ok())
            .and_then(|world| clear_of(backend, world, fixed));
        let _ = backend.arena_truncate(mark);
        clear.unwrap_or(false)
    }
}

const CAP_CHORDS: usize = 16;

/// The half-spaces `{x·n ≥ h}`, `n` in the tilt cone, within `reach` of the centre.
struct HalfspaceCap {
    h: f64,
    tilt: f64,
    reach: f64,
}

impl HalfspaceCap {
    /// `bb` in the joint frame.
    fn of(spec: &JointSpec, reach: f64, bb: &crate::geom::BBox) -> Option<HalfspaceCap> {
        let JointRange::Ball { tilt, .. } = spec.range else {
            return None;
        };
        let h = bb.min[2];
        (reach.is_finite() && h.is_finite() && h > 0.0).then_some(HalfspaceCap { h, tilt, reach })
    }
}

impl Envelope for HalfspaceCap {
    fn distance(&self, p: [f64; 3]) -> f64 {
        let r = p[0].hypot(p[1]).hypot(p[2]);
        let theta = p[0].hypot(p[1]).atan2(p[2]);
        let h = self.h * (self.tilt / (2 * CAP_CHORDS) as f64).cos();
        (h - r * (theta - self.tilt).max(0.0).cos()).max(r - self.reach)
    }

    fn witness(&self) -> [f64; 3] {
        [0.0, 0.0, (self.h + self.reach) / 2.0]
    }

    fn solid(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Option<crate::geom::Handle> {
        let (h, tilt) = (self.h, self.tilt);
        let big = self.reach + 1.0;
        let (st, ct) = tilt.sin_cos();
        let mut pts: Vec<(f64, f64)> = vec![(0.0, h)];
        for i in 1..=CAP_CHORDS {
            let a = tilt * i as f64 / CAP_CHORDS as f64;
            pts.push((h * a.sin(), h * a.cos()));
        }
        if st > 1e-12 {
            let z_at_big = (h - big * st) / ct;
            if z_at_big >= -big {
                pts.push((big, z_at_big));
                pts.push((big, big));
            } else {
                let r_at = (h + big * ct) / st;
                pts.push((r_at, -big));
                pts.push((big, -big));
                pts.push((big, big));
            }
        } else {
            pts.push((big, h));
            pts.push((big, big));
        }
        pts.push((0.0, big));
        let face = backend.profile(&pts).ok()?;
        let solid = backend
            .revolve_profile(face, crate::geom::ProfileAxis::Y, std::f64::consts::TAU)
            .ok()?;
        let ball = backend.sphere(2.0 * self.reach).ok()?;
        backend.intersect(solid, ball).ok()
    }
}

/// By more than [`KERNEL_CONTACT_MM`]; `None`: unmeasured.
fn clear_of(
    backend: &mut impl crate::geom::GeometryBackend,
    a: crate::geom::Handle,
    b: crate::geom::Handle,
) -> Option<bool> {
    backend.separation_exceeds(a, b, KERNEL_CONTACT_MM).ok()
}

/// In the world; its `+Z` is the axis of the twist (a ball's joint `Z`, a hinge's joint `X`).
fn twist_frame(spec: &JointSpec, w: &Transform) -> Transform {
    match spec.kind {
        JointKind::Ball | JointKind::Tongue => *w,
        JointKind::Hinge => {
            let q = Transform::rotation(0.0, 1.0, 0.0, std::f64::consts::FRAC_PI_2)
                .unwrap_or(Transform::IDENTITY);
            w.compose(&q)
        }
    }
}

/// Of the exact curves and surfaces, larger by [`TIGHT_BOX_INFLATE_MM`].
fn tight_box(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
) -> Option<crate::geom::BBox> {
    let b = backend.measure_bbox_tight(h).ok()?;
    let e = TIGHT_BOX_INFLATE_MM;
    Some(crate::geom::BBox {
        min: [b.min[0] - e, b.min[1] - e, b.min[2] - e],
        max: [b.max[0] + e, b.max[1] + e, b.max[2] + e],
    })
}

pub const TIGHT_BOX_INFLATE_MM: f64 = 0.01;

/// Between two radii, elevations and azimuths about the twist axis.
struct SweptSector {
    r_in: f64,
    r_out: f64,
    el_lo: f64,
    el_hi: f64,
    /// From `start` over `span`; a full turn or more is all of them.
    start: f64,
    span: f64,
}

impl SweptSector {
    /// `bb` in the twist frame.
    fn of(spec: &JointSpec, [r_lo, r_hi]: [f64; 2], bb: &crate::geom::BBox) -> SweptSector {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let (t0, t1, sigma) = match spec.range {
            JointRange::Ball { tilt, twist } => {
                let tw = twist.min(PI);
                (-tw, tw, tilt)
            }
            JointRange::Hinge { lo, hi } => (lo, hi, 0.0),
        };
        let near = (0..3)
            .map(|k| {
                let d = bb.min[k].max(0.0).max(-bb.max[k]);
                d * d
            })
            .sum::<f64>()
            .sqrt();
        let mut far: f64 = 0.0;
        for &x in &[bb.min[0], bb.max[0]] {
            for &y in &[bb.min[1], bb.max[1]] {
                for &z in &[bb.min[2], bb.max[2]] {
                    far = far.max((x * x + y * y + z * z).sqrt());
                }
            }
        }
        let rho_min = {
            let dx = bb.min[0].max(0.0).max(-bb.max[0]);
            let dy = bb.min[1].max(0.0).max(-bb.max[1]);
            (dx * dx + dy * dy).sqrt()
        };
        let near = near.max(r_lo);
        let far = far.min(r_hi);
        let rho_max = [
            bb.min[0].abs().max(bb.max[0].abs()),
            bb.min[1].abs().max(bb.max[1].abs()),
        ];
        let rho_max = rho_max[0].hypot(rho_max[1]);
        let e_hi = if bb.max[2] >= 0.0 {
            bb.max[2].atan2(rho_min)
        } else {
            bb.max[2].atan2(rho_max)
        };
        let e_lo = if bb.min[2] <= 0.0 {
            bb.min[2].atan2(rho_min)
        } else {
            bb.min[2].atan2(rho_max)
        };
        let full_az = rho_min <= 1e-9;
        let (mut az0, mut az1) = (0.0_f64, TAU);
        if !full_az {
            let cx = (bb.min[0] + bb.max[0]) / 2.0;
            let cy = (bb.min[1] + bb.max[1]) / 2.0;
            let c = cy.atan2(cx);
            let (mut lo_d, mut hi_d) = (0.0_f64, 0.0_f64);
            for &x in &[bb.min[0], bb.max[0]] {
                for &y in &[bb.min[1], bb.max[1]] {
                    let mut d = y.atan2(x) - c;
                    while d > PI {
                        d -= TAU;
                    }
                    while d < -PI {
                        d += TAU;
                    }
                    lo_d = lo_d.min(d);
                    hi_d = hi_d.max(d);
                }
            }
            az0 = c + lo_d;
            az1 = c + hi_d;
        }
        let e_abs = e_lo.abs().max(e_hi.abs());
        let delta = if sigma <= 0.0 {
            0.0
        } else if sigma < FRAC_PI_2 - e_abs {
            (sigma.sin() / e_abs.cos()).min(1.0).asin()
        } else {
            PI
        };
        let span = if full_az {
            TAU
        } else {
            (az1 - az0) + (t1 - t0) + 2.0 * delta
        };
        let start = az0 + t0 - delta;
        let el_lo = (e_lo - sigma).max(-FRAC_PI_2);
        let el_hi = (e_hi + sigma).min(FRAC_PI_2);
        SweptSector {
            r_in: (near - 0.01).max(0.0),
            r_out: far + 0.01,
            el_lo,
            el_hi,
            start,
            span,
        }
    }
}

impl Envelope for SweptSector {
    fn distance(&self, p: [f64; 3]) -> f64 {
        use std::f64::consts::{FRAC_PI_2, TAU};
        // Of a point `r` from the edge of a region that it is outside of by the angle `off`.
        let past = |r: f64, off: f64| r * off.clamp(0.0, FRAC_PI_2).sin();
        let rho = p[0].hypot(p[1]);
        let r = rho.hypot(p[2]);
        let el = p[2].atan2(rho);
        let shell = (self.r_in - r).max(r - self.r_out);
        let cones = past(r, self.el_lo - el).max(past(r, el - self.el_hi));
        let wedge = if self.span >= TAU - 1e-9 {
            0.0
        } else {
            let after = (p[1].atan2(p[0]) - self.start).rem_euclid(TAU) - self.span;
            past(rho, after.min(TAU - self.span - after))
        };
        shell.max(cones).max(wedge)
    }

    fn witness(&self) -> [f64; 3] {
        let r = (self.r_in + self.r_out) / 2.0;
        let el = (self.el_lo + self.el_hi) / 2.0;
        let az = self.start + self.span / 2.0;
        [
            r * el.cos() * az.cos(),
            r * el.cos() * az.sin(),
            r * el.sin(),
        ]
    }

    fn solid(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Option<crate::geom::Handle> {
        use std::f64::consts::TAU;
        let SweptSector {
            r_in,
            r_out,
            el_lo,
            el_hi,
            start,
            span,
        } = *self;
        let fan = 2.0 * r_out;
        let el_mid = (el_lo + el_hi) / 2.0;
        let mut pts: Vec<(f64, f64)> = vec![(0.0, 0.0)];
        for e in [el_lo, el_mid, el_hi] {
            pts.push(((fan * e.cos()).max(0.0), fan * e.sin()));
        }
        pts.dedup_by(|p, q| (p.0 - q.0).abs() < 1e-9 && (p.1 - q.1).abs() < 1e-9);
        if pts.len() == 4 && pts[1].0 < 1e-9 && pts[3].0 < 1e-9 {
            pts.remove(0);
        }
        if pts.len() < 3 || el_hi - el_lo < 1e-6 {
            return None;
        }
        let face = backend.profile(&pts).ok()?;
        let wedge = if span >= TAU - 1e-9 {
            backend
                .revolve_profile(face, crate::geom::ProfileAxis::Y, TAU)
                .ok()?
        } else {
            let sec = backend
                .revolve_profile(face, crate::geom::ProfileAxis::Y, span)
                .ok()?;
            if start.abs() < 1e-12 {
                sec
            } else {
                backend.rotate(sec, 0.0, 0.0, 1.0, start).ok()?
            }
        };
        let outer = backend.sphere(2.0 * r_out).ok()?;
        let shell = if r_in > 1e-6 {
            let inner = backend.sphere(2.0 * r_in).ok()?;
            backend.cut(outer, inner).ok()?
        } else {
            outer
        };
        backend.intersect(shell, wedge).ok()
    }
}

/// Clear of a body when one of them is.
struct Swept {
    cap: Option<HalfspaceCap>,
    sector: SweptSector,
}

impl Swept {
    /// `bb` in the twist frame; `r`: the radii from the centre.
    fn of(spec: &JointSpec, r: [f64; 2], bb: &crate::geom::BBox) -> Swept {
        Swept {
            cap: HalfspaceCap::of(spec, r[1], bb),
            sector: SweptSector::of(spec, r, bb),
        }
    }

    fn clear_by_mesh(
        &self,
        frame: &Transform,
        mesh: &crate::collide::MeshInstance,
        looks: &Cell<usize>,
    ) -> bool {
        (self.cap.as_ref()).is_some_and(|c| c.clear_by_mesh(frame, mesh, looks))
            || self.sector.clear_by_mesh(frame, mesh, looks)
    }

    fn clear_by_kernel(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        frame: &Transform,
        fixed: crate::geom::Handle,
    ) -> bool {
        (self.cap.as_ref()).is_some_and(|c| c.clear_by_kernel(backend, frame, fixed))
            || self.sector.clear_by_kernel(backend, frame, fixed)
    }

    fn note(&self, what: &str, clear: bool, by_mesh: bool) {
        if profiling() {
            eprintln!(
                "[joint-profile] {what}: r [{:.2}, {:.2}] el [{:.1}, {:.1}] span {:.1} -> clear {clear} (by the mesh: {by_mesh})",
                self.sector.r_in,
                self.sector.r_out,
                self.sector.el_lo.to_degrees(),
                self.sector.el_hi.to_degrees(),
                self.sector.span.to_degrees(),
            );
        }
    }
}

/// `frame`: the joint's twist frame.
fn piece_clear(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    frame: &Transform,
    piece: &Piece,
    fixed: &Fixed,
) -> bool {
    let mark = backend.arena_mark();
    let bb = apply_transform(backend, piece.h, &frame.inverse())
        .ok()
        .and_then(|local| tight_box(backend, local));
    let _ = backend.arena_truncate(mark);
    let Some(bb) = bb else { return false };
    let swept = Swept::of(spec, [piece.r_lo, piece.r_hi], &bb);
    let looks = Cell::new(usize::MAX);
    let by_mesh =
        (fixed.mesh.as_ref()).is_some_and(|mesh| swept.clear_by_mesh(frame, mesh, &looks));
    let clear = by_mesh || swept.clear_by_kernel(backend, frame, fixed.h);
    swept.note("swept box", clear, by_mesh);
    clear
}

/// What the mover's feature can reach over the operating set.
fn feature_swept_region(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    f_m: crate::geom::Handle,
    reach: f64,
) -> Option<crate::geom::Handle> {
    let ball = backend.sphere(2.0 * (reach + 0.01)).ok()?;
    let big = reach + 1.0;
    let cut_box = match spec.kind {
        JointKind::Ball => {
            let r = spec.dims.d / 2.0 + 0.01;
            let b = backend.box3(2.0 * big, 2.0 * big, big + r).ok()?;
            backend.translate(b, -big, -big, -r).ok()?
        }
        JointKind::Hinge => {
            let local = apply_transform(backend, f_m, &w.inverse()).ok()?;
            let bb = tight_box(backend, local)?;
            let b = backend
                .box3(bb.max[0] - bb.min[0] + 0.02, 2.0 * big, 2.0 * big)
                .ok()?;
            backend.translate(b, bb.min[0] - 0.01, -big, -big).ok()?
        }
        JointKind::Tongue => {
            let b = backend.box3(2.0 * big, 2.0 * big, 2.0 * big).ok()?;
            backend.translate(b, -big, -big, -big).ok()?
        }
    };
    let region = backend.intersect(ball, cut_box).ok()?;
    apply_transform(backend, region, w).ok()
}

/// Its material is between the radii `r_lo` and `r_hi` from the joint's centre.
#[derive(Clone, Copy, Debug)]
struct Piece {
    h: crate::geom::Handle,
    r_lo: f64,
    r_hi: f64,
}

/// `0`, `r1`, then steps to past `reach`.
fn shell_radii(reach: f64, r1: f64) -> Vec<f64> {
    let mut bounds = vec![0.0];
    if reach > r1 * 1.25 {
        let w = ((reach - r1) / 4.0).max(5.0);
        bounds.push(r1);
        while bounds.last().copied().unwrap_or(reach) < reach {
            let next = bounds.last().copied().unwrap_or(reach) + w;
            bounds.push(next.min(reach + 0.01));
        }
    } else {
        bounds.push(reach + 0.01);
    }
    bounds
}

/// The whole body where it cannot be split. Without the pieces in `proven` (their radii, and whether it is the half at
/// `z ≥ 0` of `frame`); how many those are comes second.
fn body_pieces(
    backend: &mut impl crate::geom::GeometryBackend,
    body: crate::geom::Handle,
    frame: &Transform,
    r1: f64,
    proven: impl Fn([f64; 2], bool) -> bool,
) -> (Vec<Piece>, usize) {
    let o = frame.trans;
    let Ok(bb) = backend.measure_bbox(body) else {
        let whole = Piece {
            h: body,
            r_lo: 0.0,
            r_hi: f64::INFINITY,
        };
        return (vec![whole], 0);
    };
    let reach = reach_from(o, &bb);
    let whole = vec![Piece {
        h: body,
        r_lo: 0.0,
        r_hi: reach,
    }];
    let bounds = shell_radii(reach, r1);
    let mut left_out = 0;
    let split = (|| -> Option<Vec<Piece>> {
        let big = reach + 1.0;
        let mut halves = Vec::new();
        for z0 in [0.0, -big] {
            let hb = backend.box3(2.0 * big, 2.0 * big, big).ok()?;
            let hb = backend.translate(hb, -big, -big, z0).ok()?;
            halves.push(apply_transform(backend, hb, frame).ok()?);
        }
        let mut out = Vec::new();
        for k in 0..bounds.len() - 1 {
            let (a, b) = (bounds[k], bounds[k + 1]);
            let open = [true, false].map(|upper| !proven([a, b], upper));
            left_out += open.iter().filter(|&&open| !open).count();
            if open == [false; 2] {
                continue;
            }
            let outer = backend.sphere(2.0 * b).ok()?;
            let outer = backend.translate(outer, o[0], o[1], o[2]).ok()?;
            if backend.common_volume(body, outer).ok()? <= 1e-9 {
                continue;
            }
            let mut shell = backend.intersect(body, outer).ok()?;
            if a > 0.0 {
                let inner = backend.sphere(2.0 * a).ok()?;
                let inner = backend.translate(inner, o[0], o[1], o[2]).ok()?;
                let in_v = backend.common_volume(shell, inner).ok()?;
                if nothing_outside(backend, shell, in_v, 1e-9).ok()? {
                    continue;
                }
                if in_v > 1e-9 {
                    shell = backend.cut(shell, inner).ok()?;
                }
            }
            for (&half, _) in halves.iter().zip(open).filter(|(_, open)| *open) {
                if backend.common_volume(shell, half).ok()? <= 1e-9 {
                    continue;
                }
                let h = backend.intersect(shell, half).ok()?;
                out.push(Piece {
                    h,
                    r_lo: a,
                    r_hi: b,
                });
            }
        }
        Some(out)
    })();
    match split {
        Some(p) if !p.is_empty() || left_out > 0 => (p, left_out),
        _ => (whole, 0),
    }
}

pub const ENVELOPE_SPLIT_DEPTH: usize = 3;

/// (axis, place); `None`: too small.
fn halving_plane(bb: &crate::geom::BBox) -> Option<(usize, f64)> {
    let ext = [0, 1, 2].map(|k| bb.max[k] - bb.min[k]);
    let k = (0..3).fold(0, |best, i| if ext[i] > ext[best] { i } else { best });
    (ext[k] >= 0.5).then(|| (k, (bb.min[k] + bb.max[k]) / 2.0))
}

/// `None`: the kernel failed.
fn halve_piece(
    backend: &mut impl crate::geom::GeometryBackend,
    frame: &Transform,
    piece: Piece,
) -> Option<Vec<Piece>> {
    let local = apply_transform(backend, piece.h, &frame.inverse()).ok()?;
    let bb = backend.measure_bbox(local).ok()?;
    let (k, mid) = halving_plane(&bb)?;
    let mut out = Vec::new();
    for (lo, hi) in [(bb.min[k] - 1.0, mid), (mid, bb.max[k] + 1.0)] {
        let mut mn = [bb.min[0] - 1.0, bb.min[1] - 1.0, bb.min[2] - 1.0];
        let mut mx = [bb.max[0] + 1.0, bb.max[1] + 1.0, bb.max[2] + 1.0];
        mn[k] = lo;
        mx[k] = hi;
        let b = backend
            .box3(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2])
            .ok()?;
        let b = backend.translate(b, mn[0], mn[1], mn[2]).ok()?;
        let b = apply_transform(backend, b, frame).ok()?;
        if backend.common_volume(piece.h, b).ok()? <= 1e-9 {
            continue;
        }
        let h = backend.intersect(piece.h, b).ok()?;
        out.push(Piece { h, ..piece });
    }
    Some(out)
}

/// How many pieces are clear, and those that were not shown to be.
#[allow(clippy::too_many_arguments)]
fn envelope_clear(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    frame: &Transform,
    piece: Piece,
    fixed: &Fixed,
    what: &'static str,
) -> (usize, Vec<Pending>) {
    let mut cleared = 0usize;
    let mut left = Vec::new();
    let mut queue = vec![(piece, 0)];
    while let Some((piece, depth)) = queue.pop() {
        if piece_clear(backend, spec, frame, &piece, fixed) {
            cleared += 1;
        } else if depth < ENVELOPE_SPLIT_DEPTH {
            match halve_piece(backend, frame, piece) {
                Some(parts) => {
                    for p in parts.into_iter().rev() {
                        queue.push((p, depth + 1));
                    }
                }
                None => left.push(Pending::piece(piece, fixed.h, what)),
            }
        } else {
            if profiling() {
                eprintln!(
                    "[joint-profile] pending piece of {what} r [{:.2}, {:.2}]",
                    piece.r_lo, piece.r_hi
                );
            }
            left.push(Pending::piece(piece, fixed.h, what));
        }
    }
    (cleared, left)
}

#[allow(clippy::too_many_arguments)]
fn free_bodies(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    fixed: &JointPart,
    mover: &JointPart,
    feature_exempt: Option<crate::geom::Handle>,
    feature_hull: Option<crate::geom::Handle>,
) -> ProofLine {
    let o = w.trans;
    let (s_h, f_m) = (fixed.part, mover.feature);
    let fixed_body = |h| Fixed {
        h,
        mesh: fixed.mesh.clone(),
    };
    let unmeasured =
        |e: String| ProofLine::indeterminate(format!("free motion unmeasured: {e}"), String::new());
    let t_rest = Stamp::now();
    let (m_rest, s_rest) = match (&mover.rest, &fixed.rest) {
        (Ok(m), Ok(s)) => (*m, *s),
        (Err(e), _) | (_, Err(e)) => return unmeasured(e.clone()),
    };
    let r1 = (spec.dims.receiver_width / 2.0).max(spec.dims.mover_top) + 2.0;
    let mut pending: Vec<Pending> = Vec::new();
    let mut enveloped = 0usize;
    if let Some(mr) = m_rest {
        let frame = twist_frame(spec, w);
        let t_s = Stamp::now();
        let by_surface = (mover.rest_mesh.as_ref())
            .zip(fixed.mesh.as_ref())
            .and_then(|(body, fixed)| SurfaceProof::of(spec, w, &frame, body, fixed));
        let open = [Side::Below, Side::Above]
            .map(|side| !(by_surface.as_ref()).is_some_and(|s| s.side_clear(side, r1)));
        enveloped += open.iter().filter(|&&open| !open).count();
        profile(&format!("  surface (below, above left: {open:?})"), t_s);
        let t_p = Stamp::now();
        let sides = if open == [false; 2] {
            Vec::new()
        } else {
            match split_at_height(backend, spec, w, mr, open) {
                Some([below, above]) => vec![
                    (Side::Below, below, Some(s_h)),
                    (Side::Above, above, s_rest),
                ],
                None => vec![(Side::Both, Some(mr), Some(s_h))],
            }
        };
        let mut pieces: Vec<(Piece, crate::geom::Handle)> = Vec::new();
        for (side, body, against) in sides {
            let Some(body) = body else { continue };
            let Some(against) = against else {
                enveloped += 1;
                continue;
            };
            let (left, proven) = body_pieces(backend, body, &frame, r1, |r, upper| {
                by_surface.as_ref().is_some_and(|s| s.clear(side, r, upper))
            });
            enveloped += proven;
            pieces.extend(left.into_iter().map(|p| (p, against)));
        }
        profile("  body pieces", t_p);
        for (piece, against) in pieces {
            let (n, left) = envelope_clear(
                backend,
                spec,
                &frame,
                piece,
                &fixed_body(against),
                "the moving part's body",
            );
            enveloped += n;
            pending.extend(left);
        }
    }
    profile("  envelopes", t_rest);
    let t_r = Stamp::now();
    let s_rest = match (s_rest, feature_exempt) {
        (Some(sr), Some(x)) => match part_rest(backend, sr, x) {
            Ok(r) => r,
            Err(_) => Some(sr),
        },
        (sr, _) => sr,
    };
    if let Some(sr) = s_rest {
        let fm_reach = backend
            .measure_bbox(f_m)
            .map(|b| reach_from(o, &b))
            .unwrap_or(f64::INFINITY);
        let reach_clear = fm_reach.is_finite()
            && (|| -> Option<bool> {
                let ball = backend.sphere(2.0 * fm_reach).ok()?;
                let ball = backend.translate(ball, o[0], o[1], o[2]).ok()?;
                clear_of(backend, ball, sr)
            })()
            .unwrap_or(false);
        let swept_clear = reach_clear
            || fm_reach.is_finite()
                && feature_swept_region(backend, spec, w, f_m, fm_reach)
                    .and_then(|region| clear_of(backend, region, sr))
                    .unwrap_or(false);
        let clear = swept_clear
            || matches!(spec.kind, JointKind::Ball)
                && apply_transform(backend, sr, &w.inverse())
                    .ok()
                    .and_then(|l| tight_box(backend, l))
                    .is_some_and(|b| b.max[2] < -(spec.dims.d / 2.0) - KERNEL_CONTACT_MM);
        if clear {
            enveloped += 1;
        } else {
            if profiling() {
                let local = apply_transform(backend, sr, &w.inverse()).ok();
                let bb = local.and_then(|l| backend.measure_bbox_tight(l).ok());
                eprintln!("[joint-profile] pending receiver side (feature reach {fm_reach:.2}) rest-local {bb:?}");
            }
            let frame = twist_frame(spec, w);
            let r1 = (spec.dims.d / 2.0).max(1.0) + 0.01;
            for piece in body_pieces(backend, f_m, &frame, r1, |_, _| false).0 {
                let (n, left) = envelope_clear(
                    backend,
                    spec,
                    &frame,
                    piece,
                    &fixed_body(sr),
                    "the moving part's joint feature",
                );
                enveloped += n;
                pending.extend(left);
            }
        }
    }
    profile("  receiver side", t_r);
    if pending.is_empty() {
        return ProofLine::pass(
            None,
            if enveloped > 0 {
                format!(
                    "the parts' bodies stay clear over the whole operating set ({}): each piece \
                     lies outside the other part's reach (kernel-checked swept envelopes)",
                    spec.range.describe()
                )
            } else {
                "nothing besides the joint features to collide".into()
            },
        );
    }
    let (lo, hi, radius): ([f64; 3], [f64; 3], PoseRadius) = match spec.range {
        JointRange::Ball { tilt, twist } => {
            let tw = twist.min(std::f64::consts::PI);
            (
                [0.0, 0.0, -tw],
                [tilt, std::f64::consts::TAU, tw],
                ball_pose_radius,
            )
        }
        JointRange::Hinge { lo, hi } => ([lo, 0.0, 0.0], [hi, 0.0, 0.0], |h, _| h[0]),
    };
    let pose_of = |p: &[f64; 3]| -> [[f64; 3]; 3] {
        match spec.range {
            JointRange::Ball { .. } => ball_pose(p[0], p[1], p[2]),
            JointRange::Hinge { .. } => {
                Transform::rotation(1.0, 0.0, 0.0, p[0])
                    .unwrap_or(Transform::IDENTITY)
                    .rot
            }
        }
    };
    let words = |p: &[f64; 3]| -> String {
        match spec.kind {
            JointKind::Ball | JointKind::Tongue => format!(
                "tilt {}° toward {}°, twist {}°",
                deg(p[0]),
                deg(p[1]),
                deg(p[2])
            ),
            JointKind::Hinge => format!("angle {}°", deg(p[0])),
        }
    };
    let mark = backend.arena_mark();
    let mut error: Option<String> = None;
    let mut worst_pass = f64::INFINITY;
    let mut undecided: Option<(f64, usize, &Pending)> = None;
    let mut touch: Option<([f64; 3], f64)> = None;
    let is_ball = matches!(spec.range, JointRange::Ball { .. });
    let hull_set = match (feature_hull, is_ball) {
        (Some(h), true) => Some((h, s_rest)),
        _ => None,
    };
    for pd in &pending {
        let rho_z = if is_ball {
            axis_distance(backend, pd.moving, w)
                .unwrap_or(pd.reach)
                .min(pd.reach)
        } else {
            pd.reach
        };
        let reach = pd.reach;
        let mut collision: Option<([f64; 3], f64)> = None;
        let mut certify = |fixed: crate::geom::Handle,
                           lo: [f64; 3],
                           hi: [f64; 3],
                           two: bool,
                           collision: &mut Option<([f64; 3], f64)>,
                           error: &mut Option<String>|
         -> Certified {
            certify_min_focused(
                lo,
                hi,
                KERNEL_CONTACT_MM,
                |_, bound, v| v - bound,
                |h, c| {
                    if two {
                        reach * h[0] + rho_z * h[1]
                    } else if is_ball {
                        let phi_max = c[0] + h[0];
                        reach * (h[0] + phi_max * h[1]) + rho_z * h[2]
                    } else {
                        reach * radius(h, c)
                    }
                },
                |p| {
                    let r = if two {
                        ball_pose(p[0], 0.0, p[1])
                    } else {
                        pose_of(p)
                    };
                    let v = (|| -> Result<f64, String> {
                        let posed =
                            turn_in_joint(backend, pd.moving, w, &r).map_err(|e| e.to_string())?;
                        let d = backend
                            .separation(posed, fixed)
                            .map_err(|e| e.to_string())?;
                        if d < KERNEL_CONTACT_MM {
                            let v = backend
                                .common_volume(posed, fixed)
                                .map_err(|e| e.to_string())?;
                            if v > crate::insertion::MOTION_CLEARANCE_ALLOWANCE {
                                collision.get_or_insert((*p, v));
                            }
                        }
                        Ok(d)
                    })();
                    let _ = backend.arena_truncate(mark);
                    match v {
                        Ok(d) => d,
                        Err(e) => {
                            error.get_or_insert(e);
                            f64::NAN
                        }
                    }
                },
                KERNEL_FREE_BUDGET,
            )
        };
        let via_hull = match (hull_set, pd.fixed == s_h) {
            (Some((hull, rest)), true) => {
                let (tilt_hi, _) = match spec.range {
                    JointRange::Ball { tilt, twist } => (tilt, twist),
                    JointRange::Hinge { .. } => (0.0, 0.0),
                };
                let mut ghost = None;
                let mut herr = None;
                let c_hull = certify(
                    hull,
                    [0.0, 0.0, 0.0],
                    [tilt_hi, std::f64::consts::TAU, 0.0],
                    true,
                    &mut ghost,
                    &mut herr,
                );
                match (c_hull, herr) {
                    (Certified::Pass { worst: wh, .. }, None) => match rest {
                        None => Some(Certified::Pass {
                            lower_bound: wh,
                            worst: wh,
                            at: [0.0; 3],
                        }),
                        Some(rest) => {
                            let c_rest = certify(rest, lo, hi, false, &mut collision, &mut error);
                            match c_rest {
                                Certified::Pass { worst: wr, .. } => Some(Certified::Pass {
                                    lower_bound: wh.min(wr),
                                    worst: wh.min(wr),
                                    at: [0.0; 3],
                                }),
                                other => Some(other),
                            }
                        }
                    },
                    _ => None,
                }
            }
            _ => None,
        };
        let cert = match via_hull {
            Some(c @ Certified::Pass { .. }) => c,
            Some(c @ Certified::Fail { .. }) if collision.is_some() => c,
            _ => certify(pd.fixed, lo, hi, false, &mut collision, &mut error),
        };
        match cert {
            Certified::Pass { worst, .. } => worst_pass = worst_pass.min(worst),
            Certified::Fail { at, value } => match collision {
                Some((p, v)) => {
                    return ProofLine::fail(
                        "E0734",
                        Some(-v),
                        format!(
                            "NOT FREE: at {} {} collides with the other part ({}mm³ overlap) \
                             inside the operating range ({})",
                            words(&p),
                            pd.what,
                            num(v),
                            spec.range.describe()
                        ),
                        "give the parts more room around the joint (move the bodies away from \
                         the joint centre) or reduce the operating range"
                            .to_string(),
                    );
                }
                None => {
                    touch.get_or_insert((at, value));
                }
            },
            Certified::Indeterminate { worst, evaluated } => {
                if undecided.is_none_or(|u| worst < u.0) {
                    undecided = Some((worst, evaluated, pd));
                }
            }
        }
    }
    if let Some(e) = error {
        return unmeasured(e);
    }
    if let Some((at, value)) = touch {
        return ProofLine::indeterminate(
            format!(
                "a body touches the other part at {} ({}mm apart) — contact is not a proven \
                 clearance",
                words(&at),
                num(value)
            ),
            "leave a clearance around the joint".to_string(),
        );
    }
    if let Some((worst, evaluated, pd)) = undecided {
        return ProofLine::indeterminate(
            format!(
                "the free motion of {} ({}–{}mm from the joint centre) could not be certified \
                 within {evaluated} poses (closest approach {}mm)",
                pd.what,
                num(pd.r_lo),
                num(pd.reach),
                num(worst)
            ),
            "leave more clearance around the joint or narrow the operating range".to_string(),
        );
    }
    ProofLine::pass(
        Some(worst_pass),
        format!(
            "the parts' bodies keep a clearance over the whole operating set ({}; closest \
             sampled {}mm; certified by kernel distances)",
            spec.range.describe(),
            num(worst_pass)
        ),
    )
}

/// Upper bound of the distance of `h` from the `Z` axis of `w`.
fn axis_distance(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    w: &Transform,
) -> Option<f64> {
    let local = apply_transform(backend, h, &w.inverse()).ok()?;
    let b = tight_box(backend, local)?;
    let x = b.min[0].abs().max(b.max[0].abs());
    let y = b.min[1].abs().max(b.max[1].abs());
    Some(x.hypot(y))
}

/// In the world; it contains the locked collar.
fn collar_hull(
    backend: &mut impl crate::geom::GeometryBackend,
    ld: &crate::joint_lock::LockDims,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let e = 0.01;
    let z0 = ld.z_collar_bottom - e;
    let z1 = ld.z_collar[2] + e;
    let outer = backend.cylinder(2.0 * (ld.r_outer + e), z1 - z0).ok()?;
    let inner = backend
        .cylinder(2.0 * (ld.r_bore - e).max(1e-3), z1 - z0 + 2.0)
        .ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let tube = backend.cut(outer, inner).ok()?;
    let tube = backend.translate(tube, 0.0, 0.0, z0).ok()?;
    apply_transform(backend, tube, w).ok()
}

struct Pending {
    moving: crate::geom::Handle,
    fixed: crate::geom::Handle,
    /// From the joint's centre.
    reach: f64,
    r_lo: f64,
    what: &'static str,
}

impl Pending {
    fn piece(piece: Piece, fixed: crate::geom::Handle, what: &'static str) -> Pending {
        Pending {
            moving: piece.h,
            fixed,
            reach: piece.r_hi,
            r_lo: piece.r_lo,
            what,
        }
    }
}

/// No point of the mover above this `z` (joint frame, neutral pose) meets the receiver's feature at any pose.
pub fn receiver_clear_height(spec: &JointSpec) -> f64 {
    let dm = &spec.dims;
    if let (Some(ts), JointRange::Ball { tilt, .. }) = (spec.tongue(), spec.range) {
        let r = ts.dims.half_x.hypot(ts.dims.half_y);
        return r * tilt.sin();
    }
    let r = dm.receiver_width / 2.0;
    let top = spec
        .lock()
        .map_or(dm.lip_top, |l| dm.lip_top.max(l.dims.z_collar[2]));
    match spec.range {
        JointRange::Ball { tilt, .. } => {
            let th = tilt.min(r.atan2(top));
            top * th.cos() + r * th.sin()
        }
        JointRange::Hinge { lo, hi } => {
            let support = |a: f64| -> f64 {
                let (s, c) = a.sin_cos();
                let z = if c >= 0.0 {
                    dm.lip_top * c
                } else {
                    -dm.receiver_bottom * c
                };
                r * s.abs() + z
            };
            let n = 2048usize;
            let step = (hi - lo) / n as f64;
            let lip = r.hypot(dm.lip_top.max(dm.receiver_bottom));
            (0..=n)
                .map(|k| support(lo + step * k as f64))
                .fold(f64::NEG_INFINITY, f64::max)
                + lip * step.abs() / 2.0
        }
    }
}

fn clear_plane(spec: &JointSpec) -> Option<f64> {
    let h0 = receiver_clear_height(spec) + 2.0 * KERNEL_CONTACT_MM;
    h0.is_finite().then_some(h0)
}

/// (below, above), each `None` when it is empty or not `wanted`. `None`: the kernel failed.
fn split_at_height(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    body: crate::geom::Handle,
    wanted: [bool; 2],
) -> Option<[Option<crate::geom::Handle>; 2]> {
    let h0 = clear_plane(spec)?;
    let bb = backend.measure_bbox(body).ok()?;
    let big = reach_from(w.trans, &bb) + h0.abs() + 1.0;
    let half = backend.box3(2.0 * big, 2.0 * big, big).ok()?;
    let half = backend.translate(half, -big, -big, h0).ok()?;
    let half = apply_transform(backend, half, w).ok()?;
    let c = backend.common_volume(body, half).ok()?;
    let above = if wanted[1] && c > 1e-9 {
        Some(backend.intersect(body, half).ok()?)
    } else {
        None
    };
    let below = if wanted[0] && !nothing_outside(backend, body, c, 1e-9).ok()? {
        Some(backend.cut(body, half).ok()?)
    } else {
        None
    };
    Some([below, above])
}

/// [`certify_min`] with the least certain box first: a counterexample comes sooner.
pub fn certify_min_focused(
    lo: [f64; 3],
    hi: [f64; 3],
    threshold: f64,
    mut lower: impl FnMut(&[f64; 3], f64, f64) -> f64,
    radius: impl Fn(&[f64; 3], &[f64; 3]) -> f64,
    mut f: impl FnMut(&[f64; 3]) -> f64,
    budget: usize,
) -> Certified {
    #[derive(PartialEq)]
    struct Key(f64, usize);
    impl Eq for Key {}
    impl PartialOrd for Key {
        fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for Key {
        fn cmp(&self, o: &Self) -> std::cmp::Ordering {
            o.0.total_cmp(&self.0).then(o.1.cmp(&self.1))
        }
    }
    let mut boxes: Vec<([f64; 3], [f64; 3])> = vec![(lo, hi)];
    let mut heap: std::collections::BinaryHeap<Key> = std::collections::BinaryHeap::new();
    heap.push(Key(f64::NEG_INFINITY, 0));
    let mut evaluated = 0usize;
    let mut proven = f64::INFINITY;
    let threshold_lo = threshold - 1e-9 * threshold.abs().max(1.0);
    let mut worst = f64::INFINITY;
    let mut worst_at = lo;
    while let Some(Key(_, i)) = heap.pop() {
        let Some(&(a, b)) = boxes.get(i) else {
            return Certified::Indeterminate { worst, evaluated };
        };
        if evaluated >= budget {
            return Certified::Indeterminate { worst, evaluated };
        }
        evaluated += 1;
        let c = [
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
        ];
        let h = [
            (b[0] - a[0]) / 2.0,
            (b[1] - a[1]) / 2.0,
            (b[2] - a[2]) / 2.0,
        ];
        let v = f(&c);
        if !v.is_finite() {
            return Certified::Indeterminate { worst, evaluated };
        }
        if v < worst {
            worst = v;
            worst_at = c;
        }
        if v < threshold_lo {
            return Certified::Fail { value: v, at: c };
        }
        let rho = radius(&h, &c);
        let bound = lower(&c, rho, v);
        if bound >= threshold_lo {
            proven = proven.min(bound);
            continue;
        }
        let mut best = 0usize;
        let mut best_r = f64::INFINITY;
        for k in 0..3 {
            if h[k] <= 0.0 {
                continue;
            }
            let mut hh = h;
            hh[k] /= 2.0;
            let r = radius(&hh, &c);
            if r < best_r {
                best_r = r;
                best = k;
            }
        }
        if !best_r.is_finite() {
            return Certified::Indeterminate { worst, evaluated };
        }
        let mut b1 = b;
        b1[best] = c[best];
        let mut a2 = a;
        a2[best] = c[best];
        boxes.push((a, b1));
        heap.push(Key(bound, boxes.len() - 1));
        boxes.push((a2, b));
        heap.push(Key(bound, boxes.len() - 1));
    }
    Certified::Pass {
        lower_bound: if proven.is_finite() { proven } else { worst },
        worst,
        at: worst_at,
    }
}

#[derive(Clone, Debug)]
pub struct JointRow {
    pub site: JointSite,
    pub label: String,
    pub range: String,
    /// And whether it was given.
    pub hold: (f64, bool),
    pub analytic: AnalyticProof,
    pub kernel: KernelProof,
    /// `None` until [`JointReport::apply_insertion`].
    pub assembly: Option<ProofLine>,
    /// Locked, and joined without its collar.
    pub locked_unjoined: bool,
}

impl JointRow {
    fn hold_shown(&self) -> Option<String> {
        if self.altered() && self.analytic.snap.is_some() {
            Some(format!(
                "NOT PROVEN — the feature was altered (see `intact`) vs {}N required",
                num(self.hold.0)
            ))
        } else if let Some(ln) = self
            .analytic
            .locked
            .filter(|_| self.analytic.lock.is_some())
        {
            Some(format!(
                "LOCKED pull-out ≥ {}N proven (by strength: {} first) vs {}N \
                     required{}; with the collar open (unlocked) ≥ {}N (elastic); the collar's \
                     detent holds ≥ {}N",
                num(ln.locked.capacity),
                ln.locked.mode,
                num(self.hold.0),
                if self.hold.1 {
                    ""
                } else {
                    " (default, not derived from loads)"
                },
                num(ln.elastic),
                num(ln.detent.hold)
            ))
        } else if let Some(sn) = &self.analytic.snap {
            let spec_hold = self.hold;
            let unlocked = if self.locked_unjoined {
                " — UNLOCKED: the collar is not joined, elastic hold only [W0724]"
            } else {
                ""
            };
            Some(format!(
                "pull-out ≥ {}N proven vs {}N required{}{unlocked}",
                num(sn.pullout_force),
                num(spec_hold.0),
                if spec_hold.1 {
                    ""
                } else {
                    " (default, not derived from loads)"
                }
            ))
        } else {
            None
        }
    }

    pub fn status(&self) -> Status {
        let s = worst(
            worst(
                worst(self.analytic.status(), self.kernel.intact.status),
                self.kernel.attached.status,
            ),
            worst(
                self.kernel.cross_check.status,
                self.kernel.free_bodies.status,
            ),
        );
        match &self.assembly {
            Some(l) => worst(s, l.status),
            None => s,
        }
    }

    /// `E0740` / `E0741`
    pub fn detached(&self) -> bool {
        self.kernel.attached.status == Status::Fail
    }

    /// `E0736` / `E0739`
    pub fn altered(&self) -> bool {
        self.kernel.intact.status == Status::Fail
    }
}

#[derive(Clone, Debug, Default)]
pub struct JointReport {
    /// In the order of the connectors.
    pub rows: Vec<JointRow>,
    /// Each counts as INDETERMINATE.
    pub unjoined: Vec<UnjoinedFeature>,
    /// What [`JointSite::scope`] counts in.
    pub scopes: Vec<JointScope>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct UnjoinedFeature {
    pub feature: &'static str,
    pub label: String,
    /// `W0723`
    pub diagnostic: Diagnostic,
}

impl JointReport {
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty() && self.unjoined.is_empty()
    }

    pub fn status(&self) -> Status {
        let s = self
            .rows
            .iter()
            .fold(Status::Pass, |s, r| worst(s, r.status()));
        if self.unjoined.is_empty() {
            s
        } else {
            worst(s, Status::Indeterminate)
        }
    }

    pub fn unjoined_lines(&self) -> Vec<String> {
        self.unjoined
            .iter()
            .map(|u| {
                format!(
                    "unjoined `{}` of a {}: INDETERMINATE — built into a part but never joined \
                     with `joint(...)`: the joint is not proven in this design [W0723]",
                    u.feature, u.label
                )
            })
            .collect()
    }

    /// (passed, failed, indeterminate)
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut c = (0, 0, 0);
        for r in &self.rows {
            match r.status() {
                Status::Pass => c.0 += 1,
                Status::Fail => c.1 += 1,
                Status::Indeterminate => c.2 += 1,
            }
        }
        c
    }

    /// A joint with a part that cannot be put in place does not pass; no joint does, when `order` names no part.
    pub fn apply_insertion(&mut self, order: &crate::insertion::InsertionOrder) {
        self.apply(order, None);
    }

    /// `order` is that of `self.scopes[scope]`.
    pub fn apply_insertion_in(&mut self, order: &crate::insertion::InsertionOrder, scope: usize) {
        self.apply(order, Some(scope));
    }

    /// `None`: every row. [`Self::scopes`] stays whole: the rows count in it.
    pub fn for_deliverable(&self, root: Option<ShapeId>, with_unjoined: bool) -> JointReport {
        let rows = self
            .rows
            .iter()
            .filter(|r| {
                root.is_none() || self.scopes.get(r.site.scope).map(|s| s.root) == Some(root)
            })
            .cloned()
            .collect();
        JointReport {
            rows,
            unjoined: if with_unjoined {
                self.unjoined.clone()
            } else {
                Vec::new()
            },
            scopes: self.scopes.clone(),
        }
    }

    /// In the order of the rows.
    pub fn kernel_proofs(&self) -> Vec<KernelProof> {
        self.rows.iter().map(|r| r.kernel.clone()).collect()
    }

    /// Indices into [`Self::scopes`].
    pub fn jointed_scopes(&self) -> Vec<usize> {
        let mut out: Vec<usize> = self
            .rows
            .iter()
            .filter(|r| r.site.receiver.is_some() && r.site.mover.is_some())
            .map(|r| r.site.scope)
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    fn apply(&mut self, order: &crate::insertion::InsertionOrder, scope: Option<usize>) {
        let verdict = if order.has_no_order() {
            Status::Fail
        } else if order.is_indeterminate() {
            Status::Indeterminate
        } else {
            Status::Pass
        };
        for r in &mut self.rows {
            if scope.is_some_and(|g| g != r.site.scope) {
                continue;
            }
            let involved = order.blocked.is_empty()
                || [
                    r.site.receiver,
                    r.site.mover,
                    r.site.lock.as_ref().and_then(|l| l.member),
                ]
                .iter()
                .flatten()
                .any(|m| order.blocked.contains(m));
            let chain_code: Option<&'static str> = order
                .chain_diagnostics
                .iter()
                .find(|d| d.severity == crate::Severity::Error)
                .and_then(|d| d.code.as_deref())
                .and_then(|c| {
                    ["E0763", "E0764", "E0765", "E0766", "E0767"]
                        .into_iter()
                        .find(|x| *x == c)
                });
            r.assembly = Some(match verdict {
                Status::Fail if involved && chain_code.is_some() => ProofLine::fail(
                    chain_code.unwrap_or("E0737"),
                    None,
                    format!("the ride's chain cannot be put together: {}", order.detail),
                    "see the chain's assembly errors".to_string(),
                ),
                Status::Fail if involved => ProofLine::fail(
                    "E0737",
                    None,
                    format!(
                        "the jointed parts cannot be put together: {} — the joint's assembly \
                         motion (the snap push / the keyed turn and push) is blocked",
                        order.detail
                    ),
                    "clear the joint's assembly path, or reorder / split the parts".to_string(),
                ),
                Status::Indeterminate if involved => ProofLine::indeterminate(
                    format!("the insertion order is INDETERMINATE: {}", order.detail),
                    String::new(),
                ),
                _ => ProofLine::pass(
                    None,
                    "the joint's parts go together (a collision-free insertion order places \
                     both)"
                        .to_string(),
                ),
            });
        }
    }

    /// Without the insertion's `E0737`.
    pub fn kernel_diagnostics(&self) -> Vec<Diagnostic> {
        let mut out = Vec::new();
        for r in &self.rows {
            let head = format!(
                "{} joint `{}` ⟵ `{}`",
                r.label, r.site.names.0, r.site.names.1
            );
            for l in [
                &r.kernel.intact,
                &r.kernel.attached,
                &r.kernel.cross_check,
                &r.kernel.free_bodies,
            ] {
                match l.status {
                    Status::Fail => out.push(error(
                        l.code,
                        format!("{head}: {}. Fix: {}", l.detail, l.fix),
                        r.site.span,
                    )),
                    Status::Indeterminate => out.push(
                        Diagnostic::warning(
                            format!(
                                "{head}: kernel proof INDETERMINATE — {}{}",
                                l.detail,
                                if l.fix.is_empty() {
                                    String::new()
                                } else {
                                    format!(" ({})", l.fix)
                                }
                            ),
                            r.site.span,
                        )
                        .with_code("W0721"),
                    ),
                    Status::Pass => {}
                }
            }
        }
        out
    }

    /// Of several alike the first, and how many more there are.
    pub fn holds(&self) -> Vec<String> {
        let mut found: Vec<(String, String, usize)> = Vec::new();
        for (i, r) in self.rows.iter().enumerate() {
            let Some(hold) = r.hold_shown() else { continue };
            match found.iter_mut().find(|(_, h, _)| *h == hold) {
                Some((_, _, more)) => *more += 1,
                None => found.push((
                    format!(
                        "joint #{i} {} `{}` ⟵ `{}`",
                        r.label, r.site.names.0, r.site.names.1
                    ),
                    hold,
                    0,
                )),
            }
        }
        (found.into_iter())
            .map(|(joint, hold, more)| match more {
                0 => format!("{joint}: {hold}"),
                n => format!("{joint} and {n} more like it: {hold}"),
            })
            .collect()
    }

    pub fn render_table(&self) -> String {
        let mut t = String::new();
        if self.is_empty() {
            return t;
        }
        t.push_str("Joint proofs (worst-case tolerances):\n");
        for line in self.unjoined_lines() {
            t.push_str(&format!("  {line}\n"));
        }
        for (i, r) in self.rows.iter().enumerate() {
            t.push_str(&format!(
                "  joint #{i} {} `{}` ⟵ `{}` ({})\n",
                r.label, r.site.names.0, r.site.names.1, r.range
            ));
            let mut lines: Vec<(&str, &ProofLine)> = Vec::new();
            if let Some(s) = &r.analytic.setup {
                lines.push(("setup", s));
            }
            lines.push(("assembleable", &r.analytic.assembleable));
            lines.push(("retained", &r.analytic.retained));
            lines.push(("free", &r.analytic.free));
            if let Some(l) = &r.analytic.lock {
                lines.push(("lock", l));
            }
            lines.push(("intact", &r.kernel.intact));
            lines.push(("attached", &r.kernel.attached));
            lines.push(("cross-check", &r.kernel.cross_check));
            lines.push(("free bodies", &r.kernel.free_bodies));
            if let Some(a) = &r.assembly {
                lines.push(("assembly", a));
            }
            for (name, l) in lines {
                t.push_str(&format!(
                    "    {name:<13} {:<13} {}\n",
                    l.status.tag(),
                    l.detail
                ));
            }
            if let Some(hold) = r.hold_shown() {
                t.push_str(&format!("    {:<13} {hold}\n", "hold"));
            }
            if let Some(reach) = &r.analytic.reach {
                t.push_str(&format!(
                    "    {:<13} the neck meets the rim at {}°: {}\n",
                    "reach",
                    deg(reach.stop),
                    match &reach.escape {
                        Some(e) => format!("NOT retained everywhere it can go — {e}"),
                        None =>
                            "retained at every reachable tilt (prying past the stop is not covered)"
                                .to_string(),
                    }
                ));
            }
            let retention = match (&r.analytic.escape, r.status()) {
                (_, Status::Fail) if r.detached() => {
                    "NOT PROVEN — a joint feature is not attached to its part (see `attached`)"
                        .to_string()
                }
                (_, Status::Fail) => "NOT PROVEN".to_string(),
                (Some(e), _) => format!(
                    "CONDITIONAL — comes apart if {} (retention lost {}, {}° past the range) [W0720]",
                    e.pose,
                    e.lost,
                    deg(e.distance.max(0.0))
                ),
                (None, Status::Indeterminate) => "NOT PROVEN (indeterminate)".to_string(),
                (None, Status::Pass) => match r.analytic.reach.as_ref().and_then(|x| x.escape.as_ref()) {
                    Some(e) => format!("CONDITIONAL — {e} [W0720]"),
                    None if r.analytic.tongue.is_some() => {
                        "UNCONDITIONAL (tongue snap, LOCKED by its own geometry: retained by \
                         strength)"
                            .to_string()
                    }
                    None if r.analytic.lock.is_some() => {
                        "UNCONDITIONAL (snap, LOCKED by its collar: retained by the hooks' \
                         strength)"
                            .to_string()
                    }
                    None if r.locked_unjoined => {
                        "UNCONDITIONAL (snap) — but UNLOCKED: elastic hold only [W0724]".to_string()
                    }
                    None => "UNCONDITIONAL (snap)".to_string(),
                },
            };
            t.push_str(&format!("    {:<13} {retention}\n", "retention"));
        }
        let (p, f, i) = self.counts();
        t.push_str(&format!(
            "joint proofs: {} joint(s) — {p} passed, {f} failed, {i} indeterminate\n",
            self.rows.len()
        ));
        t
    }
}

pub fn report(design: &Design, backend: &mut impl crate::geom::GeometryBackend) -> JointReport {
    report_with(design, backend, KernelOptions::default())
}

pub fn report_with(
    design: &Design,
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> JointReport {
    report_for(design, &[], backend, options)
}

/// `roots`: the emitted shapes; without any, the inferred root.
pub fn report_for(
    design: &Design,
    roots: &[ShapeId],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> JointReport {
    report_for_with(design, roots, backend, options, None)
}

/// `precomputed`: the kernel proofs of this very design, in the order of the rows.
pub fn report_for_with(
    design: &Design,
    roots: &[ShapeId],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
    precomputed: Option<Vec<KernelProof>>,
) -> JointReport {
    if design.joints.is_empty() {
        return JointReport::default();
    }
    let scopes = deliverables(design, roots);
    let graphs: Vec<crate::assembly::AssemblyGraph> =
        scopes.iter().map(|(_, g)| g.clone()).collect();
    let unjoined = unjoined_report(design, &graphs);
    let report_scopes: Vec<JointScope> = scopes
        .iter()
        .map(|(root, graph)| JointScope {
            root: *root,
            graph: graph.clone(),
        })
        .collect();
    if !design.connectors.iter().any(|c| c.kind.joint().is_some()) {
        return JointReport {
            rows: Vec::new(),
            unjoined,
            scopes: report_scopes,
        };
    }
    let t_all = Stamp::now();
    let analytic: Vec<(JointSite, AnalyticProof)> = joint_sites_over(design, &graphs)
        .into_iter()
        .filter_map(|site| {
            let spec = design.joints.get(site.joint)?;
            let p = prove_analytic(spec, &site);
            Some((site, p))
        })
        .collect();
    let mut kernel: Vec<Option<KernelProof>> = vec![None; analytic.len()];
    let reuse = precomputed.filter(|ks| {
        ks.len() == analytic.len()
            && ks
                .iter()
                .zip(&analytic)
                .all(|(k, (site, _))| k.connector == site.connector)
    });
    if let Some(ks) = reuse {
        kernel = ks.into_iter().map(Some).collect();
    }
    for (gi, (root, graph)) in scopes.iter().enumerate() {
        let idx: Vec<usize> = (0..analytic.len())
            .filter(|&i| analytic[i].0.scope == gi && kernel[i].is_none())
            .collect();
        if idx.is_empty() {
            continue;
        }
        let part: Vec<(JointSite, AnalyticProof)> =
            idx.iter().map(|&i| analytic[i].clone()).collect();
        let scoped = scoped_design(design, *root);
        let solved = crate::assembly::solve(&scoped, graph);
        let proofs = prove_kernel(&scoped, graph, &solved, &part, backend, options);
        for (i, k) in idx.into_iter().zip(proofs) {
            kernel[i] = Some(k);
        }
    }
    profile("joint report (analytic + kernel, all joints)", t_all);
    let mut rows = Vec::new();
    for ((site, a), k) in analytic.into_iter().zip(kernel) {
        let Some(k) = k else {
            continue;
        };
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        let a = if k.intact.status == Status::Fail {
            a.voided(&k.intact)
        } else {
            a
        };
        let locked_unjoined = spec.lock().is_some() && site.lock.is_none();
        rows.push(JointRow {
            label: spec.label(),
            range: spec.range.describe(),
            hold: (spec.hold, spec.hold_set),
            site,
            analytic: a,
            kernel: k,
            assembly: None,
            locked_unjoined,
        });
    }
    JointReport {
        rows,
        unjoined,
        scopes: report_scopes,
    }
}

/// `None`: the design itself.
pub fn scoped_design(design: &Design, root: Option<ShapeId>) -> std::borrow::Cow<'_, Design> {
    match root {
        Some(r) if crate::history::assembly_root(design) != Some(r) => {
            std::borrow::Cow::Owned(design.scoped_to(r))
        }
        _ => std::borrow::Cow::Borrowed(design),
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointScope {
    /// `None`: the design's inferred root.
    pub root: Option<ShapeId>,
    pub graph: crate::assembly::AssemblyGraph,
}

/// Where, in the world, the feature may pass through the receiver when it snaps in along the joint's axis.
/// `deflection`: the proven worst case ([`snap_deflection`]). `None`: a keyed joint, no such
/// deflection (> 0), or the kernel failed.
pub fn certified_region(
    spec: &JointSpec,
    deflection: f64,
    w: &Transform,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Option<crate::geom::Handle> {
    if !(spec.style.is_snap() && deflection.is_finite() && deflection > 0.0) {
        return None;
    }
    if let Some(ts) = spec.tongue() {
        let tol = size_tolerance(&spec.sizing);
        let local = crate::joint_tongue::certified_region(backend, &ts.dims, tol)?;
        return apply_transform(backend, local, w).ok();
    }
    let dm = &spec.dims;
    let ro = dm.opening / 2.0;
    let eps = 0.05;
    let z0 = dm.hook_z - deflection - eps;
    let h = dm.lip_top + eps - z0;
    let local = match spec.kind {
        JointKind::Ball => {
            let outer = backend.cylinder(2.0 * (ro + deflection), h).ok()?;
            let inner = backend.cylinder(2.0 * (ro - eps), h + 2.0).ok()?;
            let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
            let ring = backend.cut(outer, inner).ok()?;
            backend.translate(ring, 0.0, 0.0, z0).ok()?
        }
        JointKind::Hinge | JointKind::Tongue => {
            let len = dm.length + 2.0;
            let thick = deflection + eps;
            let a = backend.box3(len, thick, h).ok()?;
            let a = backend.translate(a, -len / 2.0, ro - eps, z0).ok()?;
            let b = backend.box3(len, thick, h).ok()?;
            let b = backend
                .translate(b, -len / 2.0, -ro - deflection, z0)
                .ok()?;
            backend.fuse(a, b).ok()?
        }
    };
    apply_transform(backend, local, w).ok()
}

/// Radial.
pub fn snap_deflection(spec: &JointSpec, tm: f64, tr: f64) -> f64 {
    if let Some(ts) = spec.tongue() {
        let td = &ts.dims;
        return (td.hook + tr / 2.0) - (td.arm_gap - (tr + tm) / 2.0).max(0.0);
    }
    ((spec.dims.d + tm) - (spec.dims.opening - tr)) / 2.0
}

/// Of the fingers that bear: a locked socket's hook fingers only.
pub fn snap_force_numbers(spec: &JointSpec, tm: f64, tr: f64, e: f64) -> FingerNumbers {
    if let Some(ts) = spec.tongue() {
        let n = crate::joint_tongue::tongue_numbers(
            &ts.dims,
            crate::joint_tongue::TongueTol { tm, tr },
            e,
            &crate::joint_tongue::TongueMats {
                recv: crate::joint_lock::StrengthProps::weakest_filament(),
                mover: crate::joint_lock::StrengthProps::weakest_filament(),
                recv_across: true,
                mover_across: false,
            },
        );
        return FingerNumbers {
            deflection: n.deflection,
            strain: n.strain,
            insertion: n.insertion,
            pullout: n.capacity,
        };
    }
    match spec.lock() {
        Some(l) => crate::joint_lock::hook_snap_numbers(&spec.dims, &l.dims, tm, tr, e),
        None => snap_numbers_with(&spec.dims, spec.kind, tm, tr, e),
    }
}

/// A collar on its way down to its parked position.
#[derive(Clone, Debug, PartialEq)]
pub struct LockSlide {
    /// Member.
    pub lock: usize,
    /// `−Z` of the joint frame, in the world.
    pub axis: [f64; 3],
    pub travel: f64,
    /// Member.
    pub receiver: usize,
    /// Members that cannot be taken out while the collar is locked.
    pub blocks: [usize; 2],
    /// In the world.
    pub frame: Transform,
    /// Index into [`Design::joints`].
    pub joint: usize,
}

/// In the order of the connectors.
pub fn lock_slides(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<LockSlide> {
    let mut out = Vec::new();
    for site in joint_sites(design, graph) {
        let (Some(ls), Some(rm), Some(mm)) = (&site.lock, site.receiver, site.mover) else {
            continue;
        };
        let Some(lm) = ls.member else { continue };
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        let Some(lk) = spec.lock() else { continue };
        let Some(conn) = design.connectors.get(site.connector) else {
            continue;
        };
        let Some(w) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, rm)
        else {
            continue;
        };
        let z = w.z_axis();
        out.push(LockSlide {
            lock: lm,
            axis: [-z[0], -z[1], -z[2]],
            travel: lk.dims.travel,
            receiver: rm,
            blocks: [rm, mm],
            frame: w,
            joint: site.joint,
        });
    }
    out
}

/// `recv` in the world, without the bumps that the collar's slide may pass through.
pub fn carve_detent(
    spec: &JointSpec,
    w: &Transform,
    recv: crate::geom::Handle,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Option<crate::geom::Handle> {
    let lk = spec.lock()?;
    let region = crate::joint_lock::detent_region(backend, &spec.dims, &lk.dims)?;
    let region = apply_transform(backend, region, w).ok()?;
    backend.cut(recv, region).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle, SolidOverlap};

    /// mm³ of a part, of what it shares with its joint feature, and of what the kernel says a cut leaves of it.
    struct Cutting {
        /// `None`: the cut fails.
        left: Option<f64>,
        whole: f64,
        inside: f64,
    }
    const PART: Handle = Handle(0);
    const FEATURE: Handle = Handle(1);
    const LEFT: Handle = Handle(2);
    impl GeometryBackend for Cutting {
        fn cut(&mut self, _: Handle, _: Handle) -> GeometryResult<Handle> {
            (self.left.map(|_| LEFT)).ok_or_else(|| GeometryError::new("no cut"))
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            Ok(if h == LEFT {
                self.left.unwrap_or(0.0)
            } else {
                self.whole
            })
        }
        fn volume_error(&mut self, _: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn has_open_surface(&mut self, _: Handle) -> GeometryResult<bool> {
            Ok(false)
        }
        fn volume_overlaps(&mut self, _: Handle) -> GeometryResult<Vec<SolidOverlap>> {
            Ok(Vec::new())
        }
        fn common_volume(&mut self, _: Handle, _: Handle) -> GeometryResult<f64> {
            Ok(self.inside)
        }
        fn cylinder(&mut self, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn cone(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn box3(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn fuse(&mut self, _: Handle, _: Handle) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn translate(&mut self, _: Handle, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn compound(&mut self, _: &[Handle]) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn distance(&mut self, _: Handle, _: Handle) -> GeometryResult<f64> {
            unreachable!()
        }
        fn bounding_extent(&mut self, _: Handle, _: f64, _: f64, _: f64) -> GeometryResult<f64> {
            unreachable!()
        }
        fn write_step(&mut self, _: Handle, _: &std::path::Path) -> GeometryResult<()> {
            unreachable!()
        }
        fn write_stl(&mut self, _: Handle, _: &std::path::Path, _: f64) -> GeometryResult<usize> {
            unreachable!()
        }
    }

    // Value: protects=a cut that hands the part back, or loses some of it, is never taken for the rest of
    // the part; fails_when=the result of the cut is not held against the part and its feature: the whole
    // part was "not the joint feature" in the keep-out space, E0739 (issue #95), or it is held against the
    // part alone, whose allowance is more than all of a small feature; why_new=the kernel of that issue is
    // gone, and this one cuts the issue's design right; seam=part_rest, rest_of, adds_up;
    // no_claim=what the proofs say without a rest (datum-occt joints.rs)
    #[test]
    fn a_cut_that_does_not_add_up_leaves_no_rest() {
        let rest_of = |left, whole, inside| {
            let mut kernel = Cutting {
                left,
                whole,
                inside,
            };
            part_rest(&mut kernel, PART, FEATURE)
        };
        let rest = |left, whole| rest_of(left, whole, 100.0);
        assert_eq!(rest(Some(900.0), 1000.0), Ok(Some(LEFT)));
        assert_eq!(rest(Some(0.0), 100.0), Ok(None));
        assert_eq!(rest(None, 100.0), Ok(None), "the part is its feature");
        assert_eq!(rest(None, 1000.0), Err("no cut".to_string()));
        let large = 2e8;
        assert_eq!(rest(Some(large - 100.0), large), Ok(Some(LEFT)));
        assert_eq!(rest_of(None, large, large - 100.0), Err("no cut".into()));
        for wrong in [
            rest(Some(1000.0), 1000.0),
            rest(Some(800.0), 1000.0),
            rest(Some(0.0), 1000.0),
            rest(Some(large), large),
            rest(Some(large - 50.0), large),
            rest_of(Some(0.0), large, large - 100.0),
        ] {
            let why = wrong.unwrap_err();
            assert!(
                why.contains("cannot be told from its joint feature"),
                "{why}"
            );
            assert!(why.contains("with `fuse`"), "{why}");
        }
    }
    use crate::pipeline::compile;

    fn apply(r: &[[f64; 3]; 3], p: [f64; 3]) -> [f64; 3] {
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2],
        ]
    }

    #[test]
    fn the_free_motion_bounds_by_the_axis_distance_and_the_hull_symmetry_are_sound() {
        let pts: [[f64; 3]; 5] = [
            [4.5, 0.0, 15.0],
            [8.0, 3.0, 13.5],
            [0.5, -6.0, 16.0],
            [12.0, 9.0, 14.0],
            [2.0, 2.0, -9.0],
        ];
        let mut k = 0usize;
        for &p in &pts {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            let rz = p[0].hypot(p[1]);
            for c in [[0.2, 1.0, 0.4], [0.05, 4.0, -1.1], [0.4, 2.5, 0.0]] {
                for h in [[0.05, 0.3, 0.2], [0.1, 1.0, 0.6], [0.02, 0.1, 1.3]] {
                    let rc = ball_pose(c[0], c[1], c[2]);
                    let qc = apply(&rc, p);
                    let phi_max = c[0] + h[0];
                    let bound3 = r * (h[0] + phi_max * h[1]) + rz * h[2];
                    let bound2 = r * h[0] + rz * h[2];
                    let rc2 = ball_pose(c[0], 0.0, c[2]);
                    let qc2 = apply(&rc2, p);
                    for s in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                        for t in [-1.0, 0.0, 1.0] {
                            for u in [-1.0, -0.3, 0.3, 1.0] {
                                k += 1;
                                let x = [c[0] + s * h[0], c[1] + t * h[1], c[2] + u * h[2]];
                                let q = apply(&ball_pose(x[0], x[1], x[2]), p);
                                let d = ((q[0] - qc[0]).powi(2)
                                    + (q[1] - qc[1]).powi(2)
                                    + (q[2] - qc[2]).powi(2))
                                .sqrt();
                                assert!(d <= bound3 + 1e-9, "3D {p:?} {c:?} {h:?} {x:?}");
                                let a = Transform::rotation(0.0, 0.0, 1.0, x[1]).expect("rot").rot;
                                let q2 = apply(&matmul(&a, &ball_pose(x[0], 0.0, x[2] - x[1])), p);
                                for i in 0..3 {
                                    assert!((q[i] - q2[i]).abs() < 1e-9, "symmetry {x:?}");
                                }
                                let y = [c[0] + s * h[0], 0.0, c[2] + u * h[2]];
                                let q3 = apply(&ball_pose(y[0], 0.0, y[2]), p);
                                let d2 = ((q3[0] - qc2[0]).powi(2)
                                    + (q3[1] - qc2[1]).powi(2)
                                    + (q3[2] - qc2[2]).powi(2))
                                .sqrt();
                                assert!(d2 <= bound2 + 1e-9, "2D {p:?} {c:?} {h:?} {y:?}");
                            }
                        }
                    }
                }
            }
        }
        assert!(k > 1000);
    }

    /// In `0..1`.
    pub(super) struct Sampler(pub(super) u64);

    impl Sampler {
        pub(super) fn unit(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        pub(super) fn within(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }
    }

    /// `path(q, t)` leads from `q` (`t = 0`) to the witness (`t = 1`).
    fn check_envelope(
        envelope: &impl Envelope,
        swept: &[[f64; 3]],
        path: impl Fn([f64; 3], f64) -> [f64; 3],
        sampler: &mut Sampler,
    ) {
        let apart = |p: [f64; 3], q: [f64; 3]| {
            ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
        };
        let witness = envelope.witness();
        for &q in swept.iter().chain([&witness]) {
            let d = envelope.distance(q);
            assert!(d <= 1e-9, "{q:?} is {d} mm outside the region");
            assert!(apart(path(q, 0.0), q) < 1e-6, "the path starts at {q:?}");
            assert!(
                apart(path(q, 1.0), witness) < 1e-6,
                "and ends at the witness"
            );
            for k in 0..=16 {
                let at = path(q, f64::from(k) / 16.0);
                let d = envelope.distance(at);
                assert!(
                    d <= 1e-9,
                    "the path from {q:?} leaves the region at {at:?}: {d}"
                );
            }
        }
        for k in 0..60 {
            let near = swept[k % swept.len()];
            let size = if k % 2 == 0 { 60.0 } else { 3.0 };
            let p = near.map(|x| x + sampler.within(-size, size));
            let d = envelope.distance(p);
            for &q in swept.iter().chain([&witness]) {
                assert!(d <= apart(p, q) + 1e-9, "{p:?} is not {d} mm from {q:?}");
            }
        }
    }

    /// `to`: (r, elevation, azimuth); the azimuths count from `start`.
    fn spherical_path(q: [f64; 3], to: [f64; 3], start: f64, t: f64) -> [f64; 3] {
        use std::f64::consts::TAU;
        let rho = q[0].hypot(q[1]);
        let mut turn = (q[1].atan2(q[0]) - start).rem_euclid(TAU);
        if turn > TAU - 1e-6 {
            turn = 0.0; // on the start edge, a rounding error before it
        }
        let from = [rho.hypot(q[2]), q[2].atan2(rho), start + turn];
        let [r, el, az]: [f64; 3] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * t);
        [
            r * el.cos() * az.cos(),
            r * el.cos() * az.sin(),
            r * el.sin(),
        ]
    }

    // Value: protects=a mesh proves a moving piece free only over what the piece really sweeps: every pose of the operating set lies in the envelope, its distance never overstates, and the region is connected (one witness decides the side); fails_when=an envelope's distance exceeds the true distance (an arc for a chord, a missing tilt or azimuth margin) or the region leaves out a pose; why_new=the envelopes' distances are new, before only their kernel solids were measured; seam=none; no_claim=the kernel solids of the envelopes
    #[test]
    fn every_envelope_holds_the_sweep_and_never_overstates_its_distance() {
        use std::f64::consts::{PI, TAU};
        let (_, ball) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let (_, hinge) = proof_of(&hinge_src(
            "process fdm;",
            "8mm, 12mm, -30deg, 30deg, keyed",
            "",
        ));
        let range = |tilt: f64, twist: f64| JointRange::Ball { tilt, twist };
        let cases = [
            (&ball.joints[0], range(0.35, 0.5)),
            (&ball.joints[0], range(0.44, TAU)),
            (&ball.joints[0], range(0.0, 1.6)),
            (&ball.joints[0], range(0.9, 0.0)),
            (&hinge.joints[0], JointRange::Hinge { lo: -0.5, hi: 0.5 }),
            (&hinge.joints[0], JointRange::Hinge { lo: 0.2, hi: 2.9 }),
        ];
        let mut sampler = Sampler(0x5eed);
        let mut caps = 0;
        for (spec, range) in cases {
            let spec = JointSpec {
                range,
                ..spec.clone()
            };
            for _ in 0..150 {
                let centre: [f64; 3] = std::array::from_fn(|_| sampler.within(-25.0, 25.0));
                let half: [f64; 3] = std::array::from_fn(|_| sampler.within(0.1, 6.0));
                let bb = crate::geom::BBox {
                    min: std::array::from_fn(|k| centre[k] - half[k]),
                    max: std::array::from_fn(|k| centre[k] + half[k]),
                };
                let reach = reach_from([0.0; 3], &bb);
                let mut swept = Vec::new();
                for k in 0..48usize {
                    let mut extreme = |bit: usize, lo: f64, hi: f64| match k {
                        0..16 if k & bit == 0 => lo,
                        0..16 => hi,
                        _ => sampler.within(lo, hi),
                    };
                    let p = [
                        extreme(1, bb.min[0], bb.max[0]),
                        extreme(2, bb.min[1], bb.max[1]),
                        extreme(4, bb.min[2], bb.max[2]),
                    ];
                    let pose = match range {
                        JointRange::Ball { tilt, twist } => {
                            let tw = twist.min(PI);
                            let (phi, tau) = (extreme(8, 0.0, tilt), extreme(8, -tw, tw));
                            ball_pose(phi, sampler.within(0.0, TAU), tau)
                        }
                        JointRange::Hinge { lo, hi } => {
                            let turn = Transform::rotation(0.0, 0.0, 1.0, extreme(8, lo, hi));
                            turn.expect("a turn about the pin").rot
                        }
                    };
                    swept.push(apply(&pose, p));
                }
                let sector = SweptSector::of(&spec, [0.0, reach], &bb);
                let to = [
                    (sector.r_in + sector.r_out) / 2.0,
                    (sector.el_lo + sector.el_hi) / 2.0,
                    sector.start + sector.span / 2.0,
                ];
                let path = |q, t| spherical_path(q, to, sector.start, t);
                check_envelope(&sector, &swept, path, &mut sampler);
                if let Some(cap) = HalfspaceCap::of(&spec, reach, &bb) {
                    caps += 1;
                    let mid = (cap.h + cap.reach) / 2.0;
                    let path = |q: [f64; 3], t: f64| {
                        let az = q[1].atan2(q[0]);
                        let tilt = q[0].hypot(q[1]).atan2(q[2]).min(cap.tilt);
                        let out = |tilt: f64| {
                            [
                                mid * tilt.sin() * az.cos(),
                                mid * tilt.sin() * az.sin(),
                                mid * tilt.cos(),
                            ]
                        };
                        if t <= 0.5 {
                            let n = out(tilt);
                            std::array::from_fn(|k| q[k] + (n[k] - q[k]) * 2.0 * t)
                        } else {
                            out(tilt * 2.0 * (1.0 - t))
                        }
                    };
                    check_envelope(&cap, &swept, path, &mut sampler);
                }
            }
        }
        assert!(caps > 100, "{caps}");
    }

    fn codes(r: &crate::pipeline::CompileResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    }

    /// `extra`: statements before `emit`.
    pub(super) fn ball_src(process: &str, args: &str, extra: &str) -> String {
        format!(
            "fn main() {{
                {process}
                let j = ball_joint({args});
                let sock = move(j.socket, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), sock);
                let ball = move(j.ball, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), ball);
                joint(sock, ball);
                {extra}
                emit assembly(a, b);
            }}"
        )
    }

    pub(super) fn hinge_src(process: &str, args: &str, extra: &str) -> String {
        format!(
            "fn main() {{
                {process}
                let j = hinge_joint({args});
                let barrel = move(j.barrel, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), barrel);
                let pin = move(j.pin, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), pin);
                joint(barrel, pin);
                {extra}
                emit assembly(a, b);
            }}"
        )
    }

    pub(super) fn proof_of(src: &str) -> (AnalyticProof, crate::ir::Design) {
        let r = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Eval);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let design = r
            .design
            .clone()
            .or_else(|| compile(src).design)
            .expect("design");
        let graph = crate::assembly::build_graph(&design);
        let sites = joint_sites(&design, &graph);
        assert_eq!(sites.len(), 1);
        let p = prove_analytic(&design.joints[0], &sites[0]);
        (p, design)
    }

    #[test]
    fn every_style_sizes_builds_and_proves_at_the_design_settings() {
        for (src, keyed) in [
            (
                ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""),
                true,
            ),
            (
                ball_src(
                    "process fdm;",
                    "10mm, 25deg, 360deg, snap, pla",
                    "a.material = pla;",
                ),
                false,
            ),
            (
                hinge_src("process fdm;", "8mm, 12mm, -30deg, 30deg, keyed", ""),
                true,
            ),
            (
                hinge_src(
                    "process fdm;",
                    "10mm, 12mm, -90deg, 90deg, snap, pla",
                    "a.material = pla;",
                ),
                false,
            ),
        ] {
            let r = compile(&src);
            assert!(r.accepted(), "{src}\n{:?}", r.diagnostics);
            let c = codes(&r);
            assert_eq!(c.contains(&"W0720".to_string()), keyed, "{c:?}");
            let d = r.design.expect("design");
            assert_eq!(d.joints.len(), 1);
            let graph = crate::assembly::build_graph(&d);
            let sites = joint_sites(&d, &graph);
            let p = prove_analytic(&d.joints[0], &sites[0]);
            assert_eq!(p.status(), Status::Pass, "{p:#?}");
            let solved = crate::assembly::solve(&d, &graph);
            assert!(!crate::assembly::loose_parts(&d, &graph, &solved).has_loose());
        }
    }

    #[test]
    fn fits_grow_with_the_running_clearance() {
        let (_, a) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let (_, b) = proof_of(&ball_src(
            "process fdm { running_clearance: 0.4mm };",
            "10mm, 20deg, 30deg, keyed",
            "",
        ));
        let (da, db) = (a.joints[0].dims, b.joints[0].dims);
        assert!(
            (db.cavity_d - da.cavity_d - 0.2).abs() < 1e-9,
            "{da:?} {db:?}"
        );
        assert!((da.flats - db.flats - 0.2).abs() < 1e-9);
    }

    #[test]
    fn a_thin_dip_between_samples_is_found_not_stepped_over() {
        let f = |p: &[f64; 3]| 1.0 - 2.0 * (1.0 - (p[0] - 0.3712).abs() / 1e-3).max(0.0);
        let grid_min = (0..9)
            .map(|i| f(&[i as f64 / 8.0, 0.0, 0.0]))
            .fold(f64::INFINITY, f64::min);
        assert!(grid_min >= 0.5, "the naive grid must miss the dip");
        let v = certify_min(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            0.5,
            |_, rho, v| v - 2000.0 * rho,
            |h, _| h[0],
            f,
            100_000,
        );
        assert!(
            matches!(v, Certified::Fail { at, .. } if (at[0] - 0.3712).abs() < 1e-3),
            "{v:?}"
        );
        let g = |p: &[f64; 3]| 1.0 + 0.1 * p[0];
        let v = certify_min(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            0.5,
            |_, rho, v| v - 0.1 * rho,
            |h, _| h[0],
            g,
            1000,
        );
        assert!(matches!(v, Certified::Pass { .. }), "{v:?}");
    }

    #[test]
    fn keyed_hinge_retention_flips_exactly_at_the_loss_angle() {
        let (p, d) = proof_of(&hinge_src(
            "process fdm;",
            "8mm, 12mm, -30deg, 30deg, keyed",
            "",
        ));
        assert_eq!(p.retained.status, Status::Pass);
        let spec = &d.joints[0];
        let graph = crate::assembly::build_graph(&d);
        let site = &joint_sites(&d, &graph)[0];
        let e = p.escape.expect("keyed escape");
        let lost = std::f64::consts::FRAC_PI_6 + e.distance;
        for (hi, ok) in [(lost - 1e-4, true), (lost + 1e-4, false)] {
            let mut s = spec.clone();
            s.range = JointRange::Hinge { lo: -hi, hi };
            let q = prove_analytic(&s, site);
            assert_eq!(
                q.retained.status == Status::Pass,
                ok,
                "hi={hi} {:#?}",
                q.retained
            );
            if !ok {
                assert_eq!(q.retained.code, "E0730");
            }
        }
    }

    #[test]
    fn worst_case_tolerance_flips_free_and_retained() {
        // 2 × 0.3 mm of running clearance, less the ±0.2 mm of the mover.
        for (tol, free) in [("0.39mm", true), ("0.41mm", false)] {
            let src = ball_src(
                "process fdm;",
                "10mm, 20deg, 30deg, keyed",
                &format!("a.process = fdm {{ xy_tolerance: {tol} }};"),
            );
            let (p, _) = proof_of(&src);
            assert_eq!(p.free.status == Status::Pass, free, "{tol}: {:#?}", p.free);
            if !free {
                assert_eq!(p.free.code, "E0733");
                let r = compile(&src);
                assert!(codes(&r).contains(&"E0733".to_string()));
            }
        }
    }

    #[test]
    fn a_keyed_ball_with_a_full_twist_is_e0731() {
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 360deg, keyed", ""));
        assert!(
            codes(&r).contains(&"E0731".to_string()),
            "{:?}",
            r.diagnostics
        );
        let msg = &r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0731"))
            .unwrap()
            .message;
        assert!(
            msg.contains("twisted 90° about the neck") && msg.contains("snap"),
            "{msg}"
        );
        let r = compile(&hinge_src(
            "process fdm;",
            "5mm, 12mm, 0deg, 360deg, keyed",
            "",
        ));
        assert!(
            codes(&r).contains(&"E0731".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_keyed_warning_names_the_escape_pose_and_its_distance() {
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let w = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("W0720"))
            .expect("W0720");
        assert!(
            w.message
                .contains("comes apart if twisted 90° about the neck"),
            "{}",
            w.message
        );
        assert!(w.message.contains("past the"), "{}", w.message);
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert!(!codes(&r).contains(&"W0720".to_string()));
    }

    #[test]
    fn snap_over_strain_and_missing_material_are_e_codes() {
        // Half as long: four times the strain.
        let (_, d) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        let graph = crate::assembly::build_graph(&d);
        let site = &joint_sites(&d, &graph)[0];
        let mut spec = d.joints[0].clone();
        spec.dims.finger_len /= 2.0;
        let p = prove_analytic(&spec, site);
        assert_eq!(p.assembleable.code, "E0728", "{:#?}", p.assembleable);
        assert!(
            p.assembleable.detail.contains("permissible") && p.assembleable.detail.contains("pla"),
            "{}",
            p.assembleable.detail
        );
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "",
        ));
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0726"))
            .expect("E0726");
        assert!(d.message.contains("a.material = petg;"), "{}", d.message);
        let r = compile(&ball_src(
            "",
            "10mm, 20deg, 360deg, snap, pla",
            "a.process = fdm; b.process = fdm; a.material = aluminium_6061;",
        ));
        let c = codes(&r);
        assert!(
            c.contains(&"W0721".to_string()) || c.contains(&"E0708".to_string()),
            "{c:?}"
        );
    }

    #[test]
    fn no_fdm_process_is_e0725() {
        let r = compile(&ball_src("", "10mm, 20deg, 30deg, keyed", ""));
        assert!(
            codes(&r).contains(&"E0725".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn builder_and_connector_errors_are_localized() {
        let bad = [
            (
                "process fdm; let j = ball_joint(10mm, 95deg, 30deg, keyed); emit j.socket;",
                "E0720",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, clip); emit j.socket;",
                "E0721",
            ),
            (
                "process fdm; let j = ball_joint(2mm, 20deg, 30deg, keyed); emit j.socket;",
                "E0722",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 80deg, 30deg, keyed); emit j.socket;",
                "E0722",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed, petg); emit j.socket;",
                "E0720",
            ),
            (
                "process fdm; let j = hinge_joint(5mm, 12mm, 10deg, 10deg, snap); emit j.barrel;",
                "E0720",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); emit j.pin;",
                "E0724",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 let a = fuse(box(1mm, 1mm, 1mm), j.socket); joint(a, j.ball); emit a;",
                "E0723",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 let k = ball_joint(10mm, 20deg, 30deg, keyed); joint(j.socket, k.ball); \
                 emit j.socket;",
                "E0723",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 joint(j.ball, move(j.ball, 1mm, 0mm, 0mm)); emit j.socket;",
                "E0723",
            ),
        ];
        for (body, code) in bad {
            let r = compile(&format!("fn main() {{ {body} }}"));
            assert!(
                codes(&r).contains(&code.to_string()),
                "{body}: {:?}",
                r.diagnostics
            );
        }
    }

    #[test]
    fn a_tilt_too_large_names_the_largest_feasible_tilt() {
        let r = compile("fn main() { process fdm; let j = ball_joint(10mm, 80deg, 30deg, snap); emit j.socket; }");
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0722"))
            .expect("E0722");
        assert!(
            d.message.contains("reduce the tilt to at most"),
            "{}",
            d.message
        );
    }

    #[test]
    fn the_focused_certifier_proves_what_the_depth_first_one_proves_and_finds_dips_sooner() {
        let f = |p: &[f64; 3]| (p[0] - 0.731).abs() + 0.002;
        let lower = |_: &[f64; 3], rho: f64, v: f64| v - rho;
        let radius = |h: &[f64; 3], _: &[f64; 3]| h[0];
        let (lo, hi) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let a = certify_min(lo, hi, 0.001, lower, radius, f, 100_000);
        let b = certify_min_focused(lo, hi, 0.001, lower, radius, f, 100_000);
        let (Certified::Pass { worst: wa, .. }, Certified::Pass { worst: wb, .. }) = (a, b) else {
            panic!("{a:?} / {b:?}");
        };
        assert_eq!(wa, wb, "the same boxes are evaluated for a PASS");
        let g = |p: &[f64; 3]| {
            if p[0] < 0.5 {
                1e-4 + 0.01 * (p[0] - 0.25).abs()
            } else {
                (p[0] - 0.9).abs() - 1e-3
            }
        };
        let count = |focused: bool| -> usize {
            let mut n = 0usize;
            let r = if focused {
                certify_min_focused(
                    lo,
                    hi,
                    0.0,
                    lower,
                    radius,
                    |p| {
                        n += 1;
                        g(p)
                    },
                    10_000,
                )
            } else {
                certify_min(
                    lo,
                    hi,
                    0.0,
                    lower,
                    radius,
                    |p| {
                        n += 1;
                        g(p)
                    },
                    10_000,
                )
            };
            assert!(matches!(r, Certified::Fail { .. }), "{r:?}");
            n
        };
        assert!(
            count(true) < count(false),
            "{} >= {}",
            count(true),
            count(false)
        );
    }

    #[test]
    fn swing_twist_inverts_ball_pose_and_the_range_margin_signs() {
        for &(p, q, t) in &[(0.3, 1.0, -0.4), (0.0, 0.0, 0.7), (1.2, -2.0, 2.5)] {
            let (a, b, c) = swing_twist(&ball_pose(p, q, t));
            assert!((a - p).abs() < 1e-9 && (c - t).abs() < 1e-9, "{a} {b} {c}");
            if p > 0.0 {
                assert!((b - q).abs() < 1e-9);
            }
        }
        let (_, d) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let spec = &d.joints[0];
        assert!(range_margin(spec, &ball_pose(0.3, 0.5, 0.2)) > 0.0);
        assert!(range_margin(spec, &ball_pose(0.4, 0.5, 0.2)) < 0.0);
        assert!(range_margin(spec, &ball_pose(0.1, 0.5, 0.6)) < 0.0);
    }

    #[test]
    fn absurd_sizes_are_rejected_fast_and_sizing_is_fuel_metered() {
        let t = Stamp::now();
        for body in [
            "process fdm; let j = ball_joint(1000000000000000mm, 45deg, 60deg, keyed); emit j.socket;",
            "process fdm; let j = ball_joint(1000000mm, 20deg, 360deg, snap, petg, 1000000000000N); emit j.socket;",
            "process fdm; let j = ball_joint(10mm, 20deg, 360deg, snap, pla, 1000000000000N); emit j.socket;",
        ] {
            let r = compile(&format!("fn main() {{ {body} }}"));
            assert!(codes(&r).contains(&"E0720".to_string()), "{body}: {:?}", r.diagnostics);
        }
        let r = compile(
            "fn main() { process fdm; let j = ball_joint(500mm, 20deg, 360deg, snap, pla, 10000N); emit j.socket; }",
        );
        assert!(!r.diagnostics.is_empty() || r.accepted());
        assert!(t.elapsed().as_secs() < 20, "sizing took {:?}", t.elapsed());
        let req = JointRequest {
            kind: JointKind::Ball,
            d: 10.0,
            width: 0.0,
            range: JointRange::Ball {
                tilt: 0.3,
                twist: 3.2,
            },
            style: JointStyle::Snap { repeated: false },
            material: crate::material::material_by_ident("pla"),
            hold: None,
            max_insert: None,
        };
        let mut fuel = 3;
        let e = size_joint(&req, &FdmSettings::defaults(), &mut fuel).unwrap_err();
        assert_eq!(e.code, "E0300");
    }

    #[test]
    fn the_hook_moment_and_friction_raise_the_insertion_strain_and_sizing_keeps_margins() {
        let (p, d) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert_eq!(p.status(), Status::Pass, "{p:#?}");
        let spec = &d.joints[0];
        let tol = size_tolerance(&spec.sizing);
        let e = crate::material::material_by_ident("pla")
            .unwrap()
            .mechanical
            .youngs_modulus
            .value;
        let f = snap_numbers_with(&spec.dims, spec.kind, tol, tol, e);
        let (_, c, _) = section_worst(&spec.dims, spec.kind, tol, true);
        let l = spec.dims.finger_len - tol;
        let plain = 3.0 * f.deflection * c / (l * l);
        assert!(
            f.strain > plain * 1.01,
            "moment + friction must raise it: {} vs {plain}",
            f.strain
        );
        let eps = design_strain(spec.style, spec.sized_for).unwrap();
        assert!(
            f.strain <= SIZING_STRAIN_MARGIN * eps + 1e-12,
            "{} > 0.8 × {eps}",
            f.strain
        );
        assert!(
            f.pullout >= SIZING_HOLD_MARGIN * spec.hold - 1e-12,
            "{} < 1.25 × {}",
            f.pullout,
            spec.hold
        );
        assert!(
            f.insertion <= SIZING_INSERT_MARGIN * spec.max_insert + 1e-9,
            "{} > 0.8 × {}",
            f.insertion,
            spec.max_insert
        );
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap",
            "a.material = pla;",
        ));
        let e0722 = r
            .diagnostics
            .iter()
            .find(|x| x.code.as_deref() == Some("E0722"))
            .expect("E0722 for an unnamed-material snap ball");
        assert!(
            e0722.message.contains("name the fingers' material") && e0722.message.contains("≤ 40N"),
            "{}",
            e0722.message
        );
    }

    #[test]
    fn a_hanging_snap_joint_on_the_default_hold_warns_and_a_set_hold_does_not() {
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(
            codes(&r).contains(&"W0722".to_string()),
            "{:?}",
            r.diagnostics
        );
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla, 0.4N",
            "a.material = pla;",
        ));
        assert!(
            !codes(&r).contains(&"W0722".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn features_built_in_but_never_joined_are_reported() {
        let one = "fn main() { process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                   let a = fuse(box(30mm, 30mm, 4mm), move(j.socket, 15mm, 15mm, 4mm + j.receiver_bottom)); emit a; }";
        let r = compile(one);
        assert!(
            codes(&r).contains(&"W0723".to_string()),
            "{:?}",
            r.diagnostics
        );
        let d = r.design.expect("design");
        let rep = report(&d, &mut crate::geom::StubBackend::new());
        assert!(rep.rows.is_empty());
        assert!(!rep.is_empty());
        assert_eq!(rep.unjoined.len(), 1, "{rep:?}");
        assert_eq!(rep.unjoined[0].feature, "socket");
        assert_eq!(rep.status(), Status::Indeterminate);
        assert!(
            rep.render_table()
                .contains("unjoined `socket` of a ball keyed Ø10mm: INDETERMINATE"),
            "{}",
            rep.render_table()
        );
        let both = "struct Pad { w: Length }
                    fn main() { process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                    let a = fuse(box(30mm, 30mm, 4mm), move(j.socket, 15mm, 15mm, 4mm + j.receiver_bottom)); \
                    let b = fuse(move(box(30mm, 30mm, 3mm), 0mm, 0mm, 4mm + j.receiver_bottom + j.mover_top), \
                                 move(j.ball, 15mm, 15mm, 4mm + j.receiver_bottom)); \
                    let la = move(box(1mm, 1mm, 1mm), 0mm, 0mm, 4mm); \
                    provide(a.top, Pad { w: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 0mm)); \
                    provide(b.bottom, Pad { w: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 0mm)); \
                    glue(a.top, b.bottom); \
                    emit assembly(a, b); }";
        let r = compile(both);
        assert!(
            codes(&r).contains(&"E0738".to_string()),
            "{:?}",
            r.diagnostics
        );
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let c = codes(&r);
        assert!(
            !c.contains(&"W0723".to_string()) && !c.contains(&"E0738".to_string()),
            "{c:?}"
        );
    }

    #[test]
    fn retention_is_checked_up_to_the_physical_stop() {
        let (p, _) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        let reach = p.reach.expect("a ball has a reach");
        assert!(
            reach.stop > 20f64.to_radians() && reach.escape.is_none(),
            "{reach:?}"
        );
        let src = ball_src("process fdm;", "10mm, 0deg, 45deg, keyed", "");
        let (p, d) = proof_of(&src);
        let reach = p.reach.clone().expect("a ball has a reach");
        assert!(
            reach.stop > 10f64.to_radians() && reach.escape.is_none(),
            "{reach:?}"
        );
        let r = compile(&src);
        assert!(codes(&r).contains(&"W0720".to_string()));
        let _ = d;
    }

    #[test]
    fn the_joint_spec_is_deterministic() {
        let src = ball_src(
            "process fdm;",
            "10mm, 25deg, 360deg, snap, pla",
            "a.material = pla;",
        );
        let a = format!("{:?}", compile(&src).design);
        let b = format!("{:?}", compile(&src).design);
        assert_eq!(a, b);
    }

    /// `ball_at`: where the ball's part is modelled.
    fn two_emits(ball_at: &str, emits: &str) -> String {
        format!(
            "fn main() {{ process fdm;
                let j = ball_joint(14mm, 20deg, 90deg, snap, pla, 0.25N, 50N);
                let s = move(j.socket, 30mm, 20mm, 8mm + j.receiver_bottom);
                let plate = fuse(box(60mm, 40mm, 8mm), s);
                let ball = {ball_at};
                let k = fuse(move(box(30mm, 12mm, 5mm), -15mm, -6mm, j.mover_top), ball);
                joint(s, ball);
                {emits}
            }}"
        )
    }

    #[test]
    fn a_second_emit_keeps_every_joint_proven_in_its_own_deliverable() {
        let one = two_emits(
            "j.ball",
            "let c = assembly(plate, k); c.material = pla; emit c;",
        );
        for src in [
            two_emits(
                "j.ball",
                "let c = assembly(plate, k); c.material = pla; emit c; \
                 emit cylinder(10mm, 10mm, datum_z());",
            ),
            two_emits(
                "j.ball",
                "let pin = cylinder(10mm, 10mm, datum_z()); emit pin; \
                 let c = assembly(plate, k); c.material = pla; emit c; \
                 emit cylinder(4mm, 4mm, datum_z());",
            ),
        ] {
            let r = compile(&src);
            assert!(r.accepted(), "{:?}", r.diagnostics);
            assert!(
                !codes(&r).contains(&"E0723".to_string()),
                "{:?}",
                r.diagnostics
            );
            let d = r.design.as_ref().unwrap();
            let roots: Vec<ShapeId> = r.emits.iter().filter_map(|e| e.shape).collect();
            let graphs = deliverable_graphs(d, &roots);
            let sites = joint_sites_over(d, &graphs);
            assert_eq!(sites.len(), 1);
            let site = &sites[0];
            assert!(site.receiver.is_some() && site.mover.is_some(), "{site:?}");
            assert_eq!(site.names, ("plate".to_string(), "k".to_string()));
            let single = compile(&one);
            let sd = single.design.as_ref().unwrap();
            let ssite = &joint_sites(sd, &crate::assembly::build_graph(sd))[0];
            let spec = &d.joints[site.joint];
            assert_eq!(
                prove_analytic(spec, site),
                prove_analytic(&sd.joints[ssite.joint], ssite)
            );
            assert_eq!(site.receiver_axis, ssite.receiver_axis);
            let g = &graphs[site.scope];
            let solved = crate::assembly::solve(d, g);
            let ssolved = crate::assembly::solve(sd, &crate::assembly::build_graph(sd));
            assert_eq!(solved.placements, ssolved.placements);
        }
    }

    #[test]
    fn a_joint_placed_by_its_connector_in_an_earlier_emit_is_solved_in_that_deliverable() {
        let src = two_emits(
            "j.ball",
            "let c = assembly(plate, k); c.material = pla; emit c; \
             emit cylinder(10mm, 10mm, datum_z());",
        );
        let r = compile(&src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.as_ref().unwrap();
        let roots: Vec<ShapeId> = r.emits.iter().filter_map(|e| e.shape).collect();
        let c = roots[0];
        assert_ne!(crate::history::assembly_root(d), Some(c));
        let scoped = scoped_design(d, Some(c));
        assert_eq!(crate::history::assembly_root(&scoped), Some(c));
        let g = crate::assembly::build_graph(&scoped);
        assert_eq!(g, crate::assembly::build_graph_for(d, c));
        let solved = crate::assembly::solve(&scoped, &g);
        let k = solved.placement(1).expect("the ball part is placed");
        // (30, 20, 8 + receiver_bottom)
        assert!(
            (k.trans[0] - 30.0).abs() < 1e-9 && (k.trans[1] - 20.0).abs() < 1e-9,
            "{k:?}"
        );
        assert_eq!(format!("{:?}", scoped_design(d, None)), format!("{d:?}"));
    }

    #[test]
    fn joint_features_in_two_separate_deliverables_are_unjoined() {
        let src = two_emits(
            "j.ball",
            "plate.material = pla; k.material = pla; emit plate; emit k;",
        );
        let r = compile(&src);
        assert!(
            codes(&r).contains(&"E0723".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_print_orientation_decides_whether_snap_fingers_bend_across_layers() {
        let proof = |extra: &str| {
            proof_of(&ball_src(
                "process fdm;",
                "10mm, 20deg, 360deg, snap, pla",
                &format!("a.material = pla; {extra}"),
            ))
            .0
        };
        let flat = proof("");
        let upside_down = proof("a.print_up = (0, 0, -1);");
        let on_its_side = proof("a.print_up = (1, 0, 0);");
        let layer = |p: &AnalyticProof| p.assembleable.detail.clone();
        assert!(layer(&flat).contains("across layers"), "{}", layer(&flat));
        assert_eq!(
            upside_down, flat,
            "turning it over keeps the layers across the fingers"
        );
        assert!(
            layer(&on_its_side).contains("in the layer plane"),
            "{}",
            layer(&on_its_side)
        );
        let (a, b) = (flat.snap.unwrap(), on_its_side.snap.unwrap());
        assert!(
            b.permissible > a.permissible,
            "{} vs {}",
            b.permissible,
            a.permissible
        );
        assert_eq!(a.strain, b.strain);
    }

    #[test]
    fn a_second_emit_still_checks_an_earlier_deliverables_located_frames() {
        let src = |extra: &str| {
            format!(
                "struct Hole {{ d: Length }}
                fn main() {{ emit plates(); {extra} }}
                fn plates() -> Part {{
                    let axis: Axis = datum_z();
                    let base = box(60.0mm, 30.0mm, 6.0mm);
                    let h1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 6.0mm);
                    let h2 = move(cylinder(3.0mm, 1.0mm, axis), 50.0mm, 15.0mm, 6.0mm);
                    provide(base.h1, Hole {{ d: 3.0mm }}, h1);
                    provide(base.h2, Hole {{ d: 3.0mm }}, h2);
                    let lid = box(60.0mm, 30.0mm, 2.0mm);
                    let k1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 0.0mm);
                    let k2 = move(cylinder(3.0mm, 1.0mm, axis), 49.5mm, 15.0mm, 0.0mm);
                    provide(lid.h1, Hole {{ d: 3.0mm }}, k1);
                    provide(lid.h2, Hole {{ d: 3.0mm }}, k2);
                    bolt(base.h1, lid.h1, cap_screw(M3, 10));
                    bolt(base.h2, lid.h2, cap_screw(M3, 10));
                    return assembly(base, lid);
                }}"
            )
        };
        let e0365 = |r: &crate::pipeline::CompileResult| {
            r.diagnostics
                .iter()
                .filter(|d| d.code.as_deref() == Some("E0365"))
                .count()
        };
        let alone = compile(&src(""));
        assert_eq!(e0365(&alone), 1, "{:?}", alone.diagnostics);
        let two = compile(&src("emit box(1mm, 1mm, 1mm);"));
        assert_eq!(e0365(&two), 1, "{:?}", two.diagnostics);
        assert!(!two.accepted());
    }
}
