//! Active `DesignBuilder` context stack and all IR-constructing primitives.
//!
//! Python functions decorated with `@part` / `@assembly` (or blocks inside
//! `with datum.DesignContext(...)`) push a [`DesignBuilder`] onto a thread-local
//! stack. Every geometry primitive, profile, path, boolean, transform, standard part,
//! interface, connector, requirement, and obligation appends to the active builder's
//! [`datum_core::ir::Design`], records its symbolic slot bindings in [`ParamTracker`],
//! and tags its IR node with the caller's Python [`Span`] via [`SourceRegistry`].

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicU64, Ordering};

use datum_core::diag::{Diagnostic, SourceMap};
use datum_core::ir::{
    CompareOp, Connection, Connector, ConnectorKind, Design, Ensure, FaceRef, FilletRadii,
    FitSymbol, Interface, MechJoint, MechKind, Metric, NameSite, Obligation, ObligationPredicate,
    PartKind, PartName, Path, PathId, PointPathUp, Profile, ProfileId, Requirement, ShapeId,
    ShapeKind, Signature, SubShapeKind, SubShapeRef,
};
use datum_core::material::material_by_ident;
use datum_core::param::slots::{
    ConnectorField, Coord, InterfaceField, PathField, ProfileField, ShapeField, Slot,
};
use datum_core::param::{GuardKind, ParamRecord};
use datum_core::process::{seed_targets, BuiltinProcess};
use datum_core::span::Span;
use datum_core::standard;
use datum_core::units::{Dimension, Quantity};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;

use crate::param::ParamTracker;
use crate::quantity::{extract_condition, PyQuantity};
use crate::solid::{PyInterface, PyMetricExpr, PyPath, PyProfile, PySolid, PyStandardPart};
use crate::source::SourceRegistry;

static NEXT_BUILDER_ID: AtomicU64 = AtomicU64::new(1);

/// In-flight state while constructing a `Design` from Python.
pub struct DesignBuilder {
    pub id: u64,
    pub design: Design,
    pub tracker: ParamTracker,
    pub sources: SourceRegistry,
    /// Diagnostics collected during construction (e.g. E0707 conflicting material/process,
    /// E0773/E0774 invalid mechanism joint range/fit).
    pub diagnostics: Vec<Diagnostic>,
}

impl DesignBuilder {
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        let mut design = Design::default();
        design.targets = seed_targets();
        DesignBuilder {
            id: NEXT_BUILDER_ID.fetch_add(1, Ordering::Relaxed),
            design,
            tracker: ParamTracker::new(name.clone()),
            sources: SourceRegistry::new(name),
            diagnostics: Vec::new(),
        }
    }

    pub fn capture_span(&mut self, py: Python<'_>) -> Span {
        self.sources.capture_span(py)
    }

    /// Allocate a fresh `+Z` datum axis node for each shape (matching inline `datum_z()`).
    pub fn datum_z(&mut self, span: Span) -> ShapeId {
        self.design.add_shape(ShapeKind::Axis, span, Vec::new())
    }

    /// Bind a `ShapeField` slot on `shape` from `qty`.
    pub fn bind_shape(&mut self, shape: ShapeId, field: ShapeField, qty: &PyQuantity, span: Span) {
        let sym = qty.sym_for(self.id);
        self.tracker.bind(Slot::Shape { shape, field }, sym, span);
    }

    /// Bind a `ProfileField` slot on `profile` from `qty`.
    pub fn bind_profile(
        &mut self,
        profile: ProfileId,
        field: ProfileField,
        qty: &PyQuantity,
        span: Span,
    ) {
        let sym = qty.sym_for(self.id);
        self.tracker
            .bind(Slot::Profile { profile, field }, sym, span);
    }

    /// Bind a `PathField` slot on `path` from `qty`.
    pub fn bind_path(&mut self, path: PathId, field: PathField, qty: &PyQuantity, span: Span) {
        let sym = qty.sym_for(self.id);
        self.tracker.bind(Slot::Path { path, field }, sym, span);
    }

    /// Collect all shape IDs reachable from `roots` (for attributing assembly connectors).
    pub fn shape_subtrees(&self, roots: &[ShapeId]) -> BTreeSet<ShapeId> {
        let mut seen = BTreeSet::new();
        let mut stack = roots.to_vec();
        while let Some(id) = stack.pop() {
            if !seen.insert(id) {
                continue;
            }
            if let Some(s) = self.design.shapes.get(id.0) {
                stack.extend(s.inputs.iter().copied());
            }
        }
        seen
    }

    /// Carry the `name` forward from a base solid onto a modified solid (`cut`, `fillet`, `chamfer`,
    /// `move`, `bore_hole`, etc.) so `plate.name = "plate"; plate -= hole(...)` works naturally in
    /// Python without leaving duplicate names on intermediate blanks. (Its material and process are
    /// kept by the design itself, as in `.datum`.)
    pub fn carry_name(&mut self, from: ShapeId, to: ShapeId) {
        if let Some(name) = self.design.part_names.remove(&from) {
            self.design.part_names.entry(to).or_insert(name);
        }
    }

    /// Finalize into `(Design, root, SourceMap, diagnostics)` with `design.param` populated.
    pub fn finish(mut self, root: ShapeId) -> (Design, ShapeId, SourceMap, Vec<Diagnostic>) {
        self.design.scope_root = Some(root);
        let record: ParamRecord = self.tracker.finish(&self.design);
        self.design.param = Some(record);
        let source_map = self.sources.to_source_map();
        (self.design, root, source_map, self.diagnostics)
    }
}

thread_local! {
    static BUILDER_STACK: RefCell<Vec<DesignBuilder>> = const { RefCell::new(Vec::new()) };
}

/// Push a new active [`DesignBuilder`] onto the thread-local stack, returning its ID.
pub fn push_builder(name: impl Into<String>) -> u64 {
    let b = DesignBuilder::new(name);
    let id = b.id;
    BUILDER_STACK.with(|s| s.borrow_mut().push(b));
    id
}

/// Pop the top [`DesignBuilder`] from the thread-local stack.
pub fn pop_builder() -> Option<DesignBuilder> {
    BUILDER_STACK.with(|s| s.borrow_mut().pop())
}

/// Access the currently active [`DesignBuilder`], returning a Python `RuntimeError` if
/// called outside a `@part` / `@assembly` / `DesignContext`.
pub fn with_active_builder<R>(f: impl FnOnce(&mut DesignBuilder) -> PyResult<R>) -> PyResult<R> {
    BUILDER_STACK.with(|s| {
        let mut stack = s.borrow_mut();
        let top = stack.last_mut().ok_or_else(|| {
            PyRuntimeError::new_err(
                "no active datum design context; wrap your modeling function with @part or @assembly, \
                 or use `with datum.DesignContext():`",
            )
        })?;
        f(top)
    })
}

/// Access the active builder ONLY if its ID equals `builder_id`.
pub fn with_active_builder_if_id<R>(
    builder_id: u64,
    f: impl FnOnce(&mut DesignBuilder) -> R,
) -> Option<R> {
    BUILDER_STACK.with(|s| {
        let mut stack = s.borrow_mut();
        let top = stack.last_mut()?;
        if top.id == builder_id {
            Some(f(top))
        } else {
            None
        }
    })
}

/// Verify that a `ShapeId` belongs to the active builder.
pub fn check_solid_builder(solid: &PySolid, bldr: &DesignBuilder) -> PyResult<ShapeId> {
    if solid.builder_id != bldr.id {
        return Err(PyValueError::new_err(
            "Solid belongs to a different design context (build helper solids inside the active @part/@assembly)",
        ));
    }
    Ok(solid.id)
}

pub fn check_profile_builder(profile: &PyProfile, bldr: &DesignBuilder) -> PyResult<ProfileId> {
    if profile.builder_id != bldr.id {
        return Err(PyValueError::new_err(
            "Profile belongs to a different design context",
        ));
    }
    Ok(profile.id)
}

pub fn check_path_builder(path: &PyPath, bldr: &DesignBuilder) -> PyResult<PathId> {
    if path.builder_id != bldr.id {
        return Err(PyValueError::new_err(
            "Path belongs to a different design context",
        ));
    }
    Ok(path.id)
}

// ---------------------------------------------------------------------------
// Primitive solid builders
// ---------------------------------------------------------------------------

#[pyfunction]
pub fn make_box(
    py: Python<'_>,
    dx: &Bound<'_, PyAny>,
    dy: &Bound<'_, PyAny>,
    dz: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qx = PyQuantity::from_py(dx)?.expect_dim(Dimension::Length, "box dx")?;
    let qy = PyQuantity::from_py(dy)?.expect_dim(Dimension::Length, "box dy")?;
    let qz = PyQuantity::from_py(dz)?.expect_dim(Dimension::Length, "box dz")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Box {
                dx: qx.inner,
                dy: qy.inner,
                dz: qz.inner,
            },
            span,
            Vec::new(),
        );
        b.bind_shape(id, ShapeField::Dx, &qx, span);
        b.bind_shape(id, ShapeField::Dy, &qy, span);
        b.bind_shape(id, ShapeField::Dz, &qz, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_cylinder(
    py: Python<'_>,
    diameter: &Bound<'_, PyAny>,
    height: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qd = PyQuantity::from_py(diameter)?.expect_dim(Dimension::Length, "cylinder diameter")?;
    let qh = PyQuantity::from_py(height)?.expect_dim(Dimension::Length, "cylinder height")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::Cylinder {
                diameter: qd.inner,
                height: qh.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(id, ShapeField::Diameter, &qd, span);
        b.bind_shape(id, ShapeField::Height, &qh, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_cone(
    py: Python<'_>,
    base_diameter: &Bound<'_, PyAny>,
    top_diameter: &Bound<'_, PyAny>,
    height: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qb =
        PyQuantity::from_py(base_diameter)?.expect_dim(Dimension::Length, "cone base_diameter")?;
    let qt =
        PyQuantity::from_py(top_diameter)?.expect_dim(Dimension::Length, "cone top_diameter")?;
    let qh = PyQuantity::from_py(height)?.expect_dim(Dimension::Length, "cone height")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::Cone {
                base_diameter: qb.inner,
                top_diameter: qt.inner,
                height: qh.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(id, ShapeField::BaseDiameter, &qb, span);
        b.bind_shape(id, ShapeField::TopDiameter, &qt, span);
        b.bind_shape(id, ShapeField::Height, &qh, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_sphere(py: Python<'_>, diameter: &Bound<'_, PyAny>) -> PyResult<PySolid> {
    let qd = PyQuantity::from_py(diameter)?.expect_dim(Dimension::Length, "sphere diameter")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::Sphere { diameter: qd.inner }, span, Vec::new());
        b.bind_shape(id, ShapeField::Diameter, &qd, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_revolve_rect(
    py: Python<'_>,
    width: &Bound<'_, PyAny>,
    height: &Bound<'_, PyAny>,
    angle: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qw = PyQuantity::from_py(width)?.expect_dim(Dimension::Length, "revolve width")?;
    let qh = PyQuantity::from_py(height)?.expect_dim(Dimension::Length, "revolve height")?;
    let qa = PyQuantity::from_py(angle)?.expect_dim(Dimension::Angle, "revolve angle")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::Revolve {
                width: qw.inner,
                height: qh.inner,
                angle: qa.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(id, ShapeField::Width, &qw, span);
        b.bind_shape(id, ShapeField::Height, &qh, span);
        b.bind_shape(id, ShapeField::Angle, &qa, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
#[pyo3(signature = (profile, angle, axis_offset=None))]
pub fn make_revolve_profile(
    py: Python<'_>,
    profile: &PyProfile,
    angle: &Bound<'_, PyAny>,
    axis_offset: Option<&Bound<'_, PyAny>>,
) -> PyResult<PySolid> {
    let qa = PyQuantity::from_py(angle)?.expect_dim(Dimension::Angle, "revolve_profile angle")?;
    let qo = match axis_offset {
        Some(o) => PyQuantity::from_py(o)?.expect_dim(Dimension::Length, "axis_offset")?,
        None => PyQuantity::constant(Quantity::mm(0.0)),
    };
    with_active_builder(|b| {
        let pid = check_profile_builder(profile, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::RevolveProfile {
                profile: pid,
                angle: qa.inner,
                axis_offset: qo.inner,
            },
            span,
            Vec::new(),
        );
        b.bind_shape(id, ShapeField::Angle, &qa, span);
        b.bind_shape(id, ShapeField::AxisOffset, &qo, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
#[pyo3(signature = (module, teeth, pressure_angle, width, helix_angle=None))]
pub fn make_gear(
    py: Python<'_>,
    module: &Bound<'_, PyAny>,
    teeth: &Bound<'_, PyAny>,
    pressure_angle: &Bound<'_, PyAny>,
    width: &Bound<'_, PyAny>,
    helix_angle: Option<&Bound<'_, PyAny>>,
) -> PyResult<PySolid> {
    let qm = PyQuantity::from_py(module)?.expect_dim(Dimension::Length, "gear module")?;
    let qt = PyQuantity::from_py(teeth)?.expect_dim(Dimension::Count, "gear teeth")?;
    let qpa =
        PyQuantity::from_py(pressure_angle)?.expect_dim(Dimension::Angle, "gear pressure_angle")?;
    let qw = PyQuantity::from_py(width)?.expect_dim(Dimension::Length, "gear width")?;
    let qh = match helix_angle {
        Some(h) => PyQuantity::from_py(h)?.expect_dim(Dimension::Angle, "gear helix_angle")?,
        None => PyQuantity::constant(Quantity::new(0.0, Dimension::Angle)),
    };
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Gear {
                module: qm.inner,
                teeth: qt.inner,
                pressure_angle: qpa.inner,
                width: qw.inner,
                helix_angle: qh.inner,
                backlash: None,
            },
            span,
            Vec::new(),
        );
        b.bind_shape(id, ShapeField::Module, &qm, span);
        b.bind_shape(id, ShapeField::Teeth, &qt, span);
        b.bind_shape(id, ShapeField::PressureAngle, &qpa, span);
        b.bind_shape(id, ShapeField::Width, &qw, span);
        b.bind_shape(id, ShapeField::HelixAngle, &qh, span);
        Ok(PySolid::new(b.id, id))
    })
}

// ---------------------------------------------------------------------------
// 2D Profiles & 3D Paths + Extrude / Sweep / Loft
// ---------------------------------------------------------------------------

#[pyfunction]
pub fn make_rect_profile(
    py: Python<'_>,
    w: &Bound<'_, PyAny>,
    h: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qw = PyQuantity::from_py(w)?.expect_dim(Dimension::Length, "rect_profile w")?;
    let qh = PyQuantity::from_py(h)?.expect_dim(Dimension::Length, "rect_profile h")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Rect {
            w: qw.inner,
            h: qh.inner,
        });
        b.bind_profile(pid, ProfileField::W, &qw, span);
        b.bind_profile(pid, ProfileField::H, &qh, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_circle_profile(py: Python<'_>, d: &Bound<'_, PyAny>) -> PyResult<PyProfile> {
    let qd = PyQuantity::from_py(d)?.expect_dim(Dimension::Length, "circle_profile d")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Circle { d: qd.inner });
        b.bind_profile(pid, ProfileField::D, &qd, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_ellipse_profile(
    py: Python<'_>,
    w: &Bound<'_, PyAny>,
    h: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qw = PyQuantity::from_py(w)?.expect_dim(Dimension::Length, "ellipse_profile w")?;
    let qh = PyQuantity::from_py(h)?.expect_dim(Dimension::Length, "ellipse_profile h")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Ellipse {
            w: qw.inner,
            h: qh.inner,
        });
        b.bind_profile(pid, ProfileField::W, &qw, span);
        b.bind_profile(pid, ProfileField::H, &qh, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_regular_profile(
    py: Python<'_>,
    n: &Bound<'_, PyAny>,
    across_flats: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qn = PyQuantity::from_py(n)?.expect_dim(Dimension::Count, "regular_profile n")?;
    let qaf = PyQuantity::from_py(across_flats)?
        .expect_dim(Dimension::Length, "regular_profile across_flats")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Regular {
            n: qn.inner,
            across_flats: qaf.inner,
        });
        b.bind_profile(pid, ProfileField::N, &qn, span);
        b.bind_profile(pid, ProfileField::AcrossFlats, &qaf, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_rounded_rect_profile(
    py: Python<'_>,
    w: &Bound<'_, PyAny>,
    h: &Bound<'_, PyAny>,
    r: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qw = PyQuantity::from_py(w)?.expect_dim(Dimension::Length, "rounded_rect_profile w")?;
    let qh = PyQuantity::from_py(h)?.expect_dim(Dimension::Length, "rounded_rect_profile h")?;
    let qr = PyQuantity::from_py(r)?.expect_dim(Dimension::Length, "rounded_rect_profile r")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::RoundedRect {
            w: qw.inner,
            h: qh.inner,
            r: qr.inner,
        });
        b.bind_profile(pid, ProfileField::W, &qw, span);
        b.bind_profile(pid, ProfileField::H, &qh, span);
        b.bind_profile(pid, ProfileField::R, &qr, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_polygon_profile(
    py: Python<'_>,
    points: Vec<(Bound<'_, PyAny>, Bound<'_, PyAny>)>,
) -> PyResult<PyProfile> {
    let mut parsed = Vec::with_capacity(points.len());
    for (x, y) in points {
        let qx = PyQuantity::from_py(&x)?.expect_dim(Dimension::Length, "polygon x")?;
        let qy = PyQuantity::from_py(&y)?.expect_dim(Dimension::Length, "polygon y")?;
        parsed.push((qx, qy));
    }
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pts = parsed.iter().map(|(x, y)| (x.inner, y.inner)).collect();
        let pid = b.design.add_profile(Profile::Polygon { points: pts });
        for (index, (qx, qy)) in parsed.iter().enumerate() {
            b.bind_profile(
                pid,
                ProfileField::Point {
                    index,
                    coord: Coord::X,
                },
                qx,
                span,
            );
            b.bind_profile(
                pid,
                ProfileField::Point {
                    index,
                    coord: Coord::Y,
                },
                qy,
                span,
            );
        }
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_offset_profile(
    py: Python<'_>,
    base: &PyProfile,
    distance: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qd = PyQuantity::from_py(distance)?.expect_dim(Dimension::Length, "offset distance")?;
    with_active_builder(|b| {
        let base_id = check_profile_builder(base, b)?;
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Offset {
            base: base_id,
            distance: qd.inner,
        });
        b.bind_profile(pid, ProfileField::Distance, &qd, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_fillet_profile(
    py: Python<'_>,
    base: &PyProfile,
    radius: &Bound<'_, PyAny>,
) -> PyResult<PyProfile> {
    let qr = PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "fillet_profile radius")?;
    with_active_builder(|b| {
        let base_id = check_profile_builder(base, b)?;
        let span = b.capture_span(py);
        let pid = b.design.add_profile(Profile::Fillet {
            base: base_id,
            radii: FilletRadii::Uniform(qr.inner),
        });
        b.bind_profile(pid, ProfileField::Radius { corner: None }, &qr, span);
        Ok(PyProfile::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_arc_path(
    py: Python<'_>,
    radius: &Bound<'_, PyAny>,
    angle: &Bound<'_, PyAny>,
) -> PyResult<PyPath> {
    let qr = PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "arc_path radius")?;
    let qa = PyQuantity::from_py(angle)?.expect_dim(Dimension::Angle, "arc_path angle")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_path(Path::Arc {
            radius: qr.inner,
            angle: qa.inner,
        });
        b.bind_path(pid, PathField::Radius, &qr, span);
        b.bind_path(pid, PathField::Angle, &qa, span);
        Ok(PyPath::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_helix_path(
    py: Python<'_>,
    radius: &Bound<'_, PyAny>,
    pitch: &Bound<'_, PyAny>,
    turns: &Bound<'_, PyAny>,
) -> PyResult<PyPath> {
    let qr = PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "helix_path radius")?;
    let qp = PyQuantity::from_py(pitch)?.expect_dim(Dimension::Length, "helix_path pitch")?;
    let qt = PyQuantity::from_py(turns)?.expect_dim(Dimension::Count, "helix_path turns")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pid = b.design.add_path(Path::Helix {
            radius: qr.inner,
            pitch: qp.inner,
            turns: qt.inner,
        });
        b.bind_path(pid, PathField::Radius, &qr, span);
        b.bind_path(pid, PathField::Pitch, &qp, span);
        b.bind_path(pid, PathField::Turns, &qt, span);
        Ok(PyPath::new(b.id, pid))
    })
}

#[pyfunction]
#[pyo3(signature = (points, up=None, closed=false))]
pub fn make_point_path(
    py: Python<'_>,
    points: Vec<(Bound<'_, PyAny>, Bound<'_, PyAny>, Bound<'_, PyAny>)>,
    up: Option<(Bound<'_, PyAny>, Bound<'_, PyAny>, Bound<'_, PyAny>)>,
    closed: bool,
) -> PyResult<PyPath> {
    let mut parsed = Vec::with_capacity(points.len());
    for (x, y, z) in points {
        let qx = PyQuantity::from_py(&x)?.expect_dim(Dimension::Length, "point_path x")?;
        let qy = PyQuantity::from_py(&y)?.expect_dim(Dimension::Length, "point_path y")?;
        let qz = PyQuantity::from_py(&z)?.expect_dim(Dimension::Length, "point_path z")?;
        parsed.push((qx, qy, qz));
    }
    let up_q = match up {
        Some((ux, uy, uz)) => (
            PyQuantity::from_py(&ux)?.expect_dim(Dimension::Count, "up x")?,
            PyQuantity::from_py(&uy)?.expect_dim(Dimension::Count, "up y")?,
            PyQuantity::from_py(&uz)?.expect_dim(Dimension::Count, "up z")?,
        ),
        None => (
            PyQuantity::constant(Quantity::count(0.0)),
            PyQuantity::constant(Quantity::count(0.0)),
            PyQuantity::constant(Quantity::count(1.0)),
        ),
    };
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let pts = parsed
            .iter()
            .map(|(x, y, z)| (x.inner, y.inner, z.inner))
            .collect();
        let pid = b.design.add_path(Path::Points {
            points: pts,
            closed,
            up: PointPathUp::Fixed((up_q.0.inner, up_q.1.inner, up_q.2.inner)),
        });
        for (index, (qx, qy, qz)) in parsed.iter().enumerate() {
            b.bind_path(
                pid,
                PathField::Point {
                    index,
                    coord: Coord::X,
                },
                qx,
                span,
            );
            b.bind_path(
                pid,
                PathField::Point {
                    index,
                    coord: Coord::Y,
                },
                qy,
                span,
            );
            b.bind_path(
                pid,
                PathField::Point {
                    index,
                    coord: Coord::Z,
                },
                qz,
                span,
            );
        }
        b.bind_path(
            pid,
            PathField::Up {
                index: None,
                coord: Coord::X,
            },
            &up_q.0,
            span,
        );
        b.bind_path(
            pid,
            PathField::Up {
                index: None,
                coord: Coord::Y,
            },
            &up_q.1,
            span,
        );
        b.bind_path(
            pid,
            PathField::Up {
                index: None,
                coord: Coord::Z,
            },
            &up_q.2,
            span,
        );
        Ok(PyPath::new(b.id, pid))
    })
}

#[pyfunction]
pub fn make_extrude(
    py: Python<'_>,
    profile: &PyProfile,
    height: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qh = PyQuantity::from_py(height)?.expect_dim(Dimension::Length, "extrude height")?;
    with_active_builder(|b| {
        let pid = check_profile_builder(profile, b)?;
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::Extrude {
                profile: pid,
                height: qh.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(id, ShapeField::Height, &qh, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_sweep(py: Python<'_>, profile: &PyProfile, path: &PyPath) -> PyResult<PySolid> {
    with_active_builder(|b| {
        let pid = check_profile_builder(profile, b)?;
        let path_id = check_path_builder(path, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Sweep {
                profile: pid,
                path: path_id,
            },
            span,
            Vec::new(),
        );
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_loft(
    py: Python<'_>,
    profiles: Vec<PyProfile>,
    height: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qh = PyQuantity::from_py(height)?.expect_dim(Dimension::Length, "loft height")?;
    with_active_builder(|b| {
        let mut pids = Vec::with_capacity(profiles.len());
        for p in &profiles {
            pids.push(check_profile_builder(p, b)?);
        }
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::Loft {
                profiles: pids,
                height: qh.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(id, ShapeField::Height, &qh, span);
        Ok(PySolid::new(b.id, id))
    })
}

// ---------------------------------------------------------------------------
// Booleans, Transforms & Feature Modifiers
// ---------------------------------------------------------------------------

/// Resolve a cut tool (either a [`PySolid`] or a [`crate::solid::PyThroughHole`]) into
/// a concrete `ShapeId` inside `b`, sizing a through-hole dynamically to the target's Z span.
fn resolve_cut_tool(
    b: &mut DesignBuilder,
    base_id: ShapeId,
    tool: &Bound<'_, PyAny>,
) -> PyResult<ShapeId> {
    if let Ok(solid) = tool.extract::<PySolid>() {
        return check_solid_builder(&solid, b);
    }
    if let Ok(hole) = tool.extract::<crate::solid::PyThroughHole>() {
        if hole.builder_id != b.id {
            return Err(PyValueError::new_err(
                "ThroughHole belongs to a different design context",
            ));
        }
        let span = hole.span;
        let (z_min, z_max) =
            datum_core::history::bore_span(&b.design, base_id).unwrap_or((-10_000.0, 10_000.0));
        let margin = 1.0_f64;
        let h_val = (z_max - z_min) + 2.0 * margin;
        let z0_val = z_min - margin;

        // Preserve symbolic height when the base's Z extent is a single tracked slot with no Z shift.
        let h_qty = if let Some((z_moves, height_slot)) =
            datum_core::history::shape_z_slots(&b.design, base_id)
        {
            if z_moves.is_empty() {
                if let Some(hsym) = b.tracker.sym_of(&height_slot) {
                    let raw_h = Quantity::mm(z_max - z_min);
                    let two = Quantity::mm(2.0 * margin);
                    let total = Quantity::mm(h_val);
                    let sym = b.tracker.combine(
                        crate::param::TrackOp::Add,
                        &[(raw_h, hsym), (two, datum_core::param::Sym::Const)],
                        total,
                    );
                    PyQuantity::tracked(total, b.id, sym)
                } else {
                    PyQuantity::constant(Quantity::mm(h_val))
                }
            } else {
                PyQuantity::constant(Quantity::mm(h_val))
            }
        } else {
            PyQuantity::constant(Quantity::mm(h_val))
        };
        let z0_qty = PyQuantity::constant(Quantity::mm(z0_val));

        let axis = b.datum_z(span);
        let cyl_id = b.design.add_shape(
            ShapeKind::Cylinder {
                diameter: hole.diameter.inner,
                height: h_qty.inner,
            },
            span,
            vec![axis],
        );
        b.bind_shape(cyl_id, ShapeField::Diameter, &hole.diameter, span);
        b.bind_shape(cyl_id, ShapeField::Height, &h_qty, span);

        let moved_id = b.design.add_shape(
            ShapeKind::Translate {
                dx: hole.x.inner,
                dy: hole.y.inner,
                dz: z0_qty.inner,
            },
            span,
            vec![cyl_id],
        );
        b.bind_shape(moved_id, ShapeField::Dx, &hole.x, span);
        b.bind_shape(moved_id, ShapeField::Dy, &hole.y, span);
        b.bind_shape(moved_id, ShapeField::Dz, &z0_qty, span);
        return Ok(moved_id);
    }
    Err(PyValueError::new_err(
        "cut tool must be a Solid or ThroughHole (from hole())",
    ))
}

#[pyfunction]
pub fn make_through_hole(
    py: Python<'_>,
    diameter: &Bound<'_, PyAny>,
    x: &Bound<'_, PyAny>,
    y: &Bound<'_, PyAny>,
) -> PyResult<crate::solid::PyThroughHole> {
    let qd = PyQuantity::from_py(diameter)?.expect_dim(Dimension::Length, "hole diameter")?;
    let qx = PyQuantity::from_py(x)?.expect_dim(Dimension::Length, "hole x")?;
    let qy = PyQuantity::from_py(y)?.expect_dim(Dimension::Length, "hole y")?;
    with_active_builder(|b| {
        let span = b.capture_span(py);
        Ok(crate::solid::PyThroughHole {
            builder_id: b.id,
            diameter: qd,
            x: qx,
            y: qy,
            span,
        })
    })
}

#[pyfunction]
pub fn make_cut(py: Python<'_>, base: &PySolid, tool: &Bound<'_, PyAny>) -> PyResult<PySolid> {
    with_active_builder(|b| {
        let base_id = check_solid_builder(base, b)?;
        let tool_id = resolve_cut_tool(b, base_id, tool)?;
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::Cut, span, vec![base_id, tool_id]);
        b.carry_name(base_id, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_cut_opt(py: Python<'_>, base: &PySolid, tool: &Bound<'_, PyAny>) -> PyResult<PySolid> {
    with_active_builder(|b| {
        let base_id = check_solid_builder(base, b)?;
        let tool_id = resolve_cut_tool(b, base_id, tool)?;
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::CutOpt, span, vec![base_id, tool_id]);
        b.carry_name(base_id, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_intersect(py: Python<'_>, a: &PySolid, b_solid: &PySolid) -> PyResult<PySolid> {
    with_active_builder(|b| {
        let a_id = check_solid_builder(a, b)?;
        let b_id = check_solid_builder(b_solid, b)?;
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::Intersect, span, vec![a_id, b_id]);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_fuse(py: Python<'_>, solids: Vec<PySolid>) -> PyResult<PySolid> {
    if solids.len() < 2 {
        return Err(PyValueError::new_err("fuse requires at least 2 solids"));
    }
    with_active_builder(|b| {
        let mut ids = Vec::with_capacity(solids.len());
        for s in &solids {
            ids.push(check_solid_builder(s, b)?);
        }
        let span = b.capture_span(py);
        let id = b.design.add_shape(ShapeKind::Fuse, span, ids);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_union(py: Python<'_>, solids: Vec<PySolid>) -> PyResult<PySolid> {
    if solids.is_empty() {
        return Err(PyValueError::new_err("union requires at least 1 solid"));
    }
    with_active_builder(|b| {
        let mut ids = Vec::with_capacity(solids.len());
        for s in &solids {
            ids.push(check_solid_builder(s, b)?);
        }
        let span = b.capture_span(py);
        let id = b.design.add_shape(ShapeKind::Union, span, ids);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_move(
    py: Python<'_>,
    solid: &PySolid,
    dx: &Bound<'_, PyAny>,
    dy: &Bound<'_, PyAny>,
    dz: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qx = PyQuantity::from_py(dx)?.expect_dim(Dimension::Length, "move dx")?;
    let qy = PyQuantity::from_py(dy)?.expect_dim(Dimension::Length, "move dy")?;
    let qz = PyQuantity::from_py(dz)?.expect_dim(Dimension::Length, "move dz")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Translate {
                dx: qx.inner,
                dy: qy.inner,
                dz: qz.inner,
            },
            span,
            vec![sid],
        );
        b.bind_shape(id, ShapeField::Dx, &qx, span);
        b.bind_shape(id, ShapeField::Dy, &qy, span);
        b.bind_shape(id, ShapeField::Dz, &qz, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_rotate(
    py: Python<'_>,
    solid: &PySolid,
    ax: &Bound<'_, PyAny>,
    ay: &Bound<'_, PyAny>,
    az: &Bound<'_, PyAny>,
    angle: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qx = PyQuantity::from_py(ax)?.expect_dim(Dimension::Count, "rotate ax")?;
    let qy = PyQuantity::from_py(ay)?.expect_dim(Dimension::Count, "rotate ay")?;
    let qz = PyQuantity::from_py(az)?.expect_dim(Dimension::Count, "rotate az")?;
    let qa = PyQuantity::from_py(angle)?.expect_dim(Dimension::Angle, "rotate angle")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Rotate {
                ax: qx.inner,
                ay: qy.inner,
                az: qz.inner,
                angle: qa.inner,
            },
            span,
            vec![sid],
        );
        b.bind_shape(id, ShapeField::Ax, &qx, span);
        b.bind_shape(id, ShapeField::Ay, &qy, span);
        b.bind_shape(id, ShapeField::Az, &qz, span);
        b.bind_shape(id, ShapeField::Angle, &qa, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_mirror(
    py: Python<'_>,
    solid: &PySolid,
    nx: &Bound<'_, PyAny>,
    ny: &Bound<'_, PyAny>,
    nz: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qx = PyQuantity::from_py(nx)?.expect_dim(Dimension::Count, "mirror nx")?;
    let qy = PyQuantity::from_py(ny)?.expect_dim(Dimension::Count, "mirror ny")?;
    let qz = PyQuantity::from_py(nz)?.expect_dim(Dimension::Count, "mirror nz")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::Mirror {
                nx: qx.inner,
                ny: qy.inner,
                nz: qz.inner,
            },
            span,
            vec![sid],
        );
        b.bind_shape(id, ShapeField::Nx, &qx, span);
        b.bind_shape(id, ShapeField::Ny, &qy, span);
        b.bind_shape(id, ShapeField::Nz, &qz, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_bore_hole(
    py: Python<'_>,
    blank: &PySolid,
    diameter: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qd = PyQuantity::from_py(diameter)?.expect_dim(Dimension::Length, "bore_hole diameter")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(blank, b)?;
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::BoreHole { bore: qd.inner },
            span,
            vec![sid, axis],
        );
        b.bind_shape(id, ShapeField::Bore, &qd, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_fillet(
    py: Python<'_>,
    solid: &PySolid,
    radius: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qr = PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "fillet radius")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::Fillet { radius: qr.inner }, span, vec![sid]);
        b.bind_shape(id, ShapeField::Radius, &qr, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_chamfer(
    py: Python<'_>,
    solid: &PySolid,
    distance: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qd = PyQuantity::from_py(distance)?.expect_dim(Dimension::Length, "chamfer distance")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let id = b
            .design
            .add_shape(ShapeKind::Chamfer { distance: qd.inner }, span, vec![sid]);
        b.bind_shape(id, ShapeField::Distance, &qd, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_fillet_in(
    py: Python<'_>,
    solid: &PySolid,
    radius: &Bound<'_, PyAny>,
    region: &PySolid,
) -> PyResult<PySolid> {
    let qr = PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "fillet_in radius")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let rid = check_solid_builder(region, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::FilletIn { radius: qr.inner },
            span,
            vec![sid, rid],
        );
        b.bind_shape(id, ShapeField::Radius, &qr, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_chamfer_in(
    py: Python<'_>,
    solid: &PySolid,
    distance: &Bound<'_, PyAny>,
    region: &PySolid,
) -> PyResult<PySolid> {
    let qd = PyQuantity::from_py(distance)?.expect_dim(Dimension::Length, "chamfer_in distance")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let rid = check_solid_builder(region, b)?;
        let span = b.capture_span(py);
        let id = b.design.add_shape(
            ShapeKind::ChamferIn { distance: qd.inner },
            span,
            vec![sid, rid],
        );
        b.bind_shape(id, ShapeField::Distance, &qd, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_shell(
    py: Python<'_>,
    solid: &PySolid,
    open_faces: Vec<String>,
    thickness: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qt = PyQuantity::from_py(thickness)?.expect_dim(Dimension::Length, "shell thickness")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let open = open_faces
            .into_iter()
            .map(|tag| SubShapeRef {
                shape: sid,
                kind: SubShapeKind::Face,
                tag,
            })
            .collect();
        let id = b.design.add_shape(
            ShapeKind::Shell {
                open,
                thickness: qt.inner,
            },
            span,
            vec![sid],
        );
        b.bind_shape(id, ShapeField::Thickness, &qt, span);
        b.carry_name(sid, id);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_linear_pattern(
    py: Python<'_>,
    solid: &PySolid,
    count: &Bound<'_, PyAny>,
    spacing: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qc = PyQuantity::from_py(count)?.expect_dim(Dimension::Count, "linear_pattern count")?;
    let qs =
        PyQuantity::from_py(spacing)?.expect_dim(Dimension::Length, "linear_pattern spacing")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::LinearPattern {
                count: qc.inner,
                spacing: qs.inner,
            },
            span,
            vec![sid, axis],
        );
        b.bind_shape(id, ShapeField::Count, &qc, span);
        b.bind_shape(id, ShapeField::Spacing, &qs, span);
        Ok(PySolid::new(b.id, id))
    })
}

#[pyfunction]
pub fn make_circular_pattern(
    py: Python<'_>,
    solid: &PySolid,
    count: &Bound<'_, PyAny>,
    radius: &Bound<'_, PyAny>,
) -> PyResult<PySolid> {
    let qc = PyQuantity::from_py(count)?.expect_dim(Dimension::Count, "circular_pattern count")?;
    let qr =
        PyQuantity::from_py(radius)?.expect_dim(Dimension::Length, "circular_pattern radius")?;
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let axis = b.datum_z(span);
        let id = b.design.add_shape(
            ShapeKind::CircularPattern {
                count: qc.inner,
                radius: qr.inner,
            },
            span,
            vec![sid, axis],
        );
        b.bind_shape(id, ShapeField::Count, &qc, span);
        b.bind_shape(id, ShapeField::Radius, &qr, span);
        Ok(PySolid::new(b.id, id))
    })
}

// ---------------------------------------------------------------------------
// Standard (purchased) parts
// ---------------------------------------------------------------------------

#[pyfunction]
pub fn make_cap_screw(py: Python<'_>, designation: &str) -> PyResult<PyStandardPart> {
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let part = standard::cap_screw(designation, span)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let desc = part.designation.clone();
        let idx = b.design.add_standard_part(part);
        Ok(PyStandardPart::new(b.id, idx, "cap_screw", desc))
    })
}

#[pyfunction]
pub fn make_hex_nut(py: Python<'_>, designation: &str) -> PyResult<PyStandardPart> {
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let part = standard::hex_nut(designation, span)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let desc = part.designation.clone();
        let idx = b.design.add_standard_part(part);
        Ok(PyStandardPart::new(b.id, idx, "hex_nut", desc))
    })
}

#[pyfunction]
pub fn make_ball_bearing(py: Python<'_>, designation: &str) -> PyResult<PyStandardPart> {
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let part = standard::ball_bearing(designation, span)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let desc = part.designation.clone();
        let idx = b.design.add_standard_part(part);
        Ok(PyStandardPart::new(b.id, idx, "ball_bearing", desc))
    })
}

#[pyfunction]
pub fn make_plain_washer(py: Python<'_>, designation: &str) -> PyResult<PyStandardPart> {
    with_active_builder(|b| {
        let span = b.capture_span(py);
        let part = standard::plain_washer(designation, span)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let desc = part.designation.clone();
        let idx = b.design.add_standard_part(part);
        Ok(PyStandardPart::new(b.id, idx, "plain_washer", desc))
    })
}

// ---------------------------------------------------------------------------
// Interfaces, Connectors, Mechanisms & Assemblies
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (solid, face_name, kind, fields=None, locator=None))]
pub fn make_provide(
    py: Python<'_>,
    solid: &PySolid,
    face_name: &str,
    kind: &str,
    fields: Option<BTreeMap<String, Py<PyAny>>>,
    locator: Option<&PySolid>,
) -> PyResult<PyInterface> {
    let field_map = fields.unwrap_or_default();
    let get_qty = |key: &str, dim: Dimension| -> PyResult<PyQuantity> {
        let obj = field_map.get(key).ok_or_else(|| {
            PyValueError::new_err(format!("signature `{kind}` requires field `{key}`"))
        })?;
        PyQuantity::from_py(obj.bind(py))?.expect_dim(dim, key)
    };
    let get_str = |key: &str| -> PyResult<String> {
        let obj = field_map.get(key).ok_or_else(|| {
            PyValueError::new_err(format!("signature `{kind}` requires field `{key}`"))
        })?;
        obj.bind(py).extract::<String>()
    };

    enum SigSpec {
        Bore(PyQuantity, String),
        Shaft(PyQuantity, String),
        GearMesh(PyQuantity, PyQuantity, PyQuantity),
        Generic(String, BTreeMap<String, PyQuantity>),
    }

    let spec = match kind {
        "Bore" => SigSpec::Bore(get_qty("d", Dimension::Length)?, get_str("fit")?),
        "Shaft" => SigSpec::Shaft(get_qty("d", Dimension::Length)?, get_str("fit")?),
        "GearMesh" => SigSpec::GearMesh(
            get_qty("module", Dimension::Length)?,
            get_qty("pa", Dimension::Angle)?,
            get_qty("teeth", Dimension::Count)?,
        ),
        other => {
            let mut parsed = BTreeMap::new();
            for (k, v) in &field_map {
                let q = PyQuantity::from_py(v.bind(py))?;
                parsed.insert(k.clone(), q);
            }
            SigSpec::Generic(other.to_string(), parsed)
        }
    };

    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let loc_id = match locator {
            Some(l) => Some(check_solid_builder(l, b)?),
            None => None,
        };
        let span = b.capture_span(py);
        let frame = match loc_id {
            Some(lid) => Some(
                datum_core::history::construction_frame(&b.design, lid)
                    .map_err(PyValueError::new_err)?,
            ),
            None => None,
        };

        let signature = match &spec {
            SigSpec::Bore(d, fit) => Signature::Bore {
                d: d.inner,
                fit: FitSymbol::new(fit),
            },
            SigSpec::Shaft(d, fit) => Signature::Shaft {
                d: d.inner,
                fit: FitSymbol::new(fit),
            },
            SigSpec::GearMesh(m, pa, t) => Signature::GearMesh {
                module: m.inner,
                pa: pa.inner,
                teeth: t.inner,
            },
            SigSpec::Generic(name, fields) => Signature::Generic {
                struct_name: name.clone(),
                fields: fields.iter().map(|(k, q)| (k.clone(), q.inner)).collect(),
            },
        };

        let iface_idx = b.design.interfaces.len();
        b.design.interfaces.push(Interface {
            face: FaceRef {
                shape: sid,
                name: face_name.to_string(),
            },
            signature,
            span,
            frame,
            locator: loc_id,
        });

        // Bind every interface signature slot symbolically.
        match &spec {
            SigSpec::Bore(d, _) | SigSpec::Shaft(d, _) => {
                b.tracker.bind(
                    Slot::Interface {
                        interface: iface_idx,
                        field: InterfaceField::Diameter,
                    },
                    d.sym_for(b.id),
                    span,
                );
            }
            SigSpec::GearMesh(m, pa, t) => {
                b.tracker.bind(
                    Slot::Interface {
                        interface: iface_idx,
                        field: InterfaceField::Module,
                    },
                    m.sym_for(b.id),
                    span,
                );
                b.tracker.bind(
                    Slot::Interface {
                        interface: iface_idx,
                        field: InterfaceField::PressureAngle,
                    },
                    pa.sym_for(b.id),
                    span,
                );
                b.tracker.bind(
                    Slot::Interface {
                        interface: iface_idx,
                        field: InterfaceField::Teeth,
                    },
                    t.sym_for(b.id),
                    span,
                );
            }
            SigSpec::Generic(_, fields) => {
                for (k, q) in fields {
                    b.tracker.bind(
                        Slot::Interface {
                            interface: iface_idx,
                            field: InterfaceField::Field(k.clone()),
                        },
                        q.sym_for(b.id),
                        span,
                    );
                }
            }
        }
        if let (Some(lid), Some(ref f)) = (loc_id, &frame) {
            b.tracker
                .bind_located_frame(&b.design, iface_idx, lid, f, span);
        }

        Ok(PyInterface::new(b.id, iface_idx))
    })
}

fn check_iface_builder(iface: &PyInterface, b: &DesignBuilder) -> PyResult<usize> {
    if iface.builder_id != b.id {
        return Err(PyValueError::new_err(
            "Interface belongs to a different design context",
        ));
    }
    Ok(iface.index)
}

#[pyfunction]
#[pyo3(signature = (a, b_iface, center_distance=None))]
pub fn make_connect(
    py: Python<'_>,
    a: &PyInterface,
    b_iface: &PyInterface,
    center_distance: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    let cd_q = match center_distance {
        Some(c) => Some(PyQuantity::from_py(c)?.expect_dim(Dimension::Length, "center_distance")?),
        None => None,
    };
    with_active_builder(|b| {
        let ia = check_iface_builder(a, b)?;
        let ib = check_iface_builder(b_iface, b)?;
        let span = b.capture_span(py);
        let sig_a = b.design.interfaces[ia].signature.clone();
        let sig_b = b.design.interfaces[ib].signature.clone();
        let kind = Connector::classify(&sig_a, &sig_b);
        b.design.connections.push(Connection {
            lhs: ia,
            rhs: ib,
            span,
        });
        let mut conn = Connector::new(kind, ia, ib, span);
        if let Some(ref q) = cd_q {
            conn.cd_override = Some(q.inner.value);
        }
        let cid = b.design.add_connector(conn);
        if let Some(ref q) = cd_q {
            b.tracker.bind(
                Slot::Connector {
                    connector: cid,
                    field: ConnectorField::CenterDistance,
                },
                q.sym_for(b.id),
                span,
            );
        }
        Ok(())
    })
}

#[pyfunction]
pub fn make_bolt(
    py: Python<'_>,
    a: &PyInterface,
    b_iface: &PyInterface,
    fastener: &PyStandardPart,
) -> PyResult<()> {
    with_active_builder(|b| {
        let ia = check_iface_builder(a, b)?;
        let ib = check_iface_builder(b_iface, b)?;
        if fastener.builder_id != b.id {
            return Err(PyValueError::new_err(
                "Fastener belongs to a different design context",
            ));
        }
        let span = b.capture_span(py);
        b.design.add_connector(Connector::new(
            ConnectorKind::Bolted {
                fastener: fastener.index,
            },
            ia,
            ib,
            span,
        ));
        Ok(())
    })
}

#[pyfunction]
pub fn make_glue(py: Python<'_>, a: &PyInterface, b_iface: &PyInterface) -> PyResult<()> {
    with_active_builder(|b| {
        let ia = check_iface_builder(a, b)?;
        let ib = check_iface_builder(b_iface, b)?;
        let span = b.capture_span(py);
        b.design
            .add_connector(Connector::new(ConnectorKind::Glued, ia, ib, span));
        Ok(())
    })
}

#[pyfunction]
pub fn make_nest(py: Python<'_>, pocket: &PyInterface, part: &PyInterface) -> PyResult<()> {
    with_active_builder(|b| {
        let ia = check_iface_builder(pocket, b)?;
        let ib = check_iface_builder(part, b)?;
        let span = b.capture_span(py);
        b.design
            .add_connector(Connector::new(ConnectorKind::Nested, ia, ib, span));
        Ok(())
    })
}

#[pyfunction]
pub fn make_bayonet(
    py: Python<'_>,
    a: &PyInterface,
    b_iface: &PyInterface,
    lock_angle: &Bound<'_, PyAny>,
) -> PyResult<()> {
    let qa = PyQuantity::from_py(lock_angle)?.expect_dim(Dimension::Angle, "bayonet lock_angle")?;
    with_active_builder(|b| {
        let ia = check_iface_builder(a, b)?;
        let ib = check_iface_builder(b_iface, b)?;
        let span = b.capture_span(py);
        let cid = b.design.add_connector(Connector::new(
            ConnectorKind::Bayonet {
                lock_angle: qa.inner.value,
            },
            ia,
            ib,
            span,
        ));
        b.tracker.bind(
            Slot::Connector {
                connector: cid,
                field: ConnectorField::LockAngle,
            },
            qa.sym_for(b.id),
            span,
        );
        Ok(())
    })
}

fn add_mech_joint(
    py: Python<'_>,
    kind: MechKind,
    a: &PyInterface,
    b_iface: &PyInterface,
    lo: Option<&Bound<'_, PyAny>>,
    hi: Option<&Bound<'_, PyAny>>,
    at: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    let dim = if kind.is_angular() {
        Dimension::Angle
    } else {
        Dimension::Length
    };
    let range = match (lo, hi) {
        (Some(l), Some(h)) => {
            let ql = PyQuantity::from_py(l)?.expect_dim(dim, "joint lo")?;
            let qh = PyQuantity::from_py(h)?.expect_dim(dim, "joint hi")?;
            Some((ql.inner.value, qh.inner.value))
        }
        (None, None) => None,
        _ => {
            return Err(PyValueError::new_err(
                "both lo and hi must be supplied for a ranged joint",
            ));
        }
    };
    let at_val = match at {
        Some(v) => Some(
            PyQuantity::from_py(v)?
                .expect_dim(dim, "joint at")?
                .inner
                .value,
        ),
        None => None,
    };

    with_active_builder(|b| {
        let ia = check_iface_builder(a, b)?;
        let ib = check_iface_builder(b_iface, b)?;
        let span = b.capture_span(py);
        let form = kind.form();

        // Range validation matching `eval.rs` (E0773).
        if let Some((lo_v, hi_v)) = range {
            if lo_v >= hi_v {
                b.diagnostics.push(
                    Diagnostic::error(
                        format!("the range of `{form}` must have lo < hi, found {lo_v} .. {hi_v}"),
                        span,
                    )
                    .with_code("E0773"),
                );
            } else if kind == MechKind::Pivot && hi_v - lo_v > std::f64::consts::TAU + 1e-12 {
                b.diagnostics.push(
                    Diagnostic::error(
                        "a `pivot` range covers at most one full turn; leave the range out \
                         for a pivot that turns freely",
                        span,
                    )
                    .with_code("E0773"),
                );
            } else if let Some(v) = at_val {
                if v < lo_v - 1e-9 || v > hi_v + 1e-9 {
                    b.diagnostics.push(
                        Diagnostic::error(
                            format!(
                                "the pose `{v}` of `{form}` lies outside its range {lo_v} .. {hi_v}"
                            ),
                            span,
                        )
                        .with_code("E0773"),
                    );
                }
            } else if lo_v > 1e-12 || hi_v < -1e-12 {
                b.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "the modeled pose of `{form}` (coordinate 0) lies outside its range \
                             {lo_v} .. {hi_v}; pass `at=` explicitly"
                        ),
                        span,
                    )
                    .with_code("E0773"),
                );
            }
        }

        // Running-fit extraction and binding check matching `eval.rs` (E0774, W0770).
        let fit = match kind {
            MechKind::Rest | MechKind::Rail => None,
            _ => match (
                datum_core::mechanism::interface_diameter(&b.design, ib),
                datum_core::mechanism::interface_diameter(&b.design, ia),
            ) {
                (Some(outer), Some(inner)) => Some((outer, inner)),
                _ => None,
            },
        };
        if let Some((outer, inner)) = fit {
            if outer <= inner + 1e-9 {
                let (o, i) = match kind {
                    MechKind::Pivot => ("hub bore", "axle"),
                    _ => ("carriage bore", "guide"),
                };
                b.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "the {o} (Ø{outer}mm) is not larger than the {i} (Ø{inner}mm): \
                             the `{form}` would bind. Give the {o} running clearance"
                        ),
                        span,
                    )
                    .with_code("E0774"),
                );
            }
        }

        let j = b.design.mech_joints.len();
        b.design.mech_joints.push(MechJoint {
            assumption: None,
            additional: Vec::new(),
            kind,
            range,
            at: at_val,
            fit,
            span,
        });
        let ck = match kind {
            MechKind::Pivot => ConnectorKind::Pivot { joint: j },
            MechKind::Slide => ConnectorKind::Slide { joint: j },
            MechKind::Rail => ConnectorKind::Rail { joint: j },
            MechKind::Rest => ConnectorKind::Rest { joint: j },
            _ => {
                return Err(PyValueError::new_err("unsupported mechanism joint kind"));
            }
        };
        b.design.add_connector(Connector::new(ck, ia, ib, span));
        Ok(())
    })
}

#[pyfunction]
#[pyo3(signature = (axle, hub, lo=None, hi=None, at=None))]
pub fn make_pivot(
    py: Python<'_>,
    axle: &PyInterface,
    hub: &PyInterface,
    lo: Option<&Bound<'_, PyAny>>,
    hi: Option<&Bound<'_, PyAny>>,
    at: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    add_mech_joint(py, MechKind::Pivot, axle, hub, lo, hi, at)
}

#[pyfunction]
#[pyo3(signature = (guide, carriage, lo, hi, at=None))]
pub fn make_slide(
    py: Python<'_>,
    guide: &PyInterface,
    carriage: &PyInterface,
    lo: &Bound<'_, PyAny>,
    hi: &Bound<'_, PyAny>,
    at: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    add_mech_joint(py, MechKind::Slide, guide, carriage, Some(lo), Some(hi), at)
}

#[pyfunction]
#[pyo3(signature = (guide, carriage, lo, hi, at=None))]
pub fn make_rail(
    py: Python<'_>,
    guide: &PyInterface,
    carriage: &PyInterface,
    lo: &Bound<'_, PyAny>,
    hi: &Bound<'_, PyAny>,
    at: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    add_mech_joint(py, MechKind::Rail, guide, carriage, Some(lo), Some(hi), at)
}

#[pyfunction]
pub fn make_rest(py: Python<'_>, support: &PyInterface, part: &PyInterface) -> PyResult<()> {
    add_mech_joint(py, MechKind::Rest, support, part, None, None, None)
}

#[pyfunction]
#[pyo3(signature = (parts, names=None))]
pub fn make_assembly(
    py: Python<'_>,
    parts: Vec<PySolid>,
    names: Option<Vec<Option<String>>>,
) -> PyResult<PySolid> {
    if parts.is_empty() {
        return Err(PyValueError::new_err("assembly requires at least one part"));
    }
    with_active_builder(|b| {
        let mut ids = Vec::with_capacity(parts.len());
        let mut children = Vec::with_capacity(parts.len());
        let span = b.capture_span(py);

        for (i, s) in parts.iter().enumerate() {
            let sid = check_solid_builder(s, b)?;
            ids.push(sid);
            b.design.named_shapes.insert(sid);
            let explicit_name = names
                .as_ref()
                .and_then(|v| v.get(i))
                .and_then(|opt| opt.clone())
                .or_else(|| b.design.part_name(sid).map(str::to_string));
            if let Some(n) = explicit_name {
                b.design.member_names.push((sid, n));
            }
            let pid = b.design.add_part(PartKind::Solid(sid), None, span);
            children.push(pid);
        }

        let asm_shape = b.design.add_shape(ShapeKind::Union, span, ids.clone());
        b.design.manufacturing.assemblies.insert(asm_shape);

        let member_shapes = b.shape_subtrees(&ids);
        let connectors: Vec<usize> = b
            .design
            .connectors
            .iter()
            .enumerate()
            .filter(|(_, c)| {
                let sa = b.design.interfaces.get(c.a).map(|i| i.face.shape);
                let sb = b.design.interfaces.get(c.b).map(|i| i.face.shape);
                matches!((sa, sb), (Some(a), Some(b)) if member_shapes.contains(&a) && member_shapes.contains(&b))
            })
            .map(|(i, _)| i)
            .collect();

        b.design.add_part(
            PartKind::Assembly {
                children,
                connectors,
            },
            None,
            span,
        );
        Ok(PySolid::new(b.id, asm_shape))
    })
}

// ---------------------------------------------------------------------------
// Metadata: names, materials, processes
// ---------------------------------------------------------------------------

#[pyfunction]
pub fn set_default_process(process: &str) -> PyResult<()> {
    if BuiltinProcess::from_ident(process).is_none() {
        return Err(PyValueError::new_err(format!(
            "unknown process `{process}`; expected one of fdm, sla, cnc_mill, turning, casting, laser_cut"
        )));
    }
    with_active_builder(|b| {
        b.design.manufacturing.default_process = Some(process.to_string());
        Ok(())
    })
}

pub fn set_part_name(py: Python<'_>, solid: &PySolid, name: String) -> PyResult<()> {
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        b.design.part_names.insert(
            sid,
            PartName {
                name: name.clone(),
                sites: vec![NameSite {
                    literal: span,
                    stmt: span,
                    binding: name,
                }],
            },
        );
        Ok(())
    })
}

pub fn set_part_material(py: Python<'_>, solid: &PySolid, material: &str) -> PyResult<()> {
    if material_by_ident(material).is_none() {
        return Err(PyValueError::new_err(format!(
            "unknown material `{material}`; expected one of pla, petg, abs, aluminium_6061, mild_steel"
        )));
    }
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let conflict = b
            .design
            .manufacturing
            .parts
            .get(&sid)
            .and_then(|s| s.material.clone())
            .filter(|old| old != material);
        if let Some(old) = conflict {
            b.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "conflicting material assignment on the same part: already `{old}`, \
                         cannot reassign to `{material}`"
                    ),
                    span,
                )
                .with_code("E0707"),
            );
            return Ok(());
        }
        let entry = b.design.manufacturing.parts.entry(sid).or_default();
        entry.material = Some(material.to_string());
        entry.material_span = Some(span);
        Ok(())
    })
}

pub fn set_part_process(py: Python<'_>, solid: &PySolid, process: &str) -> PyResult<()> {
    if BuiltinProcess::from_ident(process).is_none() {
        return Err(PyValueError::new_err(format!(
            "unknown process `{process}`; expected one of fdm, sla, cnc_mill, turning, casting, laser_cut"
        )));
    }
    with_active_builder(|b| {
        let sid = check_solid_builder(solid, b)?;
        let span = b.capture_span(py);
        let conflict = b
            .design
            .manufacturing
            .parts
            .get(&sid)
            .and_then(|s| s.process.clone())
            .filter(|old| old != process);
        if let Some(old) = conflict {
            b.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "conflicting process assignment on the same part: already `{old}`, \
                         cannot reassign to `{process}`"
                    ),
                    span,
                )
                .with_code("E0707"),
            );
            return Ok(());
        }
        let entry = b.design.manufacturing.parts.entry(sid).or_default();
        entry.process = Some(process.to_string());
        Ok(())
    })
}

// ---------------------------------------------------------------------------
// Constraints (`require`, `ensure`) & Obligations (`clearance`, `mass`, ...)
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (cond, message=None))]
pub fn record_require(
    py: Python<'_>,
    cond: &Bound<'_, PyAny>,
    message: Option<String>,
) -> PyResult<()> {
    let c = extract_condition(cond)?;
    c.record_as(py, GuardKind::Require);
    with_active_builder(|b| {
        let span = b.capture_span(py);
        b.design.requirements.push(Requirement {
            holds: c.holds,
            description: message.unwrap_or(c.description),
            span,
        });
        Ok(())
    })
}

#[pyfunction]
#[pyo3(signature = (cond, message=None))]
pub fn record_ensure(
    py: Python<'_>,
    cond: &Bound<'_, PyAny>,
    message: Option<String>,
) -> PyResult<()> {
    let c = extract_condition(cond)?;
    c.record_as(py, GuardKind::Ensure);
    with_active_builder(|b| {
        let span = b.capture_span(py);
        b.design.ensures.push(Ensure {
            holds: c.holds,
            description: message.unwrap_or(c.description),
            span,
        });
        Ok(())
    })
}

#[pyfunction]
pub fn metric_clearance(a: &PySolid, b: &PySolid) -> PyMetricExpr {
    PyMetricExpr::new(a.builder_id, Metric::Clearance, a.id, b.id)
}

#[pyfunction]
#[pyo3(signature = (a, b=None))]
pub fn metric_interference(a: &PySolid, b: Option<&PySolid>) -> PyMetricExpr {
    match b {
        Some(other) => PyMetricExpr::new(a.builder_id, Metric::Interference, a.id, other.id),
        None => PyMetricExpr::new(a.builder_id, Metric::InterferenceWithin, a.id, a.id),
    }
}

#[pyfunction]
pub fn metric_volume(part: &PySolid) -> PyMetricExpr {
    PyMetricExpr::new(part.builder_id, Metric::Volume, part.id, part.id)
}

#[pyfunction]
pub fn metric_mass(part: &PySolid) -> PyMetricExpr {
    PyMetricExpr::new(part.builder_id, Metric::Mass, part.id, part.id)
}

#[pyfunction]
pub fn metric_weight(part: &PySolid) -> PyMetricExpr {
    PyMetricExpr::new(part.builder_id, Metric::Weight, part.id, part.id)
}

#[pyfunction]
#[pyo3(signature = (predicate, target="fdm"))]
pub fn record_obligation(
    py: Python<'_>,
    predicate: &crate::solid::PyObligationSpec,
    target: &str,
) -> PyResult<()> {
    with_active_builder(|b| {
        if predicate.builder_id != b.id {
            return Err(PyValueError::new_err(
                "Obligation references a solid from a different design context",
            ));
        }
        let span = b.capture_span(py);
        b.design.obligations.push(Obligation {
            calculation: None,
            description: predicate.description.clone(),
            target: target.to_string(),
            predicate: Some(ObligationPredicate {
                metric: predicate.metric,
                a: predicate.a,
                b: predicate.b,
                op: predicate.op,
                threshold: predicate.threshold,
                span,
                reference: None,
            }),
            span,
            way_out: None,
        });
        Ok(())
    })
}

/// Helper to build a [`CompareOp`] from Python's comparison operator.
pub fn py_cmp_to_compare_op(op: pyo3::basic::CompareOp) -> PyResult<CompareOp> {
    match op {
        pyo3::basic::CompareOp::Ge => Ok(CompareOp::Ge),
        pyo3::basic::CompareOp::Gt => Ok(CompareOp::Gt),
        pyo3::basic::CompareOp::Le => Ok(CompareOp::Le),
        pyo3::basic::CompareOp::Lt => Ok(CompareOp::Lt),
        pyo3::basic::CompareOp::Eq => Ok(CompareOp::Eq),
        pyo3::basic::CompareOp::Ne => Err(PyValueError::new_err(
            "obligations support >=, >, <=, <, == (not !=)",
        )),
    }
}
