//! Python handle classes for IR objects: `Solid`, `Profile`, `Path`, `Interface`,
//! `StandardPart`, `MetricExpr`, and `ObligationSpec`.

use datum_core::ir::{format_quantity, CompareOp, Metric, PathId, ProfileId, ShapeId};
use datum_core::span::Span;
use datum_core::units::{Dimension, Quantity};
use pyo3::basic::CompareOp as PyCompareOp;
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;

use crate::builder::{
    make_bore_hole, make_chamfer, make_cut, make_fillet, make_fuse, make_intersect, make_mirror,
    make_move, make_rotate, py_cmp_to_compare_op, set_part_material, set_part_name,
    set_part_process,
};
use crate::quantity::PyQuantity;

/// A symbolic 3D solid (or assembly) inside the active design context.
///
/// Supports Python boolean operators:
/// - `a - b` -> `cut(a, b)`
/// - `a | b` or `a + b` -> `fuse(a, b)`
/// - `a & b` -> `intersect(a, b)`
#[pyclass(name = "Solid", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySolid {
    pub builder_id: u64,
    pub id: ShapeId,
}

impl PySolid {
    pub fn new(builder_id: u64, id: ShapeId) -> Self {
        PySolid { builder_id, id }
    }
}

#[pymethods]
impl PySolid {
    #[getter]
    pub fn shape_id(&self) -> usize {
        self.id.0
    }

    /// Set this part's name (`part.name = "..."`).
    #[setter]
    pub fn set_name(&self, py: Python<'_>, name: String) -> PyResult<()> {
        set_part_name(py, self, name)
    }

    /// Set this part's material (`part.material = "pla"`).
    #[setter]
    pub fn set_material(&self, py: Python<'_>, material: &str) -> PyResult<()> {
        set_part_material(py, self, material)
    }

    /// Set this part's fabrication process (`part.process = "fdm"`).
    #[setter]
    pub fn set_process(&self, py: Python<'_>, process: &str) -> PyResult<()> {
        set_part_process(py, self, process)
    }

    /// Translate by `(dx, dy, dz)`.
    pub fn move_by(
        &self,
        py: Python<'_>,
        dx: &Bound<'_, PyAny>,
        dy: &Bound<'_, PyAny>,
        dz: &Bound<'_, PyAny>,
    ) -> PyResult<PySolid> {
        make_move(py, self, dx, dy, dz)
    }

    /// Rotate about `(ax, ay, az)` through the origin by `angle`.
    pub fn rotate_by(
        &self,
        py: Python<'_>,
        ax: &Bound<'_, PyAny>,
        ay: &Bound<'_, PyAny>,
        az: &Bound<'_, PyAny>,
        angle: &Bound<'_, PyAny>,
    ) -> PyResult<PySolid> {
        make_rotate(py, self, ax, ay, az, angle)
    }

    /// Mirror across the plane through the origin with normal `(nx, ny, nz)`.
    pub fn mirror_by(
        &self,
        py: Python<'_>,
        nx: &Bound<'_, PyAny>,
        ny: &Bound<'_, PyAny>,
        nz: &Bound<'_, PyAny>,
    ) -> PyResult<PySolid> {
        make_mirror(py, self, nx, ny, nz)
    }

    /// Drill a coaxial through-bore along `+Z`.
    pub fn bore_hole(&self, py: Python<'_>, diameter: &Bound<'_, PyAny>) -> PyResult<PySolid> {
        make_bore_hole(py, self, diameter)
    }

    /// Fillet all edges by `radius`.
    pub fn fillet(&self, py: Python<'_>, radius: &Bound<'_, PyAny>) -> PyResult<PySolid> {
        make_fillet(py, self, radius)
    }

    /// Chamfer all edges by `distance`.
    pub fn chamfer(&self, py: Python<'_>, distance: &Bound<'_, PyAny>) -> PyResult<PySolid> {
        make_chamfer(py, self, distance)
    }

    /// Boolean difference `self - other` (accepts a `Solid` or `ThroughHole`).
    fn __sub__(&self, py: Python<'_>, other: &Bound<'_, PyAny>) -> PyResult<PySolid> {
        make_cut(py, self, other)
    }

    /// Boolean weld `self | other`.
    fn __or__(&self, py: Python<'_>, other: &PySolid) -> PyResult<PySolid> {
        make_fuse(py, vec![self.clone(), other.clone()])
    }

    /// Boolean weld `self + other`.
    fn __add__(&self, py: Python<'_>, other: &PySolid) -> PyResult<PySolid> {
        make_fuse(py, vec![self.clone(), other.clone()])
    }

    /// Boolean intersection `self & other`.
    fn __and__(&self, py: Python<'_>, other: &PySolid) -> PyResult<PySolid> {
        make_intersect(py, self, other)
    }

    fn __repr__(&self) -> String {
        format!("Solid(#{})", self.id.0)
    }
}

/// A through-hole cutter created by `hole(diameter, at=(x, y))` with no explicit depth.
/// When subtracted from a solid (`plate - hole(...)` or `cut(plate, hole(...))`), it
/// sizes its cylinder automatically to clear the target solid's full Z extent.
#[pyclass(name = "ThroughHole", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyThroughHole {
    pub builder_id: u64,
    pub diameter: PyQuantity,
    pub x: PyQuantity,
    pub y: PyQuantity,
    pub span: Span,
}

#[pymethods]
impl PyThroughHole {
    fn __repr__(&self) -> String {
        format!(
            "ThroughHole(diameter={}, at=({}, {}))",
            format_quantity(&self.diameter.inner),
            format_quantity(&self.x.inner),
            format_quantity(&self.y.inner),
        )
    }
}

/// A 2D closed profile inside the active design context.
#[pyclass(name = "Profile", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyProfile {
    pub builder_id: u64,
    pub id: ProfileId,
}

impl PyProfile {
    pub fn new(builder_id: u64, id: ProfileId) -> Self {
        PyProfile { builder_id, id }
    }
}

#[pymethods]
impl PyProfile {
    #[getter]
    pub fn profile_id(&self) -> usize {
        self.id.0
    }

    fn __repr__(&self) -> String {
        format!("Profile(#{})", self.id.0)
    }
}

/// A 3D sweep path inside the active design context.
#[pyclass(name = "Path", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyPath {
    pub builder_id: u64,
    pub id: PathId,
}

impl PyPath {
    pub fn new(builder_id: u64, id: PathId) -> Self {
        PyPath { builder_id, id }
    }
}

#[pymethods]
impl PyPath {
    #[getter]
    pub fn path_id(&self) -> usize {
        self.id.0
    }

    fn __repr__(&self) -> String {
        format!("Path(#{})", self.id.0)
    }
}

/// A typed mating interface provided on a solid via `provide(...)`.
#[pyclass(name = "Interface", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyInterface {
    pub builder_id: u64,
    pub index: usize,
}

impl PyInterface {
    pub fn new(builder_id: u64, index: usize) -> Self {
        PyInterface { builder_id, index }
    }
}

#[pymethods]
impl PyInterface {
    #[getter]
    pub fn interface_id(&self) -> usize {
        self.index
    }

    fn __repr__(&self) -> String {
        format!("Interface(#{})", self.index)
    }
}

/// A purchased standard (ISO/DIN) norm part.
#[pyclass(name = "StandardPart", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyStandardPart {
    pub builder_id: u64,
    pub index: usize,
    pub kind: String,
    pub designation: String,
}

impl PyStandardPart {
    pub fn new(
        builder_id: u64,
        index: usize,
        kind: impl Into<String>,
        designation: impl Into<String>,
    ) -> Self {
        PyStandardPart {
            builder_id,
            index,
            kind: kind.into(),
            designation: designation.into(),
        }
    }
}

#[pymethods]
impl PyStandardPart {
    #[getter]
    pub fn designation(&self) -> &str {
        &self.designation
    }

    #[getter]
    pub fn kind(&self) -> &str {
        &self.kind
    }

    fn __repr__(&self) -> String {
        format!("StandardPart({}: {})", self.kind, self.designation)
    }
}

/// A geometric measurement expression (`clearance(a, b)`, `mass(p)`, `volume(p)`, ...)
/// that compares against a dimensioned [`PyQuantity`] to produce an [`PyObligationSpec`].
#[pyclass(name = "MetricExpr", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMetricExpr {
    pub builder_id: u64,
    pub metric: Metric,
    pub a: ShapeId,
    pub b: ShapeId,
}

impl PyMetricExpr {
    pub fn new(builder_id: u64, metric: Metric, a: ShapeId, b: ShapeId) -> Self {
        PyMetricExpr {
            builder_id,
            metric,
            a,
            b,
        }
    }

    fn expected_dim(&self) -> Dimension {
        match self.metric {
            Metric::Clearance => Dimension::Length,
            Metric::Interference | Metric::InterferenceWithin | Metric::Volume => Dimension::Volume,
            Metric::Mass => Dimension::Mass,
            Metric::Weight => Dimension::Force,
            _ => Dimension::Dimensionless,
        }
    }
}

#[pymethods]
impl PyMetricExpr {
    fn __bool__(&self) -> PyResult<bool> {
        Err(PyTypeError::new_err(
            "a geometric measurement (e.g. volume(p), clearance(a, b)) cannot be used as a \
             Python bool; compare it against a threshold and pass it to obligation(...)",
        ))
    }

    fn __richcmp__(
        &self,
        other: &Bound<'_, PyAny>,
        op: PyCompareOp,
    ) -> PyResult<PyObligationSpec> {
        let cmp = py_cmp_to_compare_op(op)?;
        let raw = PyQuantity::from_py(other)?;
        let expected = self.expected_dim();
        // Allow bare `0` / `0.0` (e.g. `interference(a, b) <= 0.0`) just like `.datum`.
        let threshold_qty = if raw.inner.dim.is_scalar_like() && raw.inner.value == 0.0 {
            Quantity::new(0.0, expected)
        } else if raw.inner.dim == expected
            || (raw.inner.dim.is_scalar_like() && expected.is_scalar_like())
        {
            raw.inner
        } else {
            let hint = match expected {
                Dimension::Volume => " (e.g. 0 or 1.0 * mm**3)",
                Dimension::Length => " (e.g. 0 or 0.2 * mm)",
                Dimension::Mass => " (e.g. 50 * g)",
                Dimension::Force => " (e.g. 10 * N)",
                _ => "",
            };
            return Err(PyValueError::new_err(format!(
                "{} expects {}{hint}, got {} ({})",
                self.metric.name(),
                expected.type_name(),
                raw.inner.dim.type_name(),
                format_quantity(&raw.inner),
            )));
        };
        let description = format!(
            "{} {} {}",
            self.metric.name(),
            cmp.symbol(),
            format_quantity(&threshold_qty)
        );
        Ok(PyObligationSpec {
            builder_id: self.builder_id,
            metric: self.metric,
            a: self.a,
            b: self.b,
            op: cmp,
            threshold: threshold_qty,
            description,
        })
    }

    fn __repr__(&self) -> String {
        format!("MetricExpr({})", self.metric.name())
    }
}

/// A deferred geometric obligation predicate ready to pass to `obligation(...)`.
#[pyclass(name = "ObligationSpec", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyObligationSpec {
    pub builder_id: u64,
    pub metric: Metric,
    pub a: ShapeId,
    pub b: ShapeId,
    pub op: CompareOp,
    pub threshold: Quantity,
    pub description: String,
}

#[pymethods]
impl PyObligationSpec {
    #[getter]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// Prevent silent false passes from `obligation(A and B)`, `assert volume(p) >= ...`,
    /// or `if clearance(a, b) >= ...:`.
    fn __bool__(&self) -> PyResult<bool> {
        Err(PyTypeError::new_err(format!(
            "obligation `{}` is decided at verify()/check_assembly(), not as a Python bool; \
             do not use it with `and`/`or`/`not`/`assert`/`if` — pass each comparison \
             separately to obligation(...)",
            self.description
        )))
    }

    fn __repr__(&self) -> String {
        format!("ObligationSpec({})", self.description)
    }
}
