//! Dimensioned quantities, symbolic arithmetic, and tracked comparisons.
//!
//! [`PyQuantity`] wraps a canonical [`datum_core::units::Quantity`] plus an optional
//! symbolic handle `(builder_id, Sym<ExprId>)` into the currently active
//! [`crate::builder::DesignBuilder`]'s [`datum_core::param::ExprArena`].
//!
//! When a `@part` / `@assembly` function runs, its numeric arguments are created as
//! tracked `PyQuantity` leaves (`Node::Param`). Ordinary Python expressions such as
//! `width * 2 + 3 * mm` or `40 * mm - opening / 2` compute BOTH the exact dimensioned
//! value AND the hash-consed symbolic expression tree in `datum_core`.

use datum_core::ir::format_quantity;
use datum_core::param::{CmpOp, Cond, ExprId, Func, GuardKind, Sym};
use datum_core::units::{math_builtin, quantity_approx_eq, Dimension, MathError, Quantity};
use pyo3::basic::CompareOp as PyCompareOp;
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;

use crate::builder::{with_active_builder, with_active_builder_if_id};
use crate::param::TrackOp;

/// Symbolic handle tying a `PyQuantity` back to the active builder's `ExprArena`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrackedSym {
    pub builder_id: u64,
    pub sym: Sym<ExprId>,
}

/// A dimensioned physical quantity that optionally carries a symbolic expression over
/// the active design's parameters.
#[pyclass(name = "Quantity", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyQuantity {
    pub inner: Quantity,
    pub tracked: Option<TrackedSym>,
}

impl PyQuantity {
    pub fn constant(inner: Quantity) -> Self {
        PyQuantity {
            inner,
            tracked: None,
        }
    }

    pub fn tracked(inner: Quantity, builder_id: u64, sym: Sym<ExprId>) -> Self {
        PyQuantity {
            inner,
            tracked: Some(TrackedSym { builder_id, sym }),
        }
    }

    /// Return this quantity's [`Sym<ExprId>`] relative to `builder_id`.
    pub fn sym_for(&self, builder_id: u64) -> Sym<ExprId> {
        match self.tracked {
            Some(t) if t.builder_id == builder_id => t.sym,
            Some(_) => Sym::Untracked,
            None => Sym::Const,
        }
    }

    /// Extract a `PyQuantity` from a Python `Quantity`, `int`, or `float`.
    /// Bare Python numbers become `Dimension::Count` constants.
    pub fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
        if let Ok(q) = obj.extract::<PyQuantity>() {
            return Ok(q);
        }
        if obj.is_instance_of::<pyo3::types::PyBool>() {
            return Err(PyTypeError::new_err(
                "expected a Quantity or number, got bool",
            ));
        }
        if let Ok(v) = obj.extract::<f64>() {
            if !v.is_finite() {
                return Err(PyValueError::new_err("quantity must be finite"));
            }
            return Ok(PyQuantity::constant(Quantity::count(v)));
        }
        Err(PyTypeError::new_err(format!(
            "expected Quantity or number, got {}",
            obj.get_type().name()?
        )))
    }

    /// Require a specific dimension (treating `Count` and `Dimensionless` as compatible
    /// scalars, matching `datum_core::units`).
    pub fn expect_dim(&self, expected: Dimension, what: &str) -> PyResult<Self> {
        let ok = self.inner.dim == expected
            || (self.inner.dim.is_scalar_like() && expected.is_scalar_like());
        if !ok {
            return Err(PyValueError::new_err(format!(
                "{what} expects {}, got {} ({})",
                expected.type_name(),
                self.inner.dim.type_name(),
                format_quantity(&self.inner),
            )));
        }
        Ok(self.clone())
    }

    fn combine_binary(op: TrackOp, a: &PyQuantity, b: &PyQuantity) -> PyResult<PyQuantity> {
        let result = match op {
            TrackOp::Add => a.inner.checked_add(b.inner),
            TrackOp::Sub => a.inner.checked_sub(b.inner),
            TrackOp::Mul => a.inner.checked_mul(b.inner),
            TrackOp::Div => a.inner.checked_div(b.inner),
            _ => unreachable!(),
        }
        .map_err(|e| PyValueError::new_err(e.message))?;

        let builder_id = pick_builder_id(a.tracked, b.tracked);
        let tracked = builder_id.and_then(|bid| {
            with_active_builder_if_id(bid, |bldr| {
                let sa = a.sym_for(bid);
                let sb = b.sym_for(bid);
                let sym = bldr
                    .tracker
                    .combine(op, &[(a.inner, sa), (b.inner, sb)], result);
                TrackedSym {
                    builder_id: bid,
                    sym,
                }
            })
        });

        Ok(PyQuantity {
            inner: result,
            tracked,
        })
    }

    fn combine_unary(&self, op: TrackOp) -> PyResult<PyQuantity> {
        let result = match op {
            TrackOp::Neg => Quantity::new(-self.inner.value, self.inner.dim),
            TrackOp::Call(func) => match math_builtin(func.builtin_name(), &[self.inner]) {
                Some(Ok(q)) => q,
                Some(Err(MathError::Domain(m) | MathError::Signature(m))) => {
                    return Err(PyValueError::new_err(m));
                }
                None => {
                    return Err(PyValueError::new_err(format!(
                        "unknown math builtin `{}`",
                        func.builtin_name()
                    )));
                }
            },
            _ => unreachable!(),
        };

        let tracked = self.tracked.and_then(|t| {
            with_active_builder_if_id(t.builder_id, |bldr| {
                let sym = bldr.tracker.combine(op, &[(self.inner, t.sym)], result);
                TrackedSym {
                    builder_id: t.builder_id,
                    sym,
                }
            })
        });

        Ok(PyQuantity {
            inner: result,
            tracked,
        })
    }

    /// Format this quantity's symbolic expression (if tracked in the active builder).
    pub fn symbolic_text(&self) -> Option<String> {
        let t = self.tracked?;
        with_active_builder_if_id(t.builder_id, |bldr| bldr.tracker.display_sym(t.sym)).flatten()
    }
}

fn pick_builder_id(a: Option<TrackedSym>, b: Option<TrackedSym>) -> Option<u64> {
    match (a, b) {
        (Some(ta), Some(tb)) if ta.builder_id == tb.builder_id => Some(ta.builder_id),
        (Some(ta), None) => Some(ta.builder_id),
        (None, Some(tb)) => Some(tb.builder_id),
        _ => None,
    }
}

#[pymethods]
impl PyQuantity {
    /// Canonical magnitude (`mm`, `rad`, `N`, `MPa`, `t`, `s`, ...).
    #[getter]
    pub fn value(&self) -> f64 {
        self.inner.value
    }

    /// Dimension name (e.g. `"Length"`, `"Angle"`, `"Force"`, `"Area"`).
    #[getter]
    pub fn dimension(&self) -> String {
        self.inner.dim.type_name().into_owned()
    }

    /// Canonical unit string (e.g. `"mm"`, `"rad"`, `"N"`).
    #[getter]
    pub fn unit(&self) -> String {
        self.inner.dim.canonical_unit().into_owned()
    }

    /// Symbolic expression string if this quantity depends on active design parameters,
    /// else `None`.
    #[getter]
    pub fn expr(&self) -> Option<String> {
        self.symbolic_text()
    }

    /// Whether this quantity carries a tracked symbolic expression.
    #[getter]
    pub fn is_symbolic(&self) -> bool {
        matches!(
            self.tracked.map(|t| t.sym),
            Some(Sym::Tracked(_) | Sym::WithLetters(_))
        )
    }

    /// Value converted to millimetres (for `Length`).
    pub fn in_mm(&self) -> PyResult<f64> {
        self.expect_dim(Dimension::Length, "in_mm")?;
        Ok(self.inner.value)
    }

    /// Value converted to degrees (for `Angle`).
    pub fn in_deg(&self) -> PyResult<f64> {
        self.expect_dim(Dimension::Angle, "in_deg")?;
        Ok(self.inner.value.to_degrees())
    }

    /// Value converted to grams (for `Mass`, whose canonical unit is tonnes).
    pub fn in_grams(&self) -> PyResult<f64> {
        self.expect_dim(Dimension::Mass, "in_grams")?;
        Ok(self.inner.value * 1_000_000.0)
    }

    /// Value converted to kilograms (for `Mass`).
    pub fn in_kg(&self) -> PyResult<f64> {
        self.expect_dim(Dimension::Mass, "in_kg")?;
        Ok(self.inner.value * 1_000.0)
    }

    /// Value converted to a plain float (only for dimensionless / count quantities).
    fn __float__(&self) -> PyResult<f64> {
        if self.inner.dim.is_scalar_like() {
            Ok(self.inner.value)
        } else {
            Err(PyTypeError::new_err(format!(
                "cannot convert dimensioned {} ({}) to float; divide by a unit first (e.g. x / mm)",
                self.inner.dim.type_name(),
                format_quantity(&self.inner),
            )))
        }
    }

    /// Convert a count / dimensionless quantity to `int` (recording a structural pin
    /// if it depends on a parameter inside an active design).
    fn __int__(&self, py: Python<'_>) -> PyResult<i64> {
        if !self.inner.dim.is_scalar_like() {
            return Err(PyTypeError::new_err(format!(
                "cannot convert dimensioned {} to int",
                self.inner.dim.type_name()
            )));
        }
        if let Some(t) = self.tracked {
            with_active_builder_if_id(t.builder_id, |bldr| {
                let span = bldr.capture_span(py);
                bldr.tracker
                    .pin(GuardKind::LoopBound, self.inner, t.sym, span);
            });
        }
        Ok(self.inner.value.trunc() as i64)
    }

    fn __neg__(&self) -> PyResult<Self> {
        self.combine_unary(TrackOp::Neg)
    }

    fn __pos__(&self) -> Self {
        self.clone()
    }

    fn __abs__(&self) -> PyResult<Self> {
        if self.inner.value < 0.0 {
            self.combine_unary(TrackOp::Neg)
        } else {
            Ok(self.clone())
        }
    }

    fn __add__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Add, self, &rhs)
    }

    fn __radd__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let lhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Add, &lhs, self)
    }

    fn __sub__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Sub, self, &rhs)
    }

    fn __rsub__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let lhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Sub, &lhs, self)
    }

    fn __mul__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Mul, self, &rhs)
    }

    fn __rmul__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let lhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Mul, &lhs, self)
    }

    fn __truediv__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Div, self, &rhs)
    }

    fn __rtruediv__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let lhs = PyQuantity::from_py(other)?;
        Self::combine_binary(TrackOp::Div, &lhs, self)
    }

    fn __pow__(&self, exp: i32, modulo: Option<&Bound<'_, PyAny>>) -> PyResult<Self> {
        if modulo.is_some() {
            return Err(PyTypeError::new_err(
                "3-argument pow() is not supported on Quantity",
            ));
        }
        if exp == 0 {
            return Ok(PyQuantity::constant(Quantity::count(1.0)));
        }
        let mut acc = self.clone();
        let steps = exp.unsigned_abs();
        for _ in 1..steps {
            acc = Self::combine_binary(TrackOp::Mul, &acc, self)?;
        }
        if exp < 0 {
            let one = PyQuantity::constant(Quantity::count(1.0));
            acc = Self::combine_binary(TrackOp::Div, &one, &acc)?;
        }
        Ok(acc)
    }

    /// Dimensioned comparison returning a [`PyCondition`], which evaluates to `bool`
    /// in Python `if` statements (recording a symbolic guard) AND carries its `Cond`
    /// into `require(...)` / `ensure(...)`.
    fn __richcmp__(&self, other: &Bound<'_, PyAny>, op: PyCompareOp) -> PyResult<PyCondition> {
        let rhs = PyQuantity::from_py(other)?;
        if self.inner.dim.add_sub(rhs.inner.dim).is_none() {
            return Err(PyValueError::new_err(format!(
                "cannot compare {} with {}: incompatible dimensions",
                self.inner.dim.type_name(),
                rhs.inner.dim.type_name()
            )));
        }

        let (holds, cmp_op, negate, sym_op_str) = match op {
            PyCompareOp::Lt => (self.inner.value < rhs.inner.value, CmpOp::Lt, false, "<"),
            PyCompareOp::Le => (self.inner.value <= rhs.inner.value, CmpOp::Le, false, "<="),
            PyCompareOp::Gt => (self.inner.value > rhs.inner.value, CmpOp::Gt, false, ">"),
            PyCompareOp::Ge => (self.inner.value >= rhs.inner.value, CmpOp::Ge, false, ">="),
            PyCompareOp::Eq => (
                quantity_approx_eq(self.inner, rhs.inner),
                CmpOp::Eq,
                false,
                "==",
            ),
            PyCompareOp::Ne => (
                !quantity_approx_eq(self.inner, rhs.inner),
                CmpOp::Eq,
                true,
                "!=",
            ),
        };

        let lhs_str = self
            .symbolic_text()
            .unwrap_or_else(|| format_quantity(&self.inner));
        let rhs_str = rhs
            .symbolic_text()
            .unwrap_or_else(|| format_quantity(&rhs.inner));
        let description = format!("{lhs_str} {sym_op_str} {rhs_str}");

        let builder_id = pick_builder_id(self.tracked, rhs.tracked);
        let cond = builder_id.and_then(|bid| {
            with_active_builder_if_id(bid, |bldr| {
                let sa = self.sym_for(bid);
                let sb = rhs.sym_for(bid);
                let raw_outcome = if negate { !holds } else { holds };
                let sym =
                    bldr.tracker
                        .condition(cmp_op, (self.inner, sa), (rhs.inner, sb), raw_outcome);
                TrackedCond {
                    builder_id: bid,
                    sym,
                    recorded_outcome: raw_outcome,
                }
            })
        });

        Ok(PyCondition {
            holds,
            description,
            tracked: cond,
        })
    }

    fn __repr__(&self) -> String {
        let val = format_quantity(&self.inner);
        match self.symbolic_text() {
            Some(expr) => format!("Quantity({val}, expr={expr:?})"),
            None => format!("Quantity({val})"),
        }
    }

    fn __str__(&self) -> String {
        format_quantity(&self.inner)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TrackedCond {
    pub builder_id: u64,
    pub sym: Sym<Cond>,
    pub recorded_outcome: bool,
}

/// The result of comparing two [`PyQuantity`] values.
///
/// Works transparently in Python `if` statements (recording an `IfBranch` guard when
/// parameter-dependent) and passes its symbolic [`Cond`] directly to `require(...)`
/// and `ensure(...)`.
#[pyclass(name = "Condition", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyCondition {
    pub holds: bool,
    pub description: String,
    pub tracked: Option<TrackedCond>,
}

impl PyCondition {
    pub fn record_as(&self, py: Python<'_>, kind: GuardKind) {
        if let Some(tc) = self.tracked {
            with_active_builder_if_id(tc.builder_id, |bldr| {
                let span = bldr.capture_span(py);
                bldr.tracker
                    .record_guard(kind, tc.sym, tc.recorded_outcome, span);
            });
        }
    }
}

#[pymethods]
impl PyCondition {
    #[getter]
    pub fn holds(&self) -> bool {
        self.holds
    }

    #[getter]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// Evaluating a `Condition` as a Python `bool` (e.g. in `if x > 10*mm:`) records
    /// an `IfBranch` guard when it depends on a design parameter.
    fn __bool__(&self, py: Python<'_>) -> bool {
        self.record_as(py, GuardKind::IfBranch);
        self.holds
    }

    fn __and__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = extract_condition(other)?;
        Ok(PyCondition {
            holds: self.holds && rhs.holds,
            description: format!("({}) && ({})", self.description, rhs.description),
            tracked: None,
        })
    }

    fn __or__(&self, other: &Bound<'_, PyAny>) -> PyResult<Self> {
        let rhs = extract_condition(other)?;
        Ok(PyCondition {
            holds: self.holds || rhs.holds,
            description: format!("({}) || ({})", self.description, rhs.description),
            tracked: None,
        })
    }

    fn __invert__(&self) -> Self {
        PyCondition {
            holds: !self.holds,
            description: format!("!({})", self.description),
            tracked: None,
        }
    }

    fn __repr__(&self) -> String {
        format!("Condition({}, holds={})", self.description, self.holds)
    }
}

pub fn extract_condition(obj: &Bound<'_, PyAny>) -> PyResult<PyCondition> {
    if let Ok(c) = obj.extract::<PyCondition>() {
        return Ok(c);
    }
    if let Ok(b) = obj.extract::<bool>() {
        return Ok(PyCondition {
            holds: b,
            description: if b { "true" } else { "false" }.to_string(),
            tracked: None,
        });
    }
    Err(PyTypeError::new_err(
        "expected a Condition (from comparing Quantities) or bool",
    ))
}

// ---------------------------------------------------------------------------
// Symbolic math builtins matching `datum_core::param::Func`
// ---------------------------------------------------------------------------

fn unary_math(func: Func, x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    let q = PyQuantity::from_py(x)?;
    q.combine_unary(TrackOp::Call(func))
}

fn binary_math(func: Func, a: &Bound<'_, PyAny>, b: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    let qa = PyQuantity::from_py(a)?;
    let qb = PyQuantity::from_py(b)?;
    let result = match math_builtin(func.builtin_name(), &[qa.inner, qb.inner]) {
        Some(Ok(q)) => q,
        Some(Err(MathError::Domain(m) | MathError::Signature(m))) => {
            return Err(PyValueError::new_err(m));
        }
        None => {
            return Err(PyValueError::new_err(format!(
                "unknown math builtin `{}`",
                func.builtin_name()
            )));
        }
    };
    let builder_id = pick_builder_id(qa.tracked, qb.tracked);
    let tracked = builder_id.and_then(|bid| {
        with_active_builder_if_id(bid, |bldr| {
            let sa = qa.sym_for(bid);
            let sb = qb.sym_for(bid);
            let sym = bldr.tracker.combine(
                TrackOp::Call(func),
                &[(qa.inner, sa), (qb.inner, sb)],
                result,
            );
            TrackedSym {
                builder_id: bid,
                sym,
            }
        })
    });
    Ok(PyQuantity {
        inner: result,
        tracked,
    })
}

#[pyfunction]
pub fn sin(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Sin, x)
}

#[pyfunction]
pub fn cos(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Cos, x)
}

#[pyfunction]
pub fn tan(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Tan, x)
}

#[pyfunction]
pub fn asin(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Asin, x)
}

#[pyfunction]
pub fn acos(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Acos, x)
}

#[pyfunction]
pub fn sqrt(x: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    unary_math(Func::Sqrt, x)
}

#[pyfunction]
pub fn min_qty(a: &Bound<'_, PyAny>, b: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    binary_math(Func::Min, a, b)
}

#[pyfunction]
pub fn max_qty(a: &Bound<'_, PyAny>, b: &Bound<'_, PyAny>) -> PyResult<PyQuantity> {
    binary_math(Func::Max, a, b)
}

/// Declare a named symbolic parameter in the active design builder.
#[pyfunction]
#[pyo3(signature = (name, value, default=None, description=None, pinned=false))]
pub fn param(
    py: Python<'_>,
    name: &str,
    value: &Bound<'_, PyAny>,
    default: Option<&Bound<'_, PyAny>>,
    description: Option<String>,
    pinned: bool,
) -> PyResult<PyQuantity> {
    let val = PyQuantity::from_py(value)?;
    let def = match default {
        Some(d) => Some(PyQuantity::from_py(d)?.inner),
        None => Some(val.inner),
    };
    let origin = if pinned {
        datum_core::param::ParamOrigin::Pinned
    } else {
        datum_core::param::ParamOrigin::Default
    };
    with_active_builder(|bldr| {
        let span = bldr.capture_span(py);
        let sym = bldr
            .tracker
            .declare_free(name, val.inner, def, origin, description, Some(span));
        Ok(PyQuantity::tracked(val.inner, bldr.id, sym))
    })
}

/// Create a constant dimensioned quantity from a unit suffix (used to build `mm`, `deg`, etc.).
#[pyfunction]
pub fn unit(value: f64, suffix: &str) -> PyResult<PyQuantity> {
    if !value.is_finite() {
        return Err(PyValueError::new_err("unit value must be finite"));
    }
    let q = match suffix {
        "mm" => Quantity::mm(value),
        "cm" => Quantity::mm(value * 10.0),
        "m" => Quantity::mm(value * 1000.0),
        "in" | "inch" => Quantity::mm(value * 25.4),
        "deg" => Quantity::new(value.to_radians(), Dimension::Angle),
        "rad" => Quantity::new(value, Dimension::Angle),
        "N" => Quantity::new(value, Dimension::Force),
        "kN" => Quantity::new(value * 1000.0, Dimension::Force),
        "MPa" => Quantity::new(value, Dimension::Stress),
        "GPa" => Quantity::new(value * 1000.0, Dimension::Stress),
        "t" => Quantity::new(value, Dimension::Mass),
        "kg" => Quantity::new(value * 1e-3, Dimension::Mass),
        "g" => Quantity::new(value * 1e-6, Dimension::Mass),
        "s" => Quantity::new(value, Dimension::Time),
        "count" | "" => Quantity::count(value),
        other => {
            return Err(PyValueError::new_err(format!(
                "unknown unit suffix `{other}`"
            )));
        }
    };
    Ok(PyQuantity::constant(q))
}
