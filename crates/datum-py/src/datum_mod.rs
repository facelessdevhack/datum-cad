//! `.datum -> Python` callable module bridge.
//!
//! Exposes loaded `.datum` modules as first-class Python module objects whose
//! functions can be inspected (`inspect.signature`, `__doc__`, `params`,
//! `contexts`) and called directly with Python `Quantity` values, numbers,
//! structs, lists, tuples, context overrides, and `Design` values returned by
//! earlier calls on the same module.
//!
//! ## Phase 2 wiring contract
//!
//! 1. In `crates/datum-py/src/design.rs`:
//!    - Add field to `PyDesign`:
//!      ```ignore
//!      pub datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
//!      ```
//!      (initialized to `None` in `finish_design`, `compile_datum`, `load_datum`).
//!    - Add constructor on `impl PyDesign`:
//!      ```ignore
//!      pub fn from_datum_call(
//!          name: String,
//!          design: Design,
//!          root: ShapeId,
//!          source_map: SourceMap,
//!          compile_diagnostics: Vec<Diagnostic>,
//!          datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
//!          made_from: MadeFrom,
//!      ) -> Self {
//!          PyDesign {
//!              name,
//!              design,
//!              root,
//!              source_map,
//!              compile_diagnostics,
//!              re_eval: None,
//!              datum_origin,
//!          }
//!      }
//!      ```
//!
//! 2. In `crates/datum-py/src/lib.rs`:
//!    - Add `mod datum_mod;`
//!    - Register classes:
//!      - `m.add_class::<datum_mod::PyDatumModule>()?;`
//!      - `m.add_class::<datum_mod::PyDatumFunction>()?;`
//!      - `m.add_class::<datum_mod::PyDatumStruct>()?;`
//!    - Register functions:
//!      - `m.add_function(wrap_pyfunction!(datum_mod::import_datum, m)?)?;`
//!      - `m.add_function(wrap_pyfunction!(datum_mod::module_from_source, m)?)?;`

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

use datum_core::diag::{render_all_mapped, Diagnostic, SourceMap, Style};
use datum_core::eval::{CallArg, CallReplay, EvalValue};
use datum_core::ir::{format_quantity, Design, ShapeId};
use datum_core::pipeline::{FnMeta, LoadedModule};
use datum_core::units::Quantity;
use datum_core::writes::MadeFrom;
use datum_occt::MemoryGeomCache;
use pyo3::exceptions::{
    PyAttributeError, PyFileNotFoundError, PyKeyError, PyTypeError, PyValueError,
};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyList, PyString, PyTuple};

use crate::design::{PyCheckReport, PyDesign, PyDiagnostic};
use crate::quantity::PyQuantity;
use crate::source::resolve_span;

// ---------------------------------------------------------------------------
// Call origin & shared evaluation context
// ---------------------------------------------------------------------------

/// A projection step applied to the result of a replayed `.datum` call
/// (e.g. reading `.body` off `nema17()` or `[0]` off `jaw(...)`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OriginProjection {
    Field(String),
    Index(usize),
}

/// Replayable provenance attached to a [`PyDesign`] or [`PyDatumStruct`] returned
/// by a `.datum` function call. Passing that object back into another function on
/// the same module replays its call inside the callee's evaluator so shapes,
/// interfaces, connectors, and part metadata share one [`Design`].
#[derive(Clone, Debug)]
pub struct DatumCallOrigin {
    pub module: Arc<LoadedModule>,
    pub replay: CallReplay,
    pub projections: Vec<OriginProjection>,
}

impl DatumCallOrigin {
    pub fn new(module: Arc<LoadedModule>, replay: CallReplay) -> Self {
        DatumCallOrigin {
            module,
            replay,
            projections: Vec::new(),
        }
    }

    pub fn with_field(&self, field: impl Into<String>) -> Self {
        let mut next = self.clone();
        next.projections.push(OriginProjection::Field(field.into()));
        next
    }

    pub fn with_index(&self, index: usize) -> Self {
        let mut next = self.clone();
        next.projections.push(OriginProjection::Index(index));
        next
    }

    /// Lower this origin into a [`CallArg`] for replay inside another evaluation.
    pub fn to_call_arg(&self) -> CallArg {
        let mut arg = CallArg::Replay(self.replay.clone());
        for proj in &self.projections {
            arg = match proj {
                OriginProjection::Field(field) => CallArg::Field {
                    base: Box::new(arg),
                    field: field.clone(),
                },
                OriginProjection::Index(index) => CallArg::Index {
                    base: Box::new(arg),
                    index: *index,
                },
            };
        }
        arg
    }

    /// Whether this origin belongs to the same `.datum` module as `other`.
    pub fn same_module(&self, other: &Arc<LoadedModule>) -> bool {
        Arc::ptr_eq(&self.module, other)
            || (self.module.path.is_some() && self.module.path == other.path)
            || (self.module.name == other.name
                && self.module.source_map.text == other.source_map.text)
    }
}

/// Shared evaluation snapshot used when a `.datum` function returns a container
/// (struct, tuple, or list) holding one or more `Shape`/`Part` handles.
#[derive(Clone, Debug)]
struct EvalDesignContext {
    design: Design,
    source_map: SourceMap,
    diagnostics: Vec<Diagnostic>,
    brep_cache: Arc<MemoryGeomCache>,
    made_from: MadeFrom,
}

// ---------------------------------------------------------------------------
// DatumStruct
// ---------------------------------------------------------------------------

/// A `.datum` struct value returned to Python (e.g. `Size`, `Motor`, `Crosshead`).
///
/// Stores owned [`EvalValue`] fields plus optional replay provenance so it is
/// `Clone + Send + Sync` and round-trips losslessly back into `.datum` calls
/// (including as a `context` override or when carrying `Solid`/`Part` fields).
#[pyclass(name = "DatumStruct", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDatumStruct {
    #[pyo3(get)]
    pub type_name: String,
    pub fields: BTreeMap<String, EvalValue>,
    pub origin: Option<DatumCallOrigin>,
    eval_ctx: Option<Arc<EvalDesignContext>>,
}

impl PyDatumStruct {
    fn field_to_py(&self, py: Python<'_>, key: &str, val: &EvalValue) -> PyResult<Py<PyAny>> {
        let child_origin = self.origin.as_ref().map(|o| o.with_field(key));
        let label = format!("{}.{key}", self.type_name);
        eval_value_to_py_shared(py, val, &label, self.eval_ctx.as_ref(), child_origin)
    }

    fn needs_replay(&self) -> bool {
        matches!(
            self.type_name.as_str(),
            "Profile" | "Path" | "StandardPart"
        ) || self.fields.values().any(EvalValue::contains_ir_handle)
    }
}

#[pymethods]
impl PyDatumStruct {
    fn __getattr__(&self, py: Python<'_>, name: &str) -> PyResult<Py<PyAny>> {
        match self.fields.get(name) {
            Some(val) => self.field_to_py(py, name, val),
            None => Err(PyAttributeError::new_err(format!(
                "DatumStruct `{}` has no field `{name}`",
                self.type_name
            ))),
        }
    }

    fn __getitem__(&self, py: Python<'_>, key: &str) -> PyResult<Py<PyAny>> {
        match self.fields.get(key) {
            Some(val) => self.field_to_py(py, key, val),
            None => Err(PyKeyError::new_err(format!(
                "DatumStruct `{}` has no field `{key}`",
                self.type_name
            ))),
        }
    }

    fn __contains__(&self, key: &str) -> bool {
        self.fields.contains_key(key)
    }

    fn __len__(&self) -> usize {
        self.fields.len()
    }

    pub fn keys(&self) -> Vec<String> {
        self.fields.keys().cloned().collect()
    }

    pub fn items(&self, py: Python<'_>) -> PyResult<Vec<(String, Py<PyAny>)>> {
        let mut out = Vec::with_capacity(self.fields.len());
        for (k, v) in &self.fields {
            out.push((k.clone(), self.field_to_py(py, k, v)?));
        }
        Ok(out)
    }

    pub fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        for (k, v) in &self.fields {
            dict.set_item(k, self.field_to_py(py, k, v)?)?;
        }
        Ok(dict)
    }

    fn __dir__(&self) -> Vec<String> {
        let mut names: Vec<String> = self.fields.keys().cloned().collect();
        for attr in ["type_name", "keys", "items", "to_dict"] {
            if !names.iter().any(|n| n == attr) {
                names.push(attr.to_string());
            }
        }
        names
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> bool {
        match other.extract::<PyRef<'_, PyDatumStruct>>() {
            Ok(rhs) => self.type_name == rhs.type_name && self.fields == rhs.fields,
            Err(_) => false,
        }
    }

    fn __repr__(&self) -> String {
        let parts: Vec<String> = self
            .fields
            .iter()
            .map(|(k, v)| format!("{k}={}", format_eval_value_short(v)))
            .collect();
        format!("{}({})", self.type_name, parts.join(", "))
    }
}

// ---------------------------------------------------------------------------
// DatumFunction
// ---------------------------------------------------------------------------

// A callable `.datum` function exposed on a [`PyDatumModule`].
// Note: intentionally uses a non-doc comment (`//`, not `///`) so PyO3 does not
// populate `Py_tp_doc`, which in CPython would overwrite our per-instance
// `#[getter] fn __doc__` descriptor in `tp_dict`.
#[pyclass(name = "DatumFunction", module = "datum._native")]
#[derive(Clone, Debug)]
pub struct PyDatumFunction {
    module: Arc<LoadedModule>,
    meta: FnMeta,
    bound_context: BTreeMap<String, CallArg>,
    brep_cache: Arc<MemoryGeomCache>,
}

impl PyDatumFunction {
    fn new(module: Arc<LoadedModule>, meta: FnMeta, brep_cache: Arc<MemoryGeomCache>) -> Self {
        PyDatumFunction {
            module,
            meta,
            bound_context: BTreeMap::new(),
            brep_cache,
        }
    }

    fn has_param_named(&self, name: &str) -> bool {
        self.meta.params.iter().any(|p| p.name == name)
    }
}

#[pymethods]
impl PyDatumFunction {
    #[getter]
    fn __name__(&self) -> &str {
        &self.meta.name
    }

    #[getter]
    fn __doc__(&self) -> Option<&str> {
        self.meta.doc.as_deref()
    }

    #[getter]
    pub fn is_pub(&self) -> bool {
        self.meta.is_pub
    }

    #[getter]
    pub fn return_type(&self) -> &str {
        &self.meta.return_type_str
    }

    /// Parameter metadata list (`name`, `type`, `has_default`, `default`, `is_context`, `doc`).
    #[getter]
    pub fn params<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let mut items = Vec::with_capacity(self.meta.params.len());
        for p in &self.meta.params {
            let d = PyDict::new(py);
            d.set_item("name", &p.name)?;
            d.set_item("type", &p.type_str)?;
            d.set_item("has_default", p.has_default)?;
            d.set_item("default", p.default_str.as_deref())?;
            d.set_item("is_context", p.is_context)?;
            d.set_item("doc", p.doc.as_deref())?;
            items.push(d);
        }
        PyList::new(py, items)
    }

    /// Construct a real Python `inspect.Signature` so `inspect.signature(mod.fn)` works.
    #[getter]
    fn __signature__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let inspect = py.import("inspect")?;
        let param_cls = inspect.getattr("Parameter")?;
        let sig_cls = inspect.getattr("Signature")?;
        let pos_or_kw = param_cls.getattr("POSITIONAL_OR_KEYWORD")?;
        let kw_only = param_cls.getattr("KEYWORD_ONLY")?;
        let empty = param_cls.getattr("empty")?;

        let mut py_params: Vec<Py<PyAny>> = Vec::with_capacity(self.meta.params.len());

        // Ordinary (non-context) parameters first. Because `.datum` permits a required
        // parameter after a defaulted one, switch subsequent parameters to KEYWORD_ONLY
        // once a defaulted parameter precedes a required one so `inspect.Signature` stays valid.
        let ordinary: Vec<_> = self.meta.params.iter().filter(|p| !p.is_context).collect();
        let mut seen_default = false;
        let mut force_kw_only = false;
        for (i, p) in ordinary.iter().enumerate() {
            if seen_default && !p.has_default {
                force_kw_only = true;
            }
            if !force_kw_only && p.has_default {
                let any_required_after = ordinary[i + 1..].iter().any(|q| !q.has_default);
                if any_required_after {
                    force_kw_only = true;
                }
            }
            if p.has_default {
                seen_default = true;
            }
            let kind = if force_kw_only { &kw_only } else { &pos_or_kw };
            let kw = PyDict::new(py);
            if p.has_default {
                let default_repr = p.default_str.as_deref().unwrap_or("...");
                kw.set_item("default", default_repr)?;
            } else {
                kw.set_item("default", &empty)?;
            }
            kw.set_item("annotation", &p.type_str)?;
            let param = param_cls.call((&p.name, kind), Some(&kw))?;
            py_params.push(param.unbind());
        }

        // Lowered module `context` parameters as keyword-only parameters with defaults.
        for p in self.meta.params.iter().filter(|p| p.is_context) {
            let kw = PyDict::new(py);
            let default_repr = p.default_str.as_deref().unwrap_or("...");
            kw.set_item("default", default_repr)?;
            kw.set_item("annotation", &p.type_str)?;
            let param = param_cls.call((&p.name, &kw_only), Some(&kw))?;
            py_params.push(param.unbind());
        }

        let sig_kw = PyDict::new(py);
        sig_kw.set_item("return_annotation", &self.meta.return_type_str)?;
        let sig = sig_cls.call((py_params,), Some(&sig_kw))?;
        Ok(sig.unbind())
    }

    /// Return a new callable with bound module `context` overrides (useful even if a
    /// `.datum` function itself declares a parameter named `context`).
    #[pyo3(signature = (**kwargs))]
    pub fn with_context(&self, kwargs: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {
        let mut ctx = self.bound_context.clone();
        if let Some(dict) = kwargs {
            for (k, v) in dict.iter() {
                let key: String = k.extract()?;
                let arg = py_to_call_arg(&v, &self.module, &self.meta.name)?;
                ctx.insert(key, arg);
            }
        }
        Ok(PyDatumFunction {
            module: Arc::clone(&self.module),
            meta: self.meta.clone(),
            bound_context: ctx,
            brep_cache: Arc::clone(&self.brep_cache),
        })
    }

    #[pyo3(signature = (*args, **kwargs))]
    fn __call__(
        &self,
        py: Python<'_>,
        args: &Bound<'_, PyTuple>,
        kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Py<PyAny>> {
        let mut pos_args = Vec::with_capacity(args.len());
        for item in args.iter() {
            pos_args.push(py_to_call_arg(&item, &self.module, &self.meta.name)?);
        }

        let mut kw_args: BTreeMap<String, CallArg> = BTreeMap::new();
        let mut context = self.bound_context.clone();
        let has_context_param = self.has_param_named("context");

        if let Some(dict) = kwargs {
            for (k, v) in dict.iter() {
                let key: String = k.extract()?;
                if key == "context" && !has_context_param {
                    if !v.is_none() {
                        let ctx_dict = v.cast::<PyDict>().map_err(|_| {
                            PyTypeError::new_err(
                                "`context` must be a dict mapping context names to values",
                            )
                        })?;
                        for (ck, cv) in ctx_dict.iter() {
                            let ck_str: String = ck.extract()?;
                            let carg = py_to_call_arg(&cv, &self.module, &self.meta.name)?;
                            context.insert(ck_str, carg);
                        }
                    }
                } else {
                    let arg = py_to_call_arg(&v, &self.module, &self.meta.name)?;
                    kw_args.insert(key, arg);
                }
            }
        }

        let replay = CallReplay {
            fn_name: self.meta.symbol.clone(),
            pos_args,
            kw_args,
            context,
        };
        let call_outcome = py.detach(|| {
            let res = self.module.call(&replay);
            if res.has_errors() {
                let rendered =
                    render_all_mapped(&res.diagnostics, &self.module.source_map, Style::Plain);
                Err(rendered)
            } else {
                Ok(res)
            }
        });
        let res = call_outcome.map_err(PyValueError::new_err)?;

        let Some(val) = res.value else {
            return Ok(py.None());
        };

        let origin = DatumCallOrigin::new(Arc::clone(&self.module), replay);
        let source_map = self.module.source_map.clone();

        // Fast path: top-level Shape or Part moves the evaluated Design directly without cloning.
        match val {
            EvalValue::Shape(id) => {
                let design_name = res
                    .design
                    .part_name(id)
                    .map(str::to_string)
                    .unwrap_or_else(|| self.meta.name.clone());
                let py_design = PyDesign::from_datum_call(
                    design_name,
                    res.design,
                    id,
                    source_map,
                    res.diagnostics,
                    Some(origin),
                    self.module.made_from.clone(),
                )
                .with_module_cache(Arc::clone(&self.brep_cache));
                return Ok(Py::new(py, py_design)?.into_any());
            }
            EvalValue::Part { shape, .. } => {
                let design_name = res
                    .design
                    .part_name(shape)
                    .map(str::to_string)
                    .unwrap_or_else(|| self.meta.name.clone());
                let py_design = PyDesign::from_datum_call(
                    design_name,
                    res.design,
                    shape,
                    source_map,
                    res.diagnostics,
                    Some(origin),
                    self.module.made_from.clone(),
                )
                .with_module_cache(Arc::clone(&self.brep_cache));
                return Ok(Py::new(py, py_design)?.into_any());
            }
            _ => {}
        }

        let ctx = val.contains_ir_handle().then(|| {
            Arc::new(EvalDesignContext {
                design: res.design,
                source_map,
                diagnostics: res.diagnostics,
                brep_cache: Arc::clone(&self.brep_cache),
                made_from: self.module.made_from.clone(),
            })
        });
        eval_value_to_py_shared(py, &val, &self.meta.name, ctx.as_ref(), Some(origin))
    }

    fn __repr__(&self) -> String {
        let params: Vec<String> = self
            .meta
            .params
            .iter()
            .filter(|p| !p.is_context)
            .map(|p| {
                if p.has_default {
                    format!("{}: {} = ...", p.name, p.type_str)
                } else {
                    format!("{}: {}", p.name, p.type_str)
                }
            })
            .collect();
        format!(
            "<DatumFunction {}({}) -> {}>",
            self.meta.name,
            params.join(", "),
            self.meta.return_type_str
        )
    }
}

// ---------------------------------------------------------------------------
// DatumModule
// ---------------------------------------------------------------------------

/// A loaded `.datum` file or module directory exposed as a Python object.
#[pyclass(name = "DatumModule", module = "datum._native")]
pub struct PyDatumModule {
    inner: Arc<LoadedModule>,
    brep_cache: Arc<MemoryGeomCache>,
}

impl PyDatumModule {
    fn from_loaded(loaded: LoadedModule) -> Self {
        PyDatumModule {
            inner: Arc::new(loaded),
            brep_cache: Arc::new(MemoryGeomCache::new()),
        }
    }

    fn lookup_fn(&self, name: &str) -> PyResult<PyDatumFunction> {
        match self.inner.function(name) {
            Some(meta) => Ok(PyDatumFunction::new(
                Arc::clone(&self.inner),
                meta.clone(),
                Arc::clone(&self.brep_cache),
            )),
            None => Err(PyAttributeError::new_err(format!(
                "DatumModule `{}` has no function `{name}`",
                self.inner.name
            ))),
        }
    }
}

#[pymethods]
impl PyDatumModule {
    fn __getattr__(&self, name: &str) -> PyResult<PyDatumFunction> {
        self.lookup_fn(name)
    }

    /// The function `name`, also where a name of the module hides it (`check`, `source`, …).
    pub fn get(&self, name: &str) -> PyResult<PyDatumFunction> {
        self.lookup_fn(name)
    }

    fn __dir__(&self) -> Vec<String> {
        let mut names: Vec<String> = self
            .inner
            .functions
            .iter()
            .map(|f| f.name.clone())
            .collect();
        for attr in [
            "functions",
            "public_functions",
            "path",
            "source",
            "contexts",
            "check",
            "eval_main",
            "get",
            "cache_stats",
            "clear_cache",
        ] {
            if !names.iter().any(|n| n == attr) {
                names.push(attr.to_string());
            }
        }
        names
    }

    /// The names of all functions.
    #[getter]
    pub fn functions(&self) -> Vec<String> {
        self.inner
            .functions
            .iter()
            .map(|f| f.name.clone())
            .collect()
    }

    /// The names of the `pub` functions.
    #[getter]
    pub fn public_functions(&self) -> Vec<String> {
        self.inner
            .public_functions()
            .into_iter()
            .map(|f| f.name.clone())
            .collect()
    }

    #[getter]
    pub fn path(&self) -> Option<String> {
        self.inner.path.as_ref().map(|p| p.display().to_string())
    }

    #[getter]
    pub fn source(&self) -> &str {
        &self.inner.source_map.text
    }

    /// Each `context` with its type, default and the functions that read it.
    #[getter]
    pub fn contexts<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let mut items = Vec::with_capacity(self.inner.contexts.len());
        for c in &self.inner.contexts {
            let d = PyDict::new(py);
            d.set_item("name", &c.name)?;
            d.set_item("type", &c.type_str)?;
            d.set_item("default", &c.default_str)?;
            d.set_item("doc", c.doc.as_deref())?;
            d.set_item("readers", &c.readers)?;
            items.push(d);
        }
        PyList::new(py, items)
    }

    /// Return the static load/parse/context/typecheck report for this module.
    pub fn check(&self, py: Python<'_>) -> PyCheckReport {
        py.detach(|| {
            let accepted = !self.inner.has_errors();
            let rendered = render_all_mapped(
                &self.inner.diagnostics,
                &self.inner.source_map,
                Style::Plain,
            );
            let diagnostics = self
                .inner
                .diagnostics
                .iter()
                .map(|d| diagnostic_to_py(d, &self.inner.source_map))
                .collect();
            PyCheckReport {
                accepted,
                deferred_obligations: 0,
                diagnostics,
                rendered,
            }
        })
    }

    /// Evaluate `fn main` (if declared) with optional parameter overrides and return
    /// its first emitted deliverable as a [`Design`].
    #[pyo3(signature = (overrides=None))]
    pub fn eval_main(
        &self,
        py: Python<'_>,
        overrides: Option<BTreeMap<String, Py<PyAny>>>,
    ) -> PyResult<PyDesign> {
        let mut ov: BTreeMap<String, Quantity> = BTreeMap::new();
        if let Some(map) = overrides {
            for (k, v) in map {
                ov.insert(k, PyQuantity::from_py(v.bind(py))?.inner);
            }
        }
        py.detach(|| {
            let res = self.inner.eval_main(&ov);
            let source_map = res.source_map(&self.inner.name);
            if res.has_errors() {
                let rendered = render_all_mapped(&res.diagnostics, &source_map, Style::Plain);
                return Err(rendered);
            }
            let emitted_roots: Vec<ShapeId> = res
                .emits
                .iter()
                .filter_map(|e| e.shape)
                .collect();
            let root = emitted_roots.first().copied().unwrap_or(ShapeId(0));
            let name = res.part_name().unwrap_or(&self.inner.name).to_string();
            let design = res.design.unwrap_or_default();
            Ok(PyDesign::from_datum_call(
                name,
                design,
                root,
                source_map,
                res.diagnostics,
                None,
                self.inner.made_from.clone(),
            )
            .with_emitted_roots(emitted_roots)
            .with_emits(res.emits)
            .with_module_cache(Arc::clone(&self.brep_cache)))
        })
        .map_err(PyValueError::new_err)
    }

    /// Return in-memory B-rep cache counters (`hits`, `misses`, `stores`, `entries`, `bytes`).
    pub fn cache_stats<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let stats = self.brep_cache.stats();
        let d = PyDict::new(py);
        d.set_item("hits", stats.hits)?;
        d.set_item("misses", stats.misses)?;
        d.set_item("stores", stats.stores)?;
        d.set_item("entries", stats.entries)?;
        d.set_item("bytes", stats.bytes)?;
        Ok(d)
    }

    /// Clear this module's in-memory B-rep cache and reset its counters.
    pub fn clear_cache(&self) {
        self.brep_cache.clear();
    }

    fn __repr__(&self) -> String {
        format!(
            "DatumModule({:?}, functions={}, contexts={}, ok={})",
            self.inner.name,
            self.inner.functions.len(),
            self.inner.contexts.len(),
            !self.inner.has_errors(),
        )
    }
}

// ---------------------------------------------------------------------------
// Module-level entry functions
// ---------------------------------------------------------------------------

/// Load and typecheck a `.datum` file or module directory as a callable [`DatumModule`].
#[pyfunction]
pub fn import_datum(py: Python<'_>, path: PathBuf) -> PyResult<PyDatumModule> {
    let loaded = py.detach(|| {
        if !path.exists() {
            return Err(format!(
                "no such .datum file or module directory: `{}`",
                path.display()
            ));
        }
        Ok(PyDatumModule::from_loaded(LoadedModule::from_path(&path)))
    });
    loaded.map_err(PyFileNotFoundError::new_err)
}

/// Load and typecheck in-memory `.datum` source text as a callable [`DatumModule`].
#[pyfunction]
#[pyo3(signature = (source, name="<datum>"))]
pub fn module_from_source(
    py: Python<'_>,
    source: &str,
    name: &str,
) -> PyResult<PyDatumModule> {
    Ok(py.detach(|| PyDatumModule::from_loaded(LoadedModule::from_source(source, name))))
}

// ---------------------------------------------------------------------------
// Value conversion helpers (Python <-> datum-core)
// ---------------------------------------------------------------------------

fn py_to_call_arg(
    obj: &Bound<'_, PyAny>,
    target_module: &Arc<LoadedModule>,
    fn_name: &str,
) -> PyResult<CallArg> {
    // 1. PyDesign with DatumCallOrigin -> replay in the callee's evaluator
    if let Ok(design_ref) = obj.extract::<PyRef<'_, PyDesign>>() {
        let Some(origin) = &design_ref.datum_origin else {
            return Err(PyValueError::new_err(format!(
                "cannot pass a Python-built Design into `.datum` function `{fn_name}`; \
                 only Designs returned by functions of this `.datum` module can be replayed"
            )));
        };
        if !origin.same_module(target_module) {
            return Err(PyValueError::new_err(format!(
                "cannot pass a Design from `.datum` module `{}` into `{fn_name}` of `{}`",
                origin.module.name, target_module.name
            )));
        }
        return Ok(origin.to_call_arg());
    }

    // 2. PyDatumStruct -> replay if it holds IR handles from this module, else pass as Struct value
    if let Ok(struct_ref) = obj.extract::<PyRef<'_, PyDatumStruct>>() {
        if struct_ref.needs_replay() {
            let Some(origin) = &struct_ref.origin else {
                return Err(PyValueError::new_err(format!(
                    "cannot pass `{}` containing geometry handles into `{fn_name}` without call provenance",
                    struct_ref.type_name
                )));
            };
            if !origin.same_module(target_module) {
                return Err(PyValueError::new_err(format!(
                    "cannot pass `{}` from `.datum` module `{}` into `{fn_name}` of `{}`",
                    struct_ref.type_name, origin.module.name, target_module.name
                )));
            }
            return Ok(origin.to_call_arg());
        }
        return Ok(CallArg::Value(EvalValue::Struct {
            type_name: struct_ref.type_name.clone(),
            fields: struct_ref.fields.clone(),
        }));
    }

    // 3. Dimensioned Quantity
    if let Ok(q) = obj.extract::<PyQuantity>() {
        return Ok(CallArg::Value(EvalValue::Number(q.inner)));
    }

    // 4. bool (must precede int/float since Python bool subclasses int)
    if obj.is_instance_of::<PyBool>() {
        return Ok(CallArg::Value(EvalValue::Bool(obj.extract::<bool>()?)));
    }

    // 5. int / float -> Count quantity
    if let Ok(v) = obj.extract::<f64>() {
        if !v.is_finite() {
            return Err(PyValueError::new_err("numeric argument must be finite"));
        }
        return Ok(CallArg::Value(EvalValue::Number(Quantity::count(v))));
    }

    // 6. str -> Text
    if obj.is_instance_of::<PyString>() {
        return Ok(CallArg::Value(EvalValue::Str(obj.extract::<String>()?)));
    }

    // 7. None -> Unit
    if obj.is_none() {
        return Ok(CallArg::Value(EvalValue::Unit));
    }

    // 8. tuple
    if let Ok(tup) = obj.cast::<PyTuple>() {
        let mut elems = Vec::with_capacity(tup.len());
        for item in tup.iter() {
            elems.push(py_to_call_arg(&item, target_module, fn_name)?);
        }
        return Ok(CallArg::Tuple(elems));
    }

    // 9. list
    if let Ok(list) = obj.cast::<PyList>() {
        let mut elems = Vec::with_capacity(list.len());
        for item in list.iter() {
            elems.push(py_to_call_arg(&item, target_module, fn_name)?);
        }
        return Ok(CallArg::List(elems));
    }

    // 10. dict -> anonymous struct (resolved against target parameter's struct type)
    if let Ok(dict) = obj.cast::<PyDict>() {
        let mut fields = BTreeMap::new();
        for (k, v) in dict.iter() {
            let key: String = k.extract().map_err(|_| {
                PyTypeError::new_err("struct dict keys must be strings")
            })?;
            fields.insert(key, py_to_call_arg(&v, target_module, fn_name)?);
        }
        return Ok(CallArg::Struct {
            type_name: String::new(),
            fields,
        });
    }

    Err(PyTypeError::new_err(format!(
        "unsupported argument type `{}` for `.datum` function `{fn_name}`",
        obj.get_type().name()?
    )))
}

fn eval_value_to_py_shared(
    py: Python<'_>,
    val: &EvalValue,
    label: &str,
    eval_ctx: Option<&Arc<EvalDesignContext>>,
    origin: Option<DatumCallOrigin>,
) -> PyResult<Py<PyAny>> {
    match val {
        EvalValue::Number(q) => Ok(Py::new(py, PyQuantity::constant(*q))?.into_any()),
        EvalValue::Bool(b) => Ok(PyBool::new(py, *b).to_owned().into_any().unbind()),
        EvalValue::Str(s) => Ok(PyString::new(py, s).into_any().unbind()),
        EvalValue::Unit => Ok(py.None()),
        EvalValue::Tuple(elems) => {
            let mut items = Vec::with_capacity(elems.len());
            for (i, e) in elems.iter().enumerate() {
                let child_origin = origin.as_ref().map(|o| o.with_index(i));
                items.push(eval_value_to_py_shared(
                    py,
                    e,
                    &format!("{label}_{i}"),
                    eval_ctx,
                    child_origin,
                )?);
            }
            Ok(PyTuple::new(py, items)?.into_any().unbind())
        }
        EvalValue::List(elems) => {
            let mut items = Vec::with_capacity(elems.len());
            for (i, e) in elems.iter().enumerate() {
                let child_origin = origin.as_ref().map(|o| o.with_index(i));
                items.push(eval_value_to_py_shared(
                    py,
                    e,
                    &format!("{label}_{i}"),
                    eval_ctx,
                    child_origin,
                )?);
            }
            Ok(PyList::new(py, items)?.into_any().unbind())
        }
        EvalValue::Struct { type_name, fields } => {
            let st = PyDatumStruct {
                type_name: type_name.clone(),
                fields: fields.clone(),
                origin,
                eval_ctx: eval_ctx.cloned(),
            };
            Ok(Py::new(py, st)?.into_any())
        }
        EvalValue::Shape(id) => wrap_shape_design(py, *id, label, eval_ctx, origin),
        EvalValue::Part { shape, .. } => wrap_shape_design(py, *shape, label, eval_ctx, origin),
        EvalValue::StandardPart(idx) => {
            let mut fields = BTreeMap::new();
            if let Some(sp) = eval_ctx.and_then(|c| c.design.standard_parts.get(*idx)) {
                fields.insert("kind".to_string(), EvalValue::Str(format!("{:?}", sp.kind)));
                fields.insert(
                    "designation".to_string(),
                    EvalValue::Str(sp.designation.clone()),
                );
            }
            let st = PyDatumStruct {
                type_name: "StandardPart".to_string(),
                fields,
                origin,
                eval_ctx: eval_ctx.cloned(),
            };
            Ok(Py::new(py, st)?.into_any())
        }
        EvalValue::Profile(id) => {
            let mut fields = BTreeMap::new();
            fields.insert("id".to_string(), EvalValue::Number(Quantity::count(id.0 as f64)));
            let st = PyDatumStruct {
                type_name: "Profile".to_string(),
                fields,
                origin,
                eval_ctx: eval_ctx.cloned(),
            };
            Ok(Py::new(py, st)?.into_any())
        }
        EvalValue::Path(id) => {
            let mut fields = BTreeMap::new();
            fields.insert("id".to_string(), EvalValue::Number(Quantity::count(id.0 as f64)));
            let st = PyDatumStruct {
                type_name: "Path".to_string(),
                fields,
                origin,
                eval_ctx: eval_ctx.cloned(),
            };
            Ok(Py::new(py, st)?.into_any())
        }
    }
}

fn wrap_shape_design(
    py: Python<'_>,
    shape: ShapeId,
    label: &str,
    eval_ctx: Option<&Arc<EvalDesignContext>>,
    origin: Option<DatumCallOrigin>,
) -> PyResult<Py<PyAny>> {
    let Some(ctx) = eval_ctx else {
        return Err(PyValueError::new_err(format!(
            "missing evaluated design context for shape `{label}`"
        )));
    };
    let mut design = ctx.design.clone();
    design.scope_root = Some(shape);
    let name = design
        .part_name(shape)
        .map(str::to_string)
        .unwrap_or_else(|| label.to_string());
    let py_design = PyDesign::from_datum_call(
        name,
        design,
        shape,
        ctx.source_map.clone(),
        ctx.diagnostics.clone(),
        origin,
        ctx.made_from.clone(),
    )
    .with_module_cache(Arc::clone(&ctx.brep_cache));
    Ok(Py::new(py, py_design)?.into_any())
}

fn diagnostic_to_py(d: &Diagnostic, map: &SourceMap) -> PyDiagnostic {
    let (file, line, column, source_line) = resolve_span(map, d.span);
    PyDiagnostic {
        severity: d.severity.name().to_lowercase(),
        code: d.code.clone(),
        message: d.message.clone(),
        file,
        line,
        column,
        source_line,
    }
}

fn format_eval_value_short(val: &EvalValue) -> String {
    match val {
        EvalValue::Number(q) => format_quantity(q),
        EvalValue::Bool(b) => b.to_string(),
        EvalValue::Str(s) => format!("{s:?}"),
        EvalValue::Tuple(xs) => {
            let inner: Vec<String> = xs.iter().map(format_eval_value_short).collect();
            format!("({})", inner.join(", "))
        }
        EvalValue::List(xs) => {
            let inner: Vec<String> = xs.iter().map(format_eval_value_short).collect();
            format!("[{}]", inner.join(", "))
        }
        EvalValue::Struct { type_name, fields } => {
            format!("{type_name}({} fields)", fields.len())
        }
        EvalValue::Shape(id) => format!("Solid(#{})", id.0),
        EvalValue::Part { shape, .. } => format!("Part(#{})", shape.0),
        EvalValue::StandardPart(idx) => format!("StandardPart(#{idx})"),
        EvalValue::Profile(id) => format!("Profile(#{})", id.0),
        EvalValue::Path(id) => format!("Path(#{})", id.0),
        EvalValue::Unit => "None".to_string(),
    }
}
