//! In-memory geometry interop for Python (all three layers, zero disk I/O):
//!
//! - **Buffer protocol / NumPy interop** (`PyArrayBuffer`): immutable Rust-owned contiguous
//!   `f32` / `f64` / `u32` buffers of arbitrary dimensionality (1D, 2D, 3D, …) implementing
//!   both Python's PEP 3118 buffer protocol (`__getbuffer__` / `__releasebuffer__`) and
//!   `__array_interface__` v3 so `memoryview(arr)` and `np.asarray(arr)` work with zero copy
//!   and without a Cargo `numpy` dependency.
//! - **Layer A — Tessellated Mesh & Display Metadata** (`PyMesh`, `PyPlacedMesh`,
//!   `PyDisplayFace`, `PyDisplayEdge`): face-tagged triangles, outward vertex normals, exact
//!   analytic face/edge geometry, polylines, and per-body instanced transforms.
//! - **Layer B — Exact Surfaces & B-rep** (`PyBrep`, `PyBrepSolid`, `PyBrepShell`,
//!   `PyBrepFace`, `PyBrepLoop`, `PyBrepCoedge`, `PyBrepEdge`, `PyBrepVertex`,
//!   `PyBrepSurface`, `PyBrepCurve`, `PyBrepCurve2d`, `PyBrepFrame`): exact analytic and
//!   NURBS B-rep topology and geometry from [`GeometryBackend::describe_brep`].
//! - **Layer C — Entry-point Rust functions** for `PyDesign`:
//!   `design_mesh`, `design_meshes`, `design_brep`, `design_to_step_bytes`,
//!   `design_to_stl_bytes`.

use std::ffi::{c_int, c_void, CStr};
use std::fmt::Write as _;
use std::ptr;
use std::sync::Arc;

use datum_core::assembly::{self, Transform};
use datum_core::assembly_export;
use datum_core::diag::{render_all_mapped, Diagnostic, Style};
use datum_core::geom::brep::{
    BrepCoedge, BrepCurve, BrepCurve2d, BrepDesc, BrepEdge, BrepFace, BrepFrame, BrepLoop,
    BrepShell, BrepSolid, BrepSurface, BrepVertex,
};
use datum_core::geom::display::{
    DisplayEdge, DisplayFace, DisplayMesh, EdgeCurve, FaceSurface, PlacedMesh,
};
use datum_core::geom::{
    lower_shape_to, lower_shape_to_memoized, BBox, GeometryBackend, GeometryError, Handle,
    StlOptions, TriMesh,
};
use datum_core::ir::{Design, ShapeId};
use datum_core::step_names;
use datum_occt::OcctBackend;
use pyo3::exceptions::{PyBufferError, PyRuntimeError, PyValueError};
use pyo3::ffi;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyList, PyTuple};

use crate::session::{DesignShared, LoweredSession};

// ---------------------------------------------------------------------------
// Zero-copy Buffer / NumPy array wrapper (`ArrayBuffer`)
// ---------------------------------------------------------------------------

#[derive(Debug)]
enum ArrayData {
    F32(Vec<f32>),
    F64(Vec<f64>),
    U32(Vec<u32>),
}

impl ArrayData {
    fn element_count(&self) -> usize {
        match self {
            Self::F32(v) => v.len(),
            Self::F64(v) => v.len(),
            Self::U32(v) => v.len(),
        }
    }

    fn itemsize(&self) -> usize {
        match self {
            Self::F32(_) => std::mem::size_of::<f32>(),
            Self::F64(_) => std::mem::size_of::<f64>(),
            Self::U32(_) => std::mem::size_of::<u32>(),
        }
    }

    fn byte_len(&self) -> usize {
        self.element_count() * self.itemsize()
    }

    fn as_void_ptr(&self) -> *mut c_void {
        match self {
            Self::F32(v) => v.as_ptr() as *mut c_void,
            Self::F64(v) => v.as_ptr() as *mut c_void,
            Self::U32(v) => v.as_ptr() as *mut c_void,
        }
    }

    fn dtype_name(&self) -> &'static str {
        match self {
            Self::F32(_) => "float32",
            Self::F64(_) => "float64",
            Self::U32(_) => "uint32",
        }
    }

    fn typestr(&self) -> &'static str {
        if cfg!(target_endian = "little") {
            match self {
                Self::F32(_) => "<f4",
                Self::F64(_) => "<f8",
                Self::U32(_) => "<u4",
            }
        } else {
            match self {
                Self::F32(_) => ">f4",
                Self::F64(_) => ">f8",
                Self::U32(_) => ">u4",
            }
        }
    }

    fn format_cstr(&self) -> &'static CStr {
        match self {
            Self::F32(_) => c"f",
            Self::F64(_) => c"d",
            Self::U32(_) => c"I",
        }
    }

    fn to_native_bytes(&self) -> Vec<u8> {
        match self {
            Self::F32(v) => {
                let mut out = Vec::with_capacity(v.len() * std::mem::size_of::<f32>());
                for &x in v {
                    out.extend_from_slice(&x.to_ne_bytes());
                }
                out
            }
            Self::F64(v) => {
                let mut out = Vec::with_capacity(v.len() * std::mem::size_of::<f64>());
                for &x in v {
                    out.extend_from_slice(&x.to_ne_bytes());
                }
                out
            }
            Self::U32(v) => {
                let mut out = Vec::with_capacity(v.len() * std::mem::size_of::<u32>());
                for &x in v {
                    out.extend_from_slice(&x.to_ne_bytes());
                }
                out
            }
        }
    }
}

#[derive(Debug)]
struct ArrayStorage {
    data: ArrayData,
    shape: Box<[isize]>,
    strides: Box<[isize]>,
}

fn compute_shape_strides(shape: &[usize], itemsize: usize) -> (Box<[isize]>, Box<[isize]>) {
    let shape_i: Vec<isize> = shape.iter().map(|&d| d as isize).collect();
    let mut strides = vec![0isize; shape.len()];
    let mut stride = itemsize as isize;
    for i in (0..shape.len()).rev() {
        strides[i] = stride;
        stride = stride.saturating_mul(shape_i[i]);
    }
    (shape_i.into_boxed_slice(), strides.into_boxed_slice())
}

fn slice_to_pylist(
    py: Python<'_>,
    data: &ArrayData,
    shape: &[isize],
    offset: usize,
) -> PyResult<Py<PyAny>> {
    match shape {
        [] => match data {
            ArrayData::F32(v) => Ok(v
                .get(offset)
                .copied()
                .unwrap_or(0.0)
                .into_pyobject(py)?
                .into_any()
                .unbind()),
            ArrayData::F64(v) => Ok(v
                .get(offset)
                .copied()
                .unwrap_or(0.0)
                .into_pyobject(py)?
                .into_any()
                .unbind()),
            ArrayData::U32(v) => Ok(v
                .get(offset)
                .copied()
                .unwrap_or(0)
                .into_pyobject(py)?
                .into_any()
                .unbind()),
        },
        [len] => {
            let n = usize::try_from(*len).unwrap_or(0);
            let end = offset.saturating_add(n);
            match data {
                ArrayData::F32(v) => {
                    let slice = v.get(offset..end).unwrap_or(&[]);
                    Ok(PyList::new(py, slice)?.into_any().unbind())
                }
                ArrayData::F64(v) => {
                    let slice = v.get(offset..end).unwrap_or(&[]);
                    Ok(PyList::new(py, slice)?.into_any().unbind())
                }
                ArrayData::U32(v) => {
                    let slice = v.get(offset..end).unwrap_or(&[]);
                    Ok(PyList::new(py, slice)?.into_any().unbind())
                }
            }
        }
        [len, rest @ ..] => {
            let n = usize::try_from(*len).unwrap_or(0);
            let inner_stride: usize = rest
                .iter()
                .try_fold(1usize, |acc, &d| acc.checked_mul(usize::try_from(d).ok()?))
                .unwrap_or(0);
            let mut items = Vec::with_capacity(n);
            for i in 0..n {
                items.push(slice_to_pylist(py, data, rest, offset + i * inner_stride)?);
            }
            Ok(PyList::new(py, items)?.into_any().unbind())
        }
    }
}

/// Zero-copy, read-only contiguous numeric buffer backed by Rust memory.
///
/// Implements both PEP 3118 (`memoryview(buf)`) and `__array_interface__` (`np.asarray(buf)`).
#[pyclass(name = "ArrayBuffer", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyArrayBuffer {
    inner: Arc<ArrayStorage>,
}

impl PyArrayBuffer {
    fn from_data(data: ArrayData, shape: &[usize]) -> Self {
        let itemsize = data.itemsize();
        let (shape_box, strides_box) = compute_shape_strides(shape, itemsize);
        Self {
            inner: Arc::new(ArrayStorage {
                data,
                shape: shape_box,
                strides: strides_box,
            }),
        }
    }

    pub fn from_f32(data: Vec<f32>, shape: &[usize]) -> Self {
        Self::from_data(ArrayData::F32(data), shape)
    }

    pub fn from_f64(data: Vec<f64>, shape: &[usize]) -> Self {
        Self::from_data(ArrayData::F64(data), shape)
    }

    pub fn from_u32(data: Vec<u32>, shape: &[usize]) -> Self {
        Self::from_data(ArrayData::U32(data), shape)
    }

    fn from_f32_vec3(points: &[[f32; 3]]) -> Self {
        let mut flat = Vec::with_capacity(points.len() * 3);
        for p in points {
            flat.extend_from_slice(p);
        }
        Self::from_f32(flat, &[points.len(), 3])
    }

    fn from_f64_vec3(points: &[[f64; 3]]) -> Self {
        let mut flat = Vec::with_capacity(points.len() * 3);
        for p in points {
            flat.extend_from_slice(p);
        }
        Self::from_f64(flat, &[points.len(), 3])
    }

    fn from_f64_vec2(points: &[[f64; 2]]) -> Self {
        let mut flat = Vec::with_capacity(points.len() * 2);
        for p in points {
            flat.extend_from_slice(p);
        }
        Self::from_f64(flat, &[points.len(), 2])
    }

    fn from_u32_vec3(tris: &[[u32; 3]]) -> Self {
        let mut flat = Vec::with_capacity(tris.len() * 3);
        for t in tris {
            flat.extend_from_slice(t);
        }
        Self::from_u32(flat, &[tris.len(), 3])
    }

    fn from_transform(at: &Transform) -> Self {
        let r = &at.rot;
        let t = &at.trans;
        let mat = vec![
            r[0][0], r[0][1], r[0][2], t[0], r[1][0], r[1][1], r[1][2], t[1], r[2][0], r[2][1],
            r[2][2], t[2], 0.0, 0.0, 0.0, 1.0,
        ];
        Self::from_f64(mat, &[4, 4])
    }
}

#[pymethods]
impl PyArrayBuffer {
    #[getter]
    pub fn shape<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        let dims: Vec<usize> = self
            .inner
            .shape
            .iter()
            .map(|&d| usize::try_from(d).unwrap_or(0))
            .collect();
        PyTuple::new(py, dims)
    }

    #[getter]
    pub fn dtype(&self) -> &'static str {
        self.inner.data.dtype_name()
    }

    #[getter]
    pub fn ndim(&self) -> usize {
        self.inner.shape.len()
    }

    #[getter]
    pub fn size(&self) -> usize {
        self.inner.data.element_count()
    }

    #[getter]
    pub fn nbytes(&self) -> usize {
        self.inner.data.byte_len()
    }

    #[getter]
    pub fn itemsize(&self) -> usize {
        self.inner.data.itemsize()
    }

    fn __len__(&self) -> usize {
        self.inner
            .shape
            .first()
            .and_then(|&d| usize::try_from(d).ok())
            .unwrap_or(0)
    }

    pub fn tobytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let bytes = py.detach(|| self.inner.data.to_native_bytes());
        PyBytes::new(py, &bytes)
    }

    pub fn tolist(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        slice_to_pylist(py, &self.inner.data, &self.inner.shape, 0)
    }

    #[getter]
    pub fn __array_interface__<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        dict.set_item("shape", self.shape(py)?)?;
        dict.set_item("typestr", self.inner.data.typestr())?;
        let ptr_addr = self.inner.data.as_void_ptr() as usize;
        dict.set_item("data", (ptr_addr, true))?;
        dict.set_item("version", 3)?;
        Ok(dict)
    }

    unsafe fn __getbuffer__(
        slf: Bound<'_, Self>,
        view: *mut ffi::Py_buffer,
        flags: c_int,
    ) -> PyResult<()> {
        if view.is_null() {
            return Err(PyBufferError::new_err("View is null"));
        }
        if (flags & ffi::PyBUF_WRITABLE) == ffi::PyBUF_WRITABLE {
            return Err(PyBufferError::new_err("ArrayBuffer is read-only"));
        }

        let (buf_ptr, byte_len, itemsize, format_cstr, shape_ptr, strides_ptr, ndim, is_f_contig) = {
            let borrowed = slf.borrow();
            let st = &borrowed.inner;
            let non_trivial_dims = st.shape.iter().filter(|&&d| d > 1).count();
            let has_zero = st.shape.contains(&0);
            let is_f_contig = has_zero || non_trivial_dims <= 1;
            (
                st.data.as_void_ptr(),
                st.data.byte_len() as isize,
                st.data.itemsize() as isize,
                st.data.format_cstr(),
                st.shape.as_ptr(),
                st.strides.as_ptr(),
                st.shape.len() as c_int,
                is_f_contig,
            )
        };

        if (flags & ffi::PyBUF_F_CONTIGUOUS) == ffi::PyBUF_F_CONTIGUOUS && !is_f_contig {
            return Err(PyBufferError::new_err(
                "ArrayBuffer is C-contiguous, not Fortran-contiguous",
            ));
        }

        // SAFETY: `view` is non-null. `buf_ptr`, `shape_ptr`, and `strides_ptr` point into the
        // immutable heap allocations owned by `Arc<ArrayStorage>`, which stays alive until
        // CPython releases `(*view).obj`. `format_cstr` is a `'static` C string literal.
        unsafe {
            (*view).obj = slf.into_ptr();
            (*view).buf = buf_ptr;
            (*view).len = byte_len;
            (*view).readonly = 1;
            (*view).itemsize = itemsize;
            (*view).format = if (flags & ffi::PyBUF_FORMAT) == ffi::PyBUF_FORMAT {
                format_cstr.as_ptr().cast_mut()
            } else {
                ptr::null_mut()
            };
            if (flags & ffi::PyBUF_ND) == ffi::PyBUF_ND {
                (*view).ndim = ndim;
                (*view).shape = shape_ptr.cast_mut();
            } else {
                (*view).ndim = 1;
                (*view).shape = ptr::null_mut();
            }
            (*view).strides = if (flags & ffi::PyBUF_STRIDES) == ffi::PyBUF_STRIDES {
                strides_ptr.cast_mut()
            } else {
                ptr::null_mut()
            };
            (*view).suboffsets = ptr::null_mut();
            (*view).internal = ptr::null_mut();
        }
        Ok(())
    }

    unsafe fn __releasebuffer__(&self, _view: *mut ffi::Py_buffer) {
        // Nothing to free: backing data, shape, and strides live in the immutable
        // `Arc<ArrayStorage>`, and `format` is a `'static` CStr.
    }

    fn __repr__(&self) -> String {
        let dims: Vec<String> = self.inner.shape.iter().map(ToString::to_string).collect();
        format!(
            "ArrayBuffer(shape=({}), dtype='{}')",
            if dims.len() == 1 {
                format!("{},", dims[0])
            } else {
                dims.join(", ")
            },
            self.inner.data.dtype_name()
        )
    }
}

// ---------------------------------------------------------------------------
// Layer A — Tessellated Mesh & Display Metadata
// ---------------------------------------------------------------------------

fn face_surface_kind(s: &FaceSurface) -> String {
    match s {
        FaceSurface::Plane { .. } => "plane".to_string(),
        FaceSurface::Cylinder { .. } => "cylinder".to_string(),
        FaceSurface::Cone { .. } => "cone".to_string(),
        FaceSurface::Sphere { .. } => "sphere".to_string(),
        FaceSurface::Torus { .. } => "torus".to_string(),
        FaceSurface::Other { kind } => kind.clone(),
    }
}

fn face_surface_to_dict<'py>(py: Python<'py>, s: &FaceSurface) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    match s {
        FaceSurface::Plane { origin, normal } => {
            d.set_item("kind", "plane")?;
            d.set_item("origin", *origin)?;
            d.set_item("normal", *normal)?;
        }
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => {
            d.set_item("kind", "cylinder")?;
            d.set_item("origin", *origin)?;
            d.set_item("axis", *axis)?;
            d.set_item("radius", *radius)?;
            d.set_item("internal", *internal)?;
        }
        FaceSurface::Cone {
            origin,
            axis,
            radius,
            semi_angle,
            internal,
        } => {
            d.set_item("kind", "cone")?;
            d.set_item("origin", *origin)?;
            d.set_item("axis", *axis)?;
            d.set_item("radius", *radius)?;
            d.set_item("semi_angle", *semi_angle)?;
            d.set_item("internal", *internal)?;
        }
        FaceSurface::Sphere {
            center,
            radius,
            internal,
        } => {
            d.set_item("kind", "sphere")?;
            d.set_item("center", *center)?;
            d.set_item("radius", *radius)?;
            d.set_item("internal", *internal)?;
        }
        FaceSurface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => {
            d.set_item("kind", "torus")?;
            d.set_item("center", *center)?;
            d.set_item("axis", *axis)?;
            d.set_item("major_radius", *major_radius)?;
            d.set_item("minor_radius", *minor_radius)?;
        }
        FaceSurface::Other { kind } => {
            d.set_item("kind", kind.as_str())?;
        }
    }
    Ok(d)
}

fn edge_curve_kind(c: &EdgeCurve) -> String {
    match c {
        EdgeCurve::Line { .. } => "line".to_string(),
        EdgeCurve::Circle { .. } => "circle".to_string(),
        EdgeCurve::Other { kind } => kind.clone(),
    }
}

fn edge_curve_to_dict<'py>(py: Python<'py>, c: &EdgeCurve) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    match c {
        EdgeCurve::Line { direction } => {
            d.set_item("kind", "line")?;
            d.set_item("direction", *direction)?;
        }
        EdgeCurve::Circle {
            center,
            axis,
            radius,
            full,
        } => {
            d.set_item("kind", "circle")?;
            d.set_item("center", *center)?;
            d.set_item("axis", *axis)?;
            d.set_item("radius", *radius)?;
            d.set_item("full", *full)?;
        }
        EdgeCurve::Other { kind } => {
            d.set_item("kind", kind.as_str())?;
        }
    }
    Ok(d)
}

#[pyclass(name = "DisplayFaceInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDisplayFace {
    #[pyo3(get)]
    pub ordinal: u32,
    #[pyo3(get)]
    pub kind: String,
    surface_inner: FaceSurface,
    #[pyo3(get)]
    pub area: f64,
    #[pyo3(get)]
    pub centroid: [f64; 3],
    #[pyo3(get)]
    pub bbox_min: [f64; 3],
    #[pyo3(get)]
    pub bbox_max: [f64; 3],
}

impl PyDisplayFace {
    fn from_core(ordinal: u32, face: &DisplayFace) -> Self {
        Self {
            ordinal,
            kind: face_surface_kind(&face.surface),
            surface_inner: face.surface.clone(),
            area: face.area,
            centroid: face.centroid,
            bbox_min: face.bbox_min,
            bbox_max: face.bbox_max,
        }
    }
}

#[pymethods]
impl PyDisplayFace {
    #[getter]
    pub fn surface<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        face_surface_to_dict(py, &self.surface_inner)
    }

    fn __repr__(&self) -> String {
        format!(
            "DisplayFaceInfo(ordinal={}, kind='{}', area={:.4})",
            self.ordinal, self.kind, self.area
        )
    }
}

#[pyclass(name = "DisplayEdgeInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDisplayEdge {
    #[pyo3(get)]
    pub ordinal: u32,
    #[pyo3(get)]
    pub kind: String,
    curve_inner: EdgeCurve,
    #[pyo3(get)]
    pub length: f64,
    #[pyo3(get)]
    pub ends: [[f64; 3]; 2],
    #[pyo3(get)]
    pub points: PyArrayBuffer,
    #[pyo3(get)]
    pub faces: Vec<u32>,
    #[pyo3(get)]
    pub smooth: bool,
}

impl PyDisplayEdge {
    fn from_core(ordinal: u32, edge: &DisplayEdge) -> Self {
        Self {
            ordinal,
            kind: edge_curve_kind(&edge.curve),
            curve_inner: edge.curve.clone(),
            length: edge.length,
            ends: edge.ends,
            points: PyArrayBuffer::from_f32_vec3(&edge.points),
            faces: edge.faces.clone(),
            smooth: edge.smooth,
        }
    }
}

#[pymethods]
impl PyDisplayEdge {
    #[getter]
    pub fn curve<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        edge_curve_to_dict(py, &self.curve_inner)
    }

    fn __repr__(&self) -> String {
        format!(
            "DisplayEdgeInfo(ordinal={}, kind='{}', length={:.4}, smooth={})",
            self.ordinal, self.kind, self.length, self.smooth
        )
    }
}

#[pyclass(name = "Mesh", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMesh {
    /// `(n, 3)` `float32`, in mm.
    #[pyo3(get)]
    pub vertices: PyArrayBuffer,
    /// `(n, 3)` `float32`, one for each vertex.
    #[pyo3(get)]
    pub normals: PyArrayBuffer,
    /// `(m, 3)` `uint32`: indices into `vertices`.
    #[pyo3(get)]
    pub triangles: PyArrayBuffer,
    /// `(m,)` `uint32`: the entry of `faces` that a triangle is part of.
    #[pyo3(get)]
    pub triangle_face_ids: PyArrayBuffer,
    #[pyo3(get)]
    pub faces: Vec<PyDisplayFace>,
    #[pyo3(get)]
    pub edges: Vec<PyDisplayEdge>,
    #[pyo3(get)]
    pub bbox_min: [f64; 3],
    #[pyo3(get)]
    pub bbox_max: [f64; 3],
}

impl PyMesh {
    pub(crate) fn empty() -> Self {
        Self {
            vertices: PyArrayBuffer::from_f32(Vec::new(), &[0, 3]),
            normals: PyArrayBuffer::from_f32(Vec::new(), &[0, 3]),
            triangles: PyArrayBuffer::from_u32(Vec::new(), &[0, 3]),
            triangle_face_ids: PyArrayBuffer::from_u32(Vec::new(), &[0]),
            faces: Vec::new(),
            edges: Vec::new(),
            bbox_min: [0.0; 3],
            bbox_max: [0.0; 3],
        }
    }

    fn from_display_mesh(mesh: &DisplayMesh) -> Self {
        let (bbox_min, bbox_max) = display_mesh_bbox(mesh);
        let faces: Vec<PyDisplayFace> = mesh
            .faces
            .iter()
            .enumerate()
            .map(|(i, f)| PyDisplayFace::from_core(i as u32, f))
            .collect();
        let edges: Vec<PyDisplayEdge> = mesh
            .edges
            .iter()
            .enumerate()
            .map(|(i, e)| PyDisplayEdge::from_core(i as u32, e))
            .collect();
        Self {
            vertices: PyArrayBuffer::from_f32_vec3(&mesh.positions),
            normals: PyArrayBuffer::from_f32_vec3(&mesh.normals),
            triangles: PyArrayBuffer::from_u32_vec3(&mesh.tris),
            triangle_face_ids: PyArrayBuffer::from_u32(
                mesh.tri_face.clone(),
                &[mesh.tri_face.len()],
            ),
            faces,
            edges,
            bbox_min,
            bbox_max,
        }
    }
}

#[pymethods]
impl PyMesh {
    #[getter]
    pub fn num_vertices(&self) -> usize {
        self.vertices.__len__()
    }

    #[getter]
    pub fn num_triangles(&self) -> usize {
        self.triangles.__len__()
    }

    #[getter]
    pub fn num_faces(&self) -> usize {
        self.faces.len()
    }

    #[getter]
    pub fn num_edges(&self) -> usize {
        self.edges.len()
    }

    fn __repr__(&self) -> String {
        format!(
            "Mesh(vertices={}, triangles={}, faces={}, edges={})",
            self.num_vertices(),
            self.num_triangles(),
            self.num_faces(),
            self.num_edges()
        )
    }
}

#[pyclass(name = "PlacedMesh", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyPlacedMesh {
    #[pyo3(get)]
    pub name: String,
    /// In the frame of the part itself: `world_mesh()` puts it in its place.
    #[pyo3(get)]
    pub mesh: PyMesh,
    /// 4×4, row by row: from the frame of the part to that of the assembly.
    #[pyo3(get)]
    pub transform: PyArrayBuffer,
    #[pyo3(get)]
    pub bbox_min: [f64; 3],
    #[pyo3(get)]
    pub bbox_max: [f64; 3],
    placed: Arc<PlacedMesh>,
}

impl PyPlacedMesh {
    pub(crate) fn from_placed(name: String, placed: Arc<PlacedMesh>) -> Self {
        let mesh = PyMesh::from_display_mesh(&placed.mesh);
        let (bbox_min, bbox_max) = union_bbox(&placed.boxes)
            .unwrap_or_else(|| transform_bbox_corners(mesh.bbox_min, mesh.bbox_max, &placed.at));
        let transform = PyArrayBuffer::from_transform(&placed.at);
        Self {
            name,
            mesh,
            transform,
            bbox_min,
            bbox_max,
            placed,
        }
    }
}

#[pymethods]
impl PyPlacedMesh {
    /// Return this body's tessellated [`Mesh`] transformed into world coordinates
    /// (applying `self.transform` to positions, normals, winding, faces, and edges).
    pub fn world_mesh(&self) -> PyResult<PyMesh> {
        placed_to_world_mesh(&self.placed).map_err(PyRuntimeError::new_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "PlacedMesh(name={:?}, vertices={}, triangles={})",
            self.name,
            self.mesh.num_vertices(),
            self.mesh.num_triangles()
        )
    }
}

// ---------------------------------------------------------------------------
// Layer B — Exact Surfaces & B-rep (`BrepDesc`)
// ---------------------------------------------------------------------------

#[pyclass(name = "BrepFrameInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepFrame {
    #[pyo3(get)]
    pub origin: [f64; 3],
    #[pyo3(get)]
    pub x: [f64; 3],
    #[pyo3(get)]
    pub y: [f64; 3],
    #[pyo3(get)]
    pub z: [f64; 3],
    #[pyo3(get)]
    pub right_handed: bool,
}

impl From<&BrepFrame> for PyBrepFrame {
    fn from(f: &BrepFrame) -> Self {
        Self {
            origin: f.origin,
            x: f.x,
            y: f.y,
            z: f.z,
            right_handed: f.right_handed(),
        }
    }
}

#[pymethods]
impl PyBrepFrame {
    fn __repr__(&self) -> String {
        format!(
            "BrepFrameInfo(origin=[{:.3}, {:.3}, {:.3}], z=[{:.3}, {:.3}, {:.3}], right_handed={})",
            self.origin[0],
            self.origin[1],
            self.origin[2],
            self.z[0],
            self.z[1],
            self.z[2],
            self.right_handed
        )
    }
}

#[pyclass(name = "BrepSurfaceInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepSurface {
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub frame: Option<PyBrepFrame>,
    #[pyo3(get)]
    pub radius: Option<f64>,
    #[pyo3(get)]
    pub semi_angle: Option<f64>,
    #[pyo3(get)]
    pub major_radius: Option<f64>,
    #[pyo3(get)]
    pub minor_radius: Option<f64>,
    #[pyo3(get)]
    pub u_degree: Option<u32>,
    #[pyo3(get)]
    pub v_degree: Option<u32>,
    #[pyo3(get)]
    pub nu: Option<usize>,
    #[pyo3(get)]
    pub nv: Option<usize>,
    #[pyo3(get)]
    pub poles: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub weights: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub u_knots: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub u_mults: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub v_knots: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub v_mults: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub u_periodic: Option<bool>,
    #[pyo3(get)]
    pub v_periodic: Option<bool>,
}

impl From<&BrepSurface> for PyBrepSurface {
    fn from(s: &BrepSurface) -> Self {
        let mut out = Self {
            kind: s.kind().to_string(),
            frame: None,
            radius: None,
            semi_angle: None,
            major_radius: None,
            minor_radius: None,
            u_degree: None,
            v_degree: None,
            nu: None,
            nv: None,
            poles: None,
            weights: None,
            u_knots: None,
            u_mults: None,
            v_knots: None,
            v_mults: None,
            u_periodic: None,
            v_periodic: None,
        };
        match s {
            BrepSurface::Plane { frame } => {
                out.frame = Some(frame.into());
            }
            BrepSurface::Cylinder { frame, radius } | BrepSurface::Sphere { frame, radius } => {
                out.frame = Some(frame.into());
                out.radius = Some(*radius);
            }
            BrepSurface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                out.frame = Some(frame.into());
                out.radius = Some(*radius);
                out.semi_angle = Some(*semi_angle);
            }
            BrepSurface::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                out.frame = Some(frame.into());
                out.major_radius = Some(*major_radius);
                out.minor_radius = Some(*minor_radius);
            }
            BrepSurface::BSpline(b) => {
                out.u_degree = Some(b.u_degree);
                out.v_degree = Some(b.v_degree);
                out.nu = Some(b.nu);
                out.nv = Some(b.nv);
                let mut flat_poles = Vec::with_capacity(b.poles.len() * 3);
                for p in &b.poles {
                    flat_poles.extend_from_slice(p);
                }
                out.poles = Some(PyArrayBuffer::from_f64(flat_poles, &[b.nu, b.nv, 3]));
                out.weights = b
                    .weights
                    .as_ref()
                    .map(|w| PyArrayBuffer::from_f64(w.clone(), &[b.nu, b.nv]));
                out.u_knots = Some(PyArrayBuffer::from_f64(
                    b.u_knots.clone(),
                    &[b.u_knots.len()],
                ));
                out.u_mults = Some(PyArrayBuffer::from_u32(
                    b.u_mults.clone(),
                    &[b.u_mults.len()],
                ));
                out.v_knots = Some(PyArrayBuffer::from_f64(
                    b.v_knots.clone(),
                    &[b.v_knots.len()],
                ));
                out.v_mults = Some(PyArrayBuffer::from_u32(
                    b.v_mults.clone(),
                    &[b.v_mults.len()],
                ));
                out.u_periodic = Some(b.u_periodic);
                out.v_periodic = Some(b.v_periodic);
            }
        }
        out
    }
}

#[pymethods]
impl PyBrepSurface {
    fn __repr__(&self) -> String {
        match self.kind.as_str() {
            "cylinder" | "sphere" => format!(
                "BrepSurfaceInfo(kind='{}', radius={:?})",
                self.kind, self.radius
            ),
            "cone" => format!(
                "BrepSurfaceInfo(kind='cone', radius={:?}, semi_angle={:?})",
                self.radius, self.semi_angle
            ),
            "torus" => format!(
                "BrepSurfaceInfo(kind='torus', major_radius={:?}, minor_radius={:?})",
                self.major_radius, self.minor_radius
            ),
            "bspline" => format!(
                "BrepSurfaceInfo(kind='bspline', u_degree={:?}, v_degree={:?}, nu={:?}, nv={:?})",
                self.u_degree, self.v_degree, self.nu, self.nv
            ),
            _ => format!("BrepSurfaceInfo(kind='{}')", self.kind),
        }
    }
}

#[pyclass(name = "BrepCurveInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepCurve {
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub origin: Option<[f64; 3]>,
    #[pyo3(get)]
    pub dir: Option<[f64; 3]>,
    #[pyo3(get)]
    pub frame: Option<PyBrepFrame>,
    #[pyo3(get)]
    pub radius: Option<f64>,
    #[pyo3(get)]
    pub major_radius: Option<f64>,
    #[pyo3(get)]
    pub minor_radius: Option<f64>,
    #[pyo3(get)]
    pub focal: Option<f64>,
    #[pyo3(get)]
    pub degree: Option<u32>,
    #[pyo3(get)]
    pub poles: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub weights: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub knots: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub mults: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub periodic: Option<bool>,
}

impl From<&BrepCurve> for PyBrepCurve {
    fn from(c: &BrepCurve) -> Self {
        let mut out = Self {
            kind: c.kind().to_string(),
            origin: None,
            dir: None,
            frame: None,
            radius: None,
            major_radius: None,
            minor_radius: None,
            focal: None,
            degree: None,
            poles: None,
            weights: None,
            knots: None,
            mults: None,
            periodic: None,
        };
        match c {
            BrepCurve::Line { origin, dir } => {
                out.origin = Some(*origin);
                out.dir = Some(*dir);
            }
            BrepCurve::Circle { frame, radius } => {
                out.frame = Some(frame.into());
                out.radius = Some(*radius);
            }
            BrepCurve::Ellipse {
                frame,
                major_radius,
                minor_radius,
            }
            | BrepCurve::Hyperbola {
                frame,
                major_radius,
                minor_radius,
            } => {
                out.frame = Some(frame.into());
                out.major_radius = Some(*major_radius);
                out.minor_radius = Some(*minor_radius);
            }
            BrepCurve::Parabola { frame, focal } => {
                out.frame = Some(frame.into());
                out.focal = Some(*focal);
            }
            BrepCurve::BSpline(b) => {
                out.degree = Some(b.degree);
                out.poles = Some(PyArrayBuffer::from_f64_vec3(&b.poles));
                out.weights = b
                    .weights
                    .as_ref()
                    .map(|w| PyArrayBuffer::from_f64(w.clone(), &[w.len()]));
                out.knots = Some(PyArrayBuffer::from_f64(b.knots.clone(), &[b.knots.len()]));
                out.mults = Some(PyArrayBuffer::from_u32(b.mults.clone(), &[b.mults.len()]));
                out.periodic = Some(b.periodic);
            }
        }
        out
    }
}

#[pymethods]
impl PyBrepCurve {
    fn __repr__(&self) -> String {
        format!("BrepCurveInfo(kind='{}')", self.kind)
    }
}

#[pyclass(name = "BrepCurve2dInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepCurve2d {
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub origin: Option<[f64; 2]>,
    #[pyo3(get)]
    pub dir: Option<[f64; 2]>,
    #[pyo3(get)]
    pub center: Option<[f64; 2]>,
    #[pyo3(get)]
    pub x: Option<[f64; 2]>,
    #[pyo3(get)]
    pub y: Option<[f64; 2]>,
    #[pyo3(get)]
    pub radius: Option<f64>,
    #[pyo3(get)]
    pub major_radius: Option<f64>,
    #[pyo3(get)]
    pub minor_radius: Option<f64>,
    #[pyo3(get)]
    pub focal: Option<f64>,
    #[pyo3(get)]
    pub degree: Option<u32>,
    #[pyo3(get)]
    pub poles: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub weights: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub knots: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub mults: Option<PyArrayBuffer>,
    #[pyo3(get)]
    pub periodic: Option<bool>,
}

impl From<&BrepCurve2d> for PyBrepCurve2d {
    fn from(c: &BrepCurve2d) -> Self {
        let kind = match c {
            BrepCurve2d::Line { .. } => "line",
            BrepCurve2d::Circle { .. } => "circle",
            BrepCurve2d::Ellipse { .. } => "ellipse",
            BrepCurve2d::BSpline(_) => "bspline",
            BrepCurve2d::Hyperbola { .. } => "hyperbola",
            BrepCurve2d::Parabola { .. } => "parabola",
        };
        let mut out = Self {
            kind: kind.to_string(),
            origin: None,
            dir: None,
            center: None,
            x: None,
            y: None,
            radius: None,
            major_radius: None,
            minor_radius: None,
            focal: None,
            degree: None,
            poles: None,
            weights: None,
            knots: None,
            mults: None,
            periodic: None,
        };
        match c {
            BrepCurve2d::Line { origin, dir } => {
                out.origin = Some(*origin);
                out.dir = Some(*dir);
            }
            BrepCurve2d::Circle {
                center,
                x,
                y,
                radius,
            } => {
                out.center = Some(*center);
                out.x = Some(*x);
                out.y = Some(*y);
                out.radius = Some(*radius);
            }
            BrepCurve2d::Ellipse {
                center,
                x,
                y,
                major_radius,
                minor_radius,
            }
            | BrepCurve2d::Hyperbola {
                center,
                x,
                y,
                major_radius,
                minor_radius,
            } => {
                out.center = Some(*center);
                out.x = Some(*x);
                out.y = Some(*y);
                out.major_radius = Some(*major_radius);
                out.minor_radius = Some(*minor_radius);
            }
            BrepCurve2d::Parabola {
                center,
                x,
                y,
                focal,
            } => {
                out.center = Some(*center);
                out.x = Some(*x);
                out.y = Some(*y);
                out.focal = Some(*focal);
            }
            BrepCurve2d::BSpline(b) => {
                out.degree = Some(b.degree);
                out.poles = Some(PyArrayBuffer::from_f64_vec2(&b.poles));
                out.weights = b
                    .weights
                    .as_ref()
                    .map(|w| PyArrayBuffer::from_f64(w.clone(), &[w.len()]));
                out.knots = Some(PyArrayBuffer::from_f64(b.knots.clone(), &[b.knots.len()]));
                out.mults = Some(PyArrayBuffer::from_u32(b.mults.clone(), &[b.mults.len()]));
                out.periodic = Some(b.periodic);
            }
        }
        out
    }
}

#[pymethods]
impl PyBrepCurve2d {
    fn __repr__(&self) -> String {
        format!("BrepCurve2dInfo(kind='{}')", self.kind)
    }
}

#[pyclass(name = "BrepCoedgeInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepCoedge {
    #[pyo3(get)]
    pub edge: usize,
    #[pyo3(get)]
    pub reversed: bool,
    #[pyo3(get)]
    pub pcurve: Option<PyBrepCurve2d>,
    #[pyo3(get)]
    pub pcurve_range: Option<[f64; 2]>,
}

impl From<&BrepCoedge> for PyBrepCoedge {
    fn from(c: &BrepCoedge) -> Self {
        Self {
            edge: c.edge,
            reversed: c.reversed,
            pcurve: c.pcurve.as_ref().map(|p| (&p.curve).into()),
            pcurve_range: c.pcurve.as_ref().map(|p| p.range),
        }
    }
}

#[pymethods]
impl PyBrepCoedge {
    fn __repr__(&self) -> String {
        format!(
            "BrepCoedgeInfo(edge={}, reversed={}, has_pcurve={})",
            self.edge,
            self.reversed,
            self.pcurve.is_some()
        )
    }
}

#[pyclass(name = "BrepLoopInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepLoop {
    #[pyo3(get)]
    pub coedges: Vec<PyBrepCoedge>,
}

impl From<&BrepLoop> for PyBrepLoop {
    fn from(l: &BrepLoop) -> Self {
        Self {
            coedges: l.coedges.iter().map(Into::into).collect(),
        }
    }
}

#[pymethods]
impl PyBrepLoop {
    fn __repr__(&self) -> String {
        format!("BrepLoopInfo(coedges={})", self.coedges.len())
    }
}

#[pyclass(name = "BrepFaceInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepFace {
    #[pyo3(get)]
    pub index: usize,
    #[pyo3(get)]
    pub surface: PyBrepSurface,
    #[pyo3(get)]
    pub reversed: bool,
    #[pyo3(get)]
    pub loops: Vec<PyBrepLoop>,
    #[pyo3(get)]
    pub tolerance: f64,
}

impl PyBrepFace {
    fn from_core(index: usize, f: &BrepFace) -> Self {
        Self {
            index,
            surface: (&f.surface).into(),
            reversed: f.reversed,
            loops: f.loops.iter().map(Into::into).collect(),
            tolerance: f.tolerance,
        }
    }
}

#[pymethods]
impl PyBrepFace {
    fn __repr__(&self) -> String {
        format!(
            "BrepFaceInfo(index={}, surface='{}', reversed={}, loops={})",
            self.index,
            self.surface.kind,
            self.reversed,
            self.loops.len()
        )
    }
}

#[pyclass(name = "BrepEdgeInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepEdge {
    #[pyo3(get)]
    pub index: usize,
    #[pyo3(get)]
    pub curve: Option<PyBrepCurve>,
    #[pyo3(get)]
    pub range: [f64; 2],
    #[pyo3(get)]
    pub start: usize,
    #[pyo3(get)]
    pub end: usize,
    #[pyo3(get)]
    pub tolerance: f64,
}

impl PyBrepEdge {
    fn from_core(index: usize, e: &BrepEdge) -> Self {
        Self {
            index,
            curve: e.curve.as_ref().map(Into::into),
            range: e.range,
            start: e.start,
            end: e.end,
            tolerance: e.tolerance,
        }
    }
}

#[pymethods]
impl PyBrepEdge {
    #[getter]
    pub fn degenerate(&self) -> bool {
        self.curve.is_none()
    }

    fn __repr__(&self) -> String {
        let kind = self
            .curve
            .as_ref()
            .map_or("degenerate", |c| c.kind.as_str());
        format!(
            "BrepEdgeInfo(index={}, curve='{}', start={}, end={})",
            self.index, kind, self.start, self.end
        )
    }
}

#[pyclass(name = "BrepVertexInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepVertex {
    #[pyo3(get)]
    pub index: usize,
    #[pyo3(get)]
    pub point: [f64; 3],
    #[pyo3(get)]
    pub tolerance: f64,
}

impl PyBrepVertex {
    fn from_core(index: usize, v: &BrepVertex) -> Self {
        Self {
            index,
            point: v.point,
            tolerance: v.tolerance,
        }
    }
}

#[pymethods]
impl PyBrepVertex {
    fn __repr__(&self) -> String {
        format!(
            "BrepVertexInfo(index={}, point=[{:.3}, {:.3}, {:.3}])",
            self.index, self.point[0], self.point[1], self.point[2]
        )
    }
}

#[pyclass(name = "BrepShellInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepShell {
    #[pyo3(get)]
    pub index: usize,
    #[pyo3(get)]
    pub faces: Vec<usize>,
    #[pyo3(get)]
    pub closed: bool,
}

impl PyBrepShell {
    fn from_core(index: usize, s: &BrepShell) -> Self {
        Self {
            index,
            faces: s.faces.clone(),
            closed: s.closed,
        }
    }
}

#[pymethods]
impl PyBrepShell {
    fn __repr__(&self) -> String {
        format!(
            "BrepShellInfo(index={}, faces={}, closed={})",
            self.index,
            self.faces.len(),
            self.closed
        )
    }
}

#[pyclass(name = "BrepSolidInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrepSolid {
    #[pyo3(get)]
    pub index: usize,
    #[pyo3(get)]
    pub shells: Vec<usize>,
}

impl PyBrepSolid {
    fn from_core(index: usize, s: &BrepSolid) -> Self {
        Self {
            index,
            shells: s.shells.clone(),
        }
    }
}

#[pymethods]
impl PyBrepSolid {
    fn __repr__(&self) -> String {
        format!(
            "BrepSolidInfo(index={}, shells={})",
            self.index,
            self.shells.len()
        )
    }
}

#[pyclass(name = "Brep", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBrep {
    #[pyo3(get)]
    pub solids: Vec<PyBrepSolid>,
    #[pyo3(get)]
    pub shells: Vec<PyBrepShell>,
    #[pyo3(get)]
    pub loose_faces: Vec<usize>,
    #[pyo3(get)]
    pub faces: Vec<PyBrepFace>,
    #[pyo3(get)]
    pub edges: Vec<PyBrepEdge>,
    #[pyo3(get)]
    pub vertices: Vec<PyBrepVertex>,
    #[pyo3(get)]
    pub vertex_positions: PyArrayBuffer,
}

impl From<&BrepDesc> for PyBrep {
    fn from(desc: &BrepDesc) -> Self {
        let positions: Vec<[f64; 3]> = desc.vertices.iter().map(|v| v.point).collect();
        Self {
            solids: desc
                .solids
                .iter()
                .enumerate()
                .map(|(i, s)| PyBrepSolid::from_core(i, s))
                .collect(),
            shells: desc
                .shells
                .iter()
                .enumerate()
                .map(|(i, s)| PyBrepShell::from_core(i, s))
                .collect(),
            loose_faces: desc.loose_faces.clone(),
            faces: desc
                .faces
                .iter()
                .enumerate()
                .map(|(i, f)| PyBrepFace::from_core(i, f))
                .collect(),
            edges: desc
                .edges
                .iter()
                .enumerate()
                .map(|(i, e)| PyBrepEdge::from_core(i, e))
                .collect(),
            vertices: desc
                .vertices
                .iter()
                .enumerate()
                .map(|(i, v)| PyBrepVertex::from_core(i, v))
                .collect(),
            vertex_positions: PyArrayBuffer::from_f64_vec3(&positions),
        }
    }
}

#[pymethods]
impl PyBrep {
    /// Returns all face surfaces in face-index order.
    pub fn surfaces(&self) -> Vec<PyBrepSurface> {
        self.faces.iter().map(|f| f.surface.clone()).collect()
    }

    /// Whether `edge` is a seam edge of `face` (used at least twice by its loops).
    pub fn is_seam(&self, face: usize, edge: usize) -> bool {
        self.faces.get(face).is_some_and(|f| {
            f.loops
                .iter()
                .flat_map(|l| l.coedges.iter())
                .filter(|c| c.edge == edge)
                .count()
                >= 2
        })
    }

    /// Indices of shells that belong to no solid (open surface bodies).
    pub fn free_shells(&self) -> Vec<usize> {
        let mut used = vec![false; self.shells.len()];
        for s in &self.solids {
            for &i in &s.shells {
                if let Some(u) = used.get_mut(i) {
                    *u = true;
                }
            }
        }
        (0..self.shells.len()).filter(|&i| !used[i]).collect()
    }

    #[getter]
    pub fn num_solids(&self) -> usize {
        self.solids.len()
    }

    #[getter]
    pub fn num_shells(&self) -> usize {
        self.shells.len()
    }

    #[getter]
    pub fn num_faces(&self) -> usize {
        self.faces.len()
    }

    #[getter]
    pub fn num_edges(&self) -> usize {
        self.edges.len()
    }

    #[getter]
    pub fn num_vertices(&self) -> usize {
        self.vertices.len()
    }

    fn __repr__(&self) -> String {
        format!(
            "Brep(solids={}, shells={}, faces={}, edges={}, vertices={})",
            self.solids.len(),
            self.shells.len(),
            self.faces.len(),
            self.edges.len(),
            self.vertices.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Layer C — Entry-point Rust functions for `PyDesign`
// ---------------------------------------------------------------------------

fn is_assembly(design: &Design, root: ShapeId) -> bool {
    design.manufacturing.assemblies.contains(&root) || !design.connectors.is_empty()
}

fn effective_name(design: &Design, root: ShapeId) -> String {
    design
        .part_name(root)
        .map(str::to_string)
        .unwrap_or_else(|| "design".to_string())
}

fn diags_err(diags: &[Diagnostic]) -> PyErr {
    let msg = diags
        .iter()
        .map(|d| match &d.code {
            Some(c) => format!("[{c}] {}", d.message),
            None => d.message.clone(),
        })
        .collect::<Vec<_>>()
        .join("\n");
    PyRuntimeError::new_err(msg)
}

fn geom_err(e: GeometryError) -> PyErr {
    let msg = match e.code {
        Some(c) => format!("[{c}] {}", e.message),
        None => e.message,
    };
    PyRuntimeError::new_err(msg)
}

pub(crate) fn check_deflection(deflection: f64) -> PyResult<()> {
    if !deflection.is_finite() || deflection <= 0.0 {
        return Err(PyValueError::new_err(format!(
            "deflection must be finite and positive, got {deflection}"
        )));
    }
    Ok(())
}

/// Lowers fabricated bodies of a single part or assembly (excluding purchased fasteners and
/// environment references). Returns `(name, handle)` per fabricated body.
fn lower_fabricated_bodies(
    design: &Design,
    root: ShapeId,
    backend: &mut OcctBackend,
) -> PyResult<Vec<(String, Handle)>> {
    if is_assembly(design, root) {
        let scoped = design.scoped_to(root);
        let graph = assembly::build_graph_for(&scoped, root);
        let solved = assembly::solve(&scoped, &graph);
        let plan = assembly_export::plan_assembly_export(&scoped, &graph, &solved, backend)
            .map_err(|ds| diags_err(&ds))?;
        let mut bodies = Vec::with_capacity(plan.members);
        for (idx, item) in plan.items.iter().take(plan.members).enumerate() {
            let sid = graph.parts.get(idx).map(|p| p.shape).unwrap_or(root);
            if scoped.is_environment(sid) {
                continue;
            }
            let display_name = item
                .name
                .split_once('\t')
                .map_or(item.name.as_str(), |(_, inst)| inst)
                .to_string();
            bodies.push((display_name, item.handle));
        }
        Ok(bodies)
    } else {
        let (h, _) = lower_shape_to(design, backend, root).map_err(|ds| diags_err(&ds))?;
        Ok(vec![(effective_name(design, root), h)])
    }
}

fn union_bbox(boxes: &[BBox]) -> Option<([f64; 3], [f64; 3])> {
    let mut iter = boxes.iter();
    let first = iter.next()?;
    let mut lo = first.min;
    let mut hi = first.max;
    for b in iter {
        for k in 0..3 {
            lo[k] = lo[k].min(b.min[k]);
            hi[k] = hi[k].max(b.max[k]);
        }
    }
    Some((lo, hi))
}

fn display_mesh_bbox(mesh: &DisplayMesh) -> ([f64; 3], [f64; 3]) {
    if !mesh.faces.is_empty() {
        let mut lo = mesh.faces[0].bbox_min;
        let mut hi = mesh.faces[0].bbox_max;
        for f in &mesh.faces[1..] {
            for k in 0..3 {
                lo[k] = lo[k].min(f.bbox_min[k]);
                hi[k] = hi[k].max(f.bbox_max[k]);
            }
        }
        return (lo, hi);
    }
    if let Some(first) = mesh.positions.first() {
        let mut lo = first.map(f64::from);
        let mut hi = lo;
        for p in &mesh.positions[1..] {
            for k in 0..3 {
                let v = f64::from(p[k]);
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
        return (lo, hi);
    }
    ([0.0; 3], [0.0; 3])
}

pub(crate) fn transform_bbox_corners(
    min: [f64; 3],
    max: [f64; 3],
    at: &Transform,
) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for ix in 0..2 {
        for iy in 0..2 {
            for iz in 0..2 {
                let corner = [
                    if ix == 0 { min[0] } else { max[0] },
                    if iy == 0 { min[1] } else { max[1] },
                    if iz == 0 { min[2] } else { max[2] },
                ];
                let p = at.apply(corner);
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    }
    (lo, hi)
}

fn transform_det(rot: &[[f64; 3]; 3]) -> f64 {
    rot[0][0] * (rot[1][1] * rot[2][2] - rot[1][2] * rot[2][1])
        - rot[0][1] * (rot[1][0] * rot[2][2] - rot[1][2] * rot[2][0])
        + rot[0][2] * (rot[1][0] * rot[2][1] - rot[1][1] * rot[2][0])
}

pub(crate) fn transform_face_surface(s: &FaceSurface, at: &Transform) -> FaceSurface {
    match s {
        FaceSurface::Plane { origin, normal } => FaceSurface::Plane {
            origin: at.apply(*origin),
            normal: at.apply_dir(*normal),
        },
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => FaceSurface::Cylinder {
            origin: at.apply(*origin),
            axis: at.apply_dir(*axis),
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Cone {
            origin,
            axis,
            radius,
            semi_angle,
            internal,
        } => FaceSurface::Cone {
            origin: at.apply(*origin),
            axis: at.apply_dir(*axis),
            radius: *radius,
            semi_angle: *semi_angle,
            internal: *internal,
        },
        FaceSurface::Sphere {
            center,
            radius,
            internal,
        } => FaceSurface::Sphere {
            center: at.apply(*center),
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => FaceSurface::Torus {
            center: at.apply(*center),
            axis: at.apply_dir(*axis),
            major_radius: *major_radius,
            minor_radius: *minor_radius,
        },
        FaceSurface::Other { kind } => FaceSurface::Other { kind: kind.clone() },
    }
}

fn transform_edge_curve(c: &EdgeCurve, at: &Transform) -> EdgeCurve {
    match c {
        EdgeCurve::Line { direction } => EdgeCurve::Line {
            direction: at.apply_dir(*direction),
        },
        EdgeCurve::Circle {
            center,
            axis,
            radius,
            full,
        } => EdgeCurve::Circle {
            center: at.apply(*center),
            axis: at.apply_dir(*axis),
            radius: *radius,
            full: *full,
        },
        EdgeCurve::Other { kind } => EdgeCurve::Other { kind: kind.clone() },
    }
}

struct WorldMeshBuilder {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    tris: Vec<[u32; 3]>,
    tri_face: Vec<u32>,
    faces: Vec<DisplayFace>,
    edges: Vec<DisplayEdge>,
}

impl WorldMeshBuilder {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            normals: Vec::new(),
            tris: Vec::new(),
            tri_face: Vec::new(),
            faces: Vec::new(),
            edges: Vec::new(),
        }
    }

    fn append(&mut self, placed: &PlacedMesh) -> Result<(), String> {
        let at = &placed.at;
        let flipped = transform_det(&at.rot) < 0.0;
        let vert_offset = u32::try_from(self.positions.len())
            .map_err(|_| "merged mesh exceeds u32::MAX vertices".to_string())?;
        let face_offset = u32::try_from(self.faces.len())
            .map_err(|_| "merged mesh exceeds u32::MAX faces".to_string())?;

        self.positions.reserve(placed.mesh.positions.len());
        for &p in &placed.mesh.positions {
            let q = at.apply(p.map(f64::from));
            self.positions.push(q.map(|v| v as f32));
        }
        self.normals.reserve(placed.mesh.normals.len());
        for &n in &placed.mesh.normals {
            let d = at.apply_dir(n.map(f64::from));
            let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let unit = if len > 0.0 {
                d.map(|v| (v / len) as f32)
            } else {
                d.map(|v| v as f32)
            };
            self.normals.push(unit);
        }
        self.tris.reserve(placed.mesh.tris.len());
        for &[i0, i1, i2] in &placed.mesh.tris {
            let a = i0
                .checked_add(vert_offset)
                .ok_or_else(|| "merged mesh vertex index overflow".to_string())?;
            let b = i1
                .checked_add(vert_offset)
                .ok_or_else(|| "merged mesh vertex index overflow".to_string())?;
            let c = i2
                .checked_add(vert_offset)
                .ok_or_else(|| "merged mesh vertex index overflow".to_string())?;
            self.tris.push(if flipped { [a, c, b] } else { [a, b, c] });
        }
        self.tri_face.reserve(placed.mesh.tri_face.len());
        for &f in &placed.mesh.tri_face {
            let fid = f
                .checked_add(face_offset)
                .ok_or_else(|| "merged mesh face index overflow".to_string())?;
            self.tri_face.push(fid);
        }
        self.faces.reserve(placed.mesh.faces.len());
        for (idx, f) in placed.mesh.faces.iter().enumerate() {
            let (bbox_min, bbox_max) = match placed.boxes.get(idx) {
                Some(b) => (b.min, b.max),
                None => transform_bbox_corners(f.bbox_min, f.bbox_max, at),
            };
            self.faces.push(DisplayFace {
                surface: transform_face_surface(&f.surface, at),
                area: f.area,
                centroid: at.apply(f.centroid),
                bbox_min,
                bbox_max,
            });
        }
        self.edges.reserve(placed.mesh.edges.len());
        for e in &placed.mesh.edges {
            let pts: Vec<[f32; 3]> = e
                .points
                .iter()
                .map(|p| at.apply(p.map(f64::from)).map(|v| v as f32))
                .collect();
            let edge_faces: Vec<u32> = e
                .faces
                .iter()
                .map(|&f| {
                    f.checked_add(face_offset)
                        .ok_or_else(|| "merged mesh face index overflow".to_string())
                })
                .collect::<Result<_, _>>()?;
            self.edges.push(DisplayEdge {
                curve: transform_edge_curve(&e.curve, at),
                length: e.length,
                ends: [at.apply(e.ends[0]), at.apply(e.ends[1])],
                points: pts,
                faces: edge_faces,
                smooth: e.smooth,
            });
        }
        Ok(())
    }

    fn finish(self) -> PyMesh {
        let merged = DisplayMesh {
            positions: self.positions,
            normals: self.normals,
            tris: self.tris,
            tri_face: self.tri_face,
            faces: self.faces,
            edges: self.edges,
        };
        PyMesh::from_display_mesh(&merged)
    }
}

/// Transform a single [`PlacedMesh`] into world coordinates as a [`PyMesh`].
pub(crate) fn placed_to_world_mesh(placed: &PlacedMesh) -> Result<PyMesh, String> {
    let mut builder = WorldMeshBuilder::new();
    builder.append(placed)?;
    Ok(builder.finish())
}

/// Merge and transform a slice of [`PlacedMesh`]es into a single world-space [`PyMesh`].
pub(crate) fn placed_meshes_to_world_mesh(
    placed_list: &[Arc<PlacedMesh>],
) -> Result<PyMesh, String> {
    if placed_list.is_empty() {
        return Ok(PyMesh::empty());
    }
    let mut builder = WorldMeshBuilder::new();
    for placed in placed_list {
        builder.append(placed)?;
    }
    Ok(builder.finish())
}

/// Returns a merged, world-space tessellated [`PyMesh`] of all fabricated bodies in `design`,
/// applying each body's rigid placement transform so single moved parts and multi-part
/// assemblies are in their true assembled world coordinates.
#[allow(dead_code)]
pub fn design_mesh(design: &Design, root: ShapeId, deflection: f64) -> PyResult<PyMesh> {
    check_deflection(deflection)?;
    let mut backend = OcctBackend::new();
    let bodies = lower_fabricated_bodies(design, root, &mut backend)?;
    if bodies.is_empty() {
        return Ok(PyMesh::empty());
    }
    let handles: Vec<Handle> = bodies.iter().map(|(_, h)| *h).collect();
    let placed_list = backend.display_meshes(&handles, &|_| deflection);

    let mut builder = WorldMeshBuilder::new();
    for res in placed_list {
        let placed = res.map_err(geom_err)?;
        builder.append(&placed).map_err(PyRuntimeError::new_err)?;
    }
    Ok(builder.finish())
}

/// Returns per-body instanced [`PyPlacedMesh`]es with part names, body-local meshes, 4×4
/// row-major rigid placement transforms, and world-space bounding boxes.
#[allow(dead_code)]
pub fn design_meshes(
    design: &Design,
    root: ShapeId,
    deflection: f64,
) -> PyResult<Vec<PyPlacedMesh>> {
    check_deflection(deflection)?;
    let mut backend = OcctBackend::new();
    let bodies = lower_fabricated_bodies(design, root, &mut backend)?;
    if bodies.is_empty() {
        return Ok(Vec::new());
    }
    let handles: Vec<Handle> = bodies.iter().map(|(_, h)| *h).collect();
    let placed_list = backend.display_meshes(&handles, &|_| deflection);

    let mut out = Vec::with_capacity(bodies.len());
    for ((name, _), res) in bodies.into_iter().zip(placed_list) {
        let placed = res.map_err(geom_err)?;
        out.push(PyPlacedMesh::from_placed(name, Arc::new(placed)));
    }
    Ok(out)
}

/// Extract the exact B-rep ([`PyBrep`]) of all fabricated bodies from an already-lowered
/// [`LoweredSession`] without re-lowering.
pub(crate) fn session_brep(sess: &mut LoweredSession) -> Result<PyBrep, String> {
    let handle = sess.compound_handle(false, false)?;
    let desc = sess
        .backend
        .describe_brep(handle)
        .map_err(|e| match e.code {
            Some(c) => format!("[{c}] {}", e.message),
            None => e.message,
        })?;
    Ok(PyBrep::from(&desc))
}

/// Encode a design to STEP bytes in memory using the cached [`LoweredSession`]'s backend.
pub(crate) fn session_to_step_bytes(
    shared: &DesignShared,
    sess: &mut LoweredSession,
    name: &str,
) -> Result<Vec<u8>, String> {
    let label = if name.is_empty() {
        shared.effective_name()
    } else {
        name.to_string()
    };
    let map_geom = |e: GeometryError| match e.code {
        Some(c) => format!("[{c}] {}", e.message),
        None => e.message,
    };
    if shared.is_assembly() {
        let scoped = shared.design.scoped_to(shared.root);
        let graph = assembly::build_graph_for(&scoped, shared.root);
        let solved = assembly::solve(&scoped, &graph);
        let plan =
            assembly_export::plan_assembly_export(&scoped, &graph, &solved, &mut *sess.backend)
                .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
        sess.backend
            .step_assembly_bytes(&plan.items, &label)
            .map_err(map_geom)
    } else {
        let h = match sess.bodies.first() {
            Some(b) if b.shape_id == Some(shared.root) => b.handle,
            _ => {
                lower_shape_to_memoized(&shared.design, &mut *sess.backend, shared.root)
                    .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?
                    .handle
            }
        };
        match step_names::named_tree(&shared.design, shared.root, &label) {
            Some(tree) => sess
                .backend
                .step_named_bytes(h, &tree, &label)
                .map_err(map_geom),
            None => sess.backend.step_bytes(h, &label).map_err(map_geom),
        }
    }
}

/// Encode the fabricated bodies of an already-lowered [`LoweredSession`] to STL bytes in
/// memory (binary by default, or ASCII when `options.ascii`).
pub(crate) fn session_to_stl_bytes(
    shared: &DesignShared,
    sess: &mut LoweredSession,
    options: StlOptions,
) -> Result<Vec<u8>, String> {
    let (handle, options) = sess.stl_of_design(shared, options)?;
    let map_geom = |e: GeometryError| match e.code {
        Some(c) => format!("[{c}] {}", e.message),
        None => e.message,
    };
    let mut mesh = sess
        .backend
        .triangulate(handle, options.deflection)
        .map_err(map_geom)?;
    if options.on_bed {
        mesh.stand_on_bed().map_err(map_geom)?;
    }
    if options.ascii {
        encode_ascii_stl_raw(&mesh)
    } else {
        let (bytes, _) = datum_occt::stl_bytes(&mesh, options.deflection).map_err(map_geom)?;
        Ok(bytes)
    }
}

/// Lowers the single part or assembly fabricated bodies and returns the exact B-rep
/// description ([`PyBrep`]) via [`GeometryBackend::describe_brep`].
#[allow(dead_code)]
pub fn design_brep(design: &Design, root: ShapeId) -> PyResult<PyBrep> {
    let mut backend = OcctBackend::new();
    let bodies = lower_fabricated_bodies(design, root, &mut backend)?;
    let handle = match bodies.as_slice() {
        [] => return Err(PyRuntimeError::new_err("design has no fabricated bodies")),
        [(_, h)] => *h,
        many => {
            let handles: Vec<Handle> = many.iter().map(|(_, h)| *h).collect();
            backend.compound(&handles).map_err(geom_err)?
        }
    };
    let desc = backend.describe_brep(handle).map_err(geom_err)?;
    Ok(PyBrep::from(&desc))
}

/// Encodes the design (single part, named union, or multi-part assembly) to STEP bytes in
/// memory with zero disk I/O (on the default Rust kernel) and full `step_count` verification.
#[allow(dead_code)]
pub fn design_to_step_bytes(design: &Design, root: ShapeId, name: &str) -> PyResult<Vec<u8>> {
    let mut backend = OcctBackend::new();
    let label = if name.is_empty() {
        effective_name(design, root)
    } else {
        name.to_string()
    };
    if is_assembly(design, root) {
        let scoped = design.scoped_to(root);
        let graph = assembly::build_graph_for(&scoped, root);
        let solved = assembly::solve(&scoped, &graph);
        let plan = assembly_export::plan_assembly_export(&scoped, &graph, &solved, &mut backend)
            .map_err(|ds| diags_err(&ds))?;
        backend
            .step_assembly_bytes(&plan.items, &label)
            .map_err(geom_err)
    } else {
        let (h, _) = lower_shape_to(design, &mut backend, root).map_err(|ds| diags_err(&ds))?;
        match step_names::named_tree(design, root, &label) {
            Some(tree) => backend.step_named_bytes(h, &tree, &label).map_err(geom_err),
            None => backend.step_bytes(h, &label).map_err(geom_err),
        }
    }
}

fn encode_ascii_stl_raw(mesh: &TriMesh) -> Result<Vec<u8>, String> {
    if mesh.tris.is_empty() {
        return Err("STL mesh has no triangles".to_string());
    }
    if !mesh.positions.iter().flatten().all(|x| x.is_finite()) {
        return Err("STL mesh has a non-finite vertex".to_string());
    }
    if mesh
        .tris
        .iter()
        .flatten()
        .any(|&i| i as usize >= mesh.positions.len())
    {
        return Err("STL mesh has an invalid triangle index".to_string());
    }
    let mut text = String::with_capacity(mesh.tris.len() * 192 + 32);
    text.push_str("solid datum\n");
    for t in &mesh.tris {
        let a = mesh.positions[t[0] as usize];
        let b = mesh.positions[t[1] as usize];
        let c = mesh.positions[t[2] as usize];
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        let len = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        let n = if len > 0.0 {
            [cross[0] / len, cross[1] / len, cross[2] / len]
        } else {
            cross
        };
        let _ = writeln!(
            text,
            " facet normal {:e} {:e} {:e}\n  outer loop",
            n[0], n[1], n[2]
        );
        for v in [a, b, c] {
            let _ = writeln!(text, "   vertex {:e} {:e} {:e}", v[0], v[1], v[2]);
        }
        text.push_str("  endloop\n endfacet\n");
    }
    text.push_str("endsolid datum\n");
    Ok(text.into_bytes())
}

#[allow(dead_code)]
fn encode_ascii_stl(mesh: &TriMesh) -> PyResult<Vec<u8>> {
    encode_ascii_stl_raw(mesh).map_err(PyRuntimeError::new_err)
}

/// Encodes the design's fabricated bodies to STL bytes in memory with zero disk I/O
/// (binary STL by default via [`datum_occt::stl_bytes`], or ASCII STL when `ascii == true`).
#[allow(dead_code)]
pub fn design_to_stl_bytes(
    design: &Design,
    root: ShapeId,
    deflection: f64,
    ascii: bool,
) -> PyResult<Vec<u8>> {
    check_deflection(deflection)?;
    let mut backend = OcctBackend::new();
    let bodies = lower_fabricated_bodies(design, root, &mut backend)?;
    let handle = match bodies.as_slice() {
        [] => return Err(PyRuntimeError::new_err("design has no fabricated bodies")),
        [(_, h)] => *h,
        many => {
            let handles: Vec<Handle> = many.iter().map(|(_, h)| *h).collect();
            backend.compound(&handles).map_err(geom_err)?
        }
    };
    let mesh = backend.triangulate(handle, deflection).map_err(geom_err)?;
    if ascii {
        encode_ascii_stl(&mesh)
    } else {
        let (bytes, _) = datum_occt::stl_bytes(&mesh, deflection).map_err(geom_err)?;
        Ok(bytes)
    }
}

#[cfg(all(test, not(feature = "extension-module")))]
mod tests {
    use super::*;
    use datum_core::geom::brep::{BSplineCurve2, BSplineCurve3, BSplineSurface, BrepPcurve};
    use datum_core::pipeline::compile;
    use std::ffi::CString;

    fn compile_design(src: &str) -> (Design, ShapeId) {
        let res = compile(src);
        assert!(res.accepted(), "compile failed: {:?}", res.diagnostics);
        let root = res
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("emitted shape");
        (res.design.expect("design"), root)
    }

    #[test]
    fn array_buffer_pep3118_and_numpy_zero_copy() {
        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals
                .set_item(
                    "a_f32",
                    PyArrayBuffer::from_f32(vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0], &[2, 3]),
                )
                .unwrap();
            locals
                .set_item(
                    "a_f64_3d",
                    PyArrayBuffer::from_f64((0..18).map(|i| i as f64 * 0.5).collect(), &[2, 3, 3]),
                )
                .unwrap();
            locals
                .set_item("a_u32", PyArrayBuffer::from_u32(vec![0, 1, 2, 7], &[4]))
                .unwrap();
            locals
                .set_item("a_empty", PyArrayBuffer::from_f32(Vec::new(), &[0, 3]))
                .unwrap();

            let script = CString::new(
                r#"
import gc

# 2D float32
assert a_f32.shape == (2, 3)
assert a_f32.dtype == 'float32'
assert a_f32.ndim == 2
assert a_f32.size == 6
assert a_f32.nbytes == 24
assert len(a_f32) == 2
assert a_f32.tolist() == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]
assert bytes(a_f32) == a_f32.tobytes()

mv = memoryview(a_f32)
assert mv.readonly
assert mv.c_contiguous
assert mv.shape == (2, 3)
assert mv.format == 'f'
assert mv.strides == (12, 4)
assert mv[1, 2] == 6.0
try:
    mv[0, 0] = 9.0
    raise AssertionError("expected TypeError on write to read-only memoryview")
except TypeError:
    pass

# 3D float64
assert a_f64_3d.shape == (2, 3, 3)
assert a_f64_3d.dtype == 'float64'
mv3 = memoryview(a_f64_3d)
assert mv3.shape == (2, 3, 3)
assert mv3.strides == (72, 24, 8)
assert mv3.format == 'd'
assert mv3[1, 2, 2] == 8.5

# 1D uint32
mv_u = memoryview(a_u32)
assert mv_u.shape == (4,)
assert mv_u.format == 'I'
assert list(mv_u) == [0, 1, 2, 7]

# Empty (0, 3) float32
assert a_empty.shape == (0, 3)
assert a_empty.size == 0
assert a_empty.tolist() == []
assert a_empty.tobytes() == b''
mv_e = memoryview(a_empty)
assert mv_e.shape == (0, 3)

# __array_interface__
ai = a_f32.__array_interface__
assert ai['shape'] == (2, 3)
assert ai['version'] == 3
assert ai['data'][1] is True
assert ai['typestr'].endswith('f4')

# NumPy zero-copy check (if installed)
try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    arr = np.asarray(a_f32)
    assert arr.shape == (2, 3)
    assert arr.dtype == np.float32
    assert not arr.flags.writeable
    assert arr.__array_interface__['data'][0] == a_f32.__array_interface__['data'][0]
    assert arr.tolist() == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]

    arr3 = np.asarray(a_f64_3d)
    assert arr3.shape == (2, 3, 3)
    assert arr3.dtype == np.float64
    assert arr3.__array_interface__['data'][0] == a_f64_3d.__array_interface__['data'][0]
    assert arr3[1, 2, 2] == 8.5

    arr_u = np.asarray(a_u32)
    assert arr_u.dtype == np.uint32
    assert arr_u.tolist() == [0, 1, 2, 7]

    arr_e = np.asarray(a_empty)
    assert arr_e.shape == (0, 3)
    assert arr_e.dtype == np.float32

    # Keep view alive after deleting original Python reference
    del a_f32
    gc.collect()
    assert mv[1, 2] == 6.0
    assert arr[1, 2] == 6.0
mv.release()
mv3.release()
mv_u.release()
mv_e.release()
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).unwrap();
        });
    }

    #[test]
    fn single_moved_part_mesh_brep_step_and_stl() {
        let (design, root) = compile_design(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 20mm, 10mm);
                let hole = move(cylinder(5mm, 20mm, datum_z()), 10mm, 10mm, -5mm);
                let part = move(cut(block, hole), 100mm, 50mm, 0mm);
                emit part;
            }
            "#,
        );

        let mesh = design_mesh(&design, root, 0.1).expect("design_mesh");
        assert!(mesh.num_vertices() > 0);
        assert!(mesh.num_triangles() > 0);
        assert_eq!(mesh.num_faces(), 7);
        assert!(
            (mesh.bbox_min[0] - 100.0).abs() < 1e-4,
            "{:?}",
            mesh.bbox_min
        );
        assert!(
            (mesh.bbox_min[1] - 50.0).abs() < 1e-4,
            "{:?}",
            mesh.bbox_min
        );
        assert!(
            (mesh.bbox_max[0] - 120.0).abs() < 1e-4,
            "{:?}",
            mesh.bbox_max
        );
        assert!(
            (mesh.bbox_max[1] - 70.0).abs() < 1e-4,
            "{:?}",
            mesh.bbox_max
        );
        assert!(
            (mesh.bbox_max[2] - 10.0).abs() < 1e-4,
            "{:?}",
            mesh.bbox_max
        );

        let placed = design_meshes(&design, root, 0.1).expect("design_meshes");
        assert_eq!(placed.len(), 1);
        assert!((placed[0].bbox_min[0] - 100.0).abs() < 1e-4);
        assert!((placed[0].bbox_max[0] - 120.0).abs() < 1e-4);

        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals.set_item("mesh", mesh.clone()).unwrap();
            locals.set_item("placed", placed[0].clone()).unwrap();
            let script = CString::new(
                r#"
cyls = [f for f in mesh.faces if f.kind == 'cylinder']
assert len(cyls) == 1
surf = cyls[0].surface
assert surf['kind'] == 'cylinder'
assert surf['internal'] is True
assert abs(surf['radius'] - 2.5) < 1e-4
assert abs(surf['origin'][0] - 110.0) < 1e-4
assert abs(surf['origin'][1] - 60.0) < 1e-4

circles = [e for e in mesh.edges if e.kind == 'circle']
assert len(circles) >= 2
assert circles[0].curve['kind'] == 'circle'
assert abs(circles[0].curve['radius'] - 2.5) < 1e-4
assert circles[0].points.ndim == 2 and circles[0].points.shape[1] == 3

T = placed.transform.tolist()
assert len(T) == 4 and len(T[0]) == 4
# Transforming body-local vertices by `placed.transform` reproduces world-space bbox.
verts = placed.mesh.vertices.tolist()
xs = [T[0][0]*v[0] + T[0][1]*v[1] + T[0][2]*v[2] + T[0][3] for v in verts]
ys = [T[1][0]*v[0] + T[1][1]*v[1] + T[1][2]*v[2] + T[1][3] for v in verts]
zs = [T[2][0]*v[0] + T[2][1]*v[1] + T[2][2]*v[2] + T[2][3] for v in verts]
assert abs(min(xs) - 100.0) < 1e-3 and abs(max(xs) - 120.0) < 1e-3
assert abs(min(ys) - 50.0) < 1e-3 and abs(max(ys) - 70.0) < 1e-3
assert abs(min(zs) - 0.0) < 1e-3 and abs(max(zs) - 10.0) < 1e-3
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).unwrap();
        });

        let brep = design_brep(&design, root).expect("design_brep");
        assert_eq!(brep.num_solids(), 1);
        assert_eq!(brep.num_faces(), 7);
        assert_eq!(brep.surfaces().len(), 7);
        assert_eq!(brep.vertex_positions.__len__(), brep.num_vertices());

        let step = design_to_step_bytes(&design, root, "drilled.step").expect("step bytes");
        let step_str = std::str::from_utf8(&step).expect("utf8 step");
        assert!(step_str.starts_with("ISO-10303-21;"));
        let counted = datum_core::step_count::contents(step.as_slice()).expect("step_count");
        assert_eq!(counted.solids, 1);
        assert_eq!(counted.faces, 7);

        let stl_bin = design_to_stl_bytes(&design, root, 0.1, false).expect("binary stl");
        assert!(stl_bin.starts_with(datum_occt::STL_HEADER));
        let tri_count = u32::from_le_bytes(stl_bin[80..84].try_into().unwrap()) as usize;
        assert_eq!(stl_bin.len(), 84 + 50 * tri_count);

        let stl_ascii = design_to_stl_bytes(&design, root, 0.1, true).expect("ascii stl");
        let ascii_str = std::str::from_utf8(&stl_ascii).expect("utf8 stl");
        assert!(ascii_str.starts_with("solid datum\n"));
        assert!(ascii_str.ends_with("endsolid datum\n"));
        assert_eq!(ascii_str.matches("endfacet").count(), tri_count);
    }

    #[test]
    fn brep_nurbs_surface_and_pcurve_arrays() {
        let desc = BrepDesc {
            vertices: vec![BrepVertex {
                point: [0.0, 0.0, 0.0],
                tolerance: 1e-6,
            }],
            edges: vec![BrepEdge {
                curve: Some(BrepCurve::BSpline(BSplineCurve3 {
                    degree: 1,
                    poles: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
                    weights: Some(vec![1.0, 1.0]),
                    knots: vec![0.0, 1.0],
                    mults: vec![2, 2],
                    periodic: false,
                })),
                range: [0.0, 1.0],
                start: 0,
                end: 0,
                tolerance: 1e-6,
            }],
            faces: vec![BrepFace {
                surface: BrepSurface::BSpline(BSplineSurface {
                    u_degree: 1,
                    v_degree: 1,
                    nu: 2,
                    nv: 3,
                    poles: vec![
                        [0.0, 0.0, 0.0],
                        [0.0, 5.0, 0.0],
                        [0.0, 10.0, 0.0],
                        [10.0, 0.0, 1.0],
                        [10.0, 5.0, 2.0],
                        [10.0, 10.0, 1.0],
                    ],
                    weights: Some(vec![1.0; 6]),
                    u_knots: vec![0.0, 1.0],
                    u_mults: vec![2, 2],
                    v_knots: vec![0.0, 0.5, 1.0],
                    v_mults: vec![2, 1, 2],
                    u_periodic: false,
                    v_periodic: false,
                }),
                reversed: false,
                loops: vec![BrepLoop {
                    coedges: vec![BrepCoedge {
                        edge: 0,
                        reversed: false,
                        pcurve: Some(BrepPcurve {
                            curve: BrepCurve2d::BSpline(BSplineCurve2 {
                                degree: 1,
                                poles: vec![[0.0, 0.0], [1.0, 0.0]],
                                weights: None,
                                knots: vec![0.0, 1.0],
                                mults: vec![2, 2],
                                periodic: false,
                            }),
                            range: [0.0, 1.0],
                        }),
                    }],
                }],
                tolerance: 1e-6,
            }],
            shells: vec![BrepShell {
                faces: vec![0],
                closed: false,
            }],
            solids: Vec::new(),
            loose_faces: Vec::new(),
        };
        let py_brep = PyBrep::from(&desc);
        assert_eq!(py_brep.free_shells(), vec![0]);

        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals.set_item("brep", py_brep).unwrap();
            let script = CString::new(
                r#"
s = brep.faces[0].surface
assert s.kind == 'bspline'
assert s.u_degree == 1 and s.v_degree == 1
assert s.nu == 2 and s.nv == 3
assert s.poles.shape == (2, 3, 3)
assert s.poles.dtype == 'float64'
assert s.weights.shape == (2, 3)
assert s.u_knots.tolist() == [0.0, 1.0]
assert s.u_mults.tolist() == [2, 2]
assert s.v_knots.tolist() == [0.0, 0.5, 1.0]
assert s.v_mults.tolist() == [2, 1, 2]
assert memoryview(s.poles)[1, 1, 2] == 2.0

c3 = brep.edges[0].curve
assert c3.kind == 'bspline'
assert c3.poles.shape == (2, 3)
assert c3.weights.shape == (2,)

c2 = brep.faces[0].loops[0].coedges[0].pcurve
assert c2.kind == 'bspline'
assert c2.poles.shape == (2, 2)
assert c2.weights is None
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).unwrap();
        });
    }

    #[test]
    fn assembly_meshes_merged_mesh_brep_step_and_stl() {
        let (design, root) = compile_design(
            r#"
            struct Fit { d: Length }
            fn main() {
                process fdm;
                let base = box(40mm, 40mm, 10mm);
                let lid = box(20mm, 20mm, 5mm);
                let m_base = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 10mm);
                let m_lid = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
                let fit = Fit { d: 1mm };
                glue(provide(base.top, fit, m_base), provide(lid.bot, fit, m_lid));
                emit assembly(base, lid);
            }
            "#,
        );

        let placed = design_meshes(&design, root, 0.1).expect("design_meshes");
        assert_eq!(placed.len(), 2);
        assert_eq!(placed[0].name, "base");
        assert_eq!(placed[1].name, "lid");
        // `base` is at z in [0, 10], `lid` is seated at z in [10, 15], x/y in [10, 30].
        assert!((placed[0].bbox_max[2] - 10.0).abs() < 1e-4);
        assert!((placed[1].bbox_min[0] - 10.0).abs() < 1e-4);
        assert!((placed[1].bbox_min[2] - 10.0).abs() < 1e-4);
        assert!((placed[1].bbox_max[2] - 15.0).abs() < 1e-4);

        // Verify `lid`'s placed transform maps its local vertices to world space [10..30, 10..30, 10..15].
        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals.set_item("lid", placed[1].clone()).unwrap();
            let script = CString::new(
                r#"
T = lid.transform.tolist()
verts = lid.mesh.vertices.tolist()
xs = [T[0][0]*v[0] + T[0][1]*v[1] + T[0][2]*v[2] + T[0][3] for v in verts]
ys = [T[1][0]*v[0] + T[1][1]*v[1] + T[1][2]*v[2] + T[1][3] for v in verts]
zs = [T[2][0]*v[0] + T[2][1]*v[1] + T[2][2]*v[2] + T[2][3] for v in verts]
assert abs(min(xs) - 10.0) < 1e-3 and abs(max(xs) - 30.0) < 1e-3
assert abs(min(ys) - 10.0) < 1e-3 and abs(max(ys) - 30.0) < 1e-3
assert abs(min(zs) - 10.0) < 1e-3 and abs(max(zs) - 15.0) < 1e-3
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).unwrap();
        });

        let merged = design_mesh(&design, root, 0.1).expect("design_mesh");
        assert_eq!(merged.num_faces(), 12);
        assert!((merged.bbox_min[2] - 0.0).abs() < 1e-4);
        assert!((merged.bbox_max[2] - 15.0).abs() < 1e-4);

        let brep = design_brep(&design, root).expect("design_brep");
        assert_eq!(brep.num_solids(), 2);
        assert_eq!(brep.num_faces(), 12);

        let step = design_to_step_bytes(&design, root, "two_part").expect("step bytes");
        let counted = datum_core::step_count::contents(step.as_slice()).expect("step_count");
        assert_eq!(counted.solids, 2);
        assert_eq!(counted.faces, 12);

        let stl = design_to_stl_bytes(&design, root, 0.1, false).expect("stl bytes");
        assert!(stl.starts_with(datum_occt::STL_HEADER));
    }
}
