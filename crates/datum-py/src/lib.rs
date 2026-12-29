//! `datum._native` — PyO3 extension module exposing datum CAD's Rust compiler,
//! dimensioned unit algebra, symbolic expression & parameter tracker, Python source
//! mapper, Rust B-rep geometry kernel, verification engines, and CAD/Fusion exporters.

mod builder;
mod datum_mod;
mod design;
mod interop;
mod param;
mod quantity;
mod solid;
mod source;

use pyo3::prelude::*;

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    // Core classes
    m.add_class::<quantity::PyQuantity>()?;
    m.add_class::<quantity::PyCondition>()?;
    m.add_class::<solid::PySolid>()?;
    m.add_class::<solid::PyThroughHole>()?;
    m.add_class::<solid::PyProfile>()?;
    m.add_class::<solid::PyPath>()?;
    m.add_class::<solid::PyInterface>()?;
    m.add_class::<solid::PyStandardPart>()?;
    m.add_class::<solid::PyMetricExpr>()?;
    m.add_class::<solid::PyObligationSpec>()?;
    m.add_class::<design::PyDesign>()?;
    m.add_class::<design::PyDiagnostic>()?;
    m.add_class::<design::PyCheckReport>()?;
    m.add_class::<design::PyObligationOutcome>()?;
    m.add_class::<design::PyMeasurements>()?;
    m.add_class::<design::PyVerifyReport>()?;
    m.add_class::<design::PyAssemblyReport>()?;
    m.add_class::<design::PyParamInfo>()?;
    m.add_class::<design::PySlotBinding>()?;
    m.add_class::<design::PyGuardInfo>()?;
    m.add_class::<design::PyOriginStep>()?;
    m.add_class::<design::PyFaceOrigin>()?;
    m.add_class::<design::PyLookupHit>()?;
    m.add_class::<design::PyFusionExportResult>()?;
    m.add_class::<design::PyBomItem>()?;

    // Callable `.datum` module bridge
    m.add_class::<datum_mod::PyDatumModule>()?;
    m.add_class::<datum_mod::PyDatumFunction>()?;
    m.add_class::<datum_mod::PyDatumStruct>()?;

    // In-memory mesh, buffer, and exact B-rep interop
    m.add_class::<interop::PyArrayBuffer>()?;
    m.add_class::<interop::PyDisplayFace>()?;
    m.add_class::<interop::PyDisplayEdge>()?;
    m.add_class::<interop::PyMesh>()?;
    m.add_class::<interop::PyPlacedMesh>()?;
    m.add_class::<interop::PyBrepFrame>()?;
    m.add_class::<interop::PyBrepSurface>()?;
    m.add_class::<interop::PyBrepCurve>()?;
    m.add_class::<interop::PyBrepCurve2d>()?;
    m.add_class::<interop::PyBrepCoedge>()?;
    m.add_class::<interop::PyBrepLoop>()?;
    m.add_class::<interop::PyBrepFace>()?;
    m.add_class::<interop::PyBrepEdge>()?;
    m.add_class::<interop::PyBrepVertex>()?;
    m.add_class::<interop::PyBrepShell>()?;
    m.add_class::<interop::PyBrepSolid>()?;
    m.add_class::<interop::PyBrep>()?;

    // Units, symbolic parameters, math
    m.add_function(wrap_pyfunction!(quantity::unit, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::param, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::sin, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::cos, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::tan, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::asin, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::acos, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::sqrt, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::min_qty, m)?)?;
    m.add_function(wrap_pyfunction!(quantity::max_qty, m)?)?;

    // Design context lifecycle & native .datum loading
    m.add_function(wrap_pyfunction!(design::begin_design, m)?)?;
    m.add_function(wrap_pyfunction!(design::finish_design, m)?)?;
    m.add_function(wrap_pyfunction!(design::abort_design, m)?)?;
    m.add_function(wrap_pyfunction!(design::compile_datum, m)?)?;
    m.add_function(wrap_pyfunction!(design::load_datum, m)?)?;
    m.add_function(wrap_pyfunction!(datum_mod::import_datum, m)?)?;
    m.add_function(wrap_pyfunction!(datum_mod::module_from_source, m)?)?;

    // Primitives
    m.add_function(wrap_pyfunction!(builder::make_box, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_cylinder, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_cone, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_sphere, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_revolve_rect, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_revolve_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_gear, m)?)?;

    // Profiles, paths, extrude/sweep/loft
    m.add_function(wrap_pyfunction!(builder::make_rect_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_circle_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_ellipse_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_regular_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_rounded_rect_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_polygon_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_offset_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_fillet_profile, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_arc_path, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_helix_path, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_point_path, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_extrude, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_sweep, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_loft, m)?)?;

    // Booleans, transforms, modifiers
    m.add_function(wrap_pyfunction!(builder::make_through_hole, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_cut, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_cut_opt, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_intersect, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_fuse, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_union, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_move, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_rotate, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_mirror, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_bore_hole, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_fillet, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_chamfer, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_fillet_in, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_chamfer_in, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_shell, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_linear_pattern, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_circular_pattern, m)?)?;

    // Standard parts
    m.add_function(wrap_pyfunction!(builder::make_cap_screw, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_hex_nut, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_ball_bearing, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_plain_washer, m)?)?;

    // Interfaces, connectors, mechanisms, assemblies
    m.add_function(wrap_pyfunction!(builder::make_provide, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_connect, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_bolt, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_glue, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_nest, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_bayonet, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_pivot, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_slide, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_rail, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_rest, m)?)?;
    m.add_function(wrap_pyfunction!(builder::make_assembly, m)?)?;

    // Metadata, constraints, obligations
    m.add_function(wrap_pyfunction!(builder::set_default_process, m)?)?;
    m.add_function(wrap_pyfunction!(builder::record_require, m)?)?;
    m.add_function(wrap_pyfunction!(builder::record_ensure, m)?)?;
    m.add_function(wrap_pyfunction!(builder::metric_clearance, m)?)?;
    m.add_function(wrap_pyfunction!(builder::metric_interference, m)?)?;
    m.add_function(wrap_pyfunction!(builder::metric_volume, m)?)?;
    m.add_function(wrap_pyfunction!(builder::metric_mass, m)?)?;
    m.add_function(wrap_pyfunction!(builder::metric_weight, m)?)?;
    m.add_function(wrap_pyfunction!(builder::record_obligation, m)?)?;

    Ok(())
}
