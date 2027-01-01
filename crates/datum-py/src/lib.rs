//! `datum._native` — PyO3 extension module exposing datum CAD's Rust compiler,
//! dimensioned unit algebra, symbolic expression & parameter tracker, Python source
//! mapper, Rust B-rep geometry kernel, verification engines, and CAD/Fusion exporters.

mod audit;
mod builder;
mod bvh;
mod checks;
mod datum_mod;
mod design;
mod history;
mod interop;
mod param;
mod printability;
mod quantity;
mod queries;
mod render;
mod session;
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
    m.add_class::<design::PyDiagnosticLabel>()?;
    m.add_class::<design::PyCheckReport>()?;
    m.add_class::<design::PyObligationOutcome>()?;
    m.add_class::<design::PyMeasurements>()?;
    m.add_class::<design::PyVerifyReport>()?;
    m.add_class::<design::PyAssemblyReport>()?;
    datum_gate::records::register(m)?;
    m.add_class::<design::PyParamInfo>()?;
    m.add_class::<design::PySlotBinding>()?;
    m.add_class::<design::PyGuardInfo>()?;
    m.add_class::<design::PyOriginStep>()?;
    m.add_class::<design::PyFaceOrigin>()?;
    m.add_class::<design::PyLookupHit>()?;
    m.add_class::<design::PyFusionExportResult>()?;
    m.add_class::<design::PyBomItem>()?;
    m.add_class::<session::PyBody>()?;
    m.add_class::<session::PyFaceRef>()?;

    // Design history DAG
    m.add_class::<history::PyHistoryNode>()?;
    m.add_class::<history::PyDesignHistory>()?;

    // Exact geometry queries
    m.add_class::<queries::PyDistanceResult>()?;
    m.add_class::<queries::PyOverlapResult>()?;
    m.add_class::<queries::PySectionCurveInfo>()?;
    m.add_class::<queries::PySectionLoopInfo>()?;
    m.add_class::<queries::PySectionResult>()?;
    m.add_class::<queries::PyRayHit>()?;

    // Printability, overhang, wall-thickness, and no-op audits
    m.add_class::<printability::PyOverhangRegion>()?;
    m.add_class::<printability::PyPartPrintability>()?;
    m.add_class::<printability::PyPrintabilityReport>()?;
    m.add_class::<audit::PyThinWallInfo>()?;
    m.add_class::<audit::PyWallAuditReport>()?;
    m.add_class::<audit::PyNoopFinding>()?;
    m.add_class::<audit::PyNoopAuditReport>()?;

    // Composable assembly check reports
    m.add_class::<checks::PyCollisionPairInfo>()?;
    m.add_class::<checks::PyHardwareCollisionInfo>()?;
    m.add_class::<checks::PyCollisionCheckReport>()?;
    m.add_class::<checks::PySweepCollisionInfo>()?;
    m.add_class::<checks::PySweepCheckReport>()?;
    m.add_class::<checks::PyLoosePartInfo>()?;
    m.add_class::<checks::PyRetentionClaimInfo>()?;
    m.add_class::<checks::PyRestContactInfo>()?;
    m.add_class::<checks::PyRetentionCheckReport>()?;
    m.add_class::<checks::PyInsertionStepInfo>()?;
    m.add_class::<checks::PyInsertionCheckReport>()?;
    m.add_class::<checks::PyFastenerAccessInfo>()?;
    m.add_class::<checks::PyAccessibilityCheckReport>()?;
    m.add_class::<checks::PyMotionPairInfo>()?;
    m.add_class::<checks::PyMotionGapInfo>()?;
    m.add_class::<checks::PyMotionSweepInfo>()?;
    m.add_class::<checks::PyMotionCheckReport>()?;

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

    // Exact geometry queries
    m.add_function(wrap_pyfunction!(queries::distance, m)?)?;
    m.add_function(wrap_pyfunction!(queries::overlap_volume, m)?)?;
    m.add_function(wrap_pyfunction!(queries::section, m)?)?;
    m.add_function(wrap_pyfunction!(queries::raycast, m)?)?;

    // Offscreen & wireframe PNG rendering
    m.add_function(wrap_pyfunction!(render::render_png, m)?)?;

    // One-call wall-thickness and no-op audits
    m.add_function(wrap_pyfunction!(audit::thin_walls, m)?)?;
    m.add_function(wrap_pyfunction!(audit::audit_walls, m)?)?;
    m.add_function(wrap_pyfunction!(audit::audit_noops, m)?)?;

    Ok(())
}

#[cfg(all(test, not(feature = "extension-module")))]
mod tests {
    use super::*;
    use pyo3::types::PyDict;
    use std::ffi::CString;

    #[test]
    fn native_module_exports_and_cross_module_wiring() {
        Python::initialize();
        Python::attach(|py| {
            let native = PyModule::new(py, "_native").expect("create _native");
            _native(&native).expect("populate _native");

            let locals = PyDict::new(py);
            locals.set_item("native", native).unwrap();

            let script = CString::new(
                r#"
import math

# 1. Verify every Stage 1-3 class & top-level query function is registered on _native
expected_classes = [
    "Body", "FaceRef",
    "HistoryNode", "DesignHistory",
    "DistanceResult", "OverlapResult", "SectionCurveInfo", "SectionLoopInfo",
    "SectionResult", "RayHit",
    "OverhangRegion", "PrintabilityReport",
    "CollisionPairInfo", "HardwareCollisionInfo", "CollisionCheckReport",
    "SweepCollisionInfo", "SweepCheckReport",
    "LoosePartInfo", "RetentionClaimInfo", "RestContactInfo", "RetentionCheckReport",
    "InsertionStepInfo", "InsertionCheckReport",
    "FastenerAccessInfo", "AccessibilityCheckReport",
    "MotionPairInfo", "MotionGapInfo", "MotionSweepInfo", "MotionCheckReport",
]
for cls_name in expected_classes:
    assert hasattr(native, cls_name), f"missing class {cls_name} on _native"

for fn_name in ["distance", "overlap_volume", "section", "raycast"]:
    assert callable(getattr(native, fn_name)), f"missing function {fn_name} on _native"

# 2. Compile a plate-with-bore part and a two-part bolted assembly
plate = native.compile_datum("""
fn main() {
    process fdm;
    let block = box(20mm, 10mm, 6mm);
    let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
    let part = cut(block, bore);
    part.material = pla;
    emit part;
}
""")

probe = native.compile_datum("""
fn main() {
    process fdm;
    let p = move(box(4mm, 4mm, 4mm), 18mm, 3mm, 1mm);
    emit p;
}
""")

asm = native.compile_datum("""
struct BoltSite { d: Length }
fn main() {
    process fdm;
    let base = box(30mm, 30mm, 8mm);
    let top = box(30mm, 30mm, 4mm);
    let hb = move(cylinder(3.4mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
    let ht = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
    let base_p = cut(base, hb);
    let top_p = cut(top, ht);
    base_p.material = pla;
    top_p.material = pla;
    let mb = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
    let mt = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
    let s = BoltSite { d: 3.4mm };
    bolt(provide(base_p.top, s, mb), provide(top_p.bot, s, mt), cap_screw(M3, 10));
    emit assembly(base_p, top_p);
}
""")

# 3. Design.history & Body.history
hist = plate.history
assert isinstance(hist, native.DesignHistory)
assert len(hist) > 0
body = plate.body("part")
assert isinstance(body.history, native.DesignHistory)
assert len(body.history) == len(hist)

box_node = hist.by_kind("box")[0]
cyl_node = hist.by_kind("cylinder")[0]
move_node = hist.by_kind("translate")[0]
cut_node = hist.by_kind("cut")[0]

# 4. HistoryNode plugged into top-level queries & convenience methods
# box is [0..20, 0..10, 0..6], probe is [18..22, 3..7, 1..5] -> overlap = 2*4*4 = 32 mm^3
ov_top = native.overlap_volume(box_node, probe)
assert isinstance(ov_top, native.OverlapResult)
assert ov_top.overlaps and abs(ov_top.volume_mm3 - 32.0) < 1e-2

ov_meth = box_node.overlap_volume(probe)
assert abs(ov_meth.volume_mm3 - 32.0) < 1e-2

# Distance between HistoryNode and moved probe / HistoryNode and HistoryNode / node.faces() and body
far_probe = probe.body("p").moved(10.0, 0.0, 0.0)  # X=[28..32] -> 8mm from box X=20
d_node_body = native.distance(box_node, far_probe)
assert isinstance(d_node_body, native.DistanceResult)
assert abs(d_node_body.distance_mm - 8.0) < 1e-3

d_node_meth = box_node.distance(far_probe)
assert abs(d_node_meth.distance_mm - 8.0) < 1e-3

d_node_node = native.distance(box_node, move_node)
assert abs(d_node_node.distance_mm) < 1e-6

# node.faces() against another body (bore cylinder face at X=10, R=2 -> 16mm from far_probe X=28)
d_faces = native.distance(cyl_node.faces(), far_probe)
assert abs(d_faces.distance_mm - 16.0) < 1e-3

# section & raycast directly on HistoryNode
sec_node = native.section(box_node, z=3.0)
assert isinstance(sec_node, native.SectionResult)
assert abs(sec_node.total_area_mm2 - 200.0) < 1e-2

hit_node = native.raycast(box_node, (10.0, 5.0, 20.0), (0.0, 0.0, -1.0))
assert isinstance(hit_node, native.RayHit)
assert abs(hit_node.distance_mm - 14.0) < 1e-3

# Non-solid Axis HistoryNode raises RuntimeError cleanly
axis_node = hist.by_kind("axis")[0]
try:
    native.distance(axis_node, far_probe)
    assert False, "expected RuntimeError for axis HistoryNode"
except RuntimeError:
    pass

# 5. Body convenience methods: distance, overlap_volume, section, raycast, printability, overhangs
assert abs(body.distance(far_probe).distance_mm - 8.0) < 1e-3
assert abs(body.overlap_volume(probe).volume_mm3 - 32.0) < 1e-2
body_sec = body.section(z=3.0)
assert abs(body_sec.total_area_mm2 - (200.0 - math.pi * 4.0)) < 0.2
body_hit = body.raycast((3.0, 5.0, 20.0), (0.0, 0.0, -1.0))
assert abs(body_hit.distance_mm - 14.0) < 1e-3
body_pr = body.printability()
assert isinstance(body_pr, native.PrintabilityReport)
assert body_pr.watertight and body_pr.manifold
assert body.overhangs() == []

# 6. FaceRef.distance
bore_face = cyl_node.faces()[0]
assert isinstance(bore_face, native.FaceRef)
assert abs(bore_face.distance((10.0, 5.0, 3.0)).distance_mm - 2.0) < 1e-3

# 7. Design convenience methods (1-arg, 2-arg with str body names, section, raycast, printability, overhangs)
# 1-arg form: design vs design
assert abs(plate.overlap_volume(probe).volume_mm3 - 32.0) < 1e-2
assert abs(plate.distance(far_probe).distance_mm - 8.0) < 1e-3

# 2-arg str body name resolution on assembly
d_asm = asm.distance("base_p", "top_p")
assert abs(d_asm.distance_mm) < 1e-4
assert d_asm.body_a == "base_p" and d_asm.body_b == "top_p"

ov_asm = asm.overlap_volume("base_p", "top_p")
assert not ov_asm.overlaps

try:
    asm.distance("no_such_body", "top_p")
    assert False, "expected KeyError for unknown body name"
except KeyError:
    pass

# Design.section, raycast, printability, overhangs
d_sec = plate.section(z=3.0)
assert abs(d_sec.total_area_mm2 - (200.0 - math.pi * 4.0)) < 0.2
d_hit = plate.raycast((3.0, 5.0, 20.0), (0.0, 0.0, -1.0))
assert abs(d_hit.distance_mm - 14.0) < 1e-3
d_pr = plate.printability()
assert d_pr.watertight and d_pr.manifold
assert plate.overhangs() == []
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), None)
                .expect("Stage 3A cross-module wiring test failed");
        });
    }
}
