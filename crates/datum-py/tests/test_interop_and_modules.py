"""End-to-end tests for datum Python bindings:
1. `.datum -> Python` callable module bridge (`import_datum`, `module_from_source`)
2. In-memory geometry interop (`mesh`, `meshes`, `brep`, `to_step_bytes`, `to_step_str`, `to_stl_bytes`)
3. Positional + keyword API ergonomics, `datum.help()`, and doc/signature hygiene
"""

from __future__ import annotations

import inspect
import math
import re
import struct
import tempfile
import unittest
from pathlib import Path

import datum
from datum import (
    Bore,
    DatumFunction,
    DatumModule,
    DatumStruct,
    Design,
    Quantity,
    Shaft,
    Signature,
    arc_path,
    assembly,
    bore_hole,
    box,
    centered_box,
    circle_profile,
    cylinder,
    deg,
    extrude,
    g,
    glue,
    helix_path,
    hole,
    loft,
    mass,
    mirror,
    mm,
    move,
    obligation,
    part,
    provide,
    rect_profile,
    require,
    revolve,
    revolve_profile,
    revolve_rect,
    rotate,
    sphere,
    sweep,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
GRIPPER_DATUM = REPO_ROOT / "examples" / "gripper.datum"


def _bbox_almost_equal(
    tc: unittest.TestCase,
    a: datum.Measurements,
    b: datum.Measurements,
    delta: float = 1e-3,
) -> None:
    for i in range(3):
        tc.assertAlmostEqual(a.bbox_min_mm[i], b.bbox_min_mm[i], delta=delta)
        tc.assertAlmostEqual(a.bbox_max_mm[i], b.bbox_max_mm[i], delta=delta)
        tc.assertAlmostEqual(a.centroid_mm[i], b.centroid_mm[i], delta=delta)
    tc.assertAlmostEqual(a.volume_mm3, b.volume_mm3, delta=max(delta, 1e-2))


class TestStandardLinks(unittest.TestCase):
    source = Path(__file__).resolve().parents[2] / "datum-cli/tests/fixtures/links/pin.datum"

    def test_import_std_links(self) -> None:
        module = datum.import_datum(str(self.source))
        design = module.eval_main()
        self.assertTrue(design.check().accepted)

    @staticmethod
    def pin_variant(source: str) -> Design:
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "pin.datum"
            path.write_text(source.replace("box(12mm, 8mm, 5mm)", "box(8mm, 8mm, 5mm)"))
            return datum.import_datum(str(path)).eval_main()

    def grouped_pin(self) -> Design:
        return self.pin_variant(self.source.read_text().replace(
            "emit assembly(base, hub, cap);",
            "let unit = move(union(hub, cap), 0mm, 0mm, 0mm); emit assembly(base, unit);",
        ))

    def test_grouped_pin_uses_the_machine_members(self) -> None:
        report = self.grouped_pin().check_assembly()
        poses = report.poses(3)
        self.assertEqual(report.member_names, ["base", "unit/hub", "unit/cap"])
        self.assertTrue(report.passed, report.rendered)
        self.assertEqual(report.joints[0].b.body, "unit/hub")
        self.assertEqual(report.bodies[0].parts, ["base", "unit/cap"])
        self.assertEqual({h.held_by for h in report.held}, {"base", "unit/cap"})
        self.assertEqual([p.status for p in poses], ["pass"] * 3)
        self.assertEqual([p.bodies[1].turn_deg for p in poses], [-30, 0, 30])
        self.assertTrue(all(p.bodies[1].body == "unit/hub" for p in poses))

    def test_grouped_pin_standalone_checks_use_the_same_members(self) -> None:
        design = self.grouped_pin()
        motion = design.check_motion(steps=3)
        self.assertEqual({gap.part_b for gap in motion.sweeps[0].gaps}, {"unit/hub", "unit/cap"})
        self.assertEqual({h.part for h in design.check_retention().claims}, {"unit/hub"})

    def test_assembly_records(self) -> None:
        report = self.pin_variant(self.source.read_text()).check_assembly()
        self.assertTrue(report.passed, report.rendered)
        joint, = report.joints
        self.assertIsInstance(joint, datum.AssemblyJoint)
        self.assertEqual((joint.form, joint.unit, joint.range), ("pivot", "deg", [-30, 30]))
        self.assertTrue(joint.is_drive)
        self.assertEqual((joint.a.part, joint.b.interface, joint.b.body), ("base", "bore", "hub"))
        self.assertEqual(joint.axis, [0, 0, 1])
        ground, hub = report.bodies
        self.assertTrue(ground.ground)
        self.assertEqual(ground.parts, ["base", "cap"])
        self.assertEqual(hub.part_numbers, [1])
        motion, = report.motions
        self.assertEqual((motion.drive, motion.from_, motion.to), (joint.joint, -30, 30))
        self.assertEqual(motion.status, "pass")
        # 4.6 mm bore round a 4 mm pin. The cap starts at 6 mm and the hub ends at 5.5 mm.
        self.assertEqual([(p.a, p.b, p.smallest_gap_mm) for p in motion.pairs],
                         [("base", "hub", 0.3), ("hub", "cap", 0.5)])
        self.assertTrue(all(p.clear_between_samples for p in motion.pairs))
        self.assertEqual({(h.part, h.held_by, h.status) for h in report.held},
                         {("hub", "base", "pass"), ("hub", "cap", "pass")})
        self.assertTrue(all(h.in_the_way[0].part == h.held_by for h in report.held))
        poses = report.poses(3)
        self.assertEqual([p.step for p in poses], [1, 2, 3])
        for pose, angle in zip(poses, [-30, 0, 30]):
            self.assertEqual((pose.status, pose.drive_value), ("pass", angle))
            self.assertEqual(pose.joints[0].value, angle)
            self.assertEqual(pose.bodies[1].turn_deg, angle)
        for n in [0, 1, 1001]:
            with self.assertRaises(ValueError):
                report.poses(n)

    def test_missing_cap_fails_retention_even_when_motion_passes(self) -> None:
        without_cap = "\n".join(
            line for line in self.source.read_text().splitlines()
            if "let cap =" not in line and "glue(" not in line
        ).replace("assembly(base, hub, cap)", "assembly(base, hub)")
        report = self.pin_variant(without_cap).check_assembly()
        self.assertFalse(report.passed)
        self.assertEqual(report.motions[0].status, "pass")
        failed, = [claim for claim in report.held if claim.status == "fail"]
        self.assertEqual((failed.part, failed.way_out), ("hub", "slide-off"))
        self.assertIsNone(failed.held_by)
        self.assertTrue(failed.reason)

    def test_no_drive_has_no_measured_pose(self) -> None:
        program = """struct Fit { d: Length }
        fn main() {
            process fdm;
            let a = box(5mm, 5mm, 5mm);
            let b = box(5mm, 5mm, 5mm);
            let m = cylinder(2mm, 1mm, datum_z());
            glue(provide(a.top, Fit { d: 2mm }, move(m, 0mm, 0mm, 5mm)),
                 provide(b.foot, Fit { d: 2mm }, m));
            emit assembly(a, b);
        }"""
        report = datum.module_from_source(program).eval_main().check_assembly()
        self.assertEqual(report.joints, [])
        self.assertEqual(report.motions, [])
        pose, = report.poses(2)
        self.assertEqual(pose.status, "indeterminate")
        self.assertIsNone(pose.drive_value)
        self.assertEqual(pose.bodies, [])
        self.assertTrue(pose.reason)


class TestDatumModuleBridge(unittest.TestCase):
    """Tests for `datum.import_datum` and `datum.module_from_source`."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.mod = datum.import_datum(str(GRIPPER_DATUM))

    def test_gripper_module_introspection(self) -> None:
        mod = self.mod
        self.assertIsInstance(mod, DatumModule)
        self.assertTrue(mod.check().accepted, mod.check().rendered)
        self.assertEqual(Path(mod.path).resolve(), GRIPPER_DATUM.resolve())
        self.assertIn("pub fn gripper", mod.source)

        # dir(mod), functions, public_functions, contexts
        d_names = dir(mod)
        for expected in ("gripper", "size", "head_y", "pivots", "adapter", "functions", "contexts", "eval_main"):
            self.assertIn(expected, d_names)

        self.assertIn("gripper", mod.functions)
        self.assertIn("size", mod.functions)
        self.assertIn("head_y", mod.functions)
        self.assertIn("pivots", mod.functions)
        self.assertIn("adapter", mod.functions)

        self.assertIn("gripper", mod.public_functions)
        self.assertIn("size", mod.public_functions)
        self.assertNotIn("head_y", mod.public_functions)
        self.assertNotIn("pivots", mod.public_functions)

        ctx_names = [c["name"] for c in mod.contexts]
        self.assertIn("g", ctx_names)
        g_ctx = next(c for c in mod.contexts if c["name"] == "g")
        self.assertEqual(g_ctx["type"], "Size")

        # Function inspection: signature & docstrings
        self.assertIsInstance(mod.gripper, DatumFunction)
        self.assertTrue(mod.gripper.is_pub)
        self.assertFalse(mod.head_y.is_pub)
        self.assertEqual(mod.gripper.__name__, "gripper")

        sig = inspect.signature(mod.gripper)
        self.assertIn("adapter_on_robot", sig.parameters)
        self.assertIn("opening", sig.parameters)
        self.assertIn("g", sig.parameters)
        self.assertEqual(sig.parameters["g"].kind, inspect.Parameter.KEYWORD_ONLY)
        self.assertEqual(sig.return_annotation, "Part")

        size_sig = inspect.signature(mod.size)
        for pname in ("widest", "folded", "spread", "arm", "lever", "inner", "link", "shut_y", "wide_y"):
            self.assertIn(pname, size_sig.parameters)
            self.assertNotEqual(size_sig.parameters[pname].default, inspect.Parameter.empty)
        self.assertEqual(size_sig.return_annotation, "Size")

        # Docstrings from `///` comments in examples/gripper.datum
        self.assertIsNotNone(mod.gripper.__doc__)
        self.assertIn("opening", mod.gripper.__doc__)
        self.assertIsNotNone(mod.head_y.__doc__)
        self.assertIn("crosshead", mod.head_y.__doc__.lower())
        self.assertIsNotNone(mod.pivots.__doc__)
        self.assertIn("pivots", mod.pivots.__doc__.lower())
        # `size` has no `///` doc comment in examples/gripper.datum (only `//`), so __doc__ is None or str
        self.assertTrue(mod.size.__doc__ is None or isinstance(mod.size.__doc__, str))

    def test_gripper_pure_math_and_struct_functions(self) -> None:
        mod = self.mod

        s60 = mod.size()
        self.assertIsInstance(s60, DatumStruct)
        self.assertEqual(s60.type_name, "Size")
        self.assertAlmostEqual(s60.widest.in_mm(), 60.0, places=6)
        self.assertAlmostEqual(s60["widest"].in_mm(), 60.0, places=6)
        self.assertIn("arm", s60)
        self.assertEqual(len(s60), 9)

        # Verify dependent defaults mathematically
        expected_arm_60 = 30.0 / (math.sin(math.radians(24.0)) - math.sin(math.radians(-12.0)))
        self.assertAlmostEqual(s60.arm.in_mm(), expected_arm_60, places=4)
        self.assertAlmostEqual(s60.lever.in_mm(), 0.65 * expected_arm_60, places=4)
        self.assertAlmostEqual(
            s60.inner.in_mm(),
            20.0 - expected_arm_60 * math.sin(math.radians(-12.0)),
            places=4,
        )
        self.assertGreater(s60.link.in_mm(), 0.0)
        self.assertGreater(s60.wide_y.in_mm(), s60.shut_y.in_mm())

        # to_dict(), keys(), items()
        d60 = s60.to_dict()
        self.assertEqual(set(d60.keys()), set(s60.keys()))
        self.assertEqual(set(d60.keys()), {"widest", "folded", "spread", "arm", "lever", "inner", "link", "shut_y", "wide_y"})
        self.assertAlmostEqual(d60["arm"].in_mm(), s60.arm.in_mm(), places=6)

        # Overriding widest=80mm recomputes all dependent defaults!
        s80 = mod.size(widest=80 * mm)
        expected_arm_80 = 40.0 / (math.sin(math.radians(24.0)) - math.sin(math.radians(-12.0)))
        self.assertAlmostEqual(s80.widest.in_mm(), 80.0, places=6)
        self.assertAlmostEqual(s80.arm.in_mm(), expected_arm_80, places=4)
        self.assertAlmostEqual(s80.lever.in_mm(), 0.65 * expected_arm_80, places=4)
        self.assertGreater(s80.inner.in_mm(), s60.inner.in_mm())
        self.assertGreater(s80.link.in_mm(), s60.link.in_mm())
        self.assertNotAlmostEqual(s80.shut_y.in_mm(), s60.shut_y.in_mm(), places=2)
        self.assertNotAlmostEqual(s80.wide_y.in_mm(), s60.wide_y.in_mm(), places=2)
        self.assertNotEqual(s60, s80)

        # head_y returns Quantity
        hy = mod.head_y(30 * mm)
        self.assertIsInstance(hy, Quantity)
        self.assertEqual(hy.dimension, "Length")
        self.assertGreater(hy.in_mm(), s60.shut_y.in_mm())
        self.assertLess(hy.in_mm(), s60.wide_y.in_mm())

        # pivots returns list of 4 (Quantity, Quantity) tuples
        pivs = mod.pivots()
        self.assertIsInstance(pivs, list)
        self.assertEqual(len(pivs), 4)
        for pair in pivs:
            self.assertIsInstance(pair, tuple)
            self.assertEqual(len(pair), 2)
            self.assertIsInstance(pair[0], Quantity)
            self.assertIsInstance(pair[1], Quantity)
            self.assertEqual(pair[0].dimension, "Length")
            self.assertEqual(pair[1].dimension, "Length")
        # Symmetric left/right inner pivots at (±inner, 0)
        self.assertAlmostEqual(pivs[0][0].in_mm(), s60.inner.in_mm(), places=5)
        self.assertAlmostEqual(pivs[1][0].in_mm(), -s60.inner.in_mm(), places=5)
        self.assertAlmostEqual(pivs[0][1].in_mm(), 0.0, places=5)

    def test_gripper_constraint_failure(self) -> None:
        with self.assertRaises(ValueError) as ctx:
            self.mod.size(widest=40 * mm)
        msg = str(ctx.exception)
        self.assertTrue(
            "require" in msg.lower() or "widest" in msg.lower() or "E0" in msg,
            f"unexpected error message: {msg}",
        )

    def test_gripper_context_overrides(self) -> None:
        mod = self.mod
        s80 = mod.size(widest=80 * mm)

        hy_default = mod.head_y(30 * mm)
        hy_ctx = mod.head_y(30 * mm, context={"g": s80})
        hy_bound = mod.head_y.with_context(g=s80)(30 * mm)

        self.assertIsInstance(hy_ctx, Quantity)
        self.assertIsInstance(hy_bound, Quantity)
        self.assertNotAlmostEqual(hy_ctx.in_mm(), hy_default.in_mm(), places=2)
        self.assertAlmostEqual(hy_ctx.in_mm(), hy_bound.in_mm(), places=9)

    def test_gripper_passing_part_and_full_assembly_check(self) -> None:
        mod = self.mod
        adapter = mod.adapter()
        self.assertIsInstance(adapter, Design)
        self.assertTrue(adapter.check().accepted, adapter.check().rendered)
        v_adapter = adapter.verify()
        self.assertTrue(v_adapter.passed, v_adapter.rendered)

        g_design = mod.gripper(adapter, opening=30 * mm)
        self.assertIsInstance(g_design, Design)
        self.assertTrue(g_design.check().accepted, g_design.check().rendered)

        rep = g_design.check_assembly()
        self.assertTrue(rep.passed, rep.rendered)
        self.assertEqual(rep.collisions_failed, 0)
        self.assertEqual(len(rep.loose_parts), 0)
        self.assertTrue(rep.insertion_ordered)
        self.assertEqual(rep.motion_status, "PASS")

    def test_gripper_eval_main(self) -> None:
        d = self.mod.eval_main()
        self.assertIsInstance(d, Design)
        self.assertTrue(d.check().accepted, d.check().rendered)
        m = d.measure()
        self.assertGreater(m.volume_mm3, 0.0)

        # Multi-emit file via datum.load() also passes check() cleanly
        loaded = datum.load(str(GRIPPER_DATUM))
        self.assertTrue(loaded.check().accepted, loaded.check().rendered)

    def test_module_from_source_library_without_main(self) -> None:
        src = """
        /// Compute hypotenuse of a right triangle.
        pub fn diag_len(a: Length, b: Length) -> Length {
            return sqrt(a * a + b * b);
        }

        /// A simple perforated plate.
        pub fn plate(w: Length = 40mm, h: Length = 20mm, t: Length = 6mm) -> Solid {
            require(t >= 2mm);
            let body = box(w, h, t);
            let bore = move(cylinder(6mm, t + 2mm, datum_z()), w / 2, h / 2, -1mm);
            return cut(body, bore);
        }

        pub struct Kit {
            base: Solid,
            peg: Solid,
        }

        pub fn make_kit(w: Length = 30mm) -> Kit {
            let b = box(w, 20mm, 5mm);
            let p = cylinder(8mm, 12mm, datum_z());
            return Kit { base: b, peg: p };
        }

        struct Seat { d: Length }

        pub fn make_pair() -> (Part, Solid) {
            let a = box(20mm, 20mm, 5mm);
            let b = box(20mm, 20mm, 8mm);
            a.name = "bottom";
            b.name = "top";
            glue(
                provide(a.top, Seat { d: 4mm }, move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 5mm)),
                provide(b.bot, Seat { d: 4mm }, move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm)),
            );
            return (assembly(a, b), b);
        }
        """
        mod = datum.module_from_source(src, name="lib_test.datum")
        self.assertTrue(mod.check().accepted, mod.check().rendered)

        # Math helper
        self.assertAlmostEqual(mod.diag_len(3 * mm, 4 * mm).in_mm(), 5.0, places=6)
        self.assertIn("hypotenuse", mod.diag_len.__doc__)

        # Part function: defaults, positional, keyword
        p_def = mod.plate()
        p_pos = mod.plate(50 * mm, 25 * mm, 8 * mm)
        p_kw = mod.plate(t=8 * mm, w=50 * mm, h=25 * mm)
        self.assertIsInstance(p_def, Design)
        self.assertAlmostEqual(p_pos.measure().volume_mm3, p_kw.measure().volume_mm3, delta=1e-2)
        expected_def_vol = 40.0 * 20.0 * 6.0 - math.pi * 3.0 * 3.0 * 6.0
        self.assertAlmostEqual(p_def.measure().volume_mm3, expected_def_vol, delta=1.0)

        # Struct containing Solids -> fields become Designs supporting full interop
        kit = mod.make_kit(w=30 * mm)
        self.assertIsInstance(kit, DatumStruct)
        self.assertEqual(kit.type_name, "Kit")
        base = kit.base
        peg = kit.peg
        self.assertIsInstance(base, Design)
        self.assertIsInstance(peg, Design)
        self.assertAlmostEqual(base.measure().volume_mm3, 30.0 * 20.0 * 5.0, delta=0.5)
        self.assertAlmostEqual(peg.measure().volume_mm3, math.pi * 16.0 * 12.0, delta=1.0)

        # Verify interop methods work on Designs returned from .datum library
        mesh = base.mesh()
        self.assertGreater(mesh.num_triangles, 0)
        brep = base.brep()
        self.assertEqual(brep.num_solids, 1)
        self.assertEqual(brep.num_faces, 6)
        step_bytes = base.to_step_bytes()
        self.assertTrue(step_bytes.startswith(b"ISO-10303-21;"))

        # Tuple (Part, Solid)
        asm_design, top_solid = mod.make_pair()
        self.assertIsInstance(asm_design, Design)
        self.assertIsInstance(top_solid, Design)
        self.assertAlmostEqual(top_solid.measure().volume_mm3, 20.0 * 20.0 * 8.0, delta=0.5)
        asm_rep = asm_design.check_assembly()
        self.assertTrue(asm_rep.passed, asm_rep.rendered)
        self.assertGreater(asm_design.mesh().num_triangles, 0)
        self.assertEqual(asm_design.brep().num_solids, 2)
        self.assertTrue(asm_design.to_step_bytes().startswith(b"ISO-10303-21;"))

    def test_verify_of_an_assembly_says_each_diagnostic_once(self) -> None:
        src = """
struct Seat { d: Length }
pub fn pair(least: Length) -> Part {
    let mark = cylinder(2mm, 1mm, datum_z());
    let a = box(20mm, 20mm, 5mm);
    let b = box(20mm, 20mm, 5mm);
    glue(provide(a.top, Seat { d: 1mm }, move(mark, 10mm, 10mm, 5mm)),
         provide(b.bottom, Seat { d: 1mm }, move(mark, 10mm, 10mm, 0mm)));
    obligation(clearance(a, b) >= least, fdm);
    return assembly(a, b);
}
"""
        # The blocks touch, so the requirement fails.
        rep = datum.module_from_source(src, name="pair.datum").pair(1 * mm).verify()
        self.assertFalse(rep.passed)
        said = [line for line in rep.rendered.splitlines() if re.match(r"(\[\w+\] )?(Error|Warning|Advice)\b", line)]
        self.assertEqual(said.count("[N0001] Advice: 1 obligation deferred to post-build"), 1, rep.rendered)
        self.assertEqual(sum("clearance(a, b) >= least" in line for line in said), 1, rep.rendered)
        self.assertEqual(len(said), len(rep.diagnostics), rep.rendered)
        self.assertEqual(rep.rendered.count("\nobligation FAIL: "), 1, rep.rendered)
        self.assertIn(rep.rendered.splitlines()[-1], rep.assembly.rendered)

    def test_module_error_handling(self) -> None:
        mod = datum.module_from_source("pub fn ok() -> Length { return 5mm; }", name="ok.datum")
        with self.assertRaises(AttributeError):
            _ = mod.does_not_exist
        with self.assertRaises(AttributeError):
            mod.get("does_not_exist")

        with self.assertRaises(FileNotFoundError):
            datum.import_datum("/nonexistent/path/to/missing.datum")

        # Type error reports diagnostic with file & line
        bad_type_src = "pub fn broken(a: Length) -> Length {\n    return a + 10deg;\n}\n"
        bad_mod = datum.module_from_source(bad_type_src, name="bad_type.datum")
        chk = bad_mod.check()
        self.assertFalse(chk.accepted)
        self.assertGreaterEqual(len(chk.errors), 1)
        self.assertEqual(chk.errors[0].file, "bad_type.datum")
        self.assertEqual(chk.errors[0].line, 2)
        self.assertIn("bad_type.datum", chk.rendered)

        # Syntax error reports diagnostic with file & line
        bad_syn_src = "pub fn oops(a: Length) -> Length {\n    return a + ;\n}\n"
        syn_mod = datum.module_from_source(bad_syn_src, name="bad_syn.datum")
        syn_chk = syn_mod.check()
        self.assertFalse(syn_chk.accepted)
        self.assertGreaterEqual(len(syn_chk.errors), 1)
        self.assertEqual(syn_chk.errors[0].file, "bad_syn.datum")
        self.assertEqual(syn_chk.errors[0].line, 2)


class TestInMemoryInterop(unittest.TestCase):
    """Tests for in-memory Mesh, PlacedMesh, Brep, STEP bytes, and STL bytes."""

    def _make_holed_plate(self) -> Design:
        @part
        def plate(width=60 * mm, depth=40 * mm, thickness=8 * mm, hole_d=10 * mm):
            p = centered_box(width, depth, thickness)
            p.name = "holed_plate"
            p -= hole(diameter=hole_d, depth=thickness + 2 * mm, at=(-15 * mm, 0 * mm))
            p -= hole(diameter=hole_d, depth=thickness + 2 * mm, at=(15 * mm, 0 * mm))
            return p

        return plate()

    def _make_two_part_assembly(self) -> Design:
        F = Signature("Seat", d=4 * mm)
        mark = lambda z: move(cylinder(1 * mm, 1 * mm), 10 * mm, 10 * mm, z)

        @assembly
        def stacked():
            base = box(20 * mm, 20 * mm, 10 * mm)
            cap = box(20 * mm, 20 * mm, 6 * mm)
            glue(
                provide(base, "top", F, mark(10 * mm)),
                provide(cap, "bottom", F, mark(0 * mm)),
            )
            return assembly(base=base, cap=cap)

        return stacked()

    def _assert_mesh_buffers_valid(self, m: datum.Mesh) -> None:
        self.assertGreater(m.num_vertices, 0)
        self.assertGreater(m.num_triangles, 0)
        self.assertGreater(m.num_faces, 0)
        self.assertGreater(m.num_edges, 0)

        mv_v = memoryview(m.vertices)
        mv_n = memoryview(m.normals)
        mv_t = memoryview(m.triangles)
        mv_f = memoryview(m.triangle_face_ids)
        try:
            self.assertEqual(mv_v.shape, (m.num_vertices, 3))
            self.assertEqual(mv_v.format, "f")
            self.assertTrue(mv_v.readonly)

            self.assertEqual(mv_n.shape, (m.num_vertices, 3))
            self.assertEqual(mv_n.format, "f")
            self.assertTrue(mv_n.readonly)

            self.assertEqual(mv_t.shape, (m.num_triangles, 3))
            self.assertEqual(mv_t.format, "I")
            self.assertTrue(mv_t.readonly)

            self.assertEqual(mv_f.shape, (m.num_triangles,))
            self.assertEqual(mv_f.format, "I")
            self.assertTrue(mv_f.readonly)

            # Face IDs all in range [0, num_faces)
            fids = list(mv_f)
            self.assertTrue(all(0 <= fid < m.num_faces for fid in fids))

            # __array_interface__ v3 contract
            for buf, expected_shape, expected_suffix in (
                (m.vertices, (m.num_vertices, 3), "f4"),
                (m.normals, (m.num_vertices, 3), "f4"),
                (m.triangles, (m.num_triangles, 3), "u4"),
                (m.triangle_face_ids, (m.num_triangles,), "u4"),
            ):
                ai = buf.__array_interface__
                self.assertEqual(ai["version"], 3)
                self.assertEqual(ai["shape"], expected_shape)
                self.assertTrue(ai["typestr"].endswith(expected_suffix), ai["typestr"])
                self.assertIsInstance(ai["data"], tuple)
                self.assertGreater(ai["data"][0], 0)
                self.assertIs(ai["data"][1], True)

            # .tobytes() and .tolist() agree with memoryview
            self.assertEqual(m.vertices.tobytes(), mv_v.tobytes())
            self.assertEqual(m.triangles.tobytes(), mv_t.tobytes())
            self.assertEqual(m.triangle_face_ids.tobytes(), mv_f.tobytes())
            self.assertEqual(m.triangle_face_ids.tolist(), fids)
            verts_list = m.vertices.tolist()
            self.assertEqual(len(verts_list), m.num_vertices)
            for c in range(3):
                self.assertAlmostEqual(verts_list[0][c], mv_v[0, c], places=6)
        finally:
            mv_v.release()
            mv_n.release()
            mv_t.release()
            mv_f.release()

    def test_mesh_single_part_assembly_and_datum_adapter(self) -> None:
        # 1. Single holed part
        plate = self._make_holed_plate()
        m = plate.mesh(deflection=0.1)
        self._assert_mesh_buffers_valid(m)

        face_kinds = {f.kind for f in m.faces}
        self.assertIn("plane", face_kinds)
        self.assertIn("cylinder", face_kinds)
        cyl_faces = [f for f in m.faces if f.kind == "cylinder"]
        self.assertEqual(len(cyl_faces), 2)
        for cf in cyl_faces:
            self.assertEqual(cf.surface["kind"], "cylinder")
            self.assertAlmostEqual(cf.surface["radius"], 5.0, places=4)
            self.assertTrue(cf.surface["internal"])

        # Summed face areas match design.measure().surface_area_mm2
        total_face_area = sum(f.area for f in m.faces)
        measured = plate.measure()
        self.assertAlmostEqual(total_face_area, measured.surface_area_mm2, delta=1e-2)

        # Edges include line & circle with (K, 3) points buffers
        # (seams/degenerate edges keep shape (0, 3); drawn edges have K >= 2)
        edge_kinds = {e.kind for e in m.edges}
        self.assertIn("line", edge_kinds)
        self.assertIn("circle", edge_kinds)
        for e in m.edges:
            self.assertEqual(e.points.ndim, 2)
            self.assertEqual(e.points.shape[1], 3)
        drawn_lines = [e for e in m.edges if e.kind == "line" and e.points.shape[0] >= 2]
        drawn_circles = [e for e in m.edges if e.kind == "circle" and e.points.shape[0] >= 2]
        self.assertGreaterEqual(len(drawn_lines), 12)
        self.assertGreaterEqual(len(drawn_circles), 4)

        # 2. Multi-part assembly
        asm = self._make_two_part_assembly()
        asm_m = asm.mesh(deflection=0.1)
        self._assert_mesh_buffers_valid(asm_m)
        self.assertAlmostEqual(asm_m.bbox_min[2], 0.0, delta=1e-3)
        self.assertAlmostEqual(asm_m.bbox_max[2], 16.0, delta=1e-3)

        placed = asm.meshes(deflection=0.1)
        self.assertEqual(len(placed), 2)
        names = [pm.name for pm in placed]
        self.assertEqual(len(set(names)), 2)
        self.assertEqual(set(names), {"base", "cap"})
        for pm in placed:
            self._assert_mesh_buffers_valid(pm.mesh)
            mv_xform = memoryview(pm.transform)
            try:
                self.assertEqual(mv_xform.shape, (4, 4))
                self.assertEqual(mv_xform.format, "d")
                self.assertTrue(mv_xform.readonly)
            finally:
                mv_xform.release()
            T = pm.transform.tolist()
            self.assertEqual(T[3], [0.0, 0.0, 0.0, 1.0])
        cap_pm = next(pm for pm in placed if pm.name == "cap")
        self.assertAlmostEqual(cap_pm.bbox_min[2], 10.0, delta=1e-3)
        self.assertAlmostEqual(cap_pm.bbox_max[2], 16.0, delta=1e-3)

        # 3. .datum-imported adapter
        mod = datum.import_datum(str(GRIPPER_DATUM))
        adapter = mod.adapter()
        am = adapter.mesh(deflection=0.15)
        self._assert_mesh_buffers_valid(am)
        self.assertAlmostEqual(
            sum(f.area for f in am.faces),
            adapter.measure().surface_area_mm2,
            delta=0.5,
        )

    def test_brep_holed_part_and_curved_surfaces(self) -> None:
        # 1. Holed part
        plate = self._make_holed_plate()
        b = plate.brep()
        self.assertEqual(b.num_solids, 1)
        self.assertEqual(len(b.solids), 1)
        self.assertEqual(b.num_shells, 1)
        self.assertEqual(len(b.shells), 1)
        self.assertTrue(b.shells[0].closed)
        self.assertEqual(b.num_faces, 8)  # 6 planar + 2 cylindrical bores

        surfs = b.surfaces()
        self.assertEqual(len(surfs), b.num_faces)
        surf_kinds = [s.kind for s in surfs]
        self.assertEqual(surf_kinds.count("plane"), 6)
        self.assertEqual(surf_kinds.count("cylinder"), 2)

        cyl_faces = [f for f in b.faces if f.surface.kind == "cylinder"]
        for cf in cyl_faces:
            self.assertIsNotNone(cf.surface.frame)
            self.assertTrue(cf.surface.frame.right_handed)
            self.assertAlmostEqual(cf.surface.radius, 5.0, places=5)
            self.assertGreaterEqual(len(cf.loops), 1)
            # Check coedges & 2D pcurves and seam detection
            coedges = [c for lp in cf.loops for c in lp.coedges]
            self.assertGreater(len(coedges), 0)
            self.assertTrue(any(c.pcurve is not None for c in coedges))
            edge_counts: dict[int, int] = {}
            for c in coedges:
                edge_counts[c.edge] = edge_counts.get(c.edge, 0) + 1
            for eid, cnt in edge_counts.items():
                self.assertEqual(b.is_seam(cf.index, eid), cnt >= 2)

        # Edges & 3D curves
        self.assertGreater(b.num_edges, 0)
        curve_kinds = {e.curve.kind for e in b.edges if e.curve is not None}
        self.assertIn("line", curve_kinds)
        self.assertIn("circle", curve_kinds)

        # Vertices & vertex_positions buffer
        self.assertEqual(b.vertex_positions.shape, (b.num_vertices, 3))
        self.assertEqual(b.vertex_positions.dtype, "float64")
        mv_vp = memoryview(b.vertex_positions)
        try:
            self.assertEqual(mv_vp.shape, (b.num_vertices, 3))
            self.assertEqual(mv_vp.format, "d")
            self.assertTrue(mv_vp.readonly)
            for v in b.vertices:
                for k in range(3):
                    self.assertAlmostEqual(mv_vp[v.index, k], v.point[k], places=9)
        finally:
            mv_vp.release()

        # 2. Loft from rect -> circle produces curved (NURBS bspline) surfaces
        @part
        def transition_duct():
            return loft([rect_profile(30 * mm, 30 * mm), circle_profile(20 * mm)], 35 * mm)

        b_loft = transition_duct().brep()
        self.assertEqual(b_loft.num_solids, 1)
        loft_kinds = {s.kind for s in b_loft.surfaces()}
        self.assertIn("plane", loft_kinds)
        self.assertTrue(
            bool(loft_kinds - {"plane"}),
            f"expected curved surfaces in loft, got {loft_kinds}",
        )
        bspline_surfs = [s for s in b_loft.surfaces() if s.kind == "bspline"]
        for bs in bspline_surfs:
            self.assertIsNotNone(bs.poles)
            self.assertEqual(bs.poles.shape, (bs.nu, bs.nv, 3))
            self.assertEqual(bs.poles.dtype, "float64")
            self.assertIsNotNone(bs.u_knots)
            self.assertIsNotNone(bs.v_knots)
            self.assertIsNotNone(bs.u_mults)
            self.assertIsNotNone(bs.v_mults)

        # 3. Sweep along arc_path produces curved (torus or bspline) surfaces
        @part
        def elbow_pipe():
            return sweep(circle_profile(8 * mm), arc_path(25 * mm, 90 * deg))

        b_elbow = elbow_pipe().brep()
        self.assertEqual(b_elbow.num_solids, 1)
        elbow_kinds = {s.kind for s in b_elbow.surfaces()}
        self.assertTrue(
            bool(elbow_kinds & {"torus", "bspline", "cylinder"}),
            f"expected curved surface on swept elbow, got {elbow_kinds}",
        )

        # 4. Revolved ring (torus)
        @part
        def o_ring():
            return revolve_profile(circle_profile(4 * mm), 360 * deg, axis_offset=20 * mm)

        b_torus = o_ring().brep()
        self.assertEqual(b_torus.num_solids, 1)
        torus_surfs = [s for s in b_torus.surfaces() if s.kind == "torus"]
        self.assertGreaterEqual(len(torus_surfs), 1)
        self.assertAlmostEqual(torus_surfs[0].major_radius, 20.0, places=4)
        self.assertAlmostEqual(torus_surfs[0].minor_radius, 2.0, places=4)

    def test_step_and_stl_bytes_single_part_and_assembly(self) -> None:
        plate = self._make_holed_plate()
        asm = self._make_two_part_assembly()

        with tempfile.TemporaryDirectory() as tmp:
            for label, design in (("plate", plate), ("asm", asm)):
                # STEP bytes & str
                step_bytes = design.to_step_bytes()
                step_str = design.to_step_str()
                self.assertEqual(step_bytes.decode("utf-8"), step_str)
                stripped = step_str.strip()
                self.assertTrue(stripped.startswith("ISO-10303-21;"), label)
                self.assertTrue(stripped.endswith("END-ISO-10303-21;"), label)
                self.assertIn("MANIFOLD_SOLID_BREP", step_str)

                step_file = Path(tmp) / f"{label}.step"
                design.export_step(str(step_file))
                file_step = step_file.read_text(encoding="utf-8")
                self.assertIn("MANIFOLD_SOLID_BREP", file_step)
                self.assertEqual(
                    step_str.count("MANIFOLD_SOLID_BREP"),
                    file_step.count("MANIFOLD_SOLID_BREP"),
                )
                self.assertEqual(
                    step_str.count("ADVANCED_FACE"),
                    file_step.count("ADVANCED_FACE"),
                )

                # Binary STL bytes
                stl_bin = design.to_stl_bytes(deflection=0.1, ascii=False)
                self.assertGreater(len(stl_bin), 84)
                tri_count = struct.unpack("<I", stl_bin[80:84])[0]
                self.assertGreater(tri_count, 0)
                self.assertEqual(len(stl_bin), 84 + 50 * tri_count)

                stl_file = Path(tmp) / f"{label}.stl"
                file_tris = design.export_stl(str(stl_file), deflection=0.1, ascii=False)
                self.assertEqual(tri_count, file_tris)
                self.assertEqual(len(stl_bin), stl_file.stat().st_size)

                # ASCII STL bytes
                stl_ascii = design.to_stl_bytes(deflection=0.1, ascii=True)
                ascii_text = stl_ascii.decode("utf-8")
                self.assertTrue(ascii_text.lstrip().startswith("solid"))
                self.assertTrue(ascii_text.rstrip().endswith("endsolid datum") or "endsolid" in ascii_text.splitlines()[-1])
                self.assertEqual(ascii_text.count("endfacet"), tri_count)

                stl_ascii_file = Path(tmp) / f"{label}_ascii.stl"
                ascii_file_tris = design.export_stl(str(stl_ascii_file), deflection=0.1, ascii=True)
                self.assertEqual(ascii_file_tris, tri_count)


class TestApiErgonomicsAndHelp(unittest.TestCase):
    """Tests for positional + keyword ergonomics, `datum.help()`, and doc/signature hygiene."""

    def test_diameter_and_radius_ergonomics_and_symbolic_tracking(self) -> None:
        # cylinder: positional, diameter=, radius=
        @part
        def c_pos():
            return cylinder(10 * mm, 20 * mm)

        @part
        def c_diam():
            return cylinder(diameter=10 * mm, height=20 * mm)

        @part
        def c_rad(r=5 * mm, h=20 * mm):
            return cylinder(radius=r, height=h)

        m_pos = c_pos().measure()
        m_diam = c_diam().measure()
        d_rad = c_rad()
        m_rad = d_rad.measure()
        _bbox_almost_equal(self, m_pos, m_diam)
        _bbox_almost_equal(self, m_pos, m_rad)

        # Symbolic tracking preserved when using radius=r!
        self.assertTrue(d_rad.slot_coverage_complete)
        tracked = [b.expr for b in d_rad.bindings if b.expr is not None]
        self.assertTrue(any("r" in e for e in tracked), tracked)
        self.assertTrue(any("h" in e for e in tracked), tracked)
        vals, ok = d_rad.evaluate_expressions({"r": 8 * mm, "h": 30 * mm})
        self.assertTrue(ok)
        self.assertTrue(any(abs(q.value - 16.0) < 1e-9 for q in vals.values()), vals)

        # Mutually exclusive diameter and radius raises TypeError
        with datum.DesignContext("bad_cyl"):
            with self.assertRaises(TypeError):
                cylinder(diameter=10 * mm, radius=5 * mm, height=20 * mm)
            with self.assertRaises(TypeError):
                cylinder(10 * mm, 20 * mm, radius=5 * mm)
            with self.assertRaises(TypeError):
                sphere(10 * mm, radius=5 * mm)
            with self.assertRaises(TypeError):
                circle_profile(10 * mm, radius=5 * mm)
            with self.assertRaises(TypeError):
                hole(6 * mm, radius=3 * mm)

        # sphere, circle_profile, hole, bore_hole with radius=
        @part
        def s_diam():
            return sphere(10 * mm)

        @part
        def s_rad():
            return sphere(radius=5 * mm)

        _bbox_almost_equal(self, s_diam().measure(), s_rad().measure())

        @part
        def cp_diam():
            return extrude(circle_profile(10 * mm), 5 * mm)

        @part
        def cp_rad():
            return extrude(circle_profile(radius=5 * mm), 5 * mm)

        _bbox_almost_equal(self, cp_diam().measure(), cp_rad().measure())

        @part
        def hole_diam():
            return box(20 * mm, 20 * mm, 6 * mm) - hole(6 * mm, at=(10 * mm, 10 * mm))

        @part
        def hole_rad():
            return box(20 * mm, 20 * mm, 6 * mm) - hole(radius=3 * mm, at=(10 * mm, 10 * mm))

        _bbox_almost_equal(self, hole_diam().measure(), hole_rad().measure())

        @part
        def bore_diam():
            return bore_hole(cylinder(20 * mm, 10 * mm), 6 * mm)

        @part
        def bore_rad():
            return bore_hole(cylinder(20 * mm, 10 * mm), radius=3 * mm)

        _bbox_almost_equal(self, bore_diam().measure(), bore_rad().measure())

    def test_move_rotate_mirror_and_revolve_forms(self) -> None:
        # move: all 5 forms
        @part
        def m_pos():
            return move(box(10 * mm, 10 * mm, 10 * mm), 3 * mm, 4 * mm, 5 * mm)

        @part
        def m_tuple():
            return move(box(10 * mm, 10 * mm, 10 * mm), (3 * mm, 4 * mm, 5 * mm))

        @part
        def m_offset():
            return move(box(10 * mm, 10 * mm, 10 * mm), offset=(3 * mm, 4 * mm, 5 * mm))

        @part
        def m_kw():
            return move(box(10 * mm, 10 * mm, 10 * mm), dx=3 * mm, dy=4 * mm, dz=5 * mm)

        ref_m = m_pos().measure()
        for fn in (m_tuple, m_offset, m_kw):
            _bbox_almost_equal(self, ref_m, fn().measure())

        @part
        def m_dz_only():
            return move(box(10 * mm, 10 * mm, 10 * mm), dz=5 * mm)

        @part
        def m_dz_full():
            return move(box(10 * mm, 10 * mm, 10 * mm), 0 * mm, 0 * mm, 5 * mm)

        _bbox_almost_equal(self, m_dz_only().measure(), m_dz_full().measure())

        # rotate: all 5 forms (use asymmetric box so 90 deg rotation changes bbox!)
        @part
        def r_pos():
            return rotate(box(20 * mm, 6 * mm, 4 * mm), 0, 0, 1, 90 * deg)

        @part
        def r_tuple():
            return rotate(box(20 * mm, 6 * mm, 4 * mm), (0, 0, 1), 90 * deg)

        @part
        def r_kw_axis():
            return rotate(box(20 * mm, 6 * mm, 4 * mm), axis=(0, 0, 1), angle=90 * deg)

        @part
        def r_angle_axis():
            return rotate(box(20 * mm, 6 * mm, 4 * mm), 90 * deg, axis=(0, 0, 1))

        @part
        def r_scalar_kw():
            return rotate(box(20 * mm, 6 * mm, 4 * mm), ax=0, ay=0, az=1, angle=90 * deg)

        ref_r = r_pos().measure()
        for fn in (r_tuple, r_kw_axis, r_angle_axis, r_scalar_kw):
            _bbox_almost_equal(self, ref_r, fn().measure())

        # mirror: all 4 forms
        @part
        def mir_pos():
            return mirror(move(box(10 * mm, 6 * mm, 4 * mm), dx=5 * mm), 1, 0, 0)

        @part
        def mir_tuple():
            return mirror(move(box(10 * mm, 6 * mm, 4 * mm), dx=5 * mm), (1, 0, 0))

        @part
        def mir_kw():
            return mirror(move(box(10 * mm, 6 * mm, 4 * mm), dx=5 * mm), normal=(1, 0, 0))

        @part
        def mir_nx():
            return mirror(move(box(10 * mm, 6 * mm, 4 * mm), dx=5 * mm), nx=1)

        ref_mir = mir_pos().measure()
        self.assertAlmostEqual(ref_mir.bbox_min_mm[0], -15.0, delta=1e-3)
        self.assertAlmostEqual(ref_mir.bbox_max_mm[0], -5.0, delta=1e-3)
        for fn in (mir_tuple, mir_kw, mir_nx):
            _bbox_almost_equal(self, ref_mir, fn().measure())

        # revolve (profile & rect, positional & keyword) + revolve_profile + revolve_rect
        @part
        def rev_prof_pos():
            return revolve(circle_profile(4 * mm), 180 * deg, 15 * mm)

        @part
        def rev_prof_kw():
            return revolve(profile=circle_profile(4 * mm), angle=180 * deg, axis_offset=15 * mm)

        @part
        def rev_prof_explicit():
            return revolve_profile(circle_profile(4 * mm), 180 * deg, axis_offset=15 * mm)

        ref_rp = rev_prof_pos().measure()
        _bbox_almost_equal(self, ref_rp, rev_prof_kw().measure())
        _bbox_almost_equal(self, ref_rp, rev_prof_explicit().measure())

        @part
        def rev_rect_pos():
            return revolve(12 * mm, 8 * mm, 180 * deg)

        @part
        def rev_rect_kw():
            return revolve(width=12 * mm, height=8 * mm, angle=180 * deg)

        @part
        def rev_rect_explicit():
            return revolve_rect(12 * mm, 8 * mm, 180 * deg)

        ref_rr = rev_rect_pos().measure()
        _bbox_almost_equal(self, ref_rr, rev_rect_kw().measure())
        _bbox_almost_equal(self, ref_rr, rev_rect_explicit().measure())

    def test_datum_help_topics(self) -> None:
        overview = datum.help()
        self.assertIsInstance(overview, str)
        self.assertIn("datum CAD Python API", overview)
        self.assertIn("Primitives", overview)
        self.assertIn("import_datum", overview)

        rail_help = datum.help("rail")
        self.assertIn("rail(", rail_help)
        self.assertIn("guide", rail_help)
        self.assertIn("carriage", rail_help)

        rot_help = datum.help(datum.rotate)
        self.assertIn("rotate(", rot_help)
        self.assertIn("axis", rot_help)

        mesh_help = datum.help("Design.mesh")
        self.assertIn("Design.mesh", mesh_help)
        self.assertIn("deflection", mesh_help)

        e_help = datum.help("E0368")
        self.assertIn("E0368", e_help)
        self.assertNotIn("was not found", e_help)

    def test_help_answers_every_public_name(self) -> None:
        # Whatever a class of the module offers is found by its bare name.
        owners: dict[str, list[str]] = {}
        for cls_name in datum.__all__:
            cls = getattr(datum, cls_name)
            self.assertNotIn("Unknown", datum.help(cls_name), cls_name)
            if inspect.isclass(cls):
                for member in dir(cls):
                    if not member.startswith("_"):
                        owners.setdefault(member, []).append(cls_name)
        self.assertGreater(len(owners), 350)
        for member, classes in owners.items():
            answer = datum.help(member)
            for cls_name in classes:
                self.assertIn(f"{cls_name}.{member}", answer)
                dotted = datum.help(f"{cls_name}.{member}")
                self.assertTrue(dotted.startswith(f"{cls_name}.{member}"), dotted)
                # More than the name: a type, or at least a sentence.
                self.assertGreater(len(dotted), len(f"{cls_name}.{member}(): "), dotted)
                self.assertNotIn("<attribute", dotted)
            is_topic = member in datum.__all__ or member in ("history", "printability")
            if len(classes) == 1 and not is_topic:
                self.assertEqual(answer, datum.help(f"{classes[0]}.{member}"))
            elif not is_topic:
                lines = answer.split("\n\n")[0].splitlines()
                self.assertEqual(len(lines), len(classes), answer)

    def test_help_on_a_name_of_several_classes_is_short(self) -> None:
        self.assertEqual(
            datum.help("accepted"),
            "CheckReport.accepted: bool\n\n"
            "No errors. Says nothing about obligations: they are only counted here.",
        )
        lines = datum.help("measure").splitlines()
        self.assertTrue(
            lines[0].startswith("Design.measure(include_hardware=False) -> Measurements — "),
            lines[0],
        )
        # A function of the module comes first and whole, then the methods of that name.
        answer = datum.help("distance")
        self.assertTrue(answer.startswith(datum.help(datum.distance)), answer)
        self.assertIn("\n\nDesign.distance(a, b=None) -> DistanceResult — ", answer)
        # A slip of the pen leads to the method.
        self.assertIn("check_sweep", datum.help("chek_sweep"))

    def test_all_public_functions_have_docs_and_clean_signatures(self) -> None:
        forbidden_param_names = {"first", "second", "third"}
        checked = 0
        for name in datum.__all__:
            obj = getattr(datum, name)
            if callable(obj) and not inspect.isclass(obj):
                checked += 1
                doc = inspect.getdoc(obj)
                self.assertTrue(
                    doc and len(doc.strip()) > 0,
                    f"public function `datum.{name}` is missing a docstring",
                )
                sig = inspect.signature(obj)
                bad = forbidden_param_names & set(sig.parameters.keys())
                self.assertFalse(
                    bad,
                    f"public function `datum.{name}` has opaque parameter names: {bad}",
                )
        self.assertGreater(checked, 40)

    def test_datum_module_brep_cache_across_poses(self) -> None:
        import time

        src = """
struct Fit { d: Length }
pub fn gearbox(theta: Angle = 0deg) -> Part {
    let housing_raw = cut(
        box(70mm, 70mm, 14mm),
        move(cylinder(48mm, 18mm, datum_z()), 35mm, 35mm, -2mm)
    );
    let housing = cut(
        housing_raw,
        move(cylinder(6mm, 18mm, datum_z()), 8mm, 8mm, -2mm)
    );
    let gear_raw = spur_gear(1.5mm, 24, 20deg, 10mm);
    let gear_bored = cut(gear_raw, move(cylinder(8mm, 14mm, datum_z()), 0mm, 0mm, -2mm));
    let gear = move(rotate(gear_bored, 0, 0, 1, theta), 35mm, 35mm, 2mm);
    let m1 = move(cylinder(1mm, 1mm, datum_z()), 35mm, 35mm, 2mm);
    let m2 = move(cylinder(1mm, 1mm, datum_z()), 35mm, 35mm, 2mm);
    let f = Fit { d: 8mm };
    glue(provide(housing.ctr, f, m1), provide(gear.ctr, f, m2));
    return assembly(housing, gear);
}
"""
        mod = datum.module_from_source(src, "gearbox.datum")
        mod.clear_cache()
        s0 = mod.cache_stats()
        self.assertEqual(s0["hits"], 0)
        self.assertEqual(s0["entries"], 0)

        t0 = time.perf_counter()
        d0 = mod.gearbox(theta=0 * datum.deg)
        m0 = d0.measure()
        dt_cold = time.perf_counter() - t0
        s1 = mod.cache_stats()
        self.assertGreater(s1["entries"], 0)
        self.assertGreater(s1["bytes"], 0)

        t1 = time.perf_counter()
        d30 = mod.gearbox(theta=30 * datum.deg)
        m30 = d30.measure()
        dt_warm = time.perf_counter() - t1
        s2 = mod.cache_stats()

        self.assertGreater(s2["hits"], s1["hits"])
        self.assertAlmostEqual(m30.volume_mm3, m0.volume_mm3, places=2)
        self.assertAlmostEqual(m30.bbox_min_mm[0], m0.bbox_min_mm[0], places=3)
        self.assertAlmostEqual(m30.bbox_max_mm[0], m0.bbox_max_mm[0], places=3)

        # Face counts and exact face-origin provenance are preserved across cached calls
        fo0 = d0.body("gear").face_origins()
        fo30 = d30.body("gear").face_origins()
        self.assertEqual(len(fo30), len(fo0))
        self.assertTrue(any(f.shape_kind == "gear" and f.exact for f in fo30))
        self.assertTrue(any(f.shape_kind == "cylinder" and f.exact for f in fo30))

        # Warm call is faster than cold build of the 24-tooth gear + housing
        self.assertLess(dt_warm, dt_cold)

        mod.clear_cache()
        s_clear = mod.cache_stats()
        self.assertEqual(s_clear["entries"], 0)
        self.assertEqual(s_clear["hits"], 0)


if __name__ == "__main__":
    unittest.main()
