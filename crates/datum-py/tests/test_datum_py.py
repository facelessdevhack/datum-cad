"""End-to-end tests for datum Python bindings (PyO3)."""

from __future__ import annotations

import inspect
import math
import struct
import tempfile
import unittest
from pathlib import Path

import datum
from datum import (
    Bore,
    Shaft,
    Signature,
    assembly,
    box,
    cap_screw,
    centered_box,
    chamfer,
    circle_profile,
    clearance,
    cos,
    cylinder,
    deg,
    ensure,
    extrude,
    fillet,
    fuse,
    g,
    glue,
    hole,
    interference,
    mass,
    max_qty,
    min_qty,
    mm,
    move,
    N,
    obligation,
    part,
    pivot,
    provide,
    rail,
    rect_profile,
    require,
    rotate,
    sin,
    sphere,
    spur_gear,
    sqrt,
    volume,
)


def stl_triangles(stl: bytes) -> list[list[tuple[float, float, float]]]:
    """The corners of each triangle of a binary STL."""
    count = int.from_bytes(stl[80:84], "little")
    return [
        [struct.unpack_from("<3f", stl, 84 + 50 * t + 12 * corner) for corner in (1, 2, 3)]
        for t in range(count)
    ]


def bounds(stl: bytes) -> list[tuple[float, float]]:
    """Lowest and highest of X, Y and Z of a binary STL."""
    points = [point for triangle in stl_triangles(stl) for point in triangle]
    x, y, z = ((min(along), max(along)) for along in zip(*points))
    # (The bed is at 0 and not only near it.)
    return [*(tuple(round(end, 6) for end in ends) for ends in (x, y)), z]


def stl_volume(stl: bytes) -> float:
    return sum(
        a[0] * (b[1] * c[2] - b[2] * c[1])
        + a[1] * (b[2] * c[0] - b[0] * c[2])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
        for a, b, c in stl_triangles(stl)
    ) / 6


class TestUnitsAndSymbolic(unittest.TestCase):
    def test_dimensional_algebra_and_rejection(self) -> None:
        a = 10 * mm
        b = 20 * mm
        self.assertAlmostEqual((a + b).in_mm(), 30.0)
        self.assertEqual((a * b).dimension, "Area")
        self.assertAlmostEqual((100 * N / (10 * mm * 10 * mm)).value, 1.0)
        self.assertEqual((100 * N / (10 * mm * 10 * mm)).dimension, "Stress")
        self.assertAlmostEqual((90 * deg).in_deg(), 90.0)
        self.assertAlmostEqual(sin(90 * deg).value, 1.0, places=9)
        self.assertAlmostEqual(cos(0 * deg).value, 1.0, places=9)

        with self.assertRaises(ValueError):
            _ = 10 * mm + 20 * deg
        with self.assertRaises(ValueError):
            _ = 10 * mm < 20 * deg
        with self.assertRaises(TypeError):
            _ = float(10 * mm)

    def test_symbolic_expressions_and_parameter_tracking(self) -> None:
        @part
        def plate(width=80 * mm, height=40 * mm, thickness=5 * mm):
            require(thickness >= 3 * mm)
            require(width >= 20 * mm)
            offset = width / 2 - 10 * mm
            p = box(width, height, thickness)
            p -= move(cylinder(6 * mm, thickness + 2 * mm), offset, height / 2, -1 * mm)
            return p

        d = plate(width=100 * mm)
        self.assertTrue(d.check().accepted)
        self.assertTrue(d.slot_coverage_complete)

        params = {p.name: p for p in d.parameters}
        self.assertEqual(set(params.keys()), {"width", "height", "thickness"})
        self.assertEqual(params["width"].origin, "pinned")
        self.assertEqual(params["height"].origin, "default")
        self.assertAlmostEqual(params["width"].value.in_mm(), 100.0)
        self.assertAlmostEqual(params["width"].default.in_mm(), 80.0)
        self.assertFalse(params["width"].structural)

        # Verify symbolic expressions were captured on IR slots.
        tracked_exprs = [b.expr for b in d.bindings if b.expr is not None]
        self.assertIn("width", tracked_exprs)
        self.assertIn("height", tracked_exprs)
        self.assertIn("thickness", tracked_exprs)
        self.assertTrue(any("thickness + 2mm" in e for e in tracked_exprs), tracked_exprs)
        self.assertTrue(any("width / 2 - 10mm" in e for e in tracked_exprs), tracked_exprs)

        # Verify guards were captured from require().
        guard_conds = [g.condition for g in d.guards if g.condition is not None]
        self.assertTrue(any("thickness >= 3mm" in c for c in guard_conds), guard_conds)
        self.assertTrue(any("width >= 20mm" in c for c in guard_conds), guard_conds)

        # Fast symbolic re-evaluation of the ExprArena without re-running Python!
        vals, ok = d.evaluate_expressions({"width": 120 * mm, "thickness": 8 * mm})
        self.assertTrue(ok)
        self.assertTrue(any(abs(q.value - 120.0) < 1e-9 for q in vals.values()))
        self.assertTrue(any(abs(q.value - 10.0) < 1e-9 for q in vals.values()))  # thickness + 2

        # Guard violation detected symbolically!
        _, ok_thin = d.evaluate_expressions({"thickness": 2 * mm})
        self.assertFalse(ok_thin)

    def test_symbolic_math_and_branch_guard(self) -> None:
        @part
        def bracket(span=50 * mm, angle=30 * deg, ribs=2):
            if span > 40 * mm:
                h = span * sin(angle) + sqrt(span * 4 * mm)
            else:
                h = 10 * mm
            w = max_qty(min_qty(span, 80 * mm), 20 * mm)
            n = int(ribs)
            base = box(w, 20 * mm, h)
            for i in range(n):
                base -= move(cylinder(4 * mm, h + 2 * mm), (10 + i * 10) * mm, 10 * mm, -1 * mm)
            return base

        d = bracket()
        self.assertTrue(d.check().accepted)
        self.assertTrue(d.slot_coverage_complete)
        params = {p.name: p for p in d.parameters}
        # `ribs` was converted to int() for loop count -> marked structural!
        self.assertTrue(params["ribs"].structural)
        self.assertFalse(params["span"].structural)
        # `if span > 40 * mm:` recorded an `if` guard!
        self.assertTrue(
            any(g.kind == "if" and g.condition == "span > 40mm" and g.outcome for g in d.guards),
            d.guards,
        )
        # Symbolic math expression tracked on box dz!
        self.assertTrue(
            any(b.expr and "sin(angle)" in b.expr and "sqrt(" in b.expr for b in d.bindings),
            d.bindings,
        )


class TestSourceMappingAndLookup(unittest.TestCase):
    def test_diagnostic_points_to_python_line(self) -> None:
        def make_bad():
            @part
            def too_thin(thickness=2 * mm):
                require(thickness >= 3 * mm)
                return box(40 * mm, 40 * mm, thickness)

            return too_thin()

        src_lines, start_line = inspect.getsourcelines(make_bad)
        req_offset = next(i for i, l in enumerate(src_lines) if "require(thickness >= 3 * mm)" in l)
        expected_line = start_line + req_offset

        d = make_bad()
        rep = d.check()
        self.assertFalse(rep.accepted)
        self.assertTrue(len(rep.errors) >= 1)
        err = rep.errors[0]
        self.assertEqual(Path(err.file).name, "test_datum_py.py")
        self.assertEqual(err.line, expected_line)
        self.assertIn("require(thickness >= 3 * mm)", err.source_line)

    def test_face_origins_and_3d_lookup_to_python_lines(self) -> None:
        @part
        def drilled_block(width=80 * mm, thickness=10 * mm):
            plate = box(width, 40 * mm, thickness)
            drill = move(cylinder(10 * mm, thickness + 2 * mm), 40 * mm, 20 * mm, -1 * mm)
            return plate - drill

        src_lines, start_line = inspect.getsourcelines(drilled_block.__wrapped__)
        box_line = start_line + next(i for i, l in enumerate(src_lines) if "box(width," in l)
        cyl_line = start_line + next(i for i, l in enumerate(src_lines) if "cylinder(10 * mm" in l)

        d = drilled_block()
        origins = d.face_origins()
        self.assertGreaterEqual(len(origins), 7)  # 6 box faces + 1 cylindrical bore wall

        # Lookup on the top face (away from the hole): must point to the `box(...)` line!
        top_hits = d.lookup(10 * mm, 10 * mm, 10 * mm)
        self.assertTrue(len(top_hits) >= 1)
        self.assertLess(top_hits[0].distance_mm, 1e-3)
        self.assertEqual(top_hits[0].face.surface_kind, "plane")
        self.assertEqual(top_hits[0].line, box_line)
        self.assertIn("box(width", top_hits[0].source_line)

        # Lookup on the cylindrical bore wall at (45, 20, 5): must point to `cylinder(...)`!
        bore_hits = d.lookup(45 * mm, 20 * mm, 5 * mm)
        self.assertTrue(len(bore_hits) >= 1)
        self.assertLess(bore_hits[0].distance_mm, 1e-3)
        self.assertEqual(bore_hits[0].face.surface_kind, "cylinder")
        self.assertEqual(bore_hits[0].line, cyl_line)
        self.assertIn("cylinder(10 * mm", bore_hits[0].source_line)


class TestGeometryVerifyAndExport(unittest.TestCase):
    def test_mounting_plate_verify_measure_export_and_fusion(self) -> None:
        @part
        def mounting_plate(width=80 * mm, thickness=5 * mm):
            require(thickness >= 3 * mm)
            plate = extrude(rect_profile(width, 40 * mm), thickness)
            plate.material = "pla"
            plate.name = "mounting_plate"
            for x in [-30 * mm, 30 * mm]:
                plate -= hole(diameter=6 * mm, depth=thickness + 2 * mm, at=(x, 0 * mm))
            obligation(volume(plate) >= 10_000 * mm * mm * mm)
            obligation(mass(plate) <= 30 * g)
            return plate

        d = mounting_plate()
        self.assertTrue(d.check().accepted)
        v = d.verify()
        self.assertTrue(v.passed, v.obligations)
        self.assertEqual(len(v.obligations), 2)
        self.assertTrue(all(o.passed for o in v.obligations))

        expected_vol = 80.0 * 40.0 * 5.0 - 2.0 * (math.pi * 3.0 * 3.0 * 5.0)
        self.assertAlmostEqual(v.measurements.volume_mm3, expected_vol, delta=1.0)
        self.assertIsNotNone(v.mass)
        self.assertAlmostEqual(v.mass, expected_vol * 0.00124, delta=0.05)

        with tempfile.TemporaryDirectory() as tmp:
            step_path = Path(tmp) / "plate.step"
            stl_path = Path(tmp) / "plate.stl"
            fusion_dir = Path(tmp) / "fusion"

            d.export_step(str(step_path))
            self.assertTrue(step_path.exists() and step_path.stat().st_size > 200)

            tris = d.export_stl(str(stl_path))
            self.assertTrue(stl_path.exists() and stl_path.stat().st_size > 84)
            self.assertGreater(tris, 0)

            # Parametric Fusion 360 export with live symbolic parameters & perturbation check!
            fres = d.export_fusion(str(fusion_dir))
            self.assertIn("width", fres.parameters)
            self.assertIn("thickness", fres.parameters)
            self.assertEqual(fres.frozen_slots, 0)
            self.assertGreaterEqual(len(fres.files), 1)
            ts_text = "\n".join(Path(p).read_text() for p in fres.files)
            self.assertIn("width", ts_text)
            self.assertIn("thickness", ts_text)

    def test_parameter_sweep(self) -> None:
        @part
        def block(width=40 * mm, thickness=5 * mm):
            p = box(width, 20 * mm, thickness)
            p.material = "pla"
            obligation(mass(p) <= 10 * g)
            return p

        masses = []
        for w in [40, 60, 80]:
            rep = block(width=w * mm).verify()
            self.assertTrue(rep.passed)
            masses.append(rep.mass)
        self.assertLess(masses[0], masses[1])
        self.assertLess(masses[1], masses[2])

    def test_failing_obligation_detected(self) -> None:
        @part
        def tiny():
            p = box(10 * mm, 10 * mm, 10 * mm)
            obligation(volume(p) >= 5000 * mm * mm * mm)
            return p

        v = tiny().verify()
        self.assertFalse(v.passed)
        self.assertEqual(len(v.obligations), 1)
        self.assertEqual(v.obligations[0].status, "FAIL")

    def test_parallel_gripper_assembly_and_motion(self) -> None:
        def mark(z):
            return move(cylinder(1 * mm, 1 * mm), 0 * mm, 0 * mm, z)

        def finger():
            jaw = move(box(16 * mm, 40 * mm, 10 * mm), -8 * mm, -8 * mm, 0 * mm)
            slot = move(box(8.8 * mm, 8.8 * mm, 12 * mm), -4.4 * mm, -4.4 * mm, -1 * mm)
            return jaw - slot

        @assembly
        def gripper(opening=30 * mm):
            require(opening >= 0 * mm)
            require(opening <= 80 * mm)

            bar = move(box(8 * mm, 8 * mm, 100 * mm), -4 * mm, -4 * mm, 0 * mm)
            base_cap = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, -4 * mm)
            body = fuse(base_cap, bar)
            end_cap = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, 0 * mm)
            left = finger()
            right = finger()

            rail(
                provide(body, "a", Signature("Guide", d=8 * mm), mark(0 * mm)),
                provide(left, "slot", Signature("Guide", d=8.8 * mm), mark(0 * mm)),
                0 * mm,
                40 * mm,
                40 * mm - opening / 2,
            )
            rail(
                provide(body, "b", Signature("Guide", d=8 * mm), mark(50 * mm)),
                provide(right, "slot", Signature("Guide", d=8.8 * mm), mark(0 * mm)),
                0 * mm,
                40 * mm,
                opening / 2,
            )
            glue(
                provide(body, "end", Signature("Guide", d=1 * mm), mark(100 * mm)),
                provide(end_cap, "base", Signature("Guide", d=1 * mm), mark(0 * mm)),
            )
            return assembly(body=body, left=left, right=right, cap=end_cap)

        d = gripper(opening=30 * mm)
        self.assertTrue(d.check().accepted)
        rep = d.check_assembly()
        self.assertTrue(rep.passed, rep)
        self.assertEqual(rep.collisions_failed, 0)
        self.assertEqual(len(rep.loose_parts), 0)
        self.assertTrue(rep.insertion_ordered)
        self.assertEqual(rep.motion_status, "PASS")
        self.assertGreaterEqual(rep.motion_sweeps, 2)

        with tempfile.TemporaryDirectory() as tmp:
            step = Path(tmp) / "gripper.step"
            d.export_step(str(step))
            self.assertTrue(step.exists() and step.stat().st_size > 500)

    def test_native_datum_interop(self) -> None:
        src = """
        fn block(w: Length = 30mm, h: Length = 20mm) -> Solid {
            require(w >= 10mm);
            return box(w, h, 5mm);
        }
        fn main() {
            emit block();
        }
        """
        d = datum.compile(src, overrides={"w": 50 * mm})
        self.assertTrue(d.check().accepted)
        m = d.measure()
        self.assertAlmostEqual(m.volume_mm3, 50.0 * 20.0 * 5.0, delta=0.5)
        params = {p.name: p for p in d.parameters}
        self.assertAlmostEqual(params["w"].value.in_mm(), 50.0)


REPO_ROOT = Path(__file__).resolve().parents[3]


class TestT1Findings(unittest.TestCase):
    """Regression tests covering all 12 findings from T1.txt."""

    def test_01_forgotten_part_self_connector_dup_name_bad_fit_misaligned(self) -> None:
        F = Signature("Fit", d=1 * mm)
        mark = lambda z: move(cylinder(1 * mm, 1 * mm), 5 * mm, 5 * mm, z)

        # (a) Part joined with `glue` but forgotten from `assembly(...)` -> E0368.
        @assembly
        def forgotten_part():
            a = box(10 * mm, 10 * mm, 10 * mm)
            b = box(10 * mm, 10 * mm, 10 * mm)
            c = box(10 * mm, 10 * mm, 10 * mm)
            glue(provide(a, "t", F, mark(10 * mm)), provide(b, "b", F, mark(0 * mm)))
            glue(provide(b, "t", F, mark(10 * mm)), provide(c, "b", F, mark(0 * mm)))
            return assembly(a=a, b=b)

        d = forgotten_part()
        self.assertFalse(d.check().accepted)
        self.assertTrue(any(e.code == "E0368" for e in d.check().errors), d.check().rendered)
        self.assertFalse(d.verify().passed)
        self.assertFalse(d.check_assembly().passed)

        # (b) Connector with both sides on the same part -> E0339.
        @assembly
        def self_connector():
            a = box(10 * mm, 10 * mm, 10 * mm)
            b = box(10 * mm, 10 * mm, 10 * mm)
            glue(provide(a, "t", F, mark(10 * mm)), provide(b, "b", F, mark(0 * mm)))
            glue(provide(a, "x", F, mark(0 * mm)), provide(a, "y", F, mark(5 * mm)))
            return assembly(a=a, b=b)

        d_self = self_connector()
        self.assertFalse(d_self.check().accepted)
        self.assertTrue(any(e.code == "E0339" for e in d_self.check().errors), d_self.check().rendered)
        self.assertFalse(d_self.verify().passed)
        self.assertFalse(d_self.check_assembly().passed)

        # (c) Two distinct parts with the same name -> E0203.
        @assembly
        def duplicate_name():
            a = box(10 * mm, 10 * mm, 10 * mm)
            b = box(20 * mm, 10 * mm, 10 * mm)
            a.name = "bracket"
            b.name = "bracket"
            glue(provide(a, "t", F, mark(10 * mm)), provide(b, "b", F, mark(0 * mm)))
            return assembly(a=a, b=b)

        d_dup = duplicate_name()
        self.assertFalse(d_dup.check().accepted)
        self.assertTrue(any(e.code == "E0203" for e in d_dup.check().errors), d_dup.check().rendered)
        self.assertFalse(d_dup.verify().passed)
        self.assertFalse(d_dup.check_assembly().passed)

        # (d) Pivot hub bore Ø9mm on pin Ø10mm -> E0774.
        @assembly
        def binding_pivot():
            base = box(20 * mm, 20 * mm, 10 * mm)
            hub = box(20 * mm, 20 * mm, 10 * mm)
            pin_loc = move(cylinder(10 * mm, 10 * mm), 10 * mm, 10 * mm, 10 * mm)
            bore_loc = move(cylinder(9 * mm, 10 * mm), 10 * mm, 10 * mm, 0 * mm)
            pivot(
                provide(base, "pin", Signature("Pin", d=10 * mm), pin_loc),
                provide(hub, "bore", Signature("Pin", d=9 * mm), bore_loc),
            )
            return assembly(base=base, hub=hub)

        d_fit = binding_pivot()
        self.assertFalse(d_fit.check().accepted)
        self.assertTrue(any(e.code == "E0774" for e in d_fit.check().errors), d_fit.check().rendered)
        self.assertFalse(d_fit.verify().passed)
        self.assertFalse(d_fit.check_assembly().passed)

        # (e) Second located connector 0.1mm misaligned -> E0365 caught at check().
        @assembly
        def misaligned_second():
            a = box(30 * mm, 10 * mm, 10 * mm)
            b = box(30 * mm, 10 * mm, 10 * mm)
            glue(
                provide(a, "p1", F, move(cylinder(1 * mm, 1 * mm), 5 * mm, 5 * mm, 10 * mm)),
                provide(b, "q1", F, move(cylinder(1 * mm, 1 * mm), 5 * mm, 5 * mm, 0 * mm)),
            )
            glue(
                provide(a, "p2", F, move(cylinder(1 * mm, 1 * mm), 25 * mm, 5 * mm, 10 * mm)),
                provide(b, "q2", F, move(cylinder(1 * mm, 1 * mm), 25.1 * mm, 5 * mm, 0 * mm)),
            )
            return assembly(a=a, b=b)

        d_mis = misaligned_second()
        self.assertFalse(d_mis.check().accepted)
        self.assertTrue(any(e.code == "E0365" for e in d_mis.check().errors), d_mis.check().rendered)

    def test_02_check_assembly_discharges_obligations(self) -> None:
        F = Signature("Fit", d=1 * mm)
        mark = lambda z: move(cylinder(1 * mm, 1 * mm), 5 * mm, 5 * mm, z)

        @assembly
        def failing_req_asm():
            a = box(10 * mm, 10 * mm, 10 * mm)
            b = box(10 * mm, 10 * mm, 10 * mm)
            glue(provide(a, "t", F, mark(10 * mm)), provide(b, "b", F, mark(0 * mm)))
            obligation(volume(a) >= 5000 * mm * mm * mm)
            return assembly(a=a, b=b)

        rep = failing_req_asm().check_assembly()
        self.assertFalse(rep.passed)
        self.assertFalse(bool(rep))
        self.assertEqual(len(rep.obligations), 1)
        self.assertEqual(rep.obligations[0].status, "FAIL")
        self.assertTrue(any("volume" in f for f in rep.failures), rep.failures)

    def test_03_and_05_verify_and_check_assembly_fail_and_explain_collisions(self) -> None:
        F = Signature("Fit", d=1 * mm)
        mark = lambda z: move(cylinder(1 * mm, 1 * mm), 5 * mm, 5 * mm, z)

        @assembly
        def colliding_stack():
            lower = box(10 * mm, 10 * mm, 10 * mm)
            upper = box(10 * mm, 10 * mm, 10 * mm)
            # Glued 5mm into each other!
            glue(provide(lower, "t", F, mark(5 * mm)), provide(upper, "b", F, mark(0 * mm)))
            return assembly(lower=lower, upper=upper)

        d = colliding_stack()
        asm = d.check_assembly()
        self.assertFalse(asm.passed)
        self.assertEqual(asm.collisions_failed, 1)
        self.assertTrue(any("lower" in f and "upper" in f for f in asm.failures), asm.failures)
        self.assertIn("lower", asm.rendered)
        self.assertIn("upper", asm.rendered)
        self.assertTrue(len(asm.diagnostics) >= 1)

        # verify() on an assembly must NOT silently pass when parts collide!
        ver = d.verify()
        self.assertFalse(ver.passed)
        self.assertIsNotNone(ver.assembly)
        self.assertTrue(any("lower" in f and "upper" in f for f in ver.failures), ver.failures)

    def test_04_obligation_bool_raises_preventing_silent_and_or_assert(self) -> None:
        with datum.DesignContext("bool_guard"):
            p = box(10 * mm, 10 * mm, 10 * mm)
            spec_a = volume(p) >= 5000 * mm * mm * mm
            spec_b = volume(p) <= 9000 * mm * mm * mm
            with self.assertRaises(TypeError):
                _ = spec_a and spec_b
            with self.assertRaises(TypeError):
                assert volume(p) >= 5000 * mm * mm * mm
            with self.assertRaises(TypeError):
                bool(volume(p))

    def test_06_recessed_bolt_under_cover_passes_in_mounting_order(self) -> None:
        fixture = REPO_ROOT / "crates/datum-cli/tests/fixtures/hardware/recessed_bolt_under_cover.datum"
        self.assertTrue(fixture.exists(), fixture)
        d = datum.load(str(fixture))
        rep = d.check_assembly()
        self.assertTrue(rep.passed, rep.rendered)
        self.assertEqual(rep.accessibility_obstructed, 0)
        self.assertTrue(
            any(diag.code == "W0369" for diag in rep.diagnostics),
            rep.diagnostics,
        )

    def test_07_steel_in_fdm_and_conflicting_materials_rejected(self) -> None:
        @part
        def steel_fdm():
            p = box(20 * mm, 20 * mm, 10 * mm)
            p.process = "fdm"
            p.material = "mild_steel"
            return p

        d_steel = steel_fdm()
        chk = d_steel.check()
        self.assertFalse(chk.accepted)
        self.assertTrue(any(e.code == "E0708" for e in chk.errors), chk.rendered)
        self.assertFalse(d_steel.verify().passed)

        @part
        def two_materials():
            p = box(20 * mm, 20 * mm, 10 * mm)
            p.material = "pla"
            p.material = "petg"
            return p

        d_two = two_materials()
        chk2 = d_two.check()
        self.assertFalse(chk2.accepted)
        self.assertTrue(any(e.code == "E0707" for e in chk2.errors), chk2.rendered)

    def test_08_through_hole_cuts_thick_parts_completely(self) -> None:
        @part
        def thick_block(thickness=150 * mm):
            return box(20 * mm, 20 * mm, thickness) - hole(5 * mm, at=(10 * mm, 10 * mm))

        d = thick_block()
        m = d.measure()
        expected = 20.0 * 20.0 * 150.0 - math.pi * 2.5 * 2.5 * 150.0
        self.assertAlmostEqual(m.volume_mm3, expected, delta=1.0)
        # Verify the through-hole height stayed symbolic in `thickness`!
        self.assertTrue(
            any(b.expr and "thickness" in b.expr and "cylinder" in b.slot for b in d.bindings),
            d.bindings,
        )

    def test_09_and_11_binary_stl_excludes_fasteners_and_export_parts(self) -> None:
        fixture = REPO_ROOT / "examples/bolted_lid.datum"
        if not fixture.exists():
            # Fallback to any bolted assembly if example moved.
            fixture = REPO_ROOT / "crates/datum-cli/tests/fixtures/hardware/recessed_bolt_under_cover.datum"
        d = datum.load(str(fixture))
        m = d.measure()
        if fixture.name == "bolted_lid.datum":
            # Fabricated parts alone (~10574.3 mm³), NOT including the two M3x10 screws (~10857.3 mm³).
            self.assertAlmostEqual(m.volume_mm3, 10574.3, delta=5.0)

        with tempfile.TemporaryDirectory() as tmp:
            stl_bin = Path(tmp) / "out.stl"
            stl_ascii = Path(tmp) / "out_ascii.stl"
            tris = d.export_stl(str(stl_bin))
            self.assertGreater(tris, 0)
            raw = stl_bin.read_bytes()
            # Binary STL: 80-byte header + 4-byte uint32 count + 50 bytes per triangle.
            self.assertEqual(len(raw), 84 + 50 * tris)

            d.export_stl(str(stl_ascii), ascii=True)
            self.assertTrue(stl_ascii.read_text().lstrip().startswith("solid"))

            parts_dir = Path(tmp) / "parts"
            written = d.export_parts(str(parts_dir), format="stl")
            self.assertGreaterEqual(len(written), 2)
            for p_str in written.values():
                p = Path(p_str)
                self.assertTrue(p.exists() and p.stat().st_size > 84)
                self.assertEqual((p.stat().st_size - 84) % 50, 0)

    def test_a_print_stl_is_turned_by_print_up_and_stands_on_the_bed(self) -> None:
        # X (7 to 17) goes up, and Z (5 to 35) to -X: worked out by hand from the box.
        def bar(up="(1, 0, 0)", process="fdm") -> datum.Design:
            return datum.compile(f"""fn main() {{
                process {process};
                let bar = move(box(10mm, 20mm, 30mm), 7mm, 2mm, 5mm);
                bar.print_up = {up};
                emit bar;
            }}""")

        across = [(-35.0, -5.0), (2.0, 22.0)]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)

            def written(d, **options) -> list[bytes]:
                """The one part, by each of the three ways to write it."""
                d.export_stl(str(out / "whole.stl"), **options)
                (one,) = d.export_parts(str(out), **options).values()
                return [
                    d.to_stl_bytes(**options),
                    (out / "whole.stl").read_bytes(),
                    Path(one).read_bytes(),
                ]

            for stl in written(bar()):
                self.assertEqual(bounds(stl), [*across, (0.0, 10.0)])
            for stl in written(bar(), on_bed=False):
                self.assertEqual(bounds(stl), [*across, (7.0, 17.0)])
            upright = [(7.0, 17.0), (2.0, 22.0)]
            for stl in written(bar(up="(0, 0, 1)")):
                self.assertEqual(bounds(stl), [*upright, (0.0, 30.0)])
            # What is milled has no bed.
            for stl in written(bar(up="(0, 0, 1)", process="cnc_mill")):
                self.assertEqual(bounds(stl), [*upright, (5.0, 35.0)])

            # As text, too.
            bar().export_stl(str(out / "text.stl"), ascii=True)
            texts = [bar().to_stl_bytes(ascii=True), (out / "text.stl").read_bytes()]
            for text in texts:
                corners = [line.split()[1:] for line in text.decode().splitlines() if "vertex" in line]
                self.assertEqual(min(float(z) for _, _, z in corners), 0.0)

            # The assembly says which way up its parts are printed. By half a turn about X, Y and Z
            # change their signs. The STL of the whole assembly and the STEPs stay as they are.
            stack = datum.compile("""
                struct Pin { d: Length }
                fn pin(z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), 5mm, 5mm, z); }
                fn stack() -> Part {
                    let foot = move(box(10mm, 20mm, 4mm), 0mm, 0mm, 7mm);
                    let cap = box(10mm, 20mm, 3mm);
                    glue(provide(foot.top, Pin { d: 2mm }, pin(11mm)), provide(cap.under, Pin { d: 2mm }, pin(0mm)));
                    let both = assembly(foot, cap);
                    both.print_up = (0, 0, -1);
                    return both;
                }
                fn main() { process fdm; emit stack(); }
            """)
            over = [(0.0, 10.0), (-20.0, 0.0)]
            for on_bed, foot, cap in (
                (True, (0.0, 4.0), (0.0, 3.0)),
                (False, (-11.0, -7.0), (-3.0, 0.0)),
            ):
                files = stack.export_parts(str(out / "parts"), format="both", on_bed=on_bed)
                self.assertEqual(bounds(Path(files["foot.stl"]).read_bytes()), [*over, foot])
                # (`cap` is in its own frame, not on top of `foot`.)
                *across_cap, height = bounds(Path(files["cap.stl"]).read_bytes())
                self.assertEqual(across_cap, over)
                self.assertEqual(tuple(round(end, 6) for end in height), cap)
                self.assertIn("(0.,0.,7.)", Path(files["foot.step"]).read_text().replace(" ", ""))
                whole = stack.to_stl_bytes(on_bed=on_bed)
                self.assertEqual(bounds(whole), [(0.0, 10.0), (0.0, 20.0), (7.0, 14.0)])

    def test_export_parts_writes_the_parts_of_the_command(self) -> None:
        def parts(design, out: Path, **options) -> dict[str, bytes]:
            files = design.export_parts(str(out), format="both", deflection=0.01, **options)
            for name, path in files.items():
                self.assertEqual(path, str(out / name))
            self.assertEqual(sorted(p.name for p in out.iterdir()), sorted(files))
            return {name: Path(path).read_bytes() for name, path in files.items()}

        def both(*stems: str) -> list[str]:
            return sorted(f"{stem}.{ext}" for stem in stems for ext in ("step", "stl"))

        def example(name: str) -> datum.Design:
            return datum.load(str(REPO_ROOT / "examples" / f"{name}.datum"))

        with tempfile.TemporaryDirectory() as tmp:
            # The nut of the panel mount is a part of its own. Each part is in its own frame: the
            # socket hangs from z = -25 to 2.5, wherever the assembly has it.
            files = parts(example("panel_mount_nut"), Path(tmp) / "nut")
            self.assertEqual(sorted(files), both("block", "socket", "socket_nut"))
            self.assertEqual(bounds(files["block.stl"]), [(-30.0, 50.0), (-30.0, 30.0), (0.0, 30.0)])
            self.assertEqual(bounds(files["socket.stl"])[2], (0.0, 27.5))
            self.assertEqual(bounds(files["socket_nut.stl"])[2], (0.0, 5.0))
            # A hexagon 32 mm across the flats with a hole of 27.8 mm, 5 mm thick.
            nut = (math.sqrt(3) / 2 * 32**2 - math.pi * 13.9**2) * 5
            self.assertAlmostEqual(stl_volume(files["socket_nut.stl"]), nut, delta=5.0)

            files = parts(example("printed_coil_spring"), Path(tmp) / "coil")
            self.assertEqual(sorted(files), both("base", "lid", "printed-coil-1"))
            self.assertEqual(bounds(files["lid.stl"]), [(0.0, 34.0), (0.0, 30.0), (0.0, 3.0)])
            lid = 34 * 30 * 3 - math.pi * 8.5**2 * 3
            self.assertAlmostEqual(stl_volume(files["lid.stl"]), lid, delta=2.0)

            # The two halves of a living hinge and its web are one print: 24 + 12 + 22 mm long.
            files = parts(example("printed_living_hinge"), Path(tmp) / "hinge")
            self.assertEqual(sorted(files), both("base-lid-living-hinge"))
            self.assertEqual(
                bounds(files["base-lid-living-hinge.stl"]),
                [(-24.0, 34.0), (-3.5, 5.5), (0.0, 8.0)],
            )

            # Both `emit`s of the gripper. It moves, so parts that are equal share a file.
            files = parts(example("gripper"), Path(tmp) / "gripper")
            self.assertEqual(
                sorted(files),
                both(
                    "adapter", "cap", "cheek_left", "cheek_right", "crosshead", "finger_left",
                    "finger_right", "housing", "inner_arm", "lid", "link", "outer_arm", "pad",
                    "pinion_12_teeth",
                ),
            )

            # The turn written on `right` is part of its own frame; where the assembly has a part is not.
            pair = datum.compile("""
                struct Pin { d: Length }
                fn pin(x: Length, z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, 3mm, z); }
                fn main() {
                    process fdm;
                    let foot = box(30mm, 10mm, 4mm);
                    let left = box(10mm, 6mm, 3mm);
                    let right = box(10mm, 6mm, 3mm);
                    glue(provide(foot.a, Pin { d: 2mm }, pin(5mm, 4mm)), provide(left.under, Pin { d: 2mm }, pin(5mm, 0mm)));
                    glue(provide(foot.b, Pin { d: 2mm }, pin(25mm, 4mm)), provide(right.under, Pin { d: 2mm }, pin(5mm, 0mm)));
                    emit assembly(foot, left, rotate(right, 0, 0, 1, 90deg));
                }
            """)
            files = parts(pair, Path(tmp) / "pair")
            self.assertEqual(sorted(files), both("foot", "left", "rotate"))
            self.assertEqual(bounds(files["left.stl"]), [(0.0, 10.0), (0.0, 6.0), (0.0, 3.0)])
            self.assertEqual(bounds(files["rotate.stl"]), [(-6.0, 0.0), (0.0, 10.0), (0.0, 3.0)])

            # A single part has the name of its `emit`, and a second `emit` of what is bought none.
            single = datum.compile("""
                fn main() {
                    process fdm;
                    let tray = move(box(10mm, 20mm, 5mm), 1mm, 2mm, 3mm);
                    emit tray;
                    emit cap_screw(M3, 10);
                }
            """)
            files = parts(single, Path(tmp) / "single", on_bed=False)
            self.assertEqual(sorted(files), both("tray"))
            self.assertEqual(bounds(files["tray.stl"]), [(1.0, 11.0), (2.0, 22.0), (3.0, 8.0)])

            bought = datum.compile("fn main() { emit cap_screw(M3, 10); }")
            with self.assertRaisesRegex(RuntimeError, r"\[E0509\] Error: nothing to export"):
                bought.export_parts(str(Path(tmp) / "bought"))
            self.assertFalse((Path(tmp) / "bought").exists())

            # What the command refuses leaves nothing behind.
            (Path(tmp) / "blocked").mkdir()
            (Path(tmp) / "blocked" / "tray.stl").mkdir()
            with self.assertRaisesRegex(RuntimeError, r"\[E0510\].*not a plain file"):
                single.export_parts(str(Path(tmp) / "blocked"), format="both")
            self.assertEqual([p.name for p in (Path(tmp) / "blocked").iterdir()], ["tray.stl"])

    def test_10_keepout_round_cylinder_clearance_passes_python_and_datum(self) -> None:
        # Python: round keep-out cylinder must NOT be INDETERMINATE!
        @part
        def plate_near_pipe():
            a = box(10 * mm, 10 * mm, 10 * mm) - move(cylinder(2 * mm, 20 * mm), 5 * mm, 5 * mm, -1 * mm)
            pipe = move(cylinder(6 * mm, 30 * mm), 20 * mm, 5 * mm, 0 * mm)
            obligation(clearance(a, pipe) >= 1 * mm)
            return a

        v = plate_near_pipe().verify()
        self.assertTrue(v.passed, v.obligations)
        self.assertEqual(v.obligations[0].status, "PASS")
        self.assertAlmostEqual(v.obligations[0].measured, 7.0, delta=1e-2)

        # Native `.datum` with shared `let z = datum_z();` must ALSO pass!
        datum_src = """
        fn part_near_pipe() -> Solid {
            let z = datum_z();
            let a = cut(box(10mm, 10mm, 10mm), move(cylinder(2mm, 20mm, z), 5mm, 5mm, -1mm));
            let pipe = move(cylinder(6mm, 30mm, z), 20mm, 5mm, 0mm);
            obligation(clearance(a, pipe) >= 1mm, fdm);
            return a;
        }
        fn main() { emit part_near_pipe(); }
        """
        v_datum = datum.compile(datum_src).verify()
        self.assertTrue(v_datum.passed, v_datum.obligations)
        self.assertEqual(v_datum.obligations[0].status, "PASS")
        self.assertAlmostEqual(v_datum.obligations[0].measured, 7.0, delta=1e-2)

    def test_12_interference_zero_literal_accepted(self) -> None:
        @part
        def two_apart():
            a = box(10 * mm, 10 * mm, 10 * mm)
            b = move(box(10 * mm, 10 * mm, 10 * mm), 20 * mm, 0 * mm, 0 * mm)
            obligation(interference(a, b) <= 0.0)
            obligation(interference(a, b) <= 0)
            return datum.union(a, b)

        v = two_apart().verify()
        self.assertTrue(v.passed, v.obligations)
        self.assertEqual(len(v.obligations), 2)


if __name__ == "__main__":
    unittest.main()
