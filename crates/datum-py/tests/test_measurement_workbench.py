"""Comprehensive end-to-end tests for the datum Measurement Workbench:
1. Per-body queries, hardware inclusion, rigid copies, and session caching
2. Direct exact geometry queries (`distance`, `overlap_volume`, `section`, `raycast`) with face provenance
3. Composable, structured assembly checks (`check_collisions`, `check_retention`, `check_insertion`,
   `check_accessibility`, `check_motion`) and `AssemblyReport` sub-reports
4. GIL release & `ThreadPoolExecutor` concurrency
5. Printability & overhang attribution by `file:line`
6. Design history DAG, lazy intermediate measurement, no-op detection, and wall-thickness checks
7. Type stub (`__init__.pyi`) AST parity check against live runtime `datum` / `datum._native`
"""

from __future__ import annotations

import ast
import inspect
import math
import re
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import datum
from datum import (
    AccessibilityCheckReport,
    Body,
    CollisionCheckReport,
    Design,
    DesignHistory,
    DistanceResult,
    FaceRef,
    HistoryNode,
    InsertionCheckReport,
    MotionCheckReport,
    NoopAuditReport,
    NoopFinding,
    OverhangRegion,
    OverlapResult,
    PartPrintability,
    PrintabilityReport,
    RayHit,
    RetentionCheckReport,
    SectionResult,
    Signature,
    ThinWallInfo,
    WallAuditReport,
    assembly,
    bolt,
    box,
    cap_screw,
    cone,
    cut,
    cut_opt,
    cylinder,
    deg,
    fuse,
    glue,
    hole,
    mm,
    move,
    part,
    pivot,
    provide,
    union,
)

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None  # type: ignore[assignment]

REPO_ROOT = Path(__file__).resolve().parents[3]
GRIPPER_DATUM = REPO_ROOT / "examples" / "gripper.datum"
STUB_PATH = REPO_ROOT / "crates" / "datum-py" / "python" / "datum" / "__init__.pyi"


BOLTED_ASM_SRC = """
struct BoltSite { d: Length }
fn main() {
    process fdm;
    let base = box(36mm, 24mm, 8mm);
    let top = box(36mm, 24mm, 4mm);
    let hb1 = move(cylinder(3.4mm, 12mm, datum_z()), 9mm, 12mm, -2mm);
    let hb2 = move(cylinder(3.4mm, 12mm, datum_z()), 27mm, 12mm, -2mm);
    let ht1 = move(cylinder(3.4mm, 8mm, datum_z()), 9mm, 12mm, -2mm);
    let ht2 = move(cylinder(3.4mm, 8mm, datum_z()), 27mm, 12mm, -2mm);
    let base_p = cut(cut(base, hb1), hb2);
    let top_p = cut(cut(top, ht1), ht2);
    base_p.material = pla;
    top_p.material = pla;
    let mb1 = move(cylinder(1mm, 1mm, datum_z()), 9mm, 12mm, 8mm);
    let mt1 = move(cylinder(1mm, 1mm, datum_z()), 9mm, 12mm, 0mm);
    let mb2 = move(cylinder(1mm, 1mm, datum_z()), 27mm, 12mm, 8mm);
    let mt2 = move(cylinder(1mm, 1mm, datum_z()), 27mm, 12mm, 0mm);
    let s = BoltSite { d: 3.4mm };
    bolt(provide(base_p.top1, s, mb1), provide(top_p.bot1, s, mt1), cap_screw(M3, 10));
    bolt(provide(base_p.top2, s, mb2), provide(top_p.bot2, s, mt2), cap_screw(M3, 10));
    emit assembly(base_p, top_p);
}
"""


class TestBodiesHardwareAndRigidCopies(unittest.TestCase):
    """Per-body queries, hardware inclusion, rigid copies, PlacedMesh.world_mesh, Path import."""

    def test_bolted_assembly_bodies_hardware_and_mass(self) -> None:
        d = datum.compile(BOLTED_ASM_SRC)
        self.assertTrue(d.check().accepted, d.check().rendered)

        parts_only = d.bodies(include_hardware=False)
        self.assertEqual(len(parts_only), 2)
        self.assertEqual({b.name for b in parts_only}, {"base_p", "top_p"})
        for b in parts_only:
            self.assertIsInstance(b, Body)
            self.assertEqual(b.kind, "part")
            self.assertFalse(b.is_hardware)
            self.assertEqual(b.material, "pla")

        with_hw = d.bodies(include_hardware=True)
        self.assertGreater(len(with_hw), 2)
        hw_bodies = [b for b in with_hw if b.is_hardware]
        self.assertGreaterEqual(len(hw_bodies), 1)
        self.assertTrue(any(b.kind == "fastener" for b in hw_bodies))

        # body() lookup & KeyError on unknown name
        base = d.body("base_p")
        top = d.body("top_p")
        self.assertEqual(base.name, "base_p")
        self.assertEqual(top.name, "top_p")
        with self.assertRaises(KeyError):
            d.body("does_not_exist")

        # Per-body exact measure()
        m_base = base.measure()
        expected_base_vol = 36.0 * 24.0 * 8.0 - 2.0 * math.pi * (1.7 ** 2) * 8.0
        self.assertAlmostEqual(m_base.volume_mm3, expected_base_vol, delta=2.0)
        self.assertIsNotNone(m_base.mass_g)
        self.assertGreater(m_base.mass_g, 0.0)

        # Design.measure(include_hardware=True) includes steel fastener mass
        m_no_hw = d.measure(include_hardware=False)
        m_with_hw = d.measure(include_hardware=True)
        self.assertIsNotNone(m_no_hw.mass_g)
        self.assertIsNotNone(m_with_hw.mass_g)
        self.assertGreater(m_with_hw.mass_g, m_no_hw.mass_g)
        self.assertGreater(m_with_hw.volume_mm3, m_no_hw.volume_mm3)

        # Body.world_mesh() matches PlacedMesh.world_mesh()
        placed = {pm.name: pm for pm in d.meshes(deflection=0.1)}
        top_world_from_body = top.world_mesh(deflection=0.1)
        top_world_from_placed = placed["top_p"].world_mesh()
        self.assertEqual(top_world_from_body.num_vertices, top_world_from_placed.num_vertices)
        self.assertEqual(top_world_from_body.num_triangles, top_world_from_placed.num_triangles)
        for k in range(3):
            self.assertAlmostEqual(
                top_world_from_body.bbox_min[k], top_world_from_placed.bbox_min[k], delta=1e-4
            )
            self.assertAlmostEqual(
                top_world_from_body.bbox_max[k], top_world_from_placed.bbox_max[k], delta=1e-4
            )
        # top_p sits above base_p (Z in [8, 12])
        self.assertAlmostEqual(top_world_from_placed.bbox_min[2], 8.0, delta=1e-2)
        self.assertAlmostEqual(top_world_from_placed.bbox_max[2], 12.0, delta=1e-2)

    def test_rigid_moved_and_rotated_copies(self) -> None:
        d = datum.compile("""
        fn main() {
            process fdm;
            let bar = box(20mm, 10mm, 6mm);
            emit bar;
        }
        """)
        bar = d.body("bar")

        # Axial pull-out copy does not mutate original body
        pulled = bar.moved(dz=5 * mm)
        self.assertAlmostEqual(bar.bbox_min[2], 0.0, delta=1e-5)
        self.assertAlmostEqual(bar.bbox_max[2], 6.0, delta=1e-5)
        self.assertAlmostEqual(pulled.bbox_min[2], 5.0, delta=1e-5)
        self.assertAlmostEqual(pulled.bbox_max[2], 11.0, delta=1e-5)

        # Tuple form of moved()
        shifted = bar.moved((10 * mm, -5 * mm, 2 * mm))
        self.assertAlmostEqual(shifted.bbox_min[0], 10.0, delta=1e-5)
        self.assertAlmostEqual(shifted.bbox_min[1], -5.0, delta=1e-5)
        self.assertAlmostEqual(shifted.bbox_min[2], 2.0, delta=1e-5)

        # Rotation 90 deg about +Z centered at (10, 5, 0):
        # [0..20, 0..10, 0..6] -> [5..15, -5..15, 0..6]
        rot = bar.rotated(axis=(0, 0, 1), angle=90 * deg, origin=(10 * mm, 5 * mm, 0 * mm))
        self.assertAlmostEqual(rot.bbox_min[0], 5.0, delta=1e-3)
        self.assertAlmostEqual(rot.bbox_max[0], 15.0, delta=1e-3)
        self.assertAlmostEqual(rot.bbox_min[1], -5.0, delta=1e-3)
        self.assertAlmostEqual(rot.bbox_max[1], 15.0, delta=1e-3)

    def test_import_datum_accepts_pathlib_path(self) -> None:
        self.assertIsInstance(GRIPPER_DATUM, Path)
        mod = datum.import_datum(GRIPPER_DATUM)
        self.assertTrue(mod.check().accepted)
        self.assertIn("gripper", mod.functions)


class TestExactGeometryQueries(unittest.TestCase):
    """Exact distance, overlap_volume, section, and raycast with face-origin provenance."""

    def _plate_with_bore_datum(self) -> tuple[Design, int, int]:
        # Line numbers inside the inline .datum source:
        # 1: fn main() {
        # 2:     process fdm;
        # 3:     let block = box(20mm, 10mm, 6mm);
        # 4:     let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
        # 5:     let part = cut(block, bore);
        # 6:     part.material = pla;
        # 7:     emit part;
        # 8: }
        src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let block = box(20mm, 10mm, 6mm);",
                "    let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);",
                "    let part = cut(block, bore);",
                "    part.material = pla;",
                "    emit part;",
                "}",
            ]
        )
        return datum.compile(src), 3, 4

    def test_distance_bodies_probes_faces_and_points(self) -> None:
        plate, box_line, bore_line = self._plate_with_bore_datum()
        body = plate.body("part")

        # 1. Body vs moved copy (X=[0..20] vs X=[28..48] => exact 8 mm gap)
        shifted = body.moved(dx=28 * mm)
        res = datum.distance(body, shifted)
        self.assertIsInstance(res, DistanceResult)
        self.assertAlmostEqual(res.distance_mm, 8.0, delta=1e-3)
        self.assertAlmostEqual(float(res), 8.0, delta=1e-3)
        self.assertAlmostEqual(res.point_a[0], 20.0, delta=1e-3)
        self.assertAlmostEqual(res.point_b[0], 28.0, delta=1e-3)
        self.assertEqual(res.body_a, "part")
        self.assertEqual(res.body_b, "part")
        self.assertIsNotNone(res.face_a)
        self.assertIsNotNone(res.face_b)
        self.assertEqual(res.face_a.line, box_line)
        self.assertEqual(res.face_b.line, box_line)

        # 2. Assembly named body distance: Design.distance("a", "b")
        asm = datum.compile(BOLTED_ASM_SRC)
        d_asm = asm.distance("base_p", "top_p")
        self.assertAlmostEqual(d_asm.distance_mm, 0.0, delta=1e-3)
        self.assertEqual(d_asm.body_a, "base_p")
        self.assertEqual(d_asm.body_b, "top_p")

        # 3. Cross-design Python probe cylinder at X=25 (R=2 -> nearest X=23 => 3 mm from plate X=20)
        probe_line_holder: list[int] = []

        @part
        def probe_cyl():
            probe_line_holder.append(inspect.currentframe().f_lineno + 1)
            c = cylinder(4 * mm, 6 * mm)
            return move(c, 25 * mm, 5 * mm, 0 * mm)

        probe = probe_cyl()
        d_cross = datum.distance(plate, probe)
        self.assertAlmostEqual(d_cross.distance_mm, 3.0, delta=1e-3)
        self.assertIsNotNone(d_cross.face_a)
        self.assertIsNotNone(d_cross.face_b)
        self.assertEqual(d_cross.face_a.line, box_line)
        self.assertEqual(d_cross.face_b.line, probe_line_holder[0])
        self.assertTrue(d_cross.face_b.file.endswith("test_measurement_workbench.py"))

        # 4. FaceRef and list[FaceRef] vs 3D point and vs Body
        bore_faces = body.faces_from(line=bore_line)
        self.assertEqual(len(bore_faces), 1)
        bore_face = bore_faces[0]
        self.assertIsInstance(bore_face, FaceRef)
        self.assertEqual(bore_face.kind, "cylinder")

        # Point at bore axis (10, 5, 3) is exactly radius=2 mm from cylindrical face
        d_pt = datum.distance(bore_face, (10 * mm, 5 * mm, 3 * mm))
        self.assertAlmostEqual(d_pt.distance_mm, 2.0, delta=1e-3)
        self.assertEqual(d_pt.face_a.line, bore_line)
        self.assertIsNone(d_pt.face_b)

        # list[FaceRef] vs cross-design probe (bore X=10+2=12 to probe X=25-2=23 => 11 mm)
        d_list = datum.distance(bore_faces, probe)
        self.assertAlmostEqual(d_list.distance_mm, 11.0, delta=1e-3)
        self.assertEqual(d_list.face_a.line, bore_line)

    def test_overlap_volume_disjoint_overlapping_and_probe(self) -> None:
        plate, box_line, _ = self._plate_with_bore_datum()
        body = plate.body("part")

        # 1. Disjoint
        far = body.moved(dx=50 * mm)
        ov_none = datum.overlap_volume(body, far)
        self.assertIsInstance(ov_none, OverlapResult)
        self.assertFalse(ov_none.overlaps)
        self.assertFalse(bool(ov_none))
        self.assertAlmostEqual(ov_none.volume_mm3, 0.0, delta=1e-6)
        self.assertAlmostEqual(float(ov_none), 0.0, delta=1e-6)

        # 2. Exact analytical box overlap:
        # plate box X=[0..20], Y=[0..10], Z=[0..6]; probe box X=[18..22], Y=[3..7], Z=[1..5]
        # overlap is [18..20] x [3..7] x [1..5] => volume = 2 * 4 * 4 = 32 mm³, centroid=(19, 5, 3)
        probe_box = datum.compile("""
        fn main() {
            process fdm;
            let p = move(box(4mm, 4mm, 4mm), 18mm, 3mm, 1mm);
            emit p;
        }
        """)
        ov_box = datum.overlap_volume(plate, probe_box)
        self.assertTrue(ov_box.overlaps)
        self.assertTrue(bool(ov_box))
        self.assertAlmostEqual(ov_box.volume_mm3, 32.0, delta=1e-2)
        self.assertIsNotNone(ov_box.centroid_mm)
        self.assertAlmostEqual(ov_box.centroid_mm[0], 19.0, delta=1e-2)
        self.assertAlmostEqual(ov_box.centroid_mm[1], 5.0, delta=1e-2)
        self.assertAlmostEqual(ov_box.centroid_mm[2], 3.0, delta=1e-2)
        self.assertIsNotNone(ov_box.face_a)
        self.assertIsNotNone(ov_box.face_b)
        self.assertEqual(ov_box.face_a.line, box_line)

        # 3. Cross-design probe cylinder protruding 2 mm deep into top of plate (R=2 mm, depth=2 mm)
        @part
        def pin_probe():
            return move(cylinder(4 * mm, 10 * mm), 4 * mm, 5 * mm, 4 * mm)

        ov_pin = datum.overlap_volume(body, pin_probe())
        expected_pin_vol = math.pi * (2.0 ** 2) * 2.0
        self.assertTrue(ov_pin.overlaps)
        self.assertAlmostEqual(ov_pin.volume_mm3, expected_pin_vol, delta=0.2)

    def test_section_axis_aligned_plane_and_oblique(self) -> None:
        plate, box_line, bore_line = self._plate_with_bore_datum()

        # 1. z=3mm slices plate [20x10] minus circle R=2 => net area = 200 - 4*pi
        sec_z = datum.section(plate, z=3 * mm)
        self.assertIsInstance(sec_z, SectionResult)
        expected_area = 200.0 - math.pi * 4.0
        self.assertAlmostEqual(sec_z.total_area_mm2, expected_area, delta=0.25)
        self.assertEqual(len(sec_z.loops), 2)
        self.assertTrue(all(lp.closed for lp in sec_z.loops))

        # ArrayBuffer zero-copy interop via memoryview and NumPy
        for lp in sec_z.loops:
            mv = memoryview(lp.points_2d)
            try:
                self.assertEqual(mv.ndim, 2)
                self.assertEqual(mv.shape[1], 2)
                self.assertGreaterEqual(mv.shape[0], 4)
            finally:
                mv.release()
            if np is not None:
                arr2 = np.asarray(lp.points_2d)
                arr3 = np.asarray(lp.points_3d)
                self.assertEqual(arr2.dtype, np.float64)
                self.assertEqual(arr3.shape[1], 3)
                self.assertTrue(np.allclose(arr3[:, 2], 3.0, atol=1e-5))

        # Curve kinds & face_origin attribution
        kinds = {c.kind for c in sec_z.curves}
        self.assertIn("line", kinds)
        self.assertIn("circle", kinds)
        circles = [c for c in sec_z.curves if c.kind == "circle"]
        self.assertEqual(len(circles), 1)
        self.assertAlmostEqual(circles[0].radius_mm, 2.0, delta=1e-3)
        self.assertIsNotNone(circles[0].face_origin)
        self.assertEqual(circles[0].face_origin.line, bore_line)

        lines = [c for c in sec_z.curves if c.kind == "line"]
        self.assertEqual(len(lines), 4)
        self.assertTrue(all(c.face_origin is not None and c.face_origin.line == box_line for c in lines))

        # 2. plane="xy", offset=3*mm matches z=3*mm
        sec_xy = datum.section(plate, plane="xy", offset=3 * mm)
        self.assertAlmostEqual(sec_xy.total_area_mm2, sec_z.total_area_mm2, delta=1e-4)

        # 3. x=3mm (clear of the hole at X=10±2) -> exact 10 * 6 = 60 mm²
        sec_x = datum.section(plate, x=3.0)
        self.assertAlmostEqual(sec_x.total_area_mm2, 60.0, delta=0.1)

        # 4. y=1mm (clear of the hole at Y=5±2) -> exact 20 * 6 = 120 mm²
        sec_y = datum.section(plate, y=1.0)
        self.assertAlmostEqual(sec_y.total_area_mm2, 120.0, delta=0.1)

        # 5. Oblique plane (45 deg diagonal cut through a plain 10x10x10 cube):
        # Plane through (5, 5, 5) with normal (1, 0, 1): diagonal width = 10*sqrt(2), depth = 10 -> area = 100*sqrt(2)
        cube = datum.compile("fn main() { process fdm; emit box(10mm, 10mm, 10mm); }")
        sec_oblique = datum.section(cube, origin=(5 * mm, 5 * mm, 5 * mm), normal=(1, 0, 1))
        self.assertEqual(len(sec_oblique.loops), 1)
        self.assertTrue(sec_oblique.loops[0].closed)
        self.assertAlmostEqual(sec_oblique.total_area_mm2, 100.0 * math.sqrt(2.0), delta=0.5)

    def test_raycast_single_batch_numpy_and_all_hits(self) -> None:
        plate, box_line, _ = self._plate_with_bore_datum()

        # 1. Single ray hitting top face at Z=6 from Z=20 -> dist=14, normal=[0, 0, 1]
        hit = datum.raycast(plate, (3.0, 5.0, 20.0), (0.0, 0.0, -1.0))
        self.assertIsInstance(hit, RayHit)
        self.assertEqual(hit.ray_index, 0)
        self.assertAlmostEqual(hit.distance_mm, 14.0, delta=1e-3)
        self.assertAlmostEqual(float(hit), 14.0, delta=1e-3)
        self.assertEqual(hit.body, "part")
        self.assertAlmostEqual(hit.point_mm[2], 6.0, delta=1e-3)
        self.assertIsNotNone(hit.normal)
        self.assertAlmostEqual(hit.normal[2], 1.0, delta=1e-3)
        self.assertIsNotNone(hit.face_origin)
        self.assertEqual(hit.face_origin.line, box_line)

        # 2. Single ray with all_hits=True hits both top (14mm) and bottom (20mm)
        hits = datum.raycast(plate, (3.0, 5.0, 20.0), (0.0, 0.0, -1.0), all_hits=True)
        self.assertIsInstance(hits, list)
        self.assertEqual(len(hits), 2)
        self.assertAlmostEqual(hits[0].distance_mm, 14.0, delta=1e-3)
        self.assertAlmostEqual(hits[1].distance_mm, 20.0, delta=1e-3)
        self.assertAlmostEqual(hits[0].normal[2], 1.0, delta=1e-3)
        self.assertAlmostEqual(hits[1].normal[2], -1.0, delta=1e-3)

        # 3. Ray through the open bore at (10, 5, 20) misses completely!
        self.assertIsNone(datum.raycast(plate, (10.0, 5.0, 20.0), (0.0, 0.0, -1.0)))
        self.assertEqual(
            datum.raycast(plate, (10.0, 5.0, 20.0), (0.0, 0.0, -1.0), all_hits=True), []
        )

        # 4. Batch rays (list & NumPy array if available)
        origins_list = [
            (3.0, 5.0, 20.0),   # hits plate at 14 / 20
            (10.0, 5.0, 20.0),  # passes through bore -> miss
            (-5.0, 5.0, 3.0),   # hits -X face at 5 / 25 (and bore walls in between!)
        ]
        dirs_list = [
            (0.0, 0.0, -1.0),
            (0.0, 0.0, -1.0),
            (1.0, 0.0, 0.0),
        ]

        batch_nearest = datum.raycast(plate, origins_list, dirs_list, all_hits=False)
        self.assertEqual(len(batch_nearest), 3)
        self.assertIsNotNone(batch_nearest[0])
        self.assertAlmostEqual(batch_nearest[0].distance_mm, 14.0, delta=1e-3)
        self.assertIsNone(batch_nearest[1])
        self.assertIsNotNone(batch_nearest[2])
        self.assertAlmostEqual(batch_nearest[2].distance_mm, 5.0, delta=1e-3)
        self.assertAlmostEqual(batch_nearest[2].normal[0], -1.0, delta=1e-3)

        batch_all = datum.raycast(plate, origins_list, dirs_list, all_hits=True)
        self.assertEqual(len(batch_all[0]), 2)
        self.assertEqual(len(batch_all[1]), 0)
        # Ray 2 enters at X=0 (d=5), exits into bore at X=8 (d=13), re-enters at X=12 (d=17), exits at X=20 (d=25)
        self.assertEqual(len(batch_all[2]), 4)
        self.assertAlmostEqual(batch_all[2][0].distance_mm, 5.0, delta=1e-2)
        self.assertAlmostEqual(batch_all[2][1].distance_mm, 13.0, delta=1e-2)
        self.assertAlmostEqual(batch_all[2][2].distance_mm, 17.0, delta=1e-2)
        self.assertAlmostEqual(batch_all[2][3].distance_mm, 25.0, delta=1e-2)

        if np is not None:
            np_o = np.array(origins_list, dtype=np.float64)
            np_d = np.array(dirs_list, dtype=np.float64)
            np_nearest = datum.raycast(plate, np_o, np_d, all_hits=False)
            self.assertEqual(len(np_nearest), 3)
            self.assertAlmostEqual(np_nearest[0].distance_mm, 14.0, delta=1e-3)
            self.assertIsNone(np_nearest[1])
            self.assertAlmostEqual(np_nearest[2].distance_mm, 5.0, delta=1e-3)

    def test_raycast_numpy_dtypes_and_strided_arrays(self) -> None:
        if np is None:
            self.skipTest("NumPy not available")

        plate, _, _ = self._plate_with_bore_datum()
        origins_pos = [[3, 5, 20], [10, 5, 20], [17, 5, 20]]
        dirs_down = np.tile([0, 0, -1], (3, 1))  # int64 (3, 3)

        # Signed & floating dtypes (can represent negative direction -1)
        for dtype in (np.int64, np.int32, np.int16, np.int8, np.float32, np.float64):
            o_arr = np.array(origins_pos, dtype=dtype)
            d_arr = dirs_down.astype(dtype)
            hits = datum.raycast(plate, o_arr, d_arr, mode="mesh")
            self.assertEqual(len(hits), 3, f"dtype={dtype}")
            self.assertIsNotNone(hits[0], f"dtype={dtype}")
            self.assertAlmostEqual(hits[0].distance_mm, 14.0, delta=1e-3)
            self.assertIsNone(hits[1], f"dtype={dtype}")
            self.assertIsNotNone(hits[2], f"dtype={dtype}")
            self.assertAlmostEqual(hits[2].distance_mm, 14.0, delta=1e-3)

        # Unsigned integer dtypes for non-negative origins + positive +Z direction from below
        origins_below = [[3, 5, 0], [10, 5, 0], [17, 5, 0]]
        dirs_up = [[0, 0, 1], [0, 0, 1], [0, 0, 1]]
        for dtype in (np.uint64, np.uint32, np.uint16, np.uint8):
            o_arr = np.array(origins_below, dtype=dtype)
            d_arr = np.array(dirs_up, dtype=dtype)
            hits = datum.raycast(plate, o_arr, d_arr, mode="mesh")
            self.assertEqual(len(hits), 3, f"dtype={dtype}")
            self.assertIsNotNone(hits[0], f"dtype={dtype}")
            self.assertAlmostEqual(hits[0].distance_mm, 0.0, delta=1e-3)
            self.assertIsNone(hits[1], f"dtype={dtype}")
            self.assertIsNotNone(hits[2], f"dtype={dtype}")

        # Non-contiguous / strided NumPy views:
        # 1. Row-strided slice (::2)
        padded = np.array(
            [
                [3, 5, 20],
                [99, 99, 99],
                [10, 5, 20],
                [99, 99, 99],
                [17, 5, 20],
                [99, 99, 99],
            ],
            dtype=np.int64,
        )
        strided_o = padded[::2]
        self.assertFalse(strided_o.flags.c_contiguous)
        hits_strided = datum.raycast(plate, strided_o, dirs_down, mode="mesh")
        self.assertEqual([h is not None for h in hits_strided], [True, False, True])
        self.assertAlmostEqual(hits_strided[0].distance_mm, 14.0, delta=1e-3)

        # 2. Transposed / Fortran-contiguous (N, 3) array
        f_o = np.asfortranarray(np.array(origins_pos, dtype=np.float64))
        t_d = np.array([[0, 0, 0], [0, 0, 0], [-1, -1, -1]], dtype=np.int32).T
        self.assertFalse(f_o.flags.c_contiguous)
        self.assertFalse(t_d.flags.c_contiguous)
        hits_ft = datum.raycast(plate, f_o, t_d, mode="mesh")
        self.assertEqual([h is not None for h in hits_ft], [True, False, True])
        self.assertAlmostEqual(hits_ft[0].distance_mm, 14.0, delta=1e-3)

        # 3. Negative column stride ([:, ::-1])
        rev_o = np.array([[20, 5, 3], [20, 5, 10], [20, 5, 17]], dtype=np.int64)[:, ::-1]
        rev_d = np.array([[-1, 0, 0], [-1, 0, 0], [-1, 0, 0]], dtype=np.int64)[:, ::-1]
        hits_rev = datum.raycast(plate, rev_o, rev_d, mode="mesh")
        self.assertEqual([h is not None for h in hits_rev], [True, False, True])
        self.assertAlmostEqual(hits_rev[0].distance_mm, 14.0, delta=1e-3)

        # 4. Zero-stride broadcast_to view + float16 (iterable fallback)
        bcast_d = np.broadcast_to(np.array([0, 0, -1], dtype=np.int64), (3, 3))
        f16_o = np.array(origins_pos, dtype=np.float16)
        hits_f16 = datum.raycast(plate, f16_o, bcast_d, mode="mesh")
        self.assertEqual([h is not None for h in hits_f16], [True, False, True])
        self.assertAlmostEqual(hits_f16[0].distance_mm, 14.0, delta=1e-2)

    def test_raycast_broadcasting(self) -> None:
        plate, _, _ = self._plate_with_bore_datum()

        # 1. (N, 3) origins + (3,) single dir -> batch of N
        origins = [(3.0, 5.0, 20.0), (10.0, 5.0, 20.0), (17.0, 5.0, 20.0)]
        hits_bdir = datum.raycast(plate, origins, (0, 0, -1), mode="mesh")
        self.assertIsInstance(hits_bdir, list)
        self.assertEqual([h is not None for h in hits_bdir], [True, False, True])
        self.assertAlmostEqual(hits_bdir[0].distance_mm, 14.0, delta=1e-3)

        # 2. (3,) single origin + (N, 3) dirs -> batch of N (from center of bore radially)
        dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, 0, 1)]
        hits_borig = datum.raycast(plate, (10.0, 5.0, 3.0), dirs, mode="mesh")
        self.assertIsInstance(hits_borig, list)
        self.assertEqual([h is not None for h in hits_borig], [True, True, True, False])
        for i in range(3):
            self.assertAlmostEqual(hits_borig[i].distance_mm, 2.0, delta=0.06)

        # 3. (1, 3) + (N, 3) and (N, 3) + (1, 3)
        hits_1n = datum.raycast(plate, [(10.0, 5.0, 3.0)], dirs, mode="mesh")
        self.assertEqual([h is not None for h in hits_1n], [True, True, True, False])
        hits_n1 = datum.raycast(plate, origins, [(0, 0, -1)], mode="mesh")
        self.assertEqual([h is not None for h in hits_n1], [True, False, True])

        # 4. (0, 3) + (3,) and (3,) + (0, 3) -> empty batch []
        self.assertEqual(datum.raycast(plate, [], (0, 0, -1), mode="mesh"), [])
        self.assertEqual(datum.raycast(plate, (3.0, 5.0, 20.0), [], mode="mesh"), [])
        self.assertEqual(datum.raycast(plate, [], (0, 0, -1), all_hits=True, mode="mesh"), [])

        if np is not None:
            empty = np.empty((0, 3), dtype=np.float64)
            self.assertEqual(
                datum.raycast(plate, empty, np.array([0, 0, -1], dtype=np.int64), mode="mesh"),
                [],
            )
            self.assertEqual(
                datum.raycast(plate, np.array([3, 5, 20], dtype=np.int64), empty, mode="mesh"),
                [],
            )
            hits_np_b = datum.raycast(
                plate,
                np.array(origins, dtype=np.float64),
                np.array([0, 0, -1], dtype=np.int64),
                mode="exact",
            )
            self.assertEqual([h is not None for h in hits_np_b], [True, False, True])

        # 5. Mismatched lengths (N != M, neither 1) -> ValueError
        with self.assertRaises(ValueError):
            datum.raycast(plate, origins[:2], dirs[:3], mode="mesh")

        # 6. Single (3,) + (3,) preserves scalar return shape
        single = datum.raycast(plate, (3.0, 5.0, 20.0), (0, 0, -1), mode="mesh")
        self.assertIsInstance(single, RayHit)
        single_all = datum.raycast(plate, (3.0, 5.0, 20.0), (0, 0, -1), all_hits=True, mode="mesh")
        self.assertIsInstance(single_all, list)
        self.assertEqual(len(single_all), 2)

    def test_raycast_mesh_vs_exact_modes_lazy_origins_and_targets(self) -> None:
        plate, box_line, bore_line = self._plate_with_bore_datum()

        origins = [
            (3.0, 5.0, 20.0),   # top + bottom planar faces
            (10.0, 5.0, 20.0),  # through open bore -> miss
            (10.0, 5.0, 3.0),   # bore cylinder wall + outer +X face
            (-5.0, 5.0, 3.0),   # 4 hits across block & bore
        ]
        dirs = [
            (0.0, 0.0, -1.0),
            (0.0, 0.0, -1.0),
            (1.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
        ]

        exact_all = datum.raycast(plate, origins, dirs, all_hits=True, mode="exact")
        mesh_all = datum.raycast(plate, origins, dirs, all_hits=True, mode="mesh", deflection=0.05)

        self.assertEqual(len(exact_all), len(mesh_all))
        for i in range(len(origins)):
            self.assertEqual(len(exact_all[i]), len(mesh_all[i]), f"ray {i} hit count mismatch")
            for eh, mh in zip(exact_all[i], mesh_all[i]):
                self.assertEqual(eh.ray_index, mh.ray_index)
                self.assertEqual(eh.body, mh.body)
                self.assertEqual(eh.face_index, mh.face_index)
                self.assertAlmostEqual(eh.distance_mm, mh.distance_mm, delta=0.06)
                self.assertIsNotNone(eh.normal)
                self.assertIsNotNone(mh.normal)
                for k in range(3):
                    self.assertAlmostEqual(eh.normal[k], mh.normal[k], delta=1e-2)

        # Lazy face_origin: repr() must NOT trigger resolution; reading .face_origin resolves it.
        bore_hit_mesh = mesh_all[2][0]
        self.assertNotIn("<datum>", repr(bore_hit_mesh))
        fo_mesh = bore_hit_mesh.face_origin
        self.assertIsNotNone(fo_mesh)
        self.assertEqual(fo_mesh.line, bore_line)
        self.assertIn(f":{bore_line}", repr(bore_hit_mesh))

        top_hit_exact = exact_all[0][0]
        self.assertNotIn("<datum>", repr(top_hit_exact))
        fo_exact = top_hit_exact.face_origin
        self.assertIsNotNone(fo_exact)
        self.assertEqual(fo_exact.line, box_line)
        self.assertIn(f":{box_line}", repr(top_hit_exact))

        # Eager with_origins=True resolves immediately for both exact and mesh modes.
        for mode in ("exact", "mesh"):
            eager_hit = plate.raycast(
                (10.0, 5.0, 3.0), (1.0, 0.0, 0.0), mode=mode, with_origins=True
            )
            self.assertIsNotNone(eager_hit)
            self.assertIn(f":{bore_line}", repr(eager_hit))
            self.assertEqual(eager_hit.face_origin.line, bore_line)

        # max_distance clipping works identically in both modes
        for mode in ("exact", "mesh"):
            clipped = plate.raycast(
                (10.0, 5.0, 3.0), (1.0, 0.0, 0.0), max_distance=5.0, all_hits=True, mode=mode
            )
            self.assertEqual(len(clipped), 1)
            self.assertAlmostEqual(clipped[0].distance_mm, 2.0, delta=0.06)

        # Body.raycast and HistoryNode.raycast accept mode, with_origins, deflection
        body = plate.bodies()[0]
        bh = body.raycast((3.0, 5.0, 20.0), (0, 0, -1), mode="mesh", deflection=0.05)
        self.assertIsNotNone(bh)
        self.assertAlmostEqual(bh.distance_mm, 14.0, delta=1e-3)

        box_node = plate.history.by_kind("box")[0]
        nh = box_node.raycast((10.0, 5.0, 20.0), (0, 0, -1), mode="mesh", with_origins=True)
        # Before the bore cut, (10, 5, 20) hits the solid box at Z=6 (dist=14)!
        self.assertIsNotNone(nh)
        self.assertAlmostEqual(nh.distance_mm, 14.0, delta=1e-3)
        self.assertIsNotNone(nh.face_origin)

        # Invalid mode or deflection raises ValueError
        with self.assertRaises(ValueError):
            datum.raycast(plate, (3.0, 5.0, 20.0), (0, 0, -1), mode="invalid")
        with self.assertRaises(ValueError):
            datum.raycast(plate, (3.0, 5.0, 20.0), (0, 0, -1), mode="mesh", deflection=0.0)
        with self.assertRaises(ValueError):
            datum.raycast(plate, (3.0, 5.0, 20.0), (0, 0, -1), mode="mesh", deflection=-0.1)

    def test_raycast_mesh_10000_rays_performance(self) -> None:
        asm = datum.compile(BOLTED_ASM_SRC)
        # 100x100 = 10,000 rays over the 36x24mm bolted multi-part assembly (with 2 through-holes)
        if np is not None:
            xs = np.linspace(-2.0, 38.0, 100)
            ys = np.linspace(-2.0, 26.0, 100)
            gx, gy = np.meshgrid(xs, ys)
            origins = np.column_stack([gx.ravel(), gy.ravel(), np.full(10_000, 30.0)])
            dirs = np.tile([0, 0, -1], (10_000, 1))  # int64 (10000, 3)
        else:
            origins = [
                (-2.0 + 40.0 * (i / 99.0), -2.0 + 28.0 * (j / 99.0), 30.0)
                for j in range(100)
                for i in range(100)
            ]
            dirs = (0.0, 0.0, -1.0)

        # First call (builds and caches meshes + BVHs)
        t0 = time.perf_counter()
        hits = asm.raycast(origins, dirs, include_hardware=True, mode="mesh")
        elapsed_cold = time.perf_counter() - t0

        # Second call (reuses cached BVHs; also tests broadcasting (N, 3) + (3,))
        t1 = time.perf_counter()
        hits_cached = asm.raycast(origins, (0, 0, -1), include_hardware=True, mode="mesh")
        elapsed_cached = time.perf_counter() - t1

        self.assertEqual(len(hits), 10_000)
        self.assertEqual(len(hits_cached), 10_000)
        hit_count = sum(1 for h in hits if h is not None)
        self.assertGreater(hit_count, 5_000)
        self.assertLess(hit_count, 9_500)  # rays outside the 36x24 plate miss
        self.assertEqual(hit_count, sum(1 for h in hits_cached if h is not None))
        # Spot-check that both fabricated bodies and hardware are hit across the sweep
        hit_bodies = {h.body for h in hits if h is not None}
        self.assertGreaterEqual(len(hit_bodies), 2)
        self.assertLess(
            elapsed_cold,
            2.0,
            f"10,000-ray cold mesh raycast took {elapsed_cold:.3f}s",
        )
        self.assertLess(
            elapsed_cached,
            1.0,
            f"10,000-ray cached mesh raycast took {elapsed_cached:.3f}s (expected < 1.0s)",
        )


class TestStructuredAssemblyChecks(unittest.TestCase):
    """Composable structured assembly checks on passing and deliberately failing assemblies."""

    def test_passing_gripper_and_bolted_assembly_subreports(self) -> None:
        # 1. Passing bolted assembly
        asm = datum.compile(BOLTED_ASM_SRC)
        col = asm.check_collisions()
        ret = asm.check_retention()
        ins = asm.check_insertion()
        acc_in_order = asm.check_accessibility(in_order=True)
        acc_final = asm.check_accessibility(in_order=False)
        mot = asm.check_motion()

        self.assertIsInstance(col, CollisionCheckReport)
        self.assertTrue(col.passed and bool(col))
        self.assertFalse(col.has_collision)
        self.assertEqual(col.failed_pairs, [])
        self.assertGreaterEqual(len(col.pairs), 1)

        self.assertIsInstance(ret, RetentionCheckReport)
        self.assertTrue(ret.passed and bool(ret))
        self.assertEqual(ret.disconnected, [])
        self.assertEqual(ret.loose, [])

        self.assertIsInstance(ins, InsertionCheckReport)
        self.assertTrue(ins.passed and bool(ins))
        self.assertEqual(ins.outcome, "ORDERED")
        self.assertEqual(ins.blocked, [])
        self.assertEqual(len(ins.order), 2)
        self.assertEqual(len(ins.steps), 2)

        self.assertIsInstance(acc_in_order, AccessibilityCheckReport)
        self.assertTrue(acc_in_order.passed and bool(acc_in_order))
        self.assertFalse(acc_in_order.has_obstruction)
        self.assertGreaterEqual(len(acc_in_order.fasteners), 1)
        self.assertTrue(all(f.reachable and f.blocker is None for f in acc_in_order.fasteners))
        self.assertTrue(acc_final.passed)

        self.assertIsInstance(mot, MotionCheckReport)
        self.assertTrue(mot.passed and bool(mot))

        # check_assembly() preserves legacy fields AND populates all 5 sub-reports
        full = asm.check_assembly()
        self.assertTrue(full.passed, full.rendered)
        self.assertIsNotNone(full.collisions_report)
        self.assertIsNotNone(full.retention_report)
        self.assertIsNotNone(full.insertion_report)
        self.assertIsNotNone(full.accessibility_report)
        self.assertIsNotNone(full.motion_report)
        self.assertEqual(full.insertion_order, full.insertion_report.order)
        self.assertEqual(full.collisions_failed, len(full.collisions_report.failed_pairs))

        # 2. Gripper mechanism with active motion sweeps & gaps
        mod = datum.import_datum(GRIPPER_DATUM)
        g = mod.gripper(mod.adapter(), opening=30 * mm)
        g_mot = g.check_motion()
        self.assertTrue(g_mot.passed, g_mot.rendered)
        self.assertEqual(g_mot.status, "PASS")
        self.assertGreaterEqual(len(g_mot.sweeps), 1)
        for sw in g_mot.sweeps:
            self.assertEqual(sw.colliding_pairs, [])
            self.assertGreater(sw.samples, 0)
            self.assertGreater(sw.hi, sw.lo)
        self.assertTrue(any(len(sw.gaps) > 0 for sw in g_mot.sweeps))

    def test_failing_colliding_loose_and_obstructed_assemblies(self) -> None:
        # 1. Colliding assembly: top block penetrates base block by 3 mm => 20 * 20 * 3 = 1200 mm³
        F = Signature("Seat", d=4 * mm)
        mark = lambda z: move(cylinder(1 * mm, 1 * mm), 10 * mm, 10 * mm, z)

        @assembly
        def colliding_asm():
            base = box(20 * mm, 20 * mm, 10 * mm)
            top = box(20 * mm, 20 * mm, 6 * mm)
            glue(
                provide(base, "top", F, mark(7 * mm)),
                provide(top, "bot", F, mark(0 * mm)),
            )
            return assembly(base=base, top=top)

        c_design = colliding_asm()
        col = c_design.check_collisions()
        self.assertFalse(col.passed)
        self.assertFalse(bool(col))
        self.assertTrue(col.has_collision)
        self.assertEqual(len(col.failed_pairs), 1)
        fp = col.failed_pairs[0]
        self.assertEqual({fp.part_a, fp.part_b}, {"base", "top"})
        self.assertEqual(fp.status, "FAIL")
        self.assertIsNotNone(fp.overlap_mm3)
        self.assertAlmostEqual(fp.overlap_mm3, 1200.0, delta=2.0)

        # 2. Disconnected AND under-constrained (single-bolt spin) retention checks
        @assembly
        def loose_asm():
            base = box(20 * mm, 20 * mm, 10 * mm)
            floater = move(box(10 * mm, 10 * mm, 10 * mm), dx=40 * mm)
            return assembly(base=base, floater=floater)

        ret = loose_asm().check_retention()
        self.assertFalse(ret.passed)
        self.assertIn("floater", ret.disconnected)

        single_bolt_src = """
        struct BoltSite { d: Length }
        fn main() {
            process fdm;
            let base = box(30mm, 30mm, 8mm);
            let top = box(30mm, 30mm, 4mm);
            let hb = move(cylinder(3.4mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
            let ht = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
            let base_p = cut(base, hb);
            let top_p = cut(top, ht);
            let mb = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
            let mt = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
            let s = BoltSite { d: 3.4mm };
            bolt(provide(base_p.top, s, mb), provide(top_p.bot, s, mt), cap_screw(M3, 10));
            emit assembly(base_p, top_p);
        }
        """
        ret_spin = datum.compile(single_bolt_src).check_retention()
        self.assertFalse(ret_spin.passed)
        self.assertEqual(len(ret_spin.loose), 1)
        self.assertEqual(ret_spin.loose[0].name, "top_p")
        self.assertIn("Rz", ret_spin.loose[0].free_dofs)

        # 3. Covered bolt: bolt head on top_p is covered by lid glued above it.
        # in_order=False checks final assembled state -> obstructed by `lid`!
        # in_order=True solves mounting order (base_p -> top_p + bolt -> lid) -> reachable!
        covered_bolt_src = """
        struct BoltSite { d: Length }
        struct CoverSite { d: Length }
        fn main() {
            process fdm;
            let base = box(30mm, 30mm, 8mm);
            let top = box(30mm, 30mm, 4mm);
            let lid = box(30mm, 30mm, 4mm);
            let hb = move(cylinder(3.4mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
            let ht = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
            let base_p = cut(base, hb);
            let top_p = cut(top, ht);
            let mb = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
            let mt = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
            let s = BoltSite { d: 3.4mm };
            bolt(provide(base_p.top, s, mb), provide(top_p.bot, s, mt), cap_screw(M3, 10));
            let c = CoverSite { d: 2mm };
            let mc_t = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 8mm);
            let mc_l = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm);
            glue(provide(top_p.top, c, mc_t), provide(lid.bot, c, mc_l));
            emit assembly(base_p, top_p, lid);
        }
        """
        cov_asm = datum.compile(covered_bolt_src)
        acc_final = cov_asm.check_accessibility(in_order=False)
        self.assertFalse(acc_final.passed)
        self.assertTrue(acc_final.has_obstruction)
        self.assertEqual(len(acc_final.fasteners), 1)
        self.assertFalse(acc_final.fasteners[0].reachable)
        self.assertEqual(acc_final.fasteners[0].blocker, "lid")

        acc_ordered = cov_asm.check_accessibility(in_order=True)
        self.assertTrue(acc_ordered.passed, acc_ordered.rendered)
        self.assertFalse(acc_ordered.has_obstruction)


class TestConcurrencyAndGilRelease(unittest.TestCase):
    """Multi-threaded sweeps and shared-Design queries via ThreadPoolExecutor."""

    def test_parallel_gripper_sweep_matches_serial(self) -> None:
        mod = datum.import_datum(GRIPPER_DATUM)
        openings = [10.0, 20.0, 30.0, 40.0]

        def eval_pose(op_mm: float) -> tuple[float, bool, float, float]:
            g = mod.gripper(mod.adapter(), opening=op_mm * mm)
            col = g.check_collisions()
            meas = g.measure()
            sec = datum.section(g, z=5.0)
            return (op_mm, col.passed, round(meas.volume_mm3, 2), round(sec.total_area_mm2, 2))

        serial = [eval_pose(v) for v in openings]
        with ThreadPoolExecutor(max_workers=4) as pool:
            parallel = list(pool.map(eval_pose, openings))

        self.assertEqual(parallel, serial)
        self.assertTrue(all(row[1] for row in parallel))

    def test_concurrent_queries_on_single_shared_design(self) -> None:
        d = datum.compile(BOLTED_ASM_SRC)

        def worker(i: int) -> tuple[float, float, bool]:
            dist = d.distance("base_p", "top_p").distance_mm
            sec = d.section(z=4.0 + 0.5 * i).total_area_mm2
            pr = d.printability().watertight
            return (round(dist, 4), round(sec, 2), pr)

        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(worker, range(8)))

        self.assertEqual(len(results), 8)
        for dist, area, wt in results:
            self.assertAlmostEqual(dist, 0.0, delta=1e-3)
            self.assertGreater(area, 800.0)
            self.assertTrue(wt)


class TestPrintabilityAndOverhangs(unittest.TestCase):
    """Watertightness, bed contact, connected components, and overhang file:line attribution."""

    def test_plain_box_printability(self) -> None:
        @part
        def simple_box():
            return box(20 * mm, 10 * mm, 8 * mm)

        d = simple_box()
        pr = d.printability()
        self.assertIsInstance(pr, PrintabilityReport)
        self.assertTrue(pr.watertight)
        self.assertTrue(pr.manifold)
        self.assertEqual(pr.open_shells, 0)
        self.assertEqual(pr.loose_faces, 0)
        self.assertEqual(pr.free_edges, 0)
        self.assertEqual(pr.unbalanced_edges, 0)
        self.assertEqual(pr.self_intersections, 0)
        self.assertEqual(pr.components, 1)
        self.assertEqual(pr.solids, 1)
        self.assertAlmostEqual(pr.bed_z_mm, 0.0, delta=1e-4)
        self.assertAlmostEqual(pr.bed_contact_mm2, 200.0, delta=1e-2)
        self.assertAlmostEqual(pr.overhang_area_mm2, 0.0, delta=1e-4)
        self.assertEqual(pr.overhangs, [])
        self.assertEqual(d.overhangs(), [])

    def test_horizontal_shelf_overhang_python_and_datum_attribution(self) -> None:
        # 1. Python @part with a 90-deg horizontal shelf overhanging 10x10 mm at Z=10 mm
        shelf_line_holder: list[int] = []

        @part
        def l_bracket():
            pillar = box(10 * mm, 10 * mm, 15 * mm)
            shelf_line_holder.append(inspect.currentframe().f_lineno + 1)
            shelf = box(20 * mm, 10 * mm, 5 * mm)
            return fuse(pillar, move(shelf, dz=10 * mm))

        d_py = l_bracket()
        pr_py = d_py.printability(max_overhang_deg=45.0)
        self.assertTrue(pr_py.watertight)
        self.assertTrue(pr_py.manifold)
        self.assertAlmostEqual(pr_py.bed_contact_mm2, 100.0, delta=0.5)
        self.assertAlmostEqual(pr_py.overhang_area_mm2, 100.0, delta=1.0)
        self.assertGreaterEqual(pr_py.worst_overhang_deg, 89.0)
        self.assertEqual(len(pr_py.overhangs), 1)
        ov = pr_py.overhangs[0]
        self.assertIsInstance(ov, OverhangRegion)
        self.assertAlmostEqual(ov.height_above_bed_mm, 10.0, delta=0.1)
        self.assertIsNotNone(ov.face_origin)
        self.assertEqual(ov.face_origin.line, shelf_line_holder[0])
        self.assertTrue(ov.face_origin.file.endswith("test_measurement_workbench.py"))

        # 2. Native .datum part with exact line attribution
        src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let stem = box(10mm, 10mm, 15mm);",
                "    let ledge = move(box(20mm, 10mm, 5mm), 0mm, 0mm, 10mm);",
                "    emit fuse(stem, ledge);",
                "}",
            ]
        )
        d_dt = datum.compile(src)
        ovs = d_dt.overhangs(max_angle=45.0)
        self.assertEqual(len(ovs), 1)
        self.assertAlmostEqual(ovs[0].area_mm2, 100.0, delta=1.0)
        self.assertGreaterEqual(ovs[0].max_angle_deg, 89.0)
        self.assertIsNotNone(ovs[0].face_origin)
        self.assertEqual(ovs[0].face_origin.line, 4)

    def test_cone_overhang_threshold_and_disjoint_components(self) -> None:
        # Inverted frustum: base D=10 (R=5) at Z=0, top D=10 + 2*10*tan(60°) at Z=10 => 60° from vertical
        top_d = 10.0 + 2.0 * 10.0 * math.tan(math.radians(60.0))

        @part
        def flared_cone():
            return cone(10 * mm, top_d * mm, 10 * mm)

        dc = flared_cone()
        pr45 = dc.printability(max_overhang_deg=45.0)
        self.assertGreater(pr45.overhang_area_mm2, 10.0)
        self.assertAlmostEqual(pr45.worst_overhang_deg, 60.0, delta=2.0)

        # Relaxing threshold to 70 deg clears the 60 deg overhang
        pr70 = dc.printability(max_overhang_deg=70.0)
        self.assertEqual(pr70.overhangs, [])
        self.assertAlmostEqual(pr70.overhang_area_mm2, 0.0, delta=1e-4)

        # Two disjoint boxes in one compound => components == 2
        @part
        def two_islands():
            a = box(10 * mm, 10 * mm, 5 * mm)
            b = move(box(10 * mm, 10 * mm, 5 * mm), dx=30 * mm)
            return union(a, b)

        pr_two = two_islands().printability()
        self.assertEqual(pr_two.components, 2)
        self.assertAlmostEqual(pr_two.bed_contact_mm2, 200.0, delta=0.5)

    def test_per_part_print_up_and_bed_adhesion_stability(self) -> None:
        # 1. Tall slender knob (8x8 mm = 64 mm² contact, 26.5 mm tall => stability_ratio = 3.31 > 2.5)
        #    matches PrusaSlicer's "Low bed adhesion" warning automatically.
        knob_src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let knob = box(8mm, 8mm, 26.5mm);",
                "    knob.material = pla;",
                "    emit knob;",
                "}",
            ]
        )
        d_knob = datum.compile(knob_src)
        pr_knob = d_knob.printability()
        self.assertTrue(pr_knob.watertight)
        self.assertAlmostEqual(pr_knob.bed_contact_mm2, 64.0, delta=0.5)
        self.assertAlmostEqual(pr_knob.height_mm, 26.5, delta=0.1)
        self.assertGreater(pr_knob.stability_ratio, 3.2)
        self.assertTrue(pr_knob.cg_over_footprint)
        self.assertTrue(pr_knob.low_bed_adhesion)
        self.assertTrue(any("low bed adhesion" in w for w in pr_knob.warnings))
        self.assertEqual(len(pr_knob.parts), 1)
        self.assertIsInstance(pr_knob.parts[0], PartPrintability)
        self.assertTrue(pr_knob.parts[0].low_bed_adhesion)

        # Relaxing max_stability_ratio clears the slenderness warning
        pr_relaxed = d_knob.printability(max_stability_ratio=4.0)
        self.assertFalse(pr_relaxed.low_bed_adhesion)

        # 2. Cantilevered L-part whose CG falls outside its base footprint => cg_over_footprint=False
        tip_src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let foot = box(4mm, 10mm, 6mm);",
                "    let beam = move(box(40mm, 10mm, 6mm), 0mm, 0mm, 6mm);",
                "    let tipper = fuse(foot, beam);",
                "    tipper.material = pla;",
                "    emit tipper;",
                "}",
            ]
        )
        pr_tip = datum.compile(tip_src).printability()
        self.assertFalse(pr_tip.cg_over_footprint)
        self.assertTrue(pr_tip.low_bed_adhesion)
        self.assertTrue(any("footprint" in w for w in pr_tip.warnings))

        # 3. Multi-part assembly where each part has its OWN `print_up` orientation
        #    (e.g. `base` prints on (0, 1, 0), `lid` sits stacked on top in assembly Z=[10..15]
        #    and prints flat in its own +Z frame — neither part should show phantom overhangs!).
        asm_up_src = "\n".join(
            [
                "struct MountFace { w: Length }",
                "fn main() {",
                "    process fdm;",
                "    let stem = box(10mm, 10mm, 20mm);",
                "    let flange = move(box(10mm, 25mm, 5mm), 0mm, 0mm, 15mm);",
                "    let base = fuse(stem, flange);",
                "    base.material = pla;",
                "    base.print_up = (0, 1, 0);",
                "    let lid = box(12mm, 12mm, 4mm);",
                "    lid.material = pla;",
                "    let m_base = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 20mm);",
                "    let m_lid = move(cylinder(1mm, 1mm, datum_z()), 6mm, 6mm, 0mm);",
                "    let s = MountFace { w: 10mm };",
                "    glue(provide(base.top, s, m_base), provide(lid.bot, s, m_lid));",
                "    emit assembly(base, lid);",
                "}",
            ]
        )
        d_asm = datum.compile(asm_up_src)
        self.assertTrue(d_asm.check().accepted, d_asm.check().rendered)
        base_body = d_asm.body("base")
        self.assertAlmostEqual(base_body.print_up[1], 1.0, delta=1e-6)
        pr_asm = d_asm.printability()
        self.assertEqual(len(pr_asm.parts), 2)
        by_name = {p.body: p for p in pr_asm.parts}
        self.assertAlmostEqual(by_name["base"].print_up[1], 1.0, delta=1e-6)
        self.assertAlmostEqual(by_name["lid"].print_up[2], 1.0, delta=1e-6)
        # lid prints flat on its own build plate (12x12 = 144 mm² contact, zero overhangs)
        self.assertAlmostEqual(by_name["lid"].bed_contact_mm2, 144.0, delta=0.5)
        self.assertEqual(by_name["lid"].overhangs, [])
        # base prints along (0, 1, 0): flange sits at Y=[0..25], Z=[15..20], stem at Y=[0..10], Z=[0..20]
        # => Y=0 bottom face has area 10*20 = 200 mm² and zero overhangs!
        self.assertAlmostEqual(by_name["base"].bed_contact_mm2, 200.0, delta=1.0)
        self.assertEqual(by_name["base"].overhangs, [])
        self.assertEqual(pr_asm.overhangs, [])
        self.assertFalse(pr_asm.low_bed_adhesion)

        # Body.rotated() rotates `print_up` consistently
        rot_base = base_body.rotated((0, 0, 1), 90 * deg)
        self.assertAlmostEqual(rot_base.print_up[0], -1.0, delta=1e-6)
        self.assertAlmostEqual(rot_base.print_up[1], 0.0, delta=1e-6)


class TestDesignHistoryAndWallThickness(unittest.TestCase):
    """Design history DAG, lazy intermediate measurement, no-op detection, and wall-thickness check."""

    def test_datum_history_noop_and_wall_thickness(self) -> None:
        src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let block = box(20mm, 10mm, 6mm);",
                "    let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);",
                "    let drilled = cut(block, bore);",
                "    let miss = move(cylinder(2mm, 6mm, datum_z()), 90mm, 90mm, 0mm);",
                "    let final_part = cut_opt(drilled, miss);",
                "    final_part.material = pla;",
                "    emit final_part;",
                "}",
            ]
        )
        d = datum.compile(src)
        hist = d.history
        self.assertIsInstance(hist, DesignHistory)
        self.assertGreater(len(hist), 0)
        self.assertIn("DesignHistory:", hist.summary())

        body = d.body("final_part")
        bhist = body.history
        self.assertEqual(len(bhist), len(hist))

        # Filtering & indexing
        cuts = bhist.cuts()
        self.assertEqual(len(cuts), 2)
        self.assertEqual(len(bhist.booleans()), 2)
        cut_node = bhist.filter(kind="cut").nodes[0]
        noop_node = bhist.filter(kind="cut_opt").nodes[0]
        self.assertIsInstance(cut_node, HistoryNode)
        self.assertEqual(bhist.by_id(cut_node.id).id, cut_node.id)
        self.assertEqual(cut_node.line, 5)
        self.assertTrue(any(n.id == cut_node.id for n in bhist.at_line(5)))

        # Lazy intermediate measurement on blank before cut: exact 20*10*6 = 1200 mm³
        outer_node = cut_node.inputs[0]
        self.assertEqual(outer_node.kind, "box")
        self.assertEqual(outer_node.line, 3)
        self.assertEqual(outer_node.params["width_mm"], 20.0)
        self.assertEqual(outer_node.params["depth_mm"], 10.0)
        self.assertEqual(outer_node.params["height_mm"], 6.0)
        self.assertAlmostEqual(outer_node.measure().volume_mm3, 1200.0, delta=1e-2)
        self.assertGreater(outer_node.mesh(0.1).num_triangles, 0)

        # Real cut vs silent no-op cut_opt
        real_delta = cut_node.volume_delta()
        self.assertIsNotNone(real_delta)
        self.assertAlmostEqual(real_delta, -math.pi * 4.0 * 6.0, delta=0.5)
        self.assertFalse(cut_node.is_noop())

        noop_delta = noop_node.volume_delta()
        self.assertIsNotNone(noop_delta)
        self.assertAlmostEqual(noop_delta, 0.0, delta=1e-4)
        self.assertTrue(noop_node.is_noop())

        # End-to-end wall-thickness check:
        # Bore at (10, 5) with R=2 inside [0..20] x [0..10] -> exact minimum radial wall to Y=0 / Y=10 is 3.0 mm
        bore_move_node = cut_node.inputs[1]
        bore_cyl_node = bore_move_node.inputs[0]
        self.assertEqual(bore_cyl_node.kind, "cylinder")
        self.assertEqual(bore_cyl_node.line, 4)

        bore_faces = bore_cyl_node.faces()
        outer_faces = outer_node.faces()
        self.assertEqual(len(bore_faces), 1)
        self.assertEqual(len(outer_faces), 6)

        # Exclude top/bottom Z-caps (which meet the through-bore at Z=0 / Z=6) to measure radial wall
        outer_side_walls = [f for f in outer_faces if (f.bbox_max[2] - f.bbox_min[2]) > 1e-3]
        self.assertEqual(len(outer_side_walls), 4)

        wall = datum.distance(bore_faces, outer_side_walls)
        self.assertAlmostEqual(wall.distance_mm, 3.0, delta=1e-3)
        self.assertIsNotNone(wall.face_a)
        self.assertIsNotNone(wall.face_b)
        self.assertEqual(wall.face_a.line, 4)
        self.assertEqual(wall.face_b.line, 3)

    def test_python_part_history_and_wall_thickness(self) -> None:
        lines: dict[str, int] = {}

        @part
        def bushing_plate():
            lines["blank"] = inspect.currentframe().f_lineno + 1
            blank = box(30 * mm, 12 * mm, 5 * mm)
            lines["bore"] = inspect.currentframe().f_lineno + 1
            bore = hole(4 * mm, depth=10 * mm, at=(15 * mm, 6 * mm), z=-2 * mm)
            lines["cut"] = inspect.currentframe().f_lineno + 1
            drilled = cut(blank, bore)
            lines["miss"] = inspect.currentframe().f_lineno + 1
            miss = move(cylinder(2 * mm, 5 * mm), 80 * mm, 80 * mm, 0 * mm)
            return cut_opt(drilled, miss)

        d = bushing_plate()
        body = d.bodies()[0]
        hist = body.history

        # Blank pre-cut volume is 30 * 12 * 5 = 1800 mm³
        box_node = hist.by_kind("box")[0]
        self.assertEqual(box_node.line, lines["blank"])
        self.assertAlmostEqual(box_node.measure().volume_mm3, 1800.0, delta=1e-2)

        # Real cut vs no-op cut_opt
        real_cut = hist.by_kind("cut")[0]
        self.assertEqual(real_cut.line, lines["cut"])
        self.assertFalse(real_cut.is_noop())
        self.assertLess(real_cut.volume_delta(), -50.0)

        noop_cut = hist.by_kind("cut_opt")[0]
        self.assertTrue(noop_cut.is_noop())

        # Exact wall thickness: Y extent [0..12], bore centered at Y=6 with R=2 -> radial wall = 4.0 mm
        bore_cyl = real_cut.inputs[1].inputs[0]
        self.assertEqual(bore_cyl.line, lines["bore"])
        outer_side_walls = [f for f in box_node.faces() if (f.bbox_max[2] - f.bbox_min[2]) > 1e-3]
        wall = datum.distance(bore_cyl.faces(), outer_side_walls)
        self.assertAlmostEqual(wall.distance_mm, 4.0, delta=1e-3)
        self.assertEqual(wall.face_a.line, lines["bore"])
        self.assertEqual(wall.face_b.line, lines["blank"])

    def test_one_call_thin_walls_and_audit_noops(self) -> None:
        # Compact base with:
        #  - 1.4 mm counterbore screw seat floor (line 4 vs line 3)
        #  - 1.0 mm through air slot (AIR gap, must NOT be flagged as thin wall!)
        #  - silent no-op `cut_opt` (line 7)
        src = "\n".join(
            [
                "fn main() {",
                "    process fdm;",
                "    let base = box(24mm, 14mm, 6mm);",
                "    let seat = move(cylinder(6mm, 10mm, datum_z()), 6mm, 7mm, 1.4mm);",
                "    let slot = move(box(1.0mm, 6mm, 10mm), 18mm, 4mm, -2mm);",
                "    let carved = cut(cut(base, seat), slot);",
                "    let miss = move(cylinder(2mm, 6mm, datum_z()), 90mm, 90mm, 0mm);",
                "    let final_part = cut_opt(carved, miss);",
                "    final_part.material = pla;",
                "    emit final_part;",
                "}",
            ]
        )
        d = datum.compile(src)
        body = d.body("final_part")

        # 1. One-call wall audit catches the 1.4 mm screw seat and ignores the 1.0 mm air slot
        rep = d.audit_walls(min_mm=2.0)
        self.assertIsInstance(rep, WallAuditReport)
        self.assertFalse(rep.passed)
        self.assertEqual(rep.bodies_checked, 1)
        self.assertIsNotNone(rep.worst_thickness_mm)
        self.assertAlmostEqual(rep.worst_thickness_mm, 1.4, delta=1e-2)
        self.assertEqual(len(rep), len(rep.findings))
        first = list(rep)[0]
        self.assertIsInstance(first, ThinWallInfo)
        self.assertEqual(first.body, "final_part")
        self.assertAlmostEqual(first.thickness_mm, 1.4, delta=1e-2)
        # Exact file:line provenance on both faces of the 1.4 mm floor (base=line 3, seat=line 4)
        self.assertIsNotNone(first.face_a_origin)
        self.assertIsNotNone(first.face_b_origin)
        self.assertEqual({first.face_a_origin.line, first.face_b_origin.line}, {3, 4})

        # Body.thin_walls / datum.thin_walls / datum.audit_walls match
        bw = body.thin_walls(min_mm=2.0)
        self.assertEqual(len(bw), len(rep.findings))
        self.assertAlmostEqual(bw[0].thickness_mm, 1.4, delta=1e-2)
        self.assertEqual(len(datum.thin_walls(d, min_mm=2.0)), len(rep.findings))
        self.assertFalse(datum.audit_walls(body, min_mm=2.0).passed)

        # Threshold below 1.4 mm passes cleanly (proving the 1.0 mm air slot was NOT flagged!)
        pass_rep = d.audit_walls(min_mm=1.2)
        self.assertTrue(pass_rep.passed, pass_rep.rendered)
        self.assertEqual(pass_rep.findings, [])

        # 2. One-call no-op audit catches the silent `cut_opt` on line 8
        noop_rep = d.audit_noops()
        self.assertIsInstance(noop_rep, NoopAuditReport)
        self.assertFalse(noop_rep.passed)
        self.assertGreaterEqual(noop_rep.checked_count, 3)
        self.assertEqual(len(noop_rep), 1)
        nf = list(noop_rep)[0]
        self.assertIsInstance(nf, NoopFinding)
        self.assertEqual(nf.kind, "cut_opt")
        self.assertEqual(nf.line, 8)
        self.assertEqual(nf.body, "final_part")
        self.assertAlmostEqual(nf.volume_delta_mm3, 0.0, delta=1e-4)
        self.assertIsInstance(nf.node, HistoryNode)
        self.assertEqual(nf.node.line, 8)

        # Works identically via Body, DesignHistory, and top-level datum.audit_noops
        self.assertEqual(len(body.audit_noops()), 1)
        self.assertEqual(len(d.history.audit_noops()), 1)
        self.assertEqual(len(datum.audit_noops(d)), 1)

        # Clean part with real cuts passes audit_noops
        clean = datum.compile(
            """
            fn main() {
                process fdm;
                let b = box(20mm, 10mm, 6mm);
                let h = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let p = cut(b, h);
                p.material = pla;
                emit p;
            }
            """
        )
        self.assertTrue(clean.audit_noops().passed)
        self.assertTrue(clean.audit_walls(min_mm=2.5).passed)
        self.assertFalse(clean.audit_walls(min_mm=3.5).passed)

    def test_fuse_spread_list_and_stable_bolt_connector_names(self) -> None:
        # 1. `fuse(..list)` compiles and lowers cleanly (both literal and list comprehension)
        spread_src = """
        fn rib(i: Count) -> Solid {
            return move(box(6mm, 6mm, 6mm), i * 4mm, 0mm, 0mm);
        }
        fn main() {
            process fdm;
            let ribs: [Solid] = [rib(i) for i in 0..3];
            let welded = fuse(..ribs);
            welded.material = pla;
            emit welded;
        }
        """
        d_fuse = datum.compile(spread_src)
        self.assertTrue(d_fuse.check().accepted, d_fuse.check().rendered)
        # 3 overlapping 6x6x6 cubes spaced by 4 mm in X => total X span 14 mm => 14 * 6 * 6 = 504 mm³
        self.assertAlmostEqual(d_fuse.measure().volume_mm3, 504.0, delta=0.5)

        # 2. Stable semantic bolt connector names (`body.connector`, `body.joins`) survive
        #    removing an unrelated bolt and work directly in body(), check_collisions(),
        #    check_sweep(), and render_png().
        def bolted_src(include_first_bolt: bool) -> str:
            b1 = (
                "    bolt(provide(base_p.top1, s, mb1), provide(top_p.bot1, s, mt1), cap_screw(M3, 10));\n"
                if include_first_bolt
                else ""
            )
            return (
                "struct BoltSite { d: Length }\n"
                "fn main() {\n"
                "    process fdm;\n"
                "    let base = box(36mm, 24mm, 8mm);\n"
                "    let top = box(36mm, 24mm, 4mm);\n"
                "    let hb1 = move(cylinder(3.4mm, 12mm, datum_z()), 9mm, 12mm, -2mm);\n"
                "    let hb2 = move(cylinder(3.4mm, 12mm, datum_z()), 27mm, 12mm, -2mm);\n"
                "    let ht1 = move(cylinder(3.4mm, 8mm, datum_z()), 9mm, 12mm, -2mm);\n"
                "    let ht2 = move(cylinder(3.4mm, 8mm, datum_z()), 27mm, 12mm, -2mm);\n"
                "    let base_p = cut(cut(base, hb1), hb2);\n"
                "    let top_p = cut(cut(top, ht1), ht2);\n"
                "    base_p.material = pla;\n"
                "    top_p.material = pla;\n"
                "    let mb1 = move(cylinder(1mm, 1mm, datum_z()), 9mm, 12mm, 8mm);\n"
                "    let mt1 = move(cylinder(1mm, 1mm, datum_z()), 9mm, 12mm, 0mm);\n"
                "    let mb2 = move(cylinder(1mm, 1mm, datum_z()), 27mm, 12mm, 8mm);\n"
                "    let mt2 = move(cylinder(1mm, 1mm, datum_z()), 27mm, 12mm, 0mm);\n"
                "    let s = BoltSite { d: 3.4mm };\n"
                f"{b1}"
                "    bolt(provide(base_p.top2, s, mb2), provide(top_p.bot2, s, mt2), cap_screw(M3, 10));\n"
                "    emit assembly(base_p, top_p);\n"
                "}\n"
            )

        d_two = datum.compile(bolted_src(True))
        d_one = datum.compile(bolted_src(False))

        hw_two = [b for b in d_two.bodies(include_hardware=True) if b.is_hardware]
        hw_one = [b for b in d_one.bodies(include_hardware=True) if b.is_hardware]
        self.assertEqual(len(hw_two), 2)
        self.assertEqual(len(hw_one), 1)

        # Canonical numbered name of the 2nd bolt shifted from `ISO 4762 M3x10-2` -> `ISO 4762 M3x10`,
        # while its semantic `.connector` stays `"base_p.top2--top_p.bot2"` in BOTH designs!
        self.assertEqual(hw_two[0].connector, "base_p.top1--top_p.bot1")
        self.assertEqual(hw_two[1].connector, "base_p.top2--top_p.bot2")
        self.assertEqual(hw_one[0].connector, "base_p.top2--top_p.bot2")
        self.assertEqual(hw_two[1].joins, ["base_p", "top_p"])
        self.assertIsNone(d_two.body("base_p").connector)
        self.assertEqual(d_two.body("base_p").joins, [])

        # Semantic connector names work directly in body(), check_collisions(), check_sweep(), render_png()
        b2 = d_two.body("base_p.top2--top_p.bot2")
        self.assertEqual(b2.name, hw_two[1].name)
        sw = d_two.check_sweep(
            "top_p",
            delta=(0, 0, 15 * mm),
            steps=5,
            exclude=["base_p.top1--top_p.bot1", "base_p.top2--top_p.bot2"],
        )
        self.assertTrue(sw.passed, sw.rendered)
        png = d_two.render_png(
            views="front",
            exclude=["base_p.top1--top_p.bot1"],
            width=200,
            height=150,
        )
        self.assertTrue(png.startswith(b"\x89PNG"))


class TestTypeStubParityAndHelp(unittest.TestCase):
    """Verify `__init__.pyi` matches live runtime `datum` / `datum._native` 100%, and check help topics."""

    def test_stub_parity_with_live_runtime(self) -> None:
        source = STUB_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(STUB_PATH))

        stub_symbols: set[str] = set()
        stub_classes: dict[str, set[str]] = {}
        stub_functions: set[str] = set()

        for node in tree.body:
            if isinstance(node, ast.ClassDef):
                stub_symbols.add(node.name)
                if node.name.startswith("_"):
                    continue
                members: set[str] = set()
                for item in node.body:
                    if isinstance(item, ast.FunctionDef):
                        members.add(item.name)
                    elif isinstance(item, ast.AnnAssign) and isinstance(item.target, ast.Name):
                        members.add(item.target.id)
                stub_classes[node.name] = members
            elif isinstance(node, ast.FunctionDef):
                stub_symbols.add(node.name)
                if not node.name.startswith("_"):
                    stub_functions.add(node.name)
            elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
                stub_symbols.add(node.target.id)
            elif isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if isinstance(tgt, ast.Name):
                        stub_symbols.add(tgt.id)

        # 1. Every symbol in datum.__all__ must be declared in __init__.pyi
        missing_from_stub = sorted(set(datum.__all__) - stub_symbols)
        self.assertEqual(
            missing_from_stub,
            [],
            f"Symbols in datum.__all__ missing from __init__.pyi: {missing_from_stub}",
        )

        # 2. Every public function in __init__.pyi must exist and be callable on datum
        for fn_name in sorted(stub_functions):
            self.assertTrue(
                hasattr(datum, fn_name),
                f"Function `{fn_name}` declared in __init__.pyi does not exist on datum",
            )
            self.assertTrue(
                callable(getattr(datum, fn_name)),
                f"Symbol `{fn_name}` declared as function in __init__.pyi is not callable",
            )

        # 3. Every public class AND every declared attribute/property/method must exist on runtime class.
        # - Pure-Python instance attributes set in __init__ (Signature.kind, DesignContext.name)
        #   are verified separately.
        # - PyO3 `#[pymethods] fn __getattr__` installs into CPython's `tp_getattro` slot
        #   (`__getattribute__`), not a Python dict entry named `__getattr__`, so for
        #   DatumModule/DatumStruct we check `__getattribute__` and dynamic attribute access.
        python_instance_attrs: dict[str, set[str]] = {
            "Signature": {"kind", "fields"},
            "DesignContext": {"name", "design"},
        }
        pyo3_tp_getattro_classes = {"DatumModule", "DatumStruct"}
        missing_members: list[str] = []
        for cls_name, members in sorted(stub_classes.items()):
            self.assertTrue(
                hasattr(datum, cls_name),
                f"Class `{cls_name}` declared in __init__.pyi does not exist on datum",
            )
            rt_cls = getattr(datum, cls_name)
            inst_allowed = python_instance_attrs.get(cls_name, set())
            for member in sorted(members):
                if member in inst_allowed:
                    continue
                if member == "__getattr__" and cls_name in pyo3_tp_getattro_classes:
                    if not hasattr(rt_cls, "__getattribute__"):
                        missing_members.append(f"{cls_name}.{member}")
                    continue
                if not hasattr(rt_cls, member):
                    missing_members.append(f"{cls_name}.{member}")

        self.assertEqual(
            missing_members,
            [],
            f"Class members in __init__.pyi missing at runtime: {missing_members}",
        )

    def test_help_covers_new_categories_and_symbols(self) -> None:
        overview = datum.help()
        for cat in ("measurement", "history", "printability", "assembly_checks"):
            cat_text = datum.help(cat)
            self.assertNotIn("Unknown datum help topic", cat_text)
            self.assertGreater(len(cat_text), 40)

        for sym in (
            "distance",
            "overlap_volume",
            "section",
            "raycast",
            "Body",
            "FaceRef",
            "HistoryNode",
            "DesignHistory",
            "PrintabilityReport",
            "check_collisions",
            "check_sweep",
            "check_retention",
            "check_insertion",
            "check_accessibility",
            "check_motion",
        ):
            txt = datum.help(sym)
            self.assertNotIn("Unknown datum help topic", txt, f"help({sym!r}) failed: {txt}")
            self.assertIn(sym, txt)


class TestRigidOverrideCollisionsAndSweep(unittest.TestCase):
    """Tests for rigid-override check_collisions(move=..., exclude=...) and check_sweep(...)."""

    @staticmethod
    def _bolted_tapped_assembly() -> datum.Design:
        # base_p has a 2.5mm tapped hole (smaller than M3 3.0mm shank);
        # top_p has a 3.4mm clearance hole and sits on base_p (Z=8..12);
        # M3x10 cap screw threads into base_p with head on top_p (Z=12..15).
        return datum.compile(
            """
struct BoltSite { d: Length }
fn main() {
    process fdm;
    let base = box(30mm, 30mm, 8mm);
    let top = box(30mm, 30mm, 4mm);
    let hb = move(cylinder(2.5mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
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
"""
        )

    @staticmethod
    def _three_tier_assembly() -> datum.Design:
        # base (Z=0..8), mid (Z=8..14), cap (Z=18..24) — gap of 4mm between mid and cap.
        return datum.compile(
            """
struct Pad { d: Length }
fn main() {
    process fdm;
    let base = box(40mm, 40mm, 8mm);
    let mid = box(20mm, 20mm, 6mm);
    let cap = box(40mm, 40mm, 6mm);
    let f = Pad { d: 1mm };
    let mb_mid = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 8mm);
    let mm_bot = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
    let mb_cap = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 18mm);
    let mc_bot = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 0mm);
    glue(provide(base.m1, f, mb_mid), provide(mid.b1, f, mm_bot));
    glue(provide(base.m2, f, mb_cap), provide(cap.b2, f, mc_bot));
    emit assembly(base, mid, cap);
}
"""
        )

    def test_rigid_override_move_exclude_and_hardware_rules(self) -> None:
        from array import array

        d = self._bolted_tapped_assembly()
        hw = [b for b in d.bodies(include_hardware=True) if b.is_hardware]
        self.assertEqual(len(hw), 1)
        bolt_name = hw[0].name

        # 1. Default check_collisions() still works unchanged
        base_col = d.check_collisions()
        self.assertTrue(base_col.passed)
        self.assertFalse(base_col.has_collision)

        # 2. Unmoved bolt vs tapped base_p is NOT flagged as a false collision
        r_excl_top = d.check_collisions(exclude=["top_p"])
        self.assertTrue(r_excl_top.passed)
        self.assertFalse(r_excl_top.has_collision)

        # Identity move (0, 0, 0) also treats bodies as unmoved
        r_zero = d.check_collisions(move={"top_p": (0, 0, 0)})
        self.assertTrue(r_zero.passed)

        # 3. Moving top_p upward by +2mm collides with the unexcluded bolt head
        r_bolt_hit = d.check_collisions(move={"top_p": (0, 0, 2 * datum.mm)})
        self.assertFalse(r_bolt_hit.passed)
        self.assertTrue(r_bolt_hit.has_collision)
        self.assertEqual(len(r_bolt_hit.bolt_hardware), 1)
        self.assertEqual(r_bolt_hit.bolt_hardware[0].status, "FAIL")
        self.assertGreater(r_bolt_hit.bolt_hardware[0].overlap_mm3, 1.0)
        self.assertIn(bolt_name, r_bolt_hit.rendered)

        # 4. Excluding the bolt or setting include_hardware=False clears the bolt collision
        r_excl_bolt = d.check_collisions(
            move={"top_p": (0, 0, 2 * datum.mm)},
            exclude=[bolt_name],
        )
        self.assertTrue(r_excl_bolt.passed)
        self.assertFalse(r_excl_bolt.has_collision)

        r_no_hw = d.check_collisions(
            move={"top_p": array("d", [0.0, 0.0, 2.0])},
            include_hardware=False,
        )
        self.assertTrue(r_no_hw.passed)

        # 5. Moving top_p downward into base_p collides member-vs-member
        r_down = d.check_collisions(
            move={"top_p": (0, 0, -2 * datum.mm)},
            include_hardware=False,
        )
        self.assertFalse(r_down.passed)
        self.assertTrue(r_down.has_collision)
        self.assertEqual(len(r_down.failed_pairs), 1)
        self.assertGreater(r_down.failed_pairs[0].overlap_mm3, 100.0)

        # 6. Dict transform with rotation + translation (both float degrees and Angle Quantity)
        r_rot = d.check_collisions(
            move={
                "top_p": {
                    "rotate_axis": (1, 0, 0),
                    "rotate_angle": 180.0,
                    "rotate_origin": (15 * datum.mm, 15 * datum.mm, 8 * datum.mm),
                    "translate": (0, 0, 0),
                }
            },
            include_hardware=False,
        )
        self.assertFalse(r_rot.passed)
        self.assertEqual(len(r_rot.failed_pairs), 1)

        r_rot_clear = d.check_collisions(
            move={
                "top_p": {
                    "rotate_axis": (1, 0, 0),
                    "rotate_angle": 180 * datum.deg,
                    "rotate_origin": (15, 15, 8),
                    "translate": (0, 0, 10 * datum.mm),
                }
            },
            include_hardware=False,
        )
        self.assertTrue(r_rot_clear.passed)

        # 7. Moving a colliding part out of collision & excluding it
        colliding = datum.compile(
            """
struct Pad { d: Length }
fn main() {
    process fdm;
    let base = box(40mm, 40mm, 10mm);
    let lid = box(20mm, 20mm, 10mm);
    let mb = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 5mm);
    let ml = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
    let f = Pad { d: 1mm };
    glue(provide(base.top, f, mb), provide(lid.bot, f, ml));
    emit assembly(base, lid);
}
"""
        )
        self.assertTrue(colliding.check_collisions().has_collision)
        self.assertTrue(colliding.check_collisions(move={"lid": (0, 0, 5 * datum.mm)}).passed)
        self.assertTrue(colliding.check_collisions(exclude=["lid"]).passed)

        # 8. Validation errors
        with self.assertRaises(KeyError) as cm:
            d.check_collisions(move={"unknown_body": (1, 0, 0)})
        self.assertIn("base_p", str(cm.exception))

        with self.assertRaises(KeyError):
            d.check_collisions(exclude=["unknown_body"])

        with self.assertRaises(ValueError) as wrong:
            d.check_collisions(move={"top_p": {"bad_key": 1}})

        # 9. The help names every key that is accepted ("move" is a second name of "translate").
        accepted = re.findall(r"'(\w+)'", str(wrong.exception).split("allowed keys:")[1])
        self.assertIn("rotate_angle", accepted)
        for key in set(accepted) - {"move"}:
            self.assertIn(f'"{key}"', datum.help("check_collisions"))

    def test_check_sweep_clear_blocked_excluded_and_composed_move(self) -> None:
        # 1. Bolted pull-out sweep: blocked by fastener until fastener is excluded
        bolted = self._bolted_tapped_assembly()
        bolt_name = [b for b in bolted.bodies(include_hardware=True) if b.is_hardware][0].name

        sw_hit = bolted.check_sweep("top_p", (0, 0, 20 * datum.mm), steps=10)
        self.assertIsInstance(sw_hit, datum.SweepCheckReport)
        self.assertFalse(sw_hit.passed)
        self.assertFalse(bool(sw_hit))
        self.assertTrue(sw_hit.has_collision)
        self.assertEqual(sw_hit.steps_checked, 10)
        self.assertEqual(sw_hit.first_collision_step, 1)
        self.assertAlmostEqual(sw_hit.first_collision_fraction, 0.1, places=9)
        self.assertTrue(any(c.part_b == bolt_name and c.status == "FAIL" for c in sw_hit.collisions))
        self.assertIsInstance(sw_hit.collisions[0], datum.SweepCollisionInfo)
        self.assertIn(bolt_name, repr(sw_hit.collisions[0]))

        # stop_on_collision=True stops immediately at step 1
        sw_stop = bolted.check_sweep(
            "top_p", (0, 0, 20 * datum.mm), steps=10, stop_on_collision=True
        )
        self.assertEqual(sw_stop.steps_checked, 1)
        self.assertEqual(sw_stop.first_collision_step, 1)

        # Excluding the bolt makes the pull-out clear
        sw_clear = bolted.check_sweep(
            "top_p", (0, 0, 20 * datum.mm), steps=10, exclude=[bolt_name]
        )
        self.assertTrue(sw_clear.passed)
        self.assertTrue(bool(sw_clear))
        self.assertFalse(sw_clear.has_collision)
        self.assertEqual(sw_clear.steps_checked, 10)
        self.assertIsNone(sw_clear.first_collision_step)
        self.assertIsNone(sw_clear.first_collision_fraction)
        self.assertEqual(sw_clear.collisions, [])

        # 2. Three-tier serviceability: mid (Z=8..14) swept +20mm hits cap (Z=18..24) at step 3 (dz=6mm, Z=14..20)
        tier = self._three_tier_assembly()
        sw_mid_blocked = tier.check_sweep(["mid"], (0, 0, 20 * datum.mm), steps=10)
        self.assertFalse(sw_mid_blocked.passed)
        self.assertEqual(sw_mid_blocked.first_collision_step, 3)
        self.assertAlmostEqual(sw_mid_blocked.first_collision_fraction, 0.3, places=9)
        self.assertEqual(sw_mid_blocked.collisions[0].part_a, "mid")
        self.assertEqual(sw_mid_blocked.collisions[0].part_b, "cap")

        # Lifting cap statically via move={"cap": (0, 0, 40*mm)} clears mid's pull-out!
        sw_mid_clear = tier.check_sweep(
            ["mid"],
            (0, 0, 20 * datum.mm),
            steps=10,
            move={"cap": (0, 0, 40 * datum.mm)},
        )
        self.assertTrue(sw_mid_clear.passed)
        self.assertFalse(sw_mid_clear.has_collision)

        # Composing static move + sweep on the SAME body: shift mid +2mm first, then sweep +20mm
        # -> hits cap 1 step earlier (at step 2: 2 + 4 = 6mm -> Z=14..20 overlaps cap Z=18..24)
        sw_composed = tier.check_sweep(
            "mid",
            (0, 0, 20 * datum.mm),
            steps=10,
            move={"mid": (0, 0, 2 * datum.mm)},
            stop_on_collision=True,
        )
        self.assertFalse(sw_composed.passed)
        self.assertEqual(sw_composed.first_collision_step, 2)
        self.assertEqual(sw_composed.steps_checked, 2)

        # Validation errors
        with self.assertRaises(ValueError):
            tier.check_sweep("mid", (0, 0, 10), steps=0)
        with self.assertRaises(ValueError):
            tier.check_sweep([], (0, 0, 10), steps=5)
        with self.assertRaises(KeyError):
            tier.check_sweep("nonexistent", (0, 0, 10), steps=5)


if __name__ == "__main__":
    unittest.main()
