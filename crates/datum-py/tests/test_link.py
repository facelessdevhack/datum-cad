"""A hold with a reason is visible even on a design with no snap joints."""

import tempfile
import unittest
from pathlib import Path

import datum


MAGNET = """
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(8mm,6mm,2mm);
    let lid = move(box(8mm,6mm,1mm),0mm,0mm,3mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(base.seat, Fit { d: 1mm },m);
    let b = provide(lid.face, Fit { d: 1mm },m);
    assume(link(a,b), "a magnet holds it");
    emit assembly(base,lid);
}
"""


class LinkTest(unittest.TestCase):
    def test_order_and_calculation_rest_on_the_magnet(self):
        src = MAGNET.replace("assembly(base,lid)", "assembly(base, steps: [lid])")
        design = datum.compile(src)
        self.assertEqual(design.check_insertion().basis, "assumed")
        self.assertEqual(design.check_assembly().insertion_report.basis, "assumed")
        walls = Path(__file__).parents[2] / "datum-cli/tests/fixtures/requirements/walls.datum"
        # At 33 mm travel the table top reaches the assumed cap at z=50 mm.
        src = walls.read_text().replace("glue(", "assume(link(").replace(
            "mark(50mm)));", 'mark(50mm))), "magnet");'
        ).replace("table, walls", "table, cap")
        design = datum.compile(src)
        assembly = design.check_assembly()
        for report in (design.verify(), assembly):
            self.assertEqual(report.obligations[0].basis, "assumed")
            points = [line for line in report.rendered.splitlines() if line.startswith("ASSUMED: always(")]
            self.assertEqual(len(points), 1)
        self.assertEqual(assembly.motions[0].basis, "assumed")
        self.assertEqual({claim.basis for claim in assembly.held}, {"assumed"})

    def test_each_coordinate_of_a_link_is_measured(self):
        # The 1 mm gap closes to 0.25 mm on Z. Moving only X never changes the gap.
        src = MAGNET.replace(
            "link(a,b)", "link(a,b,slide_z(-0.75mm,0mm,0mm),slide_x(0mm,1mm,0mm))"
        ).replace(
            "emit assembly", "obligation(always(clearance(lid,base)+1mm >= 1.5mm),fdm); emit assembly"
        )
        result = datum.compile(src).verify().obligations[0]
        self.assertEqual((result.status, result.basis), ("FAIL", "assumed"))
        self.assertIn("0.25mm", result.detail)

    def test_sampled_requirement_blocks_exports(self):
        walls = Path(__file__).parents[2] / "datum-cli/tests/fixtures/requirements/walls.datum"
        src = walls.read_text().replace("33mm, 0mm", "1mm, 0mm").replace(
            "clearance(table, walls) >= 0mm", "clearance(table, cap) + 1mm > 0.5mm"
        )
        design = datum.compile(src)
        self.assertEqual(design.verify().obligations[0].basis, "tested")
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "parts"
            for export in (design.export_step, design.export_stl, design.export_parts, design.export_fusion):
                with self.assertRaisesRegex(RuntimeError, "TESTED:.*always"):
                    export(str(out), proven=True)
                self.assertFalse(out.exists())


    def test_project_and_explicit_proven_refuse_before_writing(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root / "main.datum"
            path.write_text(MAGNET)
            design = datum.load(path)
            self.assertIn("a magnet holds it", design.check().rendered)
            out = root / "parts"
            out.mkdir()
            old = out / "base.stl"
            old.write_bytes(b"old")
            with self.assertRaisesRegex(RuntimeError, "a magnet holds it"):
                design.export_parts(str(out), proven=True)
            (root / "datum.toml").write_text("[check]\nproven = true\n")
            with self.assertRaisesRegex(RuntimeError, "a magnet holds it"):
                datum.load(path).export_parts(str(out))
            self.assertEqual(list(out.iterdir()), [old])
            self.assertEqual(old.read_bytes(), b"old")

    def test_r1_fem_is_checked_before_any_export(self):
        source = """
fn main() {
    process fdm { infill: 1.0 };
    let body = box(60mm,10mm,10mm);
    body.material = petg;
    let root = move(box(1mm,20mm,20mm),-1mm,-5mm,-5mm);
    let tip = move(box(1mm,20mm,20mm),60mm,-5mm,-5mm);
    let bend = load_case(body,[fixture(root)],[force(tip,(0N,0N,-50N))]);
    obligation(safety_factor(body,bend) >= 1.1,fdm);
    emit body;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            d = datum.compile(source)
            out = Path(tmp) / "beam"
            for export in (d.export_parts, d.export_step, d.export_stl, d.export_fusion):
                with self.subTest(export=export):
                    with self.assertRaisesRegex(RuntimeError, "FEM|safety_factor"):
                        export(str(out), proven=True)
                    self.assertFalse(out.exists())

    def test_r8_every_emitted_machine_counts(self):
        source = MAGNET.replace("fn main() {", "fn pair() -> Part {").replace(
            "    process fdm;", ""
        ).replace("emit assembly", "return assembly")
        def two(other):
            return datum.compile(source + other.replace("fn pair()", "fn other()").split("struct Fit { d: Length }")[1]
                                 + "\nfn main() { process fdm; emit pair(); emit other(); }")
        report = two(source.replace("a magnet holds it", "clipped")).check_assembly()
        self.assertIn("clipped", report.rendered)
        self.assertIn("a magnet holds it", report.rendered)
        # 8 * 6 * 0.5 = 24 mm³ of overlap in the second emit only.
        broken = source.replace('assume(link(a,b), "a magnet holds it");', "glue(a,b);").replace("0mm,3mm", "0mm,1.5mm")
        report = two(broken).check_assembly()
        self.assertFalse(report.passed)
        self.assertEqual(report.collisions_failed, 1)
        self.assertFalse(report.collisions_report.passed)
        self.assertTrue(report.failures)

    def test_r8_a_plain_first_part_does_not_skip_the_next_assembly(self):
        # The second emit is disconnected and the two pieces share 24 mm³.
        design = datum.compile("""
fn main() {
    process fdm;
    let a = box(1mm,1mm,1mm);
    let b = box(8mm,6mm,2mm);
    let c = move(box(8mm,6mm,1mm),0mm,0mm,1.5mm);
    emit a;
    emit assembly(b,c);
}
""")
        for report in (design.check_assembly(), design.verify()):
            self.assertFalse(report.passed)
            self.assertIn("24mm", report.rendered)

    def test_p3_retention_text_and_claims_agree(self):
        fixture = Path(__file__).resolve().parents[2] / "datum-cli/tests/fixtures/link_review/rest-bypass.datum"
        report = datum.load(fixture).check_retention()
        self.assertEqual(len(report.claims), 2)
        self.assertTrue(all(c.basis == "assumed" for c in report.claims))
        self.assertEqual(report.rendered.count("retention [ASSUMED]"), 2)
