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
