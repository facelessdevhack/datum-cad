"""How `load`, `import_datum` and `compile` take a broken source, a missing file, the project's
printer file, and a message with more than one place."""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

import datum

BROKEN = "fn main() { process fdm; emit box(1mm, 1mm, missing); }\n"

# A screw to print. `{c}` is the 4th argument of `printed_thread`, or nothing.
BOLT = """fn screw() -> Solid {{
    return fuse(move(box(14mm, 14mm, 4mm), -7mm, -7mm, 0mm), move(printed_thread(8mm, 1.25mm, 6mm{c}), 0mm, 0mm, 4mm));
}}

fn main() {{
    process fdm;
    let bolt = screw();
    emit bolt;
}}
"""

PRINTER = """[printer.neu]
[[printer.neu.thread]]
size = "M8"
screw = { standing = "0.2mm" }
"""


class Project(unittest.TestCase):
    """A directory of its own that no file outside it governs."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / ".git").mkdir()

    def write(self, name: str, text: str) -> Path:
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        return path


class TestRejectedSource(Project):
    def calls(self, d: datum.Design):
        out = str(self.root / "out")
        yield "measure", d.measure
        yield "mesh", d.mesh
        yield "bodies", d.bodies
        yield "body", lambda: d.body("a")
        yield "export_step", lambda: d.export_step(out + ".step")
        yield "export_stl", lambda: d.export_stl(out + ".stl")
        for form in ("stl", "step"):
            yield f"export_parts {form}", lambda form=form: d.export_parts(out, format=form)
        yield "export_fusion", lambda: d.export_fusion(out)
        yield "to_step_bytes", d.to_step_bytes
        yield "render_png", d.render_png
        yield "datum.render_png", lambda: datum.render_png(d)
        yield "distance to a point", lambda: d.distance((0, 0, 0))
        yield "distance of names", lambda: d.distance("a", "b")
        yield "printability", d.printability
        yield "audit_walls", d.audit_walls
        yield "audit_noops", d.audit_noops
        yield "verify", d.verify
        yield "check_assembly", d.check_assembly
        yield "check_collisions", d.check_collisions
        yield "check_sweep", lambda: d.check_sweep("a", (0, 0, 1))
        yield "check_motion", d.check_motion

    def test_geometry_raises_the_message_of_a_function_call(self) -> None:
        path = self.write("broken.datum", BROKEN)
        with self.assertRaises(ValueError) as called:
            datum.import_datum(path).main()
        message = str(called.exception)
        self.assertIn("missing", message)
        d = datum.load(path)
        (error,) = d.check().errors
        self.assertIn(f"[{error.code}]", message)
        for name, call in self.calls(d):
            with self.subTest(name), self.assertRaises(ValueError) as raised:
                call()
            self.assertEqual(str(raised.exception), message, name)
        self.assertFalse((self.root / "out").exists())

    def test_compiled_text(self) -> None:
        d = datum.compile(BROKEN)
        (error,) = d.check().errors
        for name, call in self.calls(d):
            with self.subTest(name), self.assertRaisesRegex(ValueError, error.code):
                call()


class TestUnreadable(Project):
    def test_missing(self) -> None:
        path = self.root / "nothing.datum"
        for load in (datum.load, datum.import_datum):
            with self.assertRaises(FileNotFoundError) as raised:
                load(path)
            self.assertEqual(raised.exception.filename, str(path))
            self.assertIn(str(path), str(raised.exception))

    @unittest.skipIf(not hasattr(os, "geteuid") or os.geteuid() == 0, "root reads everything")
    def test_no_permission(self) -> None:
        path = self.write("locked.datum", BROKEN)
        path.chmod(0)
        for load in (datum.load, datum.import_datum):
            with self.assertRaisesRegex(PermissionError, "locked.datum"):
                load(path)


class TestPrinterFile(Project):
    def stl(self, design: datum.Design, folder: str) -> bytes:
        written = design.export_parts(str(self.root / folder), deflection=0.01)
        self.assertEqual(len(written), 1)
        return Path(next(iter(written.values()))).read_bytes()

    def test_printed_threads_are_the_printers(self) -> None:
        # What the printer file must amount to: its value written as the 4th argument.
        written_out = self.write("written.datum", BOLT.format(c=", 0.2mm"))
        expected = self.stl(datum.load(written_out), "expected")
        path = self.write("parts/bolt.datum", BOLT.format(c=""))
        tested = self.stl(datum.load(path), "tested")
        self.assertNotEqual(expected, tested)

        self.write("datum-printer.toml", PRINTER)
        self.assertEqual(self.stl(datum.load(path), "load"), expected)
        self.assertEqual(self.stl(datum.load(path, parametric=False), "plain"), expected)
        module = datum.import_datum(path)
        self.assertEqual(self.stl(module.screw(), "call"), expected)
        self.assertEqual(self.stl(module.eval_main(), "eval_main"), expected)
        # Text has no project.
        self.assertEqual(self.stl(datum.compile(path.read_text()), "text"), tested)
        self.assertEqual(
            self.stl(datum.module_from_source(path.read_text()).screw(), "source"), tested
        )

    def test_broken_printer_file(self) -> None:
        path = self.write("bolt.datum", BOLT.format(c=""))
        self.write("datum-printer.toml", "[printer.neu]\nbasis = 3\n")
        d = datum.load(path)
        module = datum.import_datum(path)
        for report in (d.check(), module.check()):
            self.assertFalse(report.accepted)
            self.assertEqual({e.code for e in report.errors}, {"E0711"})
            self.assertTrue(all(e.file.endswith("datum-printer.toml") for e in report.errors))
        for call in (d.measure, module.main, module.eval_main):
            with self.assertRaisesRegex(ValueError, "E0711"):
                call()


class TestLabels(unittest.TestCase):
    def test_second_place(self) -> None:
        source = (
            "context wall: Length = 1mm;\n"
            "context wall: Length = 2mm;\n"
            "fn main() { process fdm; emit box(wall, wall, wall); }\n"
        )
        for report in (datum.compile(source).check(), datum.module_from_source(source).check()):
            error = report.errors[0]
            self.assertEqual(error.line, 2)
            (label,) = error.labels
            self.assertEqual(label.message, "first declared here")
            self.assertEqual((label.line, label.column), (1, 9))
            self.assertEqual(label.file, error.file)
            self.assertEqual(label.source_line, "context wall: Length = 1mm;")

    def test_none(self) -> None:
        self.assertEqual(datum.compile(BROKEN).check().errors[0].labels, [])


if __name__ == "__main__":
    unittest.main()
