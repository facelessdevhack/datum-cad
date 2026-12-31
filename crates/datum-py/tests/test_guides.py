"""What docs/PYTHON.md and docs/PYTHON_AUTHORING.md show is what the module does.

The Python blocks of a page run from top to bottom in one namespace, beside the machine of
docs/MECHANISMS.md as `machine.datum`. A block without a language after one is what it prints.
"""

import contextlib
import io
import os
import re
import tempfile
import unittest
from pathlib import Path

import datum

DOCS = Path(__file__).resolve().parents[3] / "docs"
BLOCK = re.compile(r"^```python\n(?P<code>.*?)^```\n(?:\n```\n(?P<printed>.*?)^```\n)?", re.S | re.M)
# A block that imports one of these is skipped where it is not installed.
OPTIONAL = {"numpy", "trimesh", "pyvista"}


def page(name: str) -> str:
    return (DOCS / name).read_text(encoding="utf-8")


def machine() -> str:
    """The one program of docs/MECHANISMS.md."""
    return page("MECHANISMS.md").split("```datum\n")[1].split("```")[0]


class TestGuides(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(folder.name)
        Path("machine.datum").write_text(machine(), encoding="utf-8")

    def run_page(self, name: str) -> dict:
        text = page(name)
        namespace: dict = {}
        blocks = list(BLOCK.finditer(text))
        self.assertEqual(len(blocks), text.count("```python"))
        for block in blocks:
            line = text.count("\n", 0, block.start("code"))
            with self.subTest(page=name, line=line + 1):
                # The lines of the page, for the messages and the lines that datum looks up.
                code = compile("\n" * line + block["code"], str(DOCS / name), "exec")
                printed = io.StringIO()
                try:
                    with contextlib.redirect_stdout(printed):
                        exec(code, namespace)
                except ModuleNotFoundError as missing:
                    if missing.name not in OPTIONAL:
                        raise
                    self.skipTest(f"{missing.name} is not installed")
                self.assertEqual(printed.getvalue(), block["printed"] or "")
        return namespace

    def test_the_testing_guide_runs_and_prints_what_it_shows(self) -> None:
        self.assertIn("module", self.run_page("PYTHON.md"))
        self.assertTrue(Path("machine.png").is_file())
        self.assertTrue(any(Path("out").iterdir()))

    def test_the_authoring_page_runs_and_prints_what_it_shows(self) -> None:
        self.assertIn("box_with_lid", self.run_page("PYTHON_AUTHORING.md"))

    def test_every_call_and_field_of_the_table_exists(self) -> None:
        """Each call of the first column is made, on the machine and a part with a context."""
        rows = [
            [cell.strip() for cell in line.strip("|").split(" | ")]
            for line in page("PYTHON.md").splitlines()
            if line.startswith("| `")
        ]
        self.assertGreater(len(rows), 15)
        text = machine() + (
            "struct Cfg { wall: Length }\n"
            "context cfg: Cfg = Cfg { wall: 2mm };\n"
            "pub fn plate() -> Solid { return box(9mm, 9mm, cfg.wall); }\n"
        )
        module = datum.module_from_source(text)
        design = module.lift()
        namespace = {
            "datum": datum,
            "mm": datum.mm,
            "deg": datum.deg,
            "module": module,
            "d": design,
            "b": design.body("table"),
            "path": "machine.datum",
            "folder": "parts",
            "text": text,
            "points": [(15, 0, 60)],
            "directions": (0, 0, -1),
            "x": 0,
            "y": 0,
            "z": 54,
        }
        fields = {
            member
            for name in datum.__all__
            if isinstance(getattr(datum, name), type)
            for member in dir(getattr(datum, name))
        }
        for calls, gives in rows:
            for call in calls.split("`")[1::2]:
                with self.subTest(call=call):
                    self.assertIsNotNone(eval(call, namespace))
            for span in gives.split("`")[1::2]:
                if span.startswith("."):
                    self.assertIn(span[1:], fields)


if __name__ == "__main__":
    unittest.main()
