"""What Python does not write: a file over one that the design was made from."""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

import datum
from datum import mm


def tree(folder: Path) -> dict[str, tuple[str | None, bytes]]:
    """Everything under `folder`: where a link leads, and the bytes of a file."""
    return {
        str(path.relative_to(folder)): (
            os.readlink(path) if path.is_symlink() else None,
            path.read_bytes() if path.is_file() else b"",
        )
        for path in sorted(folder.rglob("*"))
    }


class TestFilesOfTheDesign(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.at = Path(folder.name).resolve()

    def design(self, imported: str) -> Path:
        """A design that imports the file `imported` and has a part `tray`."""
        file = self.at / imported
        blank = datum.compile("fn main() { process fdm; emit box(30mm, 20mm, 5mm); }")
        (blank.export_step if file.suffix == ".step" else blank.export_stl)(str(file))
        source = self.at / "d.datum"
        source.write_text(f"""
            import_geometry blank "{imported}";
            struct Two {{ one: Solid }}
            fn tray() -> Solid {{ let tray = box(10mm, 10mm, 10mm); return tray; }}
            fn two() -> Two {{ return Two {{ one: tray() }}; }}
            fn main() {{ process fdm; let tray = tray(); emit tray; }}
        """)
        return source

    def refused(self, write, named: Path) -> None:
        before = tree(self.at)
        with self.assertRaisesRegex(RuntimeError, r"^\[E0510\] Error: .*read by the design") as said:
            write()
        self.assertIn(f"`{named}`", str(said.exception))
        self.assertEqual(tree(self.at), before)

    def writers(self, design: datum.Design, path: Path) -> list:
        """Every call that writes the file `path`, which has the name of a file of `export_parts`."""
        body = design.bodies()[0]
        name = str(path)
        parts = {".step": "step", ".stl": "stl"}
        return [
            lambda: design.export_step(name),
            lambda: design.export_stl(name),
            lambda: design.render_png(name, views="iso", color_by="wireframe"),
            lambda: body.render_png(name, views="iso", color_by="wireframe"),
            lambda: datum.render_png(design, path, views="iso", color_by="wireframe"),
            lambda: datum.render_png(body, path, views="iso", color_by="wireframe"),
            lambda: design.export_parts(str(path.parent), format=parts[path.suffix]),
        ]

    def test_an_imported_file_stays(self) -> None:
        for suffix in (".step", ".stl"):
            imported = self.at / f"tray{suffix}"
            design = datum.load(str(self.design(imported.name)))
            for path in (imported, self.at / "sub" / ".." / imported.name):
                (self.at / "sub").mkdir(exist_ok=True)
                for number, write in enumerate(self.writers(design, path)):
                    with self.subTest(path=path, number=number):
                        self.refused(write, path)
            imported.unlink()

    def test_a_link_to_an_imported_file_leads_to_it(self) -> None:
        for suffix in (".step", ".stl"):
            design = datum.load(str(self.design(f"blank{suffix}")))
            out = self.at / "out"
            out.mkdir()
            for link in (os.symlink, os.link):
                path = out / f"tray{suffix}"
                link(self.at / f"blank{suffix}", path)
                for number, write in enumerate(self.writers(design, path)):
                    with self.subTest(suffix=suffix, link=link.__name__, number=number):
                        self.refused(write, path)
                path.unlink()
                # The script of the Fusion export has a name that no import can have.
                script = out / "part.ts"
                link(self.at / f"blank{suffix}", script)
                self.refused(lambda: design.export_fusion(str(out), stem="part"), script)
                script.unlink()
            out.rmdir()

    def test_a_link_that_the_design_imports_stays_a_link(self) -> None:
        for suffix in (".step", ".stl"):
            source = self.design(f"tray{suffix}")
            store = self.at / f"store{suffix}"
            (self.at / f"tray{suffix}").rename(store)
            (self.at / f"tray{suffix}").symlink_to(store.name)
            design = datum.load(str(source))
            for path in (self.at / f"tray{suffix}", store):
                # (`export_parts` writes no file of the name of the store.)
                writers = self.writers(design, path)[: 7 if path != store else 6]
                for number, write in enumerate(writers):
                    with self.subTest(path=path.name, number=number):
                        self.refused(write, path)

    def test_however_the_design_was_made(self) -> None:
        source = self.design("tray.step")
        module = datum.import_datum(str(source))
        here = os.getcwd()
        self.addCleanup(os.chdir, here)
        os.chdir(self.at)
        by_name = datum.load("d.datum")
        os.chdir(here)
        for number, design in enumerate([
            datum.load(str(source)),
            datum.load(str(source), parametric=False),
            datum.load(str(source), target_fn="tray"),
            by_name,
            module.tray(),
            module.two().one,
            module.eval_main(),
        ]):
            for file in (source, self.at / "tray.step"):
                with self.subTest(number=number, file=file.name):
                    self.refused(lambda: design.export_stl(str(file)), file)

    def test_the_other_files_of_a_design_stay(self) -> None:
        source = self.design("tray.step")
        (self.at / "part.step").write_text("a component")
        step = self.at / "tray.step"
        step.write_text(step.read_text().replace(
            "ENDSEC;\nEND-ISO",
            "#90001=DOCUMENT_FILE('part.step','',$,#90002,'',$);\nENDSEC;\nEND-ISO",
        ))
        (self.at / "datum.toml").write_text("")
        (self.at / "datum-names.toml").write_text("")
        design = datum.import_datum(str(source)).tray()
        for name in ("part.step", "datum.toml", "datum-names.toml"):
            path = self.at / name
            with self.subTest(name=name):
                self.refused(lambda: design.export_stl(str(path)), path)

    def test_a_python_source_stays(self) -> None:
        script = self.at / "spacer.py"
        script.write_text(
            "from datum import box, mm, part\n\n\n@part\ndef spacer(w=10 * mm):\n    return box(w, w, w)\n"
        )
        space: dict = {}
        exec(compile(script.read_text(), str(script), "exec"), space)
        design = space["spacer"](w=12 * mm)
        self.refused(lambda: design.export_stl(str(script)), script)
        self.assertGreater(design.export_stl(str(self.at / "spacer.stl")), 0)

    def test_what_is_no_file_of_the_design_is_written_over(self) -> None:
        design = datum.load(str(self.design("blank.step")))
        for number, write in enumerate(self.writers(design, self.at / "tray.stl")):
            (self.at / "tray.stl").write_text("an earlier export")
            write()
            with self.subTest(number=number):
                self.assertNotEqual((self.at / "tray.stl").read_bytes(), b"an earlier export")


if __name__ == "__main__":
    unittest.main()
