"""What Python does not write: a file over one that the design was made from, and with `export_parts`
what `datum export` refuses."""

from __future__ import annotations

import hashlib
import os
import tempfile
import unittest
import warnings
from pathlib import Path

import datum
from datum import mm

REPO_ROOT = Path(__file__).resolve().parents[3]
SUMS = REPO_ROOT / "crates/datum-cli/tests/golden/snapshots/export_bytes_auto_occt_8.0.2-rust.snap"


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

    def test_the_fusion_export_stays_in_its_folder(self) -> None:
        @datum.part
        def plate(width=30 * mm):
            return datum.box(width, 20 * mm, 5 * mm)

        design = plate()
        beside = self.at / "bracket.ts"
        beside.write_text("mine")
        for stem in ("../bracket", str(self.at / "bracket"), "..", ""):
            with self.subTest(stem=stem), self.assertRaisesRegex(ValueError, "without a folder"):
                design.export_fusion(str(self.at / "out"), stem=stem)
        self.assertEqual(beside.read_text(), "mine")
        written = design.export_fusion(str(self.at / "out"), stem="bracket").files
        self.assertEqual({Path(file).parent for file in written}, {self.at / "out"})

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


def example(name: str, *changes: tuple[str, str]) -> str:
    text = (REPO_ROOT / "examples" / f"{name}.datum").read_text()
    for old, new in changes:
        assert old in text, old
        text = text.replace(old, new)
    return text


# The machines of crates/datum-cli/tests/cli_joints.rs and cli_no_way.rs.
def ball_pair(cup: str = "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock)") -> str:
    return f"""fn main() {{
        process fdm;
        let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
        let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
        let cup = {cup};
        cup.material = pla;
        let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
        let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
        hanger.material = pla;
        joint(sock, ball);
        emit assembly(cup, hanger);
    }}"""


def sleeve_on_a_post(more: str = "") -> str:
    return f"""struct Seat {{ d: Length }}
    fn bar(w: Length, z0: Length, z1: Length) -> Solid {{
        return move(extrude(rect_profile(w, w), z1 - z0, datum_z()), 56mm, 0mm, z0);
    }}
    fn main() {{
        process fdm;
        let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
        let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
        let top = 4mm + j.receiver_bottom + j.mover_top;
        let cup = fuse(move(box(66mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, bar(12mm, 0mm, 60mm), bar(15mm, 57mm, 60mm){more});
        cup.material = pla;
        let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
        let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, top), ball);
        hanger.material = pla;
        joint(sock, ball);
        let sleeve = cut(bar(20mm, 4mm, 16mm), bar(12.6mm, 3mm, 17mm));
        let at = move(cylinder(1mm, 1mm, datum_z()), 56mm, 8mm, 4mm);
        glue(provide(cup.top, Seat {{ d: 1mm }}, at), provide(sleeve.foot, Seat {{ d: 1mm }}, at));
        emit assembly(cup, hanger, sleeve);
    }}"""


def lid_on_a_base(limit: str) -> str:
    """Two plates with marks 5 mm apart, which have to be `limit` apart at most."""
    return f"""struct Seat {{ d: Length }}
    fn main() {{
        process fdm;
        let base = box(20mm, 20mm, 2mm);
        let lid = move(box(20mm, 20mm, 2mm), 0mm, 0mm, 2mm);
        let o = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 2mm);
        glue(provide(base.g, Seat {{ d: 1mm }}, o), provide(lid.g, Seat {{ d: 1mm }}, o));
        let a = provide(base.a, Seat {{ d: 1mm }}, o);
        let b = provide(lid.b, Seat {{ d: 1mm }}, move(o, 5mm, 0mm, 0mm));
        obligation(point_distance(a, b) <= {limit}, fdm);
        emit assembly(base, lid);
    }}"""


# A pocket from below: no laser can cut that.
POCKET = """fn main() {
    process laser_cut;
    let panel = cut(box(20mm, 10mm, 3mm), move(box(2mm, 2mm, 2mm), 5mm, 5mm, 2mm));
    emit panel;
}"""

# The chain is threaded in, and on its way round an idler runs into a stop.
THREADED = (
    ("0mm, slide);", "38.985mm, slide, thread_from(200mm));"),
    (
        "    let body = fuse(plate, post);",
        "    let stop = move(box(2mm, 6mm, 3mm), l / 2 + 7.2mm, -3mm, floor);\n"
        "    let body = fuse(fuse(plate, post), stop);",
    ),
)

# What the command refuses with exit 1: the code and the last word before the common end.
FAILS = {
    "joint": (
        ball_pair(
            "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), "
            "move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))"
        ),
        "E0735",
        "a retained joint failed its proofs",
    ),
    "mounting order": (
        sleeve_on_a_post(
            ", move(box(20mm, 40mm, 4mm), 0mm, -20mm, 0mm), move(box(20mm, 3mm, top + 9.5mm), 0mm, 17mm, 0mm)"
            ", move(box(20mm, 3mm, top + 9.5mm), 0mm, -20mm, 0mm), move(box(20mm, 40mm, 1mm), 0mm, -20mm, top + 8.5mm)"
        ),
        "E0737",
        "a retained joint failed its proofs",
    ),
    "circulation": (
        example("stand_in_chain", *THREADED),
        "E0759",
        "the threading circulation proof failed",
    ),
    "place": (lid_on_a_base("1mm"), "D0001", "a part is not where it is required to be"),
    "force": (
        example("compression_spring", ("= 39N", "= 40N")),
        "D0001",
        "a spring check failed",
    ),
    "spring in its motion": (
        example(
            "compression_spring_travel",
            ("28mm, 32mm, at", "17mm, 32mm, at"),
            ("    let pressed = plunger_fixture(28mm);\n", ""),
            ("    emit pressed;\n", ""),
        ),
        "E0833",
        "a spring check failed",
    ),
}

# What it refuses with exit 3, and writes with `--allow-indeterminate`.
UNDECIDED = {
    "mounting order": (sleeve_on_a_post(), "W0721", "a retained joint's proof"),
    "force": (
        example("compression_spring", ("= 39N", "= 39.794922N")),
        "D0002",
        "a spring check is INDETERMINATE",
    ),
    # (Python has no `--fem`.)
    "FEM": (
        (REPO_ROOT / "crates/datum-cli/tests/fixtures/spring-review-p3e/coil_fem.datum").read_text(),
        "W0833",
        "a spring check is INDETERMINATE",
    ),
}


# One link of a chain, its socket and ball built in: nothing here proves the joint.
LINK = """fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let ball = move(j.ball, 30mm, 0mm, 4mm);
    let link = fuse(move(box(40mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, ball);
    link.material = pla;
    emit link;
}"""

# The second deliverable cannot be built: its hole misses it.
SECOND = """fn main() {
    process fdm;
    let good = box(10mm, 10mm, 10mm);
    let bad = cut(box(10mm, 10mm, 10mm), move(box(1mm, 1mm, 1mm), 100mm, 0mm, 0mm));
    emit good;
    emit bad;
}"""


class TestVerify(unittest.TestCase):
    """`verify().passed` is no more than `datum verify` says."""

    def test_what_the_command_does_not_pass(self) -> None:
        for source, why in ((LINK, "INDETERMINATE"), (POCKET, "E0512"), (SECOND, "E0468")):
            for parametric in (True, False):
                with self.subTest(why=why, parametric=parametric):
                    said = datum.compile(source, parametric=parametric).verify()
                    self.assertFalse(said.passed)
                    self.assertIn(why, "\n".join(said.failures))

    def test_two_good_deliverables_pass(self) -> None:
        source = SECOND.replace("100mm, 0mm, 0mm", "2mm, 2mm, 9.5mm")
        said = datum.compile(source, parametric=False).verify()
        self.assertTrue(said.passed, said.failures)


class TestGate(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.at = Path(folder.name).resolve()
        cache = os.environ.get("DATUM_GATE_CACHE")
        self.addCleanup(self.environ, "DATUM_GATE_CACHE", cache)
        self.environ("DATUM_GATE_CACHE", "off")

    def environ(self, name: str, value: str | None) -> None:
        if value is None:
            os.environ.pop(name, None)
        else:
            os.environ[name] = value

    def refused(self, design: datum.Design, code: str, why: str, **options) -> str:
        """The command's code and text, and not one byte is written: neither into a folder with earlier
        files of the same names nor into a new one."""
        earlier = self.at / "earlier"
        earlier.mkdir(exist_ok=True)
        for body in design.bodies():
            for suffix in (".step", ".stl"):
                (earlier / f"{body.name}{suffix}").write_text("an earlier export")
        before = tree(self.at)
        said = set()
        for out, kind in (("earlier", "both"), ("new", "step")):
            with self.assertRaises(RuntimeError) as refusal:
                design.export_parts(str(self.at / out), format=kind, **options)
            said.add(str(refusal.exception))
            self.assertEqual(tree(self.at), before)
        (text,) = said
        self.assertIn(f"[{code}]", text)
        self.assertIn(why, text)
        return text

    def test_what_fails_is_not_written(self) -> None:
        for gate, (source, code, why) in FAILS.items():
            with self.subTest(gate=gate):
                design = datum.compile(source)
                self.assertTrue(design.check().accepted)
                text = self.refused(design, code, f"error: {why}")
                self.assertTrue(
                    text.endswith("error: the design was refused before writing — nothing was written"), text
                )

    def test_what_fails_is_not_written_on_demand_either(self) -> None:
        for gate in ("joint", "place", "force"):
            with self.subTest(gate=gate):
                source, code, why = FAILS[gate]
                self.refused(datum.compile(source), code, why, allow_indeterminate=True)

    def test_what_is_undecided_is_written_on_demand(self) -> None:
        for gate, (source, code, why) in UNDECIDED.items():
            with self.subTest(gate=gate):
                self.undecided(datum.compile(source), code, why)
        # Without a kernel no joint is proven.
        self.environ("DATUM_JOINT_KERNEL", "off")
        self.addCleanup(self.environ, "DATUM_JOINT_KERNEL", None)
        design = datum.compile(ball_pair())
        self.undecided(design, "W0721", "a retained joint's proof")
        self.environ("DATUM_JOINT_KERNEL", None)
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            files = design.export_parts(str(self.at / "proven"), format="both")
        # The files are the same, proven or not.
        for name, path in files.items():
            self.assertEqual(Path(path).read_bytes(), (self.at / "on demand" / name).read_bytes(), name)

    def undecided(self, design: datum.Design, code: str, why: str) -> None:
        self.assertIn("--allow-indeterminate", self.refused(design, code, why))
        with self.assertWarnsRegex(UserWarning, "writing anyway") as told:
            files = design.export_parts(
                str(self.at / "on demand"), format="both", allow_indeterminate=True
            )
        self.assertIn(f"[{code}]", str(told.warning))
        self.assertEqual(told.filename, __file__)
        self.assertGreater(len(files), 1)
        for path in files.values():
            self.assertGreater(Path(path).stat().st_size, 84)

    def test_a_plate_that_no_laser_can_cut_is_not_written(self) -> None:
        text = self.refused(datum.compile(POCKET), "E0512", "invalid laser plate `panel`")
        self.assertEqual(self.refused(datum.compile(POCKET), "E0512", "", allow_indeterminate=True), text)
        through = datum.compile(POCKET.replace("5mm, 2mm)", "5mm, -1mm)").replace("2mm, 2mm, 2mm", "2mm, 2mm, 9mm"))
        self.assertEqual(len(through.export_parts(str(self.at / "cut"), format="step")), 1)

    def test_a_requirement_on_the_built_geometry_is_not_asked(self) -> None:
        """`verify()` measures it; the command does after it has written."""
        design = datum.compile("""fn main() {
            process fdm;
            let cube = box(10mm, 10mm, 10mm);
            obligation(volume(cube) <= 1mm * 1mm * 1mm, fdm);
            emit cube;
        }""")
        self.assertFalse(design.verify().passed)
        self.assertEqual(len(design.export_parts(str(self.at / "out"))), 1)

    def test_a_name_that_is_not_registered_reaches_no_file(self) -> None:
        source = self.at / "design" / "d.datum"
        source.parent.mkdir()
        source.write_text("""
            pub fn plate(w: Length = 20mm) -> Solid {
                let plate = box(w, 20mm, 2mm);
                plate.name = "3-001_Plate";
                return plate;
            }
            fn main() { process fdm; emit plate(); }
        """)
        (self.at / "design" / "datum.toml").write_text(
            '[naming]\npattern = "{rang}-{nummer}_{text}"\nkey = ["nummer"]\n'
            '[field.rang]\ntitle = "Rang"\nchoices = ["3"]\n'
            '[field.nummer]\ntitle = "Number"\ndigits = 3\n'
            '[field.text]\ntitle = "Text"\ntext = true\n'
        )
        registry = self.at / "design" / "datum-names.toml"

        def designs() -> list[datum.Design]:
            module = datum.import_datum(str(source))
            return [
                datum.load(str(source)),
                datum.load(str(source), parametric=False),
                module.eval_main(),
                module.plate(w=30 * mm),
            ]

        for design in designs():
            self.refused(design, "E0209", "1 part name is not in the registry")
        entry = '[[name]]\nname = "3-001_Plate"\npart = "{part}"\nstatus = "active"\n'
        registry.write_text(entry.format(part="d.datum:other:plate"))
        for design in designs():
            self.refused(design, "E0208", "3-001_Plate")
        registry.write_text(entry.format(part="d.datum:plate:plate"))
        # From another folder than the one it was loaded in.
        here = os.getcwd()
        self.addCleanup(os.chdir, here)
        os.chdir(source.parent)
        by_name = datum.load("d.datum")
        os.chdir(here)
        for number, design in enumerate([*designs(), by_name]):
            files = design.export_parts(str(self.at / f"out{number}"))
            self.assertEqual(list(files), ["3-001_Plate"])
        source.write_text(source.read_text().replace("3-001_Plate", "4-001_Plate"))
        for design in designs():
            self.refused(design, "E0206", "4-001_Plate")

    def test_what_passes_has_the_bytes_of_the_command(self) -> None:
        """Against the sums that the command's own test holds its files to."""
        sums: dict[str, dict[str, str]] = {}
        for line in SUMS.read_text().splitlines():
            if len(row := line.split("  ")) == 3 and row[1].endswith((".step", ".stl")):
                sums.setdefault(row[0], {})[row[1]] = row[2]
        for name in (
            "bolted_assembly",
            "compression_spring.datum",
            "dovetail_split_block.datum",
            "gear_pair",
            "laser_plate_stack.datum",
            "panel_mount_nut.datum",
            "printed_living_hinge.datum",
        ):
            with self.subTest(name=name):
                design = datum.load(str(REPO_ROOT / "examples" / name))
                files = design.export_parts(str(self.at / name), format="both", deflection=0.01)
                written = {
                    file: hashlib.sha256(Path(path).read_bytes()).hexdigest() for file, path in files.items()
                }
                # (The STEP of a whole mechanism is the command's alone.)
                parts = {file for file in sums[name] if f"{Path(file).stem}.stl" in sums[name]}
                self.assertEqual(written, {file: sums[name][file] for file in parts})


if __name__ == "__main__":
    unittest.main()
