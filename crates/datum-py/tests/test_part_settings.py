"""What a changed part keeps of its material and print orientation, in `.datum` and in Python alike.

`box(20, 20, 10)` of `pla` (1.24 g/cm³) is 4000 mm³ and 4.96 g.
"""

from __future__ import annotations

import math
import struct
import tempfile
import unittest
from pathlib import Path

import datum
from datum import (
    assembly,
    box,
    chamfer,
    chamfer_in,
    circular_pattern,
    cut_opt,
    cylinder,
    deg,
    fillet,
    fillet_in,
    fuse,
    linear_pattern,
    mirror,
    mm,
    move,
    part,
    rotate,
    shell,
)

PLA = 1.24e-3  # g/mm³
PETG = 1.27e-3
ABS = 1.04e-3

# `box(20, 20, 10)` with every edge rounded or bevelled by 1 mm: the box of 18 x 18 x 8 that is left
# 1 mm inside, a layer on its faces, then the edges (quarter cylinders, or prisms of 0.5 mm²) and the
# corners (the eighths of a ball, or of an octahedron).
CORE = 18 * 18 * 8 + 2 * (18 * 18 + 18 * 8 + 18 * 8)
ROUNDED = CORE + math.pi * (18 + 18 + 8) + 4 / 3 * math.pi
BEVELLED = CORE + 2 * (18 + 18 + 8) + 4 / 3

# A region that holds every edge of the box.
REGION = "move(box(22mm, 22mm, 12mm), -1mm, -1mm, -1mm)"


def region() -> datum.Solid:
    return move(box(22 * mm, 22 * mm, 12 * mm), -1 * mm, -1 * mm, -1 * mm)


# name: `.datum`, Python, the volume left (mm³).
KEPT = {
    "move": ("move(a, 1mm, 2mm, 3mm)", lambda a, t: move(a, 1 * mm, 2 * mm, 3 * mm), 4000),
    "rotate": (
        "rotate(a, 0, 0, 1, 90deg)",
        lambda a, t: rotate(a, axis=(0, 0, 1), angle=90 * deg),
        4000,
    ),
    "cut": ("cut(a, tool)", lambda a, t: a - t, 3000),
    "cut_opt": ("cut_opt(a, tool)", lambda a, t: cut_opt(a, t), 3000),
    "fillet": ("fillet(a, 1mm)", lambda a, t: fillet(a, 1 * mm), ROUNDED),
    "chamfer": ("chamfer(a, 1mm)", lambda a, t: chamfer(a, 1 * mm), BEVELLED),
    "fillet_in": (
        f"fillet_in(a, 1mm, {REGION})",
        lambda a, t: fillet_in(a, 1 * mm, region()),
        ROUNDED,
    ),
    "chamfer_in": (
        f"chamfer_in(a, 1mm, {REGION})",
        lambda a, t: chamfer_in(a, 1 * mm, region()),
        BEVELLED,
    ),
    # Open on top, 1 mm walls and floor.
    "shell": (
        "shell(a, a.face_top, 1mm)",
        lambda a, t: shell(a, ["top"], 1 * mm),
        4000 - 18 * 18 * 9,
    ),
}

NEW = {
    "fuse": ("fuse(a, tool)", lambda a, t: fuse(a, t)),
    "intersect": ("intersect(a, tool)", lambda a, t: a & t),
    "mirror": ("mirror(a, 1, 0, 0)", lambda a, t: mirror(a, (1, 0, 0))),
    "linear_pattern": (
        "linear_pattern(a, 3, 30mm, datum_z())",
        lambda a, t: linear_pattern(a, 3, 30 * mm),
    ),
    "circular_pattern": (
        "circular_pattern(a, 4, 40mm, datum_z())",
        lambda a, t: circular_pattern(a, 4, 40 * mm),
    ),
}


def from_datum(body: str) -> datum.Design:
    return datum.compile(f"fn main() {{ process fdm; {body} }}")


def of_datum(change: str) -> datum.Design:
    return from_datum(
        f"""let a = box(20mm, 20mm, 10mm); a.material = pla;
        let tool = box(10mm, 10mm, 10mm); tool.material = abs;
        emit {change};"""
    )


def of_python(change) -> datum.Design:
    @part
    def changed():
        a = box(20 * mm, 20 * mm, 10 * mm)
        a.material = "pla"
        tool = box(10 * mm, 10 * mm, 10 * mm)
        tool.material = "abs"
        return change(a, tool)

    return changed()


def vertices(stl: bytes) -> list[tuple[float, float, float]]:
    count = int.from_bytes(stl[80:84], "little")
    return [
        struct.unpack_from("<3f", stl, 84 + 50 * t + 12 * corner)
        for t in range(count)
        for corner in (1, 2, 3)
    ]


def bounds(stl: bytes) -> list[tuple[float, float]]:
    return [(round(min(c), 4), round(max(c), 4)) for c in zip(*vertices(stl))]


def heights(stl: bytes) -> set[float]:
    return {round(v[2], 4) for v in vertices(stl)}


class TestMaterialIsKept(unittest.TestCase):
    def assert_mass(self, design: datum.Design, grams: float) -> None:
        self.assertTrue(design.check().accepted, design.check().rendered)
        self.assertAlmostEqual(design.measure().mass_g, grams, delta=2e-3)

    def test_an_operation_that_changes_one_part_keeps_the_material(self) -> None:
        for name, (source, change, volume) in KEPT.items():
            with self.subTest(name, language="datum"):
                self.assert_mass(of_datum(source), volume * PLA)
            with self.subTest(name, language="python"):
                self.assert_mass(of_python(change), volume * PLA)

    def test_bore_hole_keeps_the_material(self) -> None:
        # A ring of 20 mm outside and 10 mm inside, 10 mm high.
        ring = math.pi * (10**2 - 5**2) * 10

        @part
        def python():
            a = cylinder(20 * mm, 10 * mm)
            a.material = "pla"
            return datum.bore_hole(a, 10 * mm)

        source = """let a = cylinder(20mm, 10mm, datum_z()); a.material = pla;
            emit bore_hole(a, 10mm, datum_z());"""
        self.assert_mass(from_datum(source), ring * PLA)
        self.assert_mass(python(), ring * PLA)

    def test_an_operation_that_makes_a_new_part_has_none(self) -> None:
        for name, (source, change) in NEW.items():
            with self.subTest(name, language="datum"):
                self.assertIsNone(of_datum(source).measure().mass_g)
            with self.subTest(name, language="python"):
                self.assertIsNone(of_python(change).measure().mass_g)

    def test_the_tool_of_a_cut_gives_nothing(self) -> None:
        self.assertIsNone(
            from_datum(
                """let tool = box(10mm, 10mm, 10mm); tool.material = pla;
                emit cut(box(20mm, 20mm, 10mm), tool);"""
            )
            .measure()
            .mass_g
        )

        @part
        def python():
            tool = box(10 * mm, 10 * mm, 10 * mm)
            tool.material = "pla"
            return box(20 * mm, 20 * mm, 10 * mm) - tool

        self.assertIsNone(python().measure().mass_g)

    def test_one_part_used_three_times_with_one_override(self) -> None:
        source = """let a = box(20mm, 20mm, 10mm);
            let b = move(a, 30mm, 0mm, 0mm);
            let c = move(a, 60mm, 0mm, 0mm);
            c.material = petg;
            a.material = pla;
            emit assembly(a, b, c);"""

        @datum.assembly
        def python():
            a = box(20 * mm, 20 * mm, 10 * mm)
            b = move(a, 30 * mm)
            c = move(a, 60 * mm)
            c.material = "petg"
            a.material = "pla"
            return assembly(a=a, b=b, c=c)

        for design in (from_datum(source), python()):
            self.assertAlmostEqual(design.measure().mass_g, 4000 * (2 * PLA + PETG), delta=2e-3)
            self.assertEqual(sorted(b.material for b in design.bodies()), ["petg", "pla", "pla"])

    def test_a_list_of_copies(self) -> None:
        source = """let a = box(20mm, 20mm, 10mm); a.material = pla;
            let row = [move(a, i * 30mm, 0mm, 0mm) for i in 1..4];
            emit assembly(a, ..row);"""

        @datum.assembly
        def python():
            a = box(20 * mm, 20 * mm, 10 * mm)
            a.material = "pla"
            row = [move(a, i * 30 * mm) for i in range(1, 4)]
            return assembly(a, *row)

        for design in (from_datum(source), python()):
            self.assertAlmostEqual(design.measure().mass_g, 4 * 4000 * PLA, delta=2e-3)

    def test_the_material_on_the_changed_part_wins(self) -> None:
        @part
        def python():
            a = box(20 * mm, 20 * mm, 10 * mm)
            a.material = "pla"
            b = move(a, 30 * mm)
            b.material = "abs"
            return b

        source = """let a = box(20mm, 20mm, 10mm); a.material = pla;
            let b = move(a, 30mm, 0mm, 0mm); b.material = abs; emit b;"""
        self.assert_mass(from_datum(source), 4000 * ABS)
        self.assert_mass(python(), 4000 * ABS)

    def test_a_kept_material_beats_that_of_the_assembly(self) -> None:
        # The moved box is `pla`; the other one, of 1000 mm³, gets the assembly's `petg`.
        design = from_datum(
            """let a = box(20mm, 20mm, 10mm); a.material = pla;
            let rig = assembly(move(a, 30mm, 0mm, 0mm), box(10mm, 10mm, 10mm));
            rig.material = petg;
            emit rig;"""
        )
        self.assertAlmostEqual(design.measure().mass_g, 4000 * PLA + 1000 * PETG, delta=2e-3)

    def test_weight_of_a_changed_part(self) -> None:
        # 4.96 g x 9.80665 m/s² = 0.048641 N.
        def weighed(limits: str) -> bool:
            # What is milled is solid, so its weight is exact.
            return from_datum(
                f"""let a = box(20mm, 20mm, 10mm); a.material = pla; a.process = cnc_mill;
                let b = move(a, 30mm, 0mm, 0mm); {limits} emit b;"""
            ).verify().passed

        self.assertTrue(
            weighed("obligation(weight(b) <= 0.04865N, fdm); obligation(weight(b) >= 0.04863N, fdm);")
        )
        self.assertFalse(weighed("obligation(weight(b) <= 0.04863N, fdm);"))

    def test_fillet_in_and_chamfer_in_keep_the_name(self) -> None:
        for change in (fillet_in, chamfer_in):

            @part
            def named():
                a = box(20 * mm, 20 * mm, 10 * mm)
                a.name = "lid"
                return change(a, 1 * mm, region())

            with self.subTest(change.__name__), tempfile.TemporaryDirectory() as tmp:
                self.assertEqual(list(named().export_parts(tmp)), ["lid"])


class TestPrintOrientationIsKept(unittest.TestCase):
    # A bar of 10 x 20 x 30 mm, printed with its +X up, and a notch of 2 mm at that end. Printed, it
    # is 10 mm high, lies on its x = 0 face and has the notch on top.
    BAR = """fn bar() -> Solid {
            let b = box(10mm, 20mm, 30mm);
            b.print_up = (1, 0, 0);
            return b;
        }
        fn notch() -> Solid { return move(box(2mm, 4mm, 4mm), 8mm, 0mm, 0mm); }
    """

    def test_through_move_rotate_and_cut(self) -> None:
        # (Only `.datum` can write `print_up`.)
        flat = [(-30, 0), (0, 20), (0, 10)]
        # The bounds on the bed, and the heights of the corners.
        cases = {
            "move(bar(), 7mm, 2mm, 5mm)": ([(-35, -5), (2, 22), (0, 10)], {0, 10}),
            # Turned about Z, then +Y up: X stays, Y is -Z, Z is Y.
            "rotate(bar(), 0, 0, 1, 90deg)": ([(-20, 0), (-30, 0), (0, 10)], {0, 10}),
            "cut(bar(), notch())": (flat, {0, 8, 10}),
            "rotate(cut(bar(), notch()), 0, 0, 1, 90deg)": (
                [(-20, 0), (-30, 0), (0, 10)],
                {0, 8, 10},
            ),
        }
        for source, (want, levels) in cases.items():
            with self.subTest(source):
                design = datum.compile(f"{self.BAR} fn main() {{ process fdm; emit {source}; }}")
                stl = design.to_stl_bytes()
                self.assertEqual(bounds(stl), want)
                self.assertEqual(heights(stl), levels)

    def test_the_parts_of_a_turned_group(self) -> None:
        design = from_datum(
            """let a = box(10mm, 20mm, 30mm);
            let b = move(box(10mm, 20mm, 30mm), 40mm, 0mm, 0mm);
            let pair = union(a, b);
            pair.material = pla;
            pair.print_up = (1, 0, 0);
            emit rotate(pair, 0, 0, 1, 90deg);"""
        )
        self.assertAlmostEqual(design.measure().mass_g, 2 * 6000 * PLA, delta=2e-3)
        with tempfile.TemporaryDirectory() as tmp:
            files = design.export_parts(tmp)
            self.assertTrue(files)
            for path in files.values():
                x, y, z = bounds(Path(path).read_bytes())
                # From x = 0 of `a` to x = 50 of `b` is up.
                self.assertEqual(z, (0, 50))
                self.assertEqual(sorted(end - start for start, end in (x, y)), [20, 30])


if __name__ == "__main__":
    unittest.main()
