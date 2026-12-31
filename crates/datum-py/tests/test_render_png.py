"""Comprehensive tests for `Design.render_png`, `Body.render_png`, and `datum.render_png`."""

from __future__ import annotations

import os
import struct
import tempfile
import time
import unittest
import zlib
from pathlib import Path

import datum
from datum import mm

PNG_SIG = b"\x89PNG\r\n\x1a\n"

PLATE_WITH_BORE_SRC = """
fn main() {
    process fdm;
    let block = box(24mm, 14mm, 8mm);
    let bore = move(cylinder(6mm, 12mm, datum_z()), 12mm, 7mm, -2mm);
    let step = move(box(8mm, 14mm, 4mm), 16mm, 0mm, 8mm);
    let part = fuse(cut(block, bore), step);
    part.material = pla;
    emit part;
}
"""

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


def parse_png(data: bytes) -> tuple[int, int, int, bytes]:
    """Verify PNG signature/CRCs and return `(width, height, color_type, raw_pixels)`."""
    if not data.startswith(PNG_SIG):
        raise AssertionError(f"invalid PNG signature: {data[:8]!r}")
    pos = 8
    width = height = color_type = 0
    idat_chunks: list[bytes] = []
    saw_iend = False
    while pos < len(data):
        length = struct.unpack(">I", data[pos : pos + 4])[0]
        kind = data[pos + 4 : pos + 8]
        payload = data[pos + 8 : pos + 8 + length]
        crc_stored = struct.unpack(">I", data[pos + 8 + length : pos + 12 + length])[0]
        crc_calc = zlib.crc32(kind + payload) & 0xFFFFFFFF
        if crc_stored != crc_calc:
            raise AssertionError(f"CRC mismatch on chunk {kind!r}")
        if kind == b"IHDR":
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
                ">IIBBBBB", payload
            )
            if (bit_depth, comp, filt, interlace) != (8, 0, 0, 0):
                raise AssertionError(
                    f"unexpected IHDR format: {(bit_depth, comp, filt, interlace)}"
                )
        elif kind == b"IDAT":
            idat_chunks.append(payload)
        elif kind == b"IEND":
            saw_iend = True
            break
        pos += 12 + length

    if not saw_iend:
        raise AssertionError("PNG missing IEND chunk")
    bpp = 3 if color_type == 2 else 1 if color_type == 0 else -1
    if bpp < 0:
        raise AssertionError(f"unexpected color_type={color_type}")
    raw_scanlines = zlib.decompress(b"".join(idat_chunks))
    stride = 1 + width * bpp
    if len(raw_scanlines) != height * stride:
        raise AssertionError(
            f"decompressed scanlines length {len(raw_scanlines)} != {height * stride}"
        )
    pixels = bytearray()
    for y in range(height):
        row_start = y * stride
        if raw_scanlines[row_start] != 0:
            raise AssertionError(f"unexpected filter byte {raw_scanlines[row_start]} on row {y}")
        pixels.extend(raw_scanlines[row_start + 1 : row_start + stride])
    return width, height, color_type, bytes(pixels)


def count_non_white_pixels(
    width: int,
    height: int,
    color_type: int,
    pixels: bytes,
    *,
    skip_top_rows: int = 30,
) -> int:
    """Count non-white pixels below the top label strip so geometry (not just labels) is verified."""
    bpp = 3 if color_type == 2 else 1
    non_white = 0
    start_row = min(skip_top_rows, height // 4)
    for y in range(start_row, height):
        row_base = y * width * bpp
        if bpp == 3:
            for x in range(width):
                i = row_base + x * 3
                if pixels[i] < 250 or pixels[i + 1] < 250 or pixels[i + 2] < 250:
                    non_white += 1
        else:
            for x in range(width):
                if pixels[row_base + x] < 250:
                    non_white += 1
    return non_white


class TestRenderPng(unittest.TestCase):
    """End-to-end tests for offscreen and wireframe PNG rendering."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.part_design = datum.compile(PLATE_WITH_BORE_SRC)
        cls.asm_design = datum.compile(BOLTED_ASM_SRC)

    def test_default_four_view_bytes_and_file_paths(self) -> None:
        t0 = time.perf_counter()
        raw = self.part_design.render_png(width=480, height=360)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        self.assertIsInstance(raw, bytes)
        w, h, ctype, pixels = parse_png(raw)
        self.assertEqual((w, h, ctype), (480, 360, 2))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 1000)

        # Determinism: second render produces identical bytes (and reuses cached Painter + meshes)
        t1 = time.perf_counter()
        raw2 = self.part_design.render_png(width=480, height=360)
        elapsed2_ms = (time.perf_counter() - t1) * 1000.0
        self.assertEqual(raw, raw2)
        self.assertGreater(elapsed_ms, 0.0)
        self.assertGreaterEqual(elapsed2_ms, 0.0)

        # Write to str path and pathlib.Path (creating nested parent directories)
        with tempfile.TemporaryDirectory() as tmpdir:
            str_out = os.path.join(tmpdir, "nested", "a", "part.png")
            ret_str = self.part_design.render_png(str_out, width=480, height=360)
            self.assertIsInstance(ret_str, str)
            self.assertTrue(os.path.isfile(ret_str))
            self.assertEqual(Path(ret_str).read_bytes(), raw)

            path_out = Path(tmpdir) / "nested" / "b" / "part_pathlib.png"
            ret_path = self.part_design.render_png(path_out, width=480, height=360)
            self.assertIsInstance(ret_path, str)
            self.assertEqual(Path(ret_path).resolve(), path_out.resolve())
            self.assertEqual(path_out.read_bytes(), raw)

    def test_a_file_with_the_name_of_the_scratch_file_stays(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            mine = [Path(folder, f".view.png.datum_tmp_{os.getpid()}_{n}") for n in range(200)]
            for path in mine:
                path.write_text("mine")
            self.part_design.render_png(str(Path(folder, "view.png")), views="iso", width=64, height=48)
            self.assertEqual([path.read_text() for path in mine], ["mine"] * len(mine))
            self.assertEqual(len(os.listdir(folder)), len(mine) + 1)

    def test_single_named_views_and_custom_vectors(self) -> None:
        # All named views
        iso_png = self.part_design.render_png(views="iso", width=320, height=240)
        top_png = self.part_design.render_png(views="top", width=320, height=240)
        front_png = self.part_design.render_png(views="front", width=320, height=240)
        iso_back_png = self.part_design.render_png(views="iso-back", width=320, height=240)
        iso_back_2 = self.part_design.render_png(views="iso_back", width=320, height=240)
        self.assertEqual(iso_back_png, iso_back_2)
        self.assertNotEqual(iso_png, top_png)
        self.assertNotEqual(top_png, front_png)
        self.assertNotEqual(iso_png, iso_back_png)

        for name in ("back", "left", "right", "bottom"):
            data = self.part_design.render_png(views=name, width=200, height=150)
            w, h, ctype, pixels = parse_png(data)
            self.assertEqual((w, h), (200, 150))
            self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 200)

        # Single custom 3-vector (including Z-aligned vector testing non-degenerate up)
        custom_iso = self.part_design.render_png(views=(1.0, -1.0, 1.0), width=320, height=240)
        w, h, ctype, pixels = parse_png(custom_iso)
        self.assertEqual((w, h), (320, 240))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 500)

        custom_z = self.part_design.render_png(views=(0.0, 0.0, 1.0), width=240, height=180)
        w, h, ctype, pixels = parse_png(custom_z)
        self.assertEqual((w, h), (240, 180))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 500)

        # Multi-view sequence mixing named strings and custom 3-vectors
        multi = self.part_design.render_png(
            views=["front", "top", (2.0, -1.0, 1.5), (-1.0, -2.0, 1.0), "iso_back"],
            width=450,
            height=300,
        )
        w, h, ctype, pixels = parse_png(multi)
        self.assertEqual((w, h), (450, 300))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 1000)

    def test_section_specs_strings_quantities_and_oblique_normals(self) -> None:
        uncut = self.part_design.render_png(views="iso", width=320, height=240)
        cut_str = self.part_design.render_png(views="iso", section="z=3", width=320, height=240)
        cut_mm_str = self.part_design.render_png(
            views="iso", section="Z=3mm", width=320, height=240
        )
        cut_qty = self.part_design.render_png(
            views="iso", section=("z", 3 * mm), width=320, height=240
        )
        cut_neg = self.part_design.render_png(views="iso", section="-z=3", width=320, height=240)
        cut_neg_tup = self.part_design.render_png(
            views="iso", section=("-z", 3.0), width=320, height=240
        )
        cut_oblique = self.part_design.render_png(
            views="iso", section=((1.0, 1.0, 0.0), 10.0), width=320, height=240
        )

        # Equivalent specs produce identical bytes
        self.assertEqual(cut_str, cut_mm_str)
        self.assertEqual(cut_str, cut_qty)
        self.assertEqual(cut_neg, cut_neg_tup)

        # Cutting and flipping the cut side produce distinct non-blank pictures
        self.assertNotEqual(uncut, cut_str)
        self.assertNotEqual(uncut, cut_neg)
        self.assertNotEqual(cut_str, cut_neg)
        self.assertNotEqual(uncut, cut_oblique)

        for img in (cut_str, cut_neg, cut_oblique):
            w, h, ctype, pixels = parse_png(img)
            self.assertEqual((w, h), (320, 240))
            self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 300)

    def test_color_by_modes_including_wireframe(self) -> None:
        body_img = self.asm_design.render_png(
            views="iso", color_by="body", width=360, height=270
        )
        flat_img = self.asm_design.render_png(
            views="iso", color_by="flat", width=360, height=270
        )
        plain_img = self.asm_design.render_png(
            views="iso", color_by="plain", width=360, height=270
        )
        self.assertNotEqual(body_img, flat_img)
        self.assertNotEqual(body_img, plain_img)
        self.assertNotEqual(flat_img, plain_img)
        for img in (body_img, flat_img, plain_img):
            w, h, ctype, pixels = parse_png(img)
            self.assertEqual((w, h, ctype), (360, 270, 2))
            self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 500)

        # Wireframe: pure-CPU 4-view orthographic + iso engineering drawing sheet
        wire_img = self.part_design.render_png(color_by="wireframe")
        ww, wh, wtype, wpixels = parse_png(wire_img)
        self.assertGreater(ww, 400)
        self.assertGreater(wh, 300)
        self.assertEqual(wtype, 0)  # grayscale engineering drawing
        self.assertGreater(count_non_white_pixels(ww, wh, wtype, wpixels), 500)

        # Wireframe with axis-aligned section
        wire_sec = self.part_design.render_png(color_by="wireframe", section="z=4")
        sw, sh, stype, spixels = parse_png(wire_sec)
        self.assertGreater(sh, wh)  # sheet grows taller with section view below 4-view block
        self.assertGreater(count_non_white_pixels(sw, sh, stype, spixels), 500)

        # Wireframe rejects oblique section planes clearly
        with self.assertRaises(ValueError):
            self.part_design.render_png(
                color_by="wireframe", section=((1.0, 1.0, 0.0), 5.0)
            )

    def test_include_hardware_and_exclude_filtering(self) -> None:
        with_hw = self.asm_design.render_png(
            views="front", include_hardware=True, width=320, height=240
        )
        without_hw = self.asm_design.render_png(
            views="front", include_hardware=False, width=320, height=240
        )
        self.assertNotEqual(with_hw, without_hw)

        without_top = self.asm_design.render_png(
            views="front",
            include_hardware=False,
            exclude=["top_p"],
            width=320,
            height=240,
        )
        self.assertNotEqual(without_hw, without_top)
        w, h, ctype, pixels = parse_png(without_top)
        self.assertEqual((w, h), (320, 240))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 300)

        # Unknown body name in exclude raises KeyError
        with self.assertRaises(KeyError):
            self.asm_design.render_png(exclude=["does_not_exist"], width=200, height=150)

        # Excluding all remaining bodies raises ValueError
        with self.assertRaises(ValueError):
            self.asm_design.render_png(
                include_hardware=False,
                exclude=["base_p", "top_p"],
                width=200,
                height=150,
            )

    def test_body_render_moved_rotated_and_top_level_render_png(self) -> None:
        body = self.asm_design.body("base_p")
        b_png = body.render_png(views="iso", width=320, height=240)
        top_png = datum.render_png(body, views="iso", width=320, height=240)
        self.assertEqual(b_png, top_png)

        # Body.moved() shifts the body in world space (still auto-framed when uncut,
        # and slices differently at a fixed world Z plane!)
        moved = body.moved(dz=20 * mm)
        cut_orig = body.render_png(views="iso", section="z=4", width=240, height=180)
        cut_moved = moved.render_png(views="iso", section="z=24", width=240, height=180)
        w1, h1, c1, p1 = parse_png(cut_orig)
        w2, h2, c2, p2 = parse_png(cut_moved)
        self.assertEqual((w1, h1), (240, 180))
        self.assertEqual((w2, h2), (240, 180))
        self.assertGreater(count_non_white_pixels(w1, h1, c1, p1), 200)
        self.assertGreater(count_non_white_pixels(w2, h2, c2, p2), 200)

        # Body.rotated() renders cleanly with a different silhouette from the same view
        rot = body.rotated((0, 0, 1), 45 * datum.deg)
        rot_png = rot.render_png(views="front", width=240, height=180)
        orig_front = body.render_png(views="front", width=240, height=180)
        self.assertNotEqual(rot_png, orig_front)

        # Top-level datum.render_png on Design matches Design.render_png
        d_top = datum.render_png(self.part_design, views="iso", width=300, height=225)
        d_meth = self.part_design.render_png(views="iso", width=300, height=225)
        self.assertEqual(d_top, d_meth)

        # Parameterized .datum module call rendered directly
        mod = datum.module_from_source(
            """
            pub fn block(w: Length, h: Length) -> Solid {
                return box(w, 12mm, h);
            }
            """
        )
        d1 = mod.block(w=20 * mm, h=10 * mm)
        d2 = mod.block(w=40 * mm, h=10 * mm)
        p1_bytes = datum.render_png(d1, views="front", width=240, height=180)
        p2_bytes = datum.render_png(d2, views="front", width=240, height=180)
        self.assertNotEqual(p1_bytes, p2_bytes)

    def test_validation_errors(self) -> None:
        # Invalid dimensions
        for bad_w, bad_h in [(0, 100), (-5, 100), (9000, 100), (100, 0), (100, 8193)]:
            with self.assertRaises(ValueError):
                self.part_design.render_png(width=bad_w, height=bad_h)

        # Invalid color_by
        with self.assertRaises(ValueError):
            self.part_design.render_png(color_by="neon", width=200, height=150)

        # Invalid section
        for bad_sec in ["w=5", "z=nan", "z=10km", "z5", ("z",), ((0, 0, 0), 5.0), 123]:
            with self.assertRaises((ValueError, TypeError)):
                self.part_design.render_png(section=bad_sec, width=200, height=150)

        # Invalid views
        for bad_views in [
            "diagonal",
            [],
            (0.0, 0.0, 0.0),
            (float("nan"), 1.0, 0.0),
            ["iso"] * 10,
            b"iso",
        ]:
            with self.assertRaises(ValueError):
                self.part_design.render_png(views=bad_views, width=200, height=150)

        # Invalid top-level target & exclude/frame on Body
        with self.assertRaises(TypeError):
            datum.render_png("not_a_design")  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            datum.render_png(self.asm_design.body("base_p"), exclude=["base_p"])
        with self.assertRaises(ValueError):
            datum.render_png(self.asm_design.body("base_p"), frame="base_p")
        with self.assertRaises(KeyError):
            self.asm_design.render_png(frame="no_such_body", width=200, height=150)
        with self.assertRaises(ValueError):
            self.part_design.render_png(zoom=0.0, width=200, height=150)
        with self.assertRaises(ValueError):
            self.part_design.render_png(zoom=-1.5, width=200, height=150)

    def test_frame_and_zoom_camera_controls(self) -> None:
        full_img = self.asm_design.render_png(
            views="front", include_hardware=False, width=320, height=240
        )
        framed_top = self.asm_design.render_png(
            views="front",
            include_hardware=False,
            frame="top_p",
            width=320,
            height=240,
        )
        framed_list = self.asm_design.render_png(
            views="front",
            include_hardware=False,
            frame=["top_p"],
            width=320,
            height=240,
        )
        zoomed_in = self.asm_design.render_png(
            views="front",
            include_hardware=False,
            zoom=2.0,
            width=320,
            height=240,
        )
        self.assertEqual(framed_top, framed_list)
        self.assertNotEqual(full_img, framed_top)
        self.assertNotEqual(full_img, zoomed_in)
        w, h, ctype, pixels = parse_png(framed_top)
        self.assertEqual((w, h), (320, 240))
        self.assertGreater(count_non_white_pixels(w, h, ctype, pixels), 500)


if __name__ == "__main__":
    unittest.main()
