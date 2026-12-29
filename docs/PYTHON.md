# datum CAD for Python

Use datum's Rust compiler, dimensional algebra, symbolic parameter tracker, exact B-rep kernel, and assembly verifier directly from Python — either by **calling `.datum` files as Python modules** or by **authoring parametric parts and mechanisms in Python**.

```sh
# Build / install in editable mode from this repo
uv venv .venv
VIRTUAL_ENV=$PWD/.venv uvx maturin develop --manifest-path crates/datum-py/Cargo.toml
```

---

## 1. Calling `.datum` functions from Python

`datum.import_datum(path)` loads a `.datum` file (or module directory) and exposes every top-level function as a callable Python attribute — no `fn main()` or `emit` required. `datum.module_from_source(src)` does the same from an in-memory string.

```python
import datum
from datum import mm, deg

mod = datum.import_datum("examples/gripper.datum")

# Introspect exported functions and signatures
print(mod.functions)                  # ['mark', 'finger', 'gripper', ...]
print(mod.get_function("gripper").signature)

# Call part / assembly functions -> returns a Design
d = mod.gripper(opening=25 * mm)
assert d.check().accepted
assert d.check_assembly().passed

# Call pure math / helper functions -> returns Quantity, float, list, tuple, or DatumStruct
math_mod = datum.module_from_source("""
    fn pitch_diameter(m: Length, z: Count) -> Length { return m * z; }
    struct GearSpec { pd: Length, od: Length }
    fn spec(m: Length, z: Count) -> GearSpec {
        return GearSpec { pd: m * z, od: m * (z + 2) };
    }
""")
pd = math_mod.pitch_diameter(2 * mm, 24)      # Quantity(48mm)
info = math_mod.spec(m=2 * mm, z=24)          # DatumStruct(GearSpec)
assert info.od.in_mm() == 52.0
```

- **Passing `Design` outputs between calls**: any `.datum` function that accepts a `Solid` accepts a `Design` returned by an earlier call in the same module (or from Python).
- **Context overrides**: pass `context={"process": "fdm", ...}` (or parameter overrides on `datum.load` / `datum.compile`) to evaluate under alternate manufacturing/context settings without editing the `.datum` source.
- **Unit-testing `.datum` designs with `pytest` / `unittest`**:

```python
import pytest
import datum
from datum import mm

mod = datum.import_datum("examples/gripper.datum")

@pytest.mark.parametrize("opening_mm", [5, 30, 60])
def test_gripper_sweep(opening_mm: float) -> None:
    d = mod.gripper(opening=opening_mm * mm)
    assert d.check().accepted, d.check().rendered
    rep = d.check_assembly()
    assert rep.passed, rep.rendered
    assert rep.collisions_failed == 0
    assert rep.motion_status == "PASS"
```

For full-file `fn main() { emit ...; }` execution with CLI-style parameter overrides, `datum.load(path, overrides=...)` and `datum.compile(source, overrides=...)` return a `Design` directly.

---

## 2. Authoring parts & assemblies in Python

Wrap modeling functions with `@part` or `@assembly`. Numeric arguments automatically become tracked symbolic parameters in datum's `ExprArena`; arithmetic, math (`sin`, `cos`, `sqrt`, `min_qty`, `max_qty`), `if` branches, and `require()`/`ensure()` are tracked on every IR slot and map back to exact `file.py:line` spans.

```python
from datum import (
    part, box, centered_box, cylinder, hole, move, rotate,
    require, obligation, mass, volume, mm, deg, g,
)

@part
def bracket(width=80 * mm, thickness=5 * mm, hole_d=6 * mm):
    require(thickness >= 3 * mm)
    body = centered_box(width, 40 * mm, thickness)
    body.material = "pla"
    body.name = "bracket"

    # Through-hole automatically adapts to `thickness` while staying symbolic
    for x in [-width / 2 + 10 * mm, width / 2 - 10 * mm]:
        body -= hole(diameter=hole_d, at=(x, 0 * mm))

    boss = move(cylinder(radius=8 * mm, height=12 * mm), dz=thickness)
    body = body | boss
    obligation(mass(body) <= 60 * g)
    return body

d = bracket(width=90 * mm)
assert d.verify().passed
```

### Coordinate frames & ergonomic conventions

- **Units everywhere**: `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `t`, `kg`, `g`, `s`, `count`. Dimension mismatches (`10*mm + 20*deg`) raise `ValueError` immediately. Use `q.in_mm()`, `q.in_deg()`, `q.in_grams()`, `q.in_kg()` to extract floats.
- **Diameter vs. radius**: positional arguments are **diameters** (matching `.datum`). Keyword `radius=` is accepted wherever a diameter is taken — never pass both:
  - `cylinder(10 * mm, 20 * mm)` == `cylinder(diameter=10 * mm, height=20 * mm)` == `cylinder(radius=5 * mm, height=20 * mm)`
  - `sphere(10 * mm)` == `sphere(diameter=10 * mm)` == `sphere(radius=5 * mm)`
  - `circle_profile(10 * mm)` == `circle_profile(radius=5 * mm)`
  - `hole(6 * mm, at=(x, y))` == `hole(radius=3 * mm, at=(x, y))`
  - `cone(base_diameter, top_diameter, height)` takes diameters; base on `Z = 0`, top at `Z = height`.
- **`box` vs. `centered_box`**:
  - `box(dx, dy, dz)` spans `(0, 0, 0)` to `(dx, dy, dz)` (min corner at origin).
  - `centered_box(dx, dy, dz)` is centered in X and Y (`[-dx/2, dx/2] × [-dy/2, dy/2]`) with base at `Z = 0`.
- **Transforms accept scalar, tuple, or keyword forms**:
  - `move(s, dx, dy, dz)` | `move(s, (dx, dy, dz))` | `move(s, dz=10 * mm)` | `move(s, offset=(dx, dy, dz))` (omitted scalar kwargs default to `0 * mm`).
  - `rotate(s, 0, 0, 1, 90 * deg)` | `rotate(s, (0, 0, 1), 90 * deg)` | `rotate(s, axis=(0, 0, 1), angle=90 * deg)` | `rotate(s, 90 * deg, axis=(0, 0, 1))` | `rotate(s, az=1, angle=90 * deg)`.
  - `mirror(s, 1, 0, 0)` | `mirror(s, (1, 0, 0))` | `mirror(s, normal=(1, 0, 0))` | `mirror(s, nx=1)`.
- **Revolve**: `revolve(profile, angle[, axis_offset])` or `revolve(width, height, angle)` (both positional and keyword), or explicit `revolve_profile(...)` / `revolve_rect(...)`.
- **Boolean operators on `Solid`**: `a - b` (`cut`), `a | b` or `a + b` (`fuse`), `a & b` (`intersect`).
- **Reusing `@part` inside another `@part`/`@assembly`**: call `bracket.solid(...)` to get the raw `Solid` in the active design context.

### Assemblies & mechanisms

Position parts with connectors — never `move` parts together and `union` them. Attach locator frames with `provide(part, "face", signature, locator)` and join them with `glue`, `bolt`, `connect`, `nest`, `bayonet`, `pivot`, `slide`, `rail`, or `rest`:

```python
from datum import assembly, box, cylinder, fuse, move, provide, rail, glue, Signature, require, mm

def mark(z):
    return move(cylinder(1 * mm, 1 * mm), dz=z)

@assembly
def linear_stage(travel=20 * mm):
    require(travel >= 0 * mm)
    require(travel <= 60 * mm)

    bar = move(box(8 * mm, 8 * mm, 100 * mm), -4 * mm, -4 * mm, 0 * mm)
    stop = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, -4 * mm)
    base = fuse(stop, bar)
    carriage = move(box(16 * mm, 24 * mm, 12 * mm), -8 * mm, -12 * mm, 0 * mm) - move(
        box(8.6 * mm, 8.6 * mm, 14 * mm), -4.3 * mm, -4.3 * mm, -1 * mm
    )
    cap = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, 0 * mm)

    rail(
        provide(base, "guide", Signature("Guide", d=8 * mm), mark(10 * mm)),
        provide(carriage, "slot", Signature("Guide", d=8.6 * mm), mark(0 * mm)),
        lo=0 * mm, hi=60 * mm, at=travel,
    )
    glue(
        provide(base, "end", Signature("Guide", d=1 * mm), mark(100 * mm)),
        provide(cap, "bot", Signature("Guide", d=1 * mm), mark(0 * mm)),
    )
    return assembly(base=base, carriage=carriage, cap=cap)
```

- `pivot(axle, hub, lo=None, hi=None, at=None)` — revolute joint (`Angle` range; omit `lo`/`hi` for free 360°; hub bore must exceed axle diameter).
- `slide(guide, carriage, lo, hi, at=None)` — cylindrical linear joint (`Length` range) with running-fit diameter check.
- `rail(guide, carriage, lo, hi, at=None)` — prismatic non-rotating linear joint (`Length` range) for bars, dovetails, and linear guides.

---

## 3. Verification, measurements & source lookup

| Call | What it runs | Key fields |
| --- | --- | --- |
| `d.check()` | Kernel-free static checks (composition, `require`/`ensure`, fits, frames, materials, DFM) | `.accepted`, `.errors`, `.warnings`, `.rendered` |
| `d.verify()` | `check()` + B-rep build + all `obligation()`s + measurements (+ full assembly check if assembly) | `.passed`, `.obligations`, `.measurements`, `.assembly`, `.failures` |
| `d.check_assembly()` | Connector solve, loose parts & retention, collisions, insertion order, tool access in mounting order, full-range motion sweeps, obligations | `.passed`, `.collisions_failed`, `.loose_parts`, `.insertion_order`, `.motion_status`, `.gaps`, `.failures`, `.rendered` |
| `d.measure()` | Exact B-rep volume, area, mass, centroid, tight bounding box | `.volume_mm3`, `.surface_area_mm2`, `.mass_g`, `.centroid_mm`, `.size_mm` |
| `d.face_origins()` | Maps every B-rep face back to the exact Python/datum `file:line` that created it | `list[FaceOriginInfo]` (`.surface_kind`, `.file`, `.line`, `.source_line`, `.path`) |
| `d.lookup(x, y, z)` | Finds face(s) at/nearest `(x, y, z)` and returns their source provenance | `list[LookupHit]` (`.distance_mm`, `.file`, `.line`, `.source_line`, `.face`) |
| `d.bom()` | Bill of materials for all purchased `StandardPart`s | `list[BomItem]` (`.kind`, `.norm`, `.designation`, `.count`) |

Obligations never convert to `bool` (`and`/`or`/`assert` raise `TypeError` to prevent silent skips) — pass each comparison separately to `obligation(...)`.

---

## 4. In-memory interop (no temp files)

### NumPy, Trimesh & PyVista via `design.mesh()` / `design.meshes()`

`design.mesh(deflection=0.05)` returns a `Mesh` whose arrays are zero-copy PEP 3118 `ArrayBuffer`s (`vertices`: `(N, 3) float32`, `normals`: `(N, 3) float32`, `triangles`: `(M, 3) uint32`, `triangle_face_ids`: `(M,) uint32`), plus exact per-face (`mesh.faces`) and per-edge (`mesh.edges`) metadata. For assemblies, `design.meshes(deflection=0.05)` returns `list[PlacedMesh]` with per-body `name`, body-local `mesh`, 4×4 `transform`, and world-space `bbox_min`/`bbox_max`.

```python
import numpy as np

m = d.mesh(deflection=0.02)
verts = np.asarray(m.vertices)            # zero-copy float32 (N, 3), mm
norms = np.asarray(m.normals)             # zero-copy float32 (N, 3)
faces = np.asarray(m.triangles)           # zero-copy uint32  (M, 3)
face_ids = np.asarray(m.triangle_face_ids) # B-rep face ordinal per triangle

# Trimesh
import trimesh
tm = trimesh.Trimesh(vertices=verts, faces=faces, vertex_normals=norms, process=False)

# PyVista
import pyvista as pv
pv_faces = np.hstack([np.full((len(faces), 1), 3, dtype=np.int32), faces])
pv_mesh = pv.PolyData(verts, pv_faces)
```

### Exact analytic + NURBS B-rep via `design.brep()`

`design.brep()` returns the kernel-neutral exact B-rep (`Brep`: `solids`, `shells`, `faces`, `edges`, `vertices`) without tessellation loss — analytic surfaces (`plane`, `cylinder`, `cone`, `sphere`, `torus`) stay analytic, and freeform geometry preserves exact NURBS `poles`, `weights`, `knots`, and `mults`:

```python
brep = d.brep()
for i, face in enumerate(brep.faces):
    surf = face.surface
    if surf.kind == "cylinder":
        print(f"face {i}: R={surf.radius:.3f}mm, axis={surf.frame.z}")
    elif surf.kind == "bspline":
        print(f"face {i}: NURBS deg=({surf.u_degree}, {surf.v_degree}), poles={surf.nu}x{surf.nv}")
```

### CadQuery / build123d / OCCT & file export

Avoid temp files with `design.to_step_bytes()`, `design.to_step_str()`, and `design.to_stl_bytes(deflection=0.05, ascii=False)`:

```python
# In-memory STEP string/bytes (e.g. feed to CadQuery / OCP / build123d / HTTP response)
step_text = d.to_step_str()
step_bytes = d.to_step_bytes()
stl_bytes = d.to_stl_bytes(deflection=0.02)

# Disk export
d.export_step("part.step")
d.export_stl("part.stl", deflection=0.02)               # binary STL by default
d.export_parts("out_parts/", format="both")             # one STL + STEP per fabricated body
d.export_fusion("out_fusion/")                          # parametric Fusion 360 TypeScript
```

---

## 5. Quick API reference & `datum.help()`

Call `datum.help()` anytime in a REPL, script, or agent loop (returns a `str`, never prints to stdout):

```python
print(datum.help())            # categorized API overview
print(datum.help("rotate"))    # exact signature + docstring
print(datum.help("Design"))    # class methods & properties
print(datum.help("E0368"))     # diagnostic explanation from docs/ERRORS.md
```

| Category | Functions / Classes |
| --- | --- |
| **Units** | `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `t`, `kg`, `g`, `s`, `count` |
| **Math & Params** | `sin`, `cos`, `tan`, `asin`, `acos`, `sqrt`, `min_qty`, `max_qty`, `param` |
| **Primitives** | `box(dx, dy, dz)`, `centered_box(dx, dy, dz)`, `cylinder(diameter\|radius=, height)`, `cone(base_d, top_d, h)`, `sphere(diameter\|radius=)`, `revolve(...)`, `revolve_profile(profile, angle, axis_offset=None)`, `revolve_rect(w, h, angle)`, `spur_gear`, `helical_gear`, `hole(diameter\|radius=, depth=None, at=(x, y), z=None)` |
| **Profiles & Paths** | `rect_profile`, `circle_profile`, `ellipse_profile`, `regular_profile`, `rounded_rect_profile`, `polygon_profile`, `offset_profile`, `fillet_profile`, `arc_path`, `helix_path`, `point_path`, `closed_point_path` |
| **Features & Booleans** | `extrude`, `sweep`, `loft`, `cut` (`-`), `cut_opt`, `intersect` (`&`), `fuse` (`\|`/`+`), `union`, `bore_hole`, `fillet`, `chamfer`, `fillet_in`, `chamfer_in`, `shell`, `linear_pattern`, `circular_pattern` |
| **Transforms** | `move(s, dx, dy, dz \| (x,y,z) \| offset= \| dz=)`, `rotate(s, ax, ay, az, angle \| (x,y,z), angle \| axis=, angle=)`, `mirror(s, nx, ny, nz \| (x,y,z) \| normal=)` |
| **Assemblies** | `Signature`, `Bore`, `Shaft`, `GearMesh`, `provide`, `connect`, `bolt`, `glue`, `nest`, `bayonet`, `pivot`, `slide`, `rail`, `rest`, `assembly`, `cap_screw`, `hex_nut`, `ball_bearing`, `plain_washer` |
| **Checks & Obligations** | `process`, `require`, `ensure`, `clearance`, `interference`, `volume`, `mass`, `weight`, `obligation`, `@part`, `@assembly`, `DesignContext` |
| **`.datum` Interop** | `import_datum(path)`, `module_from_source(src)`, `compile(src, ...)`, `load(path, ...)` |
| **Help** | `datum.help(topic=None)` |
