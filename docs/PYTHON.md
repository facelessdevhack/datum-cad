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
import inspect
print(mod.functions)                  # ['mark', 'finger', 'gripper', ...]
print(inspect.signature(mod.gripper))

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

## 5. Measurement Workbench: exact queries, history, checks & printability

Every `Design` caches its lowered B-rep session once on first geometric use, so per-body queries, cross-sections, raycasts, history inspections, printability checks, and assembly checks all reuse the same live kernel state without re-lowering. Every Rust/B-rep call releases the Python GIL.

### Per-body inspection, hardware & rigid pose probes

```python
# Fabricated bodies by default; pass include_hardware=True for fasteners, nuts & springs
parts = d.bodies()
all_bodies = d.bodies(include_hardware=True)
arm = d.body("arm")

m = arm.measure()                        # exact volume_mm3, surface_area_mm2, mass_g, bbox
world_m = arm.world_mesh(deflection=0.05) # world-space Mesh (or pm.world_mesh() on PlacedMesh)

# Include standard hardware in total assembly mass
total_with_bolts = d.measure(include_hardware=True)

# Rigidly displace or rotate a body without re-lowering (e.g. axial play / pull-out check)
pulled = arm.moved(dz=2 * mm)
tilted = arm.rotated(axis=(0, 0, 1), angle=15 * deg, origin=(0, 0, 0))
```

### Exact geometry queries with `file:line` provenance

`datum.distance`, `datum.overlap_volume`, `datum.section`, and `datum.raycast` operate directly on live B-rep geometry (`Body`, `Design`, `HistoryNode`, `FaceRef`, `list[FaceRef]`, or 3D points) — including **across different designs** (e.g. probing a design against a clearance cylinder):

```python
import numpy as np
import datum
from datum import part, cylinder, move, mm

# 1. Exact minimum distance (returns closest points + file:line on both sides)
gap = datum.distance(d.body("jaw_l"), d.body("jaw_r"))
# Or by body name on a Design: gap = d.distance("jaw_l", "jaw_r")
print(gap.distance_mm, gap.point_a, gap.point_b)
print(f"{gap.face_a.file}:{gap.face_a.line} -> {gap.face_b.file}:{gap.face_b.line}")

# 2. Exact boolean overlap volume (including cross-design probes)
@part
def probe():
    return move(cylinder(6 * mm, 20 * mm), 15 * mm, 0 * mm, -2 * mm)

ov = datum.overlap_volume(d.body("housing"), probe())
if ov.overlaps:
    print(f"protrusion {ov.volume_mm3:.2f} mm³ at {ov.centroid_mm} ({ov.face_a.file}:{ov.face_a.line})")

# 3. Planar cross-section (x=, y=, z=, plane="xy"|"xz"|"yz", or oblique origin= + normal=)
sec = datum.section(d, z=5 * mm)
print(f"net section area = {sec.total_area_mm2:.2f} mm² across {len(sec.loops)} loop(s)")
for loop in sec.loops:
    pts_2d = np.asarray(loop.points_2d)  # zero-copy float64 (K, 2)
for curve in sec.curves:
    print(curve.kind, curve.length_mm, curve.face_origin.file, curve.face_origin.line)

# 4. Single or batched raycast (lists or NumPy (N, 3) arrays; all_hits=True for every pierce)
hit = datum.raycast(d, (10, 5, 50), (0, 0, -1))
if hit is not None:
    print(hit.body, hit.distance_mm, hit.normal, f"{hit.face_origin.file}:{hit.face_origin.line}")
```

### Construction history DAG & wall-thickness / no-op checks

`design.history` and `body.history` expose the IR construction DAG without eagerly lowering intermediate shapes. Every `HistoryNode` carries its `kind`, extracted `params`, `inputs`, and source `file:line`, and lazily lowers on `.measure()`, `.mesh()`, `.faces()`, `.volume_delta()`, or `.is_noop()`:

```python
hist = d.history
print(hist.summary())

# Detect silent no-op booleans (e.g. a cut whose tool missed the stock)
for node in hist.booleans():
    if node.is_noop():
        print(f"no-op {node.kind} at {node.file}:{node.line} (delta={node.volume_delta()})")

# Exact radial wall thickness between a bore cut and the outer side walls, with line attribution
body = d.body("housing")
cut_node = body.history.cuts()[0]
blank_node = cut_node.inputs[0]
tool_node = cut_node.inputs[1]
side_walls = [f for f in blank_node.faces() if (f.bbox_max[2] - f.bbox_min[2]) > 1e-3]
wall = datum.distance(tool_node.faces(), side_walls)
print(f"min wall = {wall.distance_mm:.2f} mm ({wall.face_a.line} vs {wall.face_b.line})")

# Filter surviving faces directly by source line or feature kind
bore_faces = body.faces_from(line=cut_node.line)
```

### Composable structured assembly checks

Run individual assembly checks independently without parsing rendered text — or inspect the same structured sub-reports on `d.check_assembly()`:

```python
col = d.check_collisions()                    # .passed, .pairs, .failed_pairs, .nuts, .washers, .bolt_hardware, .springs
ret = d.check_retention()                     # .passed, .disconnected, .loose, .claims, .rests
ins = d.check_insertion()                     # .passed, .outcome, .order, .blocked, .steps, .stuck_hardware
acc = d.check_accessibility(in_order=True)    # .passed, .has_obstruction, .fasteners (with .blocker)
mot = d.check_motion(steps=0)                 # .passed, .status, .independent_dofs, .sweeps (with .colliding_pairs, .gaps)

# Full report also exposes every structured sub-report:
full = d.check_assembly()
assert full.collisions_report.failed_pairs == []
assert full.insertion_report.order == ins.order
```

### Printability & overhang attribution

```python
pr = d.printability(max_overhang_deg=45.0, build_dir=(0, 0, 1))
assert pr.watertight and pr.manifold and pr.components == 1
print(f"bed contact: {pr.bed_contact_mm2:.1f} mm², overhangs: {pr.overhang_area_mm2:.1f} mm²")

for ov in d.overhangs(max_angle=45.0):
    origin = ov.face_origin
    print(f"{ov.body}: {ov.area_mm2:.1f} mm² (max {ov.max_angle_deg:.1f}°) at {origin.file}:{origin.line}")
```

### Parallel parameter sweeps with `ThreadPoolExecutor`

Because lowering, measuring, querying, and checking all release the Python GIL, you can fan out parameter sweeps and geometry queries across threads:

```python
from concurrent.futures import ThreadPoolExecutor

mod = datum.import_datum("examples/gripper.datum")

def check_opening(opening_mm: float):
    g = mod.gripper(mod.adapter(), opening=opening_mm * mm)
    return opening_mm, g.check_collisions().passed, g.measure().volume_mm3

with ThreadPoolExecutor(max_workers=4) as pool:
    results = list(pool.map(check_opening, [10, 20, 30, 40]))
```

---

## 6. Quick API reference & `datum.help()`

Call `datum.help()` anytime in a REPL, script, or agent loop (returns a `str`, never prints to stdout):

```python
print(datum.help())                   # categorized API overview
print(datum.help("measurement"))      # per-body & exact geometry queries
print(datum.help("history"))          # DesignHistory / HistoryNode API
print(datum.help("printability"))     # printability & overhangs
print(datum.help("assembly_checks"))  # composable structured assembly checks
print(datum.help("rotate"))           # exact signature + docstring
print(datum.help("Design"))           # class methods & properties
print(datum.help("E0368"))            # diagnostic explanation from docs/ERRORS.md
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
| **Measurement & Queries** | `Design.bodies`, `Design.body`, `Body`, `FaceRef`, `distance`, `overlap_volume`, `section`, `raycast`, `DistanceResult`, `OverlapResult`, `SectionResult`, `RayHit` |
| **History & Printability** | `Design.history`, `Body.history`, `DesignHistory`, `HistoryNode`, `Design.printability`, `Design.overhangs`, `PrintabilityReport`, `OverhangRegion` |
| **Assembly Checks** | `Design.check_collisions`, `Design.check_retention`, `Design.check_insertion`, `Design.check_accessibility`, `Design.check_motion`, `CollisionCheckReport`, `RetentionCheckReport`, `InsertionCheckReport`, `AccessibilityCheckReport`, `MotionCheckReport` |
| **`.datum` Interop** | `import_datum(path)`, `module_from_source(src)`, `compile(src, ...)`, `load(path, ...)` |
| **Help** | `datum.help(topic=None)` |
