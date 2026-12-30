# datum CAD for Python

Use datum's Rust compiler, dimensional algebra, symbolic parameter tracker, exact B-rep kernel, offscreen renderer, and assembly verifier directly from Python — either to **test, measure, and inspect `.datum` designs** (the common workflow) or to **author parametric parts and mechanisms in Python**.

```sh
# Build / install in editable mode from this repo
uv venv .venv
VIRTUAL_ENV=$PWD/.venv uvx maturin develop --manifest-path crates/datum-py/Cargo.toml
```

---

## 1. Testing, Measuring & Inspecting `.datum` in Python (Quickstart)

`datum.import_datum(path)` loads a `.datum` file (or module directory) and exposes every top-level function as a callable Python attribute — no `fn main()` or `emit` required. `datum.module_from_source(src)` does the same from an in-memory string.

- Every `DatumModule` maintains a **shared in-memory B-rep cache** across calls (`mod.cache_stats()`, `mod.clear_cache()`), so unchanged parts reuse exact B-reps and face provenance across parameter/angle sweeps.
- Every `Design` caches its lowered kernel session on first geometric use, and **every B-rep/query/render call releases the Python GIL** (safe with `ThreadPoolExecutor`).

```python
import numpy as np
import datum
from datum import mm, deg

mod = datum.import_datum("examples/gripper.datum")   # or datum.load("part.datum") / datum.compile(src)
d = mod.gripper(mod.adapter(), opening=25 * mm)      # returns a Design

# 1. Static check & full assembly proof
assert d.check().accepted, d.check().rendered
rep = d.check_assembly()
assert rep.passed, rep.rendered

# 2. Per-body inspection, world meshes, and stable hardware metadata
parts = d.bodies()                                   # fabricated parts only
all_bodies = d.bodies(include_hardware=True)         # + fasteners, nuts, springs
pad_l = d.body("left/pad")                           # or by stable connector: d.body("base.b1--lid.b1")
world_m = pad_l.world_mesh(deflection=0.05)          # ALWAYS world-space (prefer over d.meshes())
verts = np.asarray(world_m.vertices)                 # zero-copy float32 (N, 3) in mm

# Hardware bodies carry stable `.connector` names & `.joins` part pairs (unaffected by renumbering)
lid_bolts = [b.name for b in all_bodies if b.is_hardware and "lid" in b.joins]

# 3. Exact distance, boolean overlap, planar section, and fast raycast
gap = d.distance("left/pad", "right/pad")            # exact mm + point_a/point_b + file:line
ov = d.overlap_volume("left/pad", "right/pad")       # exact boolean intersection volume_mm3
sec = d.section(z=5 * mm)                            # total_area_mm2, loops (points_2d), curves

# Fast mesh-BVH batched raycast (int or float NumPy arrays, (3,) <-> (N, 3) broadcasting)
origins = np.column_stack([np.linspace(-20, 20, 100), np.zeros(100), np.full(100, 50)])
hits = d.raycast(origins, (0, 0, -1), mode="mesh", include_hardware=True)

# 4. Rigid-override collision & pull-out sweep checks (zero re-lowering)
col = d.check_collisions(move={"lid": (0, 0, 5 * mm)}, exclude=lid_bolts)
sw = d.check_sweep("lid", delta=(0, 0, 25 * mm), steps=10, exclude=lid_bolts)
assert sw.passed, sw.rendered

# 5. Printability (per-part print_up + bed adhesion), thin walls, and no-op audit
pr = d.printability()                                # analyzes each part in its own `print_up` frame
assert pr.watertight and pr.manifold, pr.rendered
walls = d.audit_walls(min_mm=1.0)                    # exact opposing-face walls with file:line (ignores air slots)
noops = d.audit_noops()                              # catches silent zero-delta cuts/booleans

# 6. Visual inspection PNG (offscreen shaded/flat/plain or pure-CPU wireframe; no matplotlib/PIL needed)
d.render_png("out/overview.png")                                           # 2x2 front/right/top/iso
d.render_png("out/closeup.png", views=[(1, -1, 1)], frame="lid", section="z=5mm")
```

### Pure `.datum` helper functions & `context` overrides

```python
math_mod = datum.module_from_source("""
    fn pitch_diameter(m: Length, z: Count) -> Length { return m * z; }
    struct GearSpec { pd: Length, od: Length }
    fn spec(m: Length, z: Count) -> GearSpec {
        return GearSpec { pd: m * z, od: m * (z + 2) };
    }
""")
pd = math_mod.pitch_diameter(2 * mm, 24)             # Quantity(48mm)
info = math_mod.spec(m=2 * mm, z=24)                 # DatumStruct(GearSpec), info.od.in_mm() == 52.0

# Override a `.datum` module's `context` without editing source
d_alt = mod.gripper.with_context(g=mod.size())(mod.adapter(), opening=15 * mm)
```

- **Passing `Design` outputs between calls**: any `.datum` function accepting a `Solid` accepts a `Design` returned by an earlier call in the same module (or from Python).
- **Full-file `fn main() { emit ...; }`**: use `datum.load(path, overrides=...)` or `datum.compile(source, overrides=...)`.

---

## 2. Measurement Workbench Reference

### Exact geometry queries (`distance`, `overlap_volume`, `section`, `raycast`)

All four functions operate on live B-rep geometry (`Body`, `Design`, `HistoryNode`, `FaceRef`, `list[FaceRef]`, or 3D points) — including **across different designs** (e.g. probing a `.datum` design against a clearance cylinder):

```python
# Exact minimum distance (returns closest points + file:line on both sides)
gap = datum.distance(d.body("left/pad"), d.body("right/pad"))
print(gap.distance_mm, gap.point_a, gap.point_b, gap.face_a.file, gap.face_a.line)

# Exact boolean overlap volume (including cross-design probes)
ov = datum.overlap_volume(d.body("housing"), probe_design)
if ov.overlaps:
    print(f"overlap {ov.volume_mm3:.2f} mm³ at {ov.centroid_mm}")

# Planar cross-section (x=, y=, z=, plane="xy"|"xz"|"yz", or oblique origin= + normal=)
sec = datum.section(d, z=5 * mm)
for loop in sec.loops:
    pts_2d = np.asarray(loop.points_2d)              # zero-copy float64 (K, 2)

# Raycast: mode="exact" (exact B-rep) or mode="mesh" (cached parallel triangle BVH)
# Supports int/float NumPy arrays, (3,) <-> (N, 3) broadcasting, all_hits=True, lazy face_origin
hit = datum.raycast(d, (10, 5, 50), (0, 0, -1), mode="exact", with_origins=False)
```

### Rigid-override collisions, sweeps & composable assembly checks

```python
# Rigid-override collision check without re-lowering (translate vector or rotate/translate dict)
col = d.check_collisions(
    move={"lid": (0, 0, 15 * mm), "arm": {"rotate_axis": (0, 0, 1), "rotate_angle": 30 * deg}},
    exclude=["frame.b1--lid.b1"],
    include_hardware=True,
)

# Pull-out sweep along `t * delta` across `steps` poses (reuses lowered session)
sw = d.check_sweep(
    bodies=["slider"],
    delta=(0, 0, 40 * mm),
    steps=15,
    exclude=["frame.b1--lid.b1"],
    move={"lid": (0, 0, 35 * mm)},
    stop_on_collision=False,
)

# Individual structured assembly checks (also available as sub-reports on d.check_assembly())
ret = d.check_retention()                     # .passed, .disconnected, .loose, .claims, .rests
ins = d.check_insertion()                     # .passed, .outcome, .order, .blocked, .steps, .stuck_hardware
acc = d.check_accessibility(in_order=True)    # .passed, .has_obstruction, .fasteners (with .blocker)
mot = d.check_motion(steps=0)                 # .passed, .status, .independent_dofs, .sweeps
```

### Printability, thin-wall & no-op audits, and construction history DAG

- **`d.printability(max_overhang_deg=45.0, build_dir=None, deflection=0.05, bed_tol_mm=0.05, include_hardware=False, max_stability_ratio=2.5)`**:
  - When `build_dir=None`, evaluates each part in its own resolved `print_up` orientation (`body.print_up`).
  - Returns `PrintabilityReport` with `.watertight`, `.manifold`, `.components`, `.bed_contact_mm2`, `.height_mm`, `.stability_ratio` (`height / sqrt(bed_contact)`), `.cg_over_footprint`, `.low_bed_adhesion`, `.overhangs` (grouped by `file:line`), `.parts` (`list[PartPrintability]`), `.warnings`, and `.rendered`.
- **`d.audit_walls(min_mm=2.0, include_hardware=False, exclude=None)` / `body.thin_walls(min_mm=2.0)`**:
  - Measures exact opposing-face solid walls (verifying outward normals + BVH midpoint-in-solid so air slots and corner fillets are not falsely flagged), returning `WallAuditReport` / `list[ThinWallInfo]` with exact `face_a_origin` and `face_b_origin` (`file:line`).
- **`d.audit_noops(tol_mm3=1e-4)` / `body.audit_noops()` / `d.history.audit_noops()`**:
  - Audits all volume-modifying history operations for silent zero-effect cuts/booleans, returning `NoopAuditReport` with exact `file:line`, `volume_delta_mm3`, and the offending `HistoryNode`.
- **`d.history` / `body.history`**:
  - Low-level IR construction DAG (`DesignHistory` / `HistoryNode`): `.nodes`, `.roots`, `.leaves`, `.filter(kind=, line=, file=, body=)`, `.cuts()`, `.booleans()`, lazy `.measure()`, `.mesh()`, `.faces()`, `.volume_delta()`, `.is_noop()`, and `body.faces_from(line=..., kind=...)`.

### Visual inspection via `render_png()`

`Design.render_png(...)`, `Body.render_png(...)`, and `datum.render_png(target, ...)` reuse datum's offscreen renderer and pure-CPU drawing sheet (`path=None` returns PNG `bytes`; passing a path writes atomically and returns the path `str`):

- `views`: default 2×2 `["front", "right", "top", "iso"]`; single named view (`"iso"`, `"front"`, `"back"`, `"left"`, `"right"`, `"top"`, `"bottom"`, `"iso_back"`); custom 3-vector `(dx, dy, dz)` looking from `(dx, dy, dz)`; or 1–9 tiled views.
- `frame`: body name or list of body names to zoom/frame tightly onto (`Design` only); `zoom`: positive zoom multiplier (`> 1.0` closer).
- `section`: `"z=10"`, `"-z=10mm"`, `("z", 10 * mm)`, or oblique `((1, 1, 0), 5.0)` — filled cut caps in shaded/flat modes and automatic post-section framing.
- `color_by`: `"body"` (shaded per-body palette with black edges), `"flat"`, `"plain"`, or `"wireframe"` (pure-CPU 4-view engineering drawing, no GPU required).
- `include_hardware=True`, `exclude=[...]` (accepts canonical names or stable `body.connector` names).

---

## 3. Verification, Interop & Export (No Temp Files)

| Call | What it runs | Key fields |
| --- | --- | --- |
| `d.check()` | Kernel-free static checks (composition, `require`/`ensure`, fits, frames, materials, DFM) | `.accepted`, `.errors`, `.warnings`, `.rendered` |
| `d.verify()` | `check()` + B-rep build + all `obligation()`s + measurements (+ full assembly check if assembly) | `.passed`, `.obligations`, `.measurements`, `.assembly`, `.failures` |
| `d.check_assembly()` | Connector solve, retention, collisions, insertion order, tool access, full-range motion sweeps, obligations | `.passed`, `.collisions_failed`, `.loose_parts`, `.insertion_order`, `.motion_status`, `.gaps`, `.failures`, `.rendered` |
| `d.measure(include_hardware=False)` | Exact B-rep volume, area, mass, centroid, tight bounding box | `.volume_mm3`, `.surface_area_mm2`, `.mass_g`, `.centroid_mm`, `.size_mm` |
| `d.face_origins()` / `d.lookup(x, y, z)` | Maps B-rep faces / 3D points back to exact `file:line` provenance | `FaceOriginInfo`, `LookupHit` |
| `d.bom()` | Bill of materials for all purchased `StandardPart`s | `list[BomItem]` |

`.rendered` is text in the form of the command line ([CLI.md](CLI.md#what-a-command-prints)): a message that comes at several places is written once, with every place. `.diagnostics` has each of them in full.

### World-space meshes (NumPy / Trimesh / PyVista), exact B-rep & in-memory STEP/STL

Prefer `body.world_mesh(deflection=0.05)` (per body) or `d.mesh(deflection=0.05)` (merged world-space `Mesh`) — both are already in world coordinates with zero-copy PEP 3118 `ArrayBuffer`s (`vertices` `(N, 3) float32`, `normals` `(N, 3) float32`, `triangles` `(M, 3) uint32`, `triangle_face_ids` `(M,) uint32`). If you use `d.meshes()` (`list[PlacedMesh]`), call `pm.world_mesh()` instead of multiplying `pm.transform` manually.

```python
import numpy as np

m = d.mesh(deflection=0.02)
verts = np.asarray(m.vertices)             # zero-copy float32 (N, 3), world mm
faces = np.asarray(m.triangles)            # zero-copy uint32  (M, 3)

# Exact analytic + NURBS B-rep (no tessellation loss)
brep = d.brep()

# In-memory bytes (no temp files) & disk exports
step_text = d.to_step_str()
step_bytes = d.to_step_bytes()
stl_bytes = d.to_stl_bytes(deflection=0.02)
d.export_step("part.step")
d.export_stl("part.stl", deflection=0.02)     # one printed part: `print_up` to +Z, lowest point at z = 0
d.export_parts("out_parts/", format="both")   # the same for each part's STL; on_bed=False leaves the height
d.export_fusion("out_fusion/")
```

### Parallel sweeps with `ThreadPoolExecutor`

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

## 4. Authoring Parts & Assemblies in Python

Wrap modeling functions with `@part` or `@assembly`. Numeric arguments become tracked symbolic parameters in datum's `ExprArena`; arithmetic, math (`sin`, `cos`, `sqrt`, `min_qty`, `max_qty`), `if` branches, and `require()`/`ensure()` map back to exact `file.py:line` spans.

```python
from datum import (
    part, box, centered_box, cylinder, hole, move,
    require, obligation, mass, mm, g,
)

@part
def bracket(width=80 * mm, thickness=5 * mm, hole_d=6 * mm):
    require(thickness >= 3 * mm)
    body = centered_box(width, 40 * mm, thickness)
    body.material = "pla"
    body.name = "bracket"

    for x in [-width / 2 + 10 * mm, width / 2 - 10 * mm]:
        body -= hole(diameter=hole_d, at=(x, 0 * mm))

    boss = move(cylinder(radius=8 * mm, height=12 * mm), dz=thickness)
    body = body | boss
    obligation(mass(body) <= 60 * g)
    return body

assert bracket(width=90 * mm).verify().passed
```

### Authoring conventions

- **Units everywhere**: `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `t`, `kg`, `g`, `s`, `count`. Extract floats with `.in_mm()`, `.in_deg()`, `.in_grams()`, `.in_kg()`.
- **Diameter vs. radius**: positional arguments are **diameters** (matching `.datum`); keyword `radius=` is accepted on `cylinder`, `sphere`, `circle_profile`, and `hole`.
- **`box` vs. `centered_box`**: `box(dx, dy, dz)` starts at `(0, 0, 0)`; `centered_box` centers X/Y with base at `Z = 0`.
- **Transforms**: `move(s, dx, dy, dz | (x, y, z) | dz=...)`, `rotate(s, ax, ay, az, angle | (ax, ay, az), angle | axis=, angle=)`, `mirror(s, nx, ny, nz | normal=...)`.
- **Booleans**: `a - b` (`cut`), `a | b` / `a + b` (`fuse`), `a & b` (`intersect`).
- **Assemblies & mechanisms**: attach mate frames with `provide(part, "face", Signature(...), locator)` and join via `glue`, `bolt`, `connect`, `nest`, `bayonet`, `pivot`, `slide`, `rail`, or `rest`; return `assembly(a=a, b=b)`. Reuse `@part` inside another `@part`/`@assembly` with `bracket.solid(...)`.
- **Obligations**: never convert to `bool` (`and`/`or`/`assert` raise `TypeError`) — pass each comparison separately to `obligation(...)`.

---

## 5. Interactive `datum.help()`

Call `datum.help()` anytime in Python (returns a `str`, never writes to stdout):

```python
print(datum.help())                   # categorized API overview
print(datum.help("measurement"))      # per-body & exact geometry queries
print(datum.help("history"))          # history DAG, audit_walls, audit_noops
print(datum.help("printability"))     # per-part print_up, bed adhesion & overhangs
print(datum.help("assembly_checks"))  # check_collisions, check_sweep, retention, motion
print(datum.help("render_png"))       # exact signature & options
print(datum.help("E0368"))            # diagnostic explanation from docs/ERRORS.md
```
