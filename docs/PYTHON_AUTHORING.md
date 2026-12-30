# datum in Python: install, write parts, exchange geometry

To test, measure and export designs written in `.datum`, read [PYTHON.md](PYTHON.md). Here is the rest: building the module,
parts and machines written in Python, the finer options of the checks, meshes and exact geometry for other libraries, many
designs at once.

## Install

The module is built from this repository and needs Rust ([BUILDING.md](BUILDING.md)):

```sh
uv venv .venv
VIRTUAL_ENV=$PWD/.venv uvx maturin develop --manifest-path crates/datum-py/Cargo.toml
```

Type stubs come with it. `datum.help()` lists everything by subject, `datum.help("transforms")` one subject,
`datum.help("bolt")` one name, `datum.help("E0368")` an error code. It returns the text and prints nothing.

## A part

```python
import datum
from datum import box, centered_box, cylinder, g, hole, mass, mm, move, obligation, part, require

@part
def bracket(width=80 * mm, thickness=5 * mm, hole_d=6 * mm):
    require(thickness >= 3 * mm)
    body = centered_box(width, 40 * mm, thickness)
    for x in [10 * mm - width / 2, width / 2 - 10 * mm]:
        body -= hole(diameter=hole_d, at=(x, 0 * mm))
    body |= move(cylinder(radius=8 * mm, height=12 * mm), dz=thickness)
    body.material = "pla"                    # on the finished part: a fused solid is a new one
    obligation(mass(body) <= 60 * g)
    return body

design = bracket(width=90 * mm)              # a Design, as from a `.datum` file
report = design.verify()
assert report.passed, report.rendered
print(round(design.measure().mass_g, 1), "g")
print([f"{p.name} = {p.value}" for p in design.parameters])
```

```
25.0 g
['width = 90mm', 'thickness = 5mm', 'hole_d = 6mm']
```

- `@part` makes the numeric arguments parameters: arithmetic, `sin`, `sqrt`, `min_qty`, an `if` and a `require` on them are
  recorded with their line. `design.parameters`, `.bindings` and `.guards` list them, `.evaluate_expressions({"width": 100 * mm})`
  works them out for other values and says whether each `if` and `require` still goes the same way, and `export_fusion(folder)`
  writes a Fusion script that keeps them.
- **Units:** `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `t`, `kg`, `g`, `s`, `count`. Numbers out:
  `.in_mm()`, `.in_deg()`, `.in_grams()`, `.in_kg()`.
- **Diameters**, not radii, as in `.datum`. `cylinder`, `sphere`, `circle_profile` and `hole` also take `radius=`.
- `box(x, y, z)` begins at the origin; `centered_box` is centred in X and Y and stands on Z = 0.
- `move(s, x, y, z)`, `move(s, dz=…)`, `rotate(s, axis=(0, 0, 1), angle=90 * deg)`, `mirror(s, normal=(1, 0, 0))`.
- `a - b` cuts, `a | b` and `a + b` fuse, `a & b` intersects.
- An `obligation(…)` or `require(…)` takes one comparison. `and`, `or` and `assert` on it raise `TypeError`: write several.
- Inside another `@part` or `@assembly`, `bracket.solid(width=70 * mm)` gives the solid.
- A message, and `design.lookup(x, y, z)`, names the line of the Python file.

## A machine

Parts, connectors and rules are those of [MECHANISMS.md](MECHANISMS.md); `provide(part, "name", Signature(…), mark)` makes a place.
There are `glue`, `bolt`, `connect`, `nest`, `bayonet`, `pivot`, `slide`, `rail` and `rest`.

```python
from datum import Signature, assembly, bolt, cap_screw, provide

def mark(x, z):
    return move(cylinder(1 * mm, 1 * mm), x, 10 * mm, z)

@assembly
def lidded(lid_h=4 * mm):
    base, lid = box(60 * mm, 20 * mm, 12 * mm), box(60 * mm, 20 * mm, lid_h)
    places = [8 * mm, 52 * mm]
    for x in places:
        base -= move(cylinder(2.5 * mm, 20 * mm), x, 10 * mm, 2 * mm)
        lid -= move(cylinder(3.4 * mm, 20 * mm), x, 10 * mm, -1 * mm)
    base.material = lid.material = "pla"
    site = Signature("Site", d=3.4 * mm)
    for i, x in enumerate(places):
        bolt(
            provide(base, f"b{i}", site, mark(x, 12 * mm)),
            provide(lid, f"b{i}", site, mark(x, 0 * mm)),
            cap_screw("M3x10"),
        )
    return assembly(base=base, lid=lid)

box_with_lid = lidded()
report = box_with_lid.check_assembly()
assert report.passed, report.rendered
print([(item.count, item.designation) for item in box_with_lid.bom()])
```

```
[(2, 'M3x10')]
```

## `.datum` functions and Python together

```python
module = datum.module_from_source("""
    struct Gear { pitch: Length, outer: Length }
    fn gear(m: Length, z: Count) -> Gear { return Gear { pitch: m * z, outer: m * (z + 2) }; }
    fn blank(d: Length, h: Length = 8mm) -> Solid { return cylinder(d, h, datum_z()); }
    fn bored(s: Solid, d: Length) -> Solid { return cut(s, move(cylinder(d, 99mm, datum_z()), 0mm, 0mm, -1mm)); }
""")
gear = module.gear(2 * mm, z=24)
print(gear, gear.outer.in_mm())

disc = module.bored(module.blank(gear.outer), d=8 * mm)   # a Design goes in where a Solid is wanted
print(module.blank.params[1]["default"], disc.measure().size_mm)
```

```
Gear(outer=52mm, pitch=48mm) 52.0
8mm [52.0, 52.0, 8.0]
```

A function whose name the module has itself (`check`, `source`, `path`, …) is `module.get("check")`.

## The finer options of the checks

```python
from datum import deg

screws = [b for b in box_with_lid.bodies(include_hardware=True) if b.is_hardware]
print([(b.connector, b.joins) for b in screws])

# Taken off with its screws left in, the lid hits their heads.
off = dict(bodies=["lid"], delta=(0, 0, 25 * mm), steps=10)
print(box_with_lid.check_sweep(**off).first_collision_step)
assert box_with_lid.check_sweep(**off, exclude=[b.connector for b in screws]).passed

# Moved and turned, nothing is built again.
turned = {"translate": (0, 0, 20 * mm), "rotate_axis": (0, 0, 1), "rotate_angle": 30 * deg}
assert box_with_lid.check_collisions(move={"lid": turned}, exclude=[b.connector for b in screws]).passed

# Two designs: does a 3 mm gauge go through the first hole?
gauge = module.blank(3 * mm, h=40 * mm).body("blank").moved(8 * mm, 10 * mm, -5 * mm)
print(datum.overlap_volume(box_with_lid.body("lid"), gauge).overlaps)
print(datum.distance(box_with_lid.body("lid"), (30, 10, 26)).distance_mm)

# From a face back to the line that made it
bore = box_with_lid.body("lid").faces_from(kind="cylinder")[0]
print(bore.kind, bore.source_line)
```

```
[('base.b0--lid.b0', ['base', 'lid']), ('base.b1--lid.b1', ['base', 'lid'])]
1
False
10.0
cylinder lid -= move(cylinder(3.4 * mm, 20 * mm), x, 10 * mm, -1 * mm)
```

- `rendered` of a report writes a message that comes at several places once, with every place. `.diagnostics` has each by itself:
  `.code`, `.message`, `.file`, `.line`.
- `connector` of a screw keeps its name when other screws come and go, the `name` does not. `exclude=` takes both.
- `check_sweep` also takes `move=` (parts that stand elsewhere meanwhile), `stop_on_collision=True`, `include_start=True`.
- `distance`, `overlap_volume`, `section` and `raycast` are also functions of the module: for bodies, whole designs and nodes of
  a history, `distance` for faces and points too. The two may come from different designs.
- `raycast(…, mode="mesh")` is the fast one for thousands of rays, given as `(n, 3)` arrays. `all_hits=True` gives every hit of a ray.
- `printability(max_overhang_deg=45, build_dir=None)` looks at each part the way up its `print_up` says. `stability_ratio` is the height
  by the root of the contact area; `low_bed_adhesion` says it is too high, the contact too small or the centre of mass outside.
- `audit_walls` measures between opposing faces with material between them, so a slot or a fillet is no thin wall.
- `audit_noops` finds each cut or boolean that changed no volume, with its line.
- `render_png` without a path returns the PNG as `bytes`. `views=` takes up to nine of `front`, `back`, `left`, `right`, `top`,
  `bottom`, `iso`, `iso_back` or a direction such as `(1, -1, 1)`; `frame="lid"` and `zoom=` come closer; `section=` takes `"z=5"`,
  `"-z=5"` or `((1, 1, 0), 5)`; `color_by=` takes `"body"`, `"flat"`, `"plain"`, or `"wireframe"`, which needs no graphics device.
- `design.face_origins()` lists every face with the line that made it.

## The history of a design

Every operation is a node with its line and its geometry:

```python
for node in box_with_lid.body("lid").history.cuts():
    print(node.kind, round(node.volume_delta(), 1), node.source_line)
```

```
cut -36.3 lid -= move(cylinder(3.4 * mm, 20 * mm), x, 10 * mm, -1 * mm)
cut -36.3 lid -= move(cylinder(3.4 * mm, 20 * mm), x, 10 * mm, -1 * mm)
```

`history` has `.nodes`, `.roots`, `.leaves`, `.filter(kind=, line=, file=, body=)`, `.booleans()` and `.audit_noops()`, a node
`.inputs`, `.measure()`, `.mesh()`, `.faces()` and `.is_noop()`.

## Meshes and exact geometry for other libraries

```python
import numpy as np

mesh = box_with_lid.body("lid").world_mesh(deflection=0.02)
points, triangles = np.asarray(mesh.vertices), np.asarray(mesh.triangles)     # no copy
print(points.dtype, points.shape[1], triangles.dtype, triangles.shape[1])
print(points.min(axis=0), points.max(axis=0))
```

```
float32 3 uint32 3
[ 0.  0. 12.] [60. 20. 16.]
```

- The arrays also go into trimesh and PyVista. `normals` belong to `vertices`; `triangle_face_ids` says which entry of `mesh.faces`
  a triangle is part of.
- `world_mesh()` and `design.mesh()` show a part where it stands in the machine. `design.meshes()` gives each part in its own frame
  with its `transform`; its `world_mesh()` puts it in place.
- `design.brep()` is the exact boundary: analytic and NURBS surfaces, curves, topology.

```python
step, stl = box_with_lid.to_step_bytes(), box_with_lid.to_stl_bytes(deflection=0.02)
print(step[:13], len(stl) > 84, len(box_with_lid.brep().solids))
```

```
b'ISO-10303-21;' True 2
```

`to_step_str()` gives text. CadQuery, build123d and other programs read the STEP.

## Many designs at once

Calls that build or measure let other Python threads run:

```python
from concurrent.futures import ThreadPoolExecutor

def volume(d):
    return round(module.bored(module.blank(d * mm), d=8 * mm).measure().volume_mm3)

with ThreadPoolExecutor(max_workers=4) as pool:
    print(list(pool.map(volume, [20, 30, 40])))
```

```
[2111, 5253, 9651]
```

A module keeps built parts in memory, so what is the same in the next call is not built again. `module.cache_stats()` counts them,
`module.clear_cache()` empties it.
