# datum from Python: test, measure, export

Experimental: names and results may change without notice.

The module `datum` loads `.datum` files, calls their functions, and checks and measures what they make, in memory. Write the
design in `.datum` ([QUICKSTART.md](QUICKSTART.md), [MECHANISMS.md](MECHANISMS.md)), with an `obligation(…)` for all that it must do.
Take Python for the rest: many sizes, many positions, numbers for a report, a test suite. How to install it, more options of the
checks and pictures, and parts written in Python: [PYTHON_AUTHORING.md](PYTHON_AUTHORING.md).

`print(datum.help("check_sweep"))` explains a function, class, method, field or error code.

## A test from start to end

`machine.datum` is the machine of [MECHANISMS.md](MECHANISMS.md): a `table` climbs a post up to a `cap`.

```python
import datum
from datum import deg, mm

module = datum.import_datum("machine.datum")
machine = module.lift()                      # calls `fn lift`; with an argument: module.lift(rooms=0)

report = machine.check_assembly()            # all that `datum assembly` proves
assert report.passed, report.rendered
print(report.insertion_order)
for sweep in report.motion_report.sweeps:    # the smallest gap of each pair on the whole way
    for gap in sweep.gaps:
        print(f"{gap.part_a} / {gap.part_b}: {gap.min_gap_mm:.2f} mm, {sweep.joint} at {gap.at_value:.0f}")

table = machine.body("table")                # a part, by its variable name in `assembly(…)`
print(table.measure().size_mm, round(machine.distance("table", "cap").distance_mm, 3))

higher = {"table": (0, 0, 40 * mm)}           # parts moved or turned, and nothing is built again
turned = {"table": {"rotate_axis": (0, 0, 1), "rotate_angle": 45 * deg}}
for move in (higher, turned):
    hits = machine.check_collisions(move=move).failed_pairs
    print([(pair.part_a, pair.part_b, round(pair.overlap_mm3)) for pair in hits])

for width in (20 * mm, 40 * mm):             # any function by itself, in any size
    print(round(module.bar(width, h=4 * mm, z=0 * mm).measure().volume_mm3))

machine.render_png("machine.png")            # four views to look at
machine.export_parts("out")
```

```
['base', 'table', 'lamp', 'cap']
base / table: 0.00 mm, rail #0 at 0
table / cap: 0.00 mm, rail #0 at 33
table / lamp: 1.50 mm, rail #0 at 33
[40.0, 40.0, 12.0] 33.0
[('table', 'cap', 965), ('table', 'lamp', 1320)]
[('base', 'table', 229)]
1600
6400
```

`rendered` says what is wrong and in which line, so `assert report.passed, report.rendered` is a whole test.

`report.joints`, `report.bodies`, `report.motions` and `report.held` give typed objects with the
[assembly record fields](CLI.md#what-datum-assembly-hands-out). Read a motion's `from_` and `to`,
then each pair's `smallest_gap_mm` and `gap_at_least_mm` in `motion.pairs`. Missing values are `None`.
`report.poses(n)` reruns the sweep at 2 to 1000 evenly spaced positions per drive, including both ends.
Check each pose's `status` before using its `bodies`. A stationary assembly returns one indeterminate pose with a reason.
When `datum assembly` lists the separate parts of a moved group, Python checks and names those
same members. For example, a hub inside `unit` appears as `unit/hub`.

## The calls

`d` is a `Design`, what a function gives that returns a `Solid` or a `Part`. `b` is a `Body`, one part of it.

| Call | Gives |
| --- | --- |
| `datum.import_datum(path)` · `datum.module_from_source(text)` | a module: call any function of it, also one that returns a number or a struct |
| `module.plate.with_context(cfg={"wall": 3 * mm})()` | `plate()` with fields of the `context` `cfg` replaced |
| `datum.load(path, overrides={"rooms": 0})` · `datum.compile(text)` | the `Design` that `fn main` emits |
| `d.check()` | without geometry: `.accepted`, `.errors` |
| `d.verify()` | a part: `.passed`, `.failures`, `.obligations` (`.status`, `.measured`, `.threshold`) |
| `d.check_assembly()` | a machine: the same and `.loose_parts`, `.insertion_order`, `.motion_report` |
| `d.check_retention()` · `d.check_insertion()` · `d.check_accessibility()` · `d.check_motion()` | a piece of it: what holds, mounting order, room for tools, drives |
| `d.check_collisions(move={"table": (0, 0, 5 * mm)}, exclude=["cap"])` | parts moved or left out: `.passed`, `.rendered`, `.failed_pairs` (part against part only) |
| `d.check_collisions(move={"table": {"rotate_axis": (0, 0, 1), "rotate_angle": 30 * deg, "rotate_origin": (15, 0, 0), "translate": (0, 0, 5)}})` | a part turned about an axis, then moved. Without `rotate_origin` the axis goes through the origin |
| `d.check_sweep("cap", (0, 0, 30 * mm), steps=30)` | a part pulled along a line: `.first_collision_step`, `.collisions`; also takes `move=` and `exclude=` |
| `d.bodies()` · `d.body("table")` | `.name`, `.material`; can also `measure`, `section`, `raycast`, `render_png` |
| `d.measure()` | `.volume_mm3`, `.mass_g`, `.centroid_mm`, `.size_mm`, `.bbox_min_mm`, `.bbox_max_mm` |
| `d.distance("table", "cap")` · `d.overlap_volume("table", "cap")` | `.distance_mm`, `.point_a`, `.point_b` · `.volume_mm3` |
| `d.section(z=5 * mm)` | `.total_area_mm2`, `.loops` (`.body`, `.area_mm2`, `.points_2d`) |
| `d.raycast(points, directions)` | the first hit of each ray (`.body`, `.distance_mm`, `.point_mm`) or `None`; `mode="mesh"` is the fast one for thousands |
| `d.printability()` · `d.audit_walls(min_mm=1)` | `.watertight`, `.overhangs`, `.low_bed_adhesion`, `.parts` · `.findings` |
| `d.audit_noops()` | cuts and booleans that changed nothing: `.findings` |
| `d.lookup(x, y, z)` | the `.part`, `.file` and `.line` that made the face at a point |
| `d.mesh()` · `b.world_mesh()` | `.vertices`, `.triangles`, for `numpy.asarray` |
| `d.export_parts(folder, format="stl")` | `{name: path}`: the files of `datum export`, one for each different part, in its own frame; also `"step"`, `"both"`. An STL is turned by `print_up` and stands on the bed (`on_bed=False` leaves its height) |
| `d.export_step("all.step")` · `d.export_stl("all.stl")` | the whole in one file |
| `d.render_png("a.png", views=["iso"], section="z=5")` | a picture |

## What one gets wrong

- **Units.** A `.datum` function wants them: `20 * mm`, `30 * deg`; a bare number is a `Count` (`E0305`). In the methods of `d`
  and `b` a bare number is mm, a bare angle degrees. Results are plain numbers in the unit of their name; `at_value` of a pivot
  is in rad.
- **Not measured.** `.passed` is `False` then too, and the `.status` of the entry is `INDETERMINATE`, not `FAIL`.
- **As built, or on the way.** `distance`, `section` and `check_collisions` see the machine as drawn. Only `check_assembly` and
  `check_motion` move its joints. `check_sweep` looks at its steps, not between them.
- **Errors.** Calling a function of a file with an error raises `ValueError` with the compiler's message. `load` and `compile`
  still give a `Design`: ask `d.check()` (`.labels`: other places of a message); all that needs geometry raises that error.
- **Printer.** `load` and `import_datum` use the project's `datum-printer.toml`, as `datum` does.
- **Who counts.** `bodies()`, `measure()` and `mesh()` leave out keep-outs and screws (`include_hardware=True` adds these).
  `mass_g` is `None` if a part has no `material`.
  `check_collisions` and `check_sweep` count screws too, and a moved part leaves its screws behind: a lid lifted off hits their
  heads. `exclude=` takes the `.name` of each body whose `.joins` has `"lid"`.
- **Hits on screws.** They are not in `.failed_pairs` but in `.bolt_hardware`, `.nuts` and `.washers`. Ask `.passed`, and print
  `.rendered`, which has them all.
- **What export proves.** `export_parts` runs the same pre-write checks as `datum export`.
  Use `proven=True` with `export_parts`, `export_step`, `export_stl` or `export_fusion`
  or set `proven = true` under `[check]` in
  `datum.toml` to refuse open points before any files change. An assumption needs a reason.
  `d.check().rendered` lists the holds known from source. `d.check_assembly().rendered`
  covers every emitted machine and includes the measured play of links. A retention claim,
  motion sweep, insertion order or calculated requirement has a `basis` of `proven`, `tested`
  or `assumed`. A calculation whose basis is unknown has `None`.
  Use `check_assembly()` for the full assembly checks.
- **Speed.** A `Design` keeps what it has built: ask one object many questions. For each position of a machine give one `move=`
  with the place or angle of every part that moves, instead of a function that builds the machine again as it stands there.
  Many sizes run side by side in a `ThreadPoolExecutor`; many positions of one `Design` do not.
