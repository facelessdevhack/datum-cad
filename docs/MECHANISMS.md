# datum mechanisms in short

A machine is parts, connectors that join them, and requirements. One command checks them over the whole motion and hands out poses
and STL files.

```datum
struct Fit { d: Length }  // `d` is the diameter a joint compares

// A place: its +Z points up.
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(1mm, 1mm, datum_z()), x, y, z);
}

// A square bar standing on z.
fn bar(w: Length, h: Length, z: Length) -> Solid {
    return move(extrude(rect_profile(w, w), h, datum_z()), 0mm, 0mm, z);
}

// A table that climbs a post.
fn lift() -> Part {
    let base = fuse(bar(60mm, 5mm, 0mm), bar(12mm, 45mm, 5mm));
    let table = cut(bar(40mm, 12mm, 5mm), bar(12.6mm, 14mm, 4mm));
    let cap = bar(20mm, 4mm, 50mm);

    // Drawn where they stand, so both sides of a joint get the same mark.
    let foot = mark(0mm, 0mm, 5mm);
    let top = mark(0mm, 0mm, 50mm);
    let any = Fit { d: 1mm };
    let guide = provide(base.guide, Fit { d: 12mm }, foot);
    let hub = provide(table.hub, Fit { d: 12.6mm }, foot);
    rail(guide, hub, 0mm, 33mm, 0mm);  // from, to, as drawn
    glue(provide(base.top, any, top), provide(cap.under, any, top));

    let tip = provide(table.tip, any, mark(15mm, 0mm, 17mm));
    let goal = provide(base.goal, any, mark(15mm, 0mm, 50mm));
    obligation(point_distance(goal, tip, (guide, hub, 33mm)) <= 0.05mm, fdm);
    obligation(frame_angle(goal, tip) <= 0.05deg, fdm);

    let lamp = reference(move(box(8mm, 30mm, 10mm), 12mm, -15mm, 51.5mm));  // a keep-out
    attach(provide(base.lamp, any, foot), provide(lamp.at, any, foot));
    obligation(clearance(table, lamp) >= 1mm, fdm);
    return assembly(base, table, cap, lamp);  // the first one is the ground
}

fn main() {
    process fdm;
    emit lift();
}
```

## Join the parts

`provide(part.name, Fit { d: … }, mark)` makes a place on a part's FINAL solid; you choose `name`. A connector lays two places on
each other, origin and axes. A joint turns about, or travels along, the mark's `+Z`: `rotate(mark, 0, 1, 0, 90deg)` points it to
`+X`.

| Connector | Joins |
| --- | --- |
| `bolt(a, b, cap_screw(M3, 10))` | `a` has the thread, `b` lies under the head, `+Z` to the head. One can spin: use two |
| `glue(a, b)` · `screw(hole, thread)` | bonded · a printed screw. Pass the same variables you `cut` and `fuse`d, not new calls |
| `pivot(axle, hub[, lo, hi[, at]])` | turns |
| `rail(around, inside, lo, hi[, at])` | travels. Name first the side that goes ROUND the other (groove, sleeve, bore); a square bar goes either way |
| `slide(rod, part, lo, hi[, at])` | travels on a round rod and can spin: use two |
| `nest(pocket, part)` · `rest(support, part)` | in a pocket that something closes · set down |
| `attach(part, reference)` | a keep-out, a workpiece, a bought part: moves with its part |

- **Held:** a hub or carriage must be stopped on BOTH sides by the part with the pin or guide, or by one fixed to it (`base` and
  `cap` above), at every angle it can turn to. A linkage does not count as a stop.
- **Drive:** `lo, hi` and `at` go on the joint that drives. The range of one that follows is only a limit.
- **Linkages** (four-bar, crank and rod) are proven like a rail: one sweep solves the loop, shows it clear on the whole way and,
  with the requirements below, where its last link stands and how far it turns. All links move, though the line says
  `1 joint(s) moving`. Draw the loop closed, not stretched out flat.
- **Play:** draw it: in FDM a bore 0.6 mm wider than its pin (`W0770`), the pin in its middle. **Springs:** `datum help 9.6`.

## Say what it must do

`obligation(<one measurement> <= <value>, fdm)`, also `<`, `>=`, `>`:

| Measurement | Holds |
| --- | --- |
| `point_distance(goal, tip, (guide, hub, 33mm))` | where the drive stands at 33 mm; without that: always |
| `frame_angle(goal, tip)` · `backtrack(from, to, tip)` | always: how far it turns · goes back (`datum help 9.8`) |
| `drive_force(guide, hub)` · `drive_torque(axle, hub)` | always: what holds the drive against the `load`s, signed |
| `clearance(a, b)` | ONLY as built; the `gap:` line under it tells the way |

- **Keep-out:** a `reference(…)`, `attach`ed to the ground or to the part it travels with. For a gap all the way draw it that much
  larger. If it closes the machine in, add `place(room);`, else no part gets in.
- **Force:** `load(tip, (0N, 0N, -5N));`, then `drive_force(guide, hub) <= 6N` and `>= -6N`. Beside a `load` or a spring places are
  undecided: `emit` the loaded machine by itself.

## One command

`datum assembly machine.datum --brief` measures every requirement and proves what you need not write yourself: poses and loops, no
collision and nothing in a keep-out (`certified clear`: nor between the samples), what can move, that nothing slides off, a
mounting order with room for the tool.

Do not filter out the `gap:` lines. Only they say how near two parts come on the whole way, and where:

```
PASS: clearance(table, lamp) >= 1mm — measured clearance 34.5mm
  gap: `table` / `lamp` — smallest gap seen 1.500mm, with rail #0 at 33.000mm
```

`PASS` is about the 34.5 mm as built: compare the 1.5 mm with your limit yourself. Pairs without a requirement stand under
`PASS: motion`, if nearer than 1 mm; 0 at an end of the travel is the stop.

NOT checked: what play does to a place, friction, weight without a `load`, strength (`datum help 9.2`).

## Poses and STL files for another program

Write no exporter. `datum assembly machine.datum --poses 9 --bodies out` also prints where everything stands at 9 places of the
drive, and writes one closed STL for all that moves as one:

```
pose 9 of 9, rail #0 at 33mm: no other joint
  `base`: shift (0, 0, 0) mm, turn 0° about (0, 0, 1)
  `table`: shift (0, 0, 33) mm, turn 0° about (0, 0, 1)
body `base` (ground): `base`, `cap`, `lamp`, in out/base.stl
body `table`: `table`, in out/table.stl
```

To place a body, turn its STL about the axis through the ORIGIN, then shift it. A body of several parts holds a shell of each, a
keep-out too: `emit` the machine without it for the files, one `emit` a file.

With `--json` each line is a record with a `kind`: `pose` has `drive_value` and `bodies` (`body`, `shift_mm`, `turn_deg`,
`turn_axis`), `body` has `stl`, `parts`, `ground`, `joint` has `point_mm`, `axis`. The rest: `datum help records`.

## What to do then

- Exit `1`, `FAIL`, `LOOSE`, `OBSTRUCTED`, `NO-ORDER`: change the design. The line names the parts and the position.
- Exit `3`, `INDETERMINATE`, `UNPROVEN`: not a pass. The line says what is not known. A carriage in a groove that is `UNPROVEN` only
  beside a keep-out: `emit` the machine without it, too.
- `W0830` under a `load`, where the drive turns or moves a linkage: exit `3` on a right design, too. The force was measured at
  hundreds of poses, not between.
