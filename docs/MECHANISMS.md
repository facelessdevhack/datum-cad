# datum mechanisms in short

A machine is parts, connectors that join them, and requirements. One command checks it all over the whole motion.

```datum
struct Fit { d: Length }                      // `d` is the diameter a joint compares

// A place: its +Z points up.
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(1mm, 1mm, datum_z()), x, y, z);
}

// A square bar standing on z, centred on the origin.
fn bar(w: Length, h: Length, z: Length) -> Solid {
    return move(extrude(rect_profile(w, w), h, datum_z()), 0mm, 0mm, z);
}

// A table that climbs a post.
fn lift(weight: Force = 0N, at: Length = 0mm) -> Part {
    let base = fuse(bar(60mm, 5mm, 0mm), bar(12mm, 45mm, 5mm));
    let table = cut(bar(40mm, 12mm, 5mm), bar(12.6mm, 14mm, 4mm));
    let cap = bar(20mm, 4mm, 50mm);
    let wall = reference(move(box(5mm, 40mm, 60mm), 24mm, -20mm, 5mm));       // a keep-out

    // Drawn where they stand, so both sides of a joint get the same mark.
    let guide = provide(base.guide, Fit { d: 12mm }, mark(0mm, 0mm, 5mm));
    let hub = provide(table.hub, Fit { d: 12.6mm }, mark(0mm, 0mm, 5mm));
    rail(guide, hub, 0mm, 33mm, at);          // from, to, where it is built; 0 is as drawn
    glue(provide(base.top, Fit { d: 1mm }, mark(0mm, 0mm, 50mm)),
         provide(cap.foot, Fit { d: 1mm }, mark(0mm, 0mm, 50mm)));
    attach(provide(base.wall, Fit { d: 1mm }, mark(24mm, 0mm, 5mm)),
           provide(wall.foot, Fit { d: 1mm }, mark(24mm, 0mm, 5mm)));

    let tip = provide(table.tip, Fit { d: 1mm }, mark(15mm, 0mm, 17mm));
    if weight > 0N {
        load(tip, (0N, 0N, -weight));
        obligation(drive_force(guide, hub) <= 6N, fdm);
        obligation(drive_force(guide, hub) >= -6N, fdm);
    } else {
        let goal = provide(base.goal, Fit { d: 1mm }, mark(15mm, 0mm, 50mm));
        obligation(point_distance(goal, tip, (guide, hub, 33mm)) <= 0.05mm, fdm);
        obligation(frame_angle(goal, tip) <= 0.05deg, fdm);
    }
    obligation(clearance(table, wall) >= 2mm, fdm);
    return assembly(base, table, cap, wall);  // the first one is the ground
}

fn main() {
    process fdm;
    emit lift();
    emit lift(5N);                            // the same under load
}
```

## Join the parts

`provide(part.name, Fit { d: … }, mark)` makes a place on a part's FINAL solid; you choose `name`. A connector lays two places on
each other, origin and axes. A joint turns about, or travels along, the mark's `+Z`: `rotate(mark, 0, 1, 0, 90deg)` points it to
`+X`. The frame of a `box` is its corner, that of a `cylinder` its axis.

| Connector | Joins |
| --- | --- |
| `bolt(a, b, cap_screw(M3, 10))` | `a` has the thread, `b` lies under the head, `+Z` to the head. One can spin: use two |
| `glue(a, b)` · `screw(hole, thread)` | bonded · a printed screw. Pass the same variables you `cut` and `fuse`d, not new calls |
| `pivot(axle, hub[, lo, hi[, at]])` | turns |
| `rail(around, inside, lo, hi[, at])` | travels. Name first the side that goes ROUND the other (groove, sleeve, bore); a square bar goes either way |
| `slide(rod, part, lo, hi[, at])` | travels on a round rod and can spin: use two |
| `nest(pocket, part)` · `rest(support, part)` | lies in a pocket that something closes · set down |
| `attach(part, reference)` | a keep-out, a workpiece, a bought part: swept along with its part |

- **Held:** a hub or carriage must be stopped on BOTH sides by the part with the pin or guide, or by one fixed to it (`base` and
  `cap` above), at every angle it can turn to. A linkage does not count as a stop.
- **Drive:** `lo, hi` and `at` go on the joint that drives. A joint that follows needs no `at`, its range is only a limit. Loops
  are solved from the pose you draw: draw it closed, and not stretched out flat.
- **Play:** draw it: in FDM a bore 0.6 mm wider than its pin (`W0770`), the pin in its middle.
- **Springs:** `datum help 9.6`.

## Say what it must do

`obligation(<one measurement> <= <value>, fdm)`, also `<`, `>=`, `>`:

| Measurement | Holds |
| --- | --- |
| `point_distance(goal, tip, (guide, hub, 33mm))` | where the drive stands at 33 mm; without that: always |
| `frame_angle(goal, tip)` · `backtrack(from, to, tip)` | always: how far it turns · goes back (`datum help 9.8`) |
| `drive_force(guide, hub)` · `drive_torque(axle, hub)` | always: what holds the drive against the `load`s. Signed: write both limits |
| `clearance(a, b)` | where the machine is built; the `gap:` line under it has the smallest on the way |

For a gap to a keep-out all the way, draw the keep-out that much larger. With a `load` or a spring places are undecided: `emit`
the machine without and with it, as above.

## One command

`datum assembly machine.datum --brief` checks all of this. Do not write it yourself:

| It prints | So this is checked |
| --- | --- |
| `PASS: motion of rail #0 from 0.000mm to 33.000mm` | poses, loops, collisions, keep-outs. `certified clear`: proven for the whole way, also between the samples |
| `gap:` … `smallest gap seen 0.000mm, with rail #0 at 33.000mm` | how near two parts come, measured at the samples (that they never collide is proven). 0 at an end: the stop is there |
| `can move: 1 degree of freedom, driven by rail #0` | freedom |
| `no loose parts` | stops and caps: nothing slides off |
| `ORDERED`, `accessibility` | mounting order, room for the screwdriver |

`--json --poses 21` adds every joint and body at 21 steps as numbers (`datum help records`), `--bodies DIR` one closed STL for
all that moves as one, in place; `datum export machine.datum -o DIR` the print files of every part.

NOT checked: what play does to a place, friction, weight without a `load`, strength (`datum help 9.2`), a `clearance` on the way.

## What to do then

- Exit `1`, `FAIL`, `LOOSE`, `OBSTRUCTED`, `NO-ORDER`: change the design. The line names the parts and the position.
- Exit `3`, `INDETERMINATE`, `UNPROVEN`: not a pass. The line says what is not known.
- `W0830` under a `load`, where the drive turns or moves a linkage: a right design ends in exit `3`, too. The force was measured at
  hundreds of poses, not between them; your own sweep adds nothing.
- Else: `datum help rail`, `datum help E0366`.
