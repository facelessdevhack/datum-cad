# datum mechanisms in short

Write a machine as parts in their OWN frames, joined by connectors and returned as `assembly(...)`. datum places the parts,
proves that each one is held, sweeps every motion for collisions, and finds an order in which everything goes in. A lever
that turns on a post, held by a screwed cap:

```datum
struct Post { d: Length }
struct Hole { d: Length }

// Marks a point on a contact plane: its +Z is the interface's +Z.
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(2mm, 1mm, datum_z()), x, y, z);
}

fn lever_on_post(turn: Angle = 0deg, play: Length = 0.3mm) -> Part {
    let z = datum_z();
    let post = move(cylinder(20mm, 6.4mm, z), 0mm, 0mm, 5mm);       // stands on the base
    let holes = union(move(cylinder(2.5mm, 9mm, z), -5mm, 0mm, 3mm),
                      move(cylinder(2.5mm, 9mm, z), 5mm, 0mm, 3mm));
    let base = cut(fuse(move(box(60mm, 40mm, 5mm), -30mm, -20mm, 0mm), post), holes);

    let bore = cylinder(20mm + 2 * play, 6mm, z);
    let lever = cut(move(box(70mm, 28mm, 6mm), -14mm, -14mm, 0mm), bore);

    let through = union(move(cylinder(3.4mm, 6mm, z), -5mm, 0mm, -1mm),
                        move(cylinder(3.4mm, 6mm, z), 5mm, 0mm, -1mm));
    let cap = cut(cylinder(26mm, 4mm, z), through);                 // wider than the bore: holds the lever

    pivot(provide(base.post, Post { d: 20mm }, post),
          provide(lever.bore, Post { d: 20mm + 2 * play }, bore), -90deg, 90deg, turn);
    for x in [-5mm, 5mm] {
        bolt(provide(base.top, Hole { d: 2.5mm }, mark(x, 0mm, 11.4mm)),
             provide(cap.under, Hole { d: 3.4mm }, mark(x, 0mm, 0mm)), cap_screw(M3, 10));
    }
    obligation(clearance(lever, cap) >= 0.2mm, fdm);
    return assembly(base, lever, cap);                              // the first member is the ground
}

fn main() {
    process fdm;
    emit lever_on_post();
}
```

## Interfaces

`provide(part.name, Sig { d: … }, locator)` returns an interface. You choose `name` and declare the struct `Sig`; `d` is the
diameter that a joint compares. The **locator** is a solid that marks where the interface is:

- Its frame counts: for a `cylinder` the centre of its base, `+Z` along it. The connector makes both frames **coincide**.
- The origin lies on the contact plane. On the receiving part `+Z` points out of the material, on the mating part into
  its body.
- For a shaft or a bore pass the feature itself (`post`, `bore`): its length is the length that is engaged. For a screw hole
  or a face pass a small marker, like `mark` above.
- Provide on the part's FINAL solid. A part you turn or move takes its locators along.

## Connectors

| Connector | Joins |
| --- | --- |
| `bolt(a, b, cap_screw(M3, 10)[, washer])` | `a` has the thread, `b` lies under the head, `+Z` to the head. One bolt leaves the spin free: use two, each with a hole and a locator of its own. |
| `glue(a, b)` · `nest(pocket, part)` | bonded · set into a pocket (something must close over it) |
| `screw(hole, thread)` | a printed screw: the placed `printed_thread_hole` and `printed_thread` themselves |
| `pivot(axle, hub[, lo, hi[, at]])` | turns about the axle's `+Z` |
| `slide(guide, part, lo, hi[, at])` | travels along `+Z`, round guide; `rail(…)` the same, but cannot turn |
| `rest(support, part)` | set down, held by its weight |

- With `lo, hi` the whole range is swept. `at` sets the pose that is built: make it a parameter (`turn` above) and emit every
  pose you want.
- A hub or carriage must be STOPPED at both ends of its pin or guide by another part (the cap above), else it is loose (`E0366`). The guide may be glued or screwed together from several parts; the shape decides, not the locator's length. The stop must be in the way at every angle the part can turn to: a round cap or collar is, a tab over a lever only if it covers the `pivot`'s whole range (without a range: a full turn).
- Bore larger than pin: a radial play below 0.3 mm is a warning in FDM (`W0770`), none is `E0774`.
- The first part in `assembly(…)` is the ground. A part without a connector to it is loose.

## Springs and stops

Excerpt of [`spring_plunger.datum`](../examples/spring_plunger.datum), a carriage pressed against a stop:

```
rail(g, c, 0mm, 8mm);
let stop = spring_stop(provide(cap.stop, Seat { d: 1mm }, upper_face), provide(moving.top, Seat { d: 1mm }, upper_hit));
let a = provide(base.bias, Seat { d: 18mm }, pin);
let b = provide(moving.bias, Seat { d: 18mm }, clearance_hole);
let guide = provide(base.guide, Seat { d: 13mm }, pin);
let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
spring(a, b, coil, spring_rod(guide, 0.7mm));
load(c, (0N, 0N, -press));
obligation(stop_reaction(stop) >= 3N, fdm);
```

- `compression_spring(wire d, mean D, free length, active turns, stock)`: rate `G·d⁴ / (8·D³·n)`, force = rate × (free length − gap
  between the seats). Both seats' `+Z` point from `a` to `b`. A spring holds nothing in place: give the parts their own connectors.
- Leave `at` off the `rail` and the carriage settles where spring, `load` and stops balance. With `at` it is held there, and
  `drive_force(a, b)` is what that takes.
- A `spring_stop(support, hit)` pushes only: both `+Z` point into the free side, the way the hit part may move. The end of the rail's range
  must agree with the stop.
- `load(face, (fx, fy, fz))` is in the axes of the ground. Weight is not added by itself.

## Requirements

`obligation(<measurement> >= <value>, fdm)` states what must hold; datum measures it on the built parts: `clearance(a, b)`,
`interference(a, b)`, `volume`, `mass`, `spring_force(site)`, `stop_reaction(stop)`, `drive_force(a, b)`. `datum assembly` checks
those about springs, stops and drives, `datum verify` all of them: run both.

A limit on `drive_force`, `drive_torque` or `stop_reaction <= x` holds over the travel of the drives;
`stop_reaction >= x` (and `>`, `==`) and `clearance` are judged where the machine is built, and the
line says so.

## Reading `datum assembly --brief`

- `FAIL`, `LOOSE`, `NOT RETAINED`, `OBSTRUCTED`: exit `1`, change the design. A collision names both parts and, in a motion, the
  position (`at driver 5.232mm`, a pivot's in degrees). `part #1` is the second one in `assembly(…)`.
- `INDETERMINATE`: exit `3`, not a pass. Mostly a locator that is not on its face, or a proof the shape does not allow.
- `W0369` a screw is covered by a later part, `W0770` little play: allowed, but read them.
- `OK: assembly is fully constrained, …` ends the report of a machine that passed. `passed, not listed: …` counts datum's own checks;
  without `--brief` you get each of them and the mounting instructions.

Each name here has its rules in `datum help <name>`.
