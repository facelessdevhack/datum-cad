# datum mechanisms in short

Parts, connectors that join them, and requirements: one command checks them and hands out poses and STL files.
This is `machine.datum`:

```datum
struct Fit { d: Length }  // `d` is the diameter a joint compares

// A place: its +Z points up.
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(1mm, 1mm, datum_z()), x, y, z);
}

// A square bar standing on z.
fn bar(w: Length, h: Length, z: Length) -> Solid {
    return move(box(w, w, h), -w / 2, -w / 2, z);
}

// A table that climbs a post; `rooms` 0: without its keep-out.
pub fn lift(rooms: Count = 1) -> Part {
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

    if rooms == 0 { return assembly(base, table, cap); }  // the first one is the ground
    let lamp = reference(move(box(8mm, 30mm, 10mm), 12mm, -15mm, 51.5mm));  // a keep-out
    attach(provide(base.lamp, any, foot), provide(lamp.at, any, foot));
    obligation(clearance(table, lamp) >= 1mm, fdm);
    return assembly(base, table, cap, lamp);
}

fn main() {
    process fdm;
    emit lift();
}
```

## Join the parts

`provide(part.name, Fit { d: … }, mark)` makes a place on a part's FINAL solid, by any `name`. A connector lays two places on each
other, origin and axes. A joint turns about, or travels along, the mark's `+Z`: `rotate(mark, 0, 1, 0, 90deg)` points it to `+X`.

| Connector | Joins |
| --- | --- |
| `bolt(a, b, cap_screw(M3, 10))` | `a` has the thread, `b` lies under the head, `+Z` to the head. One can spin: use two, each with a hole and locator of its own |
| `glue(a, b)` · `screw(hole, thread)` | bonded · a printed screw. Pass the same variables you `cut` and `fuse`d, not new calls |
| `pivot(axle, hub[, lo, hi[, at]])` | turns, counted right-handed from `axle` to `hub` |
| `rack_drive(rack, pinion)` | couples the pinion's `pivot` to a `rail` or `rail_along`. Give the driver an `at`. A ranged pivot can pull a rack. For two jaws, use one call per rack with the same pinion ([example](../examples/rack_gripper.datum)) |
| `gear_drive(a, b)` | holds nothing: two gears that mesh turn each other. Each on a `pivot` of one part, a tooth in a gap, with `backlash`; helical ones are turned in, a `worm` is screwed in past its wheel (`datum help gear_drive`) |
| `rail(guide, carriage, lo, hi[, at])` | travels and cannot turn: a square bar, a groove with lips, a sleeve; either side may be named first |
| `slide(rod, part, lo, hi[, at])` | travels on a round rod and can spin: use two |
| `nest(pocket, part)` · `rest(support, part)` | in a pocket that something closes · set down |
| `attach(part, reference)` | a keep-out, a workpiece, a bought part |

- **Held:** a hub or carriage must be stopped on BOTH sides by the part with the pin or guide, or by one fixed to it (`base` and
  `cap` above), at every angle it can turn to and wherever its play lets it be. A linkage is no stop.
- **Drive:** `lo, hi` and `at` go on the joint that drives, `at` ONLY there: a second one is a second drive.
- **Linkages** (four-bar, crank and rod) are proven like a rail: one sweep solves the loop and shows it clear on the whole way, the
  requirements below say where its last link stands and how level. All links move, though the line says `1 joint(s) moving`. Draw
  the loop closed, not stretched out flat.
- **Play:** draw it: in FDM a bore 0.6 mm wider than its pin (`W0770`), the pin in its middle. **Springs:** `datum help 9.6`.

A joint call also returns a `JointRef`. For example, bind the rail above with
`let j = rail(guide, hub, 0mm, 33mm, 0mm);` and refer to its travel as `j.slide_z` (a
`MotionRef`). A pivot has `turn_z`. A rest has `slide_x`, `slide_y` and `turn_z`.

### A joint of your own

Use two located faces or pass the actual placed solids as in
`pivot(shaft, bore, -30deg, 30deg)`. A placed solid must belong to exactly one part.

`link(a, b)` holds all six directions. Add `slide_x()`, `slide_y()`, `slide_z()`,
`turn_x()`, `turn_y()` or `turn_z()` to free directions in the first frame.
For a driver, give two lengths or angles and a position, as in
`link(a, b, slide_x(0mm, 40mm, 5mm))`. In a loop, leave the position out to
let the other joints decide it. Each direction occurs at most once. Two links
may together fix a pose that neither could place alone. A push includes fitted
screws, nuts and washers and tries combinations of the drives as well.

[The scissor lift](../examples/scissor_lift.datum) imports `std/links` and calls
`links::pin_slot(slot, pin, lo, hi)`. Its `link` holds only across the slot (Y).
The pin slides along X between the two limits. Other joints set its depth and turns. The
finished parts must stop a 2 mm push both ways at each sampled pose. A pin
engaged by only 0.1 mm can pass even if another joint has 0.5 mm of lift.

An external hold needs a reason, as in `assume(link(a,b), "a magnet holds it")`.
The last lines list what is TESTED or ASSUMED. Use `--proven` to refuse either
and anything NOT CHECKED. See LANGUAGE.md §9.5.

## Give the mounting order

In the lift above you can use `assembly(base, steps: [table, cap])`. Give the base once,
then each member in the order you put it on. For a corner, write
`way(table, (0mm, 20mm, 0mm), (0mm, 0mm, -40mm))` as one entry. The first leg starts
outside the machine. The last reaches the seat or the start of the joint's own motion.

An assembly inside the list goes together on the bench and goes in as a unit.
See [stated_steps.datum](../examples/stated_steps.datum).
Name the value returned by `spring(...)` and put it immediately before the closing part.
In `assembly(base, steps: [left, right, lid, clamp])`, the lid presses both springs
and stays held until the clamp takes the load.
For a ride, use `assembly(track, steps: [post, links, cover])` where `links` is the
list given to `ride`. The chain enters and closes before the cover goes on.

The search runs by default. `datum assembly --no-order` can
skip an unstated order when no joint needs that proof. Read the `NOT CHECKED` lines.

## Drive one motion with another

Use `couple(turn, travel, 8mm / 360deg);` to advance a rail 8 mm per turn.
With `std/links`, write `links::leadscrew(turn, travel, 8mm);` for the same motion.
On a joint with several motions, name the coordinate, as in `couple(j.turn_z, travel, 8mm / 360deg);`.
[The cam follower](../examples/cam_follower.datum) uses a table to prescribe a 3 mm stroke.
For a rise, a rest and a return, use
`couple(cam.turn_z, lifter.slide_z, [(0deg, 0mm), (90deg, 12mm), (180deg, 12mm), (360deg, 0mm)]);`.
The straight segments meet at corners. Set the pose on the leader.
For a continuous cam, define `fn lift(a: Angle) -> Length { return 10mm * (1 - cos(a)); }`
and write `couple(cam.turn_z, lifter.slide_z, lift);`. Give the lifter 20 mm of travel.
Choose a ratio for constant speed, a table for measured positions or straight pieces,
and a function to follow a formula exactly. A function can have a dwell if both
branches meet. See `datum help couple` and [the four-slot Geneva drive](../examples/geneva.datum).
The motion is **ASSUMED**. The follower's range still limits travel, and a collision still fails.
A pinion can pull a rack whose travel leads another motion. A couple can also
turn the pinion that pulls the rack. Keep the `at` on the independent driver.
Give the leader a range. A leader whose travel cannot be swept leaves the result
INDETERMINATE. Dragging uses the slope at the pose. A flat stretch holds still.
A unique monotone branch can be dragged even from zero slope. A function may have
defaulted parameters after the leader coordinate. For a load, multiply by each
signed slope at the pose along the chain of functions, tables and ratios. Gears and
racks in the same train count too: 100 N on a nut of 8 mm per turn behind a 2:1 gear
pair needs 0.0637 N·m on the faster shaft. Friction and self-locking do not count.
Fusion export holds the follower at the solved pose
and warns about the lost motion (`W0920`). Use `--strict` to refuse that export.

## Say what it must do

`obligation(<measurement or calculation> <= <value>, fdm)`, also `<`, `>=`, `>`:

| Measurement | Holds |
| --- | --- |
| `point_distance(goal, tip, (guide, hub, 33mm))` | where the drive stands at 33 mm; without that: always |
| `frame_angle(goal, tip)` · `backtrack(from, to, tip)` | always: how far it turns · goes back (`datum help 9.8`) |
| `clearance(a, b)` | as built. Wrap the comparison in `always(…)` for the whole motion |

- **Motion envelope.** To stay inside a space, make its walls with `reference(cut(outside, inside))`
  and ask `obligation(always(clearance(table, walls) >= 0mm), fdm);`. Contact is allowed. Overlap fails at
  the reported drive position. Walls left outside the emitted assembly stand still for this check.
  The sweep bounds the gap to them between samples, and the mounting order leaves them out. A calculation
  with several gaps is TESTED at the measured positions. Several independent
  drives leave positions where they move together open (LANGUAGE.md §9.7).
- **Keep-out:** a `reference(…)`, `attach`ed to the ground or to the part it travels with. For a gap all the way draw it that much
  larger, not a second one round it: two may not overlap. If it closes the machine in, add `place(room);`, else no part gets in.
- **Force:** `drive_force(guide, hub)`, `drive_torque(axle, hub)` against `load(tip, (0N, 0N, -5N));`, signed: ask `<= 6N` and
  `>= -6N` (a torque: `6N * 50mm`). Beside a `load` or a spring places are undecided: `emit` the loaded machine by itself. If the drive turns or moves a
  linkage, a right design ends in exit `3` with `W0830`: measured at hundreds of poses, not between.

### Which torque does my motor need?

Put the range and `at` on the motor pivot and use `drive_torque(axle, hub)`.
Leave the other shaft free and apply its load with `load`. A 20-tooth motor gear
holding a 60-tooth gear against +300 N·mm needs +100 N·mm. On a rack, set `at`
on the pinion or the carriage and ask for the torque at the pinion pivot. On a straight rack
10 N at a 5 mm pitch radius takes 50 N·mm. Where a straight rack meets a bend,
size the motor for both reported torques. Allow separately for friction.
The calculation gives no credit for a self-locking worm.

## One command

`datum assembly machine.datum --brief` measures every requirement and proves: poses and loops, no
collision, nothing in a keep-out (`certified clear`: nor between the samples), what can move, nothing slides off, a mounting order
with room for the tool.

For an ordinary clearance requirement, the `gap:` lines say how near parts come on the whole way.

```
PASS: clearance(table, lamp) >= 1mm — measured clearance 34.5mm
  gap: `table` / `lamp` — smallest gap seen 1.500mm, with rail #0 at 33.000mm
```

`PASS` is about the 34.5 mm as built: compare the 1.5 mm (or a lower `may be down to`) with your limit. Pairs without a requirement stand under
`PASS: motion`, if nearer than 1 mm; 0 is contact, a stop or a face that slides.

NOT checked: two drives moved TOGETHER, a pivot without a range turning (but one that turns gears is swept), play, friction, weight
without a `load`, strength (`--fem`, `datum help 9.2`).

## Poses and STL files for another program

Write no exporter. `datum assembly files.datum --poses 9 --bodies out` also prints where everything stands at 9 places of the drive,
and writes one closed STL for all that moves as one. A keep-out would be in it: `files.datum` has `import "machine.datum";` and its
one `emit` is `emit machine::lift(0);`.

```
pose 9 of 9, rail #0 at 33mm: no other joint
  `base`: shift (0, 0, 0) mm, turn 0° about (0, 0, 1)
  `table`: shift (0, 0, 33) mm, turn 0° about (0, 0, 1)
body `base` (ground): `base`, `cap`, in out/base.stl
body `table`: `table`, in out/table.stl
```

To place a body, turn its STL about the axis through the ORIGIN, then shift it. Glued parts stay a shell each: flush
ones share edges, which a strict mesh reader refuses, so set them in 0.5 mm.

With `--json` each line is a record with a `kind`: `pose` has `drive_value` and `bodies` (`body`, `shift_mm`, `turn_deg`,
`turn_axis`), `body` has `stl`, `parts`, `ground`, `joint` has `point_mm`, `axis`. The rest: `datum help records`.

## What to do then

- Exit `1`, `FAIL`, `LOOSE`, `OBSTRUCTED`, `NO-ORDER`: change the design. The line names the parts (`#1`: the second in `assembly`).
  `NO-ORDER` is proven: no order and no way can help, and the line ends with why (`datum help NO-ORDER`).
- Exit `3`, `INDETERMINATE`, `UNPROVEN`: not a pass. The line says what is not shown: often a stop
  that catches the part by less than its play. `no way found for …`: datum found no way in for a part, and no proof
  that there is none. It says how far the part comes and what it meets there: free that way.
