# datum quick start

Write one `.datum` file with one `fn main` and one `emit` for one export. Here is a hex spacer:

```datum
fn spacer(width: Length = 16mm, height: Length = 9mm) -> Solid {
    let z = datum_z();
    let body = extrude(regular_profile(6, width), height, z);
    let tool = move(cylinder(5mm, height + 2mm, z), 0mm, 0mm, -1mm);
    return cut(body, tool);
}

fn main() {
    process fdm;
    emit spacer();
}
```

## Solids

- Lengths carry units, also `0mm`. Angles use `deg` or `rad`. Counts and ratios are bare numbers
  (types `Count`, `Dimensionless`).
- `box(x, y, z)` spans (0, 0, 0) to (x, y, z). `cylinder(diameter, height, datum_z())` stands on the origin and
  goes up. `sphere(diameter)` is centred on the origin.
- `move(solid, dx, dy, dz)` translates. `rotate(solid, 1, 0, 0, 90deg)` turns about X through the origin; the
  three bare numbers are the axis.
- `cut(base, tool)` subtracts ONE solid: let a cutter stand out past both faces. `intersect(a, b)` keeps what both
  share. `fuse(a, b, …)` welds overlapping solids into one. `union(a, b, …)` groups separate solids (also several
  cutters, or `union(..list)`).
- `extrude(profile, height, datum_z())` takes `rect_profile(w, h)`, `rounded_rect_profile(w, h, r)`,
  `circle_profile(d)`, `regular_profile(sides, across_flats)` (all centred) or `polygon_profile([(x, y), …])`.
- `circular_pattern(solid, count, radius, datum_z())` and `[f(i) for i in 0..n]` make copies.
- `fillet(solid, r)`, `chamfer(solid, d)` round or bevel all edges; `fillet_in(solid, r, region)` those inside a region.

## Rules that catch most first drafts

- `let` for every binding, no reassignment, `//` comments only. A function with a result ends in a top-level
  `return`; one inside `if` or `for` does not count.
- `if` is a statement, not a value. There is no `else if`, `while`, `match`, `break`, `!=`, `&&`, `||`, `!`, `%`, `true` or
  `false`, no map, no enum, no global. To choose
  a value, write a small function that returns early.
- Builtins take positional arguments. Your own functions also take named ones: `spacer(height: 12mm)`.
- Most builtin names cannot be your function's name (`E0100`, "shadows the builtin"): not `fixture`, `box`, `cut`, `move`,
  `joint`, `mesh` or `bolt`. `datum check` tells you.
- Lists `[T]` hold one type and are never empty; tuples `(a, b)` have two or more parts. `..xs` stands only in the argument list
  of `union`, `fuse`, `assembly` and `label`.
- `clearance(a, b)` and `interference(a, b)` stand only inside `obligation(…)`.

## Commands

```sh
datum check part.datum                      # syntax, types, composition; fix every [Exxxx] first
datum verify part.datum --brief             # measures what obligation(…) asks for
datum assembly machine.datum --brief        # a machine: all of it, see below
datum build part.datum -o part.stl          # or .step
datum export machine.datum -o out           # one STL and STEP for each part, and a 3MF to print
datum inspect part.stl                      # volume, box, faces; --section z=5, --ray x,y,z:dx,dy,dz
datum draw part.datum -o part.png           # four views to look at
datum help cylinder                         # a builtin, an error code (E0422) or a command
```

- Exit `0` passed, `1` fix the design, `2` fix the command, `3` something could not be measured: not a pass.
- `--brief` keeps every failure, warning and measured requirement and only counts datum's own checks that passed. `--json` prints JSON Lines.
- `build` and `export` write **binary STL** by default. When rounding would lose detail, datum writes ASCII and warns
  with `W0517`. Use `--ascii-stl` for text. The default deflection is 0.01 mm. A part's STL is written the way up it is drawn, or as `lid.print_up = (0, 0, -1);` says; its STEP stays as drawn.
  Measure with `datum inspect` instead of a script of your own.
- Look things up with `datum help <name>`. The manuals (`LANGUAGE.md`, `AUTHORING.md`, `ERRORS.md`) are too long to read whole.

## More than one part

Parts that are screwed together, move or are sprung are an **assembly** with connectors, never solids moved into place and
grouped with `union`: a union passes `datum check` and proves nothing about fit, motion or mounting. Read
`datum help mechanisms` ([MECHANISMS.md](MECHANISMS.md), 7 KB) before you write one: a whole machine with its requirements, and
what the one command `datum assembly` proves and hands out (poses, one STL for each moving body), so that you need no checking or
export program of your own.
