# The backend for the Rust kernel

`datum-occt` talks to its geometry kernel through one flat bridge: a context that owns shapes, named by handles, and
some 160 functions. The C++ side of it is `crates/datum-occt/src/*.cpp` over OpenCASCADE 7.9. The Rust side is
`crates/datum-kernel` over `crates/kernel`. A plain build has the Rust side; the cargo feature `opencascade` of
`datum-occt` and `datum-cli` chooses the C++ side. Everything above the bridge, and every test, is the same for both.

## Rules

1. The names and signatures are those of the C++ bridge (`mod ffi` in `lib.rs`, `mod bridge` in `viewer.rs`).
2. A function checks its input, calls the kernel and checks that there is a result. Where the kernel is wrong, the kernel
   is repaired, with a test there. Nothing in `datum-kernel` goes round one of its faults.
3. Code of the C++ side is kept only when it answers a question that the kernel does not answer.
4. `datum-kernel` is MIT and holds no code of the kernel, which is LGPL.
5. Every function runs in `error::called`. That is the only place where a panic of the kernel is caught.
6. The result depends neither on threads nor on the order of a hash map.
7. The shapes of the arena stay as they are. What writes into its input gets a private copy.

## What the C++ side has and Rust does not need

| C++ | why it is gone |
|---|---|
| `exchange_mutex`, `hlr_mutex`, `blend_mutex`, the warm-up in `new_ctx` | The kernel has no state of the process. |
| `settle_splines` (`splines.cpp`) | A spline keeps its cached value behind a `OnceLock`. |
| handlers of signals | A fault is a panic, not a signal. |
| `XcafDocument` | A document is a value and ends with the call. |
| `volumes_lock` | The volume of a shape is a `OnceLock` in its slot. |
| `moved_from`, `ShapeShares`, `FaceShares` | They made the check of a boolean's volume cheap. That check is gone. |
| `run_parallel` with its own handling of errors | `batch::side_by_side`; each piece of work catches its own failure. |
| `KernelParallel`, `inner_parallel` | The loops of the kernel share the cores among themselves. |

Still there, for another reason than in C++:

- **Private copies.** The kernel writes tolerances, curves on faces and triangles into the shapes it is given, as OpenCASCADE
  does. That is no data race in Rust. But the result of a later operation would depend on what ran before it.
  In a debug build a context looks at its shapes when it lets go of them, and panics if one was written into.
- **`freeze_operands`.** Putting a shape into a compound marks it. The mark is atomic, so there is no race. But a batch that
  stops early leaves it to the threads which operands are marked, and the mark is part of the exact bytes that name a shape
  in the caches.
- **Copies in the memo.** Two instances must not share their parts: a STEP file writes what shares as one product.
- **Bundles.** A worker hands its shapes over and forgets them. The shapes could be shared, but nobody needs that.

## What becomes of the code that goes round OpenCASCADE

| C++ | lines | decision |
|---|---|---|
| `boolean.cpp`, `near_filler.cpp`, `cone_crossing.cpp` | 713 | Not translated. The kernel's own boolean. |
| `lost_lines.cpp`, `crossings.cpp`, `sheet.cpp`, `carriers.cpp`, `hulls.cpp` | 3097 | Not translated. The kernel has to find every crossing line and every nearest place itself. |
| `shim.cpp` 1865-3160: witnesses, volume checks, imprinted lines | 1300 | Not translated. |
| `shim.cpp` 8620-9380: the gap engine | 760 | Not translated. The kernel's `DistShapeShape`; what is slow is made fast there. |
| `overlap.cpp`, `triangle_bodies.cpp`, `doubts.cpp`, `shared_box.cpp` | 2193 | Not translated as checks of a boolean. `overlap.cpp` is not needed for bodies of many triangles: once the triangles of a flat wall are one face (`facets::without_seams`), two discs of 4000 long triangles take 5 s instead of 140. More than 5 million pairs of faces are an error. |
| `nested.cpp`, `facets.cpp`, `mesh_part.cpp`, `step_solids.cpp` | 1276 | Translated: which bodies a heap of triangles bounds is not asked of a kernel. |
| `rays.cpp` | 1167 | Not translated. The kernel's `curves_face::Intersector`, repaired where it loses a crossing (#53). |
| `bounds.cpp`, `shape_box.cpp`, `boxes.h`, `chords.cpp` | 1425 | Only what proves a box or a chord: for `loose_geometry` and the bands of the collision mesh. The kernel's boxes were repaired, but nothing proves them. |
| `measure.cpp` | 917 | Translated for its error bound. The kernel tells the largest estimate for one face, not how far a volume may be off, and does not close the gaps between faces. |
| `step_file.cpp`, the writing and the instancing of STEP in `shim.cpp` | 1600 | Not translated here: `occt_step::for_datum` has them already. |
| `meshed.cpp` | 223 | Translated: it says when a mesh has a hole. |

## Every function

Kind: **call** a plain call of the kernel, with the checks of its input. **own** datum's own logic, to be translated.
**bound** something the kernel does not prove, to be translated. **hook** for tests of the C++ side; goes away.
State: **done**. Three hooks for tests are only declared, see below.

### Context, history, batches: `context.rs`, `history.rs`, `batch.rs`, `error.rs`

| function | kind | state | |
|---|---|---|---|
| `new_ctx`, `occt_version` | own | done | `datum-occt` adds the hash of all sources to the version, so a changed kernel misses every cache. |
| `arena_len`, `arena_epoch`, `arena_mark_live`, `arena_truncate` | own | done | |
| `arena_export`, `arena_import` | own | done | |
| `memo_keep`, `memo_instance`, `freeze_operands` | own | done | |
| `face_total`, `face_history` | own | done | |

### Primitives and moves: `primitives.rs`, `transforms.rs`

| function | kind | state | |
|---|---|---|---|
| `cylinder`, `cone`, `box3`, `sphere`, `revolve` | call | done | `occt_prim::api`, `MakeRevol` |
| `translate`, `rotate`, `rotate_z`, `mirror` | call | done | `modifier::Transform` |
| `locate` | call | done | A location, no copy. |

### Profiles and surfaces: `profiles.rs`, `surfaces.rs`

| function | kind | state | |
|---|---|---|---|
| `profile`, `extrude` | call | done | `find_surface::make_face_wire`, `MakePrism` |
| `revolve_profile` | call | done | `MakeRevol`; the profile must not cross the axis. |
| `profile_outline`, `profile_area` | call | done | `occt_gce` for arcs, `MakeWire`, `MakeFace` |
| `profile_ellipse` | call | done | One edge, which begins at +X. |
| `profile_spline` | call | done | `GeomApiInterpolate`: closed, C1 at the first point and C2 at the others. `InterCurveCurve` finds where it crosses itself. |
| `offset_profile` | call | done | `MakeWireOffset` with round corners: one loop, or an error. |
| `fillet_profile` | call | done | `MakeFillet2d`. The holes of a face stay; the C++ side refuses such a face. |
| `face_surface_types` | call | done | |
| `face_leans` | own | done | A measurement for tests: the smallest angle of each face against a direction. Not on the C++ side. |
| `surface_patch`, `trim_surface` | call | done | `MakeFace` |
| `stitch` | call | done | `occt_sewing`, `orient_closed_solid`, `primitives::sound_solid` |
| `thicken` | call | done | `MakeThickSolid`, the simple one, `primitives::sound_solid` |

### Booleans and compounds: `booleans.rs`

| function | kind | state | |
|---|---|---|---|
| `cut`, `fuse`, `fuse_many`, `intersect`, `construct` | call | done | `BooleanOperation`, non-destructive. `E0417` where the volume of the result is none that its operands allow, where a point shows it wrong (`second_look.rs`), where two operands are said to share nothing and faces of their solids cross, or where the result is an open surface. |
| operands of several solids: `groups.rs` | own | done | See below. |
| `booleans`, `cut_measures`, `shape_measures` | own | done | |
| `compound`, `compound_children`, `solids_of` | call | done | |
| `prism_solid` | own | done | The body and the prisms of the faces that look ahead, in one fuse. `E0417` for a curved face that looks both ways. |
| `connected_pieces` | own | done | A fuse, then shells inside one another: `outer_shell`, `SolidClassifier`. |
| `valid_single_solid` | call | done | |

**Operands of several solids.** A `union` keeps its members apart, and so does a cut or an intersect of it: what two of them
share is an interference, also after something was cut from both (#297). The kernel does not cross the solids within one
argument. Where two of them overlap or touch, it loses one of them, or the whole cut (#92). Whether two may do so is told by
their boxes. Then:

- A fuse takes every solid as an argument of its own, also where they only touch: it welds them.
- A cut is made for each solid of the base by itself. Its tools are those solids of the tool whose boxes reach it, each an
  argument of its own: what two of them take away together counts once. A solid that none reaches stays the shape it was.
- An intersect is made for each solid of the one side with each solid of the other whose box reaches it.

The result is one compound of what each solid became, in the order of the solids. A face of the result names the face it was
through the boolean it comes from. Each of these booleans is held against its own operands (`require_volume_of`), which the
whole cannot be: the volume of a group counts twice what two of its solids share.

All in one boolean, two solids would share the cells that both hold, and the outline of the one would be drawn into the faces of
the other. A group whose solids lie apart is one argument in one boolean. The C++ side gives the same bodies where it gives any.
It often says `E0417` for operands that overlap themselves, it leaves solids of a fuse apart that the other operand does not
touch, and it can cut a solid out of another one of its own group that lies wholly around it.

### Fillets, chamfers, offsets, shells, regions: `blends.rs`, `regions.rs`

| function | kind | state | |
|---|---|---|---|
| `fillet`, `chamfer`, `fillet_edges`, `chamfer_edges` | call | done | `MakeFillet` / `MakeChamfer`. Every result is checked: closed, valid, as many solids, a volume the round can account for. A round of one radius follows the ball that rolls between the faces; the C++ side takes OCCT's circles across the edge. Rounds are asked for within 1e-5 mm, not the 1e-4 mm of the kernel: only so a corner of three rounds between flat sides is surely a sphere. The ways, in this order: the ball within 1e-5, OCCT's circles within 1e-5, the circles within 1e-4. The later ones are tried where the first does not build, leaves faces more than 0.01 mm apart, or rolls on an edge; then the smallest gap wins, and a body with such a gap must get triangles. What is refused is tried on a copy with its flush faces joined, and on one with its balls turned so that no pole lies at the edges (`DEPARTURES.md`). |
| `round_in` | own | done | The choice of edges, and why a fillet failed, are datum's. Needs the stripe status and the faulty contours of the builder. |
| `offset_shape` | call | done | `MakeOffsetShape::perform_by_join`; `BRepOffset_MakeOffset::SelfInter` is not ported, OpenCASCADE does not call it from there. |
| `shell` | call | done | `MakeThickSolid::make_thick_solid_by_join` |
| `edges_in_region` | own | done | Crossings of an edge with the faces of a region: `occt_classify::inter` |
| `classify_points`, `faces_in_region` | own | done | `SolidClassifier` alone. |
| `region_overlap` | call | done | A common of a compound of faces with a solid, and its area. |
| `surface_curvature_near` | own | done | `SLProps`, projections on edges and faces |

### Sweeps, lofts, threads, gears: `sweeps.rs`, `sweeps/`

| function | kind | state | |
|---|---|---|---|
| `gear_prism`, `loft` | call | done | `ThruSections`; `primitives::sound_solid` for placed sections. An error where a wall goes through itself (`crossing_itself`); the C++ side takes it. An error where the volume is negative: that walls cross each other is not looked for in a loft of parallel sections. |
| `sweep`, `analytic_sweep_sections` | own | done | `around.rs`: a circle or a helix in pieces, `MakePipeShell`, sewn. The arc of `sweep` is one pipe. An error for a section that reaches across the axis. |
| `sweep_point_path` | own | done | `along.rs`; stations, upward direction and profile in `spine.rs`, walls and sewing in `stretch.rs`. |
| `sweep_segment_path` | own | done | `segments.rs`: prisms, solids of revolution and pipes, sewn. |
| `sample_point_path_spine` | call | done | `occt_approx::GeomApiInterpolate` |

Whether a sweep runs into itself (`apart.rs`) is asked of `occt_brepextrema::nearest`. The C++ side asks `BRepExtrema_DistShapeShape` and
confirms each answer, for that finds a distance of 0 between bodies that are apart.

### The space a part moves through: `swept/`

| function | kind | state | |
|---|---|---|---|
| `swept_volume` | own | done | `swept/mod.rs` explains the method and names its files. What is seen of the part from both ends of the move, on its own surfaces, and upright walls between. No boolean, no mesh. |
| `swept_volume_with` | own | done | The same with a flat post where no face can be carried on. Not reachable from the language. |
| `swept_mends` | own | done | Where a swept volume is not the exact one (`W0967`). |

The C++ side has none, and says so (`E0967`). With a clearance the part is grown first, face by face (`swept/grower.rs`), not by the
kernel's offset: that one can come out valid and still lack a piece, or run through itself.

Several attempts are made (`swept/ladder.rs`), and none passes unchecked: the volume has to be a valid solid seen from both sides, is
held against the part in the middles of triangles and 0.003 mm beside its walls and edges (`swept/check.rs`), with a clearance its
distance from the part as it was given is measured all along its edges and on its faces (`swept/play.rs`: the grown part is not taken for
right), and a block is cut with it once, by the boolean of a `cut` (`swept/cavity.rs`). A border that cannot be drawn does not end an attempt: it is noted with its place, so that
the mending gets all places at once. A part with more than 5,000 faces is mended after its first attempt (`swept/mend.rs`) and refused if
that does not do, any other after all of them. The lowering tells the user where, and the geometry cache keeps that beside the shape
(`datum-core/src/geom/mends.rs`). All of it has a limit of work of its own, which grows with the faces of the part.

Each of these questions is answered in one place, and nowhere a second time with a number of its own: two places that decide the same
with two numbers contradict each other at some part, and the borders there do not close.

| question | where |
|---|---|
| Are two corners one? | `is_one` in `table.rs`: for the corners, for borders between two, for walls that would be divided, for the vertices of the result |
| Where is a corner? | `table.rs`: at the end of an edge or a fold, at a place on it, or where two of them meet in space. All borders are drawn between these places. No height is read off a face over a place of the map where a curve of that face goes through it. |
| Where do two borders of one face meet? | `real_meeting` in `table.rs` |
| Is a narrow region there at all? | `is_a_line` in `borders.rs` |
| Where does a fold end? | `straight_on` in `curves.rs` |
| One layer of a face over a place, or two? | `Search::from` in `locate.rs` |
| How far from the clearance may something grown be? | `may_stray` in `grower.rs`: 1 %, and at most 0.002 mm. `held.rs` holds every grown edge and face against it and fits again what is off. |
| How near to the part may a result be? | `least` in `play.rs`: the clearance less that, and less the 0.00002 mm that a curve of the sweep may be off. |
| Do two faces go on into each other at an edge? | `is_flat` in `grower.rs` |
| Does a corner need more than one arc between the same faces, or its own edges with roundings? | `find_arcs` and `part_corners` in `grower.rs`: only where more is missing than `may_stray` allows. A rounding for less only adds borders that run beside others by next to nothing. |

Open:

- How far the two faces of an edge are apart is not asked per edge. A file whose faces are more than about 1e-5 mm apart often does not
  come out. The next step: a gap for every edge, and points and curves nearer than that are one, there only.
- Lengths such as the distance at which points of the map are one are numbers, and do not follow from the size of the part: a part ten
  times as large comes out less often.
- The trial cut is made from one block, square to the move. A block that leans, or ends on a face of the volume, can still fail (E0417).
- `datum assembly` does not check the fit of such a cavity.

### Volumes, areas, boxes: `volumes.rs`, `bounds.rs`

| function | kind | state | |
|---|---|---|---|
| `volume`, `surface_area` | bound | done | `integral.rs`: from knot to knot, with the gaps between faces closed. The kernel's own integral is told only where a face lacks an edge, with an infinite error. |
| `volume_bounds` | own | done | Only what was measured already. |
| `volume_error` | bound | done | What a Kronrod rule and the Gauss rule inside it differ by, added up over all pieces, and what is open. |
| `volume_adds_up` | own | done | `operands.rs` finds the bodies of a mesh. |
| `open_surface` | own | done | |
| `centroid` | bound | done | From the same integral as the volume; refused when it may be off by more than 1e-4 mm. |
| `survey` | bound | done | Moments with their errors; `skins.rs` for a mesh that runs through itself. |
| `measure_bbox`, `measure_bbox_tight`, `bounding_extent` | call | done | `brep_bnd_lib::add`, `add_optimal` |
| `loose_geometry` | bound | done | A curve or a surface is turned into a spline, exactly, and lies within the box of its poles. No box for the parallel of a curve or a surface. |
| `measure_mate` | own | done | The largest cylinder or plane, and which of equal ones. |

### Pairs: `pairs.rs`, `operands.rs`, `skins.rs`

| function | kind | state | |
|---|---|---|---|
| `distance`, `separation`, `separation_exceeds` | call | done | `occt_brepextrema::nearest`: `nearest`, `within`. Not `DistShapeShape`, which starts from a coarse grid (#180). One in the other: a corner of each piece, `Body::holds`. |
| `common_volume` | own | done | Nothing where the surfaces are apart and none is in the other; else a boolean for every two solids, and one of all together for those of one side that overlap. An error where the boolean contradicts what is cheap to see: more than the smaller one has, less than a ball that lies in both, nothing though a place is found where the faces cross (`crossing`, a search that ends soon), or all of one though a point of it lies outside of the other (`second_look.rs`). The boolean looks for all such places and ends with an error itself where it cannot tell. |
| `pair_query`, `exact_pairs` | own | done | On top of these. |
| `interference_within`, `volume_overlaps` | own | done | Every pair within a shape, with its centre and box. The bodies of a mesh come from `skins.rs`, as solids with their cavities: the C++ side refuses a mesh with a cavity. |
| `least_shared` | bound | done | The common itself. |
| `new_solid_facts` | own | done | Empty. What is known of a shape is kept by the context (`operands.rs`), without its place. |

### Bearings and rays: `contacts.rs`

| function | kind | state | |
|---|---|---|---|
| `planar_bearing`, `planar_bearing_measure` | own | done | Thin prisms of both flat faces and their common. |
| `cylindrical_spans`, `conical_spans` | own | done | |
| `ray_hits` | call | done | `CurvesFaceIntersector`. A free face is crossed by bounds on its pieces (`occt_classify::pieces`), and a line that touches one is asked again beside it. |

### Meshes: `meshes.rs`, `meshed.rs`, `mesh_bounds.rs`

| function | kind | state | |
|---|---|---|---|
| `triangulate`, `write_stl` | own | done | `IncrementalMesh`, then every triangle that is measured to be off is split (`MeshedFace::split_to`). The shape is meshed again, finer, only where the lines of the edges are off or a face has no triangles. An error for a deflection that is not reached and for a hole. The slot of the shape keeps the last triangles. `write_stl_of` (not of the bridge) writes triangles that are at hand in the same format. |
| `collision_mesh`, `solids_collision_mesh` | bound | done | A proven band for each plane face. A curved face that the mesher says is off by more than 0.0125 mm is split until that is proven (`Curved`); a face without a proof keeps what the mesher says. |
| `collision_face_bounds` | hook | done | `mesh_samples.rs` holds those bounds against samples. |
| `face_counts` | own | done | |
| `mesh_triangles`, `all_solid` | own | done | |
| `missing_without_small_faces` | hook | done | For `faces_missing` in `meshed.rs`. |

What the C++ side does besides, and is not needed here: finer rounds of the mesher before triangles are split, the geometric bound
beside the parametric one (the latter is looked at in smaller pieces instead), settings of the mesher for sweeps alone.

### Exact bytes and descriptions: `brep.rs`, `describe.rs`

| function | kind | state | |
|---|---|---|---|
| `brep_check_valid`, `has_mesh`, `pairs_share` | call | done | |
| `brep_write`, `brep_bytes`, `brep_load` | call | done | `occt_topo::exact`. The formats of OpenCASCADE compute locations, directions and frames again when they are read; this one keeps every number. `brep_bytes` reads the bytes back and compares them all the same. |
| `shape_contents`, `mesh_keys` | own | done | On top of these bytes. |
| `describe_brep`, `brep_rebuild` | own | done | `describe.rs`, with the form of the record. |

### Files: `step.rs`, `import.rs`, `facets.rs`, `stl.rs`

| function | kind | state | |
|---|---|---|---|
| `write_step`, `write_step_named`, `write_step_assembly`, `step_contents` | call | done | `occt_step::for_datum` has them under the same names. |
| `import_step`, `import_assembly`, `import_step_product`, `import_step_product_with`, `inspect_step` | call | done | The same. `facets.rs` makes surfaces for bodies of triangles, with `nested.rs`. A product or all bodies are read together with the files that the file names; a whole file or its members are not, and a product that is in another file is an error there. What cannot be read of a body (a number, a face, a whole body) is an error that names the entity and its product; OpenCASCADE leaves it out without a word. |
| `import_stl` | own | done | `stl.rs` reads the triangles, `make_shape_on_mesh` makes a face of each. Corners that differ in the last digits of the file are one, but only where a side has no triangle beside it (`joined`), so nothing small is lost. The reader of `occt-io` passes over what it cannot read; here that is an error. |
| `xcaf_open_documents` | hook | done | Always 0. |

### Drawings and sections: `drawings.rs`

| function | kind | state | |
|---|---|---|---|
| `project_hlr`, `project_hlr_bodies` | call | done | `occt_hlr`: the edges of the seen and hidden outlines |
| `swept_outline` | own | done | The outline of the hidden lines, `ConnectEdgesToWires`, a parallel (`OffsetWire`), a prism. |
| `section` | own | done | A common with a half space, and the outlines of the new faces. |
| `section_plane_on_face` | call | done | `add_optimal` |
| `section_curves` | call | done | `SectionApi` |
| `laser_profile` | own | done | `UnifySameDomain`, and that the part is a plate. |

### The viewer: `viewer/`

| function | kind | state | |
|---|---|---|---|
| `own_frame`, `turned_face_boxes` | call | done | |
| `new_display_model`, `face_keys`, `face_part`, `display_body` | own | done | The steps of the mesher one by one: `discretize_edges`, `heal_model`, `pre_process_model`, then `MeshAlgo` for each face by itself. |
| `closest_points` | own | done | `occt_brepextrema::nearest`; `viewer_closest.cpp` is not translated. |
| `point_on` | own | done | |

### Hooks for tests: `test_hooks.rs`

These look into the C++ side. A switch does nothing here and a counter is 0.

`set_gap_reference`, `gap_engine_queries`, `set_common_reference`, `set_imprint_crossings`, `set_crossing_looks`,
`outer_shells_known`, `boolean_witnesses`, `common_checks_skipped`, `common_pairs_left_out`, `separation_pairs_measured`,
`piece_looks`, `last_facts_shapes`, `cone_crossings_end` (true).

These are errors, and go: `check_boolean_volume`, `boolean_volume_allowed`, `overlap`, `face_crossings`, `nearer_than`.

`spline_outside` (`bounds.cpp`) and `beside_chord` (`chords.cpp`) are errors too: neither file is translated. `spline_counts` (how many
splines there are; none has anything left to write) is only declared.

## What the tests show of the kernel

The C++ side holds every boolean against its operands and says `E0417` when the kernel is wrong. Here the kernel looks for every
place where two faces cross, and says so itself when it cannot tell. The check of the result is weaker. It
sees a volume that the operands cannot allow. Where the volumes say that one operand lies wholly in another, or that they share
nothing, it also looks at a few points well inside each solid (`second_look.rs`): its centre of mass, and points between
opposite faces. A point that contradicts the answer is `E0417`, and for a measurement an error without that code. A point within
0.001 mm of a wall says nothing. What the check does not see: a result that is wrong in a part only, any
result of a fuse, or of a cut of one solid, where solids of one operand may overlap each other, and any result of an operand
whose volume is not known.

No test of `datum-occt`, `datum-cli`, `datum-core`, `datum-param` and `datum-kernel` fails with the Rust kernel.

A panic of the kernel is an error, and Rust's own message about it does not reach stderr: a hook in `error.rs` keeps quiet while
the thread is in a call of the bridge or runs items of a loop of the kernel. Every other panic goes to the hook that was there before.
