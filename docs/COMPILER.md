# Working on the compiler

You are modifying the Rust compiler. The whole compiler is `datum-core` (no
geometry kernel in it); `datum-occt` is the geometry backend; `datum-cli` is the
`datum` binary.

## Workspace module map

```
crates/datum-core/    library: the whole compiler (no OCCT dependency)
  src/
    token.rs lexer.rs        logos lexer → tokens (+ every `//` comment, recorded)
    string_lit.rs            the escapes of a string literal, read (E0541) and written back (`quote`)
    doc.rs                   `///` doc comments attached to fn parameters / struct fields / contexts: a parameter's DESCRIPTION (E0960)
    ast.rs parser.rs         chumsky parser → AST (ast/walk.rs: every expression below a node)
    units.rs types.rs        dimensions (f64 + exponent-vector Dimension, unit suffixes) and the type lattice
    typeck.rs                dimensioned type checker (typeck/text.rs: what `label` prints, what a `Text` is not)
    ir.rs eval.rs            fuel-limited evaluator → normalized design IR
    eval/curve.rs            owned expressions over one input, with value and slope bounds in canonical units
    eval/segments.rs         `segment_path` (`path_line` / `path_turn` / `path_bend`, optional clothoid transitions) kept as authored in `Path::Segments` (E0528)
    eval/params.rs           the parameters of the exported function in a parametric run: free, or derived by a default formula
    eval/call_texts.rs       the texts the calls of a function pass, by value (which emits differ in more than numbers)
    eval/text.rs             `Text` values: literals, `label`, the numbers printed in a text and their tracking (`ParamRecord::texts`)
    eval/font.rs             the fonts a module binds with `import_font`, read by module.rs (E0544)
    param/ (mod.rs expr.rs)  parametric export, phase 1: the hash-consed expression graph over a part fn's parameters + the evaluator's symbolic shadow of every number, guards, structural params (`Design::param`, `compile_parametric`, E0901); text_widths.rs: which numbers hold the width of a text, found by moving the width
    gear.rs gear/            involute gears (spur, helical, ring): numbers, limits, outlines (roll.rs: whether two go into each other or jam while they roll; worm.rs, bevel.rs: worms and bevel gears)
    gear_drive.rs            `gear_drive(a, b)`: the two gears, the pitch point they share (`Pitch::senses`: the one rule for which way they turn each other); each kind of pair is a file that answers `pitch` and `misfit`
    gear_drive/              parallel.rs: gears on parallel axes, one formula for outer pairs, rings and helical teeth: distance, play, phase, the teeth that touch along the way; crossed.rs: worm drives and helical gears on shafts that cross, which touch in points; bevel.rs: intersecting pitch cones, play, virtual spur ratio and contact on a sphere; held.rs: whether one pair of teeth follows the other on the way, for all three; lag.rs: how far a driven gear lags where the edge of a tooth has to push on; tips.rs: whether the tips of crossed gears pass the finished mate beside its flanks; planets.rs: a part that meshes twice; flanks.rs: the flanks that the finished part still has, read off the kernel's triangles; section.rs: the outline of all its material where the other gear is; rack_roll.rs: whether a finished rack and its pinion pass each other beside the flanks that push (the rack as a wheel with the radius of its bend); meshing.rs: whether the finished parts hold each other over the whole way (`Teeth`, E0526)
    module.rs                Go-style module loader (import, pub visibility, embedded std/links.datum)
    naming.rs                part names (`part.name = "…"`): plain-name rule, distinct-part checks, the project file `datum.toml` (convention; `[tree]` folder rules, E0950), the name registry (E0200–E0210, W0200–W0202)
    writes.rs                the files that a design was made from, which no command and no call from Python writes over (E0510): `Inputs` of a run, `MadeFrom` of a design that is kept
    imported_files.rs        what the kernel reads for an import: the STEP files that a STEP file names, and what is in them for the key of a cached verdict
    export_files.rs          the files of an export: staged, then moved into place all at once
    partlist.rs              the part list `datum names csv`: `[partlist]` columns of datum.toml (E0965), rows, CSV for Excel, registry dates (W0965, W0966)
    part_list.rs             the part list of the exploded sheet: what every body of one assembly is called and which are the same thing, by the names and rules of the bill of materials and the print plan
    context.rs               module `context` parameters: lowered to leading fn parameters + passing at calls (E0122–E0128, N0002)
    text/                    label.rs: a number as `label` prints it (W0542); the letters of a `text_profile` as exact areas (outline.rs: loops of lines, arcs and Bézier curves, their box and area; union.rs: areas that overlap become one outline, in the plane and exact; lettering.rs: the technical lettering, a table of centre lines per character, its spacing and widest strokes, golden outlines in lettering/snapshots/; stroke.rs: the outline of a round pen along lines and arcs; font.rs: a font file (`import_font`), its letters and kerning; direction.rs: letters that run to the left, and no text both ways (E0540); call.rs: the arguments of `text_profile` / `text_width`, options by name (E0542); content.rs, size.rs: which texts, heights and strokes can be set (E0540, E0543); layout.rs: lines, tabs, `align`, what a text costs in fuel; kept.rs: each technical letter made once per evaluation; solid.rs: `extrude`, one group of separate solids, each shape built once; kernel tests datum-occt/tests/text.rs; mirrored.rs: a text that comes out mirrored, W0540; centres.rs: the centres of letters that fall out of the finished part, W0541, tests datum-occt/tests/text_centres.rs)
    tune.rs                  the numbers of a whole design that can be tried out without a file: which expression sets each (`discover`), other values in the loaded program (`apply`), what every formula comes to (`resolve`)
    joints.rs                the mechanism joints of a compile: their names, which number of the source sets each position (`SetBy`, a `tune` key when a parameter does), positions given in place of the source's before the machine is solved (`compile_loaded_with_joints`; only the viewer asks)
    geom.rs geom_stub.rs     geometry backend trait + OCCT-free stub
    geom/fem.rs              FEM contract: FemCase → GeometryBackend::structural → FemOutcome
    geom/memo.rs             backend geometry memo (P2): structural key → one kernel build, private copies
    geom/display.rs          what a backend gives the viewer: PlacedMesh (a body's DisplayMesh — triangles by face, exact face / edge facts — in its own frame with a key, and where it stands), closest points, single closest points, single exact points (GeometryBackend::display_meshes, closest_points, point_on, …)
    geom/origin.rs           face origins: which construction node made each face of a lowered shape (GeometryBackend::face_history per kernel operation → OriginTable, relative, kept with memo slots / cache entries / worker bundles → face_origins)
    geom/mate_seat.rs        where a bought part stands in the pocket or channel made for it: by its mate face, wherever its file has it
    geom/mends.rs            what a lowering tells the user, each call once, and what a cached shape has to tell of itself (`W0967`)
    geom/parallel.rs         parallel lowering: closed member sub-trees lowered on worker backends, adopted in walk order
    geom/brep.rs             BrepDesc: a built shape's exact B-rep as kernel-neutral data (GeometryBackend::describe_brep) — the frozen bodies of a parametric export
    tree_walk.rs             the walk down the tree of a part that knows where each shape stands, through `move`, `rotate`, `mirror` and patterns (printed threads, texts)
    assembly.rs              connector-pair graph solver
    seating.rs               which member a connector seats (the one rule every reader of the graph asks), where the parts of a group inside a part stand (`eval::settled` evaluates again and builds the group with them there, `Design::seated`; E0335), and the connectors that would move a part or a group but place none (E0336–E0339)
    stack_height.rs          where the parts stand that bolts and face mates without locators stack along `+Z` (E0369, W0370): read from the construction, else measured once in the evaluation (`eval::settled`) by the kernel that the program names (`measure_with`, called first in `main`) and kept in `Design::stacks`; stack_height/kernel.rs: the flat faces of two parts that meet, the farthest first, and what else the two share there
    assembly_collision.rs    collision detection; assembly_collision/bolts.rs: every bolt with a locator, and its nut, against the parts it does not join; assembly_collision/beside.rs: what stands beside the springs (hardware, and what a printed screw turns past them), one list for the finished pose and for their motion
    retention.rs             nest retention + pin / guide slide-off proofs on the solved geometry (E0366); retention/slide_off.rs: what stops a part before it is off its pin / guide; retention/cage.rs: the one question asked of every pivot, slide, rail and nest: the room of places and turns round the part that its finished guide and the stops at both ends do not let it out of (retention/wall.rs: whether one side of that room is shut, at every angle and place; retention/plan_view.rs: a body's section across the axis from its collision mesh; retention/turns.rs: the angles a joint can take, a `rail` tying a turn only as far as its guide is shown to stop it); retention/way_round.rs: an angle at which a part that is not held comes off; retention/bore.rs: a pin in its bore by exact rays, where a hub is off it, and how far it holds while the machine is mounted; retention/body.rs: the material of a whole rigid body along rays; retention/nest.rs: whether a nested part stays in its pocket, a dovetail's tail in its socket, and whether the pocket stops the part's turn, asked of the same room; retention/groove.rs: a tenon's capture in its groove, a plane certificate on exact rays (a `rail_along`'s, and a `rail`'s while the machine is mounted); retention/travel.rs: the run-off proof of a `rail_along` carriage, or of the track over a fixed one (a stop before either end of its path, its capture in the path's sections); retention/follow.rs: that capture between two sections, the guide's walls followed along the path by exact rays; retention/slid.rs: the numbers of a claim
    insertion.rs             insertion-order solver (keyed-joint turn + snap certified interference); its pairs judged on meshes in parallel
    insertion/hardware.rs    bolts (with washer) and panel nuts as items of the order: their places (`Hardware`, shared with the spring search), ways, tool room, threads; `HardwareStep`, `StuckHardware`
    insertion/dismantle.rs   the state of a located assembly taken apart: verdicts (`Judge`), what has left in which order (`Dismantling`), hardware moved to its earliest place
    insertion/proof.rs       why no order can exist, whatever is tried (`Proof`): what is measured on a bolt, a spring or a joint alone, two bodies in the same place, two parts that no motion takes apart (proof/apart.rs; the pairs that are asked: proof/pairs.rs); all that a proof may read is in proof/finished.rs: what holds of the finished machine in every order, never a state of the search or a body as it is drawn before it is installed. `OrderOutcome::Blocked` holds one, and only this file makes one; `explained` has the last word on every order that was not found
    insertion/no_way.rs      what is told where no way was found and nothing is proven (`NoWay`: INDETERMINATE, exit 3): the parts, how far each comes (`LocatedGeom::farthest` in aside.rs) and what it meets there, what was tried, whether a limit of work ended that
    insertion/reach.rs       whether a bolt gets as far as the part it is screwed into, from where its head sits (`Reach`): the one rule of all three searches, asked before any of them
    insertion/spots.rs       bolts without a locator, all together: where each may be when every other one has a place, too (`settle`), and the search along the mates with bolts at several places (`wherever`); spots/seats.rs: whether each finds a place of its own beside the others (`seats`, a bounded search)
    insertion/stack.rs       those bolts brought into the order of an un-located assembly; stack/judged.rs: the verdicts of each at each of its places, and whether an order is asked for that holds at all of them or at one
    insertion/aboard.rs      `reference(…)` geometry fixed to a part or nested with it goes along with it and is in the way wherever that is (`Aboard`; one rule for every search: ask `with_hardware` / `along` what moves, `present` what is in the way); set apart, with a step of its own, where nothing fixes it or nothing gets in otherwise; only what a design names with `place(…)` is left out here (`insertion/place.rs`), and `in_a_place` names what a machine that does not go together may stand in. `LocatedGeom::reload` is the one place that changes what goes along: it brings ways, hardware and memos up to date
    insertion/place.rs      the place the machine stands in (`place(…)`): there as long as a bolt, a panel nut or a printed screw into it is in, so what leaves before those (goes in after them) has it in its way; first they are taken out with everything on, else what covers them comes out before (`next`); `InsertionOrder::in_place` is the moment, the instructions have a step for it. Asked by the search along the mates, the one with springs and `insertion/stack.rs`; a ride's chain is in by then
    insertion/far_side.rs    what is joined to that place, or held through a hole of it, and does not come out of it as one with the ground part (`ways_out`: by the ways that the ground part has): it goes in there too, like a bolt into the place. the way with the least left on it is taken, and another one that leaves as little where that finds no order; what cannot come in any more once the machine stands may lie there first, in an order of its own (`Out::first`); a place that nothing goes into is not there yet then, it comes last (`place::that_come_last`). A machine without locators is INDETERMINATE then, and so is one with a living hinge (`left_behind`)
    insertion/stuck.rs       when the search with springs goes back to an earlier step (`does_more`: the one list of what a part does besides being in the way), and which parts get out in no order at all, found in one go (`left_in_every_order`): with one of those nothing else is tried in another order, no screw is tilted, and the part is named with what is in its way
    insertion/bench.rs       a group put together on its own before it goes in as one unit: how each part and each bolt comes off it there, past what else is on it (bought parts included)
    insertion/between.rs     a straight way without gaps: where between two samples of a sweep the bodies may meet, and one more sample there (collide/swept.rs says where: the common volume of two meshes on every pose of a stretch, `Between`)
    insertion/shares.rs      what counts as nothing on a way (`Shares`): 0.01 mm³ for everything that moves, beyond what two parts share where they sit; that may stay, and not grow, until they are apart
    insertion/leads.rs       where the faces round a part lead it (`Leads`): the ways of what a link carries, of every part nothing else gets out, and of the search for a path with turns
    insertion/aside.rs       where a part that goes straight on turns aside (`Asked`): how far it can go, and from where on nothing is in its way aside, asked of what gets out on no other way (`LocatedGeom::turn_aside`, `SpringSearch::turn_aside`); looked for on single poses of the meshes, then judged like every other way; all the parts of one state share a limit of work (`Limit`), in rounds: what one leaves goes to the others, and what has begun is finished (a pose is priced by the triangles near it, `collide::triangles_between`)
    insertion/overlap.rs     which parts collide where they stand, by the collision check's own verdict (`assembly_collision::colliding_pairs`): no way with turns or bends is looked for them, and the answer names both, once: as a proof (`proof::Collision`) where it is so at every angle of a printed screw and with every leaf installed
    insertion/links.rs       a link of a ride's chain put together with what it carries, on the bench, along its mates or where the faces round a part lead it, and whether that is before its link is snapped on or when the chain is together in its straight line (`Loads`)
    insertion/teeth.rs       a helical gear, alone or with the parts fastened to it, turned out of its mates as its teeth lead it (`gear_drive`); only a proposal, every pair is certified on the whole way (`rigid_path::Search::in_the_way`: `pair_clear`, and off a face square to the way by a cut in it)
    insertion/threading.rs   a `rail_along` carriage threaded out along its path to an open end, or the track off its carriage(s), alone or as one unit with what it still carries (put together on the bench first), the bolts between and the environment geometry on them included; only what leaves moves, with the pinions that it rolls and the gears that these turn, posed without the solver (certified by motion_check::travel_clearance); `Replay`, the same run for the mounting steps
    insertion/together.rs    the bodies of the search as they are for each other where printed screws turn some of them (`LocatedGeom::body`), one for each set of turns that a body can share
    insertion/pieces.rs      pieces of a body without a collision mesh (an import with a face the mesher cannot follow), cut out once for all sweeps in one place
    insertion/rigid_path.rs  the last resort of a stalled order: a bounded search for a path with turns, certified over every interval (work counted in mesh judgements)
    insertion/advanced.rs    that search on an assembly state: single parts, pre-assembled groups, and up to two ranged joints opened and closed again within the step
    insertion/fastener_path.rs  a printed screw tilted out after its threads are clear
    collide.rs               mesh collision for the sweeps: per-part meshes with a measured deviation, BVH distance / crossing / penetration queries, overlap proofs and volume estimates; three certificates for the joint proofs (`proves_overlap`, `clear_of_region`, `starts_outside`)
    joint.rs                 retained joints: ball_joint/hinge_joint sizing, proofs, kernel cross-check, attachment
    joint/surface.rs         the free motion of a joint's mover proven from its body's surface mesh, cell by cell; the kernel cuts the body only where that proves nothing, so small detail far from the joint costs next to nothing
    joint_lock.rs            W5c locked snaps (snap_locked) + rigid snap pegs (peg_joint): collar/pawl sizing, strength + lock proofs
    joint_tongue.rs          W5d tongue snaps (tongue_joint): a rigid attachment locked by its own geometry — sizing, seat/tongue geometry, strength + play proofs, kernel keep-out
    dovetail.rs              dovetails (dovetail_joint / lap_dovetail + joint(socket, tail)): a split part's tail on a 45° stop ledge, or the opposed tails of a stacked lap (stop = the lap face; `supported`) — geometry, the analytic undercut / fit / strength / printable proofs (check) and the measured ones (`datum assembly`, its dovetail table), E0793–E0799, W0787–W0789
    route.rs                 W6 kinematics math: kernel-exact point-path spine, proven arc length, chain closure + tensioner, certified motion sweep (+ joint ranges in each joint's frame)
    areas.rs                 filled areas of a flat drawing (a sketch of letters, a laser contour): each a loop of lines and arcs with holes, apart from each other or nested in a hole (`check_areas`)
    laser.rs                 the cut paths of a laser plate: the contours moved by half the kerf, the proof that the beam reaches every edge (corners down to 15°, no slot narrower than the kerf, E0512), SVG and DXF
    segment_path.rs          the exact spine of a `segment_path`: lines, arcs and spline-sampled clothoids in arc length, their upright frames, and the pieces the kernel sweeps (`GeometryBackend::sweep_segment_path`: prisms, solids of revolution, guided pipes)
    path_frame.rs            PATH FRAMES (pure Rust, kernel-free): `Rail::frame(s)` = exactly the frame `sweep` seats a profile in at arc length s (point paths via `route`, segment paths via `segment_path`, arcs, helices, `sub_path` windows), the locus of a frame-fixed point (true arc length), stations along it, a dense trace, the sweep fold test, `rack_layout` (`on_path`, `trace_path`, `path_stations`, `sub_path`, `rack_along`; E0520–E0524; kernel cross-check datum-occt/tests/path_frame.rs)
    path_rail.rs             `rail_along` (a keyed carriage travelling along a path: the joint's frames, motion `F(s_h)⁻¹·F(s_h+u)`, the coordinate read back by projection, straight on past an open end) and `rack_drive` (a pinion's pivot turned by the travel: the rolling advance over the pitch radius; the mesh's geometry and phase on a pose, E0525–E0527)
    path_rail/seat.rs        where a `rack_drive` is in an assembly: the parts with the teeth, the joint that moves the pinion along the rack (`rail_along`, `rail`, `slide`, either side of it), the pinion's pivot
    path_rail/teeth.rs       whether the finished teeth of a rack and its pinion hold each other over the way of the carriage: the rack's flanks as planes in the frames of its gaps, where the involute touches them on a straight or bent path
    ride.rs                  W6b `ride(...)`: chain resolved against the graph (link frames from the joints), closed at the build phase, link + idler placement (assembly::solve_walk), E0751–E0756
    ride_motion.rs           W6b `simulate --motion`: link kinds + proven pattern period, the joint-range/tensioner/deviation sweep, certified kernel clearance (E0757–E0759, W0750)
    ride_assembly.rs         W6b how a ride's chain is assembled: open chain one snap per joint (E0763), laid / dropped in (E0764) or threaded from an entry (ride_motion::check_threading: E0764 entry, E0765 along the path, E0766 joint range; route::Ride::threading = the open chain's certified motion); the closing-slack check is ride.rs (E0762)
    bearing.rs               what a bolt meets of a part: what its head or washer bears on (`bears`, `bearing_face`, also under a roof), how high the material round its line reaches (`highest`) and whether the part is round it or beside it (`lies`); bearing/along.rs: at what heights it closes round the line (`along`), so where the thread is; a solid is asked by the kernel, an STL is read off its triangles
    stacked_bolt.rs          a bolt without a position: the places both parts have for it (`places`) and whether there may be others (`elsewhere`), and where its head sits when that is on the stack axis (`head_over`), for its reach, its tool and its drawing alike; which of the two parts is the upper one there (`upper_and_lower`, `orders`: rays, not boxes); stacked_bolt/cells.rs: the piece of a part that is measured at each hole; stacked_bolt/openings.rs: the places in openings that are no round holes (slots, windows, square holes, keyholes, and all of an STL), first those over a thread; stacked_bolt/seen.rs: a part seen along the line by a tree of its triangles, and the middle of an opening; stacked_bolt/look.rs: what a bolt has at a place, and which places are of one kind (every comparison insertion/reach.rs makes goes the same way), of which the ends are measured; stacked_bolt/proof.rs: that none of them was missed, before a bolt is ordered or told to be too short: the plane in squares, each done when what holds at its middle holds for all of it, and nothing of the search used (`Proof`, driven by insertion/reach.rs); where a head falls through right beside a place (`falls_beside`), for all of them
    accessibility.rs         tool access of the finished machine, read by the mounting order (`judge_in_order`: a bolt covered later W0369), and a bolt's tool room (`ToolRoom`)
    discharge.rs             obligation discharge (Pass/Fail/Indeterminate; FEM obligations via fem_run.rs)
    discharge/held.rs        what an obligation is measured on, the one answer for pairs, single operands, volumes and masses: which pieces of an operand a deliverable holds, how much of them (`Kept`) and where each is measured (`At`), as a `Told`; a measurement takes its shapes from that and nowhere else
    discharge/held/fit.rs    … of a pocket and the part that it is made for: both as and where the deliverable has them, the part seated in the pocket only where it has it not
    discharge/held/places.rs … where a shape stands that is there several times, or was made into something else elsewhere, and the shape put there to be measured (`With`, `moved_with`)
    discharge/held/together.rs … where a deliverable has all members of a body together, every group by itself: what they share is measured in each
    discharge/effort.rs      the verdict on a limit of a drive force, a drive torque or a stop reaction, over the travel
    discharge/references.rs  what is not made: `reference(…)` geometry, also moved, mirrored, copied or in a group with a part (`groups_as_made`); obligations, `optimize` and the print files ask it
    fem_run.rs               FEM load case (IR) → FemCase → GeometryBackend::structural (simulate + --fem)
    fem_run/springs.rs       the requested printed-spring FEM cross-check (`spring_fem`: deflection and root strain against the analytic law)
    optimize.rs              parameter + material optimizer
    optimize/emitted.rs      what the optimizer checks, builds and weighs: every deliverable the compiler recorded, together
    optimize/mass.rs         the value of a range at which that weighs least or most
    standard.rs norms.rs     ISO/DIN norm parts
    material.rs fit.rs       material library + fit-class arithmetic
    check.rs diag.rs         static checks; diagnostics and their three styles (coloured, drawn by ariadne, plain); diag/repeated.rs: in the plain one a message that comes again, told by its place and what differs
    dfm.rs                   design-for-manufacture checks (min wall) — buildability pillar
    pipeline.rs process.rs   end-to-end driver + process annotations
    step_count.rs            what a STEP file holds, counted in its text (solids, shells, faces, outlines; every placed copy): each STEP is checked by it before it gets its name
    step_names.rs            the named product tree of a union deliverable (its STEP, `interference(x)` reports)
    shapes.rs                `Shapes`, a design's shape list with an identity: a kept `ShapeId` is read only against the list it was for
    bought.rs                what is bought and not made: a mark `reference(…)` or an import on the WAY from what is emitted to a body (`Way`, `occurrences`), never asked of a shape inside of a part by itself
    fitted.rs                what is fitted into an assembly: every screw, washer, nut and insert once, with its name, the two members it joins, the one it goes with and why, and its place; and the bodies of a bolt (`Bolt`). fitted/room.rs: what each of a bolt's pieces takes up for a check that asks what runs into it, also where its place or its turn is not known. Whoever needs hardware reads this list
    taken_apart.rs           the bodies of an assembly, each listed once with its place (a `union` that is moved as a whole and a pattern are several), and which of them each connector is on: the one place that looks into such a group
    taken_apart/listed.rs    the design whose assemblies list the parts of their moved groups (`listed`, made by the pipeline, and by the evaluator for what it asks of each print; a command takes it with `CompileResult::into_machine`): the parts keep their shapes and ids, `Design::stands` says where each one starts, a new `union` has what is kept by the id of the moved shape; what holds in one deliverable only is `Stand` and `OnPart`, read through the `AssemblyGraph`; what stays whole and why (`Why`, `Design::unseen`)
    bodies.rs                which of these bodies the connectors hold: `loose_bodies`, the no-loose-parts check asked of each body
    build_chain.rs           `Design::build_chain`: the calls and loop passes each shape was built in
    inspect.rs               `datum inspect` analysis: body survey, section-curve fits, ray reports, thread fit (axis, pitch, ISO 68-1 match) + screw/hole pairs
    printed_thread.rs        `printed_thread` / `printed_thread_hole` (+ `_iso`): FDM thread clearances from tested sets, the ISO basis (`Basis`), the ISO export view of STEPs (`iso_export_view`, rewritten in place) and the plain view of the Fusion export (`plain_view`)
    calibration.rs           printer calibration (LANGUAGE.md §11.4): named printers (`Printers`, the default one's precedence `choose_default`), each a measured thread fit per size / piece / print orientation, the `datum-printer.toml` file (E0711), recording a coupon's result; the evaluator applies it to thread calls without a clearance, per part by its `fdm { printer: … }` (eval.rs `eval_printer_setting` E0713, `settle_thread_orientations`: E0712, E0714, W0711–W0713)
    calibration/coupon.rs    the marked thread test coupon as datum source (`datum calibrate coupon`), its machine-readable ladder lines and a best pair read by its marks (`fit_from_marks`)
    calibration/discover.rs  the only I/O: the nearest `datum-printer.toml` walking up from a design (to the repo root), the default printer from `--printer` / datum.toml `[printer] default` / the only printer (E0713), diagnostics with their own source map
    joint_table.rs           ordered joint motions in the mate frame, intended and incidental freedom, retention claims, inverse coordinates and closure rows for the mechanism solver, position checks and drag
    mechanism.rs             pivot / slide / rail / `rail_along` / rest joint coordinates, the loop solver (LM), closure residuals, the check / retention views, turn envelopes / cores, thread zones; a `rack_drive`'s checks on each deliverable's pose (E0526, E0527)
    position.rs              where the members of a linkage are between two solved positions of its drive: a proof, its argument is in the file's head; position/number.rs: numbers with a radius that change along a way; position/chain.rs: the joints of all loops as chains of motions; position/proof.rs: one piece of the way; position/measure.rs: distance, angle and travel of two places over it; position/holds.rs: what the connectors that are no joints hold by themselves, and what they leave open; position/judge.rs: `point_distance`, `frame_angle` and `backtrack` judged in each emitted assembly, for `check`, `verify`, `assembly` and before every write; the words themselves: typeck/position.rs, eval/position.rs
    mechanism/gears.rs       how a train of gears turns: an equation in whole numbers for each pair and each rack, solved (`Coupling`: which pivot follows which), E0529; the way that the ranges leave each pair (`ways`), the pivots that nothing bounds (`frees`)
    mechanism/turning.rs     what turns with a printed screw: the turning units (`Turns`), and the one question that every reader asks of two bodies, which positions they can have to each other: as they are drawn as far as they go along with the same turns (`Turns::shared`), each at any angle of its other ones (`Turns::rounds`). `Standing`, on every `Lowered`: the members for each answer, as all that they take up or, on the retention view and for the proofs (`at_every_angle`), as what they have at every angle; turning/envelope.rs: both read off a mesh, in slices across the axis
    mechanism/follow.rs      following a linkage to a pose: which jump of the drivers is sure to stay on its branch, halving, the bound on the work (follow/: stuck.rs what is there where halving ends (`Halt`: no closed pose, only one out of a joint's range, two ways, not shown, out of work), route.rs the way over a sweep's range, walked once for all its poses, unsaid.rs the poses the source leaves open: W0773, W0776)
    drag.rs                  moving a mechanism by hand, for the viewer: from a pose and a pull on one part (`Drag::pull`) or a value for one joint (`Drag::set`) to the next pose; which joints get a row, which member moves with which and how far it turns on the way (`GlideEdge`), the numbers for letting go (`let_go`), wider ranges from the drawn pose (`widen`). The only file that uses clarabel; no verdict of `datum check` depends on it
    machine.rs               what an assembled machine is made of, for its report: the bodies that move as one, the joints, what can still move, a displacement of a body
    motion_check.rs          the motion sweep: every ranged coordinate swept, moving pairs certified; `travel_clearance`: a `rail_along` carriage's run along its path, certified the same way (the run-off stop, threading)
    motion_check/            hardware.rs: the screws, washers and nuts in a sweep, each a body that moves with its part, told by its name; along.rs: what a `rail_along`'s path or a train of gears bounds between two samples, and where the samples leave it open; period.rs: a pair that a train brings back to where it was gets samples of its own over that stretch; rolling.rs: two parts that turn past each other about two lines, or one (gears in mesh, a planet and its ring): how near they come between two samples, from the train and not from the way of their corners (collide/turning.rs works it out on the meshes: `least_gap`); slide.rs: a body slid straight past others, certified the same way (the slide-off proof); springs.rs: spring certificates on the sweep's samples and subdivision frontier; statics.rs: where the settled statics is certified continuously; drives.rs: which joints drive a machine (`motions`), for the sweep and for every text that names a drive; effort.rs: the settled efforts over the travel of each drive; nearest.rs: the smallest gap of every moving pair, desk.rs: these searches side by side, what they ask of the kernel answered together; position.rs: where a machine stands when measured as built, and the motions that leaves out; shown.rs: how a driver value is written; undecided.rs: samples the linkage could not be followed to; poses.rs: the machine at even steps of a drive (`--poses`) and what each joint passes through; free.rs: a train of gears without a range, swept until it stands as before
    spring.rs                kernel-free spring specifications and applications (`SpringSite`: a force element between located interfaces, no connector edge of its own; a flexure shares its site with one mechanism joint) + the round-wire compression law
    spring/                  the other kinds: wire_ends.rs (EN 13906-2 / -3 extension and torsion springs and their end forms), strip.rs (disc and wave springs), seal.rs (O-ring face glands, geometry only), printed.rs (printed leaf and rectangular-wire coil), elastica.rs (the leaf's large-deflection solve with an optional rigid stem), flexure.rs + flexure/ (the integral living hinge: its one-print mounting, its continuous clearance)
    spring_pose.rs           per-deliverable spring poses on the finished seats, one shape recipe for the proofs and the exports (spring_pose/: general.rs the other kinds, printed.rs printed springs' bearings and roots)
    spring_mount.rs          installing a spring in the insertion order: a compression coil seated, loaded and released along straight withdrawal paths (spring_mount/general.rs: the other kinds' bounded candidates; spring_mount/hold.rs: a closing member HELD by hand until the parts that take its push are in; spring_mount/carry.rs: a closing member CARRIED home on its guides)
    spring_statics.rs        kernel-free quasi-static equilibrium of an emitted assembly: spring energy, `load`s, unilateral `spring_stop` reactions, driver effort (spring_statics/: finished.rs the measured bearing planes, numeric.rs the active-set linear algebra)
    mounting.rs              mounting instructions written from the verified insertion order (incl. maneuvers, the poses of paths with turns, and the bolts with size and count): mounting/write.rs + write/ every step's words and what moves in it (write/references.rs: which step a `reference(…)` is there from), mounting/motions.rs reads the motions off the same order (moves.rs: what they are made of; motions/chain.rs: a chain out of its line beside the machine into its track)
    mounting_pose.rs         where a spring machine emitted off its end stops is put together: another emitted pose of the same machine, or its own set back onto them, one driven slide / rail away
    profile.rs               wall + process CPU time of a phase for the `DATUM_ASSEMBLY_PROFILE` lines (`Stamp`)
    span.rs lib.rs           source spans + crate root
  tests/integration.rs       end-to-end integration tests
  tests/build_chain.rs       the calls and loop passes of `Design::build_chain`
crates/datum-gate/     what a design passes before a file of it is written, for the commands and for Python `export_parts`, and how a report is told (uses the kernel only under its feature `occt`; else everything measured is indeterminate)
  src/gate.rs                the gate itself: the names, the joints and their mounting order, circulations, places, springs and forces (`pre_write_gate`)
  src/export.rs              what a per-part export asks before its first file (`admit`): the files of the design (E0510), then the gate
  src/joints.rs circulation.rs spring_report.rs laser.rs   its parts, each with its report and verdict: retained joints and the insertion order, rides that are threaded in, springs per emitted root, plates for the laser
  src/undecided.rs           `--allow-indeterminate`: what may be written without a proof, and what was
  src/kernel.rs              the kernel backend that the checks of one thread share, and the measurements that the gate and `datum assembly` have in common
  src/report.rs              everything the commands report, in the form its reader needs: plain for a pipe or an agent, `--brief`, `--json`; `hear`: a call from Python gets what speaks against the design, and nothing is printed
  src/records.rs records/    typed joints, bodies, poses, motions and retention claims shared by `datum assembly --json` and Python's AssemblyReport
  src/requirements.rs told.rs sweeps.rs motion.rs gaps.rs   how requirements, numbers, motions and the ride's circulation (`--motion`) are told; gaps.rs: the `gap:` lines under a sweep, and which pairs `--brief` keeps; gaps/way.rs: the one under a `clearance` requirement, for all its pairs
  src/fields.rs              the FEM fields of `datum simulate -o`, as files
  src/mounting_pose.rs       the insertion order of every emitted deliverable, searched once per run and settled on its mounting pose
  src/gate_cache.rs verdict_cache.rs   the cached verdicts of the gate, and those of the assembly checks with their printed reports, replayed on an unchanged design (`DATUM_GATE_CACHE`); build.rs: the hash of the sources in their keys
  src/sources.rs             what a build was made from, every input that can change a shape or a verdict in one table (files, printer calibration, program, switches), for the viewer's "changed since", the mounting search and the cache keys
  src/phases.rs              `datum assembly`'s independent checks side by side, `DATUM_CONCURRENT_PHASES`, as many lanes as the memory holds, `DATUM_ASSEMBLY_LANES`
  src/memory.rs              the available memory (`MemAvailable`, cgroup limits) that bounds the lanes and the concurrent spring roots
crates/datum-cli/     binary `datum`: CLI driver (src/machine.rs and src/machine/: the records of `datum assembly --json` (docs/CLI.md lists their fields, `tests/cli_machine_records.rs` pins them); src/bodies.rs: `--bodies` (bodies/mark.rs: how it knows its own files again); src/help.rs: `datum help <name>`, the passages of the embedded manuals, and the list of all builtins, read from the tables of LANGUAGE.md; src/names.rs: `datum names`; src/calibrate.rs: `datum calibrate coupon` / `record`; src/simulate.rs: `datum simulate`; src/quiet.rs: `verify` run for its verdict alone, by `optimize`; src/inspect.rs: `datum inspect`; src/display/: the viewer's display build, exact queries and pictures (hidden `__display-*` children, `protocol.rs`), mounting.rs: how the scene's assemblies are mounted, searched by a child of its own that compiles the same source again, motion.rs: its parts moved by hand (`datum_core::drag`), by a child that stays and keeps nothing of a drag (motion/shapes.rs: what that does to the shapes: coil springs are squeezed, and what only a build can show is pale), `datum lookup`, `draw --color-by`, sheet.rs: `draw --exploded` (sheet/paper.rs: scale, part list and sheet size, sheet/balloons.rs: where the balloons go, sheet/sight.rs: how far apart the parts are drawn); src/display/ways.rs: which way every body comes off, read off the connectors without the kernel (`Scene::assemblies`), and the scene node of everything a deliverable has (`Placed`); src/display/user_view.rs + raster.rs: the pictures of what the user saw at a click, drawn from the scene's own triangles without the kernel, with same.rs to find a step or face of one build in another (display/tests.rs holds them against the viewer's own picking, compiled in from datum-view); src/serve/: the viewer's server: one session per design (builds in a child process, the last good scene, the files of older builds that a message without an answer or an open tab refers to, the message queue, panel.rs: the numbers of the design (`datum_core::tune`) or of one part function, and the values the user tries), the page and its WebSocket, numbers.rs: the check of every number in a message from a page, origin.rs: which websites the page and the WebSocket answer; src/mcp/: `datum mcp`, the agent's tools on that session and the push of messages; src/configure.rs + src/serve/host.rs: `datum configure`; src/serve/joints.rs: the joints in the parameter panel, whose positions no parameter sets; src/serve/query.rs: a desk for each kind of question with its child; src/serve/drags.rs: what the log says of a drag; build_viewer.rs + src/web_assets.rs: the viewer compiled to wasm by the build script and embedded; src/plan_view.rs: the plans of `datum configure --render`, the tunable arguments on them as dimensions; src/part_export.rs: `datum export -o` (what only the command writes beside the parts of `datum-occt`'s part_files.rs: cut files, assembly STEPs, 3MF; and the report); src/threemf.rs: its 3MF print file per deliverable (welded print meshes, copies as build items, a deterministic ZIP); src/param_export.rs: `datum export --target fusion`; src/fusion_push.rs: `datum fusion-push` (files.rs: the export, each file read once); src/fusion_sync.rs: its update plan for an existing folder and the `--tree` moves)
  tests/cli_build.rs         CLI pipeline tests
  tests/cli_iso_threads.rs   the thread geometry of STEP / Fusion files (ISO by default, `--printed-threads`)
  tests/cli_display.rs       the viewer's builds, exact queries and pictures against the real kernel
  tests/cli_mounting.rs      the viewer's search for the mounting order against the real kernel
  tests/cli_mounting_steps.rs  every step the viewer shows, over all examples and fixtures, and its motions against the kernel: nothing goes through anything
  tests/cli_mcp.rs           `datum mcp` over stdio as a client sees it; tests/cli_viewer.rs: `datum configure` over the socket; tests/cli_configure_render.rs: `--render`
  tests/cli_export_bytes_golden.rs  the bytes of every file `datum export` writes for every example
  tests/cli_guides.rs        the programs and quoted lines of the two short guides, and the one-line examples of `datum help <name>`
crates/datum-view/    the viewer itself, an egui + wgpu app (wasm in the browser, native in its tests)
  src/viewport/              the 3D view, drawn by datum-render: what the pointer does, picking, the arrow that moves the cut, dimensions; snap.rs: the point one measures from (what is near the pointer, what is in sight, which goes first), border.rs: where a face ends and only its surface goes on, live.rs: measurements as they are drawn; `Viewport::set_arrangement`: bodies away from their places, picked in their own frames
  src/scroll.rs              what scrolling does: tells two fingers on a touchpad from a mouse wheel, per gesture, and what browsers send for each
  src/buttons.rs             the releases of buttons that a browser does not report
  src/app/                   everything around it: tree, inspector, messages, parameter panel, connection; measure/: the measuring tool (points.rs from point to point, things.rs between whole faces and parts, board.rs which construction plane, card.rs its panel); model_only.rs + panels.rs: the same things over the model instead of beside it; screen.rs: full screen and the keys that go one step back; unsent.rs: what the page keeps of a message when it has to start anew; long.rs: the questions that take minutes, taken back when nobody waits for them any more
  src/web.rs                 the browser's entry, compiled only for wasm32; web/touch.rs + keyboard.rs: fingers or a mouse, and the keyboard of a phone
  tests/, examples/viewport/ the view drawn without a window; `cargo run -p datum-view --example viewport` opens one with a made-up scene
crates/datum-render/  the renderer behind everything datum shows (wgpu, no egui): the viewer draws its scene with it, the command line its pictures
  src/model.rs               what is derived from a scene once: triangles, edges and bodies, and the search trees picking needs (bvh.rs); section.rs: where the cut plane goes through material; marks.rs + palette.rs: the colour and flags of every face, edge and cap; camera.rs, plane.rs (the construction plane), math.rs
  src/exact.rs               points of the exact curves and surfaces of a scene in closed form (`Solved::Ask`: the kernel has to, `Query::Point`; datum-cli/tests/cli_display.rs holds the two against each other, also in random views)
  src/render.rs, shaders.wgsl  the passes; bodies away from their places are moved in the vertex shader by a texture of poses; `draw_flat`: one pass in whole numbers, every pixel exactly a given colour
  src/offscreen.rs           (feature `offscreen`) the one graphics device of a process without a window, and a texture read back; no device is an error that names mesa-vulkan-drivers
  src/pictures.rs            (feature `pictures`) `Painter`: pictures of a backend's shapes from its display meshes, meshed as finely as the picture shows: `render_view` / `render_shaded` a colour per solid, `render_ids` a colour per face, `scene_picture` a scene as the viewer draws it; kernel.rs: a display mesh as a scene has it (tests/pictures.rs, on real shapes)
crates/datum-view-proto/  what the server and the page say to each other: scene, picks, messages, queries (src/codec.rs: the binary scene frame)
  src/mounting.rs            how the assemblies of a scene go together (`Mounting`: steps, tracks, the way of every body) and the one home of the maths of it: `pose_at` a moment of a step, mounting/explode.rs `Explosion` pulled apart, mounting/pose.rs rigid motions, mounting/check.rs what is refused when it arrives
  src/moving.rs              moving parts by hand: what can be moved, a step of a drag, the numbers after letting go, the joint rows of the panel; its head says who asks what when
crates/datum-occt/    the geometry backend: over the kernel in Rust, or (feature `opencascade`) over OpenCASCADE (the C++ shim, `src/*.cpp`)
                      The `.cpp` files and what they work around are the C++ side only; the kernel in Rust has its own way or needs none (docs/design/rust-backend.md)
  src/fem.rs                 structural(): part/region STEP + facet-centroid region classification → datum-fem
  src/brep.rs                the describe_brep / brep_rebuild flat record ↔ BrepDesc (tests/brep_desc.rs: the rebuild self-check)
  src/pair_batch.rs          GeometryBackend::pair_queries(_until): many INDEPENDENT distance / separation / common-volume queries (operands placed like `locate`) answered concurrently on one context through the const OcctCtx::pair_query, in input order, bit-identical to the serial calls (geom::pair_query_serial; tests/pair_batch.rs)
  src/measure_batch.rs       GeometryBackend::measure_chains: independent chains of volume / common-volume / guide-span / planar-bearing measurements answered concurrently on one context, each chain on one worker, in input order, bit-identical to the serial calls (geom::measure_job_serial; tests/measure_batch.rs)
  src/cone_crossing.cpp      (C++ side) the crossing of two cones without the pieces that have no length, along which OCCT walks for ever: a constructor of the kernel, which its libraries take from the program instead (only OCCT 7.9 on ELF systems, not on macOS; tests/cone_crossing.rs)
  src/splines.cpp            (C++ side; in Rust a spline keeps it behind a lock) the value every OCCT spline writes into itself when it is first used, without a lock: computed for each shape on its way into the arena (`OcctCtx::push`) and for each copy meshed on several threads (tests/splines.rs)
  src/viewer.rs              what the viewer asks of the kernel (geom/display.rs), with a cxx bridge of its own: viewer_faces.cpp the display meshes (the edges of a body discretised together, then triangles and exact facts face by face, on a private copy so an export's bytes never change), viewer_mesh.cpp the triangles of one face with its exact normals, viewer_closest.cpp `closest_points` (found on coarse meshes, polished on the exact surfaces, every place that may be closer followed up), viewer_point.cpp `point_on` (the exact point of a free-form edge or face that a point of the mesh stands for: middle, crossing with a plane or an edge, foot of a perpendicular)
  src/display_meshes.rs      GeometryBackend::display_meshes: a body meshed in its own frame (the shape before the assembly placed it) and kept in the geometry cache with its faces; a changed body meshes only the faces it does not find in the bodies kept before, bit for bit the mesh made from nothing
  src/measure.cpp            every volume and area, with the centre of mass and the inertia: each face integrated by Green's theorem from knot to knot (Gauss-Kronrod, halved until both rules agree) and each gap between a face and its edges closed, so that a volume does not depend on the point it is taken about; returned with its error; volume(), surface_area(), centroid(), survey(), common_volume(), the areas of FEM regions and spring bearings, and the check of every boolean read it (only the sort key of `import_assembly`'s members is still the kernel's fixed-order rule, on both sides: other last digits would renumber them)
  src/shape_box.cpp          the box of a shape, one that holds it and is hardly larger (`tight_face_box` in bounds.cpp): the kernel's own ends too soon round a torus that stands askew, a pin rounded by more than half its radius, a surface of revolution. Everything that skips what lies outside a box uses this one, the kernel's booleans too (`NearFiller`, `FillIn3DParts` in boolean.cpp)
  src/crossings.cpp          where the faces of two shapes cross and where they or their edges come nearest, without the kernel's intersections: every face and edge as Bezier patches and curves in the hulls of their poles, cut until a pair is apart (`src/hulls.cpp`), touches or crosses in one line. What booleans, commons and distances are held against
  src/sheet.cpp              one face or edge as such pieces: an exact patch of a plane, cylinder, cone, sphere or torus, the polynomials of rays.cpp for any other surface, and whether a place on a piece lies on the face
  src/carriers.cpp           how far apart the whole surfaces are that two faces or edges lie on, by formula, where they run about one axis or along one direction: a disc in its ring has the same gap everywhere, and the search of crossings.cpp could leave no pair of pieces out
  src/chords.cpp             a curve as Bezier spans (an offset curve by the spline of step_file.cpp), and how far it lies beside its chords at most, by the hull of its poles and never by a few places on it: where a face ends in the parameters of its surface (sheet.cpp), and whether an edge leaves a region (tests/chords.rs)
  src/lost_lines.cpp         the lines a boolean lost: places where faces cross and no line cuts both of them, or the pieces on both sides of it go the same way, and pieces missing from a face; and the edges drawn there (or the poles of a ball turned away) before the boolean is made again
  src/written/stl.rs         binary print STL for both kernels, on the bed where asked for, rounding checks and full-precision ASCII fallback (W0517)
  src/written.rs             the one way a STEP or STL is written: staged, counted against the shape (`step_count`; triangles), then named (E0518)
  src/step_file.cpp          splines in the place of what the kernel's STEP writer has no word for (offset curves and what is swept from them), measured within 1e-4 mm
  src/meshed.cpp             the triangles of an STL or 3MF: a face without any is an error, not a hole, unless its edges fall together
  src/facets.cpp             a body that a STEP file holds as triangles only gets a plane face for each of them where the file is read: the kernel passes over a face without a surface without a word, so none may get into the arena. What the file calls a solid and is none keeps its faces without a common edge: no measurement takes them for a closed surface (tests/facets.rs, tests/facets_bodies.rs)
  src/nested.cpp             how closed surfaces of triangles stand to one another (apart, one inside the other, through one another), and whether one runs through itself: what is a hollow, what a body of its own, and what is no solid; for a tessellated STEP and for an STL (tests/facets_bodies.rs)
  src/doubts.cpp             which triangles of a closed surface may not have the body on the one side and nothing on the other, told patch by patch: where nested.cpp need not ask how often the surface goes round a place (boxes.h: which triangles are near one another, or above a place)
  src/step_solids.cpp        what a STEP file calls a solid is a body of the design, or an error that names its product: every way to read one asks here after `Facets`; and the products with surfaces beside the solids, which `import_assembly` leaves out (W0448)
  src/mesh_part.cpp          the triangles of a mesh part (an STL), corner by corner (`mesh_triangles`)
  src/overlap.cpp            what two shapes share, measured on their triangles and with its error, without a boolean: what the kernel's answer is held against where a volume, mass or weight counts what solids share once (volume_overlaps()), and the answer itself for two large meshes without a curved face; and what two solids share whose faces cross where no boolean of them is right; `shared_bounds`: between which volumes it lies, where a large round mesh meets a curved face
  src/shared_box.cpp         the box of what two bodies without a curved face share, tight: three bars that overlap in pairs share nothing at all three
  src/triangle_bodies.cpp    a body made of triangles (or of plane faces as small: a gear) is held against overlap.cpp wherever the kernel says what it shares: distance, separation and common volume (made again with lines drawn in, or measured, then an error where they still differ), cut, fuse and intersect (E0417; of many operands only those whose boxes meet are looked at); tests/triangle_bodies.rs
  src/rays.cpp               where rays cross a shape (`ray_hits`): plane, cylinder, cone, sphere and torus faces by OCCT's closed forms, every other face by a complete search on its polynomial spans (halved until a piece is clear of the ray or provably crossed once), so no opening is too narrow for it; a ray along a face or through the unclosed tip of one is moved a few 1e-6 mm aside, one that still cannot be told is an error. Every test on which side of a solid with such a face a point lies goes by these rays (`SolidSide` in shim.cpp): `classify_points`, the checks after a boolean, whether a body lies in another (`separation`), the edges and faces of a region (`fillet_in`, FEM)
  src/bounds.cpp             boxes proven to hold a vertex, an edge, a face, or a piece of one (`Pieces`: halved, first at the knots, until all pieces are clear of the other shape or two are near each other). `LongShapes` spares the kernel pairs that are apart, of a shape and a longer free-form one, with a limit on its looks tied to the pairs it leaves to the kernel: what the separation and `near_filler.cpp` leave out rests on it (tests/separation_local.rs, tests/near_pairs.rs). Compiled optimised in a debug build too (`build.rs`)
  src/near_filler.cpp        the intersection step of every boolean, with boxes that hold the faces; and for a common volume without the pairs of faces, edges and corners that `LongShapes` proves apart: small faces on a part that lies on a long swept face cost next to nothing. The same bits as with every pair (tests/near_pairs.rs, also against exact answers)
  src/part_files.rs          the parts of a part plan as solids, STEP and STL files, a plate for the laser only if one can cut it (E0512): the one writer of `datum export` and Python `export_parts`, staged by datum-core's export_files.rs
  src/shared_meshes.rs       the process-wide collision-mesh share: each meshing built once per process, keyed by every input (exact shape bytes, deflection, acceptance bound); measured refusals remembered across runs in the geometry cache (`DATUM_SHARED_MESHES`)
  tests/                     discharge, export, optimize, assembly, structural (FEM), viewer (viewer.rs) and face origin (face_origins.rs) tests
crates/datum-fem/     approximate print-aware FEM: Gmsh meshing and native FieldCraft analysis (no datum-core dependency)
  src/assembly.rs            FEM of an ASSEMBLY: members meshed separately, interfaces found geometrically (contact pairs / ties; assembly/joints.rs: the places where two members face each other in the geometry, and whether a mesh has each of them), fasteners (printed screw: tied thread + thermal preload; bolt: spring + length-node preload), two steps (preload, load), per-member gate + the gap of each place
crates/datum-cudss/   optional NVIDIA cuDSS acceleration for structural solves
crates/kernel/        geometry kernel in Rust, a port of OpenCASCADE 8.0.2 under the LGPL 2.1; a cargo workspace of its own (`cd crates/kernel; python3 test_all.py`), the kernel of datum. Rules for changing it: crates/kernel/PORTING.md
crates/datum-kernel/  the bridge of datum-occt over that kernel: the functions of `shim.h` under the same names, one module per group. docs/design/rust-backend.md: every function, how it is made, what is not translated
  src/swept/                 `swept_volume`: the volume a solid passes through on a straight move, on the solid's own surfaces, without a boolean or a mesh. mod.rs explains the method, the types and which file does what; rust-backend.md says which question is decided where. datum-occt/tests/swept_volume.rs holds it against the solid along lines, and by the angle of every surface against the way in (`face_leans`)
crates/datum-py/      the Python module `datum` (PyO3; docs/PYTHON.md, docs/PYTHON_AUTHORING.md): src/ the classes, python/datum/ the functions, `datum.help` and the type stubs; its tests are in Python, run by the CI job `python` (locally: crates/datum-py/README.md) (tests/test_guides.py runs the blocks of both pages)
crates/datum-param/   parametric export to other CAD programs (no OCCT; depends on datum-core only): the neutral ParamModel (src/model/: parameters, components, features, occurrences, connectors, evaluate), the ParamTarget trait (src/target.rs) and the writers; contract + capability table in docs/targets/MODEL.md
  src/export.rs              the pipeline of `datum export --target`: prepare (compile_parametric + check_bindings) → lower → emit (a component the target cannot build re-lowered frozen, W0921)
  src/model/loops.rs         a profile sketch's closed loops as numbers at a point, and the check that its filled areas are clear of each other (datum_core::areas)
  src/model/prune.rs         `--no-references`: the environment dropped from a model (`ParamModel::drop_references`)
  src/lower/                 the IR → ParamModel lowering: cx.rs (LowerCx: parameters, guards, every IR number's expression, frozen bodies), part.rs (lower_part: one part's shape tree as features, mirroring geom.rs) — MODEL.md §7; corpus check crates/datum-occt/tests/param_lower.rs
  src/lower/part/letters.rs  `extrude(text_profile(…))` as sketches of letters (`Sketch::letters`), frozen where a sketch cannot hold them (FUSION.md §4.3)
  src/lower/threads.rs       printed threads as the target's own ISO thread: each thread placed in its part (move / rotate / patterns walked; under a mirror `W0914`), one `FeatureKind::Thread` per copy at the end of the component
  src/lower/anchor.rs        joint anchors: the circular edge / planar face of a part's own B-rep a joint frame sits on (picked at export; Fusion's joint origins go there, JOINTS.md §5)
  src/lower/assembly.rs      a deliverable as the component tree: distinct parts (datum_core::part_plan's print rule + equal bindings), occurrences at the solved poses, br/a sub-assemblies, fasteners / panel nuts (datum_core::fitted), installed springs as frozen operating bodies (`DeformedElement`, W0910), connectors as data, the pose check (W0920)
  src/targets/fusion/writer.rs  the Fusion 360 writer: a ParamModel as one parametric TypeScript script (runtime in prelude.rs); `emit_calls` splits it for the size of one MCP call (frozen data in `<stem>.data-NN.ts`); every component ends turned Y-up (`up`) and checked against datum's own build (`PartExpect`, `checkPart`; docs/targets/FUSION.md §12, `E0926`)
  src/targets/fusion/describe.rs  a user parameter's comment: the `///` description, the documents it changes, its range (FUSION.md §3.4, W0960/W0961)
  src/targets/fusion/documents.rs  `--documents`: one Fusion document per distinct part (`part_documents`), the INSERT / JOINTS / CHECK assembly scripts, the `--motion` scripts, the shared PARAMETERS document and the `--param-check` steps (FUSION.md §13.6, JOINTS.md §5–§6)
  src/targets/fusion/stages.rs  a main script over one MCP call split into STAGE scripts `<stem>.stage-NN.ts` (`split_stages`)
  src/targets/fusion/sync.rs  the export's side of an incremental `fusion-push`: each document's `// DATUM-DOC` manifest (identity, fingerprint, structure) and the in-place update scripts (FUSION.md §14)
  src/targets/fusion/fold.rs  constant moves folded: a box / cylinder / frozen body built at its final pose, a run of moves one move (FUSION.md §13.3)
  src/targets/fusion/letters.rs  the letters of a text in the script: every shape once, named by its content (FUSION.md §4.3)
  src/targets/fusion/minify.rs  every emitted script minified (oxc: comments and whitespace only, types kept; FUSION.md §13.4)
  src/targets/fusion/brep.rs  Fusion frozen bodies: a BrepDesc as BRepBodyDefinition TypeScript (docs/targets/FUSION.md §7.1)
  tests/fusion_golden.rs     byte-exact golden scripts (tests/golden/fusion/) of the hand-built models (tests/models/), matching .datum sources in tests/acceptance/
  tests/fusion_frozen_edit.rs  a frozen body in a saved document (FUSION.md §14.3): its stamp, the marks after it; `-- --ignored` runs the edit and update scripts against a fake Fusion (tests/js/frozen_edit.mjs, needs node)
  tests/fusion_areas.rs      a sketch of several filled areas (FUSION.md §4.3): the extrude, the structure, refusals; `-- --ignored` runs `areasOf` against a fake sketch (tests/js/areas.mjs, needs node)
  src/replay/                a model built through a GeometryBackend at a point + compare_with_datum, the CI check against datum's own build (datum-occt/tests/param_replay.rs; MODEL.md §8)
examples/             example programs (single-file + directory modules)
artifacts/            built STL + STEP outputs committed for reference
```

### Numeric curves

`curve::Curve::compile` runs the numeric subset of a checked function with a symbolic
input. Each branch interns equal expressions using the identities and point operations
of `param::Node`. A bare scalar input has the evaluator’s `Count` equality tolerance. Curves also retain `hypot` and `atan2`. A comparison with
a constant cuts the input range. One-sided interval bounds check each join, including the value on its closed side.
`Curve::bounds` returns the hull of the values and signed slopes for the active pieces.
For any two inputs in the interval, multiply the signed slope bounds by the positive
input separation and add `±join_error`. This includes the accumulated residuals at
joins and rounding at both points, propagated through the operations.

Interval operations round outwards. Reusing an input can widen an enclosure because
different occurrences can take different values in the interval calculation. For
example, multiplying `x` by `1 - x` on [0, 1] can enclose [0, 1] despite a true
maximum of 0.25. Identical operands in a subtraction cancel exactly. Subdivision
tightens the enclosure, and only attained values can disprove a downstream table's
coverage. If coverage cannot be established within the sweep budget the result
is INDETERMINATE.

## Build / test / lint

`datum-core` builds with **no geometry kernel** — the kernel stays behind a
trait. The kernel of `datum-occt` is in Rust: nothing of OpenCASCADE is needed
(see **The C++ kernel** below). The FEM tests additionally require
the **Gmsh shared library**. A missing library fails the FEM gate with an install
hint (decision D10). Whatever draws (`draw --color`, `--color-by`, `configure --render`, the
robot-plan sheets, the viewer's tests) needs a graphics device but no screen and no X server:
a graphics card, or without one Mesa's software Vulkan driver (`mesa-vulkan-drivers`). Without
either those pictures are `E0471`, which names the package. `WGPU_ADAPTER_NAME=llvmpipe` draws
with the software driver, which is what CI has, where there is a card too.

`datum-cli` contains the browser viewer, compiled by its build script, so it needs Rust's
wasm target: `rustup target add wasm32-unknown-unknown` (the build says so when it is
missing). A clean build takes longer because of it; later builds compile the viewer again
only when it changed. It is compiled in `viewer-wasm/` in the target folder, in a folder of
its own for each checkout, also where several share a target folder.

Everything builds and tests **natively** — no container:

- **Ubuntu 26.04** (the dev box): `sudo apt install libgmsh-dev mesa-vulkan-drivers`.

Every test program links the whole kernel. So build and run single test files, not all of them at once.

```sh
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_INCREMENTAL=0   # as CI does: or the target folder grows to 90 GB
cargo test -p datum-occt --test measure_batch   # one test file of datum-occt
cargo test -p datum-kernel                      # the bridge's own tests
```

**The C++ kernel.** The feature `opencascade` of `datum-occt` and `datum-cli` puts OpenCASCADE 7.9+, through the C++
shim of `datum-occt`, in the place of `crates/datum-kernel`. The tests are the same for both kernels, and all of them pass with
the one in Rust. CI only compiles this side (clippy), it runs none of its tests.

```sh
cargo build -p datum-cli --features opencascade   # the `datum` command
cargo clippy --all-targets --features datum-occt/opencascade,datum-py/opencascade -- -D warnings
cargo test -p datum-occt --features opencascade --test measure_batch
```

Both builds fit into one target folder. Only `target/debug/datum` is the one that was built last.

- **Ubuntu 26.04** (OCCT 7.9.2 from apt): `sudo apt install 'libocct-*-dev'`. `build.rs` finds the
  headers in `/usr/include/opencascade` and the libraries in the multiarch dir
  (`/usr/lib/x86_64-linux-gnu`) on its own.
- **macOS**: `brew install opencascade` (found via `brew --prefix opencascade`).
  With this kernel a boolean of two cones that are parallel along one line can still run for ever there
  (`datum-occt/src/cone_crossing.cpp`).
- **Anything else**: `DATUM_OCCT_PREFIX=<prefix>` (holds `include/opencascade`;
  `OPENCASCADE_ROOT` works too) and, when the libraries are not in `<prefix>/lib`,
  `<prefix>/lib/<multiarch>` or `<prefix>/lib64`, `DATUM_OCCT_LIBDIR=<dir>`. A lib
  dir outside the loader's search path also needs `LD_LIBRARY_PATH=<dir>` at run
  time (the rpath reaches only `datum-occt`'s own test binaries). Lookup order:
  `crates/datum-occt/build.rs` module docs.

Two threads that write to the same thing INSIDE the kernel show only in a kernel that was
built with ThreadSanitizer: build OCCT 7.9 with `-fsanitize=thread`, point
`DATUM_OCCT_PREFIX` / `DATUM_OCCT_LIBDIR` at it, build with `CXXFLAGS=-fsanitize=thread` and
`RUSTFLAGS="-C link-arg=-ltsan -C link-arg=-fuse-ld=bfd"` into a target folder of its own, and run
with `LD_PRELOAD=libtsan.so.2 setarch -R`. The Rust code is not instrumented, so a report counts only
where both sides are kernel frames.

FEM runtime knobs (read by the OCCT backend's `structural`, never by the
evaluator): datum discovers the Gmsh shared library through the system loader.
`DATUM_GMSH_LIBRARY` selects a specific shared library file. `DATUM_GMSH` opts
into the legacy executable and takes priority over library selection. A failed
lookup returns INDETERMINATE with the install hint. `DATUM_FEM_CACHE` is the result
cache directory (`off` disables it; default `$XDG_CACHE_HOME/datum/fem` or
`~/.cache/datum/fem` — never the source tree), capped at `DATUM_FEM_CACHE_MAX_MB`
MiB (default 256, least recently used entries evicted). Entries hold the reported
numbers only (per-node fields only when a VTU is requested); a cache that cannot be
written is a warning on the result, never a lost result. `DATUM_FEM_TIMEOUT` (seconds, read by the
CLI) sets the deadline for each mesh or solve (default 600 s — an assembly's
contact solve on a big part can need more). `DATUM_FEM_ELEMENTS` (read by the CLI, too) sets the most
tetrahedra of a mesh, and lets a mesh that datum makes finer by itself have as many; a case that ran out
of time for that one is not cached. The Gmsh worker is killed at its deadline. The native solver cancels at computation checkpoints and waits for an active library call to return; `DATUM_FEM_KEEP=1` keeps the scratch
directories (the Gmsh meshes and logs) for debugging.

Gate-verdict cache (read by the CLI and by Python `export_parts`): the D13 pre-write gate's verdict — every
retained joint's kernel proofs and each jointed deliverable's insertion order, the slow part
of `datum assembly` / `verify` / `build -o` / `export` on a jointed design — is cached in
`DATUM_GATE_CACHE` (`off` / empty disables it; default `$XDG_CACHE_HOME/datum/gate` or
`~/.cache/datum/gate`), capped at `DATUM_GATE_CACHE_MAX_MB` MiB (default 256, least recently
used evicted), so a command on an UNCHANGED design (an export after an assembly, a re-run)
reuses it and says so on stderr: `note: gate verdict reused from cache (key …)`. The trust
model is the FEM cache's — the key is the exact IR (+ its manufacturing record and member-name tables), the
deliverable roots, the imported assets' contents, every proof switch (`DATUM_JOINT_KERNEL`,
`DATUM_JOINT_MEMO`, `DATUM_INSERTION_EXHAUSTIVE`, `DATUM_GEOM_MEMO`, `DATUM_MESH_COLLISION`, `DATUM_LOWERING_MEMO`, `DATUM_GEOM_CACHE`, `DATUM_PARALLEL_LOWERING`, `DATUM_SHARED_MESHES`) and every variable OpenCascade reads itself (`CSF_…`), a build-time SHA-256
of the compiler sources (`datum-core/src`, the `datum-occt` shim, `datum-gate/src`, `datum-cli/src`, plus the
workspace `Cargo.lock` and the crates' manifests — `crates/datum-gate/build.rs`), the version of the kernel (with a hash of its sources) and the datum version; anything else
is a miss. For a design that imports a STEP which names other files it is off, as the verdict
cache below is (`crates/datum-core/src/imported_files.rs`). FAIL and INDETERMINATE verdicts are cached too (`--allow-indeterminate` only
changes the write decision). A threaded ride also uses this cache for the circulation verdict
of the emitted assembly, including its certified link-to-structure clearance, motion report
and diagnostics. The same verdict is required when `verify` uses the ride's insertion order
to prove retained joints. The analytic proofs always re-run; a corrupt or foreign entry
is a miss; a failed store is a `note:`. Code: `crates/datum-gate/src/gate_cache.rs`, tests
`crates/datum-cli/tests/cli_gate_cache.rs`.

Verdict cache of the assembly checks (same directory, switch and cap — `DATUM_GATE_CACHE`;
`crates/datum-gate/src/verdict_cache.rs`): a command on an UNCHANGED design prints the stored
REPORTS of the slow checks instead of measuring again — each deliverable's whole `datum
assembly` report (settled motion, retention, collision, motion, accessibility, insertion order
and mounting instructions, joints, dovetails, springs, channels; not with `-o` or `--bodies`), its
requirements (a unit of their own; not with `--fem`) and the spring
checks of each emitted root (`spring_report::check_roots`: `datum verify`, the pre-write gate
of `export` / `build -o`), plus `datum assembly`'s laser plate verification. `datum assembly` also stores the spring check of every deliverable it
checked, built from its own measurements where each value is PROVABLY what `check_roots` would
measure (the same calls on the same inputs, or an equal value: `spring_report::prefill_from_assembly`),
so an export after an assembly reuses it. An entry holds the exact bytes the unit printed on
stdout and stderr and its exit code / status, with a sweep in it also what that has seen of the
`clearance` requirements (`gaps::Way`), which are told by a later unit or command and are part of the
key of the requirements' unit; they are recorded while it runs by pointing
descriptors 1 and 2 at pipes whose readers copy everything on live (Unix only). When both
streams reach ONE destination (a terminal, `2>&1`, one pipe) both descriptors point at ONE
pipe, so the combined output keeps the program's write order cold and warm (replayed to
stdout; not stored while a profile switch is set); with two destinations each stream is
recorded on its own; when neither can be proven (one file through two descriptions, two
terminals that may be one) nothing is cached. `[assembly-profile]` / `[export-profile]` lines
and the gate cache's notes on its own state (`note: motion verdict reused from cache …`) are
shown, never stored. Only a WHOLE transcript is stored: a capture that cannot start (no
descriptor or thread left) runs a live unit uncaptured and skips a silent one (the stored
spring check) instead of letting it print; a failed reader or a closed destination (`| head`:
the unit's next write then fails as without the cache) stores nothing, and output that never
reached its destination (a full disk) fails the command as `print!` would. A fatal abort while a
unit is captured (stack overflow, out of memory, a C++ `std::terminate`) can lose the last
lines, the abort message among them: rerun with `DATUM_GATE_CACHE=off` to see them. The key is the gate
cache's trust model plus everything a report reads: the datum version, the source hash (with
the workspace `Cargo.lock` and the crates' manifests: ariadne renders the diagnostics), the
build (debug / release, the `occt` feature), how the output is recorded (one destination or
two) and the form it is written in (`src/report.rs`: coloured, drawn or plain, `--brief`, `--json`),
the version of the kernel, the exact IR with every field its `Debug`
omits, the imported assets' contents (read through the import's guard: a regular file inside
the project root; a STEP that names other files — the keyword `DOCUMENT_FILE` / `DCMFL` or
`PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS` / `PDWAD` in any case, the forms OpenCascade's
import follows to read another file — turns the cache off for the run; a unit is not stored
once an asset's file was replaced or rewritten since it was read), the SOURCE MAP (paths and
texts: diagnostics quote them),
the unit's inputs (root, name, joint rows, gate orders, force / FEM status, root index, `--poses`) and every
switch in the gate's list. `DATUM_CONCURRENT_PHASES`, `DATUM_ASSEMBLY_LANES`, `DATUM_SPRING_ROOT_THREADS`,
`RAYON_NUM_THREADS` and the profile switches change no printed byte and are not in the key; a run
with a trace switch (`DATUM_MESH_DEBUG`, `DATUM_INSERTION_DEBUG`, `DATUM_JOINT_PROFILE`,
`DATUM_MOTION_PROFILE`, `DATUM_INFER_DEBUG`) neither reads nor writes it. Every entry ends in the
SHA-256 of its bytes: a truncated or corrupt entry is a miss. A reuse or a failed store is said
only in the profile (`[assembly-profile] verdict cache: … reused (key …)`), so a repeat run's
output is byte-identical to a fresh one — which also means a profile of a hit shows no check
phases: measure the checks with `DATUM_GATE_CACHE=off`. A debug build caches only in a
directory `DATUM_GATE_CACHE` names (the CLI tests never fill the default cache). Tests
`crates/datum-cli/tests/cli_verdict_cache.rs` and `cli_verdict_cache_external_refs.rs` (each
STEP form that loads another file, the referenced part changed between two cached runs).

Export knob (read by the CLI only): `DATUM_EXPORT_PROFILE=1` prints, on stderr, how long
`datum export` spent compiling, lowering each part, in the pre-write gate (the joint proofs +
insertion order — run ONCE per export, and the bulk of the time on a jointed design), and
writing each STEP / STL. For a Fusion export it reports compilation, geometry validation,
the gate, obligation discharge, model lowering, each parameter check and script generation.
`datum export` lowers each structurally IDENTICAL construction once
(`joint::Canon`) and writes every copy from that solid — the files are byte-identical to
separate builds. (`DATUM_ASSEMBLY_PROFILE=1` lists the joint proofs on a line of their own — how
many joints, how many of them proven in the kernel, how many equal ones reused, and their time;
`DATUM_JOINT_PROFILE=1` times their phases.) The spring checks
of several emitted roots (`spring_report::check_roots`: spring poses, motion, mounting order,
settled retention — per emitted root, e.g. each pose of a machine; `build`, `verify`,
`simulate` and the export gate) are MEASURED by a bounded pool, a thread and kernel backend
per worker (a root's results are a function of that root alone, a fresh backend's), then
PRINTED one after another in root order: the output is byte-identical whatever the scheduling.
A thread drops its check backend before it measures another root (`release_previous_root`:
the last root's view, meshes and probes, nothing the next scoped design could reuse). Every
concurrent root holds a whole machine's kernel state at once (the 228-part Verschalung export,
two poses, side by side on a 24-core box: in turn gate 1416 s, peak 10.5 GiB — the whole
export 8.8 GiB once the previous root's state is dropped; at once gate 1008 s, peak 11.8 GiB),
so the pool is bounded by MEMORY (`memory::concurrent_jobs`): a job is assumed to hold
`memory::job_bytes` = 64 MiB per leaf member (at least 1 GiB; one Verschalung pose grew by
7.1 GiB, ≈ 32 MiB per member), the largest jobs must fit together into three quarters of
`MemAvailable` (at most what the process's cgroups still allow: a container's or a CI job's
memory limit — its own cgroup and each ancestor its mount in `/proc/self/mountinfo` shows, v2
and v1; a limit set outside that view is not seen, TODOS.md — `memory::Memory::now`), at most one job per four cores; memory that cannot be read means one at a
time. On a 16 GB laptop the roots run one after another. Knob (CLI only):
`DATUM_SPRING_ROOT_THREADS=<n>` measures at most `n` roots at once (`1`: in turn, each
reported before the next is measured); unset / `auto` is the memory bound. A measured root with
a mounting order to search searches it on its own lane (a thread with its OWN backend, beside
the root's motion check; the same order) unless `DATUM_CONCURRENT_PHASES=off` — the least
memory is `DATUM_SPRING_ROOT_THREADS=1` together with `DATUM_CONCURRENT_PHASES=off`.
With roots running at once, the process-wide `[assembly-profile]` counters (settles, mesh
judge, kernel probes) add up every concurrent root's work; their per-root lines interleave.
Once the gate admitted the design the export drops the gate's check backend
(`release_check_backend`), then a mechanism's global assembly STEPs are PLANNED (members
lowered at their solved poses, a fresh backend each, under the same memory bound) on worker
threads while the parts are staged, and WRITTEN into the staging directory after them
(`part_export::AssemblySteps`); a refusal never starts them. The shim's `exchange_mutex`
serializes the STEP transfers, so only the planning runs in parallel.
`DATUM_FUSION_CALL_BYTES=<n>` (read by the CLI only) is the size of one script call for
`datum export --target fusion` (default 30000, the Fusion MCP's limit): a larger script moves its
frozen bodies' data into `<design>.fusion.data-NN.ts` (`datum-param` `emit_calls`).

Retained-joint knob (read by the CLI only): `DATUM_JOINT_KERNEL=off` runs the joint proofs'
kernel half on the stub backend — those proofs read INDETERMINATE (exit 3 before any write,
unless `--allow-indeterminate`), never a pass. Used by the D13 enforcement tests.

Mesh collision (`crates/datum-core/src/collide.rs`): the SWEEPS of `datum assembly` — the
insertion-order search and its maneuvers, a keyed joint's turn, the retention of nests, the
motion check — and the collision check's apart pairs are judged on triangle meshes instead of a
kernel boolean per sample. Each part is meshed once (a private copy at 0.005 mm, its deviation
MEASURED against the surface; over 0.0125 mm it is meshed again at a quarter of that deflection,
and only a part still over keeps the kernel — the ladder below). A curved face whose BRepMesh
figure is over the bound, or whose spline surface has a crease inside a triangle (which no measured point
need be near), takes a PROVEN two-sided bound (second-derivative
bounds from B-spline control nets, closed form for cylinder, cone, sphere and torus; a face it
cannot prove keeps the figure; the outline counts with the edges' tolerances, and where these alone are
beyond the bound, as on many a bought body, it is measured in the face's own parameters instead; every edge
counts from end to end, and a crease of a spline surface inside a triangle with the jump of its slope:
`datum-kernel/src/mesh_bounds.rs`), and on a swept wall (a B-spline face of degree ≥ 4) a triangle
still over it has only its interior edges split (boundary polygons and UV seams keep their
nodes, so adjacent faces still mate) before the finer retry (`datum-occt/tests/mesh_bounds.rs`). A pose is apart (with
a certified gap), a contact within 0.025 mm, a PROVEN overlap above the allowance (disjoint balls
inside both meshes), decided by an ESTIMATED overlap volume that clears the allowance twice over,
or left to the kernel boolean exactly as before. Disagreement with the boolean is only possible
within the deviation band — below any printable clearance. The insertion search judges a
member's pairs in parallel (rayon) and replays the reference search's decisions in its order;
an undecided sample is measured by the kernel only when no proven collision decides its sweep.
The joint proofs take certificates from the same meshes, never an estimate: a lifted ball or pin
that provably overlaps its receiver (`collide::proves_overlap`: a blocked probe of the cross-check), a
part provably clear of a swept envelope (`collide::clear_of_region`), and, where the envelopes of a
body's whole surface are clear, that the part does not start inside the body
(`collide::starts_outside`, see `joint/surface.rs`); that a joint opens (`E0735`)
or that bodies collide (`E0734`) is only ever the kernel's finding.
`DATUM_MESH_COLLISION=off` (or `0` / `false` / `no`) measures every sample with the kernel as
before; `DATUM_MESH_DEBUG=1` prints rejected meshes and every sample left to the kernel;
`DATUM_ASSEMBLY_PROFILE=1` adds the judge counts; `DATUM_INSERTION_DEBUG=1` prints, per stalled
pass, every candidate withdrawal of each stuck part with all its blockers, and the maneuvers
tried and applied. `datum assembly`'s checks on the main thread (the motion check, retention,
accessibility) share one backend,
so a view lowered once (the lowering memo, `geom::LoweringMemo`) and its meshes are reused.
`DATUM_LOWERING_MEMO=off` (or `0` / `false` / `no`) lowers every view again — same report (`cli_lowering_memo.rs`).
The checks that read no other check's result — the collision check, the insertion-order search
and the dovetail proofs — run side by side with them, each on its own thread with its OWN
backend (`crates/datum-gate/src/phases.rs`); the report waits for each where it prints it, so
stdout, stderr and the exit code are those of the sequential run (`cli_every_design.rs`
compares both on every example and fixture). The motion check itself runs in two
halves (`motion_check::check_motion_on_lanes`): its RIGID half (samples, midpoints, pairs) on
the main thread, its SPRING half (the spring scene, each sweep's spring checks and statics
bounds, a living hinge's certification) on a side lane with its own backend, started once the
main thread has lowered the views (a cold run's side lane reads them back from the geometry
cache). The side lane takes each sweep's samples as they are solved and the main thread's
content-keyed memo answers (`GeomMemo::answers`: the spring fits), hands its scene's retention
memo back (`retention::adopt_thread_memo`), and the halves are merged in sweep order
(`datum-occt/tests/motion_lanes.rs`). Each lane runs its parallel batches on a rayon pool of
its own: rayon's workers take a job injected from outside their pool only once no worker has
stealable work left, so a lane sharing the global pool would wait for the motion sweep's
batches. It costs one lowered view per running lane in memory (2 - 3 GB more for the side
lane on the 228-part Verschalung; warm, on a busy 24-core box, before refusals were
remembered: every lane 109 - 119 s, peak 10.6 - 11.3 GB; the insertion lane only 113 - 120 s,
9.5 GB; none 162 - 187 s, 8.5 - 9.1 GB), so `datum assembly` runs as many lanes as the
available memory holds (`phases::plan`, `memory::lanes_that_fit`: the checks assumed to hold
`CHECKS_BYTES_PER_PART` per part, each lane `LANE_BYTES_PER_PART` more, all within three
quarters of `MemAvailable`, bounded by the cgroup limits as above; memory that cannot be read
keeps every lane). The insertion search's
lane is given up last, the spring half's first; a check without a lane runs on the main thread
at its place. `DATUM_ASSEMBLY_LANES=<0-3>` (read by the CLI only) sets the count (`auto` /
unset: the memory bound); the report is the same for every count. The backends share their
collision MESHES (`datum-occt/src/shared_meshes.rs`). A part's collision mesh is a LADDER of
meshings (`OcctBackend::obtain_meshes`: at 0.005 mm, then — no collision mesh — at a quarter of
it), and each MESHING has a key of its own holding every input it depends on
(`shared_meshes::mesh_key`): the SHA-256 of its shape's exact bytes without its location
(`exact_brep_write`, the geometry cache's serializer), what of the shape is meshed
(`shared_meshes::MeshOf`: the whole shape, or its solids alone — the solids-only mesh of a part
with loose geometry, `GeometryBackend::solids_collision_mesh`, built along the same ladder from
a private copy), the deflection and the acceptance bound (`MAX_MESH_DEVIATION_MM`) by bit
pattern — so a mesh or a refusal at one deflection, or of the whole shape, never stands for
another. The pose is no input (the triangles are in the shape's own frame): each handle
places the shared mesh at its own location. A meshing is built once per process by whichever
backend claims its key first — the others build their own claims first and then wait for it —
and handed to every backend (an `Arc`, held weakly by the share: it never keeps a mesh alive
by itself). A backend NEVER waits while holding a claim: a claim that passes to it while it
waits (the builder released it) is built and settled before its next wait
(`shared_meshes::wait_each`; `wait` releases any claim still held), and a ladder's next step
is claimed only in the next round, once every claim of the round is settled — so no two
backends wait on each other. Only an outcome that is a function of the key is shared (the
mesh, or a measured refusal); a kernel failure releases the claim (the Verschalung: 290 meshes
built instead of 770 - 840, about 8 % less CPU). A measured REFUSAL (a deviation above the bound,
or triangles that make no collision mesh) is also recorded in the persistent geometry cache,
one record per meshing (under `shared_meshes::refusal_key` of its key, behind the cache's salt
of every source and version; only for a shape whose bytes read back exactly), and a later run
settles that meshing as refused without meshing: a tapered part refused at the coarse deflection goes straight to the fine one;
warm, the meshing drops from 25 s to under 5 s and the peak with every lane from 10.9 - 11.6 GB
to 9.0 - 9.8 GB (in sequence 8.9 GB to 5.8 GB). A lane gives the memory its finished checks freed back to the system
(`memory::give_back_freed`, glibc `malloc_trim`), so the checks still running do not grow on
top of it (the insertion search's plateau: 5.1 GB instead of 7.4 GB). `DATUM_SHARED_MESHES=off`
(or `0` / `false` / `no`; in the gate key) has every backend mesh its own parts; the refusal
records follow the geometry cache alone (`DATUM_GEOM_CACHE=off` too: none is read or written)
(`datum-occt` `shared_meshes_are_exactly_the_meshes_each_backend_builds`,
`refusals_are_remembered_across_runs_through_the_geometry_cache`,
`a_remembered_refusal_skips_the_meshing`, `one_shape_meshed_three_ways_has_three_keys_and_three_meshes`;
`tests/separation_local.rs`).
`DATUM_CONCURRENT_PHASES=off` (or `0` / `false` / `no`)
runs every check on the main thread in report order (also the way to get a debug trace —
`DATUM_MESH_DEBUG`, `DATUM_INSERTION_DEBUG` — that is not interleaved with the other
checks'); it also makes the spring checks of the export / verify / build gate search each
root's mounting order after the root's motion check, on the root's own backend, instead of on
a lane with a backend of its own. `DATUM_ASSEMBLY_PROFILE=1` prints each
phase's wall time AND the process CPU time over it (`12.345 s (cpu 45.6 s)`,
`datum_core::profile::Stamp`); with concurrent checks a phase's CPU includes the others' over
the same window — `DATUM_CONCURRENT_PHASES=off` gives the exact per-phase split.

Geometry memo (P2, `crates/datum-core/src/geom/memo.rs`): the lowering builds each
STRUCTURALLY identical unplaced subtree (same builder kind, bit-identical parameters,
same profiles/paths, same inputs' structure; a closed subtree of pure-geometry kinds —
never `union` / `fuse` / `cut_opt` / imports) ONCE per backend and hands every other
instance a private deep copy kept OUTSIDE the truncatable shape arena. The IR, shape
ids, assembly membership, connectors and placements are untouched — 128 identical links
stay 128 members. On by default for the OCCT backend; `DATUM_GEOM_MEMO=off` (or `0` /
`false` / `no`) turns it off. Results are identical either way (the
`datum-occt/tests/build_ways.rs` gate compares both modes on every example, byte for byte;
`geom_memo.rs` and `datum-cli/tests/cli_geom_memo.rs` on many identical parts), only the kernel
time differs. The same switch
covers the spring checks' reuse: a lowered spring body's single-solid check by content digest,
a printed coil's fit (end planes, radial envelope) by content digest plus every bit of its
placement and envelope (`GeomMemo::measured`; the key must carry every input of the kernel
calls), and a motion sweep's finished-pose spring measurement reused where only members the
springs' proofs never reach moved (`motion_check/springs.rs` `MeasureRecord`; gate
`datum-cli/tests/spring_sweep_reuse.rs`).

Geometry cache (P4, `crates/datum-occt/src/geom_cache.rs`): built shapes are kept ON DISK
across processes, so a re-run of `check` → `verify` → `export` on a design whose parts did not
change reads them back instead of building them (the yoke of `hardware/hochhaus-verschalung`:
31.9 s → 0.8 s; a second identical thread cut in one run is read back too). The lowering
computes a CONTENT DIGEST of every cacheable shape (`memo::content_digests`: the memo's pure
kinds without its closed-subtree rule, plus `fuse` / `union` in a design without connectors,
assemblies, joints, rides or FEM cases whose members no obligation measures —
`geom::cacheable_compound`; plus imports and what is built on or measures one, keyed by the
imported file's content, below), asks the cache BEFORE building one (a hit skips the subtree) and
stores every shape that took ≥ 40 ms, with the origins of its faces in front of it
(`geom::origin::OriginTable`: which construction node made each face, for the viewer's picks;
every build records them, and a table that does not fit its shape is dropped, never the shape).
`DATUM_GEOM_CACHE` is the directory (`off` / empty
disables it; default `$XDG_CACHE_HOME/datum/geom` or `~/.cache/datum/geom`; entries live in its own subdirectory `<dir>/datum-geom-cache-v1/`, nothing else there is read or deleted), capped at
`DATUM_GEOM_CACHE_MAX_MB` MiB (default 1024, least recently used evicted; counted at a process's first store and after every 64th of the cap). It also holds small
AUXILIARY records about shapes, not counted in its statistics, each kind under its own key
domain (`GeomCache::load_aux` / `store_aux` / `store_aux_many`): the collision meshings'
measured refusals (`shared_meshes`, above) and the collision phase's EXACT PAIRS
(`OcctBackend::exact_pairs_on`: the separation / common volume of two placed shapes, keyed by
both shapes' exact bytes with their locations, the operand order, whether the separation was
asked and `eps`; only pairs whose shapes carry no mesh, share no TShape and read back exactly,
only successful measurements; `datum-occt/tests/separation_local.rs`) — and the viewer's DISPLAY
MESHES (`src/display_meshes.rs`: a body's triangles and exact facts by its shape's bytes and the
deflection, the boxes of a turned body's faces, and an index of which body has which face;
`datum-occt/tests/viewer.rs`). The results are the same either way. Trust model: the
entry name hashes the digest with a build-time SHA-256 of `datum-core/src` + `datum-occt/src`
(`geom_cache::geom_source_hash()`; a `datum-core` edit never recompiles the C++ shim), the version of the kernel and the datum version; an entry carries its
length and SHA-256 (a damaged or foreign file is a miss); the booleans never modify their
operands (`SetNonDestructive`). Entries are EXACT: the shim writes the binary BRep plus the
exact location transforms, analytic frames and pcurve end points the BRep reader would
re-derive (`exact_brep_write`), and a shape is served only when it writes the bytes again that it
was read from: the first reader of an entry checks that and marks the file (`ShapeEntry`), since
most of what a changed value builds is never read — so outputs are byte-identical hit or miss
(`datum-occt/tests/build_ways.rs` compares off / cold / warm on every example).

Imports (`crates/datum-core/src/geom/asset.rs`): the digest of an `import_geometry` /
`import_assembly` holds the SHA-256 of the file's bytes, its format and the `#product`, never
the path, so an edited file is a miss and the same file elsewhere a hit. A lowering with the
cache on reads every imported file once, before it walks the design (kept per process by the
file's stamp), and opens no STEP reader for a part that is read back. An import returns the hash
of the bytes it built from; when the file was replaced after the digests were made, nothing
built on it is stored (`Lowerer::note_import`). A shape that carries triangles (a
STEP with a mesh beside its surfaces) is not stored either. The backend stores a named product itself, under the digest its
import has, and only from a self-contained STEP of up to 64 MiB: a STEP with external
references is read by path on every build, and nothing built on it is kept. A miss transfers the file ONCE for every product the design imports from it
(`GeometryBackend::import_step_product_among`): the other products are kept as their own
imports would read them, one transfer at a time per process, so a check lane or a lowering
worker that misses the same product reads it back instead of transferring the file again.

Parallel lowering (`crates/datum-core/src/geom/parallel.rs`): at an assembly's top-level
`union`, every member sub-tree that nothing else reads (closed, of kinds that read only their
inputs, worth a kernel call) is a JOB; worker threads, each with its own backend
(`GeometryBackend::lowering_fork`), lower the jobs while the walk goes on, and the walk ADOPTS
each job where it reaches it — the worker's shapes move into its arena (`arena_export` /
`arena_import`) and its placements and marks land where the walk would have recorded them. What
there is to tell the user is noted by shape and put in order once, at the end (`geom/mends.rs`), so
neither a worker nor a cache changes it. Jobs with the same content go to one worker in walk order (its memo serves the repeats).
Workers of all lowerings together stay within rayon's thread count. Results are identical to
the serial walk (`datum-occt/tests/build_ways.rs`: every example; `parallel_lowering.rs`:
worker counts, cache cold / warm); `DATUM_PARALLEL_LOWERING=off` (or `0` / `false` / `no`) lowers serially. With
concurrent checks and the cache on, `datum assembly` lowers the check view once on the main
thread BEFORE the lanes start (`phases::lower_check_view_ahead`), so each lane lowers it from
the cache instead of three lanes building it side by side.

Inside assemblies, the lowering can also reuse the result of a `fuse`, `cut` or
`intersect` after building its operands and recording their placements. The disk
cache supports operands containing nested fuses or unions whose members have identity
transforms. A connector that moves one of those members excludes the affected result
from reuse. This saves repeated kernel booleans during Fusion parameter checks.

Kernel booleans: `fuse(a, b, c, …)` is ONE n-ary General Fuse (`GeometryBackend::fuse_many`),
not a fold of binary fuses — folding re-intersected the growing body (every thread flank of
every earlier operand) against each later one. The faces and the volume of every result are
compared with its operands (`E0417`; on the C++ side, feature `opencascade`,
`require_faces`, `require_volume` in `shim.cpp`, and `require_shared` in `triangle_bodies.cpp`), and there so are the
lines in which its operands' faces cross (`LineSearch`, `src/lost_lines.cpp`): OCCT loses one that
meets no edge, says nothing, and keeps or drops too much of both faces. Where they cross is found
without it (`Crosser`, `src/crossings.cpp`), once, on the operands as they are given. There one line has to
cut both faces, and of the pieces on either side of it one bounds the result. A boolean that lost a line,
or a piece of a face, is made again with an edge drawn across the faces there, up to 7 times and the fewer
the more faces come near each other; only then it is `E0417`. A face that lies on another one, and a line
that runs close by an edge of a face, say nothing by themselves: there points beside them are looked up in the
operands and in the result (`require_points`). Two faces that do not meet at a new edge are wrong
(`require_ends`). Where the search could not look everywhere, or edges had to be drawn,
the volume has to agree with `Overlap` (`require_told`). (`datum-occt/tests/lost_overlaps.rs`, against
known answers.) The kernel looks only at faces whose boxes meet, and its boxes can be too small:
`SolidBoolean` gives it those of `src/shape_box.cpp`, so a boolean of solids must not go through
`BRepAlgoAPI_*` itself. The booleans a part is BUILT with (`GeometryBackend::construct`) only bound the
volumes (`volume_from`: the shares of the single faces, those of a face taken over from an operand reused)
and measure them where the bounds do not settle the check; `volume` measures when it is asked and
returns the full integral, bit for bit (`datum-occt/tests/volume_bounds.rs`). They also skip what
the kernel does in vain or whose answer the volumes give (`src/boolean.cpp`, `SolidBoolean`): the
point classifier that tells the outside of a solid from a hole (it meshes every curved face first)
and the tolerance pass over faces no tool came near. The result is the kernel's own byte for byte, where
its boxes hold the faces (`datum-occt/tests/solid_boolean.rs`); where a volume does not settle it, the
kernel decides. The volumes are integrated from knot to knot, on both sides (`datum-kernel/src/integral.rs`,
`src/measure.cpp`): OCCT's fixed-order rule was up to 300 mm³ off on a banked rail, against the 1e-6 of the operands the check allows. They are
those of a CLOSED surface: faces meet only to within their edges' tolerances, and the flux through the
faces alone changed by twice that bound when a part beside a curved rail moved. A
boolean is only as right as its operands' declared TOLERANCES, so every builder whose faces
approximate the exact shape must declare that error. `BRepOffsetAPI_MakePipeShell` (every
`sweep`) builds B-spline faces up to ~3e-5 mm off the exact sweep but leaves them at 1e-7;
the shim's `declare_pipe_error` raises each swept solid's curved faces to its
`ErrorOnSurface()`. Without it a countersink cone whose top circle lies on a thread ridge's
inner face fused to 0 mm³ (binary and n-ary alike) — regression
`datum-occt/tests/fuse_many.rs`.

Insertion-order search (`crates/datum-core/src/insertion.rs`, module docs "The pruned
search"): `datum assembly`'s order search memoizes each (moving, other) pair's sweep
verdict across passes, skips samples whose shifted bounding boxes are provably apart
(the collision prefilter's test and margin; the candidate samples come from an analytic
window, so the kernel work no longer grows with the assembly's extent), and stops each
pass at the first clear preferred part. With located connectors a part held only by straight mates
(`glue` / `nest` / `bolt` / `panel_mount`) is tried along both directions of every one of its
connectors' mate axes (module docs "Located connectors: every mate axis, both ways"), so the
verdict depends neither on a connector's operand order nor on which connector is declared first;
each such candidate also sweeps its first step 8× finer. Between its samples every sweep looks where
the meshes of the two bodies meet (`insertion/between.rs`), so nothing passes a wall in a gap but one
thinner than about half the 0.02 mm step of that (`STEP_MM` in `collide/swept.rs` has the exact limit). More
than 0.01 mm³ in the way of a part, a chain link or a bolt is a collision; the room of a tool may be cut
by 1 mm³. What two parts share where the way starts goes by growth (`insertion/shares.rs`): a contact (up
to `FILM_MM` over the cross-section of what moves) or a coaxial seat may stay shared until they are apart,
and may shrink, not grow. A bolt has no such excuse.
Without a mesh only the measured distance clears a stretch, or the two boxes where they share too little
to matter. What that or the bound of the work leaves
open is INDETERMINATE. When nothing leaves straight and no maneuver frees a part, both searches
look for a path with turns (`insertion/advanced.rs`, module docs "A path with turns, when every
straight way is blocked"; `datum-cli/tests/cli_rigid_paths.rs`): its limit counts work, never
time, and finding none leaves the verdict as it was, or INDETERMINATE where a measurement failed on a leg
nothing else blocks. Last of all the parts get the ways the faces round them lead
(`insertion/leads.rs`), so an order found without those stays as it is; which ones (the largest twelve,
with equal ones up to 24) does not depend on the member order, and where no way is found those left out are counted.
And what is stuck even then is asked where it can turn aside (`insertion/aside.rs`): where that frees
something, the search runs once more with those ways, tried before a maneuver or a path with turns.
A part that collides with another one where both stand is asked neither (`insertion/overlap.rs`): no way
ends there.
`DATUM_INSERTION_EXHAUSTIVE=1` (or `true` / `on` / `yes`) runs the original exhaustive search instead
(`OrderSearch::Exhaustive`). The
only allowed differences: an unmeasurable sample on provably separated geometry is a
proven clear sample (the collision prefilter's rule), and the reference takes a part out along
straight ways only, never round a corner. `datum-cli/tests/cli_every_design.rs`
compares both modes' `datum assembly` output and exit code on every example (but `path_rail_drive`,
too long for it: two short path rails with the same joints stand in), the W5
goldens, every fixture (machines with bolts and nuts, chains, threaded units among them), the link
chain/stair fixtures and the glue frame/corner/shim fixtures (every operand and
declaration order; `crates/datum-occt/tests/fixtures/glue_*.datum`); `cli_insertion_search.rs`
checks those orders agree, and bounds a 64-link assembly at 60 s. The
accessibility fastener scan has the same bounding-box prefilter
(`check_accessibility_with(.., PairFilter::Exhaustive)` is its reference).

A group that is moved as a whole says where its parts stand, not what they are.
`datum-cli/tests/cli_groups.rs` holds every example as ONE moved group, and random machines
(`tests/groups/`; `DATUM_GROUPS_RANDOM=<n>` makes `n` of each kind), against the same parts listed
by themselves. What a check still says otherwise of a group is in its table `OPEN`; a repair takes
the lines out, and the test fails while a line is there that no longer holds.

What the search for an order says is measured on machines whose right answer is known from how they are made:
`datum-cli/tests/cli_ways_known.rs` (`DATUM_WAYS_KNOWN=<n>` draws `n` of each kind). An order where there is none and
a proof where there is a way fail it; the ways that are not found are lists of names there, which a repair makes
shorter. The proof that two parts never come apart has the same for bodies out of boxes
(`insertion/proof/apart/tests.rs`, `DATUM_APART=<n>`).

```sh
cargo build --workspace
cargo test --workspace               # needs Gmsh (FEM) + Vulkan (pictures)
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings   # src/web.rs, which the line above never compiles
```

The test run and both clippy runs are gates — they must pass before you land a change.
**CI runs all of them on every pull request** (`.github/workflows/ci.yml`, about 20 min; the
check `passed` is green only if every gate is). Do not run the full suite locally: run the tests
of what you changed (`cargo test -p datum-cli --test cli_ride`), push, and let CI run the rest.
A test that spends its time in datum-core runs 4 to 8 times faster locally with CI's switch
`cargo --config 'profile.dev.package.datum-core.opt-level=2' test …` (the first build is slower).
CI spreads the tests over its machines by `.github/test-times.json`; when they get uneven, rewrite
that file from one run: `gh run view RUN --log > run.log`, then
`python3 .github/scripts/shard_tests.py times run.log`. A test with a tight time limit belongs in
`ALONE` of that script. No gate may read the root documents `ci.yml` lists as `UNREAD` (this file,
the changelog, …): CI deletes them first. A push to main whose files a green run has tested runs
no test again (it only compiles, where main's compiler cache does not have these sources yet).
For a pull request from a fork `ci.yml` waits for an approval. `.github/workflows/outside.yml`, always taken
from main, gives it when the pull request leaves alone what decides how the tests run (`PROTECTED` in
`.github/scripts/guard_outside.py`; a new script that `ci.yml` runs belongs there or into `.github/`). Else its
check `guard` is red: check those files, then start the tests with "Approve and run" on the pull request.
As main requires `guard`, bring such a change in from a branch of this repository, with its author's commits.
Where `guard` is missing, start it by hand: Actions > outside > Run workflow, with the number of the pull request.
The head of `outside.yml` names the two settings of the repository that it needs.
A check that loops
over every example belongs in parts (`check_in_parts!`, `crates/datum-cli/tests/in_parts/mod.rs`),
so that it can be spread too; `DATUM_TEST_ONLY=<part of a path>` runs only those designs of it.
Before adding such a loop, see whether an existing one already computes what it needs:
`datum-cli/tests/cli_every_design.rs` holds the report of every design against ONE reference run
with every shortcut off (a new switch of `datum assembly` that must not change the report is one
more entry of its `SHORTCUTS`), `datum-occt/tests/build_ways.rs` does the same for the geometry.

**The compiler cache of CI** is [kache](https://github.com/kunobi-ninja/kache). It stands before every rustc, clippy
and C++ compile and finds a result by what went into it: so also the crates of this repository that a change does
not reach, and the test programs. `lint`, `build` and `kernel` each have a store, which `kache-action` keeps in
GitHub's cache. Only a job of main that passed saves; pull requests read main's newest and save nothing. (`python` reads the store of `build` and saves none.) Before it saves, main drops what
the last hour did not use, and the job `tidy` then deletes the older saves: GitHub gives a repository 10 GB and
evicts what is over it. `gh cache list --key kache-` shows them, and the summary of a run says how much was found.
If a result looks wrong and only CI has it, write `[no-cache]` into the description of the pull request and push
again (a rerun still has the old description): that compiles everything, in about half an hour. A new version of
kache (`ci.yml` names it) starts from an empty store. A `.kache.toml` would change what CI does, so the guard for
pull requests from outside stops it.

Use the default `./target` dir. The gate-verdict and FEM
caches (`~/.cache/datum/{gate,fem}`) persist between runs on the host, so a test
that asserts what a proof or a solve PRINTS must set `DATUM_GATE_CACHE=off` /
`DATUM_FEM_CACHE=off` (or its own directory) — a warm cache skips that output.

**Formatting.** The tree is formatted: run `cargo fmt --all` before you commit.

**Interference volumes (`common_volume`, B16).** Every collision / interference /
insertion check measures the kernel's boolean common. With the kernel in Rust that common is held
against the volumes of its operands and, where it is all of one of them or nothing, against a few points
well inside each (`datum-kernel/src/second_look.rs`); the kernel says itself when it cannot tell where two
faces cross (`E0417`, `datum-kernel/src/booleans.rs`); everything else in this paragraph, and above the checks
of the faces and crossing lines of a boolean, is the C++ side (feature `opencascade`). There a common holding at least half of the
smaller operand is VERIFIED against the point classifier (interior points of the result
must lie in both operands): OCCT's exact boolean can return a whole operand as "inside"
when B-spline faces meet in a hard configuration (a post's pegs entering a swept track).
An inconsistent common is recomputed with a fuzzy value of 1e-5 / 1e-4 mm and verified
again; still inconsistent is an error (INDETERMINATE), never a confident collision.
A common that lost a line in which two faces cross, or a piece of a face, is made again like any other
boolean (above); where the first ones are not right, what the two share is measured without a boolean (`Overlap`,
`src/overlap.cpp`), or it is an error. So is a common whose volume is not known, which is none of 0. Such a measurement is two values it lies between
(`GeometryError::between`, `SolidOverlap::error`), never one: a verdict stands where it is the same for both and all between them
(`discharge::decided`, `verdict_between`), else it is INDETERMINATE, and a report names the two, never their middle. No answer of the kernel that two bodies are apart or how far is
believed on its own either (`distance`, `separation`, `separation_exceeds`, `provably_apart`): its extrema
find no gap of 0 between faces that cross in a ring within both, and between two rings or balls, or where
one body is nearest at an edge, they can
settle for a place that is not the nearest. `Crosser` looks for both: crossings, and nearer places.
Where a `volume`, `mass` or `weight` counts what solids share once (`volume_overlaps`), the kernel's
answer, an empty common too, is held against `Overlap` as well. Where the two
disagree, the shared volume is a range that holds both. Where one of the two is made of triangles, or of
plane faces as small, every question holds the answer against it (`TriangleCheck`, `src/triangle_bodies.cpp`):
what the measurement contradicts along each of three directions does not count, and is an error (INDETERMINATE)
where nothing better is found. Along one direction alone the measurement is no judge of small gaps (header
of `overlap.cpp`).
Regression: `datum-occt/tests/boolean_consistency.rs`, `common_volume_overlap.rs`, `lost_overlaps.rs`,
`triangle_bodies.rs`.

**Volumes.** `GeometryBackend::volume` adds the solids of a shape up, also where they overlap (a
`union` below a `move`, an import). A volume that is held against another measurement, or shown, comes
from `discharge::body_volume` (a body that is built already) or `discharge::part_volume` (a part of the design):
two bounds, which are one number unless three solids may share a place or the kernel gets wrong what two
share. They refuse what `volume` counts wrongly: an open surface, a mesh that runs through itself, and one
that faces inwards, which it takes off the rest. A check that lies
between the bounds is undecided. `datum inspect` tells the volume of a mesh only where `volume_overlaps` finds nothing
shared. Whether a body still fills its own place after a motion, `discharge::fills_own_place`
says. What solids share can take minutes to measure (printed threads): the viewer has a child of its own
for that (`Query::Volume`), so that nobody who measures something else waits. Tests:
`datum-occt/tests/shared_volume.rs`.

**Kernel threads.** `cargo test` runs a binary's tests on parallel threads, each with
its own `OcctBackend`, so with the feature `opencascade` every OCCT entry point that touches
process-global kernel state is serialized in the shim (`exchange_mutex` STEP/XCAF, `hlr_mutex` HLR,
`blend_mutex` fillets/chamfers) and the kernel's lazily-created
globals are built once in `new_ctx()` (the kernel in Rust has no state of the process). A new shim op on such a path takes the SAME
lock — never a fresh function-local mutex, which only serializes the op against
itself.

### Optional: the containerised gate (`datum-tight-fem`, CI only)

[`docker/datum-tight-fem.Dockerfile`](../docker/datum-tight-fem.Dockerfile) packages the
same gates for a CI runner without the native packages: Ubuntu 24.04, OCCT 7.9.3
built from source into `/usr/local` (used only with the feature `opencascade`), Rust + clippy + rustfmt + the wasm32 target, Mesa's
software Vulkan driver, and the Gmsh shared library (`libgmsh4.12t64`). It derives from the local
`datum-tight` image, whose recipe is not in this repository. Not needed for local work.

```sh
docker build -t datum-tight-fem -f docker/datum-tight-fem.Dockerfile docker
docker run --rm --entrypoint bash datum-tight-fem -c 'ldconfig -p | grep -F libgmsh.so'

# The gates: checkout at /datum, target dir on a roomy disk (never under / or $HOME).
docker run --rm --network host --init \
  -v "$PWD":/datum -w /datum \
  -v /srv/ci/<your-target-dir>:/target -e CARGO_TARGET_DIR=/target \
  --entrypoint bash datum-tight-fem -c '
    cargo test --workspace &&
    cargo clippy --all-targets -- -D warnings &&
    cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings;
    rc=$?; chown -R 1000:1000 /datum /target; exit $rc'
```

`--entrypoint bash` replaces the base image's `datum` entrypoint; the trailing
`chown` hands the root-owned build files back to the host user (use your uid). Do
not bind-mount the host's `~/.cargo/registry`: the container extracts crates into it
as root, and a crate whose tarball has `0640` files (e.g. `fnv`) then breaks the
native build with "permission denied".

### Regression contracts (they fail loudly — read the message)

- **`datum check` golden snapshot** —
  `crates/datum-cli/tests/golden_check.rs` pins `datum check`'s exit code,
  stdout and stderr for every example under `examples/` (each file, and each
  sub-directory as a module) and for every negative units/typeck fixture in
  `crates/datum-cli/tests/golden/negative/`, plus small accepted VALUE
  fixtures in `crates/datum-cli/tests/golden/positive/` (every unit suffix,
  Count/ratio arithmetic, derived defaults), one insta snapshot per case in
  `crates/datum-cli/tests/golden/snapshots/`. Byte-exact (each stream's raw
  length + SHA-256) with the text itself for readable per-case diffs.
  Because a successful `datum check` prints only a headline, every case that
  EVALUATES also snapshots its computed VALUES: each emit's parameter values,
  the full IR `Design` and the kernel-free assembly solve, rendered with
  `{:#?}` (exact round-trip `f64`), so a change that shifts any number fails
  even when no message changes. A new example fails until its snapshot is
  blessed. After an INTENDED change:

  ```sh
  INSTA_UPDATE=always cargo test -p datum-cli --test golden_check   # bless (also deletes stale snapshots)
  git diff crates/datum-cli/tests/golden/                             # review EVERY changed case
  ```

  Never bless blindly: this is the regression contract for the units-algebra
  rewrite — it must stay byte-identical except a reviewed intended-change list.
- **Export bytes golden** — `crates/datum-cli/tests/cli_export_bytes_golden.rs` pins the
  SHA-256 of every file `datum export` writes for every example, with the geometry cache
  empty and filled. The snapshots under `golden/snapshots/` depend on the kernel and mode.
  `export_bytes_occt_<version>.snap` pins the original `--ascii-stl` output for OpenCASCADE 7.9.2 and
  `8.0.2-rust`. `export_bytes_auto_occt_<version>.snap` pins the default for `8.0.2-rust`.
  With no recording for a mode and kernel the test
  only compares the two runs, passes, and prints `NOT CHECKED` with the command that records a
  snapshot. After an
  INTENDED change:

  ```sh
  INSTA_UPDATE=always cargo test -p datum-cli --test cli_export_bytes_golden
  git diff crates/datum-cli/tests/golden/snapshots/
  ```
- **`docs/ERRORS.md` sync** — `cargo test -p datum-core errors_doc_sync` (see
  the *Every emitted code is documented* invariant below).

## Rust API docs (rustdoc)

```sh
cargo doc -p datum-core --no-deps    # → target/doc/datum_core/index.html
```

These are **build-on-demand, not committed and not hosted** (`/target` is
gitignored). You can also read the `//!` and `///` doc-comments directly in
`crates/datum-core/src/`. (As of this writing the doc build emits a few intra-doc
link warnings but succeeds.)

## Project invariants

These hold across the codebase; preserve them in any change:

- **Determinism.** Same source ⇒ same result, always.
- **Total, fuel-limited evaluator.** There is no I/O, no randomness, no unbounded
  loop. The evaluator is bounded by fuel; a runaway is the compile error `E0300`,
  never a hang. This is the untrusted-AI sandbox property — keep it total. Work AND
  memory are bounded by fuel: whatever is super-linear or materializes data is charged
  BEFORE it happens — every list cell built (a step per literal / comprehension
  element) or COPIED (`charge_copy` on every read of a bound list; `xs[i]` / `len(xs)`
  read in place), and every point a builtin stores in the IR.
- **No silent failures.** Every error is a localized E-code with a source span,
  never a panic / `unwrap` on a production path. Add a new E-code (see
  `diag.rs` / `docs/ERRORS.md`) rather than failing silently.
- **Every emitted code is documented.** A new `E`/`W`/`D`/`N` code needs an entry in
  `docs/ERRORS.md` (the condition that fires it and the fix) in the same change.
  `cargo test -p datum-core errors_doc_sync` enforces it: it scans every string
  literal of the production sources (`crates/*/src`, comments / doc comments /
  `#[cfg(test)]` items excluded) and fails when an emitted code is undocumented, is
  listed in the §9 unused-codes table, or when a documented code is never emitted
  (retire a code by moving it into that table). A production string that only
  *mentions* a code goes in the test's `MENTIONED_NOT_EMITTED` allow-list.
- **Same IR.** Surface-language / front-end features lower to the **same** IR.
  Adding language sugar must not change `ir.rs`, assembly, discharge, optimize,
  geom, or the OCCT backend — a new front-end form should emit existing IR.
