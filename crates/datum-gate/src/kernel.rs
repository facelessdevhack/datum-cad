//! The kernel that the checks measure with, and what a gate and `datum assembly` both measure: OCCT under the
//! `occt` feature, else the stub, for which everything is indeterminate.

#[cfg(feature = "occt")]
thread_local! {
    /// The ONE kernel backend the checks of `datum assembly` share: each lowers its view
    /// through it, so a view lowered once is reused (`datum_core::geom::LoweringMemo`) and
    /// so are its collision meshes — the results are those of a fresh backend per check.
    static CHECK_BACKEND: std::cell::RefCell<Option<datum_occt::OcctBackend>> =
        const { std::cell::RefCell::new(None) };
}

/// Run `f` on the shared check backend ([`CHECK_BACKEND`]).
#[cfg(feature = "occt")]
pub fn with_check_backend<R>(f: impl FnOnce(&mut datum_occt::OcctBackend) -> R) -> R {
    CHECK_BACKEND.with(|cell| {
        let mut slot = cell.borrow_mut();
        f(slot.get_or_insert_with(datum_occt::OcctBackend::new))
    })
}

/// Drop this thread's check backend ([`CHECK_BACKEND`]) and every shape, mesh and memo it
/// holds: the spring checks call it between two emitted roots, the export once the pre-write
/// gate has admitted the design, so neither the next root nor the writes carry the earlier
/// kernel state. A later check builds a fresh backend — with the results of the dropped one
/// (they are those of a fresh backend per check).
#[cfg(feature = "occt")]
pub fn release_check_backend() {
    CHECK_BACKEND.with(|cell| drop(cell.borrow_mut().take()));
}

/// A fresh kernel backend for a lane of its own (the motion check's side lane): made on
/// the lane's thread and dropped with it. Every lane lowers the views it reads through its
/// backend — this is where a view shared between lanes would be handed in.
#[cfg(feature = "occt")]
pub fn lane_backend() -> datum_occt::OcctBackend {
    datum_occt::OcctBackend::new()
}

/// The kernel that computes the gate's verdicts (part of the gate-verdict cache key).
pub fn kernel_version() -> String {
    if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        return "stub".to_string();
    }
    #[cfg(feature = "occt")]
    return format!("occt {}", datum_occt::occt_version());
    #[cfg(not(feature = "occt"))]
    return "stub".to_string();
}

/// The motion check (see `datum_core::motion_check`) with the real kernel, on this thread's
/// check backend, with the poses at `steps` even steps of every drive — and with its spring half on a side lane of its own with `side`
/// ([`crate::phases::Plan::springs`]; the report is the same either way).
#[cfg(feature = "occt")]
pub fn motion_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    side: bool,
    steps: usize,
) -> datum_core::motion_check::MotionReport {
    let side: Option<&(dyn Fn() -> datum_occt::OcctBackend + Sync)> = side.then_some(&lane_backend);
    with_check_backend(|backend| {
        datum_core::motion_check::check_motion_with_poses(
            design, actual, graph, backend, side, steps,
        )
    })
}

/// Without OCCT the motion cannot be measured: indeterminate, never a silent pass.
#[cfg(not(feature = "occt"))]
pub fn motion_report(
    design: &datum_core::ir::Design,
    actual: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    _side: bool,
    _steps: usize,
) -> datum_core::motion_check::MotionReport {
    let mut backend = datum_core::geom::StubBackend::new();
    datum_core::motion_check::check_motion_in_view(design, actual, graph, &mut backend)
}

/// What nothing holds: the members after their retention proofs, then the bodies of them that a
/// connector to another body of the same member does not hold.
pub fn loose_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    stops: &[datum_core::spring_statics::VerifiedStop],
) -> (
    datum_core::assembly::LooseReport,
    datum_core::retention::RetentionReport,
) {
    let mut loose = datum_core::assembly::loose_parts_with_preload(design, graph, solved, stops);
    let bodies =
        datum_core::bodies::loose_bodies(design, graph, solved, stops, &loose, &mut |bodies| {
            nearest_body(design, bodies)
        });
    // The retention proofs run on the SUBSET view (threads thinner, holes wider, screwed
    // parts their turn cores): a part stopped there is stopped by the real parts.
    let view = datum_core::mechanism::retention_view(design);
    let retention = retention_report(&view, graph, solved, &loose);
    datum_core::retention::apply_retention(&mut loose, &retention);
    loose.loose.extend(bodies);
    loose.loose.sort_by_key(|l| l.member);
    (loose, retention)
}

/// [`datum_core::bodies::nearest`] with the real kernel.
#[cfg(feature = "occt")]
pub fn nearest_body(
    design: &datum_core::ir::Design,
    bodies: &[(datum_core::ir::ShapeId, [f64; 3])],
) -> Option<usize> {
    with_check_backend(|backend| datum_core::bodies::nearest(design, bodies, backend))
}

/// Without a kernel nobody can tell.
#[cfg(not(feature = "occt"))]
pub fn nearest_body(
    _: &datum_core::ir::Design,
    _: &[(datum_core::ir::ShapeId, [f64; 3])],
) -> Option<usize> {
    None
}

/// PROVE every pending `nest` retention claim against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the stub (every claim
/// indeterminate — a nested part is never silently reported retained).
#[cfg(feature = "occt")]
pub fn retention_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    loose: &datum_core::assembly::LooseReport,
) -> datum_core::retention::RetentionReport {
    with_check_backend(|backend| {
        datum_core::retention::prove_retention(design, graph, solved, loose, backend)
    })
}

/// Without OCCT a nest retention claim cannot be measured: indeterminate, never a pass.
#[cfg(not(feature = "occt"))]
pub fn retention_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    loose: &datum_core::assembly::LooseReport,
) -> datum_core::retention::RetentionReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::retention::prove_retention(design, graph, solved, loose, &mut backend)
}

/// Search for a collision-free INSERTION ORDER against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (the order indeterminate once a second part must be cleared — never a silent
/// "assemblable"). `uncertified`: the joint connectors whose snap interference is not
/// certified (see [`crate::joints::uncertified_joints`]).
#[cfg(feature = "occt")]
pub fn insertion_order_with(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    uncertified: &[usize],
) -> datum_core::insertion::InsertionOrder {
    with_check_backend(|backend| {
        datum_core::insertion::solve_order_with(design, graph, solved, backend, uncertified)
    })
}

/// Without OCCT there is no kernel to clear the insertion samples, so an order
/// involving a second part is indeterminate (a soft fail), never a silent
/// "assemblable". A single-part design is trivially ordered.
#[cfg(not(feature = "occt"))]
pub fn insertion_order_with(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
    uncertified: &[usize],
) -> datum_core::insertion::InsertionOrder {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::insertion::solve_order_with(design, graph, solved, &mut backend, uncertified)
}
