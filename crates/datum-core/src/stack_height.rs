//! How far along `+Z` the part of an un-located bolted joint or face mate stands over the part under it,
//! where the construction of the lower part does not say its height ([`crate::history::shape_height`]).
//! Offsets are in mm, between the two parts' own frames.

use std::borrow::Cow;
use std::collections::BTreeMap;

use crate::assembly::{build_graph, build_graph_for, solve_walk, AssemblyGraph};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::diag::Diagnostic;
use crate::geom::brep::BrepSurface;
use crate::geom::{lower_shape_to, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, ShapeId};

/// Each measured pair `(lower, upper)`: the offset in mm, or why it cannot be told.
pub type StackOffsets = BTreeMap<(ShapeId, ShapeId), Result<f64, String>>;

/// Two parts share no more than this (mm³) where one rests on the other.
const RESTS_MM3: f64 = 1e-6;

/// This far (mm) under where it rests a part is inside the other.
const UNDER_MM: f64 = 1e-3;

/// Faces touch over at least this much (mm²) where one part rests flat on the other: not on an edge or
/// the crest of a slope.
const BEARS_MM2: f64 = 1.0;

/// How many levels of faces are tried at most.
const MOST_LEVELS: usize = 200;

/// The offset of `upper` over `lower` in mm, where the construction or a measurement says it.
pub(crate) fn offset(design: &Design, lower: ShapeId, upper: ShapeId) -> Option<f64> {
    let said = crate::history::shape_height(design, lower);
    said.or_else(|| design.stack_offsets.get(&(lower, upper))?.clone().ok())
}

/// The offset of `upper` over `lower` in mm, measured now where neither the construction nor an earlier
/// measurement says it. `None`: it cannot be told.
pub fn offset_or_measure(
    design: &Design,
    lower: ShapeId,
    upper: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    offset(design, lower, upper).or_else(|| rest(design, (lower, upper), backend).ok())
}

/// A stacked pair of `graph` whose offset is not known.
struct Unknown {
    lower: ShapeId,
    upper: ShapeId,
    connector: usize,
}

fn unknown(design: &Design, graph: &AssemblyGraph) -> Vec<Unknown> {
    // (Before the solve, which a mechanism pays for: is there a pair to ask about at all?)
    let said = |m: usize| {
        graph
            .parts
            .get(m)
            .map(|p| crate::history::shape_height(design, p.shape))
    };
    let open = graph.edges.iter().any(|e| {
        let conn = design.connectors.get(e.connector);
        conn.is_some_and(|c| stacks(design, c)) && [e.a, e.b].map(said).contains(&Some(None))
    });
    if !open {
        return Vec::new();
    }
    let (_, parents) = solve_walk(design, graph);
    let of = |(upper, parent): (usize, &Option<usize>)| {
        let edge = graph.edges.get((*parent)?)?;
        let conn = design.connectors.get(edge.connector)?;
        let lower = if edge.a == upper { edge.b } else { edge.a };
        let [lower, upper] = [lower, upper].map(|m| graph.parts.get(m).map(|p| p.shape));
        let (lower, upper) = (lower?, upper?);
        (stacks(design, conn) && offset(design, lower, upper).is_none()).then_some(Unknown {
            lower,
            upper,
            connector: edge.connector,
        })
    };
    parents.iter().enumerate().filter_map(of).collect()
}

/// Whether the solver stacks the two sides of `conn` by the height of one of them.
fn stacks(design: &Design, conn: &crate::ir::Connector) -> bool {
    matches!(
        conn.kind,
        ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::FaceMate
    ) && !crate::assembly::connector_is_located(design, conn)
}

/// Every assembly of the design: its own, and each union.
fn graphs(design: &Design) -> Vec<AssemblyGraph> {
    if !design.connectors.iter().any(|c| stacks(design, c)) {
        return Vec::new();
    }
    let unions = (0..design.shapes.len()).map(ShapeId);
    let unions = unions.filter(|s| crate::seating::is_union(design, *s));
    let of_unions = unions.map(|s| build_graph_for(design, s));
    std::iter::once(build_graph(design))
        .chain(of_unions)
        .collect()
}

/// The pairs of these graphs that have not been measured.
fn pending(design: &Design, graphs: &[AssemblyGraph]) -> Vec<(ShapeId, ShapeId)> {
    let mut pairs: Vec<(ShapeId, ShapeId)> = graphs
        .iter()
        .flat_map(|g| unknown(design, g))
        .map(|u| (u.lower, u.upper))
        .filter(|pair| !design.stack_offsets.contains_key(pair))
        .collect();
    pairs.sort_unstable_by_key(|(a, b)| (a.0, b.0));
    pairs.dedup();
    pairs
}

/// Whether [`measure`] has anything to measure.
pub fn needed(design: &Design) -> bool {
    !pending(design, &graphs(design)).is_empty()
}

/// Measure every offset that the design's assemblies need and its construction does not say.
pub fn measure(design: &mut Design, backend: &mut impl GeometryBackend) {
    let all = graphs(design);
    measure_in(design, &all, backend);
}

/// `design` with the offsets that the assembly `root` needs.
pub fn measured_for<'d>(
    design: &'d Design,
    root: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Cow<'d, Design> {
    if !crate::seating::is_union(design, root) {
        return Cow::Borrowed(design);
    }
    let graph = [build_graph_for(design, root)];
    if pending(design, &graph).is_empty() {
        return Cow::Borrowed(design);
    }
    let mut design = design.clone();
    measure_in(&mut design, &graph, backend);
    Cow::Owned(design)
}

/// A part that is itself an assembly is built only once its own offsets are known, so the rounds go on
/// while one more pair is told.
fn measure_in(design: &mut Design, graphs: &[AssemblyGraph], backend: &mut impl GeometryBackend) {
    for _ in 0..=design.shapes.len() {
        let mut told = false;
        let mut failed = Vec::new();
        for pair in pending(design, graphs) {
            let mark = backend.arena_mark();
            let found = rest(design, pair, backend);
            let _ = backend.arena_truncate(mark);
            match found {
                Ok(z) => {
                    design.stack_offsets.insert(pair, Ok(z));
                    told = true;
                }
                Err(why) => failed.push((pair, why)),
            }
        }
        if !told {
            let failed = failed.into_iter().map(|(pair, why)| (pair, Err(why)));
            design.stack_offsets.extend(failed);
            return;
        }
    }
}

/// How high `upper` comes to rest on `lower`, lowered along `-Z` from above both. 0 where the two, as they
/// are drawn, share no more than a collision check allows.
fn rest(
    design: &Design,
    (lower, upper): (ShapeId, ShapeId),
    backend: &mut impl GeometryBackend,
) -> Result<f64, String> {
    let mut built = |shape| {
        let built = lower_shape_to(design, backend, shape);
        built.map(|(h, _)| h).map_err(|e| {
            let first = e.into_iter().next();
            first.map_or_else(|| "it cannot be built".into(), |d| d.message)
        })
    };
    let (lower, upper) = (built(lower)?, built(upper)?);
    // (Where the kernel cannot tell it, the two are not known to be clear as they are drawn.)
    let as_drawn = shared(backend, lower, upper, 0.0);
    if as_drawn.is_ok_and(|v| v <= PRESS_FIT_ALLOWANCE) {
        return Ok(0.0);
    }
    let above = {
        let top = backend.measure_bbox_tight(lower).map_err(|e| e.message)?;
        let foot = backend.measure_bbox_tight(upper).map_err(|e| e.message)?;
        top.max[2] - foot.min[2]
    };
    let [tops, feet] = [lower, upper].map(|h| levels(backend, h));
    let feet = feet?;
    let mut tries: Vec<f64> = tops?
        .iter()
        .flat_map(|top| feet.iter().map(move |foot| top - foot))
        .filter(|z| *z > 0.0 && *z <= above + 1e-6)
        .collect();
    // (A face's plane says the height to the digit, the box round a part only about.)
    if !tries.iter().any(|z| (z - above).abs() < 1e-6) {
        tries.push(above);
    }
    tries.sort_by(|a, b| b.total_cmp(a));
    tries.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let mut rests = None;
    for &z in tries.iter().take(MOST_LEVELS) {
        // (Above all of the lower part there is nothing to ask the kernel.)
        if z < above - 1e-6 && shared(backend, lower, upper, z)? > RESTS_MM3 {
            break;
        }
        rests = Some(z);
    }
    let z = rests.ok_or("the two still overlap where the upper one is above the lower one")?;
    if shared(backend, lower, upper, z - UNDER_MM)? < BEARS_MM2 * UNDER_MM {
        return Err("the upper one does not come to rest on a flat face of the lower one".into());
    }
    Ok(z)
}

/// What `lower` and `upper`, raised by `z` mm, have in common (mm³).
fn shared(
    backend: &mut impl GeometryBackend,
    lower: Handle,
    upper: Handle,
    z: f64,
) -> Result<f64, String> {
    let raised = backend.translate(upper, 0.0, 0.0, z);
    let volume = raised.and_then(|raised| backend.common_volume(lower, raised));
    let volume = volume.map_err(|e| e.message)?;
    match volume.is_finite() {
        true => Ok(volume),
        false => Err("what the two parts have in common has no finite volume".into()),
    }
}

/// The heights (mm) of the flat faces of `h` that look along `Z`.
fn levels(backend: &mut impl GeometryBackend, h: Handle) -> Result<Vec<f64>, String> {
    let shape = backend.describe_brep(h).map_err(|e| e.message)?;
    let flat = shape.faces.iter().filter_map(|f| match &f.surface {
        BrepSurface::Plane { frame } if frame.z[2].abs() > 1.0 - 1e-9 => Some(frame.origin[2]),
        _ => None,
    });
    let mut levels: Vec<f64> = flat.collect();
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    Ok(levels)
}

/// Why each part of `graph` whose place is not known has none, and the repair (`E0369`). Such a part is
/// solved at offset 0: nothing measured there is a verdict.
pub fn diagnostics(design: &Design, graph: &AssemblyGraph) -> Vec<Diagnostic> {
    let name = |shape: ShapeId| {
        let member = graph.parts.iter().position(|p| p.shape == shape);
        crate::assembly::member_name(design, graph, member.unwrap_or(usize::MAX))
    };
    let tell = |u: Unknown| {
        let why = match design.stack_offsets.get(&(u.lower, u.upper)) {
            Some(Err(why)) => why.as_str(),
            _ => "it was not measured",
        };
        let span = design.connectors.get(u.connector).map(|c| c.span);
        Diagnostic::error(
            format!(
                "how high {} stands on {} cannot be told: {why}. Give both sides of the mate a \
                 locator, so that the design says which two faces touch",
                name(u.upper),
                name(u.lower),
            ),
            span.unwrap_or(crate::span::Span::new(0, 0)),
        )
        .with_code("E0369")
    };
    unknown(design, graph).into_iter().map(tell).collect()
}
