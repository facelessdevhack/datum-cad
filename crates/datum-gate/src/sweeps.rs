//! How the motions of a machine are told.

use datum_core::diag::SourceMap;

use crate::{gaps, report};

/// Whether the gears of every `gear_drive` have their teeth on the finished parts: a line for each that has or that
/// nobody could look at, the error (`E0526`) where they are missing.
pub fn print_teeth(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    r: &datum_core::motion_check::MotionReport,
    source: &SourceMap,
) {
    if r.teeth.is_empty() {
        return;
    }
    let names = datum_core::assembly::member_display_names(design, graph);
    for t in &r.teeth {
        match t.error(design) {
            Some(error) => report::diagnostics(&[error], source),
            None => {
                let [a, b] = t.members.map(|m| names.get(m).map_or("?", String::as_str));
                report::finding(
                    "gears",
                    t.status,
                    t.status.tag(),
                    format_args!("gears `{a}` / `{b}` — {}", t.detail),
                );
            }
        }
    }
    for (drive, others) in datum_core::gear_drive::turns_with(design, graph) {
        let turns = others.iter().map(|(k, by)| format!("pivot #{k} {by:.4}"));
        let turns = turns.collect::<Vec<_>>().join(", ");
        report::line(format_args!(
            "gears: turns for one turn of pivot #{drive}: {turns}"
        ));
    }
}

/// Print the motion report: one line per swept motion, then every pair that collides or
/// could not be measured, every joint pushed out of range. Returned is what the sweeps have seen
/// of the `clearance` requirements, to be told with them. `emit`: which one was swept.
pub fn print_motion(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    r: &datum_core::motion_check::MotionReport,
    emit: usize,
) -> Vec<gaps::Way> {
    let on = datum_core::retention::RetentionReport::default().support(design, graph);
    print_motion_on(design, graph, r, emit, &on)
}

pub fn print_motion_on(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    r: &datum_core::motion_check::MotionReport,
    emit: usize,
    support: &datum_core::retention::Support,
) -> Vec<gaps::Way> {
    use datum_core::discharge::Status;
    use datum_core::motion_check::Shown;
    let names = datum_core::assembly::member_display_names(design, graph);
    let nm = |m: usize| {
        names
            .get(m)
            .cloned()
            .unwrap_or_else(|| format!("part #{m}"))
    };
    if let Some(e) = &r.error {
        report::finding(
            "motion",
            Status::Indeterminate,
            Status::Indeterminate.tag(),
            format_args!("motion — {e}"),
        );
        return Vec::new();
    }
    let required = datum_core::motion_check::required_gaps(design, graph);
    let named = required.values().flatten().copied().collect();
    let mut ways = Vec::new();
    for s in &r.sweeps {
        let spec = &design.mech_joints[s.joint];
        let unit = |v: f64| Shown::component(design, s.joint, s.component).text(v);
        let certified = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && p.certified)
            .count();
        let sampled = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && !p.certified)
            .count();
        let basis = support.motion(design, graph, s);
        let condition = if basis == datum_core::basis::Basis::Proven {
            ""
        } else {
            " if the listed holds stand"
        };
        report::finding_on("motion", s.status(), s.status().tag(), format_args!("motion of {} #{} from {} to {} ({} samples, {} joint(s) moving with it): {} moving pair(s) certified clear, {} clear at every sample{condition}",
            spec.kind.form(),
            s.joint,
            unit(s.lo),
            unit(s.hi),
            s.samples,
            s.moved_with.len(),
            certified,
            sampled),basis);
        for p in &s.pairs {
            if p.status != Status::Pass {
                report::finding(
                    "motion",
                    p.status,
                    &format!("  {}", p.status.tag()),
                    format_args!("`{}` / `{}` — {}", nm(p.a), nm(p.b), p.detail),
                );
            }
        }
        for (k, q, v) in &s.out_of_range {
            let kspec = &design.mech_joints[*k];
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!(
                    "{} #{k} leaves its range at driver {} (it reaches {})",
                    kspec.kind.form(),
                    unit(*q),
                    Shown::component(design, *k, s.beyond.get(k).copied().unwrap_or(0)).text(*v)
                ),
            );
        }
        for q in &s.unsolved {
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!("the loops do not close at driver {}", unit(*q)),
            );
        }
        for (q, why) in &s.unsettled {
            let none = datum_core::motion_check::NO_REST;
            report::finding(
                "motion",
                Status::Fail,
                "  FAIL",
                format_args!("{none} at driver {}: {why}", unit(*q)),
            );
        }
        for u in &s.undecided {
            report::finding(
                "motion",
                Status::Indeterminate,
                &format!("  {}", Status::Indeterminate.tag()),
                format_args!("{}", u.text(unit)),
            );
        }
        if spec.limit(s.component).range.is_none() && s.status() != Status::Pass {
            report::line(format_args!(
                "  note: {} #{} turns a train of gears and has no range, so it is turned until all gears stand as \
                 before. {}",
                spec.kind.form(),
                s.joint,
                datum_core::motion_check::WRITE_A_RANGE
            ));
        }
        gaps::Others::of(s, &named).print(design, s, nm);
        let mut seen = gaps::ways(design, s, &required, emit, nm);
        for way in &mut seen {
            way.basis = basis;
        }
        ways.extend(seen);
        // No `at` names the drive: say how far the one taken for it takes the others.
        if !s.partly.is_empty() {
            let part = |&(k, from, to): &(usize, f64, f64)| {
                let (kspec, shown) = (&design.mech_joints[k], Shown::of(design, k));
                let (lo, hi) = kspec.range.unwrap_or((from, to));
                format!(
                    "{} #{k} moves from {} to {} of its {} to {}",
                    kspec.kind.form(),
                    shown.text(from),
                    shown.text(to),
                    shown.text(lo),
                    shown.text(hi)
                )
            };
            let parts: Vec<String> = s.partly.iter().map(part).collect();
            report::line(format_args!(
                "  note: driven by {} #{} (no `at` names the drive): {}",
                spec.kind.form(),
                s.joint,
                parts.join(", ")
            ));
        }
    }
    for (_, why) in &r.unturned {
        let left = Status::Indeterminate;
        report::finding("motion", left, left.tag(), format_args!("motion — {why}"));
    }
    if r.sweeps.len() > 1 {
        report::line(format_args!(
            "note: {} independent motions, each swept with the others at their pose (their combinations are not swept)",
            r.sweeps.len()
        ));
    }
    // A free pivot no sweep turns (one a loop drives turns with the swept joint and is
    // checked with it): its turn is not checked, which the report says once per pivot. Each
    // side is named by its role (`pivot(axle, hub)`: `a` carries the pin, `b` the bore),
    // whichever of them is the fixed one.
    for &j in &r.unswept_free {
        let parts = graph
            .edges
            .iter()
            .find(|e| {
                design
                    .connectors
                    .get(e.connector)
                    .and_then(|c| c.kind.mech_joint())
                    == Some(j)
            })
            .map(|e| format!(" (the pin of `{}` in the bore of `{}`)", nm(e.a), nm(e.b)))
            .unwrap_or_default();
        report::line(format_args!(
            "note: pivot #{j}{parts} turns freely and no swept motion turns it: its turn is not checked for collisions (give it a range to sweep it)"
        ));
    }
    ways
}
