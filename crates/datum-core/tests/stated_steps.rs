use datum_core::pipeline::compile;

fn program(call: &str) -> String {
    format!(
        "fn main() {{
    process cnc_mill;
    let a = box(10mm, 10mm, 2mm);
    let b = box(3mm, 3mm, 3mm);
    let h = assembly(box(1mm, 1mm, 1mm), box(2mm, 2mm, 2mm));
    let xs = [box(4mm, 4mm, 4mm), box(5mm, 5mm, 5mm)];
    emit {call};
}}"
    )
}

#[test]
fn same_members_and_names() {
    for (plain, stated) in [
        (
            "a,b,h",
            "a,steps:[way(b,(1mm,0mm,0mm),((0mm,0mm,1mm),(0deg,90deg,0deg))),h]",
        ),
        ("a,..xs,b,h", "a,steps:[..xs,b,way(h,(0mm,2mm,0mm))]"),
    ] {
        let run = |args| {
            let r = compile(&program(&format!("assembly({args})")));
            assert!(!r.has_errors(), "{args} {:?}", r.diagnostics);
            r.design.expect("design")
        };
        let old = run(plain);
        let new = run(stated);
        assert_eq!(old.member_names, new.member_names);
        assert_eq!(old.spread_names, new.spread_names);
        assert_eq!(old.parts.len(), new.parts.len());
        assert_eq!(old.shapes.len(), new.shapes.len());
    }
}

#[test]
fn misplaced_or_bad_steps() {
    for (call, code) in [
        ("way(b,(1mm,0mm,0mm))", "E0610"),
        ("assembly(a,b,steps:[h])", "E0611"),
        ("assembly(a,steps:[h],b)", "E0611"),
        ("assembly(a,steps:[])", "E0612"),
        ("assembly(a,steps:[way(b)])", "E0613"),
        ("assembly(a,steps:[way(b,(1mm,0mm,0deg))])", "E0613"),
        ("assembly(a,steps:[way(b,(0mm,0mm,0mm))])", "E0613"),
        ("assembly(a,steps:[b,b])", "E0614"),
        ("assembly(a,steps:[..xs,xs[0]])", "E0614"),
        ("assembly(a,steps:[a])", "E0614"),
        (
            &format!("assembly(a,steps:[way(b{})])", ",(1mm,0mm,0mm)".repeat(33)),
            "E0613",
        ),
    ] {
        let r = compile(&program(call));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code) && d.span.start < d.span.end),
            "{call} {:?}",
            r.diagnostics
        );
    }
}

#[test]
fn only_stated_orders_appear_in_dumps() {
    for (call, stated) in [
        ("assembly(a,b)", false),
        ("assembly(a,steps:[way(b,(3mm,2mm,1mm))])", true),
    ] {
        let r = compile(&program(call));
        let dump = format!("{:?}", r.design.expect("design"));
        assert_eq!(dump.contains("stated_orders"), stated);
        if stated {
            assert!(dump.contains("[3.0, 2.0, 1.0]"));
        }
    }
}

#[test]
fn missing_spring_or_separate_links_are_rejected() {
    for s in [
        include_str!("../../datum-cli/tests/fixtures/spring_two_poses.datum").replace(
            "base, lid, rod1, rod2, gauge, tab",
            "base, steps:[lid, rod1, rod2, gauge, tab]",
        ),
        include_str!("../../../examples/stand_in_chain.datum").replace(
            "track, post, a0, b1, a2, b3, a4, b5, a6, b7",
            "track, steps:[post, a0, b1, a2, b3, a4, b5, a6, b7]",
        ),
    ] {
        let r = compile(&s);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0616")),
            "{:?}",
            r.diagnostics
        );
    }
}

#[test]
fn no_geometry_never_certifies_an_order() {
    use datum_core::{assembly, geom::StubBackend, insertion};
    let d=compile("fn main(){ process fdm; let a=box(2mm,2mm,2mm); let b=move(box(2mm,2mm,2mm),0mm,0mm,4mm);emit assembly(a,steps:[way(b,(1mm,0mm,0mm))]);}").design.expect("design");
    let g = assembly::build_graph(&d);
    let s = assembly::solve(&d, &g);
    let order = insertion::solve_order(&d, &g, &s, &mut StubBackend::new());
    assert!(order.is_indeterminate(), "{order:?}");
}

#[test]
fn a_spring_site_is_a_step_but_not_a_body() {
    let src = include_str!("../../../examples/compression_spring.datum");
    let old = compile(src).design.expect("design");
    let r = compile(&src.replace("assembly(base, cap)", "assembly(base, steps: [bias, cap])"));
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    let new = r.design.expect("design");
    assert_eq!(old.member_names, new.member_names);
    assert_eq!(old.shapes.len(), new.shapes.len());
    assert_eq!(old.spring_sites.len(), new.spring_sites.len());
}

#[test]
fn spring_entries_need_a_unique_site_and_a_closer() {
    let source = include_str!("../../../examples/compression_spring.datum");
    for (steps, code, name) in [
        ("cap", "E0616", "bias"),
        ("cap, bias", "E0616", "spring #0"),
        ("bias, bias, cap", "E0614", "spring #0"),
        ("way(bias,(0mm,0mm,1mm)), cap", "E0611", ""),
    ] {
        let r = compile(&source.replace(
            "assembly(base, cap)",
            &format!("assembly(base, steps: [{steps}])"),
        ));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code) && d.message.contains(name)),
            "{steps}: {:?}",
            r.diagnostics
        );
    }
}

#[test]
fn the_ride_links_are_one_step() {
    let src = include_str!("../../../examples/stand_in_chain.datum");
    let links = "a0, b1, a2, b3, a4, b5, a6, b7";
    let args = format!("assembly(track, post, {links})");
    let stated = src.replace(&args, &format!("assembly(track, steps: [post, [{links}]])"));
    let old = compile(src).design.expect("design");
    let r = compile(&stated);
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    let new = r.design.expect("design");
    assert_eq!(old.member_names, new.member_names);
    assert_eq!(old.parts.len(), new.parts.len());
    let bound = src
        .replace(&args, "assembly(track, steps: [post, links])")
        .replace(
            "let chain =",
            &format!("let links = [{links}]; let chain ="),
        );
    let r = compile(&bound);
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    let design = r.design.expect("design");
    let g = datum_core::assembly::build_graph_for(&design, r.emits[0].shape.expect("shape"));
    let names = datum_core::assembly::member_display_names(&design, &g);
    assert_eq!(&names[..3], ["track", "post", "links 1"]);
    for bad in [
        "post, [a0, b1], a2, b3, a4, b5, a6, b7",
        "post, [b1,a0,a2,b3,a4,b5,a6,b7]",
    ] {
        let r = compile(&src.replace(&args, &format!("assembly(track, steps: [{bad}])")));
        assert!(r.has_errors(), "{bad}");
    }
}

#[test]
fn unsupported_bench_installations_name_what_must_move() {
    let disc = |body: &str| {
        include_str!("../../../examples/disc_spring.datum")
            .replace("return assembly(base, lid);", body)
    };
    let loaded = disc(
        "let frame=move(box(44mm,30mm,2mm),-16mm,-15mm,-5mm);
        glue(provide(frame.s,Seat {d:1mm},origin),provide(base.foot,Seat {d:1mm},origin));
        let pack=assembly(base,steps:[bias,lid]);
        return assembly(frame,steps:[pack]);",
    );
    let bridge = disc(
        "let foot=move(box(44mm,30mm,2mm),-16mm,-15mm,-5mm);
        glue(provide(foot.s,Seat {d:1mm},origin),provide(base.foot,Seat {d:1mm},origin));
        let crown=move(box(44mm,30mm,2mm),-16mm,-15mm,3mm);
        glue(provide(lid.s,Seat {d:1mm},origin),provide(crown.foot,Seat {d:1mm},origin));
        let lower=assembly(base,foot);
        let upper=assembly(lid,crown);
        return assembly(lower,steps:[bias,upper]);",
    );
    let chain = include_str!("../../../examples/stand_in_chain.datum")
        .replace(
            "assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7)",
            "assembly(track,steps:[post,[a0,b1,a2,b3,a4,b5,a6,b7]])",
        )
        .replace(
            "emit chain;",
            "let frame=move(box(100mm,100mm,2mm),-50mm,-50mm,-30mm);
            let p=cylinder(1mm,1mm,datum_z());
            glue(provide(frame.t,Seat {d:1mm},p),provide(track.f,Seat {d:1mm},p));
            emit assembly(frame,steps:[chain]);",
        );
    let hinge = include_str!("../../../examples/printed_living_hinge.datum")
        .replace("assembly(base, lid)", "assembly(base, steps: [hinge, lid])");
    for (src, what) in [
        (loaded, "loaded spring #0"),
        (bridge, "spring #0 between groups"),
        (chain, "chain on the bench"),
        (hinge, "living-hinge print"),
    ] {
        let r = compile(&src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0616") && d.message.contains(what)),
            "{what}: {:?}",
            r.diagnostics
        );
    }
}
