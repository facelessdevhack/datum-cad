use datum_core::{
    assembly,
    insertion::{self, InsertionOrder},
    mounting, pipeline,
};
use datum_occt::OcctBackend;

fn check(source: &str) -> (InsertionOrder, String) {
    let r = pipeline::compile(source);
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    let design = r.design.expect("design");
    let graph = assembly::build_graph_for(&design, r.emits[0].shape.expect("shape"));
    let solved = assembly::solve(&design, &graph);
    let order = insertion::solve_order(&design, &graph, &solved, &mut OcctBackend::new());
    let lines = if order.is_ordered() {
        mounting::instructions(&design, &graph, &solved, &order).render()
    } else {
        order.detail.clone()
    };
    (order, lines)
}
fn boxes(call: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
    fn main() {{
        process fdm;
        let base = box(10mm,10mm,2mm);
        let post = move(box(2mm,2mm,2mm),4mm,4mm,2mm);
        let cap = move(box(10mm,10mm,2mm),0mm,0mm,4mm);
        let p = cylinder(1mm,1mm,datum_z());
        glue(provide(base.on, Seat {{ d: 1mm }}, p), provide(post.at, Seat {{ d: 1mm }}, p));
        glue(provide(post.on, Seat {{ d: 1mm }}, p), provide(cap.at, Seat {{ d: 1mm }}, p));
        emit {call};
    }}"
    )
}
#[test]
fn full_legs_from_outside() {
    let (ok, text) = check(&boxes(
        "assembly(base, steps:[post,way(cap,(2mm,0mm,0mm),(0mm,0mm,-3mm))])",
    ));
    assert!(ok.is_ordered(), "{text}");
    assert!(ok.rigid_paths.values().any(|p| p.poses.len() >= 3));
    let (bad, text) = check(&boxes(
        "assembly(base, steps:[post,way(cap,(0mm,0mm,12mm))])",
    ));
    assert!(!bad.is_ordered(), "{text}");
    let closed = "fn main() {
        process fdm;
        let shellbox = cut(box(30mm,30mm,30mm),move(box(20mm,20mm,20mm),5mm,5mm,5mm));
        let ball = move(sphere(2mm),15mm,15mm,15mm);
        emit assembly(shellbox,steps:[way(ball,(1mm,0mm,0mm))]);
    }";
    let (trapped, text) = check(closed);
    assert_eq!(
        trapped.outcome,
        insertion::OrderOutcome::StatedBlocked,
        "{text}"
    );
}

#[test]
fn stated_block_names_the_leg() {
    let (good, text) = check(&boxes("assembly(base, steps:[post,cap])"));
    assert!(good.is_ordered(), "{text}");
    let (bad, text) = check(&boxes(
        "assembly(base, steps:[cap,way(post,(0mm,0mm,-2mm))])",
    ));
    assert!(
        !bad.has_no_order() && !bad.is_ordered() && !bad.is_indeterminate(),
        "{text}"
    );
    for word in ["step 2", "post", "cap", "leg 1", "mm"] {
        assert!(text.contains(word), "{text}");
    }
}

#[test]
fn nested_same_base_has_both_paths() {
    let src = boxes("assembly(base, steps:[way(head,(0mm,0mm,-3mm))])").replace(
        "emit ",
        "let cartridge = assembly(post,steps:[cap]);
        let lug = move(box(1mm,1mm,1mm),7mm,4mm,2mm);
        let head = assembly(cartridge,steps:[way(lug,(-3mm,0mm,0mm))]);
        emit ",
    );
    let (order, text) = check(&src);
    assert!(order.is_ordered(), "{text}");
    assert_eq!(text.matches("as one unit").count(), 2, "{text}");
    let [outer, inner] = order.subassemblies.as_slice() else {
        panic!("{text}")
    };
    assert_eq!(outer.members.first(), inner.members.first());
    assert_eq!(inner.parent, Some(0));

    let src = src.replace(
        "assembly(cartridge,steps:[way(lug,(-3mm,0mm,0mm))])",
        "assembly(lug,steps:[way(cartridge,(0mm,5mm,0mm))])",
    );
    let (order, text) = check(&src);
    assert!(order.is_ordered(), "{text}");
    let [outer, inner] = order.subassemblies.as_slice() else {
        panic!("{text}")
    };
    let axis = |group: &insertion::Subassembly| {
        group
            .path
            .as_ref()
            .and_then(|p| p.poses.last())
            .expect("group path")
            .offset
    };
    assert!(axis(inner)[1] < 0. && axis(outer)[2] > 0., "{text}");
    assert_eq!(text.matches("as one unit").count(), 2, "{text}");
}

const BOLTS: &str = include_str!("../../datum-cli/tests/fixtures/stated/bolts.datum");

#[test]
fn washer_and_tool_before_the_lid() {
    let source = BOLTS.replace("base, plate, lid", "base, steps:[plate,lid]");
    let (order, text) = check(&source);
    assert!(order.is_ordered(), "{text}");
    assert_eq!(order.hardware.len(), 2, "{text}");
    assert!(order.hardware.iter().all(|h| h.after == 2), "{text}");
    let (bad, text) = check(&source.replace("M3, 12", "M3, 6"));
    assert!(!bad.is_ordered(), "{text}");
}

#[test]
fn both_order_policies() {
    use insertion::{OrderOutcome, OrderPolicy};
    let r = pipeline::compile(&boxes("assembly(base,post,cap)"));
    let mut design = r.design.expect("design");
    let graph = assembly::build_graph(&design);
    let solved = assembly::solve(&design, &graph);
    for (policy, want) in [
        (OrderPolicy::Find, OrderOutcome::Ordered),
        (OrderPolicy::Skip, OrderOutcome::NotChecked),
    ] {
        design.order_policy = Some(policy);
        let got = insertion::solve_order(&design, &graph, &solved, &mut OcctBackend::new());
        assert_eq!(got.outcome, want, "{}", got.detail);
    }
}

#[test]
fn boxes_agree_with_small_steps() {
    // All seats have Z axes. Width 4 and height 2 on integer coordinates:
    // any strictly positive overlap interval contains a half-mm sample.
    let mut random = 19837_u32;
    let mut next = || {
        random = random.wrapping_mul(1664525).wrapping_add(1013904223);
        random >> 16
    };
    let mut rejected = 0;
    for _ in 0..6 {
        let mut src=String::from("struct Seat { d: Length } fn main() {process fdm; let seat = cylinder(1mm,1mm,datum_z());");
        let bodies: Vec<[i32; 3]> = (0..5)
            .map(|i| [(next() % 5) as i32, (next() % 4) as i32, 3 * i])
            .collect();
        for (i, [x, y, z]) in bodies.iter().enumerate() {
            src.push_str(&format!(
                "let p{i}=move(box(4mm,4mm,2mm),{x}mm,{y}mm,{z}mm);"
            ));
            if i > 0 {
                src.push_str(&format!("glue(provide(p0.h{i},Seat {{d:1mm}},seat),provide(p{i}.on,Seat {{d:1mm}},seat));"));
            }
        }
        let source = |order: &[usize], stated: bool| {
            let names = order
                .iter()
                .skip(1)
                .map(|i| format!("p{i}"))
                .collect::<Vec<_>>()
                .join(",");
            let names = if stated {
                format!("steps:[{names}]")
            } else {
                names
            };
            format!("{src} emit assembly(p0,{names});}}")
        };
        let mut permutation = [0, 1, 2, 3, 4];
        let (found, text) = check(&source(&permutation, false));
        assert!(found.is_ordered(), "{text}");
        let (replayed, text) = check(&source(&found.order, true));
        assert!(replayed.is_ordered(), "{text}");
        for _ in 0..3 {
            for i in (2..5).rev() {
                permutation.swap(i, 1 + next() as usize % i);
            }
            let clear = permutation.iter().enumerate().skip(1).all(|(at, &m)| {
                let [x, y, z] = bodies[m];
                [-1, 1].into_iter().any(|sign| {
                    (1..=32).all(|step| {
                        let here = z * 2 + sign * step;
                        permutation[..at].iter().all(|&o| {
                            let [a, b, c] = bodies[o];
                            (a - x).abs() >= 4 || (b - y).abs() >= 4 || (2 * c - here).abs() >= 4
                        })
                    })
                })
            });
            rejected += usize::from(!clear);
            let (got, text) = check(&source(&permutation, true));
            assert_eq!(got.is_ordered(), clear, "{permutation:?} {bodies:?} {text}");
            assert!(!got.is_indeterminate(), "{text}");
        }
    }
    assert!(rejected > 0);
}

#[test]
fn only_the_bench_reaches_the_inner_bolts() {
    let source=BOLTS.replace("emit assembly(base, plate, lid);",
        "let inner=assembly(base, steps:[plate]); emit assembly(lid,steps:[way(inner,(0mm,0mm,10mm))]);");
    let (ok, text) = check(&source);
    assert!(ok.is_ordered(), "{text}");
    assert!(ok.hardware.iter().all(|h| h.bench), "{text}");
    let (bad, text) = check(&BOLTS.replace("base, plate, lid", "lid,steps:[base,plate]"));
    assert!(!bad.is_ordered(), "{text}");
}

fn twin_lid() -> String {
    include_str!("../../datum-cli/tests/fixtures/twin_lid.datum")
        .replace("spring(provide(base", "let left = spring(provide(base")
        .replace("spring(provide(stand", "let right = spring(provide(stand")
        .replace(
            "base, stand, lid, keeper1, keeper2, clamp);",
            "base, steps: [stand, right, left, lid, keeper1, keeper2, clamp]);",
        )
}

#[test]
fn the_first_seat_cannot_be_pushed_back_out() {
    // Removing the ledge below z=0 leaves the stand free to drop until the clamp arrives.
    let src = twin_lid().replace(
        "let base = fuse(base, move(box(62mm, 40mm, 2mm), 0mm, -10mm, -2mm));",
        "",
    );
    let (order, text) = check(&src);
    assert!(
        order.is_indeterminate() && text.contains("first seat") && text.contains("stand"),
        "{text}"
    );
}

#[test]
fn the_search_does_not_ask_for_the_first_seats_support() {
    let src = include_str!("../../datum-cli/tests/fixtures/twin_lid.datum").replace(
        "let base = fuse(base, move(box(62mm, 40mm, 2mm), 0mm, -10mm, -2mm));",
        "",
    );
    let (order, text) = check(&src);
    assert!(order.is_ordered(), "{text}");
}

#[test]
fn stated_twin_lid_is_released_once_after_the_clamp() {
    let (order, text) = check(&twin_lid());
    assert!(order.is_ordered(), "{text}");
    assert_eq!(
        text.matches("HOLD `lid` there until `clamp` is in (step 8)")
            .count(),
        2,
        "{text}"
    );
    assert!(
        text.contains("3. Seat spring #1 on `stand`")
            && text.contains("4. Seat spring #0 on `base`"),
        "{text}"
    );
    assert!(!text.contains("nothing holds it until"), "{text}");
    assert_eq!(text.matches("Release the hold on").count(), 1, "{text}");
    assert!(
        text.contains("9. Release the hold on `lid`: with `clamp` in"),
        "{text}"
    );
}

#[test]
fn relaxed_spring_entry_names_the_step_and_obstacle() {
    // The lip at z=49 is above the relaxed coil (4 + 38 = 42 mm).
    // Only the sliding coil meets it. The lid has a notch under the lip.
    let src = include_str!("../../../examples/compression_spring.datum")
        .replace(
            "post, pin);",
            "post, pin, move(box(2mm,8mm,50mm),0mm,8mm,3mm), move(box(5mm,8mm,4mm),1mm,8mm,49mm));",
        )
        .replace(
            "let cap = cut(box(48mm, 24mm, 4mm), hole);",
            "let cap = cut(cut(box(48mm,24mm,4mm),hole),move(box(8mm,10mm,6mm),-1mm,7mm,-1mm));",
        )
        .replace("assembly(base, cap)", "assembly(base, steps: [bias, cap])");
    let (order, text) = check(&src);
    assert_eq!(
        order.outcome,
        insertion::OrderOutcome::StatedBlocked,
        "{text}"
    );
    for expected in ["step 1", "spring #0", "base", "relaxed spring entry"] {
        assert!(text.contains(expected), "{text}");
    }
}

fn covered_chain(entries: &str) -> String {
    // At z=30 the cover is above the closed chain. Its post stands
    // outside the stadium, on the corner of the track plate.
    include_str!("../../../examples/stand_in_chain.datum").replace(
        "let chain = assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7);",
        &format!("let links = [a0, b1, a2, b3, a4, b5, a6, b7];
    let floor = -(4mm + j.receiver_bottom) - 4.5mm;
    let foot = move(box(4mm, 4mm, 30mm - floor), 54mm, 40mm, floor);
    let cover = fuse(foot, move(box(120mm,90mm,2mm),-60mm,-45mm,30mm));
    let seat = move(cylinder(1mm,1mm,datum_z()),56mm,42mm,floor);
    glue(provide(track.top, Seat {{ d: 1mm }}, seat), provide(cover.mount, Seat {{ d: 1mm }}, seat));
    let chain = assembly(track, steps: [post, {entries}]);"))
}

#[test]
fn chain_before_cover() {
    let (order, text) = check(&covered_chain("links, cover"));
    assert!(order.is_ordered(), "{text}");
    assert!(
        text.find("Snap the 8 links").expect("snap")
            < text.find("that closes the chain").expect("close")
    );
    assert!(
        text.find("that closes the chain").expect("close")
            < text.find("Bond `cover`").expect("cover"),
        "{text}"
    );
}

#[test]
fn cover_before_chain() {
    let (order, text) = check(&covered_chain("cover, links"));
    assert_eq!(
        order.outcome,
        insertion::OrderOutcome::StatedBlocked,
        "{text}"
    );
    for expected in ["step 3", "chain", "cover"] {
        assert!(text.contains(expected), "{text}");
    }
}

#[test]
fn a_later_way_must_clear_the_finished_chain() {
    // At the middle of the stadium the tab can stand between the two runs,
    // but its approach from -Y must cross the lower one.
    let src = covered_chain("links, way(cover, (0mm, 10mm, 0mm))")
        .replace(
            "let foot = move(box(4mm, 4mm, 30mm - floor), 54mm, 40mm, floor);",
            "let foot = move(box(4mm,4mm,10mm - floor), -2mm,-2mm,floor);",
        )
        .replace(
            "fuse(foot, move(box(120mm,90mm,2mm),-60mm,-45mm,30mm))",
            "foot",
        )
        .replace("56mm,42mm,floor", "0mm,0mm,floor");
    let (order, text) = check(&src);
    assert_eq!(
        order.outcome,
        insertion::OrderOutcome::StatedBlocked,
        "{text}"
    );
    assert!(
        text.contains("step 3") && text.contains("cover") && text.contains("links"),
        "{text}"
    );
}

fn paste_found(source: &str, members: &str, includes: &str) {
    let r = pipeline::compile(source);
    let design = r.design.expect("design");
    let graph = assembly::build_graph_for(&design, r.emits[0].shape.expect("shape"));
    let solved = assembly::solve(&design, &graph);
    let found = insertion::solve_order(&design, &graph, &solved, &mut OcctBackend::new());
    assert!(found.is_ordered(), "{}", found.detail);
    let map = datum_core::diag::SourceMap::single("machine.datum", source);
    let line = mounting::suggested_steps(&design, &graph, &found, &map).expect("steps");
    assert!(
        line.starts_with("steps: [") && line.contains(includes),
        "{line}"
    );
    let stated = source.replace(&format!(", {members});"), &format!(", {line});"));
    assert_ne!(source, stated);
    let (checked, text) = check(&stated);
    assert!(checked.is_ordered(), "{line}: {text}");
    let plain = mounting::instructions(&design, &graph, &solved, &found).render();
    assert_eq!(text, plain, "{line}");
}

#[test]
fn paste_compression() {
    paste_found(
        include_str!("../../../examples/compression_spring.datum"),
        "cap",
        "bias, cap",
    );
}

#[test]
fn paste_plunger() {
    paste_found(
        include_str!("../../../examples/spring_plunger.datum"),
        "moving, cap",
        "bias, moving",
    );
}

#[test]
fn paste_torsion() {
    paste_found(
        include_str!("../../../examples/torsion_spring.datum"),
        "flap, roof_a, floor_b, cap, stop, cheek_a",
        "bias, flap",
    );
}

#[test]
fn paste_chain() {
    paste_found(
        include_str!("../../../examples/stand_in_chain.datum"),
        "post, a0, b1, a2, b3, a4, b5, a6, b7",
        "[a0, b1, a2, b3, a4, b5, a6, b7]",
    );
}

// The plate can rise 12 mm under the roof, far enough to pass the lip, then move sideways.
const UNDER_ROOF: &str = r#"struct Seat { d:Length }
fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 30deg, keyed);
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);
    cup.material = pla;
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    let roof = move(box(60mm,40mm,2mm), -20mm, -20mm, 4mm + j.receiver_bottom + j.mover_top + 3mm + 12mm);
    let p=cylinder(1mm,1mm,datum_z());
    glue(provide(cup.s,Seat { d:1mm },p),provide(roof.s,Seat { d:1mm },p));
    emit assembly(cup,steps:[roof,way(hanger,(40mm,0mm,0mm))]);
}"#;

#[test]
fn the_keyed_ball_turns_then_clears_the_lip() {
    let (order, text) = check(UNDER_ROOF);
    assert!(order.is_ordered(), "{text}");
    assert!(text.contains("90.000000°"), "{text}");
}

#[test]
fn the_snap_exits_sideways_after_the_lip() {
    let (order, text) = check(&UNDER_ROOF.replace("30deg, keyed", "360deg, snap, pla"));
    assert!(order.is_ordered(), "{text}");
}

#[test]
fn the_chain_list_cannot_repeat_a_computed_spread() {
    let source = include_str!("../../../examples/stand_in_chain.datum").replace(
        "assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7)",
        "assembly(track, post, ..[a0, b1, a2, b3, a4, b5, a6, b7])",
    );
    let r = pipeline::compile(&source);
    let design = r.design.expect("design");
    let graph = assembly::build_graph_for(&design, r.emits[0].shape.expect("shape"));
    let solved = assembly::solve(&design, &graph);
    let order = insertion::solve_order(&design, &graph, &solved, &mut OcctBackend::new());
    let map = datum_core::diag::SourceMap::single("machine.datum", source);
    let line = mounting::suggested_steps(&design, &graph, &order, &map).expect("explanation");
    assert!(
        line.starts_with("steps: cannot express") && line.contains("computed list"),
        "{line}"
    );
}

#[test]
fn closing_the_chain_needs_the_idler_in_place() {
    let src = include_str!("../../../examples/stand_in_chain.datum").replace(
        "assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7)",
        "assembly(track, steps: [[a0, b1, a2, b3, a4, b5, a6, b7], post])",
    );
    let (order, text) = check(&src);
    assert!(
        !order.is_ordered()
            && text.contains("tensioner")
            && text.contains("post")
            && text.contains("before"),
        "{text}"
    );
}

#[test]
fn the_bolt_cannot_hide_a_second_hold() {
    // A is pressed until its keeper arrives. B is pressed before either M3 bolt is in.
    let src = include_str!("../../datum-cli/tests/fixtures/stated/two_holds.datum");
    let (bad, text) = check(src);
    assert!(
        bad.is_indeterminate() && text.contains("held at once"),
        "{text}"
    );
    let (good, text) = check(&src.replace("lid_a,b,lid_b,keeper", "lid_a,keeper,b,lid_b"));
    assert!(good.is_ordered(), "{text}");
}

#[test]
fn the_lower_disc_goes_in_before_the_upper_coil() {
    // At x=10..12 the spring footprints overlap. The lower disc is only
    // 1.75 mm tall at rest. The second seat begins at z=10, its ledge at x=13.
    let src = include_str!("../../datum-cli/tests/fixtures/stated/stepped_springs.datum");
    let (good, text) = check(src);
    assert!(good.is_ordered(), "{text}");
    assert!(
        text.find("Seat spring #1").expect("disc") < text.find("Seat spring #0").expect("coil")
    );
    let (bad, text) = check(&src.replace("[lower,upper,lid]", "[upper,lower,lid]"));
    assert!(
        bad.is_indeterminate() && text.contains("meets spring #0"),
        "{text}"
    );
}

#[test]
fn threading_leaves_out_the_later_wheel_knob() {
    let source = include_str!("../../../examples/stand_in_chain.datum")
        .replace(
            "    let path = track_path(l, r);",
            "    let roll = move(cylinder(10mm, 4mm, datum_z()), -l / 2, 0mm, 16mm);
    let knob = move(box(4mm,4mm,3mm), -l / 2 - 2mm,-2mm,20mm);
    let marker = box(1mm,1mm,1mm);
    glue(provide(track.bearing,Seat {d:1mm},marker),provide(roll.hub,Seat {d:1mm},marker));
    glue(provide(roll.end,Seat {d:1mm},marker),provide(knob.hub,Seat {d:1mm},marker));
    let path = track_path(l, r);",
        )
        .replace(
            "0mm, slide);",
            "0mm, slide, [wheel(roll, (-l / 2, 0mm, 0mm), (0, 0, 1), r)], thread_from(200mm));",
        )
        .replace(
            "assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7)",
            "assembly(track, steps: [post,roll,[a0,b1,a2,b3,a4,b5,a6,b7],knob])",
        );
    let (order, text) = check(&source);
    assert!(order.is_ordered(), "{text}");
    assert!(
        text.find("that closes the chain").expect("closure")
            < text.find("Bond `knob`").expect("knob"),
        "{text}"
    );
}

#[test]
fn a_link_hood_goes_on_after_the_snaps() {
    let source = include_str!("../../../examples/stand_in_chain.datum")
        .replace(
            "    let path = track_path(l, r);",
            "    let over = 4mm + j.receiver_bottom + j.mover_top + 4.5mm;
    let foot = move(box(8mm, 13mm, 3mm), 9mm, -9mm, -3mm);
    let column = move(box(8mm, 4mm, over + 6mm), 9mm, -9mm, -3mm);
    let plate = move(box(23mm, 13mm, 3mm), 9mm, -9mm, over);
    let hood = fuse(foot,column,plate);
    let pin = move(rotate(cylinder(1mm,1mm,datum_z()),0,1,0,90deg),10mm,0mm,0mm);
    glue(provide(a4.pin,Seat {d:1mm},pin),provide(hood.pin,Seat {d:1mm},pin));
    let path = track_path(l, r);",
        )
        .replace(
            "assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7)",
            "assembly(track, steps: [post,[a0,b1,a2,b3,a4,b5,a6,b7,hood]])",
        );
    let (order, text) = check(&source);
    assert!(order.is_ordered(), "{text}");
    assert!(
        text.find("Snap the 8 links").expect("snap") < text.find("Bond `hood`").expect("hood")
            && text.find("Bond `hood`").expect("hood")
                < text.find("Lay the open chain").expect("lower"),
        "{text}"
    );
}
