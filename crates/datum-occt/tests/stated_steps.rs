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
