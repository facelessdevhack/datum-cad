use datum_core::pipeline::compile;

const SOURCE: &str = r#"
struct Fit { d: Length }
struct Support { joint: JointRef, motion: MotionRef }
fn keep(j: JointRef) -> JointRef { return j; }
fn take(m: MotionRef) -> MotionRef { return m; }
fn main() {
    process fdm;
    let base = box(5mm, 6mm, 1mm);
    let top = move(box(6mm, 5mm, 1mm), 0mm, 0mm, 1mm);
    let mark = cylinder(1mm, 1mm, datum_z());
    let a = provide(base.upper, Fit { d: 1mm }, mark);
    let b = provide(top.lower, Fit { d: 2mm }, cylinder(2mm, 1mm, datum_z()));
    let j: JointRef = keep(CALL);
    let list: [JointRef] = [j];
    let h = Support { joint: list[0], motion: MOTION };
    let ms: [MotionRef] = [h.motion, take(h.joint.FIELD)];
    EXTRA
    emit assembly(base, top);
}
"#;

fn source(call: &str, motion: &str, field: &str, extra: &str) -> String {
    SOURCE
        .replace("CALL", call)
        .replace("MOTION", motion)
        .replace("FIELD", field)
        .replace("EXTRA", extra)
}

#[test]
fn joint_and_motion_values_keep_one_joint() {
    for (call, motion, field, extra) in [
        ("pivot(a,b)", "take(j)", "turn_z", "let m: MotionRef = j;"),
        ("slide(a,b,0mm,3mm)", "j", "slide_z", ""),
        ("rail(a,b,0mm,3mm)", "j.slide_z", "slide_z", ""),
        (
            "rest(a,b)",
            "j.turn_z",
            "slide_x",
            "let y: MotionRef = j.slide_y;",
        ),
    ] {
        let r = compile(&source(call, motion, field, extra));
        assert!(r.accepted(), "{call}: {:?}", r.diagnostics);
        assert_eq!(r.design.expect("design").mech_joints.len(), 1);
    }
}

#[test]
fn path_travel_is_a_motion() {
    let code = source("rail_along(base,b,path,0mm,5mm)", "j", "slide_z", "")
        .replace("let b = ", "let path = point_path([(0mm,0mm,0mm),(0mm,0mm,5mm),(0mm,0mm,10mm)], (0,1,0)); let b = ")
        .replace("cylinder(2mm, 1mm, datum_z())", "on_path(mark,path,0mm)");
    let r = compile(&code);
    assert!(r.accepted(), "{:?}", r.diagnostics);
}

#[test]
fn absent_or_ambiguous_motion_lists_the_choices() {
    for (call, motion, choices) in [
        ("pivot(a,b)", "j.slide_y", &["turn_z"][..]),
        ("slide(a,b,0mm,3mm)", "j.turn_z", &["slide_z"][..]),
        ("rail(a,b,0mm,3mm)", "j.missing", &["slide_z"][..]),
        (
            "rest(a,b)",
            "take(j)",
            &["slide_x", "slide_y", "turn_z"][..],
        ),
        ("rest(a,b)", "j", &["slide_x", "slide_y", "turn_z"][..]),
    ] {
        let r = compile(&source(call, motion, choices[0], ""));
        assert!(!r.accepted());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0625")
                    && choices.iter().all(|m| d.message.contains(m))),
            "{motion}: {:?}",
            r.diagnostics
        );
    }
}
