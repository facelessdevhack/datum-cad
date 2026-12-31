//! Moving parts by hand, with the real 3D view and a server that answers when the test says so.

use std::collections::BTreeMap;

use datum_view_proto::*;
use egui::{CursorIcon, Event, Key, Modifiers, PointerButton, Pos2, Vec2};
use egui_kittest::kittest::{NodeT, Queryable};

use super::demo;
use super::fakes::done;
use super::parameters::params;
use super::pointing::Rig;
use crate::app::geo::V;
use crate::app::moving::Moving;

/// A point on the plate of the head, seen from above, and one beside the model.
const PLATE: V = [60.0, 20.0, 72.0];
const BESIDE: V = [150.0, 40.0, 72.0];
const WRIST: &str = "the joint between `leg` and `wrist` of `robot`";

struct Parts {
    rig: u32,
    head: u32,
    legs: [u32; 2],
    screw: u32,
}

fn parts(s: &Scene) -> Parts {
    Parts {
        rig: demo::node(s, "kopf_assembly", 0),
        head: demo::node(s, "2101_kopf", 0),
        legs: [0, 1].map(|n| demo::node(s, "2102_leg", n)),
        screw: demo::node(s, "M6x20_ISO4762", 0),
    }
}

fn machine_scene(generation: u64) -> Scene {
    let mut s = demo::scene(generation);
    let p = parts(&s);
    let mounted = [p.head, p.legs[0], p.legs[1], p.screw];
    s.assemblies = vec![Assembly {
        node: p.rig,
        // Each onto the first, as a base: only that they are an assembly counts here.
        ways: mounted
            .iter()
            .map(|&node| Way {
                node,
                onto: (node != p.head).then_some(p.head),
                out: (node != p.head).then_some([0.0, 0.0, 1.0]),
                ..Way::default()
            })
            .collect(),
        groups: vec![],
        references: vec![],
    }];
    s
}

/// The head moves with the parameter `width` and one with the joint of the wrist.
fn movable(s: &Scene) -> Movable {
    let p = parts(s);
    let row = |of, unit: &str, range| MachineRow {
        of,
        unit: unit.into(),
        value: 0.0,
        range,
        drawn: false,
        source: None,
    };
    let part = |node, moves| PartMoves { node, moves };
    let mut parts = vec![
        part(p.head, Moves::With { rows: vec![0, 1] }),
        part(p.legs[0], Moves::Fixed),
        part(p.legs[1], Moves::Fixed),
        part(p.screw, Moves::SetDown),
    ];
    parts.sort_by_key(|p| p.node);
    Movable {
        machines: vec![Machine {
            assembly: p.rig,
            home: vec![vec![0.0]],
            rows: vec![
                row(
                    RowOf::Parameter {
                        name: "width".into(),
                    },
                    "mm",
                    Some([0.0, 9.28]),
                ),
                row(RowOf::Joint { name: WRIST.into() }, "deg", None),
            ],
            parts,
            joints: vec![],
            glide: vec![],
        }],
    }
}

/// The head is `by` further along X, with `width` at the same number.
fn stand(s: &Scene, by: f64, end: StandEnd, left: f64) -> Stand {
    Stand {
        at: vec![vec![by]],
        moved: vec![Moved {
            node: parts(s).head,
            pose: Pose::shifted([by, 0.0, 0.0]),
        }],
        squeezed: vec![],
        pale: vec![],
        turns: vec![],
        values: vec![by, 0.0],
        left,
        end,
    }
}

fn reached(s: &Scene, by: f64) -> Answer {
    Answer::Stand(stand(s, by, StandEnd::Reached, 0.0))
}

fn numbers(s: &Scene, by: f64) -> Answer {
    let width = Some(format!("{by}mm"));
    settled(s, by, width, Some(JointPin::Released))
}

/// The head is where the scene has it again: `width` gets the value the scene was built with, and
/// the joint what the source says.
fn brought_back(s: &Scene) -> Answer {
    settled(s, 0.0, Some("120mm".into()), None)
}

fn settled(s: &Scene, by: f64, width: Option<String>, wrist: Option<JointPin>) -> Answer {
    let mut stands = stand(s, by, StandEnd::Reached, 0.0);
    stands.moved.retain(|m| !m.pose.is_still());
    Answer::Settled(Settled::Numbers {
        pins: BTreeMap::from([("width".to_owned(), width)]),
        joints: BTreeMap::from([(WRIST.to_owned(), wrist)]),
        still: BTreeMap::new(),
        stands: Box::new(stands),
        other_side: false,
    })
}

/// Everything the page asked about moving parts.
fn asked(rig: &Rig) -> Vec<(u64, Query)> {
    let server = rig.server.get();
    let of = |m: &ClientMsg| match m {
        ClientMsg::Query { request, query, .. } => Some((*request, query.clone())),
        _ => None,
    };
    let moving = |q: &Query| {
        matches!(
            q,
            Query::Movable
                | Query::Pull(_)
                | Query::OtherWay(_)
                | Query::Move(_)
                | Query::Settle(_)
        )
    };
    let all = server.heard.iter().filter_map(of);
    all.filter(|(_, q)| moving(q)).collect()
}

/// What each was, in a word.
fn kinds(rig: &Rig) -> Vec<&'static str> {
    let kind = |q: &Query| match q {
        Query::Movable => "movable",
        Query::Pull(_) => "pull",
        Query::OtherWay(_) => "other",
        Query::Move(_) => "move",
        Query::Settle(_) => "settle",
        _ => "",
    };
    asked(rig).iter().map(|(_, q)| kind(q)).collect()
}

fn last(rig: &Rig) -> (u64, Query) {
    asked(rig).pop().expect("a question")
}

fn pulled(rig: &Rig) -> Pull {
    match last(rig).1 {
        Query::Pull(p) | Query::OtherWay(p) => p,
        q => panic!("not a pull: {q:?}"),
    }
}

/// Answer the question that was asked last.
fn answer(rig: &mut Rig, result: Result<Answer, QueryError>) {
    let request = last(rig).0;
    answer_to(rig, request, result);
}

fn answer_to(rig: &mut Rig, request: u64, result: Result<Answer, QueryError>) {
    rig.server.get().say(ServerMsg::Answer { request, result });
    rig.settle();
}

type Change = (BTreeMap<String, String>, bool, BTreeMap<String, JointEdit>);

fn changes(rig: &Rig) -> Vec<Change> {
    let server = rig.server.get();
    let of = |m: &ClientMsg| match m {
        ClientMsg::SetParams {
            pins, live, joints, ..
        } => Some((pins.clone(), *live, joints.clone())),
        _ => None,
    };
    server.heard.iter().filter_map(of).collect()
}

/// The rows of the panel, none of them marked red: then nothing would be built.
fn rows() -> Params {
    let mut p = params();
    p.rows.iter_mut().for_each(|r| r.error = None);
    p
}

/// The page with a machine, seen from above; the server has not said yet what moves.
fn unready() -> Rig {
    let mut rig = Rig::new(machine_scene(12));
    rig.server.get().set_params(rows());
    rig.look(NamedView::Top);
    rig.settle();
    rig
}

/// The same, ready to take hold of the head.
fn ready() -> Rig {
    let mut rig = unready();
    let s = machine_scene(12);
    answer(&mut rig, Ok(Answer::Movable(movable(&s))));
    rig
}

fn hover(rig: &mut Rig, at: Pos2) {
    rig.h.input_mut().events.push(Event::PointerMoved(at));
    rig.settle();
}

fn button(rig: &mut Rig, at: Pos2, button: PointerButton, pressed: bool, keys: Modifiers) {
    rig.h.input_mut().events.push(Event::PointerButton {
        pos: at,
        button,
        pressed,
        modifiers: keys,
    });
    rig.settle();
}

fn press(rig: &mut Rig, at: Pos2) {
    hover(rig, at);
    button(rig, at, PointerButton::Primary, true, Modifiers::NONE);
}

fn let_go(rig: &mut Rig, at: Pos2) {
    button(rig, at, PointerButton::Primary, false, Modifiers::NONE);
}

/// A press and release soon enough to be a click.
fn click(rig: &mut Rig, at: Pos2) {
    hover(rig, at);
    for pressed in [true, false] {
        rig.h.input_mut().events.push(Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        rig.h.step();
    }
    rig.settle();
}

/// Take hold of the head and move the pointer by `by`; where it is then.
fn drag(rig: &mut Rig, by: Vec2) -> Pos2 {
    let from = rig.screen(PLATE);
    press(rig, from);
    hover(rig, from + by);
    from + by
}

fn displaced(rig: &Rig) -> bool {
    rig.app().view.displaced_in_view()
}

fn cursor(rig: &Rig) -> CursorIcon {
    rig.h.output().platform_output.cursor_icon
}

fn selected(rig: &Rig) -> Vec<u32> {
    rig.app().selection.picks.iter().map(|p| p.node).collect()
}

fn note(rig: &Rig) -> Option<String> {
    rig.app().look.held_note.clone()
}

/// The server has heard the change and builds it.
fn building(rig: &mut Rig) {
    let mut server = rig.server.get();
    let p = server.params.clone().expect("rows");
    server.set_params(p);
    server.tuning();
}

fn built(rig: &mut Rig) {
    let generation = rig.server.get().build.generation;
    rig.server.get().rebuilt(machine_scene(generation));
    rig.settle();
}

fn shown(rig: &Rig) -> u64 {
    rig.app().scene.as_ref().expect("a scene").generation
}

#[test]
fn what_can_be_moved_is_asked_once_and_there_is_no_hand_before_the_answer() {
    let mut rig = unready();
    assert_eq!(kinds(&rig), ["movable"]);
    let at = rig.screen(PLATE);
    hover(&mut rig, at);
    assert_ne!(cursor(&rig), CursorIcon::Grab);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    assert_eq!(kinds(&rig), ["movable"], "a drag does nothing yet");
    let_go(&mut rig, at);
    let s = machine_scene(12);
    answer(&mut rig, Ok(Answer::Movable(movable(&s))));
    rig.h.get_by_label("Drag a part");
    hover(&mut rig, at);
    assert_eq!(cursor(&rig), CursorIcon::Grab);
    let head = parts(&s).head;
    assert_eq!(
        rig.app().look.hovered,
        Some(crate::viewport::Marked::Node(head)),
        "the whole part lights up"
    );
    let beside = rig.screen(BESIDE);
    hover(&mut rig, beside);
    assert_ne!(cursor(&rig), CursorIcon::Grab);
}

#[test]
fn a_part_is_pulled_one_question_at_a_time_and_built_when_let_go() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    assert_eq!(cursor(&rig), CursorIcon::Grabbing);
    let first = pulled(&rig);
    assert_eq!(first.node, parts(&s).head);
    assert_eq!(first.from, vec![vec![0.0]]);
    assert!((first.point[2] - 72.0).abs() < 1e-6, "{:?}", first.point);
    assert!((first.point[0] - 60.0).abs() < 1.0, "as the scene has it");
    assert!(first.sight.pixel > 0.0);
    hover(&mut rig, to + Vec2::new(30.0, 0.0));
    assert_eq!(kinds(&rig), ["movable", "pull"], "never two at once");

    answer(&mut rig, Ok(reached(&s, 4.64)));
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
    let second = pulled(&rig);
    assert_eq!(second.from, vec![vec![4.64]]);
    assert_eq!(second.point, first.point);
    assert_ne!(second.sight, first.sight);
    assert!(displaced(&rig));
    assert_eq!(note(&rig).as_deref(), Some("width 4.64 mm"));

    answer(&mut rig, Ok(reached(&s, 6.0)));
    assert_eq!(kinds(&rig).len(), 3, "the pointer rests: nothing to ask");
    let_go(&mut rig, to + Vec2::new(30.0, 0.0));
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.at, vec![vec![6.0]]);
    assert_eq!(settle.from, vec![vec![0.0]], "where the drag began");
    assert_eq!(settle.drag, second.drag);
    assert!(changes(&rig).is_empty());

    answer(&mut rig, Ok(numbers(&s, 6.0)));
    let sent = changes(&rig);
    assert_eq!(sent.len(), 1);
    let (pins, live, joints) = &sent[0];
    assert_eq!(pins["width"], "6mm");
    assert!(!live);
    let edit = JointEdit {
        to: Some(JointPin::Released),
        built: 12,
        still: None,
    };
    assert_eq!(joints[WRIST], edit);
    assert!(displaced(&rig), "the pose stays until the build is there");

    building(&mut rig);
    rig.settle();
    assert!(displaced(&rig));
    built(&mut rig);
    assert_eq!(shown(&rig), 13);
    assert!(!displaced(&rig));
}

#[test]
fn a_click_still_selects_also_with_a_shaky_hand() {
    let mut rig = ready();
    let at = rig.screen(PLATE);
    hover(&mut rig, at);
    for (pressed, to) in [(true, at), (false, at + Vec2::new(4.5, 0.0))] {
        rig.h.input_mut().events.push(Event::PointerMoved(to));
        rig.h.input_mut().events.push(Event::PointerButton {
            pos: to,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        rig.h.step();
    }
    rig.settle();
    assert_eq!(kinds(&rig), ["movable"]);
    assert_eq!(selected(&rig).len(), 1);
}

#[test]
fn a_drag_of_a_few_points_moves_and_does_not_select() {
    let mut rig = ready();
    let to = drag(&mut rig, Vec2::new(8.0, 0.0));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(reached(&machine_scene(12), 0.5)));
    assert_eq!(kinds(&rig), ["movable", "pull", "settle"]);
    assert!(selected(&rig).is_empty());
}

#[test]
fn esc_puts_it_back_and_what_comes_late_is_ignored() {
    let mut rig = ready();
    let s = machine_scene(12);
    // Something is selected, which Esc must not take away while a part is held.
    let at = rig.screen(PLATE);
    click(&mut rig, at);
    let before = selected(&rig);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    hover(&mut rig, to + Vec2::new(20.0, 0.0));
    let (late, _) = last(&rig);
    rig.key(Key::Escape);
    assert!(!displaced(&rig));
    assert_eq!(selected(&rig), before);
    assert_eq!(note(&rig), None);
    answer_to(&mut rig, late, Ok(reached(&s, 9.0)));
    assert!(!displaced(&rig), "of a drag that is over");
    hover(&mut rig, to + Vec2::new(50.0, 0.0));
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
}

#[test]
fn a_stop_names_the_end_and_a_resting_pointer_tries_another_way_once() {
    let mut rig = ready();
    let s = machine_scene(12);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    let by = vec![Limit {
        row: Some(0),
        name: "width".into(),
        value: 9.28,
        unit: "mm".into(),
        source: None,
    }];
    let stopped = stand(&s, 9.28, StandEnd::Stopped { by }, 5.0);
    answer(&mut rig, Ok(Answer::Stand(stopped)));
    assert_eq!(note(&rig).as_deref(), Some("end of its range: 9.28 mm"));
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable", "pull", "other"]);
    let way = vec![
        stand(&s, 3.0, StandEnd::Reached, 0.0),
        stand(&s, 7.0, StandEnd::Reached, 0.0),
    ];
    answer(&mut rig, Ok(Answer::OtherWay { way }));
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable", "pull", "other", "pull"]);
    assert_eq!(pulled(&rig).from, vec![vec![7.0]]);
}

#[test]
fn it_asks_on_while_underway_and_not_once_stopped_nearby() {
    let mut rig = ready();
    let s = machine_scene(12);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    let underway = stand(&s, 2.0, StandEnd::Underway, 3.0);
    answer(&mut rig, Ok(Answer::Stand(underway)));
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
    // Within a point of the screen: it is there for the eye, and no other way is looked for.
    let pixel = pulled(&rig).sight.pixel;
    let near = stand(&s, 3.0, StandEnd::Stopped { by: vec![] }, 0.5 * pixel);
    answer(&mut rig, Ok(Answer::Stand(near)));
    for _ in 0..4 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
    assert_eq!(
        note(&rig).as_deref(),
        Some("width 3.00 mm, cannot go further")
    );
}

#[test]
fn a_part_a_few_points_away_is_near_enough_to_try_another_way() {
    let mut rig = ready();
    let s = machine_scene(12);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    let pixel = pulled(&rig).sight.pixel;
    assert!(3.0 * pixel < 1.0, "well below a millimetre: {pixel}");
    let near = stand(&s, 3.0, StandEnd::Stopped { by: vec![] }, 3.0 * pixel);
    answer(&mut rig, Ok(Answer::Stand(near)));
    for _ in 0..30 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable", "pull", "other"]);
}

#[test]
fn a_scene_that_comes_during_a_drag_waits_for_its_end() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    rig.server.get().rebuilt(machine_scene(13));
    rig.settle();
    assert_eq!(shown(&rig), 12);
    assert!(!rig.says("receiving the model"), "it is here and waits");
    let (pull, _) = last(&rig);
    answer_to(&mut rig, pull, Ok(reached(&s, 4.0)));
    assert!(displaced(&rig));
    rig.key(Key::Escape);
    let_go(&mut rig, to);
    assert_eq!(shown(&rig), 13);
    assert!(!displaced(&rig));
}

/// `show it again` is said of a source that nobody has shown.
#[test]
fn a_source_that_changed_is_only_to_be_shown_again_if_it_was_not() {
    for newer in [false, true] {
        let mut rig = ready();
        let s = machine_scene(12);
        let to = drag(&mut rig, Vec2::new(40.0, 0.0));
        answer(&mut rig, Ok(reached(&s, 4.0)));
        if newer {
            rig.server.get().rebuilt(machine_scene(13));
            rig.settle();
        }
        let_go(&mut rig, to);
        answer(&mut rig, Err(QueryError::SourceChanged));
        assert_eq!(rig.says("show it again"), !newer);
        assert_eq!(rig.says("not in the new model"), newer);
        assert_eq!(shown(&rig), if newer { 13 } else { 12 });
        assert!(!displaced(&rig));
    }
}

/// The bars and the cube lie over the view, and a part can be dragged to under them.
#[test]
fn what_is_said_beside_the_pointer_lies_over_the_bars() {
    let mut rig = ready();
    let s = machine_scene(12);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let drawn = &rig.h.output().shapes;
    let at = |what: &str| {
        drawn.iter().position(|s| match &s.shape {
            egui::Shape::Text(t) => t.galley.text() == what,
            _ => false,
        })
    };
    let (note, bar) = (at("width 4.00 mm"), at("Measure"));
    assert!(bar.is_some() && note > bar, "{note:?} {bar:?}");
}

/// Parts that no joint holds, as a view over machines that are read from files: nobody is asked.
#[test]
fn details_say_why_nothing_moves_in_an_assembly_without_joints() {
    let mut s = machine_scene(12);
    s.assemblies.clear();
    let p = parts(&s);
    s.nodes[p.rig as usize].kind = "assembly".into();
    s.nodes[p.legs[0] as usize].kind = "import_geometry".into();
    let said = |node| crate::app::moving::unjoined(&s, node);
    assert_eq!(said(p.head).as_deref(), Some("fixed: no joint holds it"));
    let file = "fixed: it is read from a file, which has no joints";
    assert_eq!(said(p.legs[0]).as_deref(), Some(file));
    assert_eq!(said(p.rig), None);
    let s = machine_scene(12);
    assert_eq!(crate::app::moving::unjoined(&s, p.head), None);
}

/// A spring that is squeezed and a part that is pale: from the first answer until the scene of the
/// build is there, and nothing of it once the part is put back.
#[test]
fn shapes_that_change_are_shown_from_the_first_answer_until_the_new_scene() {
    let mut rig = ready();
    let s = machine_scene(12);
    let p = parts(&s);
    let shaped = |by: f64| Stand {
        squeezed: vec![Squeezed {
            node: p.legs[0],
            seat: [0.0, 0.0, 60.0],
            axis: [0.0, 0.0, -1.0],
            length: [60.0, 60.0 - by],
        }],
        pale: vec![p.screw],
        ..stand(&s, by, StandEnd::Reached, 0.0)
    };
    let seen = |rig: &Rig| {
        let shown = rig.app().moving.shown_pose();
        let lengths: Vec<f64> = shown.squeezed.iter().map(|s| s.length[1]).collect();
        (lengths, shown.pale.clone())
    };
    let nothing = (vec![], vec![]);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    assert_eq!(seen(&rig), nothing);
    answer(&mut rig, Ok(Answer::Stand(shaped(4.0))));
    assert_eq!(seen(&rig), (vec![56.0], vec![p.screw]));
    rig.h.key_press(Key::Escape);
    rig.settle();
    assert_eq!(seen(&rig), nothing);
    let_go(&mut rig, to);

    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(Answer::Stand(shaped(4.0))));
    let_go(&mut rig, to);
    assert_eq!(seen(&rig), (vec![56.0], vec![p.screw]));
    let Answer::Settled(Settled::Numbers {
        pins,
        joints,
        still,
        ..
    }) = numbers(&s, 5.0)
    else {
        panic!("numbers");
    };
    let numbers = Settled::Numbers {
        pins,
        joints,
        still,
        stands: Box::new(shaped(5.0)),
        other_side: false,
    };
    answer(&mut rig, Ok(Answer::Settled(numbers)));
    building(&mut rig);
    rig.settle();
    assert_eq!(seen(&rig), (vec![55.0], vec![p.screw]));
    built(&mut rig);
    assert_eq!((shown(&rig), seen(&rig)), (13, nothing));
}

#[test]
fn a_build_from_before_the_change_is_never_shown() {
    let mut rig = ready();
    let s = machine_scene(12);
    rig.server.get().tuning();
    rig.settle();
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    // Sent, not yet heard: what was built meanwhile is older.
    rig.server.get().rebuilt(machine_scene(13));
    rig.settle();
    assert_eq!(shown(&rig), 12);
    assert!(displaced(&rig));
    building(&mut rig);
    rig.settle();
    built(&mut rig);
    assert_eq!(shown(&rig), 14);
    assert!(!displaced(&rig));
}

#[test]
fn a_build_that_fails_puts_the_parts_back() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();
    assert!(displaced(&rig));
    rig.server.get().failed();
    rig.settle();
    assert!(!displaced(&rig));
    assert_eq!(shown(&rig), 12);
}

/// The list of its problems pushes the model aside, and would pull the held part along.
#[test]
fn a_build_that_fails_does_not_move_the_model_under_the_hand() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();
    let from = rig.screen(PLATE);
    press(&mut rig, from);
    hover(&mut rig, from + Vec2::new(20.0, 0.0));
    let room = rig.app().view_rect;
    rig.server.get().failed();
    rig.settle();
    assert_eq!(rig.app().view_rect, room);
    rig.key(Key::Escape);
    let_go(&mut rig, to);
    assert!(rig.app().view_rect.height() < room.height(), "now it is");
}

#[test]
fn press_move_esc_press_and_let_go_while_a_build_runs() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();

    // Grabbed again where it stands now, and given up.
    let at = rig.screen([PLATE[0] + 4.0, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    let again = pulled(&rig);
    assert_eq!(again.from, vec![vec![4.0]]);
    assert!((again.point[0] - 60.0).abs() < 1.0, "as the scene has it");
    answer(&mut rig, Ok(reached(&s, 8.0)));
    rig.key(Key::Escape);
    assert_eq!(rig.app().moving.shown_pose().moved[0].pose.shift[0], 4.0);
    let_go(&mut rig, at);

    // Once more, and let go: this replaces the build that runs.
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 7.0)));
    let_go(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(numbers(&s, 7.0)));
    let pins: Vec<String> = changes(&rig).iter().map(|c| c.0["width"].clone()).collect();
    assert_eq!(pins, ["4mm", "7mm"]);
    building(&mut rig);
    rig.settle();
    built(&mut rig);
    assert!(!displaced(&rig));
}

#[test]
fn grabbed_again_before_the_numbers_came_the_question_is_taken_back() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    let (first, _) = last(&rig);
    let at = rig.screen([PLATE[0] + 4.0, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    let cancel = ClientMsg::Cancel { request: first };
    assert!(rig.server.get().heard.contains(&cancel));
    answer_to(&mut rig, first, Ok(numbers(&s, 4.0)));
    assert!(changes(&rig).is_empty());
    // Esc: back to where it was grabbed, which has no build yet: it is asked for again.
    rig.key(Key::Escape);
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.at, vec![vec![4.0]]);
    assert_eq!(settle.from, vec![vec![0.0]]);
}

#[test]
fn a_second_drag_keeps_the_start_of_one_that_was_never_answered() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    let at = rig.screen([PLATE[0] + 4.0, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 7.0)));
    let_go(&mut rig, at + Vec2::new(30.0, 0.0));
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.from, vec![vec![0.0]]);
    assert_eq!(settle.at, vec![vec![7.0]]);
    // Answered, the pose counts as built: the next one begins there.
    answer(&mut rig, Ok(numbers(&s, 7.0)));
    let at = rig.screen([PLATE[0] + 7.0, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 9.0)));
    let_go(&mut rig, at + Vec2::new(30.0, 0.0));
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.from, vec![vec![7.0]]);
}

/// Pressed and moved, and let go before the first answer.
fn flick(rig: &mut Rig) -> Pos2 {
    let to = drag(rig, Vec2::new(40.0, 0.0));
    hover(rig, to + Vec2::new(30.0, 0.0));
    let_go(rig, to + Vec2::new(30.0, 0.0));
    to + Vec2::new(30.0, 0.0)
}

#[test]
fn a_flick_let_go_before_the_first_answer_still_comes_to_the_pointer() {
    let mut rig = ready();
    let s = machine_scene(12);
    flick(&mut rig);
    assert_eq!(kinds(&rig), ["movable", "pull"], "the first is waited for");
    let first = pulled(&rig);
    let underway = stand(&s, 3.0, StandEnd::Underway, 2.0);
    answer(&mut rig, Ok(Answer::Stand(underway)));
    let second = pulled(&rig);
    assert_ne!(second.sight, first.sight, "where the pointer was left");
    let underway = stand(&s, 5.0, StandEnd::Underway, 1.0);
    answer(&mut rig, Ok(Answer::Stand(underway)));
    answer(&mut rig, Ok(reached(&s, 6.0)));
    assert_eq!(kinds(&rig), ["movable", "pull", "pull", "pull", "settle"]);
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.at, vec![vec![6.0]]);
}

#[test]
fn a_part_that_never_arrives_is_settled_after_so_many_steps() {
    let mut rig = ready();
    let s = machine_scene(12);
    flick(&mut rig);
    for _ in 0..100 {
        if kinds(&rig).last() == Some(&"settle") {
            break;
        }
        let underway = stand(&s, 3.0, StandEnd::Underway, 2.0);
        answer(&mut rig, Ok(Answer::Stand(underway)));
    }
    // The one from before letting go, and forty more.
    assert_eq!(kinds(&rig).iter().filter(|k| **k == "pull").count(), 41);
    assert_eq!(kinds(&rig).last(), Some(&"settle"));
}

#[test]
fn esc_or_a_press_ends_the_way_to_the_pointer_at_once() {
    let mut rig = ready();
    let s = machine_scene(12);
    flick(&mut rig);
    let underway = stand(&s, 3.0, StandEnd::Underway, 2.0);
    answer(&mut rig, Ok(Answer::Stand(underway.clone())));
    let (asked, _) = last(&rig);
    rig.key(Key::Escape);
    let cancel = ClientMsg::Cancel { request: asked };
    assert!(rig.server.get().heard.contains(&cancel));
    assert!(!displaced(&rig), "back to where it was grabbed");
    assert_eq!(kinds(&rig).last(), Some(&"pull"), "and no numbers");

    flick(&mut rig);
    answer(&mut rig, Ok(Answer::Stand(underway)));
    let (asked, _) = last(&rig);
    let beside = rig.screen(BESIDE);
    press(&mut rig, beside);
    let cancel = ClientMsg::Cancel { request: asked };
    assert!(rig.server.get().heard.contains(&cancel));
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.at, vec![vec![3.0]]);
}

#[test]
fn nothing_moved_after_all_builds_what_was_on_screen() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();
    let at = rig.screen([PLATE[0] + 4.0, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at - Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 0.0)));
    let_go(&mut rig, at - Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(brought_back(&s)));
    let sent = changes(&rig);
    assert_eq!(sent.len(), 2);
    assert_eq!(sent[1].0["width"], "120mm", "as before the first");
    assert_eq!(sent[1].2[WRIST].to, None);
    assert!(!displaced(&rig));
}

#[test]
fn a_lost_connection_ends_the_drag_where_it_began() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    assert!(!displaced(&rig));
    hover(&mut rig, to + Vec2::new(30.0, 0.0));
    let_go(&mut rig, to);
    assert!(changes(&rig).is_empty());
}

fn died(rig: &mut Rig) {
    let why = "the process died".to_owned();
    answer(rig, Err(QueryError::Kernel { why }));
}

/// The server starts a child again twice; the page goes on as long as it does.
fn two_children_have_died(rig: &mut Rig) {
    for _ in 0..2 {
        let to = drag(rig, Vec2::new(40.0, 0.0));
        died(rig);
        assert!(!displaced(rig));
        assert!(!rig.app().look.movable.is_empty());
        let_go(rig, to);
    }
}

#[test]
fn the_page_asks_again_for_what_moves_twice_after_a_child_died() {
    let mut rig = unready();
    let s = machine_scene(12);
    died(&mut rig);
    died(&mut rig);
    assert_eq!(kinds(&rig), ["movable"; 3]);
    answer(&mut rig, Ok(Answer::Movable(movable(&s))));
    assert!(!rig.app().look.movable.is_empty());
}

#[test]
fn a_child_that_fails_stops_dragging_and_details_say_why() {
    let mut rig = ready();
    let s = machine_scene(12);
    let at = rig.screen(PLATE);
    click(&mut rig, at);
    rig.h.get_by_label_contains("moves with width, 0 … 9.28 mm");
    two_children_have_died(&mut rig);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    hover(&mut rig, to + Vec2::new(10.0, 0.0));
    died(&mut rig);
    assert!(!displaced(&rig));
    assert!(rig.app().look.movable.is_empty());
    let_go(&mut rig, to);
    // Once as a note, once in Details.
    let why = "Parts cannot be moved: the process died";
    assert_eq!(rig.h.query_all_by_label_contains(why).count(), 2);
    let asked = kinds(&rig).len();
    hover(&mut rig, at);
    assert_ne!(cursor(&rig), CursorIcon::Grab);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig).len(), asked);
}

#[test]
fn a_step_that_took_too_long_leaves_the_drag_on() {
    let mut rig = ready();
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Err(QueryError::TimeLimit { seconds: 2.0 }));
    assert_eq!(kinds(&rig), ["movable", "pull"]);
    hover(&mut rig, to + Vec2::new(10.0, 0.0));
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
}

#[test]
fn a_fixed_part_has_no_hand() {
    let mut rig = ready();
    rig.look(NamedView::Front);
    let at = rig.screen([15.0, 30.0, 30.0]);
    hover(&mut rig, at);
    assert_ne!(cursor(&rig), CursorIcon::Grab);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(40.0, 0.0));
    let_go(&mut rig, at + Vec2::new(40.0, 0.0));
    assert_eq!(kinds(&rig), ["movable"]);
}

#[test]
fn while_measuring_there_is_no_hand() {
    let mut rig = ready();
    rig.key(Key::M);
    let at = rig.screen(PLATE);
    hover(&mut rig, at);
    assert_ne!(cursor(&rig), CursorIcon::Grab);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig), ["movable"]);
}

/// Where the camera is and what is selected after `do_it`, with and without movable parts.
fn untouched(do_it: impl Fn(&mut Rig)) {
    let mut outcomes = Vec::new();
    for with in [false, true] {
        let mut rig = if with { ready() } else { unready() };
        do_it(&mut rig);
        rig.settle();
        let camera = rig.app().view.camera().expect("a camera");
        outcomes.push((camera, selected(&rig)));
        assert_eq!(kinds(&rig), ["movable"], "no part was taken");
    }
    assert_eq!(outcomes[0], outcomes[1]);
}

fn swipe(rig: &mut Rig, from: V, which: PointerButton, keys: Modifiers) {
    let from = rig.screen(from);
    rig.h.input_mut().events.push(Event::ModifiersChanged(keys));
    hover(rig, from);
    button(rig, from, which, true, keys);
    hover(rig, from + Vec2::new(30.0, 10.0));
    hover(rig, from + Vec2::new(60.0, 20.0));
    button(rig, from + Vec2::new(60.0, 20.0), which, false, keys);
}

#[test]
fn every_other_use_of_the_mouse_is_as_it_was() {
    use PointerButton::{Middle, Primary, Secondary};
    let none = Modifiers::NONE;
    untouched(|r| swipe(r, BESIDE, Primary, none));
    for keys in [
        Modifiers::SHIFT,
        Modifiers::CTRL,
        Modifiers::ALT,
        Modifiers::COMMAND,
    ] {
        untouched(|r| swipe(r, PLATE, Primary, keys));
    }
    for which in [Secondary, Middle] {
        for keys in [none, Modifiers::SHIFT] {
            untouched(|r| swipe(r, PLATE, which, keys));
        }
    }
    untouched(|r| {
        let at = r.screen(PLATE);
        hover(r, at);
        r.h.input_mut().events.push(Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, 2.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Wheel,
            modifiers: Modifiers::NONE,
        });
        for _ in 0..8 {
            r.settle();
        }
    });
    untouched(|r| {
        let at = r.screen(PLATE);
        click(r, at);
    });
    // A double click, and a press that rests too long to be a click.
    untouched(|r| {
        let at = r.screen(PLATE);
        click(r, at);
        click(r, at);
    });
    untouched(|r| {
        let at = r.screen(PLATE);
        press(r, at);
        for _ in 0..8 {
            r.h.step();
        }
        let_go(r, at + Vec2::new(4.5, 0.0));
    });
}

#[test]
fn a_finger_never_takes_hold_of_a_part() {
    untouched(|r| {
        let from = r.screen(PLATE);
        let touch = |r: &mut Rig, phase, pos: Pos2| {
            r.h.input_mut().events.push(Event::Touch {
                device_id: egui::TouchDeviceId(1),
                id: egui::TouchId(1),
                phase,
                pos,
                force: None,
            });
        };
        touch(r, egui::TouchPhase::Start, from);
        press(r, from);
        let to = from + Vec2::new(60.0, 20.0);
        touch(r, egui::TouchPhase::Move, to);
        hover(r, to);
        touch(r, egui::TouchPhase::End, to);
        let_go(r, to);
    });
}

#[test]
fn a_wheel_or_another_button_while_a_part_is_held_does_nothing() {
    let mut rig = ready();
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    let camera = rig.app().view.camera();
    rig.h.input_mut().events.push(Event::MouseWheel {
        unit: egui::MouseWheelUnit::Line,
        delta: Vec2::new(0.0, 2.0),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    rig.settle();
    button(
        &mut rig,
        to,
        PointerButton::Secondary,
        true,
        Modifiers::NONE,
    );
    hover(&mut rig, to + Vec2::new(50.0, 40.0));
    button(
        &mut rig,
        to,
        PointerButton::Secondary,
        false,
        Modifiers::NONE,
    );
    assert_eq!(rig.app().view.camera(), camera);
}

#[test]
fn a_page_with_nothing_on_its_way_draws_no_more() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();
    built(&mut rig);
    for _ in 0..40 {
        rig.h.step();
    }
    assert!(!rig.h.ctx.has_requested_repaint());
}

#[test]
fn a_child_that_fails_on_letting_go_stops_dragging_too() {
    let mut rig = ready();
    let s = machine_scene(12);
    two_children_have_died(&mut rig);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    died(&mut rig);
    assert!(!displaced(&rig));
    assert!(rig.app().look.movable.is_empty());
}

#[test]
fn a_tool_that_opens_while_the_build_runs_shows_the_parts_as_built() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    assert!(rig.app().view.displaced_in_view());
    rig.key(Key::M);
    assert!(!rig.app().view.displaced_in_view());
}

#[test]
fn numbers_that_do_not_build_or_an_old_build_put_the_parts_back() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    let refused = Settled::Refused {
        diagnostics: vec![],
    };
    answer(&mut rig, Ok(Answer::Settled(refused)));
    assert!(!displaced(&rig));
    assert!(rig
        .h
        .query_all_by_label_contains("The design does not build like that")
        .next()
        .is_some());
    assert!(changes(&rig).is_empty());

    // The build is gone: the drag ends, and dragging is not off for it.
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    hover(&mut rig, to + Vec2::new(10.0, 0.0));
    let stale = QueryError::StaleRef {
        built: 12,
        current: 13,
    };
    answer(&mut rig, Err(stale));
    assert!(!displaced(&rig));
    let asked = kinds(&rig).len();
    hover(&mut rig, to + Vec2::new(30.0, 0.0));
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig).len(), asked);
    assert!(!rig.app().look.movable.is_empty());
}

#[test]
fn a_linkage_on_its_other_side_is_said() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    let Answer::Settled(Settled::Numbers {
        pins,
        joints,
        still,
        stands,
        ..
    }) = numbers(&s, 4.0)
    else {
        unreachable!("they are numbers");
    };
    let other = Settled::Numbers {
        pins,
        joints,
        still,
        stands,
        other_side: true,
    };
    answer(&mut rig, Ok(Answer::Settled(other)));
    assert!(rig
        .h
        .query_all_by_label_contains("put the linkage on its other side")
        .next()
        .is_some());
    assert_eq!(changes(&rig).len(), 1);
}

// ---- the rows of the panel --------------------------------------------------------------------

fn panel(mut rig: Rig) -> Rig {
    rig.h.get_by_label_contains("Parameters").click();
    rig.settle();
    rig
}

fn set(rig: &mut Rig, name: &str, value: f64) {
    rig.h
        .get_by_role_and_label(egui::accesskit::Role::SpinButton, name)
        .set_value_accesskit(value);
    rig.settle();
}

fn moved_row(rig: &Rig) -> MoveRow {
    match last(rig).1 {
        Query::Move(m) => m,
        q => panic!("not a move: {q:?}"),
    }
}

#[test]
fn a_row_that_moves_parts_moves_them_and_builds_when_let_go() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    set(&mut rig, "width", 4.0);
    let ask = moved_row(&rig);
    assert_eq!((ask.row, ask.value), (0, 4.0));
    assert_eq!(ask.assembly, parts(&s).rig);
    assert!(changes(&rig).is_empty(), "no build per value");
    answer(&mut rig, Ok(reached(&s, 4.0)));
    assert!(displaced(&rig));
    let (_, Query::Settle(settle)) = last(&rig) else {
        panic!("{:?}", kinds(&rig));
    };
    assert_eq!(settle.at, vec![vec![4.0]]);
    assert_eq!(settle.from, vec![vec![0.0]]);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    assert_eq!(changes(&rig)[0].0["width"], "4mm");
}

#[test]
fn a_row_that_cannot_get_there_takes_what_it_reached_and_says_so() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    set(&mut rig, "width", 20.0);
    let stopped = stand(&s, 9.28, StandEnd::Stopped { by: vec![] }, 10.72);
    answer(&mut rig, Ok(Answer::Stand(stopped)));
    rig.h.get_by_label("end of its range");
    let field = rig
        .h
        .get_by_role_and_label(egui::accesskit::Role::SpinButton, "width");
    assert_eq!(field.accesskit_node().numeric_value(), Some(9.28));
    assert_eq!(kinds(&rig).last(), Some(&"settle"));
}

#[test]
fn a_slider_held_moves_the_parts_and_nothing_is_built_until_it_is_let_go() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    let slider = rig.h.get_by_label("width slider").rect();
    press(
        &mut rig,
        slider.left_center() + Vec2::new(slider.width() / 4.0, 0.0),
    );
    hover(&mut rig, slider.center());
    let ask = moved_row(&rig);
    answer(&mut rig, Ok(reached(&s, ask.value)));
    // The next one carries where the slider is by now.
    for _ in 0..3 {
        if matches!(last(&rig).1, Query::Move(_)) && moved_row(&rig).value != ask.value {
            answer(&mut rig, Ok(reached(&s, 4.0)));
        }
    }
    assert!(!kinds(&rig).contains(&"settle"), "still under the finger");
    assert!(changes(&rig).is_empty());
    let_go(&mut rig, slider.center());
    assert_eq!(kinds(&rig).last(), Some(&"settle"));
}

/// An arrow key held down is faster than the answers can be.
#[test]
fn every_press_of_an_arrow_key_counts_and_its_numbers_are_asked_for_after_the_last() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    let slider = rig.h.get_by_label("width slider");
    let start = slider.accesskit_node().numeric_value().unwrap();
    slider.focus();
    rig.settle();
    let presses = |rig: &mut Rig, n: usize| {
        for _ in 0..n {
            rig.h.key_press(Key::ArrowRight);
            rig.h.step();
        }
    };
    let reply = |rig: &mut Rig| {
        let (request, by) = (last(rig).0, moved_row(rig).value);
        let result = Ok(reached(&s, by));
        let msg = ServerMsg::Answer { request, result };
        rig.server.get().say(msg);
        rig.h.step();
    };
    rig.h.key_down(Key::ArrowRight);
    rig.h.step();
    let one = moved_row(&rig).value;
    assert!(one > start);
    reply(&mut rig);
    assert_eq!(kinds(&rig), ["movable", "move"], "another press may come");
    rig.h.key_up(Key::ArrowRight);
    presses(&mut rig, 5);
    let moves = kinds(&rig).into_iter().filter(|k| *k == "move");
    assert_eq!(moves.count(), 2, "one at a time");
    reply(&mut rig);
    let all = moved_row(&rig).value;
    let presses = (all - start) / (one - start);
    assert!((presses - 6.0).abs() < 0.1, "{start} {one} {all}");
    reply(&mut rig);
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(kinds(&rig).last(), Some(&"settle"));
}

#[test]
fn without_a_ready_child_a_row_builds_as_ever() {
    let mut rig = panel(unready());
    set(&mut rig, "width", 4.0);
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable"]);
    assert_eq!(changes(&rig).last().expect("built").0["width"], "4mm");
}

fn with_a_joint() -> Params {
    let joint = Joint {
        name: WRIST.into(),
        assembly: "robot".into(),
        copy: 1,
        copies: 1,
        number: 1,
        members: ["leg".into(), "wrist".into()],
        source: None,
        position: None,
        own: Some(10.0),
        formula: Some("2 * reach".into()),
        unit: "deg".into(),
        unranged: false,
    };
    Params {
        joints: vec![JointRow {
            joint,
            value: Some(10.0),
            pin: None,
            range: Some([-90.0, 90.0]),
            error: None,
        }],
        ..rows()
    }
}

#[test]
fn a_joint_has_a_row_and_its_value_goes_to_the_agent() {
    let mut rig = ready();
    rig.server.get().set_params(with_a_joint());
    rig.settle();
    let mut rig = panel(rig);
    rig.h.get_by_label("Joints");
    rig.h.get_by_label("follows  2 * reach");
    // It moves parts: the slider asks them to, and the build comes after.
    set(&mut rig, WRIST, 30.0);
    let ask = moved_row(&rig);
    assert_eq!((ask.row, ask.value), (1, 30.0));
    let mut p = with_a_joint();
    p.joints[0].pin = Some(JointPin::Position("30deg".into()));
    rig.server.get().set_params(p);
    rig.settle();
    rig.h.get_by_label_contains("Send to agent").click();
    rig.settle();
    rig.settle();
    let sent = rig.server.get().sent().last().map(|m| (*m).clone());
    let joints = sent.expect("sent").joints;
    assert_eq!(joints.len(), 1);
    assert_eq!(joints[0].to, JointPin::Position("30deg".into()));
    assert_eq!(joints[0].joint.name, WRIST);
}

/// The other rows of the machine stand where they stood, as exactly as it can be solved.
#[test]
fn a_row_shows_what_counts_of_its_number_and_only_one_that_moved_is_marked() {
    let mut rig = ready();
    let mut p = with_a_joint();
    p.joints[0].joint.formula = None;
    rig.server.get().set_params(p);
    rig.settle();
    let mut rig = panel(rig);
    let s = machine_scene(12);
    set(&mut rig, "width", 4.0);
    let mut stands = stand(&s, 4.000_4, StandEnd::Underway, 1.0);
    stands.values[1] = 10.0 - 1e-9;
    answer(&mut rig, Ok(Answer::Stand(stands.clone())));
    assert!(!rig.says("10 deg in the source"));
    stands.values[1] = 7.0;
    stands.end = StandEnd::Reached;
    answer(&mut rig, Ok(Answer::Stand(stands)));
    assert!(rig.says("10 deg in the source"));
    let field = |name: &str| {
        let role = egui::accesskit::Role::SpinButton;
        let field = rig.h.get_by_role_and_label(role, name);
        field.accesskit_node().numeric_value()
    };
    assert_eq!(
        (field("width"), field(WRIST)),
        (Some(4.0), Some(7.0)),
        "0.001 mm and 0.01° are what is built"
    );
}

#[test]
fn joints_of_two_machines_stand_under_their_names() {
    let mut rig = ready();
    let mut p = with_a_joint();
    let mut other = p.joints[0].clone();
    other.joint.assembly = "gate".into();
    other.joint.name = "the joint between `leg` and `wrist` of `gate`".into();
    rig.server.get().set_params(p.clone());
    rig.settle();
    let mut rig = panel(rig);
    rig.h.get_by_label("Joints");
    p.joints.push(other);
    rig.server.get().set_params(p);
    rig.settle();
    let at = |what: &str| rig.h.get_by_label(what).rect().top();
    assert!(at("Joints of robot") < at("Joints of gate"));
}

/// The name gives way to the number, it does not lie under it.
#[test]
fn a_long_name_ends_before_the_number() {
    let mut rig = ready();
    let mut p = with_a_joint();
    let long = "the joint between `vorderarm_links_aussen` and `handgelenk_links` of `robot`";
    p.joints[0].joint.name = long.into();
    rig.server.get().set_params(p);
    rig.settle();
    let rig = panel(rig);
    let name = "vorderarm_links_aussen – handgelenk_links";
    let name = rig.h.get_by_label(name).rect();
    let role = egui::accesskit::Role::SpinButton;
    let field = rig.h.get_by_role_and_label(role, long).rect();
    assert!(name.right() <= field.left(), "{name:?} {field:?}");
}

#[test]
fn a_joint_row_without_a_ready_child_sends_its_value() {
    let mut rig = unready();
    rig.server.get().set_params(with_a_joint());
    rig.settle();
    let mut rig = panel(rig);
    set(&mut rig, WRIST, 30.0);
    for _ in 0..3 {
        rig.settle();
    }
    let edit = JointEdit {
        to: Some(JointPin::Position("30deg".into())),
        built: 12,
        still: None,
    };
    assert_eq!(changes(&rig).last().expect("sent").2[WRIST], edit);
}

#[test]
fn save_says_that_joint_values_are_not_in_the_file() {
    let mut rig = ready();
    rig.server.get().say(ServerMsg::ParamsSaved {
        path: "a.datum".into(),
        joints_left_out: 2,
    });
    rig.settle();
    rig.h
        .get_by_label_contains("2 joint values are not in the file");
}

/// Drag the head to 4 and let go; the build for it runs. Where the pointer is then.
fn let_go_at_4(rig: &mut Rig) -> Pos2 {
    let s = machine_scene(12);
    let to = drag(rig, Vec2::new(40.0, 0.0));
    answer(rig, Ok(reached(&s, 4.0)));
    let_go(rig, to);
    answer(rig, Ok(numbers(&s, 4.0)));
    building(rig);
    rig.settle();
    rig.screen([PLATE[0] + 4.0, PLATE[1], PLATE[2]])
}

/// Take the head again, move it away and back, and let go: the numbers of before.
fn let_go_at_4_again(rig: &mut Rig, at: Pos2, meanwhile: impl FnOnce(&mut Rig)) {
    let s = machine_scene(12);
    press(rig, at);
    hover(rig, at + Vec2::new(30.0, 0.0));
    answer(rig, Ok(reached(&s, 4.0)));
    meanwhile(rig);
    let_go(rig, at + Vec2::new(30.0, 0.0));
    // The pointer is where it was asked for last, or one more step is taken first.
    if matches!(last(rig).1, Query::Pull(_)) {
        answer(rig, Ok(reached(&s, 4.0)));
    }
    answer(rig, Ok(numbers(&s, 4.0)));
    assert_eq!(changes(rig).len(), 2);
}

/// The server has the change and starts no build for it.
fn heard_only(rig: &mut Rig) {
    let p = rig.server.get().params.clone().expect("rows");
    rig.server.get().set_params(p);
    rig.settle();
}

#[test]
fn the_same_numbers_let_go_after_their_build_is_there_show_its_scene() {
    let mut rig = ready();
    let at = let_go_at_4(&mut rig);
    let_go_at_4_again(&mut rig, at, built);
    assert_eq!(shown(&rig), 12);
    heard_only(&mut rig);
    assert_eq!(shown(&rig), 13);
    assert!(!rig.app().view.displaced_in_view());
}

#[test]
fn the_same_numbers_let_go_while_their_build_runs_go_back_if_it_fails() {
    let mut rig = ready();
    let at = let_go_at_4(&mut rig);
    let_go_at_4_again(&mut rig, at, |_| {});
    heard_only(&mut rig);
    assert!(rig.app().view.displaced_in_view());
    rig.server.get().failed();
    rig.settle();
    assert!(!rig.app().view.displaced_in_view());
}

#[test]
fn a_scene_that_comes_before_the_word_of_the_change_is_shown() {
    let mut rig = ready();
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    // A slow line: the scene and its bodies go out before the rows.
    rig.server.get().tuning();
    rig.settle();
    built(&mut rig);
    assert_eq!(shown(&rig), 12);
    heard_only(&mut rig);
    assert_eq!(shown(&rig), 13);
    assert!(!rig.app().view.displaced_in_view());
}

#[test]
fn a_build_that_fails_while_the_part_is_held_again_leaves_nothing_to_go_back_to_but_the_scene() {
    let mut rig = ready();
    let at = let_go_at_4(&mut rig);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    rig.server.get().failed();
    rig.settle();
    rig.key(Key::Escape);
    rig.settle();
    assert!(!rig.app().view.displaced_in_view());
}

#[test]
fn nothing_moved_in_one_machine_takes_back_no_value_of_another() {
    let mut rig = two_machines();
    let s = machine_scene(12);
    let_go_at_4(&mut rig);
    let mut rig = panel(rig);
    set(&mut rig, "bore_d", 7.0);
    answer(&mut rig, Ok(reached(&s, 0.0)));
    answer(&mut rig, Ok(Answer::Settled(Settled::Unchanged)));
    assert_eq!(changes(&rig).len(), 1, "only the first letting go");
}

#[test]
fn nothing_moved_after_all_leaves_what_was_typed_meanwhile() {
    let mut rig = panel(ready());
    let at = let_go_at_4(&mut rig);
    // Without the child's row of this name it is a plain parameter.
    set(&mut rig, "bore_d", 7.0);
    for _ in 0..4 {
        rig.settle();
    }
    let s = machine_scene(12);
    press(&mut rig, at);
    hover(&mut rig, at - Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 0.0)));
    let_go(&mut rig, at - Vec2::new(30.0, 0.0));
    if matches!(last(&rig).1, Query::Pull(_)) {
        answer(&mut rig, Ok(reached(&s, 0.0)));
    }
    answer(&mut rig, Ok(brought_back(&s)));
    let sent = changes(&rig);
    let back = &sent.last().expect("sent").0;
    assert_eq!(back["width"], "120mm", "as before the first");
    assert_eq!(back["bore_d"], "7mm", "typed since");
}

#[test]
fn a_row_marked_red_before_does_not_take_back_another_drag() {
    let mut rig = ready();
    let mut p = with_a_joint();
    p.joints[0].joint.name = "another joint".into();
    p.joints[0].error = Some("this position is not in its range".into());
    rig.server.get().set_params(p);
    rig.settle();
    let_go_at_4(&mut rig);
    assert!(rig.app().view.displaced_in_view());
    // The word of its end is there before its scene is.
    rig.server.get().status(done(13));
    rig.settle();
    assert!(rig.app().view.displaced_in_view());
}

/// Whether it can be is checked where the ranges and the loops are known, with all its digits.
#[test]
fn a_number_typed_into_a_row_is_asked_for_and_built_as_typed() {
    let mut rig = ready();
    rig.server.get().set_params(with_a_joint());
    rig.settle();
    let mut rig = panel(rig);
    let s = machine_scene(12);
    for (name, row) in [("width", 0), (WRIST, 1)] {
        set(&mut rig, name, 7.9375);
        let mut got = stand(&s, 0.0, StandEnd::Reached, 0.0);
        got.values[row] = 7.9375;
        answer(&mut rig, Ok(Answer::Stand(got.clone())));
        assert_eq!(settle(&rig).typed, [(row as u32, 7.9375)]);
        let field = |rig: &Rig| {
            let role = egui::accesskit::Role::SpinButton;
            let field = rig.h.get_by_role_and_label(role, name);
            field.accesskit_node().numeric_value()
        };
        assert_eq!(field(&rig), Some(7.9375), "{name}, before the numbers");
        let typed = format!("7.9375{}", ["mm", "deg"][row]);
        let (mut pins, mut joints) = (BTreeMap::new(), BTreeMap::new());
        match row {
            0 => drop(pins.insert(name.to_owned(), Some(typed.clone()))),
            _ => drop(joints.insert(name.to_owned(), Some(JointPin::Position(typed.clone())))),
        }
        let numbers = Settled::Numbers {
            pins,
            joints,
            still: BTreeMap::new(),
            stands: Box::new(got),
            other_side: false,
        };
        answer(&mut rig, Ok(Answer::Settled(numbers)));
        assert_eq!(field(&rig), Some(7.9375), "{name}, while it builds");
        let sent = changes(&rig).pop().expect("built");
        match row {
            0 => assert_eq!(sent.0["width"], typed),
            _ => assert_eq!(sent.2[WRIST].to, Some(JointPin::Position(typed))),
        }
    }
}

/// The range ends there: the number that was checked is built, not the one that was typed.
#[test]
fn a_number_typed_just_past_the_end_is_not_put_over_the_one_that_was_checked() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    set(&mut rig, "width", 9.280_000_5);
    answer(&mut rig, Ok(reached(&s, 9.28)));
    assert_eq!(settle(&rig).typed, [(0, 9.280_000_5)]);
    answer(&mut rig, Ok(numbers(&s, 9.28)));
    assert_eq!(changes(&rig)[0].0["width"], "9.28mm");
}

// ---- one drag after another -------------------------------------------------------------------

fn settle(rig: &Rig) -> Settle {
    match last(rig).1 {
        Query::Settle(settle) => settle,
        q => panic!("no numbers are asked for: {q:?}"),
    }
}

/// What the page has set or taken back in its last change: of the parameters and of the joints.
fn edited(rig: &Rig) -> (Vec<String>, BTreeMap<String, Option<JointPin>>) {
    let server = rig.server.get();
    let mut all = server.heard.iter().rev();
    let last = all.find_map(|m| match m {
        ClientMsg::SetParams { edited, joints, .. } => {
            let parameters = edited.iter().flat_map(|e| e.keys().cloned()).collect();
            let joints = joints.iter().map(|(n, e)| (n.clone(), e.to.clone()));
            Some((parameters, joints.collect()))
        }
        _ => None,
    });
    last.expect("a change")
}

/// Hold the head, which stands at 4, and pull it to `to`.
fn pull_from_4(rig: &mut Rig, at: Pos2, to: f64) -> Pos2 {
    let there = at + Vec2::new(-30.0, 0.0);
    press(rig, at);
    hover(rig, there);
    answer(rig, Ok(reached(&machine_scene(12), to)));
    there
}

/// The build of the first drag is there while the part is held again, and must not win over the
/// second one, which brings the part back.
#[test]
fn brought_back_after_the_build_of_the_first_drag_came() {
    let mut rig = ready();
    let s = machine_scene(12);
    let at = let_go_at_4(&mut rig);
    let there = pull_from_4(&mut rig, at, 0.0);
    built(&mut rig);
    assert_eq!(shown(&rig), 12, "it waits");
    let_go(&mut rig, there);
    let ask = settle(&rig);
    assert_eq!((ask.from, ask.at), (vec![vec![4.0]], vec![vec![0.0]]));
    answer(&mut rig, Ok(brought_back(&s)));
    let wrist = BTreeMap::from([(WRIST.to_owned(), None)]);
    assert_eq!(edited(&rig), (vec!["width".into()], wrist));
    assert_eq!(changes(&rig)[1].0["width"], "120mm");
    assert_eq!(shown(&rig), 12, "4 is not what they want");
    building(&mut rig);
    rig.settle();
    built(&mut rig);
    assert_eq!((shown(&rig), displaced(&rig)), (14, false));
}

/// Another tab has set the width while the part was held. But the hand has moved that part since, to
/// where the model on the screen has it: the last one counts.
#[test]
fn brought_back_after_another_tab_has_set_the_same_value() {
    let mut rig = ready();
    let at = let_go_at_4(&mut rig);
    let there = pull_from_4(&mut rig, at, 0.0);
    let mut p = rows();
    let width = p.rows.iter_mut().find(|r| r.name == "width").unwrap();
    width.pin = Some("8mm".into());
    rig.server.get().set_params(p);
    rig.settle();
    let_go(&mut rig, there);
    answer(&mut rig, Ok(brought_back(&machine_scene(12))));
    assert_eq!(edited(&rig).0, ["width"]);
    assert_eq!(changes(&rig)[1].0["width"], "120mm");
    assert!(!rig.says("stay as they are set"));
}

/// Let go where it was taken, before and after the build for that place has come, and after it
/// failed.
#[test]
fn a_part_let_go_where_it_was_taken_changes_nothing() {
    for (build, stands) in [("runs", true), ("is there", false), ("failed", false)] {
        let mut rig = ready();
        let at = let_go_at_4(&mut rig);
        let there = pull_from_4(&mut rig, at, 4.0);
        match build {
            "is there" => built(&mut rig),
            "failed" => {
                rig.server.get().failed();
                rig.settle();
            }
            _ => {}
        }
        let_go(&mut rig, there);
        answer(&mut rig, Ok(Answer::Settled(Settled::Unchanged)));
        assert_eq!(changes(&rig).len(), 1, "{build}");
        assert_eq!(displaced(&rig), stands, "{build}");
        let scene = if build == "is there" { 13 } else { 12 };
        assert_eq!(shown(&rig), scene, "{build}");
        if build == "runs" {
            built(&mut rig);
            assert_eq!((shown(&rig), displaced(&rig)), (13, false));
        }
    }
}

/// Another tab sets the width that this one has let go a moment ago. This one then moves something
/// else of the machine.
#[test]
fn what_another_tab_has_set_since_stays_and_is_said() {
    let mut rig = ready();
    let s = machine_scene(12);
    rig.server.get().set_params(with_a_joint());
    rig.settle();
    let at = let_go_at_4(&mut rig);
    let there = pull_from_4(&mut rig, at, 4.0);
    let mut p = with_a_joint();
    let width = |p: &mut Params, to: &str| {
        let row = p.rows.iter_mut().find(|r| r.name == "width").unwrap();
        row.pin = Some(to.to_owned());
    };
    width(&mut p, "6mm");
    rig.server.get().set_params(p);
    rig.settle();
    let_go(&mut rig, there);
    let turned = |still| {
        let mut stands = stand(&s, 4.0, StandEnd::Reached, 0.0);
        stands.values[1] = 30.0;
        let to = Some(JointPin::Position("30deg".into()));
        let joints = BTreeMap::from([(WRIST.to_owned(), to)]);
        let (joints, still) = match still {
            false => (joints, BTreeMap::new()),
            true => (BTreeMap::new(), joints),
        };
        Answer::Settled(Settled::Numbers {
            pins: BTreeMap::new(),
            joints,
            still,
            stands: Box::new(stands),
            other_side: false,
        })
    };
    answer(&mut rig, Ok(turned(false)));
    let (parameters, joints) = edited(&rig);
    assert!(parameters.is_empty(), "{parameters:?}");
    assert_eq!(joints.len(), 1);
    assert!(rig.says("stay as they are set: width at 6.00 mm"));

    // And a joint that is only held in its place: not where somebody has given it another.
    for (given, sent) in [(None, true), (Some("30deg"), true), (Some("50deg"), false)] {
        let mut p = with_a_joint();
        width(&mut p, "4mm");
        p.joints[0].pin = given.map(|to| JointPin::Position(to.into()));
        rig.server.get().set_params(p);
        rig.settle();
        let there = pull_from_4(&mut rig, at, 4.0);
        let_go(&mut rig, there);
        answer(&mut rig, Ok(turned(true)));
        assert_eq!(edited(&rig).1.len(), usize::from(sent), "{given:?}");
        assert_eq!(rig.says("wrist at 50.00°"), !sent, "{given:?}");
    }
}

/// Two machines: the head with `width`, and one whose row is `bore_d`.
fn two_machines() -> Rig {
    let mut rig = unready();
    let s = machine_scene(12);
    let mut two = movable(&s);
    let mut other = two.machines[0].clone();
    other.assembly = parts(&s).legs[0];
    other.rows.truncate(1);
    other.rows[0].of = RowOf::Parameter {
        name: "bore_d".into(),
    };
    other.parts.clear();
    two.machines.push(other);
    answer(&mut rig, Ok(Answer::Movable(two)));
    rig
}

/// The numbers of the second machine.
fn of_the_other(s: &Scene, by: f64) -> Answer {
    let mut stands = stand(s, by, StandEnd::Reached, 0.0);
    stands.moved.clear();
    Answer::Settled(Settled::Numbers {
        pins: BTreeMap::from([("bore_d".to_owned(), Some(format!("{by}mm")))]),
        joints: BTreeMap::new(),
        still: BTreeMap::new(),
        stands: Box::new(stands),
        other_side: false,
    })
}

#[test]
fn a_machine_let_go_is_built_also_when_another_is_taken_before_its_numbers_came() {
    let s = machine_scene(12);
    for hand_first in [true, false] {
        let mut rig = panel(two_machines());
        let (first, second);
        if hand_first {
            let to = drag(&mut rig, Vec2::new(40.0, 0.0));
            answer(&mut rig, Ok(reached(&s, 4.0)));
            let_go(&mut rig, to);
            first = last(&rig).0;
            set(&mut rig, "bore_d", 7.0);
        } else {
            set(&mut rig, "bore_d", 7.0);
            // It is still on its way when the head is taken.
            let underway = stand(&s, 3.0, StandEnd::Underway, 4.0);
            answer(&mut rig, Ok(Answer::Stand(underway)));
            let (step, _) = last(&rig);
            let to = drag(&mut rig, Vec2::new(40.0, 0.0));
            let (pull, _) = last(&rig);
            answer_to(&mut rig, step, Ok(reached(&s, 7.0)));
            assert_eq!(settle(&rig).at, vec![vec![7.0]], "where it was set");
            first = last(&rig).0;
            answer_to(&mut rig, pull, Ok(reached(&s, 4.0)));
            let_go(&mut rig, to);
        }
        let cancelled = |rig: &Rig| {
            let server = rig.server.get();
            let cancels = |m: &ClientMsg| matches!(m, ClientMsg::Cancel { .. });
            server.heard.iter().any(cancels)
        };
        assert!(!cancelled(&rig), "the first goes on");
        assert!(displaced(&rig) || !hand_first, "and stays where it is");
        let numbers = |hand: bool| match hand {
            true => numbers(&s, 4.0),
            false => of_the_other(&s, 7.0),
        };
        answer_to(&mut rig, first, Ok(numbers(hand_first)));
        assert_eq!(changes(&rig).len(), 1);
        if hand_first {
            answer(&mut rig, Ok(reached(&s, 7.0)));
        }
        second = last(&rig).0;
        assert_ne!(first, second);
        answer_to(&mut rig, second, Ok(numbers(!hand_first)));
        let both = changes(&rig).pop().expect("sent").0;
        assert_eq!((&*both["width"], &*both["bore_d"]), ("4mm", "7mm"));
        assert_eq!(changes(&rig).len(), 2);
    }
}

/// `width` sets a joint in another machine too, which is shown as not following until it is built.
#[test]
fn what_a_shared_parameter_moves_in_another_machine_is_pale_until_the_build() {
    let mut rig = panel(unready());
    let s = machine_scene(12);
    let mut two = movable(&s);
    let [leg, _] = parts(&s).legs;
    let mut other = two.machines[0].clone();
    other.assembly = leg;
    other.rows.truncate(1);
    other.parts = vec![PartMoves {
        node: leg,
        moves: Moves::With { rows: vec![0] },
    }];
    two.machines[0].parts.retain(|p| p.node != leg);
    two.machines.insert(0, other);
    answer(&mut rig, Ok(Answer::Movable(two)));
    let pale = |rig: &Rig| rig.app().moving.shown_pose().pale.clone();
    let width = |rig: &Rig| {
        let role = egui::accesskit::Role::SpinButton;
        let field = rig.h.get_by_role_and_label(role, "width");
        field.accesskit_node().numeric_value()
    };

    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    assert!(pale(&rig).is_empty(), "nothing has moved");
    answer(&mut rig, Ok(reached(&s, 4.0)));
    assert_eq!((pale(&rig), width(&rig)), (vec![leg], Some(4.0)));
    rig.key(Key::Escape);
    assert!(pale(&rig).is_empty());
    let_go(&mut rig, to);

    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    answer(&mut rig, Ok(numbers(&s, 4.0)));
    building(&mut rig);
    rig.settle();
    assert_eq!(pale(&rig), [leg]);
    // The row moves the machine it was changed in.
    set(&mut rig, "width", 5.0);
    assert_eq!(moved_row(&rig).assembly, parts(&s).rig);
    answer(&mut rig, Ok(reached(&s, 5.0)));
    answer(&mut rig, Ok(numbers(&s, 5.0)));
    assert_eq!(pale(&rig), [leg]);
    building(&mut rig);
    rig.settle();
    built(&mut rig);
    assert!(pale(&rig).is_empty());
}

fn too_late(rig: &mut Rig) {
    answer(rig, Err(QueryError::TimeLimit { seconds: 2.0 }));
}

/// The last step before the button came up takes too long: the place it was let go at is asked for
/// again, and no other one is built.
#[test]
fn a_last_step_that_takes_too_long_is_asked_for_again_and_never_ends_in_between() {
    let s = machine_scene(12);
    for by_row in [false, true] {
        for comes in [true, false] {
            let mut rig = match by_row {
                true => panel(ready()),
                false => ready(),
            };
            let kind = if by_row { "move" } else { "pull" };
            if by_row {
                set(&mut rig, "width", 9.0);
                let underway = stand(&s, 4.0, StandEnd::Underway, 5.0);
                answer(&mut rig, Ok(Answer::Stand(underway)));
            } else {
                let to = drag(&mut rig, Vec2::new(40.0, 0.0));
                answer(&mut rig, Ok(reached(&s, 4.0)));
                hover(&mut rig, to + Vec2::new(30.0, 0.0));
                let_go(&mut rig, to + Vec2::new(30.0, 0.0));
            }
            for _ in 0..2 {
                let wanted = last(&rig).1;
                too_late(&mut rig);
                assert_eq!(last(&rig).1, wanted, "the same once more");
            }
            assert_eq!(kinds(&rig), ["movable", kind, kind, kind, kind]);
            if comes {
                answer(&mut rig, Ok(reached(&s, 9.0)));
                assert_eq!(settle(&rig).at, vec![vec![9.0]]);
                continue;
            }
            too_late(&mut rig);
            assert_eq!(kinds(&rig).len(), 5, "that was enough");
            assert!(rig.says("could not be reached: it took longer than 2 s"));
            assert!(!displaced(&rig), "back to where it was taken");
            assert!(changes(&rig).is_empty());
        }
    }
}

/// It took too long while it was held, and the hand rests: nothing is asked before it is let go.
#[test]
fn a_step_that_took_too_long_is_asked_for_again_when_the_button_comes_up() {
    let mut rig = ready();
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    too_late(&mut rig);
    assert_eq!(kinds(&rig), ["movable", "pull"]);
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig), ["movable", "pull", "pull"]);
}

/// `1000000deg`, a turn at a time.
#[test]
fn a_row_with_a_place_too_far_away_gives_up_and_says_so() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    set(&mut rig, "width", 9.0);
    let mut steps = 0;
    while matches!(last(&rig).1, Query::Move(_)) && steps < 1000 {
        let request = last(&rig).0;
        let underway = stand(&s, 4.0, StandEnd::Underway, 5.0);
        let result = Ok(Answer::Stand(underway));
        let msg = ServerMsg::Answer { request, result };
        rig.server.get().say(msg);
        rig.h.step();
        steps += 1;
        if last(&rig).0 == request {
            break;
        }
    }
    rig.settle();
    assert!((100..=201).contains(&steps), "{steps}");
    assert!(rig.says("width 9.00 mm could not be reached: it is too far away"));
    assert!(!kinds(&rig).contains(&"settle"), "no place in between");
    assert!(!displaced(&rig));
    assert!(rig.app().moving.idle(), "scenes are shown again");
}

/// Pressed in one frame; moved and let go before the next.
#[test]
fn a_flick_between_two_frames_moves_the_part() {
    let mut rig = ready();
    let s = machine_scene(12);
    let at = rig.screen(PLATE);
    press(&mut rig, at);
    let to = at + Vec2::new(40.0, 0.0);
    rig.h.input_mut().events.push(Event::PointerMoved(to));
    let_go(&mut rig, to);
    assert_eq!(kinds(&rig), ["movable", "pull"]);
    assert!(!rig.app().moving.held());
    answer(&mut rig, Ok(reached(&s, 4.0)));
    assert_eq!(settle(&rig).at, vec![vec![4.0]]);
    assert!(selected(&rig).is_empty());
}

#[test]
fn a_value_of_a_joint_that_was_dropped_is_said_as_of_a_parameter() {
    let mut rig = ready();
    let failed = ServerMsg::Failed {
        what: "joint".into(),
        why: "the source has other joints now".into(),
    };
    rig.server.get().say(failed);
    rig.settle();
    rig.h
        .get_by_label_contains("A value was dropped: the source has other joints now");
}

#[test]
fn a_value_that_rounds_to_nothing_has_no_sign() {
    let mut rig = ready();
    let s = machine_scene(12);
    drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, -0.001)));
    assert_eq!(note(&rig).as_deref(), Some("width 0.00 mm"));
}

#[test]
fn a_build_the_server_has_no_more_is_not_asked_about_again() {
    let mut rig = unready();
    let stale = QueryError::StaleRef {
        built: 12,
        current: 13,
    };
    answer(&mut rig, Err(stale));
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(kinds(&rig), ["movable"]);
}

// ---- what the last review found ----------------------------------------------------------------

/// Which changes were the numbers of a pose.
fn poses(rig: &Rig) -> Vec<bool> {
    let server = rig.server.get();
    let of = |m: &ClientMsg| match m {
        ClientMsg::SetParams { pose, .. } => Some(*pose),
        _ => None,
    };
    server.heard.iter().filter_map(of).collect()
}

/// The server takes nothing of a refused pose, but leaves what somebody set in its row: so what was
/// set a moment before goes by itself.
#[test]
fn a_pose_is_sent_as_one_and_apart_from_what_was_set_before() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    let_go(&mut rig, to);
    let (request, _) = last(&rig);
    rig.h.get_by_label("bores slider").focus();
    rig.h.step();
    rig.h.key_press(Key::ArrowRight);
    rig.h.step();
    assert!(changes(&rig).is_empty(), "another press may come");
    let result = Ok(numbers(&s, 4.0));
    let msg = ServerMsg::Answer { request, result };
    rig.server.get().say(msg);
    rig.h.step();
    assert_eq!(poses(&rig), [false, true]);
    let sent = changes(&rig);
    assert_eq!((&*sent[0].0["bores"], &*sent[0].0["width"]), ("5", "120mm"));
    assert_eq!((&*sent[1].0["bores"], &*sent[1].0["width"]), ("5", "4mm"));
    assert_eq!(edited(&rig).0, ["width"]);
}

/// The other tab may have given the joint a value that this page has not heard of yet: the server
/// can tell from what the page has for it.
#[test]
fn a_joint_that_is_only_held_goes_with_what_the_page_has_for_it() {
    let s = machine_scene(12);
    let thirty = || Some(JointPin::Position("30deg".into()));
    for (pin, only_held) in [(None, true), (thirty(), true), (thirty(), false)] {
        let mut rig = ready();
        let mut p = with_a_joint();
        p.joints[0].pin = pin.clone();
        rig.server.get().set_params(p);
        rig.settle();
        let to = drag(&mut rig, Vec2::new(40.0, 0.0));
        answer(&mut rig, Ok(reached(&s, 4.0)));
        let_go(&mut rig, to);
        let mut stands = stand(&s, 4.0, StandEnd::Reached, 0.0);
        stands.values[1] = 30.0;
        let wrist = BTreeMap::from([(WRIST.to_owned(), thirty())]);
        let (joints, still) = match only_held {
            true => (BTreeMap::new(), wrist),
            false => (wrist, BTreeMap::new()),
        };
        answer(
            &mut rig,
            Ok(Answer::Settled(Settled::Numbers {
                pins: BTreeMap::from([("width".to_owned(), Some("4mm".to_owned()))]),
                joints,
                still,
                stands: Box::new(stands),
                other_side: false,
            })),
        );
        let sent = changes(&rig).pop().expect("sent").2;
        assert_eq!(sent[WRIST].to, thirty());
        assert_eq!(sent[WRIST].still, only_held.then_some(Still { pin }));
    }
}

/// Another tab has taken a value back while a part of the machine was held here. The model on the
/// screen still has it, and the build of what is let go does not.
#[test]
fn a_value_that_another_tab_has_taken_back_is_said() {
    let s = machine_scene(12);
    // By the default and the formula of the row: what the source gives without the value, what the
    // newest build has, where the part stands, and whether that is another place.
    for (own, formula, value, stands, said) in [
        (Some(0.0), None, 4.0, 4.0, Some("width at 0.00 mm")),
        (Some(4.0), None, 9.0, 4.0, None),
        (
            Some(6.0),
            Some("2 * reach"),
            6.0,
            0.0,
            Some("width at 6.00 mm"),
        ),
        // It has moved with what the formula takes; what it comes to is known after the build.
        (Some(6.0), Some("2 * reach"), 6.0, 4.0, None),
    ] {
        let mut rig = ready();
        let at = let_go_at_4(&mut rig);
        let there = pull_from_4(&mut rig, at, stands);
        let mut p = with_a_joint();
        let row = p.rows.iter_mut().find(|r| r.name == "width").unwrap();
        (row.own, row.value, row.pin) = (own, Some(value), None);
        row.formula = formula.map(str::to_owned);
        // It counts as heard, so what this page has set does not stand in for it any more.
        rig.server.get().set_params(p);
        rig.settle();
        let_go(&mut rig, there);
        let mut stand = stand(&s, stands, StandEnd::Reached, 0.0);
        stand.values[1] = 30.0;
        let to = Some(JointPin::Position("30deg".into()));
        answer(
            &mut rig,
            Ok(Answer::Settled(Settled::Numbers {
                pins: BTreeMap::new(),
                joints: BTreeMap::from([(WRIST.to_owned(), to)]),
                still: BTreeMap::new(),
                stands: Box::new(stand),
                other_side: false,
            })),
        );
        let what = format!("{own:?} {formula:?} {stands}");
        match said {
            Some(said) => assert!(rig.says(&format!("stay as they are set: {said}")), "{what}"),
            None => assert!(!rig.says("stay as they are set"), "{what}"),
        }
    }
}

/// The place it was let go at took too long, and is asked for again: no press elsewhere makes the
/// place in between do for it.
#[test]
fn a_press_elsewhere_leaves_a_last_step_that_took_too_long_on_its_way() {
    let s = machine_scene(12);
    let mut rig = ready();
    let to = drag(&mut rig, Vec2::new(40.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 4.0)));
    hover(&mut rig, to + Vec2::new(30.0, 0.0));
    let_go(&mut rig, to + Vec2::new(30.0, 0.0));
    too_late(&mut rig);
    let again = last(&rig);
    let beside = rig.screen(BESIDE);
    press(&mut rig, beside);
    let_go(&mut rig, beside);
    assert_eq!(last(&rig), again, "it is waited for");
    let cancel = ClientMsg::Cancel { request: again.0 };
    assert!(!rig.server.get().heard.contains(&cancel));
    answer(&mut rig, Ok(reached(&s, 9.0)));
    assert_eq!(settle(&rig).at, vec![vec![9.0]]);
}

/// The fortieth step after letting go takes too long.
#[test]
fn a_last_step_that_takes_too_long_at_the_end_of_all_steps_gives_up() {
    let mut rig = ready();
    let s = machine_scene(12);
    flick(&mut rig);
    for _ in 0..40 {
        let underway = stand(&s, 3.0, StandEnd::Underway, 2.0);
        answer(&mut rig, Ok(Answer::Stand(underway)));
    }
    assert_eq!(kinds(&rig).iter().filter(|k| **k == "pull").count(), 41);
    too_late(&mut rig);
    assert_eq!(kinds(&rig).last(), Some(&"pull"), "no numbers");
    assert!(rig.says("could not be reached: it took longer than 2 s"));
    assert!(!displaced(&rig), "back to where it was taken");
    assert!(changes(&rig).is_empty());
}

/// Typed and reached, but taken by hand before its numbers came: Esc gives it back with its digits.
#[test]
fn esc_gives_a_typed_number_back_as_it_was_typed() {
    let mut rig = panel(ready());
    let s = machine_scene(12);
    set(&mut rig, "width", 7.9375);
    answer(&mut rig, Ok(reached(&s, 7.9375)));
    assert_eq!(settle(&rig).typed, [(0, 7.9375)]);
    let at = rig.screen([PLATE[0] + 7.9375, PLATE[1], PLATE[2]]);
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 9.0)));
    rig.key(Key::Escape);
    let ask = settle(&rig);
    assert_eq!((ask.from, ask.at), (vec![vec![0.0]], vec![vec![7.9375]]));
    assert_eq!(ask.typed, [(0, 7.9375)]);
    let_go(&mut rig, at + Vec2::new(30.0, 0.0));
    // Let go elsewhere, what was typed is over.
    press(&mut rig, at);
    hover(&mut rig, at + Vec2::new(30.0, 0.0));
    answer(&mut rig, Ok(reached(&s, 9.0)));
    let_go(&mut rig, at + Vec2::new(30.0, 0.0));
    assert_eq!(settle(&rig).typed, []);
}

/// Two machines: one whose turns are not to be taken for those of the other, and one where the first leg is a carriage
/// along X and the screw a gear of 6 mm pitch radius on it, about an axis through [`AXLE`], that rolls on a rack.
fn geared(s: &Scene) -> Movable {
    let p = parts(s);
    let link = |parent, node| GlideLink {
        parent,
        node,
        origin: AXLE,
        axis: [0.0, 0.0, 1.0],
    };
    let mut both = movable(s);
    both.machines[0].glide = vec![link(p.legs[1], p.head)];
    let mut rolls = both.machines[0].clone();
    rolls.rows = vec![MachineRow {
        of: RowOf::Joint {
            name: "rail".into(),
        },
        ..rolls.rows[0].clone()
    }];
    rolls.glide = vec![link(p.legs[1], p.legs[0]), link(p.legs[0], p.screw)];
    both.machines.push(rolls);
    both
}

const AXLE: V = [260.0, 0.0, 5.0];

/// The carriage `s` mm along its rail.
fn rolled(scene: &Scene, s: f64) -> Stand {
    let p = parts(scene);
    let gear = Pose::about(AXLE, Pose::turned([0.0, 0.0, s / 6.0]).turn, [s, 0.0, 0.0]);
    let mut moved = vec![
        Moved {
            node: p.legs[0],
            pose: Pose::shifted([s, 0.0, 0.0]),
        },
        Moved {
            node: p.screw,
            pose: gear,
        },
    ];
    moved.sort_by_key(|m| m.node);
    Stand {
        moved,
        turns: vec![0.0, s / 6.0],
        values: vec![s],
        ..stand(scene, s, StandEnd::Reached, 0.0)
    }
}

// Value: protects=the page draws a gear on the way it turns, from one answer to the next, from the middle of a glide and
// after the parts were put back, and spins none when a build counts its turns anew; fails_when=the turns of an answer are
// not taken, are those of another machine, are counted from an answer and not from where the glide was, or the numbers of
// a build are taken for a way; why_new=#640; seam=the page without a window
#[test]
fn a_gear_glides_the_way_it_turns_also_when_a_glide_is_interrupted_640() {
    let s = machine_scene(12);
    let mut page = Moving::default();
    let ask = |page: &mut Moving, now: f64| {
        let said = page.say(Some(&s), true, now);
        let query = said.iter().rev().find_map(|m| match m {
            ClientMsg::Query { request, .. } => Some(*request),
            _ => None,
        });
        query.expect("a question")
    };
    let is_at = |page: &mut Moving, now: f64, along: f64| {
        let pose = page.pose(now).expect("another pose than before");
        let want = rolled(&s, along);
        for part in &want.moved {
            let drawn = pose.pose(part.node).copied().unwrap_or(Pose::STILL);
            for point in [AXLE, [266.0, 0.0, 5.0], [260.0, 6.0, 0.0]] {
                let (got, want) = (drawn.point(point), part.pose.point(point));
                let off = (0..3).map(|k| (got[k] - want[k]).abs()).fold(0.0, f64::max);
                assert!(off < 1e-9, "at {along} mm: {got:?}, not {want:?}");
            }
        }
    };
    let numbers = |stands: Stand| {
        Answer::Settled(Settled::Numbers {
            pins: BTreeMap::new(),
            joints: BTreeMap::new(),
            still: BTreeMap::new(),
            stands: Box::new(stands),
            other_side: false,
        })
    };
    let rail = RowOf::Joint {
        name: "rail".into(),
    };
    let request = ask(&mut page, 0.0);
    page.answer(&s, request, &Ok(Answer::Movable(geared(&s))), 0.0);

    // The other machine has been moved before, and its head has turned.
    let width = RowOf::Parameter {
        name: "width".into(),
    };
    page.row(&width, 4.0, false, 0.1);
    let request = ask(&mut page, 0.1);
    let mut head = stand(&s, 4.0, StandEnd::Reached, 0.0);
    head.turns = vec![2.0];
    page.answer(&s, request, &Ok(Answer::Stand(head.clone())), 0.2);
    page.rows_let_go();
    let request = ask(&mut page, 0.3);
    page.answer(&s, request, &Ok(numbers(head)), 0.4);
    page.pose(0.9);

    // 22 mm turn the gear by 210 degrees. The answer took 0.2 s, so the glide takes 0.15 s, the most.
    page.row(&rail, 22.0, false, 1.0);
    let request = ask(&mut page, 1.0);
    page.answer(&s, request, &Ok(Answer::Stand(rolled(&s, 22.0))), 1.2);
    is_at(&mut page, 1.275, 11.0);
    // Two thirds of the way the next answer comes, 0.1 s after the last one.
    page.row(&rail, 80.0, false, 1.28);
    let request = ask(&mut page, 1.28);
    page.answer(&s, request, &Ok(Answer::Stand(rolled(&s, 80.0))), 1.3);
    let from = 22.0 * 2.0 / 3.0;
    is_at(&mut page, 1.35, (from + 80.0) / 2.0);
    is_at(&mut page, 1.5, 80.0);

    // The numbers of the build, a little beside where it was let go. A pivot without a range is numbered within half a
    // turn, so they are two turns behind: nothing spins back for that. They come when a third of the last way is done.
    page.row(&rail, 110.0, false, 1.6);
    let request = ask(&mut page, 1.6);
    page.answer(&s, request, &Ok(Answer::Stand(rolled(&s, 110.0))), 1.8);
    page.rows_let_go();
    let request = ask(&mut page, 1.8);
    let mut stands = rolled(&s, 110.3);
    stands.turns[1] -= 2.0 * std::f64::consts::TAU;
    page.answer(&s, request, &Ok(numbers(stands)), 1.85);
    is_at(&mut page, 1.85 + 0.15 / 4.0, 90.0 + 20.3 / 4.0);
    is_at(&mut page, 2.05, 110.3);

    // Taken back: it is where the scene has it, and turns from there.
    page.put_back(2.1);
    assert!(!page.pose(2.1).expect("back").displaces());
    page.row(&rail, 40.0, false, 3.0);
    let request = ask(&mut page, 3.0);
    page.answer(&s, request, &Ok(Answer::Stand(rolled(&s, 40.0))), 3.2);
    is_at(&mut page, 3.275, 20.0);
}
