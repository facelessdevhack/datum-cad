//! Moving parts by hand: the child that does it, and the joints in the panel.

use super::tabs::Browser;
use super::*;
use crate::display::protocol::{JointOwn, REMARK};
use datum_core::joints::{JointName, JointValue, JointValues};
use datum_view_proto::{
    Answer, Assembly, ClientMsg, Joint, JointChange, JointEdit, JointPin, JointRow, Machine,
    MachineRow, Movable, Params, Pull, QueryError, RowOf, ServerMsg, Settle, Settled, Sight, Stand,
    StandEnd, Still, Way,
};
use tokio::task::JoinHandle;

/// The joint between the arm and part `number`, which the source puts at 10 deg.
fn joint(number: u32) -> Joint {
    let name = name(number);
    Joint {
        name: name.to_string(),
        assembly: name.assembly,
        copy: name.copy,
        copies: name.copies,
        members: name.members,
        number: name.number,
        source: None,
        position: Some(SourceRef::default()),
        own: Some(10.0),
        formula: None,
        unit: "deg".into(),
        unranged: false,
    }
}

fn name(number: u32) -> JointName {
    JointName {
        assembly: "robot".into(),
        copy: 1,
        copies: 1,
        members: ["arm".into(), "hand".into()],
        number,
        angular: true,
    }
}

/// Two joints, the first with a row; and the parameter `w` of the plate moves one too.
fn movable() -> Movable {
    let row = |of| MachineRow {
        of,
        unit: "deg".into(),
        value: 10.0,
        range: Some([-90.0, 90.0]),
        drawn: false,
        source: None,
    };
    let name = joint(1).name;
    Movable {
        machines: vec![Machine {
            rows: vec![
                row(RowOf::Joint { name }),
                row(RowOf::Parameter {
                    name: "plate.w".into(),
                }),
            ],
            joints: vec![joint(1), joint(2)],
            ..Machine::default()
        }],
    }
}

/// A session that shows a robot. `design`: its source.
async fn robot(design: &str, change: impl FnOnce(&mut SessionConfig)) -> Bench {
    let bench = Bench::with(change).await;
    bench.put("design.datum", design.as_bytes());
    let way = |node| Way {
        node,
        ..Way::default()
    };
    let scene = Scene {
        nodes: vec![
            node(None, NodeRole::Group, "robot", 1),
            node(Some(0), NodeRole::Part, "arm", 2),
            node(Some(0), NodeRole::Part, "hand", 3),
        ],
        assemblies: vec![Assembly {
            node: 0,
            ways: vec![way(1), way(2)],
            ..Assembly::default()
        }],
        ..Scene::default()
    };
    bench.put("scene.bin", &encode_scene(&scene).unwrap());
    bench.can_move(&movable());
    bench.motion("moves");
    bench.show().await;
    bench
}

/// No number of it can be tried.
const FIXED: &str = "fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n";

impl Bench {
    /// What the next child that moves parts does.
    fn motion(&self, script: &str) {
        self.put("motion.sh", script.as_bytes());
    }

    fn can_move(&self, movable: &Movable) {
        let answer = serde_json::to_vec(&Answer::Movable(movable.clone())).unwrap();
        self.put("movable.json", &answer);
    }

    fn movers(&self) -> Vec<i32> {
        let pids = std::fs::read_to_string(self.path("motion.pids")).unwrap_or_default();
        pids.lines().map(|l| l.parse().unwrap()).collect()
    }

    fn step(&self, build: u64, drag: u64) -> JoinHandle<Result<Answered, QueryError>> {
        tokio::spawn(self.session.query(Some(build), pull(drag)))
    }
}

fn pull(drag: u64) -> Query {
    Query::Pull(Pull {
        drag,
        node: 2,
        point: [0.0; 3],
        from: Vec::new(),
        sight: Sight {
            from: [0.0; 3],
            direction: [0.0, 1.0, 0.0],
            pixel: 0.1,
        },
    })
}

/// The process that made the step.
fn mover(answer: Answer) -> i32 {
    match answer {
        Answer::Stand(stand) => stand.left as i32,
        other => panic!("{other:?}"),
    }
}

async fn made(step: JoinHandle<Result<Answered, QueryError>>) -> Result<i32, QueryError> {
    soon(step).await.unwrap().map(|a| mover(a.answer))
}

async fn gone(child: i32) {
    soon(async {
        while alive(child) {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await;
}

// Value: protects=Esc, and a press right after letting go, cost no new compile of the design, and
// the answer nobody wants is not taken for the next one's; fails_when=a cancelled step kills the
// child or shifts the answers; seam=fake child at a pause point; no_claim=what a step answers.
#[tokio::test]
async fn a_cancelled_step_keeps_the_child() {
    let bench = robot(DESIGN, |_| {}).await;
    // (Each step at a pause point of its own.)
    bench.motion("n=0\nstep() { n=$((n + 1)); meet \"step$n\"; }\nmoves step");
    let [paused, again] = ["step1", "step2"].map(|name| bench.pause_point(name));
    let given_up = bench.step(1, 3);
    let held = paused.reached().await;
    given_up.abort();
    assert!(given_up.await.unwrap_err().is_cancelled());
    // One that is given up while it waits is not worked on at all.
    let never = bench.step(1, 4);
    let next = bench.step(1, 5);
    never.abort();
    held.release();
    again.reached().await.release();
    let child = made(next).await.unwrap();
    assert_eq!(bench.movers(), [child]);
}

// Value: protects=a step that hangs ends after its own limit, and the drag goes on with a new child
// as often as it takes; fails_when=it has the time of a build, or counts as a death; seam=fake child
// that never answers, a short limit; no_claim=how long a real step takes.
#[tokio::test]
async fn a_step_that_hangs_replaces_the_child() {
    let limit = Duration::from_millis(50);
    let bench = robot(DESIGN, |cfg| cfg.step_timeout = limit).await;
    let _never_let_go = bench.pause_point("step");
    for _ in 0..4 {
        bench.motion("moves meet step");
        let seconds = limit.as_secs_f64();
        let hung = made(bench.step(1, 1)).await;
        assert_eq!(hung, Err(QueryError::TimeLimit { seconds }));
    }
    let hung = bench.movers();
    assert_eq!(hung.len(), 4);
    assert!(hung.iter().all(|child| !alive(*child)));
}

// Value: protects=a child killed in the middle of a drag is started again, twice, and then the user
// hears that nothing can be moved any more and why; fails_when=it is started without end, or never;
// seam=fake child, a real kill.
#[tokio::test]
async fn a_child_that_dies_is_started_again_twice() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.motion(&format!(
        "echo lost >&2; echo '{REMARK}6 joints' >&2; moves meet step"
    ));
    let paused = bench.pause_point("step");
    for death in 1..=3 {
        let step = bench.step(1, 1);
        let _held = paused.reached().await;
        let child = *bench.movers().last().unwrap();
        // SAFETY: a child of this test.
        unsafe { libc::kill(child, libc::SIGKILL) };
        let why = made(step).await.unwrap_err().to_string();
        assert!(
            why.contains("the process that moves the parts died") && why.ends_with("it said: lost"),
            "{why}"
        );
        assert_eq!(bench.movers().len(), death);
    }
    let off = made(bench.step(1, 1)).await.unwrap_err().to_string();
    assert!(
        off.ends_with("died 3 times and is not started again; it said: lost"),
        "{off}"
    );
    assert_eq!(bench.movers().len(), 3);
    // The next build begins anew.
    bench.motion("moves");
    bench.show().await;
    assert!(made(bench.step(2, 1)).await.is_ok());
}

// Value: protects=parts of the build on screen can be moved while the next one arrives, as long as a
// tab refers to it, and no child outlives that; fails_when=the end of the next build ends the drag,
// or the child of an old build stays; seam=real sockets, fake child.
#[tokio::test]
async fn the_child_lives_as_long_as_a_tab_shows_its_build() {
    let bench = robot(DESIGN, |_| {}).await;
    let mut tab = Browser::connect(&bench).await;
    tab.say(&ClientMsg::RefersTo {
        builds: vec![1],
        scenes: vec![1],
    })
    .await;
    let first = ask(&mut tab, 1, 1).await.unwrap();
    bench.show().await;
    assert_eq!(ask(&mut tab, 2, 1).await, Ok(first));
    let second = ask(&mut tab, 3, 2).await.unwrap();
    assert_ne!(second, first);

    tab.say(&ClientMsg::RefersTo {
        builds: vec![2],
        scenes: vec![2],
    })
    .await;
    let stale = QueryError::StaleRef {
        built: 1,
        current: 2,
    };
    assert_eq!(ask(&mut tab, 4, 1).await, Err(stale));
    gone(first).await;
    assert_eq!(ask(&mut tab, 5, 2).await, Ok(second));
    drop(tab);
    gone(second).await;
}

async fn ask(tab: &mut Browser, request: u64, generation: u64) -> Result<i32, QueryError> {
    let query = pull(request);
    tab.say(&ClientMsg::Query {
        request,
        generation,
        query,
    })
    .await;
    let answer = tab.until(|msg| match msg {
        ServerMsg::Answer { request: r, result } if r == request => Some(result),
        _ => None,
    });
    answer.await.map(mover)
}

// Value: protects=a tab keeps the processes of the two scenes it can have, not of every build it
// names; fails_when=a long list keeps them all.
#[tokio::test]
async fn a_tab_keeps_two_processes_whatever_it_names() {
    let bench = robot(DESIGN, |_| {}).await;
    let mut tab = Browser::connect(&bench).await;
    let mut children = Vec::new();
    for build in 1..=3 {
        if build > 1 {
            bench.show().await;
        }
        tab.say(&ClientMsg::RefersTo {
            builds: (1..=build).collect(),
            scenes: (1..=build).collect(),
        })
        .await;
        children.push(ask(&mut tab, build, build).await.unwrap());
    }
    gone(children[0]).await;
    assert_eq!(ask(&mut tab, 4, 2).await, Ok(children[1]));
}

// Value: protects=numbers and nodes a page cannot have reach no child; fails_when=one is passed on.
#[tokio::test]
async fn numbers_that_are_none_start_no_child() {
    let bench = robot(DESIGN, |_| {}).await;
    let Query::Pull(good) = pull(1) else { panic!() };
    let mut nowhere = good.clone();
    nowhere.sight.direction = [0.0; 3];
    let mut far = good.clone();
    far.from = vec![vec![1e300]];
    let mut other = good;
    other.node = 3;
    let typed = Query::Settle(Settle {
        drag: 1,
        assembly: 0,
        from: Vec::new(),
        at: Vec::new(),
        typed: vec![(0, 1e300)],
    });
    for bad in [nowhere, far, other]
        .map(Query::Pull)
        .into_iter()
        .chain([typed])
    {
        let answer = soon(bench.session.query(Some(1), bad)).await;
        assert!(
            matches!(answer, Err(QueryError::Kernel { .. })),
            "{answer:?}"
        );
    }
    assert!(bench.movers().is_empty());
}

/// The joint rows as soon as `wanted` takes the panel.
async fn rows(tab: &mut Browser, wanted: impl Fn(&Params) -> bool) -> Vec<JointRow> {
    let panel = |msg| match msg {
        ServerMsg::Params { params: Some(p) } if wanted(&p) => Some(p.joints),
        _ => None,
    };
    tab.until(panel).await
}

fn give(number: u32, to: &str, built: u64) -> ClientMsg {
    let pin = match to {
        "" => None,
        "released" => Some(JointPin::Released),
        at => Some(JointPin::Position(at.into())),
    };
    ClientMsg::SetParams {
        pins: BTreeMap::new(),
        live: false,
        edited: Some(BTreeMap::new()),
        joints: BTreeMap::from([(
            joint(number).name,
            JointEdit {
                to: pin,
                built,
                still: None,
            },
        )]),
        pose: false,
    }
}

/// What the last build was given.
fn given(bench: &Bench) -> JointValues {
    match std::fs::read(bench.path("given.json")) {
        Ok(bytes) => serde_json::from_slice(&bytes).unwrap(),
        Err(_) => JointValues::default(),
    }
}

/// A build that keeps the positions it is given.
const KEEPS: &str = "rm -f \"$here/given.json\"\n\
     while [ $# -gt 0 ]; do [ \"$1\" != --joints ] || cp \"$2\" \"$here/given.json\"; shift; done\n\
     good";

async fn moved(bench: &Bench) {
    soon(bench.session.query(None, Query::Movable))
        .await
        .unwrap();
}

// Value: protects=a design without parameters has a panel as soon as its parts can be moved, each
// value reaches the build beside the parameters, the older tab does not undo what the newer one set,
// and Reset ends all; fails_when=a joint is taken for a parameter, or a tab's silence for "none".
#[tokio::test]
async fn two_tabs_put_joints_of_a_design_without_parameters() {
    let bench = robot(FIXED, |_| {}).await;
    bench.build(KEEPS);
    let mut one = Browser::connect(&bench).await;
    let none = |msg| matches!(msg, ServerMsg::Params { params: None }).then_some(());
    one.until(none).await;
    moved(&bench).await;
    let first = rows(&mut one, |_| true).await;
    assert_eq!(first.len(), 1);
    assert_eq!(
        (first[0].value, first[0].range),
        (Some(10.0), Some([-90.0, 90.0]))
    );
    let mut two = Browser::connect(&bench).await;

    one.say(&give(1, "37deg", 1)).await;
    let pinned = |p: &Params| p.joints.iter().filter(|r| r.pin.is_some()).count();
    rows(&mut two, |p| pinned(p) == 1).await;
    two.say(&give(2, "released", 1)).await;
    let both = rows(&mut one, |p| pinned(p) == 2).await;
    assert_eq!(both[1].pin, Some(JointPin::Released));
    let shown = bench.show().await;
    let turned = JointValue::Position(37f64.to_radians());
    let values = vec![(name(1), turned), (name(2), JointValue::Released)];
    assert_eq!(given(&bench), values.into());
    let mut tried: Vec<_> = shown.made_with.iter().map(|c| c.to.as_str()).collect();
    tried.sort_unstable();
    assert_eq!(tried, ["37deg", "released"]);

    one.say(&ClientMsg::ResetParams).await;
    rows(&mut two, |p| pinned(p) == 0).await;
    bench.show().await;
    assert!(given(&bench).0.is_empty());
}

// Value: protects=what is typed wrong stands in its row with the reason and builds nothing, a name
// of no joint is told to the tab, and what the source says itself is no value; fails_when=one of
// them starts a build or is swallowed.
#[tokio::test]
async fn a_position_that_is_none_is_refused_in_its_row() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    tab.say(&give(1, "3mm", 1)).await;
    let refused = rows(&mut tab, |p| p.joints.iter().any(|r| r.error.is_some())).await;
    assert!(
        refused[0].error.as_ref().unwrap().contains("Angle"),
        "{refused:?}"
    );
    tab.say(&give(7, "3deg", 1)).await;
    let told = |msg| match msg {
        ServerMsg::Failed { what, why } if what == "joint" => Some(why),
        _ => None,
    };
    assert!(tab.until(told).await.contains("nothing in the design"));
    tab.say(&give(1, "10deg", 1)).await;
    let own = rows(&mut tab, |p| p.heard == 3).await;
    assert_eq!((&own[0].pin, &own[0].error), (&None, &None));
    assert_eq!(bench.session.status().await.unwrap().build.generation, 1);
}

// Value: protects=the joint positions and parameter values of one release are taken together or
// not at all, and the tab hears why; fails_when=the position is held although an invalid parameter
// stopped the build, and moves the part at a later one.
#[tokio::test]
async fn a_release_beside_an_invalid_value_is_not_taken_at_all() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    let typed = |value: &str| ClientMsg::SetParams {
        pins: BTreeMap::from([("plate.w".into(), value.into())]),
        live: false,
        edited: Some(BTreeMap::from([("plate.w".into(), 1)])),
        joints: BTreeMap::new(),
        pose: false,
    };
    tab.say(&typed("3deg")).await;
    rows(&mut tab, |p| p.heard == 1).await;
    tab.say(&give(1, "37deg", 1)).await;
    let told = |msg| match msg {
        ServerMsg::Failed { what, why } if what == "joint" => Some(why),
        _ => None,
    };
    assert!(tab.until(told).await.contains("not taken"));
    let after = rows(&mut tab, |p| p.heard == 2).await;
    assert_eq!(after[0].pin, None);
    // The text is put right: nothing of the refused release comes with it.
    tab.say(&typed("30mm")).await;
    rows(&mut tab, |p| p.heard == 3).await;
    bench.show().await;
    assert!(given(&bench).0.is_empty());
}

// Value: protects=a refused release takes nothing, be it parameters, a joint or a value taken back,
// and the tab hears why, while what somebody typed stays in its row in red; fails_when=its numbers
// wait in the refused text and move the part once that is put right, or only a position is told.
#[tokio::test]
async fn a_refused_release_takes_nothing_whatever_it_moves() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    let change = |set: &[(&str, &str)], turned: &[(u32, &str)], pose| ClientMsg::SetParams {
        pins: pins(set),
        live: false,
        edited: Some(set.iter().map(|(name, _)| (name.to_string(), 1)).collect()),
        joints: (turned.iter())
            .map(|(number, to)| {
                let to = (!to.is_empty()).then(|| JointPin::Position(to.to_string()));
                (
                    joint(*number).name,
                    JointEdit {
                        to,
                        built: 1,
                        still: None,
                    },
                )
            })
            .collect(),
        pose,
    };
    tab.say(&change(&[], &[(1, "4deg")], true)).await;
    for (heard, refused) in (2..).zip([
        // Typed: the one that is wrong stays, the joint beside it is not taken.
        change(&[("plate.w", "3deg")], &[(2, "9deg")], false),
        change(&[("plate.h", "4mm")], &[], true),
        change(&[("plate.h", "4mm")], &[(2, "9deg")], true),
        change(&[], &[(1, "")], true),
    ]) {
        tab.say(&refused).await;
        let mut told = Vec::new();
        let (parameters, joints) = tab
            .until(|msg| match msg {
                ServerMsg::Failed { what, why } => {
                    told.push(format!("{what}: {why}"));
                    None
                }
                ServerMsg::Params { params: Some(p) } if p.heard == heard => {
                    let set = p.rows.into_iter().filter(|r| r.pin.is_some());
                    let set = set.map(|r| (r.name, r.pin.unwrap(), r.error.is_some()));
                    let turned = p.joints.into_iter().filter_map(|r| r.pin);
                    Some((set.collect::<Vec<_>>(), turned.collect::<Vec<_>>()))
                }
                _ => None,
            })
            .await;
        assert_eq!(told.len(), 1, "{refused:?}: {told:?}");
        assert!(told[0].starts_with("joint: the new position is not taken: "));
        let typed = ("plate.w".to_string(), "3deg".to_string(), true);
        assert_eq!(parameters, [typed], "{refused:?}");
        assert_eq!(joints, [JointPin::Position("4deg".into())], "{refused:?}");
    }
    tab.say(&change(&[("plate.w", "30mm")], &[], false)).await;
    rows(&mut tab, |p| p.heard == 6).await;
    let shown = bench.show().await;
    let tried: Vec<_> = shown.made_with.iter().map(|c| c.to.as_str()).collect();
    assert_eq!(tried, ["30mm", "4deg"]);
}

// Value: protects=a joint that a release only holds where it was keeps what another tab has given it
// or taken back since, and the tab is told, while the joint that was moved gets its position;
// fails_when=the page is behind, and the position it repeats counts as set by the user.
#[tokio::test]
async fn a_joint_that_is_only_held_keeps_what_another_tab_gave_it() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut one = Browser::connect(&bench).await;
    let mut two = Browser::connect(&bench).await;
    let pin = |to: &str| (!to.is_empty()).then(|| JointPin::Position(to.into()));
    for (heard, (has, page_has, taken)) in (1..).zip([
        ("5deg", "", false),
        ("5deg", "5deg", true),
        ("5deg", "5.0deg", true),
        ("", "5deg", false),
        ("", "", true),
        // The source says that.
        ("", "10deg", true),
    ]) {
        two.say(&give(2, has, 1)).await;
        rows(&mut two, |p| p.heard == heard).await;
        let edit = |to, still| JointEdit {
            to: pin(to),
            built: 1,
            still,
        };
        let turned = format!("{}deg", 30 + heard);
        let only_held = Some(Still { pin: pin(page_has) });
        let release = ClientMsg::SetParams {
            pins: BTreeMap::new(),
            live: false,
            edited: Some(BTreeMap::new()),
            joints: BTreeMap::from([
                (joint(1).name, edit(&turned, None)),
                (joint(2).name, edit("7deg", only_held)),
            ]),
            pose: true,
        };
        one.say(&release).await;
        let mut told = Vec::new();
        let after = one
            .until(|msg| match msg {
                ServerMsg::Failed { why, .. } => {
                    told.push(why);
                    None
                }
                ServerMsg::Params { params: Some(p) } if p.heard == heard => Some(p.joints),
                _ => None,
            })
            .await;
        let what = format!("{has:?} {page_has:?}: {told:?}");
        assert_eq!(after[0].pin, pin(&turned), "{what}");
        let second = after.get(1).and_then(|row| row.pin.clone());
        assert_eq!(second, pin(if taken { "7deg" } else { has }), "{what}");
        assert_eq!(told.len(), usize::from(!taken), "{what}");
        assert!(taken || told[0].contains("another value"), "{what}");
    }
}

// Value: protects=a reset sent from rows of before leaves the value another tab gave the joint that
// has the name now; fails_when=it is dropped.
#[tokio::test]
async fn a_stale_reset_keeps_the_newer_value() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    let shown = bench.show().await;
    let mut two = movable();
    two.machines[0].joints.iter_mut().for_each(|j| j.copies = 2);
    bench.can_move(&two);
    moved(&bench).await;
    tab.say(&give(1, "38deg", shown.asked)).await;
    rows(&mut tab, |p| p.joints[0].pin.is_some()).await;
    tab.say(&give(1, "", 1)).await;
    let after = rows(&mut tab, |p| p.heard == 2).await;
    assert_eq!(after[0].pin, Some(JointPin::Position("38deg".into())));
}

// Value: protects=a parameter that moves a joint has the joint's range as its slider;
// fails_when=the range is the usual one, from 0 to twice the value.
#[tokio::test]
async fn a_parameter_that_moves_a_joint_has_its_range() {
    let bench = robot(DESIGN, |_| {}).await;
    let mut tab = Browser::connect(&bench).await;
    let range = |msg| match msg {
        ServerMsg::Params { params: Some(p) } => {
            p.rows.iter().find(|r| r.name == "plate.w").map(|r| r.range)
        }
        _ => None,
    };
    assert_eq!(tab.until(range).await, Some([0.0, 40.0]));
    moved(&bench).await;
    assert_eq!(tab.until(range).await, Some([-90.0, 90.0]));
}

// Value: protects=a value whose joint the source has no more is dropped, and every tab hears it;
// one set on the rows of before is not given to another joint of that name; fails_when=it is used
// again, silently or for the wrong joint.
#[tokio::test]
async fn a_value_without_its_joint_is_dropped_with_a_message() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    let summary = Summary {
        gone: vec![name(1)],
        ..Summary::default()
    };
    bench.put("summary.json", &serde_json::to_vec(&summary).unwrap());
    tab.say(&give(1, "37deg", 1)).await;
    let told = |msg| match msg {
        ServerMsg::Failed { what, why } if what == "joint" => Some(why),
        _ => None,
    };
    assert!(tab.until(told).await.contains(&joint(1).name));
    bench.put(
        "summary.json",
        &serde_json::to_vec(&Summary::default()).unwrap(),
    );
    let shown = bench.show().await;
    assert!(shown.made_with.is_empty() && given(&bench).0.is_empty());

    // There are two robots now, and the first one is another one.
    let mut two = movable();
    two.machines[0].joints.iter_mut().for_each(|j| j.copies = 2);
    bench.can_move(&two);
    moved(&bench).await;
    tab.say(&give(1, "38deg", 1)).await;
    assert!(tab.until(told).await.contains("other joints now"));
    tab.say(&give(1, "38deg", shown.asked)).await;
    rows(&mut tab, |p| p.joints[0].pin.is_some()).await;
}

// Value: protects=after letting go the model ends at the last values, whether the scene from before
// comes before the next press or after it, and the press is answered by the same child;
// fails_when=the older build is shown last, or ends the child; seam=fake children at pause points.
#[tokio::test]
async fn both_orders_of_a_build_and_the_next_press_end_at_the_last_value() {
    for scene_first in [true, false] {
        let bench = robot(DESIGN, |_| {}).await;
        moved(&bench).await;
        let mut tab = Browser::connect(&bench).await;
        tab.say(&ClientMsg::RefersTo {
            builds: vec![1],
            scenes: vec![1],
        })
        .await;
        let child = ask(&mut tab, 1, 1).await.unwrap();
        bench.build(&format!("meet build\n{KEEPS}"));
        let paused = bench.pause_point("build");
        tab.say(&give(1, "20deg", 1)).await;
        let held = paused.reached().await;
        if scene_first {
            held.release();
            tab.until(|msg| match msg {
                ServerMsg::Build(b) => (b.shown == Some(2)).then_some(()),
                _ => None,
            })
            .await;
        }
        // Pressed again: the part that is held is one of the build the tab shows.
        assert_eq!(ask(&mut tab, 2, 1).await, Ok(child));
        bench.build(KEEPS);
        tab.say(&give(1, "30deg", 1)).await;
        let last = |msg| match msg {
            ServerMsg::Build(b) if b.shown == Some(3) => Some(b.tried),
            ServerMsg::Build(b) => {
                assert!(scene_first || b.shown == Some(1), "{b:?}");
                None
            }
            _ => None,
        };
        assert_eq!(tab.until(last).await[0].to, "30deg");
        let turned = JointValue::Position(30f64.to_radians());
        assert_eq!(given(&bench), vec![(name(1), turned)].into());
    }
}

// Value: protects=while a build runs and a second tab changes the same values, a press, a move, Esc,
// a press and a letting go end at what was let go last: the answer nobody waits for does not come,
// one child answers everything, and the other tab repeating its rows undoes nothing;
// fails_when=an older value wins, a cancelled step is answered, or letting go waits for the build;
// seam=real sockets, fake children at pause points.
#[tokio::test]
async fn letting_go_wins_over_a_running_build_and_another_tab() {
    let bench = robot(DESIGN, |_| {}).await;
    // (For the child that the next line starts: each step at a pause point of its own.)
    bench.motion("n=0\nstep() { n=$((n + 1)); meet \"step$n\"; }\nmoves step");
    let [pressed, again] = ["step1", "step2"].map(|name| bench.pause_point(name));
    moved(&bench).await;
    let mut one = Browser::connect(&bench).await;
    let w = |p: &Params| p.rows.iter().find(|r| r.name == "plate.w").cloned();
    let params = |msg| match msg {
        ServerMsg::Params { params: Some(p) } => w(&p),
        _ => None,
    };
    let since = one.until(params).await.since;
    one.say(&ClientMsg::RefersTo {
        builds: vec![1],
        scenes: vec![1],
    })
    .await;
    let mut two = Browser::connect(&bench).await;
    // `w` of the plate, and a joint beside it.
    let set = |w: &str, edited: bool, joint: Option<&str>| ClientMsg::SetParams {
        pins: pins(&[("plate.w", w)]),
        live: false,
        edited: Some(
            edited
                .then(|| ("plate.w".into(), since))
                .into_iter()
                .collect(),
        ),
        joints: (joint.into_iter())
            .map(|to| {
                let to = Some(JointPin::Position(to.into()));
                (
                    self::joint(1).name,
                    JointEdit {
                        to,
                        built: 1,
                        still: None,
                    },
                )
            })
            .collect(),
        pose: false,
    };

    // The other tab's change builds, and the build is held.
    bench.build(&format!("meet build\n{KEEPS}"));
    let build = bench.pause_point("build");
    two.say(&set("30mm", true, Some("20deg"))).await;
    let first_build = build.reached().await;

    // Press and move: the step is held in the child. Esc.
    let child = bench.movers()[0];
    let query = |request| ClientMsg::Query {
        request,
        generation: 1,
        query: pull(request),
    };
    one.say(&query(1)).await;
    let held = pressed.reached().await;
    one.say(&ClientMsg::Cancel { request: 1 }).await;
    // (Told what it does not know: the server has read the cancellation before this.)
    one.say(&give(7, "3deg", 1)).await;
    let told = |msg| match msg {
        ServerMsg::Failed { what, .. } => (what == "joint").then_some(()),
        ServerMsg::Answer { request, result } => panic!("{request}: {result:?}"),
        _ => None,
    };
    one.until(told).await;

    // Press again, and let go.
    one.say(&query(2)).await;
    held.release();
    again.reached().await.release();
    let answered = |wanted| {
        move |msg| match msg {
            ServerMsg::Answer { request, result } => {
                assert_eq!(request, wanted, "{result:?}");
                Some(result)
            }
            _ => None,
        }
    };
    assert_eq!(one.until(answered(2)).await.map(mover), Ok(child));
    let numbers = Settled::Numbers {
        pins: BTreeMap::from([("plate.w".into(), Some("25mm".into()))]),
        joints: BTreeMap::from([(joint(1).name, Some(JointPin::Position("40deg".into())))]),
        still: BTreeMap::new(),
        stands: Box::new(Stand {
            at: Vec::new(),
            moved: Vec::new(),
            values: Vec::new(),
            left: 0.0,
            squeezed: Vec::new(),
            pale: Vec::new(),
            turns: Vec::new(),
            end: StandEnd::Reached,
        }),
        other_side: false,
    };
    let answer = serde_json::to_vec(&Answer::Settled(numbers.clone())).unwrap();
    bench.put("settled.json", &answer);
    let settle = Query::Settle(Settle {
        drag: 2,
        assembly: 0,
        from: Vec::new(),
        at: Vec::new(),
        typed: Vec::new(),
    });
    one.say(&ClientMsg::Query {
        request: 3,
        generation: 1,
        query: settle,
    })
    .await;
    assert_eq!(one.until(answered(3)).await, Ok(Answer::Settled(numbers)));
    bench.build(KEEPS);
    one.say(&set("25mm", true, Some("40deg"))).await;
    drop(first_build);
    let ends = |p: &Params| {
        let pin = |to: &JointPin| *to == JointPin::Position("40deg".into());
        let joint = p.joints.iter().any(|r| r.pin.as_ref().is_some_and(pin));
        joint && w(p).is_some_and(|row| row.pin.as_deref() == Some("25mm"))
    };
    rows(&mut two, ends).await;
    // The other tab still shows its own rows and says them again, with nothing it has edited.
    two.say(&set("30mm", false, None)).await;
    two.say(&give(7, "3deg", 1)).await;
    let told = |msg| matches!(msg, ServerMsg::Failed { what, .. } if what == "joint").then_some(());
    two.until(told).await;
    let shown = bench.show().await;
    let mut tried: Vec<_> = shown.made_with.iter().map(|c| c.to.as_str()).collect();
    tried.sort_unstable();
    assert_eq!(tried, ["25mm", "40deg"]);
    let turned = JointValue::Position(40f64.to_radians());
    assert_eq!(given(&bench), vec![(name(1), turned)].into());
    let calls = bench.read("calls");
    let last = calls.lines().rfind(|l| l.starts_with("__display-build"));
    assert!(last.unwrap().contains("--set plate.w=25mm"), "{calls}");
    assert_eq!(bench.movers(), [child]);
}

// Value: protects=once the agent has got a position and shows its source, the source has the word;
// fails_when=the value goes on by itself, or a message of positions alone is taken for an empty one.
#[tokio::test]
async fn the_agent_gets_the_positions() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    tab.say(&give(1, "37deg", 1)).await;
    rows(&mut tab, |p| p.joints[0].pin.is_some()).await;
    let mut sent = message("values", 1);
    sent.text.clear();
    sent.picks.clear();
    sent.joints = vec![JointChange {
        joint: joint(1),
        to: JointPin::Position("37deg".into()),
    }];
    bench.session.send_message(sent).await.unwrap();
    soon(bench.session.inbox(Duration::ZERO))
        .await
        .unwrap()
        .confirm();
    bench.show().await;
    assert!(given(&bench).0.is_empty());
}

/// The user sends the joint `number` turned to `to`, and the agent gets it.
async fn sent(bench: &Bench, id: &str, number: u32, to: &str) {
    let mut message = message(id, 1);
    message.text.clear();
    message.picks.clear();
    message.joints = vec![JointChange {
        joint: joint(number),
        to: JointPin::Position(to.into()),
    }];
    bench.session.send_message(message).await.unwrap();
    soon(bench.session.inbox(Duration::ZERO))
        .await
        .unwrap()
        .confirm();
}

/// The build says the source puts joint 1 at `degrees`; `None`: the design has no such joint.
fn source_has(bench: &Bench, degrees: Option<f64>) {
    let own = degrees.map(|degrees| JointOwn {
        name: name(1),
        angular: true,
        position: Some(degrees.to_radians()),
        source: Some(SourceRef::default()),
    });
    let summary = Summary {
        joints: Some(own.into_iter().collect()),
        ..Summary::default()
    };
    bench.put("summary.json", &serde_json::to_vec(&summary).unwrap());
}

// Value: protects=the agent hears of a position it got and did not write, once, and nothing of one
// that is in the source; fails_when=show is silent about joints, or the build is not asked for the
// source's positions once no value is left to give it.
#[tokio::test]
async fn show_names_the_positions_the_source_does_not_have() {
    let bench = robot(DESIGN, |_| {}).await;
    bench.build(KEEPS);
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    for (id, source, missing) in [
        ("old", Some(10.0), Some((Some("10deg"), false))),
        ("written", Some(37.0), None),
        ("gone", None, Some((None, true))),
    ] {
        tab.say(&give(1, "37deg", 1)).await;
        rows(&mut tab, |p| p.joints[0].pin.is_some()).await;
        sent(&bench, id, 1, "37deg").await;
        source_has(&bench, source);
        let shown = bench.show().await;
        // Asked, although the build is given nothing.
        assert!(bench.path("given.json").exists() && given(&bench).0.is_empty());
        let said: Vec<_> = shown.not_taken.iter().collect();
        match missing {
            None => assert!(said.is_empty(), "{said:?}"),
            Some((has, gone)) => {
                assert_eq!(said.len(), 1, "{said:?}");
                assert_eq!(said[0].name, joint(1).name);
                assert_eq!((said[0].wanted.as_str(), said[0].gone), ("37deg", gone));
                assert_eq!(said[0].has.as_deref(), has);
            }
        }
        assert!(bench.show().await.not_taken.is_empty(), "said once");
        rows(&mut tab, |p| p.joints[0].pin.is_none()).await;
    }
}

// Value: protects=Save says how many positions of joints are not in the file; fails_when=they are
// left out without a word. (The panel of a part function, with a child that says it has joints.)
#[tokio::test]
async fn save_says_how_many_joint_values_are_not_in_the_file() {
    let bench = robot(DESIGN, |_| {}).await;
    let panel = Panel {
        function: Some("plate".into()),
        output: bench.path("tuned.gen.datum"),
        pins: pins(&[("w", "30mm")]),
    };
    let open = Open {
        panel: Some(panel),
        ..bench.plain()
    };
    bench.session.open(open).await.unwrap();
    let shown = bench.show().await;
    moved(&bench).await;
    let mut tab = Browser::connect(&bench).await;
    tab.say(&give(1, "37deg", shown.asked)).await;
    rows(&mut tab, |p| p.joints.iter().any(|r| r.pin.is_some())).await;
    soon(bench.session.save_params()).await.unwrap();
    let left_out = tab.until(|msg| match msg {
        ServerMsg::ParamsSaved {
            joints_left_out, ..
        } => Some(joints_left_out),
        _ => None,
    });
    assert_eq!(left_out.await, 1);
}

// Value: protects=the joint rows go with the joints: a design that emits no assembly any more is
// never asked what moves in it; fails_when=the rows of the last assembly stay in the panel.
#[tokio::test]
async fn the_rows_of_an_assembly_that_is_gone_go_with_it() {
    for design in [DESIGN, FIXED] {
        let bench = robot(design, |_| {}).await;
        moved(&bench).await;
        let mut tab = Browser::connect(&bench).await;
        rows(&mut tab, |p| !p.joints.is_empty()).await;
        let plate = Scene {
            nodes: vec![node(None, NodeRole::Part, "plate", 1)],
            ..Scene::default()
        };
        bench.put("scene.bin", &encode_scene(&plate).unwrap());
        bench.show().await;
        let gone = |msg| match msg {
            ServerMsg::Params { params } => {
                params.is_none_or(|p| p.joints.is_empty()).then_some(())
            }
            _ => None,
        };
        tab.until(gone).await;
    }
}

// Value: protects=an assembly in which nothing moves costs no process for as long as its build is on
// screen, and is still answered; fails_when=the child is kept, or a second one is started for the
// same question.
#[tokio::test]
async fn nothing_that_moves_keeps_no_child() {
    let bench = robot(DESIGN, |_| {}).await;
    let still = Movable {
        machines: vec![Machine::default()],
    };
    bench.can_move(&still);
    moved(&bench).await;
    let child = *bench.movers().last().unwrap();
    gone(child).await;
    moved(&bench).await;
    assert_eq!(bench.movers(), [child]);
}

// Value: protects=a pick that waits in a message keeps the files of its build, not a process that
// moves its parts; fails_when=every build somebody once picked in keeps a child.
#[tokio::test]
async fn a_build_that_a_tab_only_refers_to_keeps_no_child() {
    let bench = robot(DESIGN, |_| {}).await;
    let mut tab = Browser::connect(&bench).await;
    tab.say(&ClientMsg::RefersTo {
        builds: vec![1],
        scenes: vec![1],
    })
    .await;
    let first = ask(&mut tab, 1, 1).await.unwrap();
    bench.show().await;
    tab.say(&ClientMsg::RefersTo {
        builds: vec![1, 2],
        scenes: vec![2],
    })
    .await;
    gone(first).await;
}
