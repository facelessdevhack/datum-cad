//! Moving parts by hand: the pointer on a part, or the slider of a row, and the server's motion
//! child ([`datum_view_proto::moving`]).
//!
//! ```text
//!            grab, slider                   let go                  Numbers
//!  idle ────────────────► moving ─────────────────────► settling ───────────► building ──► idle
//!   ▲                      │ Pull / Move, one at a time    │ grabbed again          │ scene, or failed
//!   └──────────────────────┴── Esc: where it was grabbed ◄─┘                        │
//!   └───────────────────────────────────────────────────────────────────────────────┘
//! ```
//!
//! A part that is let go still comes to where the pointer was left, then its numbers are asked for.
//! Every machine goes this way by itself: while one is on its way another can be taken.
//!
//! The server keeps nothing of a drag: every question brings the coordinates it starts from. What
//! stands apart from the scene is an [`Arrangement`], as when parts are pulled apart, and it
//! glides from one answer to the next.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::TAU;
use std::sync::Arc;

use datum_view_proto::{
    read_from_file, Answer, Arrangement, ClientMsg, Coordinates, JointPin, Machine, MachineRow,
    Movable, MoveRow, Moves, PartMoves, Pull, Query, QueryError, RowOf, Scene, Settle, Settled,
    Sight, Stand, StandEnd,
};

use super::toasts::Tone;
use crate::viewport::{Grab, GrabStep};

/// So often the motion child of a build may fail and the page still asks on: the server starts it
/// again that often, then dragging is off.
const RESTARTS: u32 = 2;
/// Requests of this module have this bit, so they are not those of anybody else.
const MINE: u64 = 1 << 62;

/// The pointer rests this long before another way to stand is asked for, for a part that is still
/// further from it than a point of the screen.
const REST: f64 = 0.3;
/// The way there is shown in this long.
const WAY: f64 = 0.5;
/// A pose glides to the next for as long as the answer took, within these.
const GLIDE: [f64; 2] = [0.03, 0.15];
/// Nearer than this a row is at its value.
const THERE: f64 = 1e-6;
/// So many more steps at most after a part is let go: a step that stays `Underway` for ever must
/// not keep its numbers away.
const AFTER: u32 = 40;
/// And for a row, which has a number to get to: that is 44 turns, or 70 times the size of the
/// machine.
const AFTER_ROW: u32 = 200;
/// A step that took too long is asked for so many times more once the button is up.
const TOO_LATE: u32 = 2;

/// What an answer makes the app do.
#[derive(Debug)]
pub enum Effect {
    /// Build with these numbers, over the pins the panel has.
    Build {
        /// Whose numbers these are.
        machine: usize,
        numbers: Numbers,
        /// They put the linkage on its other side.
        other_side: bool,
    },
    Say(Tone, String),
}

/// The numbers of a pose, by name, as [`Settled::Numbers`] has them.
#[derive(Debug, Default)]
pub struct Numbers {
    pub pins: BTreeMap<String, Option<String>>,
    pub joints: BTreeMap<String, Option<JointPin>>,
    pub still: BTreeMap<String, Option<JointPin>>,
}

impl Numbers {
    /// Whether they say something of this row.
    fn have(&self, of: &RowOf) -> bool {
        match of {
            RowOf::Parameter { name } => self.pins.contains_key(name),
            RowOf::Joint { name } => self.joints.contains_key(name),
        }
    }
}

/// What the next build puts a row at that this drag leaves alone, as far as the page can know.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InForce {
    /// Somebody holds it there, or the source has this value.
    Value(f64),
    /// A formula or the other joints put it somewhere; in the newest build it was there.
    Follows(f64),
}

/// What a row of the panel has to know of the parts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RowSeen {
    /// Its slider moves parts.
    pub moves: bool,
    /// The value to show in place of the built one.
    pub value: Option<f64>,
    /// It stopped short of what was asked.
    pub at_end: bool,
}

#[derive(Debug)]
struct Asked {
    request: u64,
    kind: Kind,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Pull,
    OtherWay,
    Move,
}

#[derive(Debug)]
enum By {
    Pointer {
        /// The part that is held.
        node: u32,
        point: [f64; 3],
        sight: Sight,
        /// Since when the pointer has been there.
        rested: f64,
        /// Another way was asked for since it moved.
        tried: bool,
        /// The button is up: how many more steps it may take towards the pointer.
        after: Option<u32>,
    },
    Row {
        row: u32,
        value: f64,
        held: bool,
        /// Its numbers are not asked for before this: the next press of the key may follow.
        until: f64,
        /// How many more steps it may take once the button is up.
        after: u32,
    },
}

/// Where a drag started, for Esc.
#[derive(Debug, Default)]
struct Before {
    at: Option<Coordinates>,
    values: Option<Vec<f64>>,
    stands: Option<Stands>,
    led: BTreeMap<String, usize>,
    /// [`Moving::wanted`] of its rows.
    wanted: Vec<(u32, f64)>,
    /// It had been let go and not yet settled: where that drag began. The question is asked
    /// again.
    resettle: Option<Coordinates>,
}

#[derive(Debug)]
struct Drag {
    number: u64,
    by: By,
    before: Before,
    /// [`Settle::from`]. A drag whose numbers were never answered hands its own on to the next
    /// one of the machine: no build has had them yet.
    start: Coordinates,
    asked: Option<Asked>,
    /// The target changed since the last question.
    news: bool,
    /// So many questions for the present target took too long, one after the other.
    late: u32,
    /// How the last step ended.
    end: Option<StandEnd>,
    /// It left the part well away from the pointer.
    far: bool,
    /// The values at the start, to see which row changes most.
    from: Vec<f64>,
    /// The other way to stand, pose by pose, and when the next one is due.
    way: VecDeque<Stand>,
    each: f64,
    /// When the last answer came, or when the next pose of the way is due.
    next: f64,
}

#[derive(Debug)]
struct Settling {
    request: u64,
    start: Coordinates,
}

/// What of a machine is not as the scene has it.
#[derive(Clone, Debug, Default)]
struct Stands {
    parts: Arrangement,
    turns: Turns,
}

/// [`Stand::turns`]
type Turns = Vec<f64>;

/// How the whole view stands.
#[derive(Clone, Debug, Default)]
struct Posed {
    parts: Arrangement,
    /// Per machine. One that is not here is as the scene has it.
    turns: BTreeMap<usize, Turns>,
}

impl Posed {
    fn turn(&self, machine: usize, link: usize) -> f64 {
        let turns = self.turns.get(&machine);
        turns.and_then(|t| t.get(link)).copied().unwrap_or(0.0)
    }

    /// Part of the way to another one, from 0 to 1.
    fn toward(&self, to: &Posed, t: f64, machines: &[Machine]) -> Posed {
        let links = machines.iter().enumerate().flat_map(|(m, machine)| {
            let links = machine.glide.iter().enumerate();
            links.map(move |(k, link)| (link, to.turn(m, k) - self.turn(m, k)))
        });
        let turns = machines.iter().enumerate().map(|(m, machine)| {
            let at = |k| self.turn(m, k) + (to.turn(m, k) - self.turn(m, k)) * t;
            (m, (0..machine.glide.len()).map(at).collect())
        });
        Posed {
            turns: turns.collect(),
            parts: self.parts.toward_linked(&to.parts, t, links),
        }
    }
}

struct Glide {
    from: Posed,
    start: f64,
    over: f64,
}

impl Glide {
    /// How much of it is done.
    fn part(&self, now: f64) -> f64 {
        ((now - self.start) / self.over).clamp(0.0, 1.0)
    }
}

#[derive(Default)]
pub struct Moving {
    /// The question for what can be moved, and the build it is about.
    asked: Option<(u64, u64)>,
    /// The build `movable` or `why` is about.
    of: Option<u64>,
    movable: Option<Movable>,
    /// Why nothing can be moved in this build.
    why: Option<String>,
    /// How often the motion child of this build has failed.
    failed: u32,
    /// For every node: the machine and the part of it that it belongs to.
    part: Vec<Option<(usize, usize)>>,
    hands: Arc<BTreeSet<u32>>,
    requests: u64,
    drags_begun: u64,
    /// Per machine, where it is now, what its rows are, and what stands apart.
    at: BTreeMap<usize, Coordinates>,
    values: BTreeMap<usize, Vec<f64>>,
    stands: BTreeMap<usize, Stands>,
    /// By parameter, the machine it was changed in last. In the others only a build changes it.
    led: BTreeMap<String, usize>,
    glide: Option<Glide>,
    goal: Posed,
    /// Per machine, what moves it: the hand, which has one at most, or a row, and what was let go
    /// and is still on its way.
    drags: BTreeMap<usize, Drag>,
    /// By machine and row: what its field or slider was set to, until the numbers are there.
    wanted: BTreeMap<(usize, u32), f64>,
    /// Per machine, the question for its numbers.
    settling: BTreeMap<usize, Settling>,
    /// The panel's number of the change that was let go, until its build has come to an end.
    pending: Option<u64>,
    /// The row that stopped short.
    ended: Option<RowOf>,
    /// The arrangement the view was last given.
    shown: Arrangement,
    out: Vec<ClientMsg>,
}

impl Moving {
    /// A pointer has hold of a part.
    pub fn held(&self) -> bool {
        self.in_hand().is_some()
    }

    /// The machine a pointer has hold of.
    fn in_hand(&self) -> Option<usize> {
        let mut drags = self.drags.iter();
        let held = |d: &Drag| matches!(d.by, By::Pointer { after: None, .. });
        drags.find(|(_, d)| held(d)).map(|(machine, _)| *machine)
    }

    /// The machines of the parts that were let go and are still on their way to the pointer.
    fn coming(&self) -> impl Iterator<Item = (usize, &Drag)> {
        let comes = |d: &Drag| matches!(d.by, By::Pointer { after: Some(_), .. });
        let drags = self.drags.iter().map(|(machine, d)| (*machine, d));
        drags.filter(move |(_, d)| comes(d))
    }

    /// Another press: it stays where it has got to. But one whose last step took too long is not
    /// where it was let go, and goes on.
    pub fn pressed(&mut self) {
        let stays = self.coming().filter(|(_, d)| d.late == 0);
        for machine in stays.map(|(machine, _)| machine).collect::<Vec<_>>() {
            self.let_go(machine);
        }
    }

    /// Esc after letting go, and before its numbers were asked for: back to where it was taken,
    /// as while it is held. Of several the last one. Whether there was such a part.
    pub fn escape(&mut self, now: f64) -> bool {
        let coming = self.coming().max_by_key(|(_, d)| d.number);
        let coming = coming.map(|(machine, _)| machine);
        if let Some(machine) = coming {
            self.go_back(machine, now);
        }
        coming.is_some()
    }

    /// A scene that arrives now is not to be shown yet. `heard`: how many changes of the
    /// parameters the server has.
    pub fn holds_scene(&self, heard: u64) -> bool {
        let older = self.pending.is_some_and(|change| heard < change);
        !self.drags.is_empty() || !self.settling.is_empty() || older
    }

    /// Whether the scene that waits has nothing left to wait for.
    pub fn idle(&self) -> bool {
        self.drags.is_empty() && self.settling.is_empty() && self.pending.is_none()
    }

    /// Another scene is shown: all that was said of the old one is over.
    pub fn rebuilt(&mut self) {
        self.cancel_asked();
        *self = Moving {
            ended: self.ended.take(),
            requests: self.requests,
            drags_begun: self.drags_begun,
            out: std::mem::take(&mut self.out),
            ..Moving::default()
        };
    }

    /// Another design: nothing said of the last one holds.
    pub fn another_design(&mut self) {
        self.rebuilt();
        self.ended = None;
    }

    /// The connection is gone, and every question with it.
    pub fn lost(&mut self) {
        // The view stands as it was last told, so it has to be told that this is over.
        let shown = std::mem::take(&mut self.shown);
        self.another_design();
        self.shown = shown;
        self.out.clear();
    }

    fn cancel_asked(&mut self) {
        let steps = self.drags.values().filter_map(|d| d.asked.as_ref());
        let steps = steps.map(|a| a.request);
        let numbers = self.settling.values().map(|s| s.request);
        let requests = steps.chain(numbers).chain(self.asked.map(|a| a.0));
        let cancel = |request| ClientMsg::Cancel { request };
        self.out.extend(requests.map(cancel));
    }

    fn request(&mut self) -> u64 {
        self.requests += 1;
        MINE | self.requests
    }

    fn ask(&mut self, generation: u64, query: Query) -> u64 {
        let request = self.request();
        self.out.push(ClientMsg::Query {
            request,
            generation,
            query,
        });
        request
    }

    /// Where the machine stands now: what the last answer said, else as the scene has it.
    fn coordinates(&self, machine: usize) -> Coordinates {
        let home = || {
            self.movable
                .as_ref()
                .map(|m| m.machines[machine].home.clone())
        };
        self.at
            .get(&machine)
            .cloned()
            .or_else(home)
            .unwrap_or_default()
    }

    /// What the rows of a machine were set to.
    fn wanted_of(&self, machine: usize) -> Vec<(u32, f64)> {
        let wanted = self.wanted.range((machine, 0)..=(machine, u32::MAX));
        wanted.map(|(&(_, row), &value)| (row, value)).collect()
    }

    fn before(&self, machine: usize) -> Before {
        Before {
            at: self.at.get(&machine).cloned(),
            values: self.values.get(&machine).cloned(),
            stands: self.stands.get(&machine).cloned(),
            led: self.led.clone(),
            wanted: self.wanted_of(machine),
            resettle: None,
        }
    }

    /// A new drag of `machine`: a question of an earlier one is taken back. What was let go of
    /// another machine goes on by itself.
    fn begin(&mut self, machine: usize, by: By, now: f64) {
        let mut before = self.before(machine);
        // What was not settled yet: a row before this one, or a part that was let go.
        let drag = self.drags.remove(&machine);
        let drag = drag.map(|d| (d.asked.map(|a| a.request), d.start));
        let settling = self.settling.remove(&machine);
        let settling = settling.map(|s| (Some(s.request), s.start));
        for (request, start) in drag.into_iter().chain(settling) {
            self.cancel(request);
            before.resettle = Some(start);
        }
        let start = before.resettle.clone();
        let start = start.unwrap_or_else(|| self.coordinates(machine));
        self.drags_begun += 1;
        self.ended = None;
        let rows = self.movable.as_ref().map(|m| &m.machines[machine].rows);
        let built = || rows.into_iter().flatten().map(|r| r.value).collect();
        let from = before.values.clone().unwrap_or_else(built);
        let drag = Drag {
            number: self.drags_begun,
            by,
            before,
            start,
            asked: None,
            news: true,
            late: 0,
            end: None,
            far: false,
            from,
            way: VecDeque::new(),
            each: 0.0,
            next: now,
        };
        self.drags.insert(machine, drag);
    }

    fn cancel(&mut self, request: Option<u64>) {
        self.out
            .extend(request.map(|request| ClientMsg::Cancel { request }));
    }

    /// What the pointer does with a part.
    pub fn grab(&mut self, grab: Grab, now: f64) {
        match grab.step {
            GrabStep::Start | GrabStep::Flick => {
                let Some(&Some((machine, part))) = self.part.get(grab.node as usize) else {
                    return;
                };
                let Some(m) = self.movable.as_ref().map(|m| &m.machines[machine]) else {
                    return;
                };
                let node = m.parts[part].node;
                let by = By::Pointer {
                    node,
                    point: grab.point,
                    sight: grab.sight,
                    rested: now,
                    tried: false,
                    after: None,
                };
                self.begin(machine, by, now);
                // What the hand does goes before what a row was set to.
                self.set_no_more(machine);
                if grab.step == GrabStep::Flick {
                    self.release(machine, now);
                }
            }
            GrabStep::Held => self.sight(grab.sight, now),
            GrabStep::LetGo => {
                self.sight(grab.sight, now);
                if let Some(machine) = self.in_hand() {
                    self.release(machine, now);
                }
            }
            GrabStep::Back => {
                if let Some(machine) = self.in_hand() {
                    self.go_back(machine, now);
                }
            }
        }
    }

    fn sight(&mut self, to: Sight, now: f64) {
        let machine = self.in_hand();
        let Some(drag) = machine.and_then(|m| self.drags.get_mut(&m)) else {
            return;
        };
        let By::Pointer {
            sight,
            rested,
            tried,
            ..
        } = &mut drag.by
        else {
            return;
        };
        if *sight != to {
            *sight = to;
            *rested = now;
            *tried = false;
            (drag.news, drag.late) = (true, 0);
        }
    }

    /// The slider or field of a row was set to `value`, `by_key` with an arrow key.
    pub fn row(&mut self, of: &RowOf, value: f64, by_key: bool, now: f64) {
        if self.held() {
            return;
        }
        let until = if by_key { now + REST } else { now };
        let Some((machine, number)) = self.find_row(of) else {
            return;
        };
        let same = |d: &Drag| matches!(d.by, By::Row { row, .. } if row == number);
        if !self.drags.get(&machine).is_some_and(same) {
            // The row before is let go: its numbers come with those of this one, if both are of
            // one machine.
            let by = By::Row {
                row: number,
                value,
                held: true,
                until,
                after: AFTER_ROW,
            };
            self.begin(machine, by, now);
        }
        let Some(drag) = self.drags.get_mut(&machine) else {
            return;
        };
        if let By::Row {
            value: v,
            held,
            until: u,
            after,
            ..
        } = &mut drag.by
        {
            self.wanted.insert((machine, number), value);
            (*held, *u, *after) = (true, until, AFTER_ROW);
            // A slider says where the pointer is in every frame, also when the row cannot follow.
            if *v != value {
                *v = value;
                (drag.news, drag.late) = (true, 0);
                self.ended = None;
            }
        }
    }

    /// No button is down any more.
    pub fn rows_let_go(&mut self) {
        for drag in self.drags.values_mut() {
            if let By::Row { held, .. } = &mut drag.by {
                *held = false;
            }
        }
    }

    fn row_of(&self, machine: usize, row: u32) -> Option<&RowOf> {
        let m = self.movable.as_ref()?.machines.get(machine)?;
        Some(&m.rows.get(row as usize)?.of)
    }

    /// The row in the machine it was changed in last, else in the first one that has it.
    fn find_row(&self, of: &RowOf) -> Option<(usize, u32)> {
        let all = || self.rows_of(of);
        let led = match of {
            RowOf::Parameter { name } => self.led.get(name),
            RowOf::Joint { .. } => None,
        };
        let changed = |(m, row): &(usize, u32)| {
            let built = |b: f64| self.value(*m, *row).is_some_and(|v| (v - b).abs() > THERE);
            self.built(*m, *row).is_some_and(built)
        };
        let led = led.and_then(|led| all().find(|(m, _)| m == led));
        led.or_else(|| all().find(changed)).or_else(|| all().next())
    }

    /// Every machine with this row: one parameter can set joints in several.
    fn rows_of<'a>(&'a self, of: &'a RowOf) -> impl Iterator<Item = (usize, u32)> + 'a {
        let machines = self
            .movable
            .iter()
            .flat_map(|m| m.machines.iter().enumerate());
        machines.filter_map(|(m, machine)| {
            let row = machine.rows.iter().position(|r| r.of == *of)?;
            Some((m, row as u32))
        })
    }

    fn built(&self, machine: usize, row: u32) -> Option<f64> {
        let machine = self.movable.as_ref()?.machines.get(machine)?;
        Some(machine.rows.get(row as usize)?.value)
    }

    /// Where a row stands now.
    fn value(&self, machine: usize, row: u32) -> Option<f64> {
        let now = self.values.get(&machine).and_then(|v| v.get(row as usize));
        now.copied().or_else(|| self.built(machine, row))
    }

    /// The parts that move with a parameter that was changed in another machine: here they stand as
    /// before, and only the build puts them where they belong.
    fn left_behind(&self) -> Vec<u32> {
        let machines = self
            .movable
            .iter()
            .flat_map(|m| m.machines.iter().enumerate());
        let mut out = Vec::new();
        for (m, machine) in machines {
            let behind = |r: &u32| {
                let row = machine.rows.get(*r as usize);
                let shared = row.filter(|row| matches!(row.of, RowOf::Parameter { .. }));
                let led = shared.and_then(|row| self.find_row(&row.of));
                let led = led.filter(|(other, _)| *other != m);
                let there = led.and_then(|(other, row)| self.value(other, row));
                let here = self.value(m, *r);
                there.zip(here).is_some_and(|(a, b)| (a - b).abs() > THERE)
            };
            let behind: BTreeSet<u32> = (0..machine.rows.len() as u32).filter(behind).collect();
            let with = |part: &&PartMoves| match &part.moves {
                Moves::With { rows } => rows.iter().any(|r| behind.contains(r)),
                Moves::SetDown | Moves::Fixed => false,
            };
            out.extend(machine.parts.iter().filter(with).map(|part| part.node));
        }
        out
    }

    /// The button is up.
    fn release(&mut self, machine: usize, now: f64) {
        let Some(drag) = self.drags.get_mut(&machine) else {
            return;
        };
        if let By::Pointer { after, .. } = &mut drag.by {
            *after = Some(AFTER);
        }
        // Another way to stand is for a pointer that rests on a held part.
        let other_way = drag.asked.take_if(|a| a.kind == Kind::OtherWay);
        self.cancel(other_way.map(|a| a.request));
        self.step(machine, now);
    }

    /// Ask for the numbers of where it stands.
    fn let_go(&mut self, machine: usize) {
        let Some(drag) = self.drags.remove(&machine) else {
            return;
        };
        self.cancel(drag.asked.map(|a| a.request));
        self.settle(drag.number, machine, drag.start);
    }

    fn settle(&mut self, drag: u64, machine: usize, from: Coordinates) {
        let (Some(generation), Some(m)) = (self.of, &self.movable) else {
            return;
        };
        let Some(assembly) = m.machines.get(machine).map(|m| m.assembly) else {
            return;
        };
        let start = from.clone();
        let ask = Settle {
            drag,
            assembly,
            from,
            at: self.coordinates(machine),
            typed: self.wanted_of(machine),
        };
        let request = self.ask(generation, Query::Settle(ask));
        self.settling.insert(machine, Settling { request, start });
    }

    /// Esc: back to where it was taken.
    fn go_back(&mut self, machine: usize, now: f64) {
        let Some(drag) = self.drags.remove(&machine) else {
            return;
        };
        self.cancel(drag.asked.as_ref().map(|a| a.request));
        self.restore(machine, drag, now);
    }

    fn restore(&mut self, machine: usize, drag: Drag, now: f64) {
        let before = drag.before;
        put(&mut self.at, machine, before.at);
        put(&mut self.values, machine, before.values);
        put(&mut self.stands, machine, before.stands);
        self.led = before.led;
        self.set_no_more(machine);
        let wanted = before.wanted.into_iter();
        (self.wanted).extend(wanted.map(|(row, value)| ((machine, row), value)));
        self.stand_at(now, 0.0);
        if let Some(start) = before.resettle {
            self.settle(drag.number, machine, start);
        }
    }

    /// Everything of `machine` is where the scene has it.
    fn home(&mut self, machine: usize, now: f64) {
        self.set_no_more(machine);
        self.at.remove(&machine);
        self.values.remove(&machine);
        self.stands.remove(&machine);
        self.led.retain(|_, led| *led != machine);
        self.stand_at(now, 0.0);
    }

    /// What its rows were set to is over.
    fn set_no_more(&mut self, machine: usize) {
        self.wanted.retain(|&(m, _), _| m != machine);
    }

    /// The change that is waited for, if one was let go.
    pub fn pending(&self) -> Option<u64> {
        self.pending
    }

    pub fn wait_for(&mut self, change: u64) {
        self.pending = Some(change);
    }

    /// Nothing more is on its way for what was let go.
    pub fn wait_over(&mut self) {
        self.pending = None;
    }

    /// And no scene shows it: the parts go back to where the one on screen has them. A part that
    /// is held stays where it is, and that is where Esc takes it from now on.
    pub fn put_back(&mut self, now: f64) {
        self.wait_over();
        self.ended = None;
        // Unless that was never settled: then no build has had it, and Esc asks for it again.
        let settled = |d: &&mut Drag| d.before.resettle.is_none();
        for drag in self.drags.values_mut().filter(settled) {
            drag.before = Before::default();
        }
        let on_the_way = |m: &usize| self.drags.contains_key(m) || self.settling.contains_key(m);
        let still = self.at.keys().filter(|m| !on_the_way(m));
        let still: Vec<usize> = still.copied().collect();
        for machine in still {
            self.home(machine, now);
        }
    }

    /// The tool that is open shows its own arrangement: no part is held, and none stands apart.
    /// Whether one did.
    pub fn drop_pose(&mut self) -> bool {
        for drag in std::mem::take(&mut self.drags).into_values() {
            self.cancel(drag.asked.map(|a| a.request));
        }
        self.at.clear();
        self.values.clear();
        self.stands.clear();
        self.led.clear();
        self.glide = None;
        self.goal = Posed::default();
        std::mem::take(&mut self.shown).displaces()
    }

    /// Move there from where it is now, in `over` seconds.
    fn stand_at(&mut self, now: f64, over: f64) {
        let mut goal = Arrangement::default();
        for Stands { parts: stands, .. } in self.stands.values() {
            goal.moved.extend(&stands.moved);
            goal.squeezed.extend(&stands.squeezed);
            goal.pale.extend(&stands.pale);
        }
        goal.pale.extend(self.left_behind());
        goal.moved.sort_by_key(|m| m.node);
        goal.squeezed.sort_by_key(|s| s.node);
        goal.pale.sort_unstable();
        goal.pale.dedup();
        let turns = self.stands.iter().map(|(m, s)| (*m, s.turns.clone()));
        let goal = Posed {
            parts: goal,
            turns: turns.collect(),
        };
        self.glide = (over > 0.0).then(|| Glide {
            from: self.posed(now),
            start: now,
            over,
        });
        self.goal = goal;
    }

    /// A build counts turns anew: the whole ones by which its numbers differ from those `before` are no
    /// way that anything turns.
    fn count_anew(&mut self, machine: usize, before: &[f64]) {
        let Some(glide) = &mut self.glide else { return };
        let there = self.goal.turns.get(&machine).into_iter().flatten();
        let from = glide.from.turns.entry(machine).or_default();
        for ((from, before), there) in from.iter_mut().zip(before).zip(there) {
            *from += ((there - before) / TAU).round() * TAU;
        }
    }

    fn posed(&self, now: f64) -> Posed {
        let Some(glide) = &self.glide else {
            return self.goal.clone();
        };
        let machines = self.movable.as_ref().map_or(&[][..], |m| &m.machines);
        glide.from.toward(&self.goal, glide.part(now), machines)
    }

    /// How the view is to stand, if that is another way than it was last told.
    pub fn pose(&mut self, now: f64) -> Option<Arrangement> {
        let next = self.posed(now).parts;
        if self.glide.as_ref().is_some_and(|g| now - g.start >= g.over) {
            self.glide = None;
        }
        (next != self.shown).then(|| {
            self.shown = next.clone();
            next
        })
    }

    /// How the view was last told to stand.
    #[cfg(test)]
    pub fn shown_pose(&self) -> &Arrangement {
        &self.shown
    }

    /// The next frame at which something happens without anything arriving.
    pub fn wake(&self, now: f64) -> Option<f64> {
        if self.glide.is_some() {
            return Some(0.0);
        }
        let due = self.drags.values().filter_map(|d| d.wake(now));
        due.min_by(f64::total_cmp)
    }

    /// Ask what is due: what can be moved in the build on screen, and the next step of a drag.
    pub fn say(&mut self, scene: Option<&Scene>, online: bool, now: f64) -> Vec<ClientMsg> {
        let scene = scene.filter(|s| !s.assemblies.is_empty());
        if let (Some(scene), true) = (scene, online) {
            let known = self.of == Some(scene.generation);
            if !known && self.asked.is_none() {
                let request = self.ask(scene.generation, Query::Movable);
                self.asked = Some((request, scene.generation));
            }
        }
        if online {
            let all: Vec<usize> = self.drags.keys().copied().collect();
            for machine in all {
                self.step(machine, now);
            }
        }
        std::mem::take(&mut self.out)
    }

    fn step(&mut self, machine: usize, now: f64) {
        let Some(generation) = self.of else { return };
        let Some(mut drag) = self.drags.remove(&machine) else {
            return;
        };
        if !drag.way.is_empty() {
            if now >= drag.next {
                drag.next = now + drag.each;
                if let Some(stand) = drag.way.pop_front() {
                    self.take(machine, stand, now, drag.each.min(GLIDE[1]));
                }
            }
            // The pointer has moved on: from the pose it has got to.
            if drag.news {
                drag.way.clear();
            } else if !drag.way.is_empty() {
                self.drags.insert(machine, drag);
                return;
            }
        }
        if drag.asked.is_none() {
            let from = self.coordinates(machine);
            let ask = drag.goes_on();
            let query = match &drag.by {
                By::Pointer {
                    node,
                    point,
                    sight,
                    rested,
                    after,
                    ..
                } => {
                    let pull = Pull {
                        drag: drag.number,
                        node: *node,
                        point: *point,
                        from,
                        sight: *sight,
                    };
                    if ask && *after != Some(0) {
                        Some((Kind::Pull, Query::Pull(pull)))
                    } else if drag.may_try_another() && now - rested >= REST {
                        Some((Kind::OtherWay, Query::OtherWay(pull)))
                    } else {
                        None
                    }
                }
                By::Row { row, value, .. } => {
                    let assembly = self.movable.as_ref().map(|m| m.machines[machine].assembly);
                    assembly.filter(|_| ask).map(|assembly| {
                        let ask = MoveRow {
                            drag: drag.number,
                            assembly,
                            row: *row,
                            value: *value,
                            from,
                        };
                        (Kind::Move, Query::Move(ask))
                    })
                }
            };
            if let Some((kind, query)) = query {
                match &mut drag.by {
                    By::Pointer { tried, after, .. } => {
                        *tried |= kind == Kind::OtherWay;
                        *after = after.map(|n| n - 1);
                    }
                    By::Row { held, after, .. } => *after = after.saturating_sub(u32::from(!*held)),
                }
                drag.news = false;
                let request = self.ask(generation, query);
                drag.asked = Some(Asked { request, kind });
            }
        }
        // Nothing was asked: there is nothing further to come to.
        let done = drag.asked.is_none()
            && match drag.by {
                By::Pointer { after, .. } => after.is_some(),
                By::Row { held, until, .. } => !held && !drag.news && now >= until,
            };
        self.drags.insert(machine, drag);
        if done {
            self.let_go(machine);
        }
    }

    /// Where a step has got to.
    fn take(&mut self, machine: usize, stand: Stand, now: f64, over: f64) {
        let rows = self.movable.as_ref().map(|m| &m.machines[machine].rows);
        for ((row, of), new) in (0..).zip(rows.into_iter().flatten()).zip(&stand.values) {
            let changed = |old: f64| (old - new).abs() > THERE;
            if let (RowOf::Parameter { name }, true) =
                (&of.of, self.value(machine, row).is_some_and(changed))
            {
                self.led.insert(name.clone(), machine);
            }
        }
        self.at.insert(machine, stand.at);
        self.values.insert(machine, stand.values);
        let stands = Stands {
            parts: Arrangement {
                moved: stand.moved,
                squeezed: stand.squeezed,
                pale: stand.pale,
                ..Arrangement::default()
            },
            turns: stand.turns,
        };
        self.stands.insert(machine, stands);
        self.stand_at(now, over);
    }

    /// An answer. `None`: it was to a question of somebody else.
    pub fn answer(
        &mut self,
        scene: &Scene,
        request: u64,
        result: &Result<Answer, QueryError>,
        now: f64,
    ) -> Option<Option<Effect>> {
        if request & MINE == 0 {
            return None;
        }
        if self.asked.is_some_and(|a| a.0 == request) {
            let generation = self.asked.take().map(|a| a.1);
            match result {
                Ok(Answer::Movable(m)) => {
                    self.of = generation;
                    self.sort(scene, m.clone());
                }
                // Gone at the server, and it will not come back: not asked again while its
                // scene is on screen.
                Err(QueryError::StaleRef { .. } | QueryError::NoScene) => self.of = generation,
                Ok(_) => {}
                Err(e) if !self.again(e) => {
                    self.of = generation;
                    self.why = Some(e.to_string());
                }
                // Asked once more.
                Err(_) => {}
            }
        } else if let Some(machine) = self.settles(request) {
            return Some(self.settled(machine, result, now));
        } else if let Some(machine) = self.steps(request) {
            return Some(self.stood(machine, result, now));
        }
        // Of a drag that is over: nothing.
        Some(None)
    }

    /// The machine whose numbers were asked for with this.
    fn settles(&self, request: u64) -> Option<usize> {
        let mut all = self.settling.iter();
        all.find(|(_, s)| s.request == request).map(|(m, _)| *m)
    }

    /// The machine whose next step was asked for with this.
    fn steps(&self, request: u64) -> Option<usize> {
        let asked = |d: &Drag| d.asked.as_ref().is_some_and(|a| a.request == request);
        let mut all = self.drags.iter();
        all.find(|(_, d)| asked(d)).map(|(m, _)| *m)
    }

    fn settled(
        &mut self,
        machine: usize,
        result: &Result<Answer, QueryError>,
        now: f64,
    ) -> Option<Effect> {
        let start = self.settling.remove(&machine)?.start;
        match result {
            // It stands where it was taken: in the scene, or where an earlier drag has put it and
            // the build for that is still to come.
            Ok(Answer::Settled(Settled::Unchanged)) => {
                let scene = self.movable.as_ref();
                let scene = scene.is_none_or(|m| m.machines[machine].home == start);
                match scene || self.pending.is_none() {
                    true => self.home(machine, now),
                    false => self.set_no_more(machine),
                }
                None
            }
            Ok(Answer::Settled(Settled::Numbers {
                pins,
                joints,
                still,
                stands,
                other_side,
            })) => {
                self.set_no_more(machine);
                let before = self.goal.turns.get(&machine).cloned().unwrap_or_default();
                self.take(machine, (**stands).clone(), now, GLIDE[1]);
                self.count_anew(machine, &before);
                Some(Effect::Build {
                    machine,
                    numbers: Numbers {
                        pins: pins.clone(),
                        joints: joints.clone(),
                        still: still.clone(),
                    },
                    other_side: *other_side,
                })
            }
            Ok(Answer::Settled(Settled::Refused { diagnostics })) => {
                self.home(machine, now);
                let why = diagnostics.first().map_or("", |d| d.message.as_str());
                let text = format!("The design does not build like that: {why}");
                Some(Effect::Say(Tone::Bad, text))
            }
            Err(QueryError::StaleRef { .. } | QueryError::NoScene) | Ok(_) => {
                self.home(machine, now);
                None
            }
            Err(e) => Some(self.broke(machine, e, now)),
        }
    }

    /// The rows of a machine that stand elsewhere than what is `in_force` puts them, but for those
    /// that have just got `numbers`: what each is called and where it will be. Somebody has set them
    /// or taken their value back since, and the build shows them there.
    pub fn elsewhere(
        &self,
        machine: usize,
        numbers: &Numbers,
        in_force: impl Fn(&RowOf) -> Option<InForce>,
    ) -> Vec<String> {
        let (Some(m), Some(values)) = (&self.movable, self.values.get(&machine)) else {
            return Vec::new();
        };
        let rows = &m.machines[machine].rows;
        let left = rows
            .iter()
            .zip(values)
            .filter(|(r, _)| !numbers.have(&r.of));
        let elsewhere = left.filter_map(|(row, stands)| {
            let is_at = |at: f64| {
                let way = match row.unit.as_str() {
                    "deg" => (at - stands + 180.0).rem_euclid(360.0) - 180.0,
                    _ => at - stands,
                };
                way.abs() < step(&row.unit)
            };
            let to = match in_force(&row.of)? {
                InForce::Value(to) => to,
                // What has moved here may have moved with that.
                InForce::Follows(to) if is_at(row.value) => to,
                InForce::Follows(_) => return None,
            };
            (!is_at(to)).then(|| format!("{} at {}", called(row, rows), amount(to, &row.unit)))
        });
        elsewhere.collect()
    }

    /// Whether the server has another child for the next question after this failure.
    fn again(&mut self, e: &QueryError) -> bool {
        self.failed += 1;
        matches!(e, QueryError::Kernel { .. }) && self.failed <= RESTARTS
    }

    /// The motion child failed: what was moved goes back, and if it cannot go on, no part is moved
    /// in this build any more.
    fn broke(&mut self, machine: usize, e: &QueryError, now: f64) -> Effect {
        if self.again(e) {
            self.home(machine, now);
            return Effect::Say(Tone::Bad, format!("The part could not be moved: {e}"));
        }
        self.why = Some(e.to_string());
        self.hands = Arc::default();
        // Nor does what is on its way get any further.
        self.cancel_asked();
        let steps = std::mem::take(&mut self.drags).into_keys();
        let numbers = std::mem::take(&mut self.settling).into_keys();
        for machine in steps.chain(numbers).chain([machine]) {
            self.home(machine, now);
        }
        self.movable = None;
        self.part.clear();
        Effect::Say(Tone::Bad, format!("Parts cannot be moved: {e}"))
    }

    /// The answer to a step of `machine`.
    fn stood(
        &mut self,
        machine: usize,
        result: &Result<Answer, QueryError>,
        now: f64,
    ) -> Option<Effect> {
        let mut drag = self.drags.remove(&machine)?;
        let asked = drag.asked.take()?;
        match result {
            Ok(Answer::Stand(stand)) if asked.kind != Kind::OtherWay => {
                drag.end = Some(stand.end.clone());
                drag.late = 0;
                drag.far = matches!(drag.by, By::Pointer { sight, .. } if stand.left > sight.pixel);
                if let By::Row { row, .. } = drag.by {
                    let stopped = matches!(stand.end, StandEnd::Stopped { .. });
                    if stopped && stand.left > THERE && !drag.news {
                        self.ended = self.row_of(machine, row).cloned();
                    }
                }
                let over = (now - drag.next).clamp(GLIDE[0], GLIDE[1]);
                drag.next = now;
                self.take(machine, stand.clone(), now, over);
                if matches!(drag.by, By::Row { .. }) && drag.is_spent() && drag.goes_on() {
                    return Some(self.gives_up(machine, drag, "it is too far away", now));
                }
            }
            Ok(Answer::OtherWay { way }) if asked.kind == Kind::OtherWay => {
                drag.way = way.iter().cloned().collect();
                drag.each = WAY / way.len().max(1) as f64;
                drag.next = now;
                // From where it gets to, one more step.
                if !way.is_empty() {
                    drag.end = Some(StandEnd::Underway);
                }
            }
            // The child is replaced; the drag goes on with the next question.
            Err(e @ QueryError::TimeLimit { .. }) => {
                drag.end = None;
                drag.late += u32::from(asked.kind != Kind::OtherWay);
                let last = drag.late > TOO_LATE || drag.is_spent();
                if drag.is_free() && !drag.news && last {
                    return Some(self.gives_up(machine, drag, &e.to_string(), now));
                }
            }
            Err(QueryError::StaleRef { .. } | QueryError::NoScene) | Ok(_) => {
                self.restore(machine, drag, now);
                return None;
            }
            Err(e) => return Some(self.broke(machine, e, now)),
        }
        self.drags.insert(machine, drag);
        None
    }

    /// It does not get to where it was let go or set to. Where it is by now nobody wants it, so it
    /// goes back to where it was taken.
    fn gives_up(&mut self, machine: usize, drag: Drag, why: &str, now: f64) -> Effect {
        let to = match drag.by {
            By::Row { row, value, .. } => {
                let machine = self.movable.as_ref().map(|m| &m.machines[machine]);
                let row = machine.and_then(|m| Some((m.rows.get(row as usize)?, &m.rows)));
                row.map(|(row, all)| format!("{} {}", called(row, all), amount(value, &row.unit)))
            }
            By::Pointer { .. } => None,
        };
        let to = to.unwrap_or_else(|| "The part".into());
        self.restore(machine, drag, now);
        Effect::Say(Tone::Bad, format!("{to} could not be reached: {why}"))
    }

    /// Which node belongs to which part, and which of them move.
    fn sort(&mut self, scene: &Scene, movable: Movable) {
        let listed: BTreeMap<u32, (usize, usize)> = (movable.machines.iter().enumerate())
            .flat_map(|(m, machine)| {
                let parts = machine.parts.iter().enumerate();
                parts.map(move |(p, part)| (part.node, (m, p)))
            })
            .collect();
        self.part = scene.nearest(|n| listed.get(&n).copied());
        let moves = |at: &Option<(usize, usize)>| {
            at.is_some_and(|(m, p)| {
                matches!(movable.machines[m].parts[p].moves, Moves::With { .. })
            })
        };
        let hands = (0u32..).zip(&self.part).filter(|(_, at)| moves(at));
        self.hands = Arc::new(hands.map(|(n, _)| n).collect());
        self.movable = Some(movable);
    }

    /// The nodes a left drag moves.
    pub fn hands(&self) -> Arc<BTreeSet<u32>> {
        self.hands.clone()
    }

    /// The part a node belongs to, if that one moves.
    pub fn part(&self, node: u32) -> Option<u32> {
        let (m, p) = self
            .hands
            .contains(&node)
            .then(|| self.part[node as usize])??;
        Some(self.movable.as_ref()?.machines[m].parts[p].node)
    }

    /// The part that is held.
    pub fn holding(&self) -> Option<u32> {
        match self.drags.get(&self.in_hand()?)?.by {
            By::Pointer { node, .. } => Some(node),
            By::Row { .. } => None,
        }
    }

    /// What is said beside the pointer while a part is held.
    pub fn note(&self) -> Option<String> {
        let at = self.in_hand()?;
        let drag = self.drags.get(&at)?;
        let node = self.holding()?;
        if let Some(StandEnd::Stopped { by }) = &drag.end {
            if let Some(limit) = by.first() {
                let at = amount(limit.value, &limit.unit);
                return Some(format!("end of its range: {at}"));
            }
        }
        let machine = &self.movable.as_ref()?.machines[at];
        let &(_, part) = self.part.get(node as usize)?.as_ref()?;
        let Moves::With { rows } = &machine.parts.get(part)?.moves else {
            return None;
        };
        let now = self.values.get(&at)?;
        let change = |i: u32| {
            let i = i as usize;
            let range = machine.rows.get(i).and_then(|r| r.range);
            let size = range.map_or(1.0, |[a, b]| (b - a).max(1e-9));
            let was = drag.from.get(i)?;
            Some((now.get(i)? - was).abs() / size)
        };
        let change = |i| change(i).unwrap_or(0.0);
        let parameter = |i: &u32| {
            let row = machine.rows.get(*i as usize);
            matches!(row.map(|r| &r.of), Some(RowOf::Parameter { .. }))
        };
        // The parameters of the design are what one knows; else the joint that goes furthest.
        let mut said: Vec<u32> = rows.iter().copied().filter(parameter).collect();
        if said.is_empty() {
            let most = rows.iter().copied();
            said.extend(most.max_by(|a, b| change(*a).total_cmp(&change(*b))));
        }
        let one = |i: u32| {
            let row = machine.rows.get(i as usize)?;
            let value = now.get(i as usize)?;
            let name = called(row, &machine.rows);
            Some(format!("{name} {}", amount(*value, &row.unit)))
        };
        let said: Vec<String> = said.into_iter().filter_map(one).collect();
        let text = said.join(", ");
        let further = matches!(&drag.end, Some(StandEnd::Stopped { by }) if by.is_empty());
        match further && !text.is_empty() {
            true => Some(format!("{text}, cannot go further")),
            false => Some(text).filter(|t| !t.is_empty()),
        }
    }

    /// What Details say about how the node moves.
    pub fn details(&self, node: u32) -> Option<String> {
        if let Some(why) = &self.why {
            return Some(format!("Parts cannot be moved: {why}"));
        }
        let &(m, p) = self.part.get(node as usize)?.as_ref()?;
        let machine = &self.movable.as_ref()?.machines[m];
        Some(match &machine.parts.get(p)?.moves {
            Moves::Fixed => "fixed".into(),
            Moves::SetDown => "set down on another part, so it has no way of its own".to_owned(),
            Moves::With { rows } => {
                let one = |i: &u32| {
                    let row = machine.rows.get(*i as usize)?;
                    let name = called(row, &machine.rows);
                    // `0 … 9.28 mm`: a range is read, not measured.
                    let short = |v: f64| (v * 100.0).round() / 100.0 + 0.0;
                    Some(match row.range {
                        Some([lo, hi]) => {
                            let unit = match row.unit.as_str() {
                                "deg" => "°".to_owned(),
                                unit => format!(" {unit}"),
                            };
                            format!("{name}, {} … {}{unit}", short(lo), short(hi))
                        }
                        None => name,
                    })
                };
                let rows: Vec<String> = rows.iter().filter_map(one).collect();
                format!("moves with {}", rows.join("; "))
            }
        })
    }

    /// What a row of the panel shows, and whether its slider moves parts.
    pub fn row_seen(&self, of: &RowOf) -> RowSeen {
        let Some((machine, row)) = self.find_row(of) else {
            return RowSeen::default();
        };
        // What was asked for of this row, and whether it is still on its way there.
        let drag = self.drags.get(&machine);
        let asked = drag.and_then(|d| match d.by {
            By::Row {
                row: r,
                value,
                held,
                ..
            } if r == row => Some((value, held || d.asked.is_some() || d.goes_on())),
            _ => None,
        });
        let at_end = self.ended.as_ref() == Some(of);
        let unit = (self.movable.as_ref()).map(|m| &m.machines[machine].rows[row as usize].unit);
        let stands = self.values.get(&machine);
        let stands = stands.and_then(|v| v.get(row as usize).copied());
        // As it is rounded when it is let go, with all its digits it would jitter; and as it was set
        // where it got there.
        let wanted = self.wanted.get(&(machine, row)).copied();
        let stands = stands.map(|v| match wanted.filter(|w| (v - w).abs() <= THERE) {
            Some(wanted) => wanted,
            None => rounded(v, unit.map_or("", |u| u)),
        });
        // Until it is there it shows what is asked for, from which the next press of a key goes on,
        // and what it got to where that is less.
        let value = match asked {
            Some((value, true)) if !at_end => Some(value),
            _ => stands.or(asked.map(|a| a.0)),
        };
        RowSeen {
            moves: true,
            value,
            at_end,
        }
    }
}

impl Drag {
    /// The button is up: the hand gives it no other place to go to.
    fn is_free(&self) -> bool {
        match self.by {
            By::Pointer { after, .. } => after.is_some(),
            By::Row { held, .. } => !held,
        }
    }

    /// It has taken all the steps it may take once the button is up.
    fn is_spent(&self) -> bool {
        match self.by {
            By::Pointer { after, .. } => after == Some(0),
            By::Row { after, .. } => after == 0,
        }
    }

    /// There is another step to ask for: the last one did not get there, or it took too long. While
    /// the button is down that one is not asked for again before the hand moves.
    fn goes_on(&self) -> bool {
        let underway = self.end == Some(StandEnd::Underway);
        self.news || underway || (self.is_free() && self.late > 0)
    }

    /// The next frame at which something happens without anything arriving.
    fn wake(&self, now: f64) -> Option<f64> {
        if !self.way.is_empty() {
            return Some((self.next - now).max(0.0));
        }
        match &self.by {
            By::Pointer { rested, .. } if self.may_try_another() => {
                Some((rested + REST - now).max(0.0))
            }
            By::Row {
                held: false, until, ..
            } if self.asked.is_none() => Some((until - now).max(0.0)),
            _ => None,
        }
    }

    /// The pointer pulls at something that does not come.
    fn may_try_another(&self) -> bool {
        let stopped = matches!(self.end, Some(StandEnd::Stopped { .. }));
        stopped
            && self.far
            && !self.news
            && self.asked.is_none()
            && matches!(
                self.by,
                By::Pointer {
                    tried: false,
                    after: None,
                    ..
                }
            )
    }
}

fn put<T>(map: &mut BTreeMap<usize, T>, at: usize, value: Option<T>) {
    match value {
        Some(value) => map.insert(at, value),
        None => map.remove(&at),
    };
}

/// `9.28 mm`, `37.00°`.
fn amount(value: f64, unit: &str) -> String {
    // A value that rounds to nothing has no sign.
    let value = (value * 100.0).round() / 100.0 + 0.0;
    match unit {
        "deg" => format!("{value:.2}°"),
        "" => format!("{value:.2}"),
        unit => format!("{value:.2} {unit}"),
    }
}

/// What Details say of a part in an assembly without a single joint or bolt: there is nothing to
/// ask the server about.
pub fn unjoined(scene: &Scene, node: u32) -> Option<String> {
    let part = scene.part_of(node)?;
    let above = scene.path(part);
    let assembled = above
        .iter()
        .any(|&n| scene.nodes[n as usize].kind == "assembly");
    if !assembled || scene.assemblies.iter().any(|a| above.contains(&a.node)) {
        return None;
    }
    // Parents come before what is below them.
    let mut of_part = BTreeSet::from([part]);
    for (n, node) in (0u32..).zip(&scene.nodes).skip(part as usize + 1) {
        if node.parent.is_some_and(|p| of_part.contains(&p)) {
            of_part.insert(n);
        }
    }
    let from_file = |n: &u32| read_from_file(&scene.nodes[*n as usize].kind);
    Some(match of_part.iter().any(from_file) {
        true => "fixed: it is read from a file, which has no joints".into(),
        false => "fixed: no joint holds it".into(),
    })
}

/// What letting go makes of a number in `mm` or `deg`, but for the ends of a range.
fn rounded(value: f64, unit: &str) -> f64 {
    let per = 1.0 / step(unit);
    (value * per).round() / per + 0.0
}

/// The last digit that counts: 0.01° and 0.001 mm.
fn step(unit: &str) -> f64 {
    if unit == "deg" {
        0.01
    } else {
        0.001
    }
}

/// Of where a joint stands and the number the user holds it at the latter, if they are the same but
/// for the rounding: a typed 7.9375 stays that.
pub fn said(stands: Option<f64>, held: Option<f64>, unit: &str) -> Option<f64> {
    let rounded = |v: &f64| held.is_some_and(|held| (v - held).abs() < step(unit));
    stands.filter(|v| !rounded(v)).or(held)
}

/// `value` is another number than `own`. How exactly a joint comes to stand depends on how the
/// machine was solved, so less than the last digit that counts is none.
pub fn differs(value: f64, own: Option<f64>, unit: &str) -> bool {
    own.is_none_or(|own| (value - own).abs() > 0.5 * step(unit))
}

/// What a row is called where there is little room: `hub` of `lib::maschine.hub`, unless another row
/// of the machine is called that under its heading too.
fn called(row: &MachineRow, rows: &[MachineRow]) -> String {
    let name = match &row.of {
        RowOf::Joint { name } => return short(name),
        RowOf::Parameter { name } => name,
    };
    let last = |name: &str| name.rsplit('.').next().map(str::to_owned);
    let alike = |r: &&MachineRow| match &r.of {
        RowOf::Parameter { name: other } => last(other) == last(name),
        RowOf::Joint { .. } => false,
    };
    let alone = rows.iter().filter(alike).count() < 2;
    last(name).filter(|_| alone).unwrap_or_else(|| name.clone())
}

/// Of ``the joint between `arm` and `wrist` of `robot` `` what tells it apart: `arm – wrist`,
/// with the numbers where two joints or two assemblies are called alike.
pub fn short(name: &str) -> String {
    let parts: Vec<&str> = name.split('`').collect();
    match parts.as_slice() {
        [_, a, _, b, of, _, copy] => {
            let number = of.strip_suffix(" of ").unwrap_or_default();
            format!("{a} – {b}{number}{copy}")
        }
        _ => name.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use datum_view_proto::{MachineRow, RowOf};

    use super::{called, short};

    #[test]
    fn a_parameter_is_called_without_its_heading_where_that_is_clear() {
        let row = |name: &str| MachineRow {
            of: RowOf::Parameter { name: name.into() },
            unit: "mm".into(),
            value: 0.0,
            range: None,
            drawn: false,
            source: None,
        };
        let rows = ["lib::maschine.hub", "left.w", "right.w", "reach"].map(row);
        let names = rows.each_ref().map(|r| called(r, &rows));
        assert_eq!(names, ["hub", "left.w", "right.w", "reach"]);
    }

    // The names as the server writes them.
    #[test]
    fn a_joint_is_called_by_its_parts_and_numbers() {
        for (name, said) in [
            ("the joint between `a` and `b` of `r`", "a – b"),
            (
                "the joint between `a` and `b` (number 2) of `r`",
                "a – b (number 2)",
            ),
            (
                "the joint between `a` and `b` of `r` (number 3)",
                "a – b (number 3)",
            ),
            ("hub", "hub"),
        ] {
            assert_eq!(short(name), said);
        }
    }
}
