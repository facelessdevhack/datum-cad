//! Random drags, each let go and built as the server has it built: the pins as `--set`, the joint
//! values through the server's own panel and the file of `--joints`. Every part of that build stands
//! within 1e-3 mm of where [`Settled::Numbers`] has it, and within a rounding of where it was let go.
//! Then it is grabbed again in the new build, or in the old one before the new one is there.
//!
//! Only the source is compiled after a drag (the poses need no geometry); `tests/cli_viewer.rs`
//! does the same with whole builds through the server.

use std::fmt::Write as _;
use std::path::Path;

use datum_core::joints::JointValues;

use super::tests::{built_of, MORE};
use super::*;
use crate::display::build::BuildArgs;
use crate::serve::Tried;

/// What the build and `Settle` may be apart, mm.
const AS_SHOWN: f64 = 1e-3;
/// What the numbers may move a part from where it was let go: they are rounded to 0.001 mm and
/// 0.01 deg, and a lever of 200 mm turns that into 0.035 mm, a linkage near its dead point into
/// more.
const ROUNDED: f64 = 0.25;

/// Fixed random numbers, 0 to 1 (splitmix64).
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    }

    fn below(&mut self, n: usize) -> usize {
        ((self.next() * n as f64) as usize).min(n - 1)
    }

    /// A direction.
    fn way(&mut self) -> [f64; 3] {
        let z = 2.0 * self.next() - 1.0;
        let turn = std::f64::consts::TAU * self.next();
        let r = (1.0 - z * z).sqrt();
        [r * turn.cos(), r * turn.sin(), z]
    }
}

#[derive(Debug, Default)]
struct Count {
    drags: u32,
    pulls: u32,
    rows: u32,
    builds: u32,
    unchanged: u32,
    refused: u32,
    other_side: u32,
    stopped: u32,
    released: u32,
    /// Joints that were held in their place.
    still: u32,
    /// Values that got back what the build was made with.
    back: u32,
    /// Rounds of drags after which all of them had.
    all_back: u32,
    /// The largest distance between the build and `Settle`, mm.
    off: f64,
    /// And between the build and where it was let go, on the same side of every linkage.
    rounded: f64,
}

/// A design on screen: the build of the last letting go.
struct Screen {
    left: super::tests::Left,
    motion: Motion,
    /// What the tab has typed into the parameters.
    pins: BTreeMap<String, String>,
    tried: Tried,
    generation: u64,
    /// By node, the box of its part in the coordinates of its member.
    boxes: BTreeMap<u32, [[f64; 3]; 2]>,
    /// How far the rows of the first build could move.
    ranges: Vec<(RowOf, Option<[f64; 2]>)>,
    count: Count,
}

fn home(drag: &Drag, member: usize) -> Option<Pose> {
    drag.home().members.get(member)?.as_ref().and_then(pose_of)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// How far apart two poses have any point of a part that is 150 mm from its origin.
fn apart(a: &Pose, b: &Pose) -> f64 {
    let corners = (0..8).map(|c| [0, 1, 2].map(|k| if c >> k & 1 == 0 { -150.0 } else { 150.0 }));
    corners
        .map(|p| distance(a.point(p), b.point(p)))
        .fold(0.0, f64::max)
}

fn ranges(movable: &Movable) -> Vec<(RowOf, Option<[f64; 2]>)> {
    let rows = movable.machines.iter().flat_map(|m| &m.rows);
    rows.map(|row| (row.of.clone(), row.range)).collect()
}

impl Screen {
    fn new(source: &str) -> Screen {
        let left = built_of(source, BuildArgs::default());
        let motion =
            Motion::of(left.made.clone(), left.known.clone(), left.sources.clone()).unwrap();
        let mut boxes = BTreeMap::new();
        for machine in &motion.machines {
            let Some(drag) = &machine.drag else { continue };
            for (member, nodes) in machine.nodes.iter().enumerate() {
                let Some(back) = home(drag, member).map(|p| p.inverse()) else {
                    continue;
                };
                for &node in nodes {
                    let Some(bbox) = left.scene.nodes[node as usize].bbox else {
                        continue;
                    };
                    let mut local = [[f64::MAX; 3], [f64::MIN; 3]];
                    for c in 0..8 {
                        let corner = [0, 1, 2].map(|k| {
                            if c >> k & 1 == 0 {
                                bbox.min[k]
                            } else {
                                bbox.max[k]
                            }
                        });
                        let there = back.point(corner);
                        for k in 0..3 {
                            local[0][k] = local[0][k].min(there[k]);
                            local[1][k] = local[1][k].max(there[k]);
                        }
                    }
                    boxes.insert(node, local);
                }
            }
        }
        let motion_rows = motion.movable.clone();
        let mut tried = Tried::default();
        tried.movable(&motion.movable, 1);
        Screen {
            left,
            motion,
            pins: BTreeMap::new(),
            tried,
            generation: 1,
            boxes,
            ranges: ranges(&motion_rows),
            count: Count::default(),
        }
    }

    /// The parts that can be pulled: machine, member and node.
    fn movable(&self) -> Vec<(usize, usize, u32)> {
        let mut out = Vec::new();
        for (m, told) in self.motion.movable.machines.iter().enumerate() {
            let machine = &self.motion.machines[m];
            for part in &told.parts {
                let has = |nodes: &Vec<u32>| nodes.contains(&part.node);
                if let (Moves::With { .. }, Some(member)) =
                    (&part.moves, machine.nodes.iter().position(has))
                {
                    out.push((m, member, part.node));
                }
            }
        }
        out
    }

    /// Every joint of `at` is in its range.
    fn in_range(&self, m: usize, stand: &Stand, what: &str) {
        let told = &self.motion.movable.machines[m];
        for (row, value) in told.rows.iter().zip(&stand.values) {
            if let Some([low, high]) = row.range {
                assert!(
                    low - 1e-6 <= *value && *value <= high + 1e-6,
                    "{what}: {value} is not in {low} … {high} of {:?}",
                    row.of
                );
            }
        }
    }

    /// Grab a part at a random point, pull it a random way over the screen seen from a random
    /// side, and let go.
    fn drag(&mut self, random: &mut Random, what: &str) {
        let parts = self.movable();
        let (m, member, node) = parts[random.below(parts.len())];
        let drag = self.motion.machines[m].drag.as_ref().unwrap();
        let [low, high] = self.boxes[&node];
        let local = [0, 1, 2].map(|k| low[k] + (high[k] - low[k]) * random.next());
        let point = home(drag, member).unwrap().point(local);
        let direction = random.way();
        // A way in the plane of the screen.
        let any = random.way();
        let along: f64 = (0..3).map(|k| any[k] * direction[k]).sum();
        let flat = [0, 1, 2].map(|k| any[k] - along * direction[k]);
        let long = distance(flat, [0.0; 3]).max(1e-9);
        let far = 5.0 + 115.0 * random.next() * random.next();
        let way = flat.map(|v| v / long * far);
        let grabbed = self.motion.movable.machines[m].home.clone();
        let mut at = grabbed.clone();
        let pulls = 2 + random.below(3);
        for i in 1..=pulls {
            let part = i as f64 / pulls as f64;
            let pull = Pull {
                drag: u64::from(self.count.drags),
                node,
                point,
                from: at.clone(),
                sight: Sight {
                    from: [0, 1, 2].map(|k| point[k] + way[k] * part - 500.0 * direction[k]),
                    direction,
                    pixel: 0.2,
                },
            };
            let mut stand = self.motion.pull(&pull).unwrap();
            for _ in 0..8 {
                if stand.end != StandEnd::Underway {
                    break;
                }
                let from = stand.at.clone();
                stand = self
                    .motion
                    .pull(&Pull {
                        from,
                        ..pull.clone()
                    })
                    .unwrap();
            }
            self.count.pulls += 1;
            self.count.stopped += u32::from(matches!(stand.end, StandEnd::Stopped { .. }));
            self.in_range(m, &stand, what);
            at = stand.at;
        }
        self.count.drags += 1;
        let what = format!("{what}, node {node} {far:.0} mm from {direction:?}");
        self.let_go(m, &grabbed, &at, &what);
    }

    /// `Move` a row to `value`, and let go.
    fn row(&mut self, m: usize, row: usize, value: f64) {
        let told = &self.motion.movable.machines[m];
        let (assembly, grabbed) = (told.assembly, told.home.clone());
        let range = told.rows[row].range;
        let to = MoveRow {
            drag: u64::from(self.count.rows),
            assembly,
            row: row as u32,
            value,
            from: grabbed.clone(),
        };
        let what = format!("row {:?} to {value}", told.rows[row].of);
        let mut stand = self.motion.move_row(&to).unwrap();
        for _ in 0..60 {
            if stand.end != StandEnd::Underway {
                break;
            }
            let from = stand.at.clone();
            stand = self
                .motion
                .move_row(&MoveRow { from, ..to.clone() })
                .unwrap();
        }
        self.count.rows += 1;
        self.in_range(m, &stand, &what);
        // Past its end it goes to the end, if the other rows let it.
        if let (Some([low, high]), StandEnd::Stopped { by }) = (range, &stand.end) {
            assert!(
                value < low || value > high || !by.is_empty(),
                "{what}: {stand:?}"
            );
        }
        self.let_go(m, &grabbed, &stand.at, &what);
    }

    /// Every row of every machine: past one end, past the other, and in between.
    fn every_row(&mut self, random: &mut Random) {
        for m in 0..self.motion.movable.machines.len() {
            for row in 0..self.motion.movable.machines[m].rows.len() {
                let range = self.motion.movable.machines[m].rows[row].range;
                let [low, high] = range.unwrap_or([-180.0, 180.0]);
                let between = low + (high - low) * random.next();
                for value in [high + 20.0, low - 20.0, between] {
                    self.row(m, row, value);
                }
            }
        }
    }

    fn let_go(&mut self, m: usize, grabbed: &Coordinates, at: &Coordinates, what: &str) {
        if let Some((_, args)) = self.numbers(m, grabbed, at, None, what) {
            self.show(args, what);
        }
    }

    /// Let go, and compile with all that has been said so far: where that has everything, and with
    /// what it was made. `earlier`: where other drags in the same build have put their machines.
    fn numbers(
        &mut self,
        m: usize,
        grabbed: &Coordinates,
        at: &Coordinates,
        earlier: Option<&[(usize, Stand)]>,
        what: &str,
    ) -> Option<(Stand, BuildArgs)> {
        let assembly = self.motion.movable.machines[m].assembly;
        let settle = Settle {
            drag: 1,
            assembly,
            from: grabbed.clone(),
            at: at.clone(),
            typed: Vec::new(),
        };
        let (pins, joints, still, stands, other_side) = match self.motion.settle(&settle).unwrap() {
            Settled::Unchanged => {
                self.count.unchanged += 1;
                return None;
            }
            Settled::Refused { diagnostics } => {
                self.count.refused += 1;
                panic!("{what}: refused {diagnostics:?} with {}", self.said());
            }
            Settled::Numbers {
                pins,
                joints,
                still,
                stands,
                other_side,
            } => (pins, joints, still, stands, other_side),
        };
        self.count.released += joints
            .values()
            .filter(|p| **p == Some(JointPin::Released))
            .count() as u32;
        self.count.still += still.len() as u32;
        self.count.back += pins.values().filter(|p| p.is_none()).count() as u32;
        self.count.back += joints.values().filter(|p| p.is_none()).count() as u32;
        self.count.other_side += u32::from(other_side);

        // Where `Settle` and the drag have every member, before anything changes.
        let drag = self.motion.machines[m].drag.as_ref().unwrap();
        let let_go = drag.pose_of(at).unwrap();
        let told = &self.motion.movable.machines[m].rows;
        for (row, told) in drag.rows().iter().zip(told) {
            let said = match &told.of {
                RowOf::Parameter { name } => pins.contains_key(name),
                RowOf::Joint { name } => joints.contains_key(name),
            };
            let moved = drag.is_elsewhere(row.joint, grabbed, at);
            assert_eq!(said, moved, "{what}: {:?}", told.of);
        }
        let rows = drag.rows().iter().zip(&self.motion.machines[m].rows);
        let followed = rows.zip(&stands.values).any(|((row, shown), value)| {
            shown.formula && (shown_at(drag, row.joint, at) - value).abs() > 0.01
        });
        let of_this = &*stands;
        let mut shown = Vec::new();
        for (a, machine) in self.motion.machines.iter().enumerate() {
            let Some(drag) = &machine.drag else { continue };
            let mut others = earlier.unwrap_or_default().iter().rev();
            let stands = match a == m {
                true => Some(of_this),
                false => others.find(|(other, _)| *other == a).map(|(_, s)| s),
            };
            for (member, nodes) in machine.nodes.iter().enumerate() {
                let Some(before) = home(drag, member) else {
                    continue;
                };
                let other = a != m && of_this.moved.iter().any(|m| nodes.contains(&m.node));
                assert!(!other, "{what}: the other machine moved");
                let moved = |node| stands?.moved.iter().find(|m| m.node == node);
                let found = nodes.iter().find_map(|&node| moved(node));
                // Bolts, washers and nuts go with their member.
                for &node in nodes {
                    assert_eq!(moved(node).map(|m| m.pose), found.map(|m| m.pose), "{what}");
                }
                let stood = found.map_or(before, |f| before.then(&f.pose));
                // (What a formula moves nobody has dragged. And rows go to where a loop is
                // stretched out, which makes much of a rounding.)
                let dragged = (a == m && !followed && earlier.is_none())
                    .then(|| let_go.members[member].as_ref().and_then(pose_of))
                    .flatten();
                shown.push((a, member, stood, dragged.unwrap_or(stood)));
            }
        }

        for (name, to) in pins {
            match to {
                Some(to) => self.pins.insert(name, to),
                None => self.pins.remove(&name),
            };
        }
        self.tried.give(&joints, self.generation);
        self.tried.give(&still, self.generation);
        let file = serde_json::to_vec(&self.tried.for_build()).unwrap();
        let values: JointValues = serde_json::from_slice(&file).unwrap();
        let args = BuildArgs {
            sets: self.pins.iter().map(|(n, v)| format!("{n}={v}")).collect(),
            joints: Some(values),
            ..BuildArgs::default()
        };
        let design: &Path = &self.left.made.design;
        let compiled = compile_for_viewer(design, &args);
        let Some((built, _)) = compiled.emitted() else {
            panic!("{what}: {:?} with {}", compiled.errors(design), self.said());
        };
        let gone = compiled.joints().map(|r| r.gone.clone());
        assert_eq!(gone, Some(Vec::new()), "{what}: {}", self.said());
        for (a, assembled) in self.left.known.assemblies.iter().enumerate() {
            let there = Deliverable::new(built, Some(ShapeId(assembled.shape)));
            same_bodies(assembled, &there).unwrap();
            for &(_, member, stood, dragged) in shown.iter().filter(|s| s.0 == a) {
                let place = there.solved.placements[member].as_ref().and_then(pose_of);
                let place = place.unwrap();
                let off = apart(&stood, &place);
                let name = &assembled.names[member];
                assert!(
                    off <= AS_SHOWN,
                    "{what}: {name} is {off} mm from where Settle said, with {}",
                    self.said()
                );
                self.count.off = self.count.off.max(off);
                if !other_side {
                    let off = apart(&dragged, &place);
                    assert!(
                        off <= ROUNDED,
                        "{what}: {name} is {off} mm from where it was let go, with {}",
                        self.said()
                    );
                    self.count.rounded = self.count.rounded.max(off);
                }
            }
        }
        self.count.builds += 1;

        Some((*stands, args))
    }

    /// The build with `args` is on screen.
    fn show(&mut self, args: BuildArgs, what: &str) {
        self.generation += 1;
        // Grabbed again: in the new build.
        self.left.made.args = args;
        let (made, known) = (self.left.made.clone(), self.left.known.clone());
        self.motion = Motion::of(made, known, self.left.sources.clone()).unwrap();
        self.tried.movable(&self.motion.movable, self.generation);
        // Also where the source now narrows one to where it stands.
        for (of, range) in ranges(&self.motion.movable) {
            let first = self.ranges.iter().find(|(known, _)| *known == of);
            let same = match (first.and_then(|f| f.1), range) {
                (Some(a), Some(b)) => (0..2).all(|k| (a[k] - b[k]).abs() < 1e-3),
                (a, b) => a == b,
            };
            assert!(same, "{what}: {of:?} moves {range:?}, it did {first:?}");
        }
    }

    /// Drags one after the other in the build on screen, before one of them is built: random ones of
    /// one row or more, and rows that go back to where the build has them. In the end all of them
    /// do, and nothing is left of what was said.
    fn several(&mut self, random: &mut Random, drags: u32, what: &str) {
        let machines = self.motion.movable.machines.clone();
        let (pins, tried) = (self.pins.clone(), self.tried.for_build());
        let mut stands: Vec<(usize, Stand)> = Vec::new();
        let mut last = None;
        let sides = self.count.other_side;
        let at = |stands: &[(usize, Stand)], m: usize| {
            let last = stands.iter().rev().find(|(other, _)| *other == m);
            last.map_or_else(|| machines[m].home.clone(), |(_, s)| s.at.clone())
        };
        let moving: Vec<usize> = (0..machines.len())
            .filter(|&m| !machines[m].rows.is_empty())
            .collect();
        for i in 0..drags {
            let m = moving[random.below(moving.len())];
            let rows = &machines[m].rows;
            let from = at(&stands, m);
            let mut to = from.clone();
            for _ in 0..=random.below(rows.len().min(2)) {
                let row = random.below(rows.len());
                let [low, high] = rows[row].range.unwrap_or([-180.0, 180.0]);
                let value = match random.below(3) {
                    0 => rows[row].value,
                    _ => low + (high - low) * random.next(),
                };
                to = super::tests::row_to(&self.motion, m, row as u32, value, &to).at;
            }
            let what = format!("{what}, drag {i} of one build");
            if let Some((stand, args)) = self.numbers(m, &from, &to, Some(&stands), &what) {
                stands.push((m, stand));
                last = Some(args);
            }
        }
        for &m in &moving {
            for (row, told) in machines[m].rows.iter().enumerate() {
                let from = at(&stands, m);
                let to = super::tests::row_to(&self.motion, m, row as u32, told.value, &from).at;
                let what = format!("{what}, {:?} brought back", told.of);
                if let Some((stand, args)) = self.numbers(m, &from, &to, Some(&stands), &what) {
                    stands.push((m, stand));
                    last = Some(args);
                }
            }
        }
        // A loop with two values can have closed another way, or stand in its own way. And what was
        // put where the build has it while its formula said otherwise keeps that number.
        let formula = |m: &usize| self.motion.machines[*m].rows.iter().any(|r| r.formula);
        let is_home = |m: &usize| {
            let drag = self.motion.machines[*m].drag.as_ref().unwrap();
            let moved = drag.moved_between(&machines[*m].home, &at(&stands, *m));
            moved.unwrap().is_empty()
        };
        if moving.iter().all(is_home) {
            let back = (self.pins == pins) && self.tried.for_build() == tried;
            assert!(
                back || moving.iter().any(formula) || self.count.other_side > sides,
                "{what}: {}",
                self.said()
            );
            self.count.all_back += u32::from(back);
        }
        if let Some(args) = last {
            self.show(args, what);
        }
    }

    /// What the build on screen was given.
    fn said(&self) -> String {
        let mut said = format!("{:?}", self.pins);
        let _ = write!(said, " and {:?}", self.tried.for_build().0);
        said
    }
}

/// `drags` random drags, then every row; the same numbers every time.
fn run(name: &str, source: &str, seed: u64, drags: u32) -> Count {
    let mut screen = Screen::new(source);
    let mut random = Random(seed);
    for i in 0..drags {
        screen.drag(&mut random, &format!("{name}, drag {i}"));
    }
    screen.every_row(&mut random);
    eprintln!("{name}: {:?}", screen.count);
    screen.count
}

const SMALL: &str = include_str!("../../../tests/designs/small_machine.datum");
const FOUR_BAR: &str = include_str!("../../../tests/designs/four_bar.datum");
const ARM: &str = include_str!("../../../../../examples/robot_arm.datum");

// Value: protects=what a drag shows is what the build of its numbers gives, on an open chain of six
// axes with bolts on every one; fails_when=binding, rounding, a released joint or the arguments of
// the build lose something on the way.
#[test]
fn the_arm_ends_where_it_was_let_go() {
    let count = run("arm", ARM, 1, 16);
    assert!(count.builds >= 16 && count.stopped > 0, "{count:?}");
}

// Value: protects=the same on a loop with a range, grabbed at its flat pose, from which it can go to
// either side; fails_when=the numbers put the linkage elsewhere and do not say so.
#[test]
fn the_four_bar_ends_where_it_was_let_go() {
    let count = run("four bar", &FOUR_BAR.replace(", POST", ""), 2, 30);
    assert!(count.builds >= 20, "{count:?}");
}

// Value: protects=the same with three guides of which the driven one closes a loop, a range that
// narrows after letting go, levers on parts that are set down, a spring and hardware that goes
// along; fails_when=one of them is lost, or the lift cannot be moved again after a release.
#[test]
fn the_small_machine_ends_where_it_was_let_go() {
    let count = run("small machine", SMALL, 3, 24);
    assert!(count.builds >= 10, "{count:?}");
    // The two screws, their washers and the panel nut go where the yoke goes.
    let screen = Screen::new(SMALL);
    let names = &screen.left.known.assemblies[0].names;
    let yoke = names.iter().position(|n| n == "yoke").unwrap();
    assert_eq!(screen.motion.machines[0].nodes[yoke].len(), 6);
    let parts = screen.movable();
    let mut moving: Vec<&str> = parts.iter().map(|p| names[p.1].as_str()).collect();
    moving.sort_unstable();
    moving.dedup();
    assert_eq!(
        moving,
        ["l1", "l2", "l3", "l4", "left", "lid", "right", "stud", "yoke"]
    );
}

// Value: protects=the same with a position that is a formula, two hinges on one axis and two emits
// of one name; fails_when=a formula is pinned or released wrongly, or one emit takes the other's.
#[test]
fn formulas_double_hinges_and_twins_end_where_they_were_let_go() {
    let twice = MORE.replace("emit hung(); }", "emit hung(); emit hung(); }");
    assert_ne!(twice, MORE);
    let count = run("formulas and twins", &twice, 4, 24);
    assert!(count.builds >= 20 && count.released > 0, "{count:?}");
}

/// A crank, a rod and a slider, which the parameter moves: at the top of its turn the crank has one
/// place for the slider's number on each side.
const PRESS: &str = r#"
fn lie(x: Length) -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 1, 0, 90deg), x, 0mm, 0mm); }
fn press(s: Length) -> Part {
    let base = body(1); base.name = "base";
    let crank = body(2); crank.name = "crank";
    let rod = body(3); rod.name = "rod";
    let slider = body(4); slider.name = "slider";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(crank.a, bore(), up(0mm, 0mm, 0mm)));
    pivot(provide(crank.b, pin(), up(0mm, 30mm, 5mm)), provide(rod.b, bore(), up(0mm, 30mm, 5mm)));
    pivot(provide(rod.c, pin(), up(40mm, 0mm, 5mm)), provide(slider.c, bore(), up(40mm, 0mm, 5mm)));
    rail(provide(base.r, pin(), lie(40mm)), provide(slider.r, bore(), lie(40mm)), -25mm, 45mm, s);
    return assembly(base, crank, rod, slider);
}
fn main() { process fdm; emit press(0mm); }
"#;

// Value: protects=a linkage pulled past its dead point is said to be on the other side by its
// numbers, and the build then has it where Settle said; fails_when=`other_side` is not told, or
// `stands` is the dragged pose.
#[test]
fn past_a_dead_point_the_build_has_it_where_settle_said() {
    let helpers = MORE.split("fn gripper").next().unwrap();
    let mut screen = Screen::new(&format!("{helpers}{PRESS}"));
    let machine = &screen.motion.movable.machines[0];
    let grabbed = machine.home.clone();
    let crank = screen.left.node("crank");
    let mut at = grabbed.clone();
    // The crank's pin goes round clockwise, seen from above, to 140 deg past the top.
    for step in 1..=8 {
        let turn = (140.0 * f64::from(step) / 8.0_f64).to_radians();
        let to = [30.0 * turn.sin(), 30.0 * turn.cos(), 500.0];
        let pull = Pull {
            drag: 1,
            node: crank,
            point: [0.0, 30.0, 5.0],
            from: at,
            sight: Sight {
                from: to,
                direction: [0.0, 0.0, -1.0],
                pixel: 0.1,
            },
        };
        // (The point is grabbed where it was at first.)
        let mut stand = screen.motion.pull(&pull).unwrap();
        for _ in 0..8 {
            if stand.end != StandEnd::Underway {
                break;
            }
            let from = stand.at.clone();
            stand = screen
                .motion
                .pull(&Pull {
                    from,
                    ..pull.clone()
                })
                .unwrap();
        }
        assert_eq!(stand.end, StandEnd::Reached, "step {step}");
        at = stand.at;
    }
    screen.let_go(0, &grabbed, &at, "past the dead point");
    assert_eq!((screen.count.other_side, screen.count.builds), (1, 1));
}

/// Three rounds of drags in one build, each before a build of it is there, with a build of a random
/// drag between the rounds.
fn run_in_one_build(name: &str, source: &str, seed: u64) -> Count {
    let mut screen = Screen::new(source);
    let mut random = Random(seed);
    for i in 0..3 {
        screen.several(&mut random, 6, &format!("{name}, round {i}"));
        screen.drag(&mut random, &format!("{name}, between {i}"));
    }
    eprintln!("{name}: {:?}", screen.count);
    screen.count
}

/// Two cranks, two rods and the pin between them: two values set it, and the source gives none.
const FIVE_BAR: &str = r#"
fn five() -> Part {
    let base = body(1); base.name = "base";
    let left = body(2); left.name = "left";
    let right = body(3); right.name = "right";
    let up_left = body(4); up_left.name = "up_left";
    let up_right = body(5); up_right.name = "up_right";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)));
    pivot(provide(base.b, pin(), up(60mm, 0mm, 0mm)), provide(right.b, bore(), up(60mm, 0mm, 0mm)));
    pivot(provide(left.c, pin(), up(0mm, 40mm, 5mm)), provide(up_left.c, bore(), up(0mm, 40mm, 5mm)));
    pivot(provide(right.d, pin(), up(60mm, 40mm, 5mm)), provide(up_right.d, bore(), up(60mm, 40mm, 5mm)));
    pivot(provide(up_left.e, pin(), up(30mm, 80mm, 10mm)), provide(up_right.e, bore(), up(30mm, 80mm, 10mm)));
    return assembly(base, left, right, up_left, up_right);
}
fn main() { process fdm; emit five(); }
"#;

// Value: protects=drags one after the other in one build say together what the last pose is, each
// only what it has moved, and brought back they leave nothing; fails_when=a value of an earlier drag
// is lost or said again, a formula is pinned, or a joint that nothing holds goes elsewhere.
#[test]
fn drags_in_one_build_end_where_the_last_one_said() {
    let twice = MORE.replace("emit hung(); }", "emit hung(); emit hung(); }");
    let count = run_in_one_build("formulas and twins", &twice, 5);
    assert!(count.released > 0 && count.all_back > 0, "{count:?}");
    let count = run_in_one_build("small machine", SMALL, 6);
    assert_eq!(count.all_back, 3, "{count:?}");
    let count = run_in_one_build("arm", ARM, 7);
    assert_eq!(count.all_back, 3, "{count:?}");
    let helpers = MORE.split("fn gripper").next().unwrap();
    let count = run_in_one_build("five bar", &format!("{helpers}{FIVE_BAR}"), 8);
    assert!(count.still > 0 && count.all_back > 0, "{count:?}");
}
