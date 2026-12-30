//! Machines of cubes (10 mm) on a plate, glued where they touch, each written twice: with groups that are
//! moved as a whole, and with every cube listed by itself. All connectors are written where the cubes stand in
//! the machine, so nothing has to move, and what is loose or runs into another cube is known from the cells.

use std::collections::BTreeSet;
use std::fmt::Write;

use super::Random;

type Cell = [i64; 3];

const CUBE: i64 = 10;
/// How far (mm) a wide cube gets into its neighbour on the right.
const WIDE: f64 = 0.4;

/// One body where the machine has it.
pub struct Body {
    /// `None`: the plate.
    cell: Option<Cell>,
    wide: bool,
    /// The number of the member of the grouped machine that it is, or is in. The parts of a group are members of
    /// their own, but for one that is there more than once or is mirrored.
    pub member: usize,
    is_in_one: bool,
    /// Its name in its group, and which copy of a pattern it is in.
    pub own: Option<(String, Option<usize>)>,
}

pub struct Machine {
    pub grouped: String,
    pub listed: String,
    /// In the order in which `listed` has them.
    pub bodies: Vec<Body>,
    /// Which two bodies each connector joins.
    pub joints: Vec<[usize; 2]>,
}

impl Body {
    /// The corners of its box (mm).
    pub fn corners(&self) -> [[f64; 3]; 2] {
        let Some(cell) = self.cell else {
            return [[-20.0, -20.0, -5.0], [120.0, 120.0, 0.0]];
        };
        let low = cell.map(|c| (CUBE * c) as f64);
        let mut high = low.map(|c| c + CUBE as f64);
        if self.wide {
            high[0] += WIDE;
        }
        [low, high]
    }

    fn solid(&self) -> String {
        let [low, high] = self.corners();
        let size: Vec<String> = (0..3).map(|i| mm(high[i] - low[i])).collect();
        let low = low.map(mm);
        format!("move(box({}), {})", size.join(", "), low.join(", "))
    }
}

impl Machine {
    /// The pairs of bodies that run into each other.
    pub fn colliding(&self) -> BTreeSet<[usize; 2]> {
        let corners: Vec<_> = self.bodies.iter().map(Body::corners).collect();
        let overlap = |a: usize, b: usize| {
            let ([a, a_end], [b, b_end]) = (corners[a], corners[b]);
            (0..3).all(|i| a[i] < b_end[i] - 1e-6 && b[i] < a_end[i] - 1e-6)
        };
        let n = self.bodies.len();
        let pairs = (0..n).flat_map(|a| (a + 1..n).map(move |b| [a, b]));
        pairs.filter(|&[a, b]| overlap(a, b)).collect()
    }

    /// The bodies that no way over connectors joins to the first one.
    pub fn loose(&self) -> BTreeSet<usize> {
        let mut held = BTreeSet::from([0]);
        loop {
            let reached = self.joints.iter().filter(|j| {
                let [a, b] = j.map(|body| held.contains(&body));
                a != b
            });
            let new: Vec<usize> = reached.flatten().copied().collect();
            if new.is_empty() {
                return (0..self.bodies.len())
                    .filter(|b| !held.contains(b))
                    .collect();
            }
            held.extend(new);
        }
    }
}

fn mm(v: f64) -> String {
    // (Whole tenths: the sizes above.)
    format!("{}mm", (v * 10.0).round() / 10.0)
}

/// A motion of a group, and the one that undoes it.
#[derive(Clone, Copy)]
enum Motion {
    Move(Cell),
    /// By quarter turns.
    Turn(Cell, i64),
    Mirror,
}

impl Motion {
    fn of(self, what: &str) -> String {
        match self {
            Motion::Move([x, y, z]) => format!("move({what}, {x}mm, {y}mm, {z}mm)"),
            Motion::Turn([x, y, z], quarters) => {
                format!("rotate({what}, {x}, {y}, {z}, {}deg)", 90 * quarters)
            }
            Motion::Mirror => format!("mirror({what}, 1, 0, 0)"),
        }
    }

    fn back(self) -> Self {
        match self {
            Motion::Move(by) => Motion::Move(by.map(|v| -v)),
            Motion::Turn(axis, quarters) => Motion::Turn(axis, -quarters),
            Motion::Mirror => Motion::Mirror,
        }
    }
}

/// What a group is moved by, the last motion last.
#[derive(Clone, Default)]
struct Motions(Vec<Motion>);

impl Motions {
    fn random(r: &mut Random) -> Self {
        let kinds = [
            Motion::Move([7, -3, 20]),
            Motion::Turn([0, 0, 1], 1),
            Motion::Turn([1, 0, 0], 3),
        ];
        let count = 1 + usize::from(r.hits(30));
        Motions((0..count).map(|_| r.of(&kinds)).collect())
    }

    fn of(&self, what: String) -> String {
        self.0.iter().fold(what, |what, m| m.of(&what))
    }

    /// What `what` was before.
    fn undone(&self, what: String) -> String {
        let back = self.0.iter().rev().map(|m| m.back());
        back.fold(what, |what, m| m.of(&what))
    }

    fn is_mirrored(&self) -> bool {
        self.0.iter().any(|m| matches!(m, Motion::Mirror))
    }
}

/// A disc on the face between two neighbours.
#[derive(Clone, Copy)]
struct Marker {
    axis: usize,
    at: [f64; 3],
}

impl Marker {
    fn between(a: Cell, b: Cell) -> Self {
        Marker {
            axis: (0..3).find(|&i| a[i] != b[i]).expect("two cells"),
            at: std::array::from_fn(|i| 5.0 * (a[i] + b[i] + 1) as f64),
        }
    }

    fn solid(&self) -> String {
        let turn = ["0, 1, 0, 90deg", "1, 0, 0, -90deg", "0, 0, 1, 0deg"][self.axis];
        let disc = format!("rotate(cylinder(0.5mm, 0.2mm, datum_z()), {turn})");
        format!("move({disc}, {})", self.at.map(mm).join(", "))
    }

    /// Where it is in the coordinates of a group with these motions. (A locator has no `mirror`, `E0356`: there the
    /// place itself is computed. Both sides of such a connector are in the group, so they agree.)
    fn inside(mut self, motions: &Motions) -> String {
        if !motions.is_mirrored() {
            return motions.undone(self.solid());
        }
        for motion in motions.0.iter().rev() {
            match motion {
                Motion::Move(by) => (0..3).for_each(|i| self.at[i] -= by[i] as f64),
                Motion::Mirror => self.at[0] = -self.at[0],
                Motion::Turn(..) => unreachable!("a mirrored group is not turned"),
            }
        }
        self.solid()
    }
}

/// Where a side of a connector is provided.
struct Side {
    on: String,
    /// The motions of the group round it.
    inside: Motions,
}

/// The source text of a machine, line by line.
#[derive(Default)]
struct Text {
    solids: String,
    joints: String,
    count: usize,
}

impl Text {
    fn glue(&mut self, sides: [Side; 2], marker: Marker) {
        self.count += 1;
        let name = format!("n{}", self.count);
        let [a, b] = sides.map(|side| {
            let at = marker.inside(&side.inside);
            format!("provide({}.{name}, S {{ d: 1mm }}, {at})", side.on)
        });
        let _ = writeln!(self.joints, "    glue({a}, {b});");
    }

    fn source(&self, members: &[String]) -> String {
        format!(
            "struct S {{ d: Length }}\nfn main() {{\n    process fdm;\n{}{}    emit assembly({});\n}}\n",
            self.solids,
            self.joints,
            members.join(", ")
        )
    }
}

/// Some free neighbours, `n` or fewer.
fn lump(r: &mut Random, n: usize, used: &BTreeSet<Cell>) -> Vec<Cell> {
    let mut lump: Vec<Cell> = Vec::new();
    for _ in 0..30 {
        let cell = match lump.is_empty() {
            true => [r.below(4) as i64, r.below(3) as i64, 0],
            false => {
                let step = r.of(&[[1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, 0, 0], [0, -1, 0]]);
                let from = lump[r.below(lump.len())];
                std::array::from_fn(|i| from[i] + step[i])
            }
        };
        let fits = cell.iter().all(|c| (0..5).contains(c));
        if fits && !used.contains(&cell) && !lump.contains(&cell) && lump.len() < n {
            lump.push(cell);
        }
    }
    lump
}

fn shifted(cell: Cell, by: Cell) -> Cell {
    std::array::from_fn(|i| cell[i] + by[i])
}

fn are_neighbours(a: Cell, b: Cell) -> bool {
    (0..3).map(|i| (a[i] - b[i]).abs()).sum::<i64>() == 1
}

/// How a member of the grouped machine is made.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    One,
    Group,
    /// With a group in it that is moved, too.
    Nested,
    Mirrored,
    /// The same group moved to two places: two members.
    Twice,
    Pattern,
}

pub fn machine(seed: usize) -> Machine {
    let mut r = Random::new(seed);
    let mut used = BTreeSet::new();
    let (mut grouped, mut listed) = (Text::default(), Text::default());
    let mut bodies = vec![Body {
        cell: None,
        wide: false,
        member: 0,
        is_in_one: false,
        own: None,
    }];
    // Where an outer connector goes on a body: a part of a group that is there once, and its member.
    let mut on: Vec<[Option<Side>; 2]> = vec![[None, None]];
    let mut names = vec!["plate".to_string()];
    let mut joints: Vec<[usize; 2]> = Vec::new();
    let _ = writeln!(grouped.solids, "    let plate = {};", bodies[0].solid());
    for number in 0..1 + r.below(3) {
        let kind = r.of(&[
            Kind::One,
            Kind::Group,
            Kind::Group,
            Kind::Nested,
            Kind::Mirrored,
            Kind::Twice,
            Kind::Pattern,
        ]);
        let size = match kind {
            Kind::One => 1,
            Kind::Pattern => 1 + r.below(2),
            Kind::Nested => 3,
            _ => 2 + r.below(2),
        };
        let cells = lump(&mut r, size, &used);
        let step = match kind {
            Kind::Twice => [[0, 0, 0], [0, 5, 0]].to_vec(),
            Kind::Pattern => {
                let high = 1 + cells.iter().map(|c| c[2]).max().unwrap_or(0);
                (0..2 + r.below(2) as i64)
                    .map(|k| [0, 0, k * high])
                    .collect()
            }
            _ => vec![[0, 0, 0]],
        };
        let places: Vec<Cell> = step
            .iter()
            .flat_map(|&by| cells.iter().map(move |&c| shifted(c, by)))
            .collect();
        if cells.len() < size || places.iter().any(|c| used.contains(c)) {
            continue;
        }
        used.extend(places);
        let outer = match kind {
            Kind::Mirrored => Motions(vec![Motion::Mirror, Motion::Move([0, 4, 0])]),
            Kind::One | Kind::Twice | Kind::Pattern => Motions::default(),
            _ => Motions::random(&mut r),
        };
        // The motions round each part: of a nested group the inner ones first.
        let inner = Motions::random(&mut r);
        let round = |part: usize| match kind == Kind::Nested && part > 0 {
            true => Motions([&inner.0[..], &outer.0[..]].concat()),
            false => outer.clone(),
        };
        let whole = format!("m{number}");
        let wide: Vec<bool> = cells.iter().map(|_| r.hits(12)).collect();
        let first = bodies.len();
        for (copy, &by) in step.iter().enumerate() {
            if copy == 0 || kind == Kind::Twice {
                names.push(match kind {
                    Kind::One => format!("p{first}"),
                    Kind::Twice => format!("{whole}{}", ["a", "b"][copy]),
                    _ => whole.clone(),
                });
            }
            for (part, &cell) in cells.iter().enumerate() {
                let name = format!("p{}", first + part);
                // (What a pattern of a single part is called.)
                let told = match kind == Kind::Pattern && cells.len() == 1 {
                    true => "a body",
                    false => &name,
                };
                let body = Body {
                    cell: Some(shifted(cell, by)),
                    wide: wide[part],
                    member: names.len() - 1,
                    is_in_one: matches!(kind, Kind::Mirrored | Kind::Twice | Kind::Pattern),
                    own: (kind != Kind::One).then(|| {
                        let copy = (kind == Kind::Pattern).then_some(copy + 1);
                        (told.to_string(), copy)
                    }),
                };
                if copy == 0 {
                    let solid = round(part).undone(body.solid());
                    let _ = writeln!(grouped.solids, "    let {name} = {solid};");
                }
                // (A mirror has no frame for what is outside of it, and a copy only its own.)
                let is_once = step.len() == 1 && !outer.is_mirrored();
                let own = is_once.then(|| Side {
                    on: name.clone(),
                    inside: round(part),
                });
                let member = (kind != Kind::One).then(|| Side {
                    on: names[names.len() - 1].clone(),
                    inside: Motions::default(),
                });
                on.push([own, member]);
                bodies.push(body);
            }
        }
        let parts: Vec<String> = (0..cells.len())
            .map(|p| format!("p{}", first + p))
            .collect();
        let group = match kind {
            Kind::Nested => format!(
                "union({}, {})",
                parts[0],
                inner.of(format!("union({})", parts[1..].join(", ")))
            ),
            _ if parts.len() == 1 => parts[0].clone(),
            _ => format!("union({})", parts.join(", ")),
        };
        let text = match kind {
            Kind::One => String::new(),
            Kind::Twice => {
                let along = CUBE * step[1][1];
                format!(
                    "    let {whole} = {group};\n    let {whole}a = move({whole}, 0mm, 0mm, 0mm);\n    \
                     let {whole}b = move({whole}, 0mm, {along}mm, 0mm);\n"
                )
            }
            Kind::Pattern => {
                let (copies, along) = (step.len(), CUBE * step[1][2]);
                format!(
                    "    let {whole} = linear_pattern({group}, {copies}, {along}mm, datum_z());\n"
                )
            }
            _ => format!("    let {whole} = {};\n", outer.of(group)),
        };
        grouped.solids += &text;
        // Written once, a connector inside of a group holds in every copy.
        for a in 0..cells.len() {
            for b in a + 1..cells.len() {
                if !are_neighbours(cells[a], cells[b]) || r.hits(25) {
                    continue;
                }
                let sides = [a, b].map(|part| Side {
                    on: parts[part].clone(),
                    inside: round(part),
                });
                grouped.glue(sides, Marker::between(cells[a], cells[b]));
                let copies = (0..step.len()).map(|copy| first + copy * cells.len());
                joints.extend(copies.map(|at| [at + a, at + b]));
            }
        }
    }
    // Between the members, and to the plate.
    let mut outer = Vec::new();
    for b in 1..bodies.len() {
        let cell = bodies[b].cell.expect("a cube");
        if cell[2] == 0 && !r.hits(35) {
            outer.push(([0, b], shifted(cell, [0, 0, -1]), cell));
        }
        for a in 1..b {
            let other = bodies[a].cell.expect("a cube");
            let apart = bodies[a].member != bodies[b].member;
            if apart && are_neighbours(other, cell) && !r.hits(35) {
                outer.push(([a, b], other, cell));
            }
        }
    }
    for (pair, a, b) in outer {
        let sides = pair.map(|body| {
            if body == 0 {
                return Side {
                    on: "plate".into(),
                    inside: Motions::default(),
                };
            }
            let [own, member] = &on[body];
            let taken = match (own, member) {
                (Some(own), Some(member)) => [own, member][usize::from(r.hits(25))],
                (own, member) => own.as_ref().or(member.as_ref()).expect("one of them"),
            };
            Side {
                on: taken.on.clone(),
                inside: taken.inside.clone(),
            }
        });
        grouped.glue(sides, Marker::between(a, b));
        joints.push(pair);
    }
    // The members in any order, and the list in the same one.
    let mut order: Vec<usize> = (0..names.len()).collect();
    if r.hits(50) {
        r.shuffle(&mut order);
    }
    let mut number = vec![0; bodies.len()];
    let mut by_member: Vec<(usize, Body)> = bodies.into_iter().enumerate().collect();
    let place = |member: usize| order.iter().position(|&m| m == member).expect("a member");
    by_member.sort_by_key(|(_, body)| place(body.member));
    let (mut before, mut members) = (None, 0);
    for (new, (old, body)) in by_member.iter_mut().enumerate() {
        number[*old] = new;
        members += usize::from(!body.is_in_one || before != Some(body.member));
        before = Some(body.member);
        body.member = members - 1;
        let _ = writeln!(listed.solids, "    let b{new} = {};", body.solid());
    }
    let bodies: Vec<Body> = by_member.into_iter().map(|(_, body)| body).collect();
    let joints: Vec<[usize; 2]> = joints.iter().map(|j| j.map(|body| number[body])).collect();
    for &[a, b] in &joints {
        let sides = [a, b].map(|body| Side {
            on: format!("b{body}"),
            inside: Motions::default(),
        });
        // (The plate is below what is on it.)
        let cell = |body: usize, other: usize| {
            let above = || shifted(bodies[other].cell.expect("a cube"), [0, 0, -1]);
            bodies[body].cell.unwrap_or_else(above)
        };
        listed.glue(sides, Marker::between(cell(a, b), cell(b, a)));
    }
    let members: Vec<String> = order.iter().map(|&m| names[m].clone()).collect();
    let all: Vec<String> = (0..bodies.len()).map(|b| format!("b{b}")).collect();
    Machine {
        grouped: grouped.source(&members),
        listed: listed.source(&all),
        bodies,
        joints,
    }
}
