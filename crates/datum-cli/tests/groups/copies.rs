//! Pairs of parts that one connector or one spring joins, copied by moves, mirrors and patterns inside one
//! another, sometimes one part alone. How often the machine needs what joins them is counted from the motions.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use super::Random;

/// Three rows of a motion: the turned axes and the shift (mm).
#[derive(Clone, Copy)]
struct Motion([[f64; 4]; 3]);

impl Motion {
    const NONE: Motion = Motion([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);

    fn shift(x: f64, y: f64, z: f64) -> Self {
        let mut m = Motion::NONE;
        (m.0[0][3], m.0[1][3], m.0[2][3]) = (x, y, z);
        m
    }

    fn about_z(degrees: f64) -> Self {
        let (s, c) = degrees.to_radians().sin_cos();
        let mut m = Motion::NONE;
        (m.0[0][0], m.0[0][1], m.0[1][0], m.0[1][1]) = (c, -s, s, c);
        m
    }

    /// First `other`, then this one.
    fn after(&self, other: &Motion) -> Self {
        let value = |r: usize, c: usize| {
            let own = if c == 3 { self.0[r][3] } else { 0.0 };
            own + (0..3).map(|k| self.0[r][k] * other.0[k][c]).sum::<f64>()
        };
        Motion(std::array::from_fn(|r| {
            std::array::from_fn(|c| value(r, c))
        }))
    }

    /// Origin and z axis, with the x axis where the turn about z counts, in thousandths.
    fn place(&self, turn_counts: bool) -> Vec<i64> {
        let columns: &[usize] = if turn_counts { &[3, 2, 0] } else { &[3, 2] };
        let values = columns.iter().flat_map(|&c| (0..3).map(move |r| (r, c)));
        values
            .map(|(r, c)| (1000.0 * self.0[r][c]).round() as i64)
            .collect()
    }
}

/// An expression with `{}` for what it moves, and where it puts that.
fn random_motion(r: &mut Random) -> (String, Vec<Motion>) {
    let far = |r: &mut Random| 100.0 * r.below(101) as f64 - 5000.0;
    match r.below(7) {
        0 | 1 => {
            let (x, y) = (far(r), far(r));
            (
                format!("move({{}}, {x}mm, {y}mm, 0mm)"),
                vec![Motion::shift(x, y, 0.0)],
            )
        }
        2 => ("move({}, 0mm, 0mm, 0mm)".into(), vec![Motion::NONE]),
        3 => {
            let turn = 10.0 * (1 + r.below(35)) as f64;
            (
                format!("rotate({{}}, 0, 0, 1, {turn}deg)"),
                vec![Motion::about_z(turn)],
            )
        }
        4 => {
            let mut mirror = Motion::NONE;
            mirror.0[0][0] = -1.0;
            ("mirror({}, 1, 0, 0)".into(), vec![mirror])
        }
        5 => {
            let (n, step) = (2 + r.below(3), 100.0 * (1 + r.below(9)) as f64);
            let copies = (0..n).map(|k| Motion::shift(0.0, 0.0, k as f64 * step));
            (
                format!("linear_pattern({{}}, {n}, {step}mm, datum_z())"),
                copies.collect(),
            )
        }
        _ => {
            let (n, radius) = (2 + r.below(5), 100.0 * r.below(10) as f64);
            let out = Motion::shift(radius, 0.0, 0.0);
            let copies = (0..n).map(|k| Motion::about_z(360.0 * k as f64 / n as f64).after(&out));
            (
                format!("circular_pattern({{}}, {n}, {radius}mm, datum_z())"),
                copies.collect(),
            )
        }
    }
}

/// `what` copied, by one motion or by some inside one another.
fn copied(r: &mut Random, what: &str, depth: usize) -> (String, Vec<Motion>) {
    let (what, inner) = match depth < 2 && r.hits(35) {
        true => copied(r, what, depth + 1),
        false => (what.to_string(), vec![Motion::NONE]),
    };
    let (form, motions) = random_motion(r);
    let all = motions
        .iter()
        .flat_map(|m| inner.iter().map(|i| m.after(i)));
    (form.replace("{}", &what), all.collect())
}

/// What joins a pair.
#[derive(Clone, Copy, PartialEq)]
enum Joined {
    Screw,
    Washer,
    Nut,
    Glue,
    Spring,
}

pub struct Copies {
    pub source: String,
    /// Bought pieces, by their kind and size, and glued joints.
    pub bought: BTreeMap<String, usize>,
    pub glued: usize,
}

const SPRUNG: &str = "    let base# = fuse(box(48mm, 24mm, 4mm), move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm), pin);
    let cap# = move(cut(box(48mm, 24mm, 4mm), hole), 0mm, 0mm, 36mm);
    glue(provide(base#.deck, S { d: 1mm }, deck), provide(cap#.deck, S { d: 1mm }, deck));
    let rod# = provide(base#.guide, S { d: 13mm }, pin);
    let seat# = provide(base#.seat, S { d: 18mm }, pin);
    spring(seat#, provide(cap#.seat, S { d: 18mm }, bearing), compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(rod#, 0.7mm));
";

/// The shapes that [`SPRUNG`] is written with.
const SPRUNG_WITH: &str = "    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let bearing = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 36mm);
    let deck = move(cylinder(1mm, 1mm, datum_z()), 44mm, 12mm, 36mm);
";

pub fn copies(seed: usize) -> Copies {
    let mut r = Random::new(seed);
    let r = &mut r;
    let (mut text, mut members) = (String::new(), Vec::new());
    let mut ground = None;
    let mut bought = BTreeMap::new();
    let mut glued = 0;
    let mut buy = |what: &str, n: usize| {
        if n > 0 {
            *bought.entry(what.to_string()).or_default() += n;
        }
    };
    let kinds = [
        Joined::Screw,
        Joined::Washer,
        Joined::Nut,
        Joined::Glue,
        Joined::Spring,
    ];
    let pairs = 1 + r.below(3);
    for i in 0..pairs {
        let kind = r.of(&kinds);
        // (Two pairs with springs would share their shapes.)
        let kind = if i > 0 && kind == Joined::Spring {
            Joined::Screw
        } else {
            kind
        };
        let x = 10_000 * i;
        if kind == Joined::Spring {
            text += SPRUNG_WITH;
            text += &SPRUNG.replace('#', &i.to_string());
        } else {
            let at = format!(
                "move(cylinder(3mm, 1mm, datum_z()), {}mm, 15mm, 12mm)",
                x + 15
            );
            let a = format!("provide(base{i}.thread, S {{ d: 3mm }}, {at})");
            let b = format!("provide(lid{i}.hole, S {{ d: 3mm }}, {at})");
            let _ = write!(
                text,
                "    let base{i} = move(box(30mm, 30mm, 12mm), {x}mm, 0mm, 0mm);\n    \
                 let cap{i} = move(box(30mm, 30mm, 5mm), {x}mm, 0mm, 12mm);\n    "
            );
            let b = b.replace("lid", "cap");
            let _ = match kind {
                Joined::Screw => writeln!(text, "bolt({a}, {b}, cap_screw(M3, 10));"),
                Joined::Washer => {
                    writeln!(text, "bolt({a}, {b}, cap_screw(M3, 10), plain_washer(M3));")
                }
                Joined::Nut => writeln!(
                    text,
                    "bolt({a}, {b}, cap_screw(M3, 25), plain_washer(M3), hex_nut(M3));"
                ),
                _ => writeln!(text, "glue({a}, {b});"),
            };
        }
        let _ = writeln!(text, "    let pair{i} = union(base{i}, cap{i});");
        let (mut bases, mut caps) = (Vec::new(), Vec::new());
        // (A single part only beside the pair itself: without it the assembly puts one onto the other. A spring
        // needs the pair itself, #498.)
        let direct = kind == Joined::Spring || r.hits(70);
        if direct {
            let form = r.of(&["pair#", "base#, cap#", "pair#, pair#"]);
            let form = form.replace('#', &i.to_string());
            match kind {
                Joined::Spring => ground = Some(form),
                _ => members.push(form),
            }
            bases.push(Motion::NONE);
            caps.push(Motion::NONE);
        }
        for _ in 0..r.below(3) + usize::from(!direct) {
            let (base, cap) = (format!("base{i}"), format!("cap{i}"));
            match r.below(if direct { 10 } else { 7 }) {
                7 => {
                    let (form, motions) = random_motion(r);
                    members.push(form.replace("{}", &base));
                    members.push(form.replace("{}", &cap));
                    bases.extend(&motions);
                    caps.extend(motions);
                }
                8 => {
                    let (form, motions) = copied(r, &base, 0);
                    members.push(form);
                    bases.extend(motions);
                }
                9 => {
                    for (part, all) in [(&base, &mut bases), (&cap, &mut caps)] {
                        let (form, motions) = copied(r, part, 0);
                        members.push(form);
                        all.extend(motions);
                    }
                }
                _ => {
                    let (mut form, motions) = copied(r, &format!("pair{i}"), 0);
                    if r.hits(20) {
                        let name = format!("c{}", members.len());
                        let _ = writeln!(text, "    let {name} = {form};");
                        form = format!("union({name}), {name}");
                    }
                    members.push(form);
                    bases.extend(&motions);
                    caps.extend(motions);
                }
            }
        }
        // Where both parts have their side of the joint at the same place. (Two copies that lie on each other, one
        // of them turned about the axis there, need one screw.)
        let places = |mm: [f64; 3], turn_counts: bool| {
            let at = Motion::shift(mm[0], mm[1], mm[2]);
            let of = |all: &[Motion]| {
                let places = all.iter().map(|m| m.after(&at).place(turn_counts));
                places.collect::<BTreeSet<_>>()
            };
            let (bases, caps) = (of(&bases), of(&caps));
            let both = bases.intersection(&caps);
            let point_and_axis = both.map(|place| &place[..6]);
            point_and_axis.collect::<BTreeSet<_>>().len()
        };
        if kind == Joined::Spring {
            buy("compression spring", places([12.0, 12.0, 4.0], false));
            glued += places([44.0, 12.0, 36.0], true);
            continue;
        }
        let n = places([x as f64 + 15.0, 15.0, 12.0], true);
        if kind == Joined::Glue {
            glued += n;
            continue;
        }
        let screw = if kind == Joined::Nut { 25 } else { 10 };
        buy(&format!("cap screw M3x{screw}"), n);
        if kind != Joined::Screw {
            buy("plain washer M3", n);
        }
        if kind == Joined::Nut {
            buy("hex nut M3", n);
        }
    }
    r.shuffle(&mut members);
    // (Nothing joins the pairs to each other, and a spring is refused where its seats have no place.)
    let members: Vec<String> = ground.into_iter().chain(members).collect();
    let source = format!(
        "struct S {{ d: Length }}\nfn main() {{\n    process fdm;\n{text}    emit assembly({});\n}}\n",
        members.join(", ")
    );
    Copies {
        source,
        bought,
        glued,
    }
}
