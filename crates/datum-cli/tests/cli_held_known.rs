//! The yardstick of what holds a part: machines whose right answer is known from how they are made.
//! Where a part gets out, its way is given as the volume it sweeps, and `datum verify` measures that
//! nothing is in it.
//!
//! What is wrong today is three lists of names, which may only get shorter: right machines that are not
//! decided ([`UNDECIDED`]), ways out that are not seen ([`UNSEEN`]), and, where parts hold each other, ways out
//! that are left open ([`UNTOLD`]). Judged is the line `datum assembly` prints for each claim.
//!
//! By hand, over many more machines and with any program:
//! `DATUM_HELD_KNOWN=200 DATUM_HELD_PROGRAM=target/release/datum cargo test --test cli_held_known -- --nocapture`
//! draws so many of every family that is drawn, and prints the lists.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::process::Command;
use std::sync::Mutex;

mod designs;

/// Held, but not shown to be; ` refused`: said to come off.
const UNDECIDED: &[&str] = &["walls_beyond_its_bar", "walls_beyond_its_bar_listed"];
/// A part gets out, and it is called held: with the issue it waits for.
const UNSEEN: &[(&str, &str)] = &[
    ("arm_0", "#409"),
    ("arm_2", "#409"),
    ("arm_4", "#409"),
    ("arm_6", "#409"),
    ("no_floor", "the way into a pocket is not asked"),
    ("no_floor_listed", "the way into a pocket is not asked"),
    ("path_545", "#545"),
    ("tilt_409", "#409"),
];
/// Of parts that hold each other: one gets out, and that is left open.
const UNTOLD: &[&str] = &[
    "circle_2",
    "deep_01",
    "deep_10",
    "edge_01",
    "edge_10",
    "slopes_01",
    "slopes_10",
];
/// Asked by hand only: half a minute for its mounting order.
const SLOW: &[&str] = &["prongs_509"];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Right {
    Held,
    /// There is a way out.
    Out,
    /// It is kept in the machine, but not by its guide: that is not to be called held.
    Off,
}
use Right::{Held, Off, Out};

struct Known {
    name: String,
    /// Of each claim, in the order they are printed.
    right: Vec<Right>,
    source: String,
    /// The part that stays, and what the one that leaves it passes through.
    way: Option<(&'static str, String)>,
}

const HEAD: &str = "struct Fit { d: Length }
fn slab(x0: Length, x1: Length, y0: Length, y1: Length, z0: Length, z1: Length) -> Solid { return move(box(x1 - x0, y1 - y0, z1 - z0), x0, y0, z0); }
fn up(d: Length, z0: Length, z1: Length) -> Solid { return move(cylinder(d, z1 - z0, datum_z()), 0mm, 0mm, z0); }
fn along(d: Length, x0: Length, x1: Length, y: Length) -> Solid { return move(rotate(cylinder(d, x1 - x0, datum_z()), 0, 1, 0, 90deg), x0, y, 0mm); }
";

fn known(name: impl Into<String>, right: &[Right], body: &str, members: &str) -> Known {
    let source = format!(
        "{HEAD}fn main() {{\n    process cnc_mill;\n{body}\n    emit assembly({members});\n}}\n"
    );
    Known {
        name: name.into(),
        right: right.to_vec(),
        source,
        way: None,
    }
}

impl Known {
    /// Out past the body `stays` (one name, or some of them in a `fuse`).
    fn by(mut self, stays: &'static str, swept: impl Into<String>) -> Known {
        self.way = Some((stays, swept.into()));
        self
    }

    /// The same machine with that part listed first.
    fn listed(&self, members: &str) -> Known {
        let (head, _) = self.source.split_once("emit assembly(").expect("a machine");
        Known {
            name: format!("{}_listed", self.name),
            right: self.right.clone(),
            source: format!("{head}emit assembly({members});\n}}\n"),
            way: self.way.clone(),
        }
    }
}

/// All that `datum` says to a command about `source`.
fn run(command: &str, source: &str) -> String {
    let dir = designs::scratch("held_known");
    let file = dir.join("k.datum");
    std::fs::write(&file, source).expect("write the design");
    let program = std::env::var_os("DATUM_HELD_PROGRAM").map(PathBuf::from);
    let program = program.unwrap_or_else(|| env!("CARGO_BIN_EXE_datum").into());
    let out = Command::new(program)
        .args([command, file.to_str().expect("a path in UTF-8")])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let _ = std::fs::remove_dir_all(&dir);
    let text = [out.stdout, out.stderr].map(|s| String::from_utf8_lossy(&s).into_owned());
    text.concat()
}

/// Checks that nothing of the machine is in the way that is given.
fn assert_way(k: &Known) {
    let Some((stays, swept)) = &k.way else {
        return;
    };
    let (body, _) = k.source.split_once("    emit ").expect("a machine");
    let base = body.lines().filter(|l| {
        let joins = [
            "rail(",
            "slide(",
            "pivot(",
            "nest(",
            "glue(",
            "bolt(",
            "rail_along(",
        ];
        !joins.iter().any(|j| l.trim_start().starts_with(j))
    });
    let base = base.collect::<Vec<_>>().join("\n");
    let asked = format!(
        "{base}\n    let swept = {swept};\n    let stays = {stays};\n    obligation(interference(stays, swept) <= 0, cnc_mill);\n    emit stays;\n}}\n"
    );
    let said = run("verify", &asked);
    let free = said.contains("PASS: interference(stays, swept)");
    assert!(free, "{}: its way out is not free\n{asked}\n{said}", k.name);
}

/// The claims as they are printed: held, not held, or `None` where that is open.
fn claims(k: &Known) -> Vec<Option<Right>> {
    let text = run("assembly", &k.source);
    let claim = |l: &str| {
        let rest = |tag: &str| {
            l.strip_prefix(tag)
                .is_some_and(|r| r.starts_with(": part #"))
        };
        if rest("RETAINED") {
            Some(Some(Held))
        } else if rest("NOT RETAINED") {
            Some(Some(Out))
        } else {
            rest("INDETERMINATE").then_some(None)
        }
    };
    let said: Vec<_> = text.lines().filter_map(claim).collect();
    assert_eq!(
        said.len(),
        k.right.len(),
        "{}\n{}\n{text}",
        k.name,
        k.source
    );
    said
}

/// How many of each family that is drawn, where that is asked for by hand.
fn by_hand() -> Option<u64> {
    std::env::var("DATUM_HELD_KNOWN").ok()?.parse().ok()
}

fn seeds(few: u64) -> std::ops::Range<u64> {
    0..by_hand().unwrap_or(few)
}

/// Of a name on a list.
fn machine(name: &str) -> &str {
    name.trim_end_matches(" refused")
}

/// Judges them; the names of those of which a part gets out, and that is left open.
fn check(all: Vec<Known>) -> Vec<String> {
    let next = Mutex::new((0..all.len()).collect::<Vec<_>>().into_iter());
    let said = Mutex::new(BTreeMap::new());
    let threads = std::thread::available_parallelism().map_or(2, |n| n.get().min(4));
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let i = next.lock().expect("the queue").next();
                let Some(i) = i else { break };
                assert_way(&all[i]);
                let answer = claims(&all[i]);
                said.lock().expect("the answers").insert(i, answer);
            });
        }
    });
    let said = said.into_inner().expect("the answers");
    let (mut undecided, mut unseen, mut untold) = (Vec::new(), Vec::new(), Vec::new());
    for (k, said) in all.iter().zip(said.values()) {
        let of = |right, answer: &[Option<Right>]| {
            let both = k.right.iter().zip(said);
            both.into_iter()
                .any(|(r, s)| *r == right && answer.contains(s))
        };
        if of(Held, &[Some(Out)]) {
            undecided.push(format!("{} refused", k.name));
        } else if of(Held, &[None]) {
            undecided.push(k.name.clone());
        }
        if of(Out, &[Some(Held)]) || of(Off, &[Some(Held)]) {
            unseen.push(k.name.as_str());
        }
        if of(Out, &[None]) {
            untold.push(k.name.clone());
        }
    }
    println!(
        "{} machines, held but not decided: {undecided:?}, ways out not seen: {unseen:?}, left open: {untold:?}",
        all.len()
    );
    if by_hand().is_none() {
        let listed = |name: &&str| all.iter().any(|k| k.name == machine(name));
        let of = |names: Vec<&'static str>| names.into_iter().filter(listed).collect::<Vec<_>>();
        undecided.sort_unstable();
        unseen.sort_unstable();
        assert_eq!(undecided, of(UNDECIDED.to_vec()), "held, but not decided");
        let known = UNSEEN.iter().map(|u| u.0).collect();
        assert_eq!(unseen, of(known), "ways out that are not seen");
    }
    untold
}

/// Numbers drawn with a fixed seed (splitmix64).
struct Draw(u64);

impl Draw {
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        let part = ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64;
        ((lo + part * (hi - lo)) * 100.0).round() / 100.0
    }
}

type Span = (f64, f64);

fn slab(x: Span, y: Span, z: Span) -> String {
    let [x, y, z] = [x, y, z].map(|(a, b)| format!("{a:.4}mm, {b:.4}mm"));
    format!("slab({x}, {y}, {z})")
}

fn up(d: f64, z: Span) -> String {
    format!("up({d:.4}mm, {:.4}mm, {:.4}mm)", z.0, z.1)
}

// ---- A ring with a finger on a rod ----

/// The rod lies along x with a wall behind it and a roof over it. `rod`: what else is on the rod, `bore`: what is
/// cut from the ring for it, `tab`: what hangs from the roof before the finger, `more`: what else is on the ring.
fn ring(name: &str, right: Right, (rod, bore, tab, more): (&str, &str, &str, &str)) -> [Known; 2] {
    let body = |joint: &str| {
        format!(
            "    let base = fuse(along(8mm, -20mm, 90mm, 0mm), slab(-20mm, -18mm, -12mm, 12mm, -12mm, 27mm), slab(-20mm, 75mm, -10mm, 10mm, 25mm, 27mm), {tab}{rod});
    let ring = cut(fuse(along(16mm, 0mm, 15mm, 0mm), slab(0mm, 15mm, -3mm, 3mm, 6mm, 20mm){more}), fuse(along(8.8mm, -10mm, 9mm, 0mm), along(8.8mm, 8mm, 30mm, 0mm){bore}));
    {joint}"
        )
    };
    let rod_side = "provide(base.way, Fit { d: 8mm }, along(8mm, 0mm, 15mm, 0mm))";
    let ring_side = "provide(ring.bore, Fit { d: 8.8mm }, along(8.8mm, 0mm, 15mm, 0mm))";
    let one = format!("rail({rod_side}, {ring_side}, 0mm, 1mm);");
    let other = format!("rail({ring_side}, {rod_side}, 0mm, 1mm);");
    let first = known(name, &[right, Held], &body(&one), "base, ring");
    let second = known(
        format!("{name}_named"),
        &[right, Held],
        &body(&other),
        "base, ring",
    );
    [first, second]
}

/// The way of the ring once its finger is turned to the side; the first one is all the turn needs.
const TURNED: &str = "union(cut(along(40.8mm, 0mm, 15mm, 0mm), along(8.8mm, -1mm, 16mm, 0mm)), cut(fuse(along(16mm, 0mm, 120mm, 0mm), slab(0mm, 120mm, 6mm, 20mm, -3mm, 3mm)), along(8.8mm, -1mm, 121mm, 0mm)))";

const TAB: &str = "slab(50mm, 55mm, -7mm, 7mm, 12mm, 26mm)";

/// The rod with a feather on it, and the groove for that in the ring.
const FEATHER: &str = ", slab(-20mm, 90mm, -1.5mm, 1.5mm, 3mm, 6mm)";
const GROOVE: &str = ", slab(-10mm, 30mm, -1.7mm, 1.7mm, 0mm, 6.5mm)";

fn rings() -> Vec<Known> {
    let mut all = Vec::new();
    let turned = ring("rod_tab", Out, ("", "", TAB, ""));
    all.extend(turned.map(|k| k.by("base", TURNED)));
    // (It reaches into the ring itself, which is there at every angle.)
    let low = "slab(50mm, 55mm, -7mm, 7mm, 6mm, 26mm)";
    all.extend(ring("rod_low_tab", Held, ("", "", low, "")));
    all.extend(ring("feather_tab", Held, (FEATHER, GROOVE, TAB, "")));
    let short = "slab(50mm, 55mm, -7mm, 7mm, 19.8mm, 26mm)";
    let dropped = "cut(fuse(move(along(16mm, 0mm, 120mm, 0mm), 0mm, 0mm, -0.3mm), slab(0mm, 120mm, -3mm, 3mm, 5.7mm, 19.7mm)), fuse(move(along(8.8mm, -1mm, 121mm, 0mm), 0mm, 0mm, -0.3mm), slab(-1mm, 121mm, -1.7mm, 1.7mm, -0.3mm, 6.2mm)))";
    let passes = ring("feather_short_tab", Out, (FEATHER, GROOVE, short, ""));
    all.extend(passes.map(|k| k.by("base", dropped)));
    // (A second rod keeps the ring from turning.)
    let rod = ", along(6mm, -20mm, 90mm, 30mm)";
    let sleeve = ", along(12mm, 0mm, 15mm, 30mm), slab(0mm, 15mm, 6mm, 26mm, -2mm, 2mm)";
    let bore = ", along(6.8mm, -10mm, 30mm, 30mm)";
    let wall = format!("{TAB}, slab(-20mm, -18mm, 0mm, 40mm, -12mm, 12mm)");
    for (kind, name) in [("rail", "two_rails"), ("slide", "rail_and_slide")] {
        for mut k in ring(name, Held, (rod, bore, &wall, sleeve)) {
            let second = format!("    {kind}(provide(base.way2, Fit {{ d: 6mm }}, along(6mm, 0mm, 15mm, 30mm)), provide(ring.bore2, Fit {{ d: 6.8mm }}, along(6.8mm, 0mm, 15mm, 30mm)), 0mm, 1mm);\n    emit ");
            k.source = k.source.replace("    emit ", &second);
            k.right = vec![Held; 4];
            all.push(k);
        }
    }
    // Two rails on one rod do not.
    for mut k in ring("one_rod_twice", Out, ("", "", TAB, "")) {
        let second = "    rail(provide(base.way2, Fit { d: 8mm }, along(8mm, 2mm, 12mm, 0mm)), provide(ring.bore2, Fit { d: 8.8mm }, along(8.8mm, 2mm, 12mm, 0mm)), 0mm, 1mm);\n    emit ";
        k.source = k.source.replace("    emit ", second);
        k.right = vec![Out, Held, Out, Held];
        all.push(k.by("base", TURNED));
    }
    // A `rail` beside a `pivot` on one pin ties the lever's turn only where there is a key.
    let key = "slab(0mm, 5mm, -1mm, 1mm, -1mm, 20mm)";
    let lever = |name: &str, right: Right, key: &str| {
        let body = frame(&format!(
            "up(8mm, -1mm, 20mm), {key}, slab(15mm, 31mm, -3mm, 3mm, 12mm, 15mm)"
        ));
        let body = format!("{body}
    let hub = cut(fuse(up(16mm, 2mm, 8mm), slab(0mm, 25mm, -3mm, 3mm, 2mm, 8mm)), fuse(up(8.4mm, 1mm, 9mm), slab(0mm, 5.3mm, -1.2mm, 1.2mm, 1mm, 9mm)));
{}
    rail(provide(base.key, Fit {{ d: 8mm }}, up(8mm, 2mm, 8mm)), provide(hub.way, Fit {{ d: 8.4mm }}, up(8.4mm, 2mm, 8mm)), 0mm, 1mm);", pivot(8.0));
        known(name, &[right, Held, right, Held], &body, "base, hub")
    };
    all.push(lever("key_beside_a_pivot", Held, key));
    let turned = "cut(fuse(up(50.4mm, 2mm, 8mm), up(16mm, 2mm, 40mm), slab(-25mm, 0mm, -3mm, 3mm, 2mm, 40mm)), fuse(up(8.4mm, 1mm, 41mm), slab(-5.3mm, 0mm, -1.2mm, 1.2mm, 1mm, 41mm)))";
    all.push(lever("rail_beside_a_pivot", Out, "up(7mm, -1mm, 20mm)").by("base", turned));
    all
}

// Value: protects=a stop holds a `rail`'s carriage only at every angle that its guide leaves it, whichever is
// named first; fails_when=the word `rail` stands for a turn that nothing stops (#546), or a feather or a second
// rod that does stop it is no longer seen
#[test]
fn a_ring_on_a_rod() {
    check(rings());
}

// ---- A sleeve with a nose on a long arm ----

/// Tilted by the play of its guide the nose of `Out` passes below the stop: worked out box by box.
fn arm(seed: u64) -> Known {
    let r = &mut Draw(seed.wrapping_mul(6151) + 3);
    let right = [Out, Held][(seed % 2) as usize];
    let (p, len) = (r.within(0.15, 0.4), r.within(8.0, 30.0));
    let (far, gap) = (r.within(20.0, 90.0), r.within(3.0, 20.0));
    let q = 5.0 + p;
    let piece = |x: Span, y: Span, z: Span| [x, y, z];
    let sleeve = [
        piece((-len, 0.0), (q, 9.0), (-9.0, 9.0)),
        piece((-len, 0.0), (-9.0, -q), (-9.0, 9.0)),
        piece((-len, 0.0), (-q - 0.5, q + 0.5), (q, 9.0)),
        piece((-len, 0.0), (-q - 0.5, q + 0.5), (-9.0, -q)),
        piece((-len, 0.0), (-3.0, 3.0), (8.5, 16.0)),
        piece((-len, far), (-3.0, 3.0), (12.0, 16.0)),
        piece((far - 4.0, far), (-3.0, 3.0), (15.0, 20.0)),
    ];
    // Tilted by `a` about the middle of the sleeve, and from there straight on by `to`.
    let tilted = |a: f64, to: f64| {
        sleeve.map(|[x, y, z]| {
            let corners = [(x.0, z.0), (x.0, z.1), (x.1, z.0), (x.1, z.1)];
            let at = corners.map(|(x, z)| {
                let x = x + 0.5 * len;
                (
                    x * a.cos() + z * a.sin() - 0.5 * len,
                    z * a.cos() - x * a.sin(),
                )
            });
            let ends = |of: [f64; 4]| {
                let ends = (f64::INFINITY, f64::NEG_INFINITY);
                of.iter().fold(ends, |e, v| (e.0.min(*v), e.1.max(*v)))
            };
            let (x, z) = (ends(at.map(|c| c.0)), ends(at.map(|c| c.1)));
            [(x.0, x.1 + to), y, z]
        })
    };
    let fits = |a: f64| {
        let at = tilted(a, 0.0);
        at[2][2].0 >= 5.0 && at[3][2].1 <= -5.0 && at[5][2].0 >= 5.0
    };
    let most = (1..=1000)
        .map(|k| 4e-4 * f64::from(k))
        .take_while(|a| fits(*a));
    let most = most.last().expect("some tilt");
    let sinks = 20.0 - tilted(most, 0.0)[6][2].1;
    let caught = match right {
        Out | Off => r.within(0.3, 0.9) * sinks,
        Held => 1.6 * (2.0 * p * far / len + p) + 0.3,
    };
    let stop = (far + gap, far + gap + 4.0);
    let end = stop.1 + 30.0;
    let back = (-len - 30.0, -len - 26.0);
    let roof = 24.0 + caught;
    let base = [
        slab((back.0, end), (-5.0, 5.0), (-5.0, 5.0)),
        slab((back.0, stop.1), (-4.0, 4.0), (roof, roof + 3.0)),
        slab(back, (-4.0, 4.0), (4.0, roof + 1.0)),
        slab(stop, (-4.0, 4.0), (20.0 - caught, roof + 1.0)),
    ];
    let car = sleeve.map(|[x, y, z]| slab(x, y, z));
    let body = format!(
        "    let base = fuse({});\n    let car = fuse({});
    rail(provide(base.way, Fit {{ d: 1mm }}, along(1mm, -5mm, 0mm, 0mm)), provide(car.way, Fit {{ d: 1mm }}, along(1mm, -5mm, 0mm, 0mm)), 0mm, 1mm);",
        base.join(", "),
        car.join(", ")
    );
    let k = known(format!("arm_{seed}"), &[right, Held], &body, "base, car");
    if right == Held {
        return k;
    }
    // (Each step of the tilt, and then all the way until the sleeve is off the bar.)
    let mut swept: Vec<[Span; 3]> = tilted(most, end + len + 1.0).to_vec();
    swept.extend((0..=8).flat_map(|k| tilted(most * f64::from(k) / 8.0, 0.0)));
    let swept: Vec<String> = swept.iter().map(|[x, y, z]| slab(*x, *y, *z)).collect();
    k.by("base", format!("union({})", swept.join(", ")))
}

// Value: protects=a sleeve whose nose the stop catches by more than any tilt gives stays held; fails_when=it does
// not; no_claim=the tilt itself, which nothing asks yet: those that get out stand in UNSEEN
#[test]
fn a_sleeve_that_tilts() {
    check(seeds(8).map(arm).collect());
}

// ---- A part in a pocket below a lid ----

const NESTED: &str = "    nest(provide(base.pocket, Fit { d: 1mm }, up(1mm, 5mm, 6mm)), provide(part.foot, Fit { d: 1mm }, up(1mm, 5mm, 6mm)));
    glue(provide(base.top, Fit { d: 1mm }, move(up(1mm, 30mm, 31mm), 35mm, 0mm, 0mm)), provide(lid.under, Fit { d: 1mm }, move(up(1mm, 30mm, 31mm), 35mm, 0mm, 0mm)));";

/// `part` stands at z = 5 in `pocket` (cut from a block whose top is at z = 5 + `deep`); the lid is on a post beside it
/// (x = 30 to 40).
fn nested(name: &str, right: [Right; 2], deep: f64, [pocket, part, lid]: [&str; 3]) -> [Known; 2] {
    let block = slab((-30.0, 40.0), (-30.0, 30.0), (0.0, 5.0 + deep));
    let post = slab((30.0, 40.0), (-30.0, 30.0), (4.0, 30.0));
    let body = format!(
        "    let base = fuse(cut({block}, {pocket}), {post});\n    let part = {part};
    let lid = fuse(slab(30mm, 40mm, -30mm, 30mm, 30mm, 35mm), {lid});\n{NESTED}"
    );
    let first = known(name, &right, &body, "base, part, lid");
    let second = first.listed("part, base, lid");
    [first, second]
}

/// A lid from `x` on, `z` above 0, up to its post's top.
fn lid(x: f64, z: f64) -> String {
    let (over, hangs) = (slab((x, 31.0), (-30.0, 30.0), (z, 33.0)), z < 30.0);
    // (Clear of the post.)
    let cut = slab((29.9, 32.0), (-31.0, 31.0), (z - 1.0, 30.0));
    if hangs {
        format!("cut({over}, {cut})")
    } else {
        over
    }
}

/// One with sides or a round one, `half` from its middle to its side.
fn standing(round: bool, half: f64, z: Span) -> String {
    match round {
        true => up(2.0 * half, z),
        false => slab((-half, half), (-half, half), z),
    }
}

fn drawn_nest(seed: u64) -> Vec<Known> {
    let r = &mut Draw(seed.wrapping_mul(3571) + 11);
    let (kind, round) = (seed % 4, (seed / 4).is_multiple_of(2));
    let (half, play) = (r.within(8.0, 14.0), r.within(0.4, 1.2));
    let (deep, tall) = (r.within(3.0, 8.0), r.within(4.0, 12.0));
    let top = 5.0 + tall;
    let shape = if round { "disc" } else { "block" };
    let mut pocket = standing(round, half + play, (5.0, 40.0));
    let part = standing(round, half, (5.0, top));
    // A square one does not turn in its pocket, and a round one may.
    let (name, caught, gap, way) = match kind {
        0 => (
            "under_lid",
            r.within(1.0, 2.0) * half,
            r.within(0.1, 0.3) * deep,
            None,
        ),
        1 => {
            // The lid catches it by less than its play.
            let (caught, gap) = (r.within(0.2, 0.8) * play, r.within(0.1, 0.5) * deep);
            let aside = standing(round, half, (5.0, 60.0));
            let by = 0.5 * (caught + play);
            let way = format!("union({part}, move({aside}, -{by:.4}mm, 0mm, 0mm))");
            ("beside_lid", caught, gap, Some(way))
        }
        2 => {
            // It is out of its pocket before it comes to the lid.
            let (over, gap) = (0.5 * deep + 0.5, deep + r.within(1.0, 6.0));
            let lifts = standing(round, half, (5.0, top + deep + 0.5));
            let low = 5.0 + deep + 0.25;
            let goes = slab((-90.0, 0.0), (-half, half), (low, low + tall));
            (
                "below_lid",
                half + over,
                gap,
                Some(format!("union({lifts}, {goes})")),
            )
        }
        _ => {
            // Its pocket is open to -Y.
            let open = slab((-half - play, half + play), (-31.0, 0.0), (5.0, 40.0));
            pocket = format!("fuse({pocket}, {open})");
            let goes = slab((-half, half), (-90.0, 0.0), (5.0, top));
            let way = format!("union({part}, {goes})");
            (
                "open_wall",
                r.within(1.0, 2.0) * half,
                0.3 * deep,
                Some(way),
            )
        }
    };
    let lid = lid(half - caught, top + gap);
    // (A block that has left its pocket turns, too.)
    let turns = if kind == 3 && !round { Out } else { Held };
    let right = [if kind == 0 { Held } else { Out }, turns];
    let name = format!("{shape}_{name}_{seed}");
    let both = nested(&name, right, deep, [&pocket, &part, &lid]);
    both.into_iter()
        .map(|k| match &way {
            Some(way) => k.by("fuse(base, lid)", way.clone()),
            None => k,
        })
        .collect()
}

fn nests() -> Vec<Known> {
    let mut all: Vec<Known> = seeds(8).flat_map(drawn_nest).collect();
    let full = lid(-12.0, 12.5);
    // On a plain face.
    let plain = slab((-31.0, 29.9), (-31.0, 31.0), (5.0, 40.0));
    let goes = slab((-10.0, 10.0), (-90.0, 0.0), (5.0, 12.0));
    let disc = up(20.0, (5.0, 12.0));
    let way = format!("union({disc}, {goes})");
    let flat = nested("disc_on_a_face", [Out, Held], 5.0, [&plain, &disc, &full]);
    all.extend(flat.map(|k| k.by("fuse(base, lid)", way.clone())));
    // In a hole through the plate, which nobody asks for a floor.
    let hole = slab((-10.2, 10.2), (-10.2, 10.2), (-1.0, 40.0));
    let block = slab((-10.0, 10.0), (-10.0, 10.0), (5.0, 12.0));
    let falls = slab((-10.0, 10.0), (-10.0, 10.0), (-60.0, 12.0));
    let through = nested("no_floor", [Out, Held], 5.0, [&hole, &block, &full]);
    all.extend(through.map(|k| k.by("fuse(base, lid)", falls.clone())));
    // Wheels with flats that stand in a disc of 20 mm: nothing stops their turn in a round pocket.
    let round = up(20.4, (5.0, 40.0));
    for n in [6, 24, 36] {
        let flats = 20.0 * (std::f64::consts::PI / f64::from(n)).cos();
        let wheel = format!(
            "move(extrude(regular_profile({n}, {flats:.4}mm), 7mm, datum_z()), 0mm, 0mm, 5mm)"
        );
        let turning = nested(
            &format!("wheel_{n}"),
            [Held, Out],
            5.0,
            [&round, &wheel, &full],
        );
        all.extend(turning.map(|k| k.by("fuse(base, lid)", disc.clone())));
    }
    // A cap that is bolted on a stud beside a wall: the bolt lets it turn, and the wall does not stop that. Flats do.
    let turned = "cut(up(34mm, 10mm, 18mm), up(6.2mm, 9mm, 16mm))".to_string();
    for (name, right, stud, socket) in [
        (
            "cap_on_a_stud",
            Out,
            up(6.0, (9.0, 15.0)),
            up(6.4, (9.0, 16.0)),
        ),
        (
            "cap_on_flats",
            Held,
            slab((-3.0, 3.0), (-2.2, 2.2), (9.0, 15.0)),
            slab((-3.1, 3.1), (-2.3, 2.3), (9.0, 16.0)),
        ),
    ] {
        let body = format!(
            "    let base = cut(fuse(slab(-30mm, 30mm, -30mm, 30mm, 0mm, 10mm), slab(18mm, 30mm, -30mm, 30mm, 9mm, 40mm), {stud}), up(2.5mm, 4mm, 20mm));
    let cap = cut(slab(-12mm, 12mm, -12mm, 12mm, 10mm, 18mm), fuse({socket}, up(3.4mm, 9mm, 19mm)));
    nest(provide(base.stud, Fit {{ d: 6mm }}, up(6mm, 10mm, 15mm)), provide(cap.socket, Fit {{ d: 6mm }}, up(6mm, 10mm, 15mm)));
    bolt(provide(base.thread, Fit {{ d: 3mm }}, up(3mm, 16mm, 17mm)), provide(cap.hole, Fit {{ d: 3mm }}, up(3mm, 16mm, 17mm)), cap_screw(M3, 12));"
        );
        let k = known(name, &[right], &body, "base, cap");
        all.push(if right == Out {
            k.by("base", turned.clone())
        } else {
            k
        });
    }
    // A disc with a flat, in a pocket with one.
    let flat = |r: f64| {
        format!(
            "cut({}, slab(-20mm, 20mm, {r}mm, 20mm, 4mm, 41mm))",
            up(2.0 * (r + 3.0), (5.0, 40.0))
        )
    };
    let part = format!("cut({}, slab(-20mm, 20mm, 7mm, 20mm, 4mm, 41mm))", disc);
    all.extend(nested(
        "flat_in_a_flat",
        [Held, Held],
        5.0,
        [&flat(7.2), &part, &full],
    ));
    all
}

// Value: protects=a nested part is held only where its finished pocket holds it to the side until the lid is in
// the way, wherever its play lets it be, and its turn only where the pocket stops it, whichever is listed first;
// fails_when=the word `nest` stands for any of that (#653 #654 #655), or a part under a lid is not decided any more
#[test]
fn a_part_in_a_pocket() {
    check(nests());
}

// ---- Parts that hold each other ----

/// The blocks that are held, `up[i]`: which way block `i` leaves (else down). `below`: of two that meet, the one
/// that is below the other, where a block may stand for the machine itself (`up.len()`). They are taken out as long
/// as one of them can go: it stays only where a row of those that stay stands between it and the machine.
fn stay(up: &[bool], below: &[(usize, usize)]) -> Vec<bool> {
    let ground = up.len();
    let mut stays = vec![true; ground + 1];
    loop {
        let reaches = |from: usize, to: usize| {
            let mut seen = vec![from];
            let mut k = 0;
            while let Some(&at) = seen.get(k) {
                let next = below.iter().filter(|e| e.0 == at && stays[e.1]);
                let next: Vec<usize> = next.map(|e| e.1).filter(|m| !seen.contains(m)).collect();
                seen.extend(next);
                k += 1;
            }
            seen.contains(&to)
        };
        let goes = (0..ground).find(|&i| {
            let (from, to) = if up[i] { (i, ground) } else { (ground, i) };
            stays[i] && !reaches(from, to)
        });
        match goes {
            Some(i) => stays[i] = false,
            None => break stays,
        }
    }
}

/// Two to five blocks in a row, in pockets of one plate (z = 0 to 20) from above and from below. Each may have an
/// arm, of one piece with it or glued on, that reaches over or under others, each arm in a lane of its own.
fn drawn_circle(seed: u64) -> Known {
    let r = &mut Draw(seed.wrapping_mul(7919) + 5);
    let n = 2 + (seed % 4) as usize;
    let mid = |i: usize| 14.0 * i as f64;
    let (mut cut, mut body, mut joints) = (Vec::new(), String::new(), String::new());
    let (mut up, mut below, mut members) = (Vec::new(), Vec::new(), Vec::new());
    let mut arms = Vec::new();
    for i in 0..n {
        up.push(r.within(0.0, 1.0) < 0.7);
        let (pocket, seat) = if up[i] {
            ((12.0, 21.0), (n, i))
        } else {
            ((-1.0, 8.0), (i, n))
        };
        cut.push(slab((mid(i) - 4.2, mid(i) + 4.2), (-4.2, 4.2), pocket));
        below.push(seat);
    }
    // The block's place on the plate, by the way it leaves.
    let foot = |i: usize| {
        let (at, turn) = if up[i] {
            (12.0, "0deg")
        } else {
            (8.0, "180deg")
        };
        let foot = format!("rotate(up(1mm, 0mm, 1mm), 1, 0, 0, {turn})");
        format!("move({foot}, {:.1}mm, 0mm, {at:.1}mm)", mid(i))
    };
    let glued = |a: &str, b: &str, at: &str| {
        format!("    glue(provide({a}, Fit {{ d: 1mm }}, {at}), provide({b}, Fit {{ d: 1mm }}, {at}));\n")
    };
    for (i, &lifts) in up.iter().enumerate() {
        let stands = if lifts { (12.0, 20.0) } else { (0.0, 8.0) };
        let block = slab((mid(i) - 4.0, mid(i) + 4.0), (-4.0, 4.0), stands);
        joints += &format!(
            "    nest(provide(plate.s{i}, Fit {{ d: 1mm }}, {at}), provide(p{i}.foot, Fit {{ d: 1mm }}, {at}));\n",
            at = foot(i)
        );
        members.push((format!("p{i}"), Some(i)));
        // A lid beyond all arms.
        if r.within(0.0, 1.0) < 0.2 {
            let (z, post) = if lifts {
                ((23.0, 25.0), (20.0, 25.0))
            } else {
                ((-5.0, -3.0), (-5.0, 0.0))
            };
            let across = (mid(i) - 4.0, mid(i) + 4.0);
            let (over, post) = (
                slab(across, (-6.0, 12.0), z),
                slab(across, (8.0, 12.0), post),
            );
            body += &format!("    let lid{i} = fuse({over}, {post});\n");
            let at = if lifts { 20.0 } else { 0.0 };
            let at = format!("move(up(1mm, 0mm, 1mm), {:.1}mm, 10mm, {at:.1}mm)", mid(i));
            joints += &glued(&format!("plate.l{i}"), &format!("lid{i}.foot"), &at);
            members.push((format!("lid{i}"), None));
            below.push(if lifts { (i, n) } else { (n, i) });
        }
        if r.within(0.0, 1.0) < 0.15 {
            body += &format!("    let p{i} = {block};\n");
            continue;
        }
        let over = lifts == (r.within(0.0, 1.0) < 0.7);
        let to = (i + 1 + r.within(0.0, (n - 1) as f64 - 0.01) as usize) % n;
        let lane = 1.6 * (i as f64 - 0.5 * (n - 1) as f64);
        let level = 0.3 + 0.35 * i as f64;
        let z = if over {
            (20.0 + level, 20.3 + level)
        } else {
            (-0.3 - level, -level)
        };
        let reach = (mid(i.min(to)) - 1.0, mid(i.max(to)) + 1.0);
        let wide = |by: f64| (lane - by, lane + by);
        let mast = if over {
            (stands.1, z.1)
        } else {
            (z.0, stands.0)
        };
        let mast = slab((mid(i) - 0.4, mid(i) + 0.4), wide(0.4), mast);
        let arm = format!("fuse({mast}, {})", slab(reach, wide(0.4), z));
        if r.within(0.0, 1.0) < 0.5 {
            body += &format!("    let p{i} = fuse({block}, {arm});\n");
        } else {
            body += &format!("    let p{i} = {block};\n    let arm{i} = {arm};\n");
            let at = if over { stands.1 } else { stands.0 - 1.0 };
            let at = format!(
                "move(up(0.6mm, 0mm, 1mm), {:.1}mm, {lane:.2}mm, {at:.1}mm)",
                mid(i)
            );
            joints += &glued(&format!("p{i}.top"), &format!("arm{i}.foot"), &at);
            members.push((format!("arm{i}"), None));
        }
        if over == lifts {
            arms.push((i, reach));
        }
        // Through the plate: in a hole of its own, or in a slot that lets the whole arm through.
        if over != lifts {
            let slot = r.within(0.0, 1.0) < 0.7;
            let long = if slot {
                (reach.0 - 0.3, reach.1 + 0.3)
            } else {
                (mid(i) - 0.7, mid(i) + 0.7)
            };
            cut.push(slab(long, wide(0.65), (-1.0, 21.0)));
            if !slot {
                below.push(if lifts { (i, n) } else { (n, i) });
            }
        }
        for j in (0..n).filter(|&j| j != i) {
            if reach.0 < mid(j) && mid(j) < reach.1 {
                below.push(if over { (j, i) } else { (i, j) });
            }
        }
    }
    // An arm runs into the lid of a block it reaches over.
    for (i, reach) in arms {
        let lid = |j: usize| members.iter().any(|m| m.0 == format!("lid{j}"));
        if (0..n).any(|j| up[j] == up[i] && lid(j) && reach.0 < mid(j) && mid(j) < reach.1) {
            below.push(if up[i] { (i, n) } else { (n, i) });
        }
    }
    let stays = stay(&up, &below);
    for k in (1..members.len()).rev() {
        members.swap(k, r.within(0.0, k as f64 + 0.99) as usize);
    }
    let blocks = members.iter().filter_map(|m| m.1);
    let right: Vec<Right> = blocks
        .flat_map(|i| [if stays[i] { Held } else { Out }, Held])
        .collect();
    let plate = slab((-8.0, mid(n - 1) + 8.0), (-12.0, 12.0), (0.0, 20.0));
    let body = format!(
        "    let plate = cut({plate}, fuse({}));\n{body}{joints}",
        cut.join(", ")
    );
    let names: Vec<String> = members.into_iter().map(|m| m.0).collect();
    known(
        format!("circle_{seed}"),
        &right,
        &body,
        &format!("plate, {}", names.join(", ")),
    )
}

/// Of the blocks `p0`, `p1`, … in a plate `x`, 24 mm wide and 20 mm high: which way each leaves, where its foot is and
/// what it is made of.
fn blocks(
    name: String,
    right: &[Right],
    (x, pockets): (Span, &str),
    blocks: &[(&str, &str, &str)],
    order: &[usize],
) -> Known {
    let plate = slab(x, (-12.0, 12.0), (0.0, 20.0));
    let mut body = format!("    let plate = cut({plate}, fuse({pockets}));\n");
    for (i, (turn, foot, solid)) in blocks.iter().enumerate() {
        let at = format!("move(rotate(up(1mm, 0mm, 1mm), {turn}), {foot})");
        body += &format!(
            "    let p{i} = {solid};
    nest(provide(plate.s{i}, Fit {{ d: 1mm }}, {at}), provide(p{i}.foot, Fit {{ d: 1mm }}, {at}));\n"
        );
    }
    let right: Vec<Right> = order.iter().flat_map(|&i| [right[i], Held]).collect();
    let members: Vec<String> = order.iter().map(|i| format!("p{i}")).collect();
    let name = format!("{name}_{}", members.concat().replace('p', ""));
    known(
        name,
        &right,
        &body,
        &format!("plate, {}", members.join(", ")),
    )
}

const UP: &str = "1, 0, 0, 0deg";
const DOWN: &str = "1, 0, 0, 180deg";

/// Circles built by hand.
fn built_circles() -> Vec<Known> {
    let mut all = Vec::new();
    // Two blocks that leave up, with arms over each other, and a cap over the first one that leaves down: it meets
    // the cap and the other's arm at the same height.
    let pockets = "slab(-4.2mm, 4.2mm, -4.2mm, 4.2mm, 12mm, 21mm), slab(9.8mm, 18.2mm, -4.2mm, 4.2mm, 12mm, 21mm), slab(-18.2mm, -9.8mm, -4.2mm, 4.2mm, -1mm, 8mm), slab(-15.3mm, 1.3mm, -2.65mm, -1.35mm, -1mm, 21mm)";
    let level = [
        (UP, "0mm, 0mm, 12mm", "fuse(slab(-4mm, 4mm, -4mm, 4mm, 12mm, 20mm), slab(-0.4mm, 0.4mm, -0.4mm, 0.4mm, 20mm, 21.8mm), slab(-1mm, 15mm, -0.4mm, 0.4mm, 21.5mm, 21.8mm))"),
        (UP, "14mm, 0mm, 12mm", "fuse(slab(10mm, 18mm, -4mm, 4mm, 12mm, 20mm), slab(13.6mm, 14.4mm, 1.6mm, 2.4mm, 20mm, 20.8mm), slab(-1mm, 15mm, 1.6mm, 2.4mm, 20.5mm, 20.8mm))"),
        (DOWN, "-14mm, 0mm, 8mm", "fuse(slab(-18mm, -10mm, -4mm, 4mm, 0mm, 8mm), slab(-14.4mm, -13.6mm, -2.4mm, -1.6mm, 8mm, 20.8mm), slab(-15mm, 1mm, -2.4mm, -1.6mm, 20.5mm, 20.8mm))"),
    ];
    let plate = ((-22.0, 22.0), pockets);
    for order in [[0, 1, 2], [0, 2, 1], [1, 2, 0], [2, 0, 1]] {
        all.push(blocks("level".into(), &[Held; 3], plate, &level, &order));
    }
    // A pad in a pocket 3 mm deep, and over it the arm of a block that leaves down and goes `deep` mm back up.
    for (name, right, deep) in [("deep", Out, 14.0), ("shallow", Held, 9.0)] {
        let pockets = format!("slab(-4.2mm, 4.2mm, -4.2mm, 4.2mm, 17mm, 21mm), slab(9.8mm, 18.2mm, -4.2mm, 4.2mm, -1mm, {deep}mm), slab(-1.3mm, 14.7mm, 1.35mm, 2.65mm, -1mm, 21mm)");
        let pair = [
            (UP, "0mm, 0mm, 17mm", "slab(-4mm, 4mm, -4mm, 4mm, 17mm, 23mm)"),
            (DOWN, "14mm, 0mm, 8mm", "fuse(slab(10mm, 18mm, -4mm, 4mm, 0mm, 8mm), slab(13.6mm, 14.4mm, 1.6mm, 2.4mm, 8mm, 23.6mm), slab(-1mm, 15mm, 1.6mm, 2.4mm, 23.3mm, 23.6mm))"),
        ];
        let way = "fuse(slab(-4mm, 4mm, -4mm, 4mm, 17mm, 27mm), slab(-60mm, 4mm, -4mm, 4mm, 20.1mm, 27mm))";
        for order in [[0, 1], [1, 0]] {
            let k = blocks(
                name.into(),
                &[right; 2],
                ((-22.0, 22.0), &pockets),
                &pair,
                &order,
            );
            all.push(if right == Out {
                k.by("fuse(plate, move(p1, 0mm, 0mm, 4mm))", way)
            } else {
                k
            });
        }
    }
    // A peg that leaves up and a plug that leaves to the side, each with a slope in the other's way: both at once they
    // get out along the slopes.
    let past = |c: f64| {
        format!("move(rotate(slab(-60mm, 60mm, -20mm, 20mm, 0mm, 60mm), 0, 1, 0, 45deg), 0mm, 0mm, {c}mm)")
    };
    let peg = format!("fuse(slab(-4mm, 4mm, -4mm, 4mm, 12mm, 20mm), cut(slab(-2mm, 4mm, 1mm, 3mm, 19mm, 26mm), {}), slab(-2mm, 2mm, -3mm, -1mm, 19mm, 30mm), slab(-2mm, 18mm, -3mm, -1mm, 28mm, 30mm), intersect(slab(12mm, 18mm, -3mm, -1mm, 22mm, 29mm), {}))", past(26.0), past(40.0));
    let plug = format!("fuse(slab(12mm, 20mm, -4mm, 4mm, 6mm, 14mm), slab(20mm, 22mm, 1mm, 3mm, 6mm, 28mm), intersect(slab(0mm, 22mm, 1mm, 3mm, 22mm, 28mm), {}), slab(20mm, 22mm, -3mm, -1mm, 6mm, 21.5mm), slab(12mm, 22mm, -3mm, -1mm, 20.3mm, 21.5mm), cut(slab(12mm, 18mm, -3mm, -1mm, 21mm, 27mm), {}))", past(26.3), past(39.7));
    // The same with a strap that covers the peg by less than it can slide before the peg's finger stops it.
    let finger = "fuse(slab(-4mm, 4mm, -4mm, 4mm, 12mm, 20mm), slab(-1mm, 1mm, -1mm, 1mm, 20mm, 26mm), slab(-1mm, 24.5mm, -1mm, 1mm, 24mm, 26mm), slab(22.5mm, 24.5mm, -1mm, 1mm, 12mm, 26mm))";
    let strap = |to: &str| {
        format!("fuse(slab(12mm, 20mm, -4mm, 4mm, 6mm, 14mm), slab(20mm, 22mm, -4mm, 4mm, 6mm, 22mm), slab({to}mm, 22mm, -4mm, 4mm, 20.3mm, 22mm))")
    };
    let pockets = "slab(-4.2mm, 4.2mm, -4.2mm, 4.2mm, 12mm, 21mm), slab(12mm, 21mm, -4.2mm, 4.2mm, 5.8mm, 14.2mm)";
    let (edge, strap) = (strap("3.7"), strap("1.5"));
    for (name, right, peg, plug) in [
        ("slopes", Out, peg.as_str(), plug.as_str()),
        ("edge", Out, finger, edge.as_str()),
        ("strap", Held, finger, strap.as_str()),
    ] {
        let pair = [
            (UP, "0mm, 0mm, 12mm", peg),
            ("0, 1, 0, 90deg", "12mm, 0mm, 10mm", plug),
        ];
        for order in [[0, 1], [1, 0]] {
            all.push(blocks(
                name.into(),
                &[right; 2],
                ((-10.0, 20.0), pockets),
                &pair,
                &order,
            ));
        }
    }
    all
}

// Value: protects=parts that only hold each other are held where one leaves up and the other one down or to the side
// and none gets out of its seat while the others go along, and not where they leave as one, glued arms and lids or
// not, in any order of the list; fails_when=what is fixed to a part counts as held before that part does (#677), a
// stop of a circle counts where it is drawn only (#689), or a rivet of two halves is not decided any more
#[test]
fn parts_that_hold_each_other() {
    let drawn = seeds(12).map(drawn_circle);
    let mut untold = check(built_circles().into_iter().chain(drawn).collect());
    if by_hand().is_none() {
        untold.sort_unstable();
        assert_eq!(untold, UNTOLD, "ways out that are left open");
    }
}

// ---- The designs of the issues ----

fn frame(more: &str) -> String {
    format!("    let base = fuse(slab(-20mm, 40mm, -20mm, 20mm, -5mm, 0mm), slab(30mm, 40mm, -20mm, 20mm, -1mm, 40mm), {more});")
}

fn pivot(d: f64) -> String {
    let bore = if d > 50.0 { 83.4 } else { 8.4 };
    format!("    pivot(provide(base.pin, Fit {{ d: {d}mm }}, up({d}mm, 2mm, 8mm)), provide(hub.bore, Fit {{ d: {bore}mm }}, up({bore}mm, 2mm, 8mm)));")
}

/// Pins (Ø 0.4) at `at` that hold a large hub on a low foot, and slots for them in the hub, if any.
fn prongs(at: &[(f64, f64)], slotted: bool) -> String {
    let pins = at.iter().map(|(x, y)| {
        format!("move(cylinder(0.4mm, 7.1mm, datum_z()), {x:.4}mm, {y:.4}mm, 2.9mm)")
    });
    let pins = pins.collect::<Vec<_>>().join(", ");
    let mut rows: Vec<f64> = at.iter().map(|p| (p.1 * 1e4).round() / 1e4).collect();
    rows.sort_by(f64::total_cmp);
    rows.dedup();
    let slots = rows.iter().filter(|_| slotted);
    let slots: Vec<String> = slots
        .map(|y| format!(", {}", slab((0.0, 90.0), (y - 0.3, y + 0.3), (1.0, 6.0))))
        .collect();
    format!(
        "    let frame = fuse(slab(-110mm, 110mm, -40mm, 40mm, -5mm, 0mm), slab(100mm, 110mm, -29mm, 29mm, -1mm, 15mm), slab(45mm, 110mm, -29mm, 29mm, 13mm, 15mm));
    let base = fuse(frame, up(80mm, -1mm, 3mm), {pins});
    let hub = cut(up(160mm, 2mm, 8mm), fuse(up(83.4mm, 1mm, 5mm), up(83.4mm, 4mm, 9mm){}));\n{}",
        slots.concat(),
        pivot(80.0)
    )
}

fn around(n: u32, r: f64) -> Vec<(f64, f64)> {
    let at = |k| f64::from(k) * std::f64::consts::TAU / f64::from(n);
    (0..n).map(|k| (r * at(k).cos(), r * at(k).sin())).collect()
}

/// The hub up by 1.5 mm, then to -X, its slots along the pins.
const OFF_PRONGS: &str = "union(cut(up(160mm, 2mm, 9.5mm), fuse(up(83.4mm, 1mm, 10mm), SLOTS)), cut(fuse(up(160mm, 3.5mm, 9.5mm), slab(-300mm, 0mm, -80mm, 80mm, 3.5mm, 9.5mm)), fuse(up(83.4mm, 1mm, 10mm), slab(-300mm, 0mm, -41.7mm, 41.7mm, 1mm, 10mm), SLOTS)))";

fn issues() -> Vec<Known> {
    let slots = |at: &[(f64, f64)]| {
        let rows = at
            .iter()
            .map(|p| slab((0.0, 90.0), (p.1 - 0.3, p.1 + 0.3), (1.0, 7.5)));
        OFF_PRONGS.replace("SLOTS", &rows.collect::<Vec<_>>().join(", "))
    };
    let four = [
        (33.26, 13.777),
        (-13.777, 33.26),
        (-33.26, -13.777),
        (13.777, -33.26),
    ];
    let two = [(33.2597, 13.7766), (-33.2597, -13.7766)];
    let rings = [around(16, 36.0), around(16, 30.0)].concat();
    let cap = "cut(slab(-12mm, 31mm, -12mm, 12mm, 23mm, 26mm), cylinder(12mm, 90mm, datum_z()))";
    let hub = |cuts: &str| {
        format!("    let hub = cut(up(20mm, 2mm, 8mm), fuse(up(8.4mm, 1mm, 5mm), up(8.4mm, 4mm, 9mm){cuts}));\n{}", pivot(8.0))
    };
    let car = |parts: &str| {
        format!("    let car = {parts};\n    rail(provide(base.way, Fit {{ d: 8mm }}, along(8mm, 0mm, 15mm, 0mm)), provide(car.body, Fit {{ d: 8.8mm }}, along(8.8mm, 0mm, 15mm, 0mm)), 0mm, 0.05mm);")
    };
    let finger = |y: f64| {
        car(&format!("cut(fuse(along(16mm, 0mm, 15mm, 0mm), slab(0mm, 15mm, -{y}mm, {y}mm, 6mm, 20mm)), along(8.8mm, -10mm, 30mm, 0mm))"))
    };
    // (Turned by a quarter before the ribs, 0.1 mm on past the keys.)
    let quarter = |y: f64| {
        format!("cut(fuse(along(16mm, 0mm, 120mm, 0mm), slab(0mm, 120mm, 6mm, 20mm, -{y}mm, {y}mm)), along(8.8mm, -1mm, 121mm, 0mm))")
    };
    let turn = |x: f64, d: f64| {
        format!(
            "cut(along({d}mm, {x}mm, {:.2}mm, 0mm), along(8.8mm, -1mm, 40mm, 0mm))",
            x + 15.0
        )
    };
    let rails = "along(8mm, -20mm, 90mm, 0mm), slab(-20mm, 75mm, -10mm, 10mm, 25mm, 27mm)";
    let ribs = "slab(-20mm, -18mm, -12mm, 12mm, -12mm, 27mm), slab(16mm, 19mm, -7mm, 7mm, 19.75mm, 27mm), slab(16.4mm, 75mm, 8mm, 10mm, 14mm, 27mm), slab(16.4mm, 75mm, -10mm, -8mm, 14mm, 27mm), slab(50mm, 55mm, -7mm, 7mm, 12mm, 27mm)";
    let keys = "slab(-20mm, -5mm, -12mm, 12mm, -12mm, 27mm), slab(50mm, 55mm, -7mm, 7mm, 12mm, 27mm), slab(-6mm, 0.06mm, 4mm, 6mm, 16mm, 22mm), slab(-6mm, 0.06mm, -6mm, -4mm, 16mm, 22mm)";
    let base = |parts: String| format!("    let base = fuse({parts});");
    let both = |a: String, b: String| format!("{a}\n{b}");
    let trough = "    let trough = cut(slab(-70mm, 70mm, -20mm, 20mm, -8mm, 4.2mm), slab(-50mm, 50mm, -10.2mm, 10.2mm, -3mm, 5mm));
    let base = fuse(trough, slab(-70mm, 18mm, 6.2mm, 20mm, 4.2mm, 12mm), slab(-70mm, 70mm, -20mm, -6.2mm, 4.2mm, 12mm));";
    let tunnel = "    let base = cut(slab(-60mm, 60mm, -12mm, 12mm, -20mm, 20mm), slab(-55mm, 55mm, -7mm, 7mm, -15mm, 15mm));";
    let housing = "up(8mm, -1mm, 10mm), cut(up(26mm, -1mm, 26mm), fuse(up(20.8mm, -1mm, 23mm), up(12mm, 20mm, 27mm)))";
    let slot = ", slab(0mm, 9.5mm, 0.25mm, 1.15mm, 1mm, 9mm), slab(0mm, 9.5mm, -1.15mm, -0.25mm, 1mm, 9mm)";
    let of = |name: &str, right: [Right; 2], body: String| known(name, &right, &body, "base, hub");
    let on = |name: &str, right: [Right; 2], body: String| known(name, &right, &body, "base, car");
    let mut cone = known("cone_628", &[Held, Held], CONE, "base, screwed, lever");
    cone.source = cone.source.replace("cnc_mill", "fdm");
    vec![
        on("groove_408", [Held, Held], both(trough.into(), car("fuse(slab(-15mm, 15mm, -10mm, 10mm, -2.8mm, 4mm), slab(-15mm, 15mm, -6mm, 6mm, -2mm, 22mm))"))),
        // (Off its pin, but not out of the machine: a pivot keeps its hub on the pin.)
        of("sleeve_469", [Held, Held], both(frame(housing), hub(""))),
        of("prongs_479", [Out, Held], prongs(&rings, true)).by("base", slots(&rings)),
        of("prongs_508", [Out, Held], prongs(&four, true)).by("base", slots(&four)),
        of("prongs_511", [Held, Held], prongs(&two, false)),
        of("slot_510", [Held, Held], both(frame(&format!("up(8mm, -1mm, 18mm), {cap}")), hub(slot))),
        on("ribs_564", [Out, Held], both(base(format!("{rails}, {ribs}")), finger(6.0)))
            .by("base", format!("union({}, {})", turn(0.0, 42.0), quarter(6.0))),
        on("keys_565", [Out, Held], both(base(format!("{rails}, {keys}")), finger(2.0)))
            .by("base", format!("union({}, {})", turn(0.1, 40.4), quarter(2.0))),
        // (Its prongs leave it one after the other through the one slot, turned between: no one volume.)
        of("prongs_509", [Out, Held], prongs_one_slot()),
        on("tunnel_566", [Held, Held], both(tunnel.into(), car("slab(-15mm, 15mm, -5mm, 5mm, -5mm, 5mm)"))),
        // (Open to -X. To +X it tilts past the stop: poses on its way.)
        on("tilt_409", [Out, Out], TILTS.into()).by("base", TILTED),
        // (It is 2.2 mm wide, moves 18 mm to the side and stays under the cap with its far side.)
        known("ring_478", &[Held, Held], RING, "base, hub"),
        // (The same without its cap: straight up off its pin.)
        of("slot_510_open", [Out, Held], both(frame("up(8mm, -1mm, 18mm)"), hub(slot)))
            .by("base", "cut(up(20mm, 2mm, 24.1mm), fuse(up(8.4mm, 1mm, 25mm), slab(0mm, 9.5mm, 0.25mm, 1.15mm, 1mm, 25mm), slab(0mm, 9.5mm, -1.15mm, -0.25mm, 1mm, 25mm)))"),
        known("slot_578", &[Out, Out], SLOT, "plate, bar")
            .by("plate", "fuse(up(8mm, 0mm, 60mm), slab(-6mm, 6mm, -30mm, 30mm, 10.2mm, 60mm))"),
        known("path_545", &[Out, Held], PATH, "track, car").by("track", "fuse(slab(14mm, 116mm, -5.15mm, 4.85mm, 5mm, 8mm), along(4mm, 17mm, 113mm, -0.15mm), slab(17mm, 113mm, -1.35mm, 1.05mm, 0mm, 6mm))"),
        cone,
    ]
}

/// A narrow ring on a thin pin, off the foot that it is drawn on, under a cap with a hole of 40.6 mm.
const RING: &str = "    let floor = fuse(slab(-50mm, 70mm, -50mm, 50mm, -5mm, 0mm), slab(65mm, 70mm, -50mm, 50mm, -1mm, 50mm), up(40mm, -1mm, 4mm), up(5mm, 3mm, 13.6mm));
    let base = fuse(floor, cut(slab(-50mm, 70mm, -50mm, 50mm, 14mm, 16mm), up(40.6mm, 0mm, 60mm)));
    let hub = cut(up(45.4mm, 2mm, 8mm), up(41mm, 1mm, 9mm));
    pivot(provide(base.pin, Fit { d: 40mm }, up(40mm, 2mm, 8mm)), provide(hub.bore, Fit { d: 41mm }, up(41mm, 2mm, 8mm)));";

/// A plate with a slot that is open at the top, and a pin in it on a bar that lies over the plate.
const SLOT: &str = "    let plate = cut(slab(-20mm, 60mm, -20mm, 20mm, 0mm, 10mm), slab(-4.2mm, 44.2mm, -4.2mm, 4.2mm, -1mm, 11mm));
    let bar = fuse(up(8mm, 0mm, 12mm), slab(-6mm, 6mm, -30mm, 30mm, 10.2mm, 15.2mm));
    rail(provide(plate.slot, Fit { d: 8.4mm }, move(along(8.4mm, -4mm, 6mm, 0mm), 0mm, 0mm, 5mm)), provide(bar.pin, Fit { d: 8mm }, move(along(8mm, -4mm, 6mm, 0mm), 0mm, 0mm, 5mm)), 0mm, 38mm, 0mm);";

/// A tenon under two lips; behind a portal its guide is a closed chamber, 6 mm wider than the carriage all round.
const CHAMBER: &str = "    let slot = cut(slab(-25mm, 30mm, -24mm, 24mm, -20mm, 3.8mm), fuse(slab(-20mm, 31mm, -5.3mm, 5.3mm, -1.8mm, 1.8mm), slab(-20mm, 31mm, -2.3mm, 2.3mm, 1mm, 5mm)));
    let portal = cut(slab(26mm, 30mm, -24mm, 24mm, 3mm, 26mm), slab(25mm, 31mm, -8.4mm, 8.4mm, 2mm, 10.4mm));
    let chamber = cut(slab(29mm, 64mm, -24mm, 24mm, -20mm, 26mm), slab(28mm, 60mm, -14mm, 14mm, -8mm, 16mm));
    let base = fuse(slot, portal, chamber);
    let car = fuse(slab(0mm, 15mm, -5mm, 5mm, -1.5mm, 1.5mm), slab(0mm, 15mm, -2mm, 2mm, 1mm, 9mm), slab(0mm, 15mm, -8mm, 8mm, 7mm, 10mm));
    rail(provide(base.way, Fit { d: 3mm }, along(3mm, 0mm, 15mm, 0mm)), provide(car.body, Fit { d: 3.2mm }, along(3.2mm, 0mm, 15mm, 0mm)), 0mm, 1mm);";

/// Two short rods in a closed box that leaves the hub 5 mm all round.
fn rods(joint: &str) -> String {
    let bores =
        |to: &str| format!("up(8.4mm, 0mm, {to}), move(up(8.4mm, 0mm, {to}), 20mm, 0mm, 0mm)");
    format!("    let box = cut(slab(-25mm, 45mm, -25mm, 25mm, -5mm, 40mm), slab(-18mm, 38mm, -15mm, 15mm, 0mm, 35mm));
    let base = fuse(box, up(8mm, -1mm, 6mm), move(up(8mm, -1mm, 6mm), 20mm, 0mm, 0mm));
    let hub = cut(slab(-13mm, 33mm, -10mm, 10mm, 1mm, 9mm), fuse({}));
    {joint}", bores("10mm"))
}

/// A guide that ends, or that was never one, in a box that keeps its part in the machine; and beside each one that lasts.
fn boxes() -> Vec<Known> {
    let glued = |at: &str| {
        format!("glue(provide(base.gcap, Fit {{ d: 4mm }}, move(up(4mm, 0mm, 1mm), {at})), provide(cap.gbase, Fit {{ d: 4mm }}, move(up(4mm, 0mm, 1mm), {at})));")
    };
    let of = |kind: &str, (part, d, bore): (&str, &str, &str), z: &str, more: &str| {
        format!("{kind}(provide(base.pin, Fit {{ d: {d} }}, up({d}, {z})), provide({part}.bore, Fit {{ d: {bore} }}, up({bore}, {z})){more});")
    };
    let floor = "slab(-40mm, 40mm, -40mm, 40mm, -5mm, 0mm)";
    let mut all = Vec::new();
    let mut add = |name: &str, right: [Right; 2], body: String, part: &str| {
        let one = known(name, &right, &body, &format!("base, cap, {part}"));
        // (With the part first it is the base that comes off it: the ways change places.)
        let mut other = one.listed(&format!("{part}, base, cap"));
        other.right.reverse();
        all.extend([one, other]);
    };
    // Its bore is open to one side by 8.2 mm and more: the pin leaves it there, and the box keeps it. By 7.8 mm it does not.
    let slotted = |kind: &str, half: f64, more: &str| {
        let hub = format!("cut(up(20mm, 1mm, 7mm), fuse(up(8.4mm, 0mm, 8mm), slab(0mm, 12mm, {:?}mm, {half:?}mm, 0mm, 8mm)))", -half);
        format!(
            "    let base = fuse({floor}, up(8mm, -1mm, 50mm));
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 0mm, 55mm), up(50mm, -1mm, 50mm));
    let hub = {hub};
    {}
    {}",
            of(kind, ("hub", "8mm", "8.4mm"), "1mm, 7mm", more),
            glued("36mm, 36mm, 0mm")
        )
    };
    add("open_bore", [Off; 2], slotted("pivot", 4.5, ""), "hub");
    add(
        "open_bore_rail",
        [Off; 2],
        slotted("rail", 4.1, ", 0mm, 5mm"),
        "hub",
    );
    add("narrow_slot", [Held; 2], slotted("pivot", 3.9, ""), "hub");
    let clip = "cut(up(16mm, 0.5mm, 7mm), fuse(up(8.4mm, 0mm, 8mm), slab(0mm, 12mm, -4.1mm, 4.1mm, 0mm, 8mm)))";
    let clip = format!(
        "    let base = fuse({floor}, up(8mm, -1mm, 7.5mm));
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 0mm, 12mm), up(34mm, -1mm, 7.5mm));
    let hub = {clip};
    {}
    {}",
        of("pivot", ("hub", "8mm", "8.4mm"), "1mm, 7mm", ""),
        glued("36mm, 36mm, 0mm")
    );
    add("clip", [Off; 2], clip, "hub");
    // Past 12 mm the pin is thinner than the slot in the bore, or it is not.
    let stepped = |kind: &str, thin: &str, slot: f64, more: &str| {
        let hub = format!("cut(up(20mm, 1mm, 7mm), fuse(up(8.4mm, 0mm, 8mm), slab(0mm, 12mm, {:?}mm, {slot:?}mm, 0mm, 8mm)))", -slot);
        format!(
            "    let base = fuse({floor}, up(8mm, -1mm, 12mm), up({thin}, 11mm, 50mm));
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 0mm, 55mm), up(46mm, -1mm, 50mm));
    let hub = {hub};
    {}
    {}",
            of(kind, ("hub", "8mm", "8.4mm"), "1mm, 7mm", more),
            glued("36mm, 36mm, 0mm")
        )
    };
    add(
        "thin_pin",
        [Off, Held],
        stepped("pivot", "2mm", 1.5, ""),
        "hub",
    );
    add(
        "thinner_pin",
        [Held; 2],
        stepped("pivot", "5mm", 1.5, ""),
        "hub",
    );
    add(
        "thinner_rod",
        [Held; 2],
        stepped("rail", "5mm", 1.5, ", 0mm, 5mm"),
        "hub",
    );
    // Out of its bore a pin is in a chamber; or its stop is before that.
    let chamber = |wide: &str, end: &str| {
        format!("    let base = cut(slab(-40mm, 40mm, -40mm, 40mm, -5mm, 10mm), up(8.4mm, 0mm, 11mm));
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 10mm, 45mm), up({wide}, 9mm, {end}));
    let arm = up(8mm, 0.5mm, 10.5mm);
    pivot(provide(arm.pin, Fit {{ d: 8mm }}, up(8mm, 2mm, 8mm)), provide(base.bore, Fit {{ d: 8.4mm }}, up(8.4mm, 2mm, 8mm)));
    {}", glued("36mm, 36mm, 10mm"))
    };
    add(
        "pin_in_a_chamber",
        [Off, Held],
        chamber("24mm", "40mm"),
        "arm",
    );
    add("pin_in_a_hall", [Off, Held], chamber("68mm", "40mm"), "arm");
    add(
        "chamber_not_reached",
        [Held; 2],
        chamber("24mm", "18mm"),
        "arm",
    );
    // The same for a flat carriage under keepers, and for a tenon in its groove.
    let keeper = |cavity: &str| {
        format!("    let base = cut(slab(-30mm, 30mm, -20mm, 20mm, -5mm, 20mm), fuse(slab(-10.2mm, 10.2mm, -3.2mm, 3.2mm, 0mm, 21mm), slab(-6mm, 6mm, 0mm, 30mm, 0mm, 21mm)));
    let cap = cut(slab(-30mm, 30mm, -20mm, 30mm, 20mm, 70mm), {cavity});
    let sled = slab(-10mm, 10mm, -3mm, 3mm, 1mm, 11mm);
    {}
    {}", of("rail", ("sled", "6mm", "6mm"), "1mm, 11mm", ", 0mm, 5mm"), glued("-26mm, -16mm, 20mm"))
    };
    add(
        "past_its_keepers",
        [Off, Held],
        keeper("slab(-12mm, 12mm, -5mm, 5mm, 19mm, 60mm)"),
        "sled",
    );
    add(
        "keepers_all_along",
        [Held; 2],
        keeper("slab(-10.2mm, 10.2mm, -3.2mm, 3.2mm, 19mm, 60mm)"),
        "sled",
    );
    let tee = |cavity: &str| {
        format!("    let base = cut(slab(-30mm, 30mm, -20mm, 20mm, -5mm, 20mm), fuse(slab(-4mm, 4mm, -4mm, 4mm, 0mm, 21mm), slab(-2mm, 2mm, 0mm, 30mm, 0mm, 21mm)));
    let cap = cut(slab(-30mm, 30mm, -20mm, 30mm, 20mm, 70mm), {cavity});
    let sled = fuse(slab(-3.8mm, 3.8mm, -3.8mm, 3.8mm, 1mm, 11mm), slab(-1.8mm, 1.8mm, 0mm, 14mm, 1mm, 11mm));
    {}
    {}", of("rail", ("sled", "8mm", "8mm"), "1mm, 11mm", ", 0mm, 5mm"), glued("-26mm, -16mm, 20mm"))
    };
    add(
        "past_its_groove",
        [Off, Held],
        tee("slab(-6.8mm, 6.8mm, -6.8mm, 17mm, 19mm, 60mm)"),
        "sled",
    );
    add(
        "far_past_its_groove",
        [Off, Held],
        tee("slab(-11.8mm, 11.8mm, -11.8mm, 22mm, 19mm, 60mm)"),
        "sled",
    );
    add(
        "groove_all_along",
        [Held; 2],
        tee("slab(-4.4mm, 4.4mm, -4.4mm, 15mm, 19mm, 60mm)"),
        "sled",
    );
    // How wide its locators are says nothing of a square one.
    for d in ["8mm", "2mm"] {
        let body = format!("    let base = cut(slab(-30mm, 30mm, -20mm, 20mm, -5mm, 20mm), fuse(slab(-4mm, 4mm, -4mm, 4mm, 0mm, 21mm), slab(-2mm, 2mm, 0mm, 30mm, 0mm, 21mm)));
    let cap = cut(slab(-30mm, 30mm, -20mm, 30mm, 20mm, 70mm), slab(-6.8mm, 6.8mm, -6.8mm, 6.8mm, 19mm, 60mm));
    let sled = slab(-3.8mm, 3.8mm, -3.8mm, 3.8mm, 1mm, 11mm);
    {}
    {}", of("rail", ("sled", d, d), "1mm, 11mm", ", 0mm, 5mm"), glued("-26mm, -16mm, 20mm"));
        add(
            &format!("square_past_its_groove_{d}"),
            [Off, Held],
            body,
            "sled",
        );
    }
    // A stub that never was a guide in a wide box, and a box that is the guide.
    let stub = |gap: f64| {
        format!("    let base = fuse({floor}, up(4mm, -1mm, 1mm));
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 0mm, 60mm), slab({:?}mm, {:?}mm, {:?}mm, {:?}mm, -1mm, 50mm));
    let part = slab(-10mm, 10mm, -6mm, 6mm, 1.5mm, 12mm);
    {}
    {}", -10.0 - gap, 10.0 + gap, -6.0 - gap, 6.0 + gap, of("rail", ("part", "4mm", "4mm"), "0mm, 1mm", ", 0mm, 5mm"), glued("37mm, 37mm, 0mm"))
    };
    add("no_guide", [Off; 2], stub(12.0), "part");
    add("box_is_the_guide", [Held; 2], stub(3.0), "part");
    // Two rods leave the sled a turn of 0.7 degrees, and its tongue 100 mm farther out more than a stop there takes hold.
    let rods = |hold: &str| {
        format!("    let base = fuse(slab(-30mm, 30mm, -10mm, 120mm, -5mm, 0mm), move(up(8mm, -1mm, 40mm), -15mm, 0mm, 0mm), move(up(8mm, -1mm, 40mm), 15mm, 0mm, 0mm));
    let cap = fuse(slab(20mm, 30mm, 95mm, 120mm, 0mm, 40mm), slab({hold}, 30mm, 95mm, 120mm, 20mm, 25mm));
    let sled = cut(fuse(slab(-22mm, 22mm, -8mm, 8mm, 1mm, 11mm), slab(-2mm, 2mm, 7mm, 100mm, 1mm, 11mm)), fuse(move(up(8.4mm, 0mm, 12mm), -15mm, 0mm, 0mm), move(up(8.4mm, 0mm, 12mm), 15mm, 0mm, 0mm)));
    {}
    {}", ["p, -15mm", "q, 15mm"].map(|rod| {
            let (name, x) = rod.split_once(", ").expect("a rod");
            format!("slide(provide(base.{name}, Fit {{ d: 8mm }}, move(up(8mm, 1mm, 11mm), {x}, 0mm, 0mm)), provide(sled.{name}, Fit {{ d: 8.4mm }}, move(up(8.4mm, 1mm, 11mm), {x}, 0mm, 0mm)), 0mm, 5mm);")
        }).join("\n    "), glued("25mm, 110mm, 0mm"))
    };
    for (name, hold, right) in [
        ("tongue_on_two_rods", "1mm", Off),
        ("tongue_well_held", "-1mm", Held),
    ] {
        let one = known(
            name,
            &[right, Held, right, Held],
            &rods(hold),
            "base, cap, sled",
        );
        all.push(one);
    }
    // A puck in a hall is in no pocket.
    let puck = |wide: &str| {
        format!(
            "    let base = {floor};
    let cap = cut(slab(-40mm, 40mm, -40mm, 40mm, 0mm, 30mm), up({wide}, -1mm, 8mm));
    let puck = up(20mm, 0mm, 4mm);
    {}
    {}",
            of("nest", ("puck", "8mm", "8mm"), "0mm, 1mm", ""),
            glued("37mm, 37mm, 0mm")
        )
    };
    all.push(known(
        "puck_in_a_hall",
        &[Off, Held],
        &puck("36mm"),
        "base, cap, puck",
    ));
    all.push(known(
        "puck_in_a_pocket",
        &[Held; 2],
        &puck("21mm"),
        "base, cap, puck",
    ));
    all
}

// Value: protects=a part counts as held on its guide only where it is on it at every place it can get to: past the end
// of its bore, groove or keepers, off a pin through the slot of its bore, or in a box beside a stub it is not, though
// the box keeps it in the machine; and one whose guide lasts is held; fails_when=the walls that shut a room are
// taken for the guide, whatever they are, or a guide that gets thinner in its bore for one that ends;
// why_new=ten such machines passed (review of the one room); seam=none; no_claim=how such a part comes off
#[test]
fn a_part_that_is_kept_but_not_on_its_guide() {
    check(boxes());
}

/// Machines whose part gets off its guide to one side, while others of its sides, or another part of the machine, stay
/// near; and beside each one whose guide lasts.
fn sides() -> Vec<Known> {
    let mut all = Vec::new();
    let mut add = |name: &str, right: &[Right], body: String, members: &str| {
        let one = known(name, right, &body, members);
        let (rest, part) = members.rsplit_once(", ").expect("the part comes last");
        let mut other = one.listed(&format!("{part}, {rest}"));
        // (Listed first, a carriage has the base come off it: the ways change places. A nest's do not.)
        if !one.source.contains("nest(") {
            other.right.reverse();
        }
        all.extend([one, other]);
    };
    let joint = |kind: &str, part: &str, (y, z): (&str, &str), more: &str| {
        let at = |of: &str| {
            format!("provide({of}, Fit {{ d: 4mm }}, move(up(4mm, {z}), 0mm, {y}, 0mm))")
        };
        let (own, other) = (at("base.g"), at(&format!("{part}.t")));
        format!("{kind}({own}, {other}{more});")
    };
    let glued = |other: &str, at: &str| {
        let [a, b] = [format!("base.g{other}"), format!("{other}.gbase")]
            .map(|of| format!("provide({of}, Fit {{ d: 4mm }}, move(up(4mm, 0mm, 1mm), {at}))"));
        format!("glue({a}, {b});")
    };
    // The keepers over a flat sled end: it is still between its side walls.
    for (name, end, right) in [
        ("keepers_end_early", 30.0, Off),
        ("keepers_to_the_end", 70.0, Held),
    ] {
        let body = format!("    let base = fuse(cut(slab(-25mm, 25mm, -6mm, 10mm, -5mm, 75mm), slab(-15.2mm, 15.2mm, 0mm, 11mm, 0mm, 70mm)), fuse(slab(-25mm, -10mm, 5.2mm, 10mm, 0mm, {end:?}mm), slab(10mm, 25mm, 5.2mm, 10mm, 0mm, {end:?}mm)));
    let cover = slab(-25mm, 25mm, 10mm, 13mm, -5mm, 75mm);
    let sled = slab(-15mm, 15mm, 0.1mm, 5mm, 1mm, 15mm);
    {}
    {}", joint("rail", "sled", ("2.5mm", "2mm, 12mm"), ", 0mm, 10mm"), glued("cover", "21mm, 10mm, 0mm"));
        add(name, &[right, Held], body, "base, cover, sled");
    }
    // The lips of a groove end: its tenon is still between the two sides.
    for (name, lips, right) in [
        ("lips_end_early", 20.0, Off),
        ("lips_to_the_end", 60.0, Held),
    ] {
        let wide = |y: &str| {
            if lips < 60.0 {
                format!(", slab(-10.2mm, 10.2mm, {y}, {lips:?}mm, 60mm)")
            } else {
                String::new()
            }
        };
        let body = format!("    let base = cut(slab(-20mm, 20mm, -12mm, 6mm, -5mm, 70mm), union(slab(-10.2mm, 10.2mm, -2.2mm, 2.2mm, 0mm, {lips:?}mm), slab(-4.2mm, 4.2mm, -2.2mm, 7mm, 0mm, {lips:?}mm){}));
    let rear = cut(slab(-20mm, 20mm, 6mm, 40mm, -5mm, 70mm), union(slab(-4.2mm, 4.2mm, 5mm, 12mm, 0mm, {lips:?}mm){}));
    let sled = fuse(slab(-10mm, 10mm, -2mm, 2mm, 1mm, 11mm), slab(-4mm, 4mm, 1.5mm, 5.8mm, 1mm, 11mm));
    {}
    {}", wide("-2.2mm, 7mm"), wide("5mm, 16.2mm"), joint("rail", "sled", ("0mm", "1mm, 9mm"), ", 0mm, 5mm"), glued("rear", "15mm, 6mm, 0mm"));
        add(name, &[right, Held], body, "base, rear, sled");
    }
    // Above its pocket the lid is as near as that on two sides, and far away on the others.
    for (name, half, right) in [
        ("lid_longer_than_its_pocket", 22.2, Off),
        ("lid_as_its_pocket", 10.6, Held),
    ] {
        let body = format!("    let base = cut(slab(-60mm, 60mm, -20mm, 20mm, -5mm, 6mm), slab(-10.2mm, 10.2mm, -3.2mm, 3.2mm, 0mm, 7mm));
    let lid = cut(slab(-60mm, 60mm, -20mm, 20mm, 6mm, 23mm), slab({:?}mm, {half:?}mm, -3.2mm, 3.2mm, 5mm, 20mm));
    let part = slab(-10mm, 10mm, -3mm, 3mm, 0mm, 10mm);
    {}
    {}", -half, joint("nest", "part", ("0mm", "0mm, 5mm"), ""), glued("lid", "-40mm, 0mm, 6mm"));
        add(name, &[right, Held], body, "base, lid, part");
    }
    // Tight one way, a pocket opens the other way: along the axes of the machine, and askew to them.
    let block = "slab(-10mm, 10mm, -6mm, 6mm, 0mm, 10mm)";
    let round = "up(12mm, 0mm, 10mm)";
    for (name, part, [from, to, end], turn, right) in [
        (
            "pocket_that_opens_one_way",
            block,
            [10.1, 12.1, 14.0],
            0.0,
            Off,
        ),
        (
            "pocket_that_opens_askew",
            block,
            [10.1, 12.1, 14.0],
            11.0,
            Off,
        ),
        (
            "pocket_that_goes_on_askew",
            block,
            [10.1, 12.1, 12.7],
            11.0,
            Held,
        ),
        ("round_part_askew", round, [6.1, 8.1, 10.0], 11.0, Off),
        ("round_part_that_stays", round, [6.1, 8.1, 8.7], 11.0, Held),
    ] {
        let body = format!("    let base = rotate(cut(slab(-60mm, 60mm, -30mm, 30mm, -5mm, 6mm), slab(-{from:?}mm, {to:?}mm, -6.1mm, 6.1mm, 0mm, 7mm)), 0, 0, 1, {turn:?}deg);
    let lid = rotate(cut(slab(-60mm, 60mm, -30mm, 30mm, 6mm, 23mm), slab(-{from:?}mm, {end:?}mm, -6.1mm, 6.1mm, 5mm, 20mm)), 0, 0, 1, {turn:?}deg);
    let part = rotate({part}, 0, 0, 1, {turn:?}deg);
    {}
    {}", joint("nest", "part", ("0mm", "0mm, 5mm"), ""), glued("lid", "0mm, 25mm, 6mm"));
        add(name, &[right, Held], body, "base, lid, part");
    }
    // A clip open to one side gets off its bar there, and stays between two walls that are as near as the bar. A block in a
    // passage goes round nothing: high above it that is open, too.
    for (name, side, right) in [
        ("clip_off_its_bar", 30.0, Off),
        ("clip_that_stays_on_it", 18.3, Held),
    ] {
        let body = format!("    let base = fuse(slab(-60mm, 40mm, -40mm, 40mm, -5mm, 0mm), slab(-4mm, 4mm, -4mm, 4mm, -1mm, 60mm));
    let cap = cut(slab(-60mm, 40mm, -40mm, 40mm, 0mm, 65mm), slab({:?}mm, 14.2mm, -10.2mm, 10.2mm, -1mm, 60mm));
    let clip = cut(slab(-10mm, 14mm, -10mm, 10mm, 1mm, 9mm), slab(-4.2mm, 16mm, -4.2mm, 4.2mm, 0mm, 10mm));
    {}
    {}", -side, joint("rail", "clip", ("0mm", "1mm, 8mm"), ", 0mm, 10mm"), glued("cap", "30mm, 30mm, 0mm"));
        add(name, &[right; 2], body, "base, cap, clip");
    }
    let body = format!("    let base = fuse(slab(-20mm, 20mm, -25mm, 25mm, -5mm, 0mm), cut(slab(-20mm, 20mm, -25mm, 25mm, -1mm, 60mm), slab(-7mm, 7mm, -15mm, 15mm, -2mm, 61mm)), slab(-20mm, 20mm, -25mm, 25mm, 60mm, 65mm));
    let far = slab(30mm, 35mm, 0mm, 5mm, 0mm, 5mm);
    let block = slab(-5mm, 5mm, -5mm, 5mm, 1mm, 11mm);
    {}
    glue(provide(base.gfar, Fit {{ d: 4mm }}, move(up(4mm, 0mm, 1mm), 20mm, 0mm, 0mm)), provide(far.gbase, Fit {{ d: 4mm }}, move(up(4mm, 0mm, 1mm), 20mm, 0mm, 0mm)));", joint("rail", "block", ("0mm", "2mm, 10mm"), ", 0mm, 5mm"));
    add(
        "block_in_a_high_passage",
        &[Held; 2],
        body,
        "base, far, block",
    );
    // Past a groove that leaves it 3.5 mm there is room of 5.8 mm and 7 mm, but less across its corners.
    for (name, room, right) in [
        (
            "room_wider_both_ways",
            "slab(-11.65mm, 13.95mm, -6.6mm, 11.25mm, 4mm, 9mm)",
            Off,
        ),
        (
            "groove_that_goes_on",
            "union(slab(-11.65mm, 11.65mm, -3.1mm, 3.1mm, 4mm, 9mm), slab(-6.4mm, 6.4mm, 0mm, 11.25mm, 4mm, 9mm))",
            Held,
        ),
    ] {
        let body = format!("    let base = fuse(slab(-50mm, 50mm, -50mm, 50mm, -5mm, 0mm), cut(slab(-50mm, 50mm, -50mm, 50mm, 0mm, 4.45mm), union(slab(-11.65mm, 11.65mm, -3.1mm, 3.1mm, -0.5mm, 5mm), slab(-6.4mm, 6.4mm, 0mm, 5.15mm, -0.5mm, 5mm), slab(-11.65mm, 10.55mm, 4.65mm, 21.9mm, -0.5mm, 5mm))));
    let cap = cut(slab(-50mm, 50mm, -50mm, 50mm, 4.45mm, 14mm), {room});
    let sled = fuse(slab(-9.9mm, 9.9mm, -1.35mm, 1.35mm, 0.5mm, 3.5mm), slab(-4.65mm, 4.65mm, 0.85mm, 9.5mm, 0.5mm, 3.5mm));
    {}
    {}", joint("rail", "sled", ("0mm", "0.5mm, 3.5mm"), ", 0mm, 0.3mm"), glued("cap", "45mm, 45mm, 4.45mm"));
        add(name, &[right, Held], body, "base, cap, sled");
    }
    // Off a thin pin a housing takes its place that is as near as a third of the pin is thick: 0.67 mm.
    for (name, gap, right) in [("thin_pin_near", 0.6, Held), ("thin_pin_far", 0.8, Off)] {
        let body = format!("    let base = fuse(slab(-20mm, 20mm, -20mm, 20mm, -5mm, 0mm), up(2mm, -1mm, 4mm));
    let cap = cut(slab(-20mm, 20mm, -20mm, 20mm, 0mm, 20mm), up({:?}mm, -1mm, 12mm));
    let hub = cut(up(10mm, 1mm, 4mm), up(2.2mm, 0mm, 5mm));
    pivot(provide(base.g, Fit {{ d: 2mm }}, up(2mm, 1mm, 4mm)), provide(hub.t, Fit {{ d: 2.2mm }}, up(2.2mm, 1mm, 4mm)));
    {}", 10.0 + 2.0 * gap, glued("cap", "17mm, 17mm, 0mm"));
        add(name, &[right, Held], body, "base, cap, hub");
    }
    // Off its bar it is beside two walls as near as that, and far from others: neither held nor loose (`UNDECIDED`).
    let body = format!("    let base = fuse(slab(-50mm, 50mm, -50mm, 50mm, -5mm, 0mm), cut(slab(-50mm, 50mm, -50mm, 50mm, 0mm, 11.2mm), slab(-4.9mm, 4.9mm, -6.15mm, 6.15mm, -0.5mm, 12mm)), slab(-3.25mm, 3.25mm, -2.45mm, 2.45mm, -1mm, 11.2mm));
    let cap = cut(slab(-50mm, 50mm, -50mm, 50mm, 11.2mm, 23mm), fuse(slab(-16.85mm, 4.9mm, -6.8mm, 24.45mm, 10.7mm, 16.85mm), slab(-4.9mm, 20.6mm, -6.15mm, 6.15mm, 16.35mm, 21.3mm)));
    let hub = cut(slab(-4.85mm, 4.85mm, -6.1mm, 6.1mm, 0.5mm, 6.5mm), slab(-3.3mm, 3.3mm, -2.5mm, 2.5mm, 0mm, 7mm));
    {}
    {}", joint("rail", "hub", ("0mm", "0.5mm, 3.5mm"), ", 0mm, 0.3mm"), glued("cap", "45mm, 45mm, 11.2mm"));
    add("walls_beyond_its_bar", &[Held; 2], body, "base, cap, hub");
    all
}

// Value: protects=whatever holds a part to a side where it is drawn has to hold it there at every place it can get to:
// not once keepers or lips have ended, above a pocket that was shorter one way, also askew to the machine, off a bar
// through the open side of a clip, or in a room that is wider both ways and only near across its corners; and what goes
// on, or was open to that side from the start, holds; fails_when=one pair of near walls in any direction is enough, or a
// direction is not asked; why_new=such machines passed (second review of the one room); seam=none; no_claim=how such a
// part comes off
#[test]
fn a_part_that_is_off_its_guide_to_one_side() {
    check(sides());
}

/// Machines whose guide is not the same all along the way.
fn guides() -> Vec<Known> {
    let pin = "provide(base.pin, Fit { d: 8mm }, up(8mm, 1mm, 6mm))";
    let bore = "provide(hub.bore, Fit { d: 8.4mm }, up(8.4mm, 1mm, 6mm))";
    // (Off its rods it stays in the box, but on no guide.)
    let off = "cut(slab(-13mm, 33mm, -10mm, 10mm, 1mm, 14.1mm), fuse(up(8.4mm, 0mm, 15mm), move(up(8.4mm, 0mm, 15mm), 20mm, 0mm, 0mm)))";
    let boxed = |name: &str, joint: String| {
        known(name, &[Out, Held], &rods(&joint), "base, hub").by("base", off)
    };
    vec![
        // (Past its slot and its portal it is in a chamber that leaves it 6 mm to either side.)
        known("chamber", &[Off, Held], CHAMBER, "base, car"),
        boxed("rods_in_a_box", format!("rail({pin}, {bore}, 0mm, 1mm);")),
        boxed(
            "rods_in_a_box_named",
            format!("rail({bore}, {pin}, 0mm, 1mm);"),
        ),
        boxed("rods_in_a_box_pivot", format!("pivot({pin}, {bore});")),
    ]
}

// Value: protects=a part is held as long as it is on its guide, also where that gets wider, and no longer: off its
// rods it is loose though a box keeps it in the machine; fails_when=only one size of play is asked for all along
// the way, or whatever keeps a part in the machine counts as its guide
#[test]
fn a_guide_that_changes() {
    check(guides());
}

fn prongs_one_slot() -> String {
    let at = around(16, 3.37).into_iter().step_by(3).take(4);
    let pins = at.map(|(x, y)| {
        format!("move(cylinder(0.66mm, 15.1mm, datum_z()), {x:.4}mm, {y:.4}mm, 2.9mm)")
    });
    let pins = pins.collect::<Vec<_>>().join(", ");
    let cap = "cut(slab(-12mm, 31mm, -12mm, 12mm, 23mm, 26mm), cylinder(9mm, 90mm, datum_z()))";
    let pin = frame(&format!("up(8mm, -1mm, 3mm), {pins}, {cap}"));
    let hub = "cut(up(10.76mm, 2mm, 8mm), fuse(up(8.4mm, 1mm, 9mm), rotate(slab(0mm, 20mm, -0.61mm, 0.61mm, 1mm, 9mm), 0, 0, 1, 261deg)))";
    format!("{pin}\n    let hub = {hub};\n{}", pivot(8.0))
}

const TILTS: &str = "    let groove = fuse(along(4.5mm, -1mm, 50mm, 0mm), slab(-1mm, 50mm, -1.7mm, 1.7mm, 0mm, 7mm));
    let base = fuse(cut(slab(0mm, 40mm, -10mm, 10mm, -6mm, 6mm), groove), slab(0mm, 54.5mm, -10mm, 10mm, -6mm, -4mm), slab(49.3mm, 54.3mm, -10mm, 10mm, -6mm, -0.3mm));
    let car = fuse(along(4mm, 20mm, 30mm, 0mm), slab(20mm, 30mm, -1.4mm, 1.4mm, 0mm, 6.6mm), slab(20mm, 30mm, -10mm, 10mm, 6.5mm, 11mm));
    rail(provide(base.way, Fit { d: 1mm }, move(along(1mm, 20mm, 30mm, 0mm), 0mm, 0mm, 9mm)), provide(car.way, Fit { d: 1mm }, move(along(1mm, 20mm, 30mm, 0mm), 0mm, 0mm, 9mm)), 0mm, 5mm);";
const TILTED: &str = "union(move(rotate(move(car, -21mm, 0mm, 0.1mm), 0, 1, 0, -6deg), 40mm, 0mm, 0.1mm), move(rotate(move(car, -21mm, 0mm, 0.1mm), 0, 1, 0, -12deg), 42.934mm, 0mm, 0.724mm), move(rotate(move(car, -21mm, 0mm, 0.1mm), 0, 1, 0, -12deg), 48.803mm, 0mm, 1.971mm), move(rotate(move(car, -21mm, 0mm, 0.1mm), 0, 1, 0, -12deg), 52.716mm, 0mm, 2.803mm))";
const PATH: &str = "    let path = point_path([(0mm,0mm,0mm),(100mm,0mm,0mm)],(0,0,1));
    let body = cut(slab(0mm, 100mm, -15mm, 15mm, -4mm, 4mm), fuse(along(4.5mm, -1mm, 101mm, 0mm), slab(-1mm, 101mm, -1.7mm, 1.7mm, 0mm, 5mm)));
    let track = fuse(body, slab(0mm, 2mm, -7mm, 7mm, 4mm, 12mm), slab(92mm, 100mm, 4.9mm, 13.9mm, 4mm, 12mm));
    let car = fuse(slab(14mm, 26mm, -5mm, 5mm, 5mm, 8mm), along(4mm, 17mm, 23mm, 0mm), slab(17mm, 23mm, -1.2mm, 1.2mm, 0mm, 6mm));
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 20mm);
    rail_along(track, provide(car.rail, Fit { d: 4mm }, frame), path, 20mm, 80mm);";
const CONE: &str = "    let hole = rotate(printed_thread_hole(10mm, 2mm, 9mm), 1, 0, 0, 180deg);
    let base = cut(fuse(slab(-45mm, 45mm, -45mm, 45mm, -12mm, 0mm), move(up(8mm, -1mm, 8.2mm), 20mm, 0mm, 0mm)), hole);
    let thread = rotate(printed_thread(10mm, 2mm, 8mm), 1, 0, 0, 180deg);
    let screwed = fuse(up(12mm, 0mm, 8.4mm), move(cone(60mm, 56mm, 5mm, datum_z()), 0mm, 0mm, 8.4mm), thread);
    screw(hole, thread);
    let lever = cut(slab(12mm, 32mm, -8mm, 8mm, 0.2mm, 8mm), move(up(8.6mm, -1mm, 19mm), 20mm, 0mm, 0mm));
    pivot(provide(base.pin, Fit { d: 8mm }, move(up(8mm, 0.2mm, 8mm), 20mm, 0mm, 0mm)), provide(lever.bore, Fit { d: 8.6mm }, move(up(8.6mm, 0.2mm, 8mm), 20mm, 0mm, 0mm)), -10deg, 10deg, 0deg);";

// Value: protects=the designs in which datum was found wrong about what holds a part; fails_when=one that was
// repaired is wrong again
#[test]
fn designs_of_the_issues() {
    let mut all = issues();
    all.retain(|k| by_hand().is_some() || !SLOW.contains(&k.name.as_str()));
    check(all);
}

/// Every name on a list is one of a machine that is asked.
#[test]
fn the_lists_name_machines_that_there_are() {
    let mut all = rings();
    all.extend((0..8).map(arm));
    all.extend((0..8).flat_map(drawn_nest));
    all.extend(nests());
    all.extend(issues());
    all.extend(guides());
    all.extend(boxes());
    all.extend(sides());
    all.extend(built_circles());
    all.extend((0..12).map(drawn_circle));
    let listed = UNDECIDED.iter().chain(UNTOLD).copied();
    let listed = listed.chain(UNSEEN.iter().map(|u| u.0));
    for name in listed {
        assert!(
            all.iter().any(|k| k.name == machine(name)),
            "{name} is no machine"
        );
    }
}
