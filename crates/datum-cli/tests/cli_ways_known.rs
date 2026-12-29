//! The yardstick of the search for the mounting order: machines whose right answer is known from how they
//! are made. Channels are cut along a way, grooves and lids are worked out from their boxes, and the rest
//! is made to tempt a proof that is none.
//!
//! Two numbers are always 0: an order where there is none, and NO-ORDER where there is a way or nobody knows. What
//! `datum assembly` does not find yet (INDETERMINATE), and what it proves (NO-ORDER), are lists of names: a change that
//! finds more takes names out of the first, and one that proves more adds names to the second.
//!
//! By hand, over many more machines and with any program:
//! `DATUM_WAYS_KNOWN=2000 DATUM_WAYS_PROGRAM=target/release/datum cargo test --test cli_ways_known -- --nocapture`
//! draws so many of every family that is drawn, checks the two zeros alone, and prints the lists.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;

mod designs;

/// What is known of a machine.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Right {
    /// Every part can be brought in.
    Way,
    /// One of them cannot, on any way and in any order.
    NoWay,
    /// Its parts are bought or made as one, or one of them bends: a search among rigid parts may find no
    /// way, but nobody may say that there is none.
    AsOne,
}
use Right::{AsOne, NoWay, Way};

struct Known {
    name: String,
    right: Right,
    source: String,
}

fn known(name: impl Into<String>, right: Right, source: String) -> Known {
    Known {
        name: name.into(),
        right,
        source,
    }
}

/// What `datum assembly` says of a machine.
struct Said {
    /// `ORDERED`, `NO-ORDER` or `INDETERMINATE`.
    order: &'static str,
    proven: Option<String>,
}

fn assembly(k: &Known) -> Said {
    let said = in_a_file(k, said_of);
    said.unwrap_or_else(|text| panic!("{}: no verdict\n{}\n{text}", k.name, k.source))
}

fn in_a_file<T>(k: &Known, ask: impl FnOnce(&Path) -> T) -> T {
    let dir = designs::scratch("ways_known");
    let file = dir.join(format!("{}.datum", k.name));
    std::fs::write(&file, &k.source).expect("write the design");
    let said = ask(&file);
    let _ = std::fs::remove_dir_all(&dir);
    said
}

/// Checks that every part is one solid: the right answer is worked out for parts that hold together.
fn assert_whole(k: &Known) {
    let (_, emitted) = k.source.split_once("emit assembly(").expect("an assembly");
    let (parts, _) = emitted.split_once(')').expect("its parts");
    let bodies = in_a_file(k, |file| run("inspect", file));
    let solids = bodies.lines().filter(|l| l.contains(" shell"));
    let solids: Vec<&str> = solids.map(str::trim).collect();
    let whole = solids.iter().all(|l| l.starts_with("1 solid, "));
    let count = parts.split(',').count();
    assert!(whole && solids.len() == count, "{}: {bodies}", k.name);
}

/// All that `datum` says to a command about the design in a file.
fn run(command: &str, file: &Path) -> String {
    let program = std::env::var_os("DATUM_WAYS_PROGRAM").map(PathBuf::from);
    let program = program.unwrap_or_else(|| env!("CARGO_BIN_EXE_datum").into());
    let out = Command::new(program)
        .args([command, file.to_str().expect("a path in UTF-8")])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let text = [out.stdout, out.stderr].map(|s| String::from_utf8_lossy(&s).into_owned());
    text.concat()
}

/// Of the design in a file; all that is said, where there is no verdict.
fn said_of(file: &Path) -> Result<Said, String> {
    let text = run("assembly", file);
    let verdicts = ["ORDERED", "NO-ORDER", "INDETERMINATE"];
    let line = text.lines().find_map(|l| {
        let order = verdicts.into_iter().find(|v| {
            let rest = l.strip_prefix(v).and_then(|r| r.strip_prefix(": "));
            // (Much else may be open.)
            let of_the_order =
                |r: &str| r.starts_with("insertion order") || r.starts_with("no way found for ");
            rest.is_some_and(|r| *v != "INDETERMINATE" || of_the_order(r))
        })?;
        Some((order, l))
    });
    let Some((order, line)) = line else {
        return Err(text);
    };
    let collisions = line.matches("collide where they stand").count();
    assert!(collisions < 2, "a collision is told once: {line}");
    let proven = line.split_once("proven: ").map(|(_, why)| why.to_string());
    assert_eq!(
        proven.is_some(),
        order == "NO-ORDER",
        "no order is one that is proven: {line}"
    );
    Ok(Said { order, proven })
}

/// How many of each family that is drawn, where that is asked for by hand.
fn by_hand() -> Option<usize> {
    std::env::var("DATUM_WAYS_KNOWN").ok()?.parse().ok()
}

/// Checks what is said of the machines `all`: the two zeros, and by name which ways are `not_found` and
/// which machines without one are `proven`.
fn check(all: Vec<Known>, not_found: &[&str], proven: &[&str]) {
    let next = Mutex::new((0..all.len()).collect::<Vec<_>>().into_iter());
    let said = Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(2, |n| n.get().min(4));
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let i = next.lock().expect("the queue").next();
                let Some(i) = i else { break };
                if all[i].right != AsOne {
                    assert_whole(&all[i]);
                }
                let started = std::time::Instant::now();
                let answer = assembly(&all[i]);
                if by_hand().is_some() {
                    let took = started.elapsed().as_secs_f64();
                    let why = answer.proven.as_deref().unwrap_or("");
                    println!("{took:5.1} s {} {} {why}", all[i].name, answer.order);
                }
                said.lock().expect("the answers").push((i, answer));
            });
        }
    });
    let mut said = said.into_inner().expect("the answers");
    assert_eq!(said.len(), all.len());
    said.sort_by_key(|(i, _)| *i);
    let (mut wrong, mut missed, mut shown) = (String::new(), Vec::new(), Vec::new());
    for (i, said) in &said {
        let k = &all[*i];
        let name = k.name.as_str();
        if k.right == NoWay && said.order == "ORDERED" {
            let _ = write!(
                wrong,
                "\nan order where there is none, {name}:\n{}",
                k.source
            );
        }
        if let Some(why) = &said.proven {
            if k.right == NoWay {
                shown.push(name);
            } else {
                let _ = write!(
                    wrong,
                    "\n{name} has a way, and is proven to have none ({why}):\n{}",
                    k.source
                );
            }
        }
        if k.right == Way && said.order != "ORDERED" {
            missed.push(name);
        }
    }
    assert!(wrong.is_empty(), "{wrong}");
    let of = |right| all.iter().filter(|k| k.right == right).count();
    println!(
        "{} machines. With a way: {}, not found {}: {missed:?}. Without one: {}, proven {}: {shown:?}. As one: {}",
        all.len(),
        of(Way),
        missed.len(),
        of(NoWay),
        shown.len(),
        of(AsOne),
    );
    if by_hand().is_none() {
        assert_eq!(missed, not_found, "the ways that are not found");
        assert_eq!(
            shown, proven,
            "the machines that are proven to have no order"
        );
    }
}

/// Numbers drawn with a fixed seed (splitmix64).
struct Draw(u64);

impl Draw {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Between `lo` and `hi`, in hundredths.
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        let part = (self.next() >> 11) as f64 / (1_u64 << 53) as f64;
        ((lo + part * (hi - lo)) * 100.0).round() / 100.0
    }

    fn of<T: Copy>(&mut self, all: &[T]) -> T {
        all[(self.next() % all.len() as u64) as usize]
    }
}

type V = [f64; 3];

fn block(lo: V, hi: V) -> String {
    let [x, y, z] = [0, 1, 2].map(|i| hi[i] - lo[i]);
    format!(
        "move(box({x:.3}mm, {y:.3}mm, {z:.3}mm), {:.3}mm, {:.3}mm, {:.3}mm)",
        lo[0], lo[1], lo[2]
    )
}

/// A disc standing on `at`.
fn disc(d: f64, h: f64, at: V) -> String {
    format!(
        "move(cylinder({d:.3}mm, {h:.3}mm, datum_z()), {:.3}mm, {:.3}mm, {:.3}mm)",
        at[0], at[1], at[2]
    )
}

fn fuse(all: &[String]) -> String {
    match all {
        [one] => one.clone(),
        _ => format!("fuse({})", all.join(", ")),
    }
}

fn cut(from: &str, what: &[String]) -> String {
    format!("cut({from}, {})", fuse(what))
}

fn turned(solid: &str, axis: [i32; 3], angle: f64) -> String {
    let [x, y, z] = axis;
    match angle == 0.0 {
        true => solid.to_string(),
        false => format!("rotate({solid}, {x}, {y}, {z}, {angle}deg)"),
    }
}

/// A design of `parts` (name, solid), with `mates` between them.
fn design(parts: &[(&str, String)], mates: &str) -> String {
    let mut source = "struct Seat { d: Length }\nstruct Bore { d: Length, fit: FitClass }\n\
                      struct Shaft { d: Length, fit: FitClass }\nfn main() {\n    process fdm;\n"
        .to_string();
    for (name, solid) in parts {
        let _ = writeln!(source, "    let {name} = {solid};");
    }
    let names: Vec<&str> = parts.iter().map(|(name, _)| *name).collect();
    let _ = write!(
        source,
        "{mates}    emit assembly({});\n}}\n",
        names.join(", ")
    );
    source
}

/// `a` and `b` glued to each other at `at`, a place of `axis`.
fn mate(how: &str, a: &str, b: &str, at: &str) -> String {
    format!(
        "    {how}(provide({a}.{b}, Seat {{ d: 1mm }}, {at}), provide({b}.{a}, Seat {{ d: 1mm }}, {at}));\n"
    )
}

/// Two parts, glued at a point of `at`.
fn glued(a: (&str, String), b: (&str, String), at: V) -> String {
    let on = mate("glue", a.0, b.0, &disc(1.0, 1.0, at));
    design(&[a, b], &on)
}

// ---- Channels: cut along a way with some bends, so the part has that way out ----

/// A part in a channel that is cut along a way with 2 to 5 bends. `limbs`: how many boxes the part is made
/// of. The channel comes out of its block, or ends 6 mm before its skin.
fn channel(seed: u64, limbs: usize) -> Known {
    let mut r = Draw(500 + seed);
    let shut = seed % 3 == 2;
    let legs = 2 + (seed % 4) as usize;
    let play = r.of(&[0.1, 0.2, 0.4, 1.0]);
    // (The first box stands on the origin, the others begin in it.)
    let mut boxes: Vec<(V, V)> = Vec::new();
    for i in 0..limbs {
        let from: V = match boxes.first() {
            None => [0.0; 3],
            Some((_, first)) => std::array::from_fn(|k| r.within(0.0, first[k] - 3.0)),
        };
        let small = if i == 0 { 8.0 } else { 5.0 };
        boxes.push((from, from.map(|x| x + r.within(small, 22.0))));
    }
    let far: V = std::array::from_fn(|k| boxes.iter().fold(0.0, |m, b| b.1[k].max(m)));
    let (mut at, mut points, mut last) = ([0.0; 3], vec![[0.0; 3]], (3, 1.0));
    for _ in 0..legs {
        let axes: Vec<usize> = (0..3).filter(|&a| a != last.0).collect();
        last = (r.of(&axes), r.of(&[-1.0, 1.0]));
        at[last.0] += last.1 * r.within(1.1, 1.9) * far[last.0];
        points.push(at);
    }
    let lo: V = std::array::from_fn(|k| points.iter().fold(0.0, |m, p| p[k].min(m)) - play - 6.0);
    let hi: V =
        std::array::from_fn(|k| points.iter().fold(0.0, |m, p| p[k].max(m)) + far[k] + play + 6.0);
    if !shut {
        let (axis, up) = last;
        at[axis] = if up > 0.0 {
            hi[axis] + 1.0
        } else {
            lo[axis] - far[axis] - 1.0
        };
        points.push(at);
    }
    let mut room = Vec::new();
    for leg in points.windows(2) {
        for (from, to) in &boxes {
            let side = |k: usize, v: f64| leg.iter().map(move |p| p[k] + v);
            room.push(block(
                std::array::from_fn(|k| side(k, from[k] - 0.5 * play).fold(f64::MAX, f64::min)),
                std::array::from_fn(|k| side(k, to[k] + 0.5 * play).fold(f64::MIN, f64::max)),
            ));
        }
    }
    // (It lies on the floor of its seat.)
    let down = -0.5 * play;
    let part: Vec<String> = boxes
        .iter()
        .map(|(a, b)| block([a[0], a[1], a[2] + down], [b[0], b[1], b[2] + down]))
        .collect();
    let on = disc(1.0, 1.0, [0.5 * boxes[0].1[0], 0.5 * boxes[0].1[1], down]);
    let angle = r.of(&[0.0, 0.0, 30.0, 45.0]);
    let t = |s: &str| turned(s, [0, 0, 1], angle);
    let parts = [
        ("body", t(&cut(&block(lo, hi), &room))),
        ("part", t(&fuse(&part))),
    ];
    let source = design(&parts, &mate("glue", "body", "part", &t(&on)));
    let name = format!(
        "channel_{limbs}_{seed}_{}",
        if shut { "shut" } else { "open" }
    );
    known(name, if shut { NoWay } else { Way }, source)
}

// Value: protects=no channel that ends in its block is left, and none that has a mouth is proven shut;
// fails_when=a sweep goes through a wall, or a proof takes a wide channel for a narrow one.
#[test]
fn channels_along_a_known_way() {
    let (boxes, limbs): (Vec<u64>, Vec<u64>) = match by_hand() {
        Some(n) => ((0..n as u64).collect(), (0..n as u64).collect()),
        None => (
            vec![4, 5, 6, 12, 13, 15, 20, 22, 28, 31, 32],
            vec![0, 2, 3, 6],
        ),
    };
    let boxes = boxes.into_iter().map(|k| channel(k, 1));
    let limbs = limbs.into_iter().map(|k| channel(k, 2 + (k % 2) as usize));
    let not_found = [
        "channel_1_6_open",
        "channel_1_13_open",
        "channel_1_15_open",
        "channel_1_22_open",
        "channel_1_31_open",
        "channel_2_6_open",
    ];
    let proven = [
        "channel_1_5_shut",
        "channel_1_20_shut",
        "channel_1_32_shut",
        "channel_2_2_shut",
    ];
    check(boxes.chain(limbs).collect(), &not_found, &proven);
}

// ---- Grooves: a slide in a T-groove, with a post before its mouth (#501) ----

/// `None`: too near to call.
fn groove(seed: u64) -> Option<Known> {
    let mut r = Draw(9000 + seed);
    // From the tenon's back end to the front of the bed; the tenon begins at `x0`.
    let way = r.within(8.0, 40.0);
    let tenon = r.within(4.0, (way - 1.0).min(14.0));
    let (front, x0) = (40.0, 40.0 - way);
    let back = r.within(0.0, 10.0);
    let long = r.within(tenon + back + 2.0, 46.0);
    let high = r.within(8.0, 20.0);
    let nose = x0 - back + long;
    // The post stands so far from the front of the bed.
    let gap = way + r.within(-6.0, 14.0) + (nose - front).max(0.0);
    let gap = gap.max(nose - front + 0.5);
    let walls = r.of(&[true, true, false]);
    let turn = r.of(&[0.0, 0.0, 45.0, 90.0, 17.0, 62.0]);
    let bought = r.of(&[true, false]);
    // Out of the groove before the slide meets the post: it goes up there.
    let room = front + gap - nose - way;
    if room.abs() < 0.4 {
        return None;
    }
    let post = front + gap;
    let x = |lo: [f64; 3], hi: [f64; 3]| block(lo, hi);
    let mut bed = vec![
        x([-20.0, -16.0, 0.0], [front, 16.0, 25.0]),
        x([-20.0, -16.0, 0.0], [post + 10.0, 16.0, 4.0]),
        x([post, -16.0, 0.0], [post + 10.0, 16.0, 90.0]),
    ];
    if walls {
        bed.extend([
            x([-24.0, -20.0, 0.0], [post + 10.0, -16.0, 90.0]),
            x([-24.0, 16.0, 0.0], [post + 10.0, 20.0, 90.0]),
            x([-24.0, -20.0, 0.0], [-20.0, 20.0, 90.0]),
        ]);
    }
    let cuts = [
        x([x0, -2.0, 20.0], [41.0, 2.0, 26.0]),
        x([x0, -4.0, 17.0], [41.0, 4.0, 21.0]),
    ];
    let pump = fuse(&[
        x([x0 - back, -10.0, 25.0], [nose, 10.0, 25.0 + high]),
        x([x0, -1.8, 19.0], [x0 + tenon, 1.8, 26.0]),
        x([x0, -3.8, 17.2], [x0 + tenon, 3.8, 19.8]),
    ]);
    let t = |s: &str| turned(s, [0, 0, 1], turn);
    let pump = match bought {
        true => format!("reference({})", t(&pump)),
        false => t(&pump),
    };
    let along = |l: f64| {
        let lying = format!("rotate(cylinder(1mm, {l:.3}mm, datum_z()), 0, 1, 0, 90deg)");
        t(&format!("move({lying}, {x0:.3}mm, 0mm, 18mm)"))
    };
    let rail = format!(
        "    rail(provide(base.groove, Seat {{ d: 1mm }}, {}), provide(pump.tenon, Seat {{ d: 1mm }}, {}), 0mm, 0.2mm);\n",
        along(way),
        along(tenon)
    );
    let parts = [("base", t(&cut(&fuse(&bed), &cuts))), ("pump", pump)];
    let name = format!("groove_{seed}_{}", if room > 0.0 { "open" } else { "shut" });
    let right = if room > 0.0 { Way } else { NoWay };
    Some(known(name, right, design(&parts, &rail)))
}

// Value: protects=a slide goes out of its groove exactly where it is free before it meets the post;
// fails_when=the way aside begins in the groove, or none is found behind it.
#[test]
fn grooves_with_a_post_before_them() {
    let seeds: Vec<u64> = match by_hand() {
        Some(n) => (0..n as u64).collect(),
        None => vec![0, 9, 14, 15, 24, 25],
    };
    check(seeds.into_iter().filter_map(groove).collect(), &[], &[]);
}

// ---- Lids: a lid over a bolted base in a case with an opening (#461) ----

/// Whether a rectangle `a` by `b`, turned any way, goes into an opening `x` by `y`.
fn fits([a, b]: [f64; 2], [x, y]: [f64; 2]) -> bool {
    (0..=360).any(|k| {
        let (s, c) = (f64::from(k) * std::f64::consts::FRAC_PI_2 / 360.0).sin_cos();
        a * c + b * s <= x && a * s + b * c <= y
    })
}

/// `None`: too near to call.
fn lid(seed: u64) -> Option<Known> {
    let mut r = Draw(77_000 + seed);
    let (w, d, h) = (
        r.within(40.0, 60.0),
        r.within(30.0, 45.0),
        r.within(10.0, 18.0),
    );
    // The case stands so far round the lid, and so high over it.
    let (side, over) = (r.within(3.0, 6.0), r.within(1.0, 6.0));
    let roof = 5.0 + h + over;
    let (open, right) = match r.of(&["wall", "wall", "roof", "roof", "none"]) {
        "wall" => {
            let wide = d + r.within(-8.0, 4.0);
            let y0 = 0.5 * (d - wide) + r.within(-side + 0.2, side - 0.2);
            let z0 = r.within(0.0, 4.0);
            let z1 = roof.min(5.0 + h + r.within(-4.0, over));
            // Lifted, moved aside, and out.
            let aside = (y0.max(-side) + 0.3, (y0 + wide - d).min(side) - 0.3);
            let lift = (z1 - 5.0 - h - 0.3).min(over - 0.3);
            let right = match () {
                _ if aside.0 <= aside.1 && lift >= 0.0 => Way,
                _ if !fits([d - 0.5, h - 0.5], [wide, z1 - z0]) => NoWay,
                _ => return None,
            };
            (
                Some(block([w - 5.0, y0, z0], [w + side + 11.0, y0 + wide, z1])),
                right,
            )
        }
        "roof" => {
            let [ox, oy] = match r.of(&[true, false]) {
                true => [w + r.within(0.8, 4.0), d + r.within(0.8, 4.0)],
                false => [r.within(0.3, 0.9) * 0.67 * d.hypot(h); 2],
            };
            let x0 = 0.5 * (w - ox) + r.within(-1.0, 1.0) * (side - 0.5);
            let y0 = 0.5 * (d - oy) + r.within(-1.0, 1.0) * (side - 0.5);
            let reach =
                |o0: f64, o: f64, l: f64| o0.max(-side) + 0.3 <= (o0 + o - l).min(side) - 0.3;
            let right = match () {
                _ if reach(x0, ox, w) && reach(y0, oy, d) => Way,
                _ if ox.hypot(oy) < 0.95 * d.hypot(h) => NoWay,
                _ => return None,
            };
            (
                Some(block([x0, y0, roof - 1.0], [x0 + ox, y0 + oy, roof + 20.0])),
                right,
            )
        }
        _ => (None, NoWay),
    };
    let mut room = vec![block([-side, -side, 0.0], [w + side, d + side, roof])];
    room.extend(open);
    let room_of = [
        [-side - 10.0, -side - 10.0, -12.0],
        [w + side + 10.0, d + side + 10.0, roof + 6.0],
    ];
    let case = cut(&block(room_of[0], room_of[1]), &room);
    let parts = [
        ("base", block([0.0; 3], [w, d, 5.0])),
        ("lid", block([0.0, 0.0, 5.0], [w, d, 5.0 + h])),
        ("case", case),
    ];
    // (The base is glued to the case where both stand: it cannot get in either where the lid cannot.)
    let mates = mate("glue", "base", "lid", &disc(1.0, 1.0, [3.0, 3.0, 5.0]))
        + &mate("glue", "base", "case", &disc(1.0, 1.0, [3.0, d - 3.0, 0.0]));
    let name = format!("lid_{seed}_{}", if right == Way { "open" } else { "shut" });
    Some(known(name, right, design(&parts, &mates)))
}

// Value: protects=a lid gets into its case exactly where the opening is wide enough for it;
// fails_when=a lid goes through a narrower one, or a wide one is proven too narrow.
#[test]
fn lids_through_an_opening() {
    let seeds: Vec<u64> = match by_hand() {
        Some(n) => (0..n as u64).collect(),
        None => vec![3, 11, 12, 15, 26, 46, 53],
    };
    check(
        seeds.into_iter().filter_map(lid).collect(),
        &[],
        &["lid_3_shut", "lid_12_shut"],
    );
}

// ---- What a proof must not say ----

/// A plate with a hole on a pin with a head on both sides of it. `None`: too near to call.
fn hub(seed: u64) -> Option<Known> {
    let mut r = Draw(31_000 + seed);
    let pin = r.within(6.0, 14.0);
    let thick = r.within(3.0, 12.0);
    // What goes through straight: a round one up to `round`, a square one up to `square`. No disc over
    // `chord` goes through at all.
    let hole = pin + r.within(0.4, 8.0);
    let kind = r.of(&["round", "square", "keyhole", "open"]);
    let deep = |solid: &str| format!("move({solid}, 0mm, 0mm, 4mm)");
    let slot = |far: f64| block([0.0, -0.5 * hole, 4.0], [far, 0.5 * hole, 7.0 + thick]);
    let wide = hole + r.within(1.0, 10.0);
    let key = [0.5 * wide + r.within(4.0, 12.0), 0.0, 4.0];
    let (holes, round, chord) = match kind {
        "round" => (vec![disc(hole, thick + 3.0, [0.0, 0.0, 4.0])], hole, hole),
        "square" => {
            let side = format!("{hole:.3}mm");
            let bar = format!(
                "extrude(rect_profile({side}, {side}), {:.3}mm, datum_z())",
                thick + 3.0
            );
            (vec![deep(&bar)], hole, hole * 2_f64.sqrt())
        }
        // It moves aside to where the hole is wide.
        "keyhole" => {
            let round = disc(wide, thick + 3.0, key);
            (
                vec![
                    disc(hole, thick + 3.0, [0.0, 0.0, 4.0]),
                    slot(key[0]),
                    round,
                ],
                wide,
                f64::MAX,
            )
        }
        _ => (
            vec![disc(hole, thick + 3.0, [0.0, 0.0, 4.0]), slot(40.0)],
            f64::MAX,
            f64::MAX,
        ),
    };
    let heads = [0, 1].map(|_| r.within(pin, 1.7 * hole));
    let square = r.of(&[true, false, false]);
    let head = |d: f64, z: f64, h: f64| match square {
        true => block([-0.5 * d, -0.5 * d, z], [0.5 * d, 0.5 * d, z + h]),
        false => disc(d, h, [0.0, 0.0, z]),
    };
    let least = heads[0].min(heads[1]);
    // (A square head goes through a round hole with its corners; a disc of it is as wide as it is.)
    let across = if square && kind != "square" {
        least * 2_f64.sqrt()
    } else {
        least
    };
    let right = match () {
        _ if across < round - 0.1 => Way,
        _ if least > chord + 0.1 => NoWay,
        _ => return None,
    };
    let (rest, up) = (r.within(0.0, 3.0), r.within(1.0, 20.0));
    let top = 5.0 + thick + up;
    let post = fuse(&[
        head(heads[0], 5.0 - rest - 4.0, 4.0),
        disc(pin, top + 1.0, [0.0, 0.0, 0.5]),
        head(heads[1], top, 4.0),
    ]);
    let plate = cut(
        &block([-30.0, -25.0, 5.0], [30.0, 25.0, 5.0 + thick]),
        &holes,
    );
    let turn = (
        r.of(&[[1, 0, 0], [0, 1, 0], [1, 1, 0]]),
        r.of(&[0.0, 0.0, 30.0, 90.0]),
    );
    let t = |s: &str| turned(s, turn.0, turn.1);
    let on = t(&disc(1.0, 1.0, [0.0, 20.0, 5.0]));
    let mut parts = vec![("post", t(&post)), ("hub", t(&plate))];
    if r.of(&[true, false]) {
        parts.reverse();
    }
    let mates = mate("glue", parts[0].0, parts[1].0, &on);
    let name = format!(
        "hub_{seed}_{kind}_{}",
        if right == Way { "open" } else { "shut" }
    );
    Some(known(name, right, design(&parts, &mates)))
}

// Value: protects=a hub gets onto its pin exactly where one of the heads goes through its hole;
// fails_when=a head is measured at the wrong height, a slot open at its side counts as a hole, or a
// keyhole as narrow as its neck.
#[test]
fn hubs_on_pins_with_heads() {
    let seeds: Vec<u64> = match by_hand() {
        Some(n) => (0..n as u64).collect(),
        None => vec![2, 3, 8, 11, 12, 15, 17, 18, 20, 24, 29, 30, 75, 122],
    };
    check(
        seeds.into_iter().filter_map(hub).collect(),
        &[],
        &["hub_75_round_shut"],
    );
}

/// A box of `size` with walls of 4 mm and `openings` in them.
fn hollow(size: V, openings: &[String]) -> String {
    let mut room = vec![block([0.0; 3], size)];
    room.extend_from_slice(openings);
    cut(&block([-4.0; 3], size.map(|x| x + 4.0)), &room)
}

fn temptations() -> Vec<Known> {
    // (All that need not be round is square: the search is much quicker then.)
    let rod = |d: f64, l: f64, z: f64| block([-0.5 * d, -0.5 * d, z], [0.5 * d, 0.5 * d, z + l]);
    let heads = |d: f64, h: f64| fuse(&[rod(d, h, 0.0), rod(8.0, 30.0, 0.0), rod(d, h, 30.0 - h)]);
    let plate = |holes: &[String]| cut(&block([-15.0, -15.0, 10.0], [15.0, 15.0, 15.0]), holes);
    let round = |d: f64| plate(&[rod(d, 9.0, 8.0)]);
    let mut all = Vec::new();

    // A bar across the end of a rod, longer than the hole is wide, goes in askew: one arm, then the other.
    let bar = |z: f64| block([-8.0, -1.5, z], [8.0, 1.5, z + 3.0]);
    let hole = disc(14.0, 9.0, [0.0, 0.0, 10.0]);
    let tee = fuse(&[bar(0.0), rod(3.0, 30.0, 0.0), bar(27.0)]);
    let thin = cut(&block([-15.0, -15.0, 14.0], [15.0, 15.0, 16.0]), &[hole]);
    all.push(known(
        "tee_askew",
        Way,
        glued(("tee", tee), ("plate", thin), [0.0, 12.0, 14.0]),
    ));

    // A fork: its mouth is as wide as the rod.
    let mouth = block([0.0, -4.2, 8.0], [20.0, 4.2, 17.0]);
    let fork = plate(&[rod(8.4, 9.0, 8.0), mouth.clone()]);
    all.push(known(
        "fork",
        Way,
        glued(("rod", heads(20.0, 4.0)), ("fork", fork), [0.0, 12.0, 10.0]),
    ));

    // The mouth of a clip is narrower than its rod: it snaps on.
    let lips = block([0.0, -3.0, 8.0], [20.0, 3.0, 17.0]);
    let clip = plate(&[rod(8.4, 9.0, 8.0), lips]);
    all.push(known(
        "clip",
        AsOne,
        glued(("rod", heads(20.0, 4.0)), ("clip", clip), [0.0, 12.0, 10.0]),
    ));

    // A ring that is captive on its rod. Bought, it may be of two halves, or stretch, and the heads of a bought rod
    // may come off.
    let round_the_rod = |rod: String, ring: String| {
        let seat = disc(8.0, 5.0, [0.0, 0.0, 10.0]);
        let on = format!(
            "    connect(provide(ring.bore, Bore {{ d: 8mm, fit: H7 }}, {seat}), provide(rod.shaft, Shaft {{ d: 8mm, fit: g6 }}, {seat}));\n"
        );
        design(&[("rod", rod), ("ring", ring)], &on)
    };
    let made = heads(20.0, 4.0);
    let bought = |solid: &str| format!("reference({solid})");
    let halves = block([-0.2, -20.0, 8.0], [0.2, 20.0, 17.0]);
    let halves = plate(&[rod(8.4, 9.0, 8.0), halves]);
    let o_ring = cut(&rod(14.0, 3.0, 12.0), &[rod(8.2, 9.0, 8.0)]);
    for (name, rod, ring) in [
        ("bought_halves", made.clone(), bought(&halves)),
        ("o_ring", made.clone(), bought(&o_ring)),
        ("bought_rod", bought(&made), round(8.4)),
        ("both_bought", bought(&made), bought(&round(8.4))),
    ] {
        all.push(known(name, AsOne, round_the_rod(rod, ring)));
    }
    let captive = round_the_rod(made, round(8.4));
    all.push(known("captive_ring", NoWay, captive));

    // Pressed on, 0.01 mm in diameter: the two share 0.9 mm³. A ridge on the way is 0.05 mm higher.
    let shaft = [disc(10.0, 30.0, [0.0; 3]), rod(20.0, 4.0, -4.0)];
    let ridge = disc(10.05, 0.3, [0.0, 0.0, 22.0]);
    let ridged = fuse(&[shaft[0].clone(), shaft[1].clone(), ridge]);
    let hub = cut(&rod(24.0, 6.0, 8.0), &[disc(9.99, 40.0, [0.0; 3])]);
    let seat = disc(10.0, 6.0, [0.0, 0.0, 8.0]);
    for (name, right, shaft) in [
        ("pressed_on", Way, fuse(&shaft)),
        ("over_a_ridge", AsOne, ridged),
    ] {
        let pressed = format!(
            "    connect(provide(hub.bore, Bore {{ d: 10mm, fit: H7 }}, {seat}), provide(rod.shaft, Shaft {{ d: 10mm, fit: p6 }}, {seat}));\n"
        );
        let parts = [("rod", shaft), ("hub", hub.clone())];
        all.push(known(name, right, design(&parts, &pressed)));
    }

    // A screw in its nut, with a head and nothing at its other end.
    let source = "fn main() {
    process fdm;
    let hole = printed_thread_hole(10mm, 1.5mm, 10mm);
    let nut = cut(move(box(24mm, 24mm, 10mm), -12mm, -12mm, 0mm), hole);
    let thread = printed_thread(10mm, 1.5mm, 14mm);
    let neck = move(cylinder(7mm, 2mm, datum_z()), 0mm, 0mm, -1mm);
    let head = move(cylinder(20mm, 5mm, datum_z()), 0mm, 0mm, -5.5mm);
    let screwed = fuse(thread, neck, head);
    screw(hole, thread);
    emit assembly(nut, screwed);
}
"
    .to_string();
    all.push(known("screw_in_its_nut", Way, source));

    // Joints whose fingers bend, and two halves printed as one with a hinge between them.
    for (name, style) in [("snap_ball", "snap, pla"), ("keyed_ball", "keyed")] {
        let source = format!(
            "fn main() {{
    process fdm;
    let j = ball_joint(10mm, 20deg, 40deg, {style});
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);
    cup.material = pla;
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    emit assembly(cup, hanger);
}}
"
        );
        all.push(known(name, AsOne, source));
    }

    // A part that has to rise before it finds the window, and one whose window is a slot.
    let size = [30.0, 24.0, 40.0];
    let window = |lo: [f64; 2], hi: [f64; 2]| block([29.0, lo[0], lo[1]], [35.0, hi[0], hi[1]]);
    let high = hollow(size, &[window([2.0, 22.0], [13.0, 33.0])]);
    let cube = block([5.0, 10.0, 0.0], [15.0, 20.0, 10.0]);
    all.push(known(
        "window_above",
        Way,
        glued(("house", high), ("cube", cube.clone()), [10.0, 15.0, 0.0]),
    ));
    let slot = hollow(size, &[window([1.0, 2.0], [23.0, 5.4])]);
    let sheet = block([4.0, 2.0, 0.0], [26.0, 22.0, 3.0]);
    all.push(known(
        "sheet_through_a_slot",
        Way,
        glued(("house", slot), ("sheet", sheet), [10.0, 12.0, 0.0]),
    ));
    let low = hollow(size, &[window([2.0, 22.0], [11.0, 31.0])]);
    all.push(known(
        "window_too_small",
        NoWay,
        glued(("house", low), ("cube", cube.clone()), [10.0, 15.0, 0.0]),
    ));
    let round = |d: f64| disc_through([26.0, 12.0, 14.0], d, 12.0);
    let wheel = |d: f64| disc(d, 5.0, [15.0, 12.0, 0.0]);
    for (name, d, right) in [("wheel", 18.0, Way), ("wheel_too_wide", 23.0, NoWay)] {
        // (The window is round: 20 mm.)
        let house = hollow(size, &[round(20.0)]);
        all.push(known(
            name,
            right,
            glued(("house", house), ("wheel", wheel(d)), [15.0, 12.0, 0.0]),
        ));
    }

    // Shut by a wall that shares nothing worth a word with what passes it: 1 mm² of 0.008 mm.
    let size = [6.0, 6.0, 12.0];
    let needle = block([2.5, 2.5, 1.0], [3.5, 3.5, 9.0]);
    for (name, thick, right) in [
        ("behind_a_film", 0.008, Way),
        ("behind_a_sheet", 0.8, NoWay),
    ] {
        let open = hollow(size, &[block([1.0, 1.0, 11.0], [5.0, 5.0, 20.0])]);
        let film = block([0.5, 0.5, 14.0], [5.5, 5.5, 14.0 + thick]);
        let house = fuse(&[open, film]);
        let source = glued(
            ("house", house),
            ("needle", needle.clone()),
            [3.0, 3.0, 1.0],
        );
        all.push(known(name, right, source));
    }

    // Rings through each other: nothing goes through a hole here that is wider than it.
    let link = |x: f64, standing: bool| {
        let slab = |half: f64, thick: f64| match standing {
            true => block([x - half, -thick, -half], [x + half, thick, half]),
            false => block([x - half, -half, -thick], [x + half, half, thick]),
        };
        cut(&slab(10.0, 1.5), &[slab(6.5, 5.0)])
    };
    all.push(known(
        "links",
        NoWay,
        glued(
            ("one", link(0.0, false)),
            ("two", link(10.0, true)),
            [4.0, 0.0, 0.0],
        ),
    ));
    all
}

/// A round hole of `d` along +X.
fn disc_through(at: V, d: f64, long: f64) -> String {
    format!(
        "move(rotate(cylinder({d:.3}mm, {long:.3}mm, datum_z()), 0, 1, 0, 90deg), {:.3}mm, {:.3}mm, {:.3}mm)",
        at[0], at[1], at[2]
    )
}

/// These take longest: they are asked by hand only.
const SLOW: [&str; 2] = ["tee_askew", "wheel_too_wide"];

// Value: protects=none of these is told a false reason why it cannot be built; fails_when=a proof counts
// a mouth, a gap or a film as a wall, or a part that bends or is bought as rigid.
#[test]
fn what_a_proof_must_not_say() {
    let mut all = temptations();
    all.retain(|k| by_hand().is_some() || !SLOW.contains(&k.name.as_str()));
    let not_found = ["window_above", "behind_a_film"];
    check(all, &not_found, &["captive_ring", "behind_a_sheet"]);
}

// ---- What a proof may read: the finished machine, and nothing that a search or a drawing makes of it ----

/// The carrier of a bought unit in `channel_1_6_open`, which leads out. The unit comes with its own screw in it.
const SUPPLIED: &str = r#"struct Seat { d: Length }
// The unit as it is bought: a foot with a roof over a clip, and the screw between the two under the roof.
fn at(s: Solid) -> Solid { return move(s, 5.7mm, 5.7mm, 2mm); }
fn main() {
    process fdm;
    let z = datum_z();
    let block = cut(move(box(69.060mm, 24.260mm, 97.004mm), -6.400mm, -6.400mm, -69.864mm), fuse(move(box(20.210mm, 11.860mm, 53.702mm), -0.200mm, -0.200mm, -32.762mm), move(box(56.660mm, 11.860mm, 21.140mm), -0.200mm, -0.200mm, -32.762mm), move(box(20.210mm, 11.860mm, 52.043mm), 36.250mm, -0.200mm, -63.664mm), move(box(52.302mm, 11.860mm, 21.140mm), 4.158mm, -0.200mm, -63.664mm), move(box(51.778mm, 11.860mm, 21.140mm), -27.410mm, -0.200mm, -63.664mm)));
    // The carrier fills the channel, but for 0.2 mm on each side.
    let carrier = cut(move(box(19.810mm, 11.460mm, 20.740mm), 0.000mm, 0.000mm, -0.200mm), at(move(box(9mm, 9mm, 30mm), -4.5mm, -4.5mm, 0mm)));
    let hole = move(cylinder(2.4mm, 8mm, z), 0mm, 0mm, -1mm);
    let foot = fuse(move(box(8mm, 8mm, 4mm), -4mm, -4mm, 0mm), move(box(1.5mm, 8mm, 12mm), -4mm, -4mm, 0mm),
                    move(box(8mm, 8mm, 1.5mm), -4mm, -4mm, 11mm));
    let clip = move(box(5mm, 5mm, 1.5mm), -2.4mm, -2.5mm, 4mm);
    let foot = reference(at(cut(foot, hole)));
    let clip = reference(at(cut(clip, hole)));
    let m = cylinder(1mm, 1mm, z);
    let seat = at(move(cylinder(2mm, 1mm, z), 0mm, 0mm, 4mm));
    bolt(provide(foot.clip, Seat { d: 2mm }, seat), provide(clip.foot, Seat { d: 2mm }, seat), cap_screw(M2, 5));
    let floor = at(move(m, 3mm, 3mm, 0mm));
    attach(provide(carrier.unit, Seat { d: 1mm }, floor), provide(foot.carrier, Seat { d: 1mm }, floor));
    let on = move(m, 1mm, 1mm, -0.2mm);
    glue(provide(block.carrier, Seat { d: 1mm }, on), provide(carrier.block, Seat { d: 1mm }, on));
    emit assembly(block, carrier, foot, clip);
}
"#;

/// A bought box, drawn with its lid on. What is screwed to its floor goes in with the lid off.
const ENCLOSURE: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    // A box with its lid on, as it is bought; the board holder is screwed to its floor with the lid off.
    let room = move(box(40mm, 40mm, 30mm), -20mm, -20mm, 8mm);
    let thread = move(cylinder(2.5mm, 14mm, z), 0mm, 0mm, -1mm);
    let enclosure = reference(cut(cut(move(box(48mm, 48mm, 42mm), -24mm, -24mm, 0mm), room), thread));
    let holder = cut(move(box(20mm, 20mm, 3mm), -10mm, -10mm, 8mm), move(cylinder(3.4mm, 14mm, z), 0mm, 0mm, 5mm));
    let at = move(cylinder(3mm, 1mm, z), 0mm, 0mm, 8mm);
    bolt(provide(enclosure.thread, Seat { d: 3mm }, at), provide(holder.hole, Seat { d: 3mm }, at), cap_screw(M3, 10));
    let pin = move(cylinder(1mm, 1mm, z), 8mm, 8mm, 8mm);
    glue(provide(enclosure.pin, Seat { d: 1mm }, pin), provide(holder.pin, Seat { d: 1mm }, pin));
    emit assembly(enclosure, holder);
}
"#;

/// The leaf is bent up, and the cube is put in.
const UNDER_A_LEAF: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    // A pocket with a printed leaf across its mouth: the leaf is bent up, and the cube is put in.
    let house = cut(move(box(40mm, 14mm, 14mm), -14mm, -7mm, 0mm), move(box(9mm, 7.6mm, 30mm), 4mm, -3.8mm, 4mm));
    let leaf = move(printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm), -8mm, 0mm, 14.7mm);
    let step = move(box(4mm, 8mm, 3mm), -12mm, -4mm, 13mm);
    let base = fuse(house, step, leaf);
    base.material = petg;
    base.print_up = (0, 0, 1);
    let cube = move(box(7mm, 7mm, 7mm), 5mm, -3.5mm, 4mm);
    let on = move(cylinder(1mm, 1mm, datum_z()), 8mm, 0mm, 4mm);
    glue(provide(base.cube, Seat { d: 1mm }, on), provide(cube.base, Seat { d: 1mm }, on));
    emit assembly(base, cube);
}
"#;

/// A wing screw: turned in first, and then the post beside its wing.
const WING: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let hole = printed_thread_hole(10mm, 1.5mm, 10mm);
    let nut = cut(move(box(60mm, 60mm, 10mm), -30mm, -30mm, 0mm), hole);
    let thread = printed_thread(10mm, 1.5mm, 14mm);
    let neck = move(cylinder(7mm, 2mm, datum_z()), 0mm, 0mm, -1mm);
    let head = move(box(6mm, 40mm, 5mm), -3mm, -20mm, -5.5mm);
    let screwed = fuse(thread, neck, head);
    screw(hole, thread);
    let post = move(box(6mm, 6mm, 10mm), 14mm, -3mm, -10mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 17mm, 0mm, 0mm);
    glue(provide(nut.post, Seat { d: 1mm }, at), provide(post.nut, Seat { d: 1mm }, at));
    emit assembly(nut, screwed, post);
}
"#;

/// The same beside the head of a bolt.
const WING_AND_BOLT: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    // A wing screw that is turned clear of the head of a bolt beside it.
    let hole = printed_thread_hole(10mm, 1.5mm, 10mm);
    let nut = cut(cut(move(box(60mm, 60mm, 10mm), -30mm, -30mm, 0mm), hole), move(cylinder(2.5mm, 14mm, z), 17mm, 0mm, -1mm));
    let thread = printed_thread(10mm, 1.5mm, 14mm);
    let neck = move(cylinder(7mm, 3mm, z), 0mm, 0mm, -2.5mm);
    let head = move(box(6mm, 40mm, 8mm), -3mm, -20mm, -10.2mm);
    let screwed = fuse(thread, neck, head);
    screw(hole, thread);
    let tab = cut(move(box(8mm, 8mm, 2mm), 13mm, -4mm, -2mm), move(cylinder(3.4mm, 9mm, z), 17mm, 0mm, -5mm));
    let at = move(rotate(cylinder(3mm, 1mm, z), 1, 0, 0, 180deg), 17mm, 0mm, 0mm);
    bolt(provide(nut.tab, Seat { d: 3mm }, at), provide(tab.nut, Seat { d: 3mm }, at), cap_screw(M3, 8));
    let pin = move(cylinder(1mm, 1mm, z), 19mm, 3mm, 0mm);
    glue(provide(nut.pin, Seat { d: 1mm }, pin), provide(tab.pin, Seat { d: 1mm }, pin));
    emit assembly(nut, screwed, tab);
}
"#;

/// The leaf of `examples/printed_leaf_spring.datum`, and a screw over it: 0.6 mm deep in the leaf as it is printed, and
/// clear of it under the pad. Elsewhere a washer does not get past the neck over it.
const BOLT_OVER_A_LEAF: &str = r#"struct Seat { d: Length }

fn main() {
    process fdm;
    let z = datum_z();
    // The leaf of examples/printed_leaf_spring.datum: its nose stands at z = 5.5 mm as it is printed, and at 4.5 mm
    // under the pad.
    let foot = box(8mm, 24mm, 6mm);
    let floor = move(box(80mm, 32mm, 2mm), 0mm, 0mm, -2mm);
    let pin = move(cylinder(5mm, 15mm, z), 35mm, 4mm, 0mm);
    let shoulder = move(cylinder(9mm, 4mm, z), 35mm, 4mm, 0mm);
    let key = move(box(4mm, 4mm, 15mm), 42mm, 2mm, 0mm);
    let deck = move(box(8mm, 8mm, 2mm), 40mm, 0mm, -1mm);
    let leaf = move(printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm), 8mm, 14mm, 4mm);
    let base = fuse(foot, floor, pin, shoulder, deck, key, leaf);
    base.material = petg;
    base.print_up = (0, 0, 1);

    let bore = move(cylinder(5.5mm, 5mm, z), 35mm, 4mm, 0mm);
    let slot = move(box(4.5mm, 4.5mm, 5mm), 41.75mm, 1.75mm, 0mm);
    let pad = cut(cut(move(box(21mm, 15.8mm, 3mm), 28mm, 0mm, 0mm), bore), slot);
    let slide_a = provide(base.slide, Seat { d: 5mm }, pin);
    let slide_b = provide(pad.slide, Seat { d: 5.5mm }, bore);
    rail(slide_a, slide_b, 4mm, 4.5mm, 4.5mm);
    let keeper_bore = move(cylinder(5.1mm, 4mm, z), 35mm, 4mm, 0mm);
    let keeper = cut(move(cylinder(9mm, 3mm, z), 35mm, 4mm, 0mm), keeper_bore);
    let keeper_seat = move(cylinder(1mm, 1mm, z), 35mm, 4mm, 7.5mm);
    glue(provide(base.keeper_seat, Seat { d: 5mm }, keeper_seat), provide(keeper.mount, Seat { d: 5mm }, keeper_bore));
    let tip = move(cylinder(1mm, 1mm, z), 38mm, 14mm, 0mm);
    let bias = leaf_between(leaf, provide(pad.tip, Seat { d: 3mm }, tip));

    // Over the tip a screw through an arm into a strap, its head down: it is put in while the leaf is held back.
    let arm = cut(fuse(move(box(12mm, 4mm, 10.8mm), 29mm, 24mm, 0mm), move(box(12mm, 12mm, 3.8mm), 29mm, 16mm, 7mm)),
                  move(cylinder(3.4mm, 9mm, z), 35mm, 18.8mm, 5mm));
    let strap = cut(move(box(12mm, 12mm, 6mm), 29mm, 16mm, 10.8mm), move(cylinder(2.5mm, 9mm, z), 35mm, 18.8mm, 9mm));
    let low = move(cylinder(1mm, 1mm, z), 35mm, 26mm, 0mm);
    glue(provide(base.arm, Seat { d: 1mm }, low), provide(arm.base, Seat { d: 1mm }, low));
    let over = move(rotate(cylinder(3mm, 1mm, z), 1, 0, 0, 180deg), 35mm, 18.8mm, 10.8mm);
    bolt(provide(strap.thread, Seat { d: 3mm }, over), provide(arm.hole, Seat { d: 3mm }, over), cap_screw(M3, 8));

    // Elsewhere a washer that does not get past the neck over it.
    let block = cut(move(box(14mm, 14mm, 8mm), 60mm, 2mm, 0mm), move(cylinder(2.5mm, 10mm, z), 67mm, 9mm, -1mm));
    let neck = cut(cut(cut(move(box(14mm, 14mm, 14mm), 60mm, 2mm, 8mm), move(cylinder(3.4mm, 9mm, z), 67mm, 9mm, 6mm)),
                       move(cylinder(7.6mm, 6mm, z), 67mm, 9mm, 11mm)), move(cylinder(6.2mm, 9mm, z), 67mm, 9mm, 15mm));
    let under = move(cylinder(1mm, 1mm, z), 62mm, 4mm, 0mm);
    glue(provide(base.block, Seat { d: 1mm }, under), provide(block.base, Seat { d: 1mm }, under));
    let at = move(cylinder(3mm, 1mm, z), 67mm, 9mm, 8mm);
    bolt(provide(block.thread, Seat { d: 3mm }, at), provide(neck.hole, Seat { d: 3mm }, at), cap_screw(M3, 10), plain_washer(M3));
    emit assembly(base, pad, keeper, arm, strap, block, neck);
}
"#;

/// The leaf is held aside while the screw goes in under it.
const BOLT_UNDER_A_LEAF: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let hole = move(cylinder(3.4mm, 9mm, z), 14mm, 0mm, -5mm);
    let floor = cut(move(box(50mm, 14mm, 3mm), -14mm, -7mm, 0mm), hole);
    let foot = move(box(4mm, 8mm, 16mm), -12mm, -4mm, 0mm);
    let leaf = move(printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm), -8mm, 0mm, 14.7mm);
    let base = fuse(floor, foot, leaf);
    base.material = petg;
    base.print_up = (0, 0, 1);
    let plate = cut(move(box(50mm, 14mm, 8mm), -14mm, -7mm, -8mm), move(cylinder(2.5mm, 9mm, z), 14mm, 0mm, -7mm));
    let at = move(cylinder(3mm, 1mm, z), 14mm, 0mm, 0mm);
    bolt(provide(plate.thread, Seat { d: 3mm }, at), provide(base.hole, Seat { d: 3mm }, at), cap_screw(M3, 8));
    let pin = move(cylinder(1mm, 1mm, z), 30mm, 5mm, 0mm);
    glue(provide(plate.pin, Seat { d: 1mm }, pin), provide(base.pin, Seat { d: 1mm }, pin));
    emit assembly(plate, base);
}
"#;

// Value: protects=a proof rests on what holds in every order: not on the screw inside of a bought unit that the search
// has taken apart, on a lid that is drawn on its box, on a leaf as it is printed, nor on a wing screw at every angle at
// once; fails_when=a proof reads the last state of the search, or the bodies as they are drawn; why_new=each of these
// was proven to have no order; seam=none; no_claim=that an order is found.
#[test]
fn a_proof_reads_the_finished_machine() {
    let all = read_of_the_finished_machine();
    check(all, &["supplied", "wing", "wing_and_bolt"], &[]);
}

fn read_of_the_finished_machine() -> Vec<Known> {
    let pressed = UNDER_A_LEAF.replace("box(7mm, 7mm, 7mm)", "box(7mm, 7mm, 10.7mm)");
    assert_ne!(pressed, UNDER_A_LEAF);
    // (Its clip stands 0.2 mm deep in its foot, as it is drawn.)
    let deep = SUPPLIED.replace("-2.4mm, -2.5mm, 4mm", "-2.4mm, -2.5mm, 3.8mm");
    assert_ne!(deep, SUPPLIED);
    let all = [
        ("supplied", Way, SUPPLIED),
        ("supplied_with_an_overlap", AsOne, &deep),
        ("enclosure", AsOne, ENCLOSURE),
        ("under_a_leaf", AsOne, UNDER_A_LEAF),
        ("pressed_by_a_leaf", AsOne, &pressed),
        ("wing", Way, WING),
        ("wing_and_bolt", Way, WING_AND_BOLT),
        ("bolt_over_a_leaf", AsOne, BOLT_OVER_A_LEAF),
        ("bolt_under_a_leaf", AsOne, BOLT_UNDER_A_LEAF),
    ];
    all.map(|(name, right, source)| known(name, right, source.to_string()))
        .into()
}

// Value: protects=a spring in the machine makes no proof out of what is none; fails_when=the search with springs, which is
// asked for proofs since #517, reads something else than the finished machine; why_new=#517; seam=none; no_claim=a spring on
// the parts themselves.
#[test]
fn beside_a_spring_a_proof_says_no_more() {
    let mut all = temptations();
    all.retain(|k| by_hand().is_some() || !SLOW.contains(&k.name.as_str()));
    all.extend(read_of_the_finished_machine());
    let beside = |k: &Known| {
        let (_, emitted) = k.source.split_once("emit assembly(").expect("an assembly");
        let first = emitted.split([',', ')']).next().expect("its first part");
        beside_a_spring(k, first)
    };
    let all: Vec<Known> = all.iter().map(beside).collect();
    // (The same as without the spring.)
    let not_found = [
        "window_above_beside_a_spring",
        "behind_a_film_beside_a_spring",
        "supplied_beside_a_spring",
        "wing_beside_a_spring",
        "wing_and_bolt_beside_a_spring",
    ];
    let proven = [
        "captive_ring_beside_a_spring",
        "behind_a_sheet_beside_a_spring",
    ];
    check(all, &not_found, &proven);
}

// ---- A spring that stands apart ----

/// The machine with a cap on a spring beside it, on a stand that is glued to its first part.
fn beside_a_spring(k: &Known, first: &str) -> Known {
    let at = |s: &str| format!("move({s}, -300mm, 0mm, 0mm)");
    let parts = [
        ("coil_pin", at(&disc(13.0, 34.0, [12.0, 12.0, 4.0]))),
        (
            "coil_stand",
            fuse(&[
                at(&block([0.0; 3], [48.0, 24.0, 4.0])),
                at(&block([40.0, 0.0, 4.0], [48.0, 24.0, 36.0])),
                "coil_pin".into(),
            ]),
        ),
        ("coil_bore", at(&disc(13.6, 5.0, [12.0, 12.0, 36.0]))),
        (
            "coil_cap",
            cut(
                &at(&block([0.0, 0.0, 36.0], [48.0, 24.0, 40.0])),
                &["coil_bore".into()],
            ),
        ),
    ];
    let mut more = String::new();
    for (name, solid) in parts {
        let _ = writeln!(more, "    let {name} = {solid};");
    }
    more += &mate(
        "glue",
        first,
        "coil_stand",
        &at(&disc(1.0, 1.0, [44.0, 12.0, 0.0])),
    );
    more += &mate(
        "glue",
        "coil_stand",
        "coil_cap",
        &at(&disc(1.0, 1.0, [44.0, 12.0, 36.0])),
    );
    more += "    spring(provide(coil_stand.seat, Seat { d: 18mm }, coil_pin), provide(coil_cap.seat, Seat { d: 18mm }, coil_bore),
        compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(coil_stand.rod, Seat { d: 13mm }, coil_pin), 0.7mm));\n";
    let (before, emitted) = k
        .source
        .split_once("    emit assembly(")
        .expect("an assembly");
    let emitted = emitted.replacen(")", ", coil_stand, coil_cap)", 1);
    let seat = "struct Seat { d: Length }";
    let first = match before.contains(seat) {
        true => String::new(),
        false => format!("{seat}\n"),
    };
    let source = format!("{first}{before}{more}    emit assembly({emitted}");
    known(format!("{}_beside_a_spring", k.name), k.right, source)
}

// Value: protects=a spring that stands apart changes neither whether the rest goes together (#503) nor whether that is
// proven, but where that is listed; fails_when=the search with springs lacks a way or a proof that the other one has.
#[test]
fn a_spring_that_stands_apart_changes_no_answer() {
    let seeds = |few: &[u64]| match by_hand() {
        Some(n) => (0..n as u64).collect(),
        None => few.to_vec(),
    };
    let channels = seeds(&[4, 5, 6, 12]).into_iter().map(|k| channel(k, 1));
    let grooves = seeds(&[14, 25]).into_iter().filter_map(groove);
    let lids = seeds(&[26]).into_iter().filter_map(lid);
    let all = channels.map(|k| (k, "body"));
    let all = all.chain(grooves.chain(lids).map(|k| (k, "base")));
    let (mut changed, mut ordered) = (Vec::new(), Vec::new());
    for (k, first) in all {
        let with = beside_a_spring(&k, first);
        assert_whole(&with);
        let [alone, beside] = [&k, &with].map(assembly);
        let told = |s: &Said| match s.proven {
            Some(_) => format!("{}, proven", s.order),
            None => s.order.to_string(),
        };
        if told(&alone) != told(&beside) {
            changed.push(format!(
                "{}: {}; beside a spring {}",
                k.name,
                told(&alone),
                told(&beside)
            ));
        }
        if (alone.order == "ORDERED") != (beside.order == "ORDERED") {
            ordered.push(with.source);
        }
    }
    println!("{}", changed.join("\n"));
    assert!(ordered.is_empty(), "{}", ordered.join("\n"));
    if by_hand().is_none() {
        assert_eq!(changed, [""; 0]);
    }
}

const SLIDE: &str = r#"struct Seat { d: Length }
fn blk(x0: Length, x1: Length, y: Length, z0: Length, z1: Length) -> Solid {
    return move(box(x1 - x0, 2.0 * y, z1 - z0), x0, -y, z0);
}
// The groove and what runs in it, turned about the vertical axis and set aside.
fn askew(s: Solid) -> Solid { return move(rotate(s, 0, 0, 1, 45deg), -100mm, 0mm, 0mm); }
fn main() {
    process fdm;
    // A bed with a T-groove closed at x = 10 mm and open at its front, x = 40 mm. A post at x = 72.5 mm.
    let bed = fuse(blk(-20mm, 40mm, 16mm, 0mm, 25mm), blk(-20mm, 82.5mm, 16mm, 0mm, 4mm),
                   blk(72.5mm, 82.5mm, 16mm, 0mm, 60mm));
    let groove = fuse(blk(10mm, 41mm, 2mm, 20mm, 26mm), blk(10mm, 41mm, 4mm, 17mm, 21mm));
    // Beside it a pin with a spring, and a cap over the spring.
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let link = move(box(105mm, 8mm, 4mm), -105mm, 0mm, 0mm);
    let base = fuse(askew(cut(bed, groove)), link, box(48mm, 24mm, 4mm), pin, post);
    // The slide: its T-shaped tenon is at x = 10 to 20 mm, so 30 mm further on it is out of the groove.
    let slide = askew(fuse(blk(0mm, 39.8mm, 10mm, 25mm, 45mm), blk(10mm, 20mm, 1.8mm, 19mm, 26mm),
                           blk(10mm, 20mm, 3.8mm, 17.2mm, 19.8mm)));
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let spot = askew(move(marker, 15mm, 0mm, 25mm));
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    glue(provide(base.slide, Seat { d: 1mm }, spot), provide(slide.seat, Seat { d: 1mm }, spot));
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, slide, cap);
}
"#;

/// #197, smaller.
const SERVO: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    // A room with a lower mouth.
    let room = fuse(move(box(21mm, 14mm, 10mm), -1mm, 3mm, 3mm), move(box(17mm, 14mm, 12mm), 19mm, 3mm, 3mm));
    let housing = cut(box(40mm, 20mm, 20mm), room);
    // A servo in the pocket of a sled, its shaft through a cover that is glued on.
    let sled = cut(move(box(10mm, 10mm, 4mm), 24mm, 5mm, 3mm), move(box(6.4mm, 6.4mm, 2mm), 25.8mm, 6.8mm, 5.5mm));
    let servo = fuse(move(box(6mm, 6mm, 1.4mm), 26mm, 7mm, 5.5mm), move(box(3mm, 3mm, 4.5mm), 27.5mm, 8.5mm, 5.5mm));
    let cover = cut(move(box(10mm, 10mm, 2mm), 24mm, 5mm, 7mm), move(box(3.6mm, 3.6mm, 4mm), 27.2mm, 8.2mm, 6mm));
    let foot = move(m, 29mm, 10mm, 3mm);
    glue(provide(housing.sled, Seat { d: 1mm }, foot), provide(sled.housing, Seat { d: 1mm }, foot));
    let floor = move(m, 29mm, 10mm, 5.5mm);
    nest(provide(sled.servo, Seat { d: 1mm }, floor), provide(servo.sled, Seat { d: 1mm }, floor));
    let rim = move(m, 25mm, 6mm, 7mm);
    glue(provide(sled.cover, Seat { d: 1mm }, rim), provide(cover.sled, Seat { d: 1mm }, rim));
    emit assembly(housing, sled, cover, servo);
}
"#;

// Value: protects=the slide in a groove at 45 degrees beside a spring (#503) and the servo that the glued cover
// holds on its sled (#197) have an order; fails_when=either is searched along the axes of the world alone, or
// part by part.
#[test]
fn issues_that_were_found_to_be_gone() {
    let all = [("slide", SLIDE), ("servo", SERVO)];
    let all = all.map(|(name, source)| known(name, Way, source.to_string()));
    check(all.into(), &[], &[]);
}

// ---- What is proven ----

/// #517: a table on a post with a collar over it, on rails.
const TABLE: &str = r#"struct Fit { d: Length }  // `d` is the diameter a joint compares

// A place: its +Z points up.
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(1mm, 1mm, datum_z()), x, y, z);
}

// A square bar standing on z.
fn bar(w: Length, h: Length, z: Length) -> Solid {
    return move(extrude(rect_profile(w, w), h, datum_z()), 0mm, 0mm, z);
}

// A table that climbs a post.
fn lift() -> Part {
    let base = fuse(bar(60mm, 5mm, 0mm), bar(12mm, 45mm, 5mm), bar(20mm, 3mm, 40mm));
    let table = cut(bar(40mm, 12mm, 5mm), bar(12.6mm, 14mm, 4mm));
    let cap = bar(20mm, 4mm, 50mm);

    // Drawn where they stand, so both sides of a joint get the same mark.
    let foot = mark(0mm, 0mm, 5mm);
    let top = mark(0mm, 0mm, 50mm);
    let any = Fit { d: 1mm };
    let guide = provide(base.guide, Fit { d: 12mm }, foot);
    let hub = provide(table.hub, Fit { d: 12.6mm }, foot);
    rail(guide, hub, 0mm, 20mm, 0mm);
    glue(provide(base.top, any, top), provide(cap.under, any, top));

    return assembly(base, table, cap);
}

fn main() {
    process fdm;
    emit lift();
}
"#;

/// The head of the bolt stands in the cover.
const COVERED: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let base = cut(box(20mm, 20mm, 12mm), move(cylinder(2.5mm, 14mm, z), 10mm, 10mm, -1mm));
    let plate = cut(move(box(20mm, 20mm, 4mm), 0mm, 0mm, 12mm), move(cylinder(3.4mm, 9mm, z), 10mm, 10mm, 10mm));
    let cover = move(box(20mm, 20mm, 4mm), 0mm, 0mm, 16mm);
    let at = move(cylinder(3mm, 1mm, z), 10mm, 10mm, 12mm);
    bolt(provide(base.thread, Seat { d: 3mm }, at), provide(plate.hole, Seat { d: 3mm }, at), cap_screw(M3, 12));
    let on = move(cylinder(1mm, 1mm, z), 3mm, 3mm, 16mm);
    glue(provide(plate.cover, Seat { d: 1mm }, on), provide(cover.plate, Seat { d: 1mm }, on));
    emit assembly(base, plate, cover);
}
"#;

/// A lip over a spring keeps it out; and beside it a lid has a bore 0.4 mm too small for its post.
const LID_AND_SPRING: &str = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let tower = move(box(2mm, 8mm, 50mm), 0mm, 8mm, 3mm);
    let lip = move(box(5mm, 8mm, 4mm), 1mm, 8mm, 49mm);
    let base = fuse(box(120mm, 24mm, 4mm), post, pin, tower, lip, move(cylinder(10mm, 20mm, datum_z()), 90mm, 12mm, 3mm));
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let notch = move(box(8mm, 10mm, 6mm), -1mm, 7mm, -1mm);
    let cap = cut(cut(box(48mm, 24mm, 4mm), hole), notch);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let lid = cut(move(box(40mm, 24mm, 4mm), 70mm, 0mm, 4mm), move(cylinder(9.6mm, 6mm, datum_z()), 90mm, 12mm, 3mm));
    let on = move(marker, 75mm, 5mm, 4mm);
    glue(provide(base.lid, Seat { d: 1mm }, on), provide(lid.base, Seat { d: 1mm }, on));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, cap, lid);
}
"#;

// Value: protects=each kind of proof is told, with its reason, and a machine without one says none; fails_when=a
// proof is lost, or told of an import that only stands too high.
#[test]
fn each_proof_says_why() {
    let repository = |path: &str| {
        let path = designs::workspace().join(path);
        std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
    };
    let tests = "crates/datum-cli/tests";
    let all = [
        (
            repository(&format!("{tests}/fixtures/hardware/bolt_under_roof.datum")),
            "`a` (part #0) is there in every order when `ISO 4762 M3x12` goes in",
        ),
        (
            repository(&format!(
                "{tests}/fixtures/hardware/roof_of_the_clamped.datum"
            )),
            "it is measured on the bolts and the parts they hold alone",
        ),
        (
            COVERED.to_string(),
            "`ISO 4762 M3x12` and `cover` (part #2) collide where they stand",
        ),
        (
            repository("examples/loose_bracket.datum"),
            "`g1` (part #0) and `f` (part #2) collide where they stand",
        ),
        (
            LID_AND_SPRING.to_string(),
            "`base` (part #0) and `lid` (part #2) collide where they stand",
        ),
        (
            repository(&format!("{tests}/fixtures/spring-review/bind_hidden.datum")),
            "the spring itself is refused where it stands (E0833)",
        ),
        (
            TABLE.to_string(),
            "`base` (part #0) goes through a hole of `table` (part #1) that is at most 18.",
        ),
    ];
    for (source, why) in all {
        let said = assembly(&known("proof", NoWay, source));
        let proven = said.proven.unwrap_or_default();
        assert!(proven.contains(why), "`{why}` is not in `{proven}`");
    }
    // An imported pin that is wider than its bore: nobody knows whether it is one rigid body.
    let bought = designs::workspace().join("examples/import_connect.datum");
    let said = said_of(&bought).expect("a verdict");
    assert_eq!((said.order, said.proven), ("INDETERMINATE", None));
}
