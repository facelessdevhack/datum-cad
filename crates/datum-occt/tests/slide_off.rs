//! Whether a part can slide off its pin / guide, against the answer the drawing gives by itself:
//! where the part meets its stop, and where it leaves what guides it.

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::Status::{self, Fail, Indeterminate, Pass};
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

#[path = "slide_off/play.rs"]
mod play;
#[path = "slide_off/way.rs"]
mod way;

/// The verdict on the part on the guide (part #1) sliding off, along `+` and against the axis `i`.
fn slides_off(src: &str, i: usize) -> [(Status, String); 2] {
    slides_off_of(1, src, i)
}

/// [`slides_off`] of part `member`, with no other part's claims measured.
fn slides_off_of(member: usize, src: &str, i: usize) -> [(Status, String); 2] {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}\n{src}", compiled.diagnostics);
    let design = compiled.design.unwrap();
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut loose = loose_parts(&design, &graph, &solved);
    loose.loose.retain(|l| l.member == member);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let of = |sign: f64| {
        let mut ways = report.results.iter().filter(|r| {
            r.member == member && r.claim.kind == ClaimKind::Axial && r.claim.axis[i] * sign > 0.5
        });
        let r = ways.next().unwrap_or_else(|| panic!("no claim\n{src}"));
        (r.status, r.detail.clone())
    };
    [of(1.0), of(-1.0)]
}

const HEAD: &str = r#"
struct Fit { d: Length }
fn slab(x0: Length, x1: Length, y0: Length, y1: Length, z0: Length, z1: Length) -> Solid {
    return move(box(x1 - x0, y1 - y0, z1 - z0), x0, y0, z0);
}
fn alongx(d: Length, len: Length, x: Length, y: Length, z: Length) -> Solid {
    return move(rotate(cylinder(d, len, datum_z()), 0, 1, 0, 90deg), x, y, z);
}
fn mark(x: Length, y: Length, z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, y, z); }
fn wedge(x0: Length, x1: Length, r: Length, side: Length, at: Angle) -> Solid {
    let flat = polygon_profile([(0mm, 0mm), (r + 1mm, -side), (r + 1mm, side)]);
    let upright = move(rotate(extrude(flat, x1 - x0, datum_z()), 1, 1, 1, 120deg), x0, 0mm, 0mm);
    return rotate(intersect(upright, alongx(2.0 * r, x1 - x0, x0, 0mm, 0mm)), 1, 0, 0, at);
}
"#;

/// `glue` of two parts at one place.
fn glued(a: &str, b: &str, n: usize, at: &str) -> String {
    format!(
        "    glue(provide({a}.j{n}, Fit {{ d: 2mm }}, mark({at})), provide({b}.k{n}, Fit {{ d: 2mm }}, mark({at})));\n"
    )
}

/// One part made of `pieces`: fused into one solid, or left as the solids they are (they may lie
/// apart, and then they must be).
fn one_part(pieces: &[String], r: &mut Random) -> String {
    let all = pieces.join(", ");
    match r.next() % 2 {
        _ if pieces.len() == 1 => all,
        0 => format!("move(union({all}), 0mm, 0mm, 0mm)"),
        _ => format!("fuse({all})"),
    }
}

fn machine(body: &str, members: &str) -> String {
    format!("{HEAD}fn main() {{\n    process cnc_mill;\n{body}    emit assembly({members});\n}}\n")
}

/// The same numbers for every run (SplitMix64).
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    /// In hundredths of a millimetre, `lo..=hi` mm.
    fn mm(&mut self, lo: f64, hi: f64) -> f64 {
        let steps = ((hi - lo) * 100.0).round() as u64 + 1;
        lo + (self.next() % steps) as f64 / 100.0
    }
    fn one_in(&mut self, n: u64) -> bool {
        self.next().is_multiple_of(n)
    }
}

/// How many random machines of each kind (a long run asks for more).
fn cases() -> u64 {
    let asked = std::env::var("DATUM_SLIDE_OFF_CASES").ok();
    asked.and_then(|n| n.parse().ok()).unwrap_or(24)
}

/// The nearer (mm) a stop is met to the place where the guide ends, the less its verdict says.
const NEAR_MM: f64 = 0.1;

/// Where a body `from..to` that slides on leaves material in `stretches` (sorted, along the way):
/// it has slid so far that it is beside none of them. It crosses a gap only where at least `spare`
/// of its length is left over.
fn leaves((from, to): (f64, f64), stretches: &[(f64, f64)], spare: f64) -> f64 {
    let mut off = 0.0_f64;
    for &(a, b) in stretches {
        if a - to < off - spare || (a < to && b > from) {
            off = off.max(b - from);
        }
    }
    off
}

/// A machine with its answers: how far (mm) the part slides until it can leave its guide, how far of
/// that must be shown, how far until nothing of the guide is in it any more, where it meets its
/// stop, if it has one, and whether that stop is in the way wherever the part can be.
struct Drawn {
    src: String,
    off: f64,
    proven: f64,
    clear: f64,
    caught: bool,
    /// The pin's part is the one that moves, the other way.
    turned: bool,
    stop: Option<f64>,
}

/// A hub (ring) on an upright pin of the base, maybe with a counterbore at either end and a slot
/// from its bore to the outside; the pin's upper part in up to three pieces, as thick as its foot or
/// thinner, in one part with the base or glued to it, maybe with gaps; a thin cap round the pin
/// above the hub, or a tab beside it, fixed to the base, to the hub, or missing. The hub is on the
/// ground in some, and the base moves.
///
/// A piece of the pin holds the hub while it is beside any of it, if it is thicker than the slot is
/// wide. The hub gets past a tab where a thin pin or a counterbore lets it move aside far enough.
fn hub_on_a_pin(r: &mut Random) -> Drawn {
    let hub = (r.mm(2.0, 6.0), r.mm(3.0, 9.0));
    let hub = (hub.0, hub.0 + hub.1);
    let glue = r.one_in(2);
    let mut top = hub.1 + r.mm(0.5, 4.0);
    let mut pin = vec![(0.0, top)];
    let mut thick_as = vec![8.0];
    for _ in 0..r.next() % 3 {
        let from = top + if r.one_in(3) { r.mm(1.0, 12.0) } else { 0.0 };
        top = from + r.mm(2.0, 8.0);
        pin.push((from, top));
        thick_as.push(if r.one_in(2) { 8.0 } else { r.mm(1.0, 7.9) });
    }
    let slot = if r.one_in(2) { 0.0 } else { r.mm(0.2, 3.3) };
    let bored = [r.one_in(3), r.one_in(3)].map(|b| b.then(|| r.mm(8.6, 13.0)));
    let deep = bored.map(|_| r.mm(0.3, 0.45 * (hub.1 - hub.0)));
    // How far a tab reaches over the hub's rim, if the stop is one.
    let over = r.one_in(3).then(|| r.mm(0.1, 6.0));
    let holding = |least: f64| -> Vec<(f64, f64)> {
        let thick = |k: &usize| thick_as[*k] > least;
        (0..pin.len()).filter(thick).map(|k| pin[k]).collect()
    };
    let off = leaves(hub, &holding(slot), 0.0);
    let clear = leaves(hub, &pin, 0.0);
    // Shown for a pin with some room to spare: rays 0.2 of a radius apart see no finer, and at the
    // very end of a pin too little of it is left to keep a hub from moving aside.
    let rough = if slot > 0.0 { slot + 2.0 } else { 1.0 };
    let loosely = over.is_some() || bored[0].is_some() || bored[1].is_some();
    let proven = leaves(hub, &holding(rough / 0.65), 0.0) - if loosely { 0.5 } else { 0.0 };
    let (thick, gap) = (r.mm(0.1, 2.0), r.mm(0.2, off + 3.0));
    let cap = hub.1 + gap;
    let to_hub = r.one_in(5);
    let missing = r.one_in(8);
    // What is left of the tab's reach when the hub has moved aside as far as it can, at the place
    // where it is held closest.
    let aside = |s: f64| {
        let foot = (
            hub.0 + s,
            hub.0 + s + if bored[0].is_some() { deep[0] } else { 0.0 },
        );
        let head = (
            hub.1 + s - if bored[1].is_some() { deep[1] } else { 0.0 },
            hub.1 + s,
        );
        let holes = [
            (foot, bored[0].unwrap_or(0.0)),
            ((foot.1, head.0), 8.4),
            (head, bored[1].unwrap_or(0.0)),
        ];
        let mut least = f64::INFINITY;
        for (k, by) in pin.iter().enumerate().filter(|(k, _)| thick_as[*k] > slot) {
            for (at, d) in holes {
                if at.0 < at.1 && at.0 < by.1 && by.0 < at.1 {
                    least = least.min((d - thick_as[k]) / 2.0);
                }
            }
        }
        least
    };
    let closest = (0..)
        .map(|k| gap + 0.01 * f64::from(k))
        .take_while(|s| *s < off);
    let left = over.map(|over| over - closest.map(aside).fold(f64::INFINITY, f64::min));
    let caught = left.is_none_or(|left| left > 0.0);
    // (Drawn, it must share more than 1 mm³ to be stopped at all: a rim that deep in the tab.)
    let sure = left.is_none_or(|left| left > 0.1 + (1.0 / (5.96 * thick)).powf(2.0 / 3.0));
    let mut body = String::new();
    let mut base = vec![
        "slab(-20mm, 40mm, -20mm, 20mm, -5mm, 0mm)".to_string(),
        "slab(30mm, 40mm, -20mm, 20mm, -1mm, 80mm)".to_string(),
        format!("cylinder(8mm, {}mm, datum_z())", pin[0].1),
    ];
    let turned = r.one_in(3);
    let mut members = ["base, hub", "hub, base"][usize::from(turned)].to_string();
    let mut fixed = String::new();
    for (k, &(a, b)) in pin.iter().enumerate().skip(1) {
        // (Its own post beside the hub's way, so that a piece past a gap stands on something.)
        let piece = format!(
            "move(cylinder({}mm, {}mm, datum_z()), 0mm, 0mm, {a}mm)",
            thick_as[k],
            b - a
        );
        if glue {
            body += &format!("    let pin{k} = {piece};\n");
            fixed += &glued("base", &format!("pin{k}"), k, "35mm, 0mm, 10mm");
            members += &format!(", pin{k}");
        } else {
            base.push(piece);
        }
    }
    body += &format!("    let base = {};\n", one_part(&base, r));
    let mut hole = "move(cylinder(8.4mm, 30mm, datum_z()), 0mm, 0mm, -1mm)".to_string();
    for (k, d) in bored.iter().enumerate() {
        if let Some(d) = d {
            let from = [-1.0, hub.1 - hub.0 - deep[1]][k];
            hole = format!(
                "fuse({hole}, move(cylinder({d}mm, {}mm, datum_z()), 0mm, 0mm, {from}mm))",
                deep[k] + 1.0
            );
        }
    }
    if slot > 0.0 {
        let turn = r.mm(0.0, 360.0);
        hole = format!(
            "fuse({hole}, rotate(slab(0mm, 20mm, -{0}mm, {0}mm, -1mm, 30mm), 0, 0, 1, {turn}deg))",
            slot / 2.0
        );
    }
    body += &format!(
        "    let hub = move(cut(cylinder(20mm, {}mm, datum_z()), {hole}), 0mm, 0mm, {}mm);\n",
        hub.1 - hub.0,
        hub.0
    );
    let kind = ["pivot(p, h)", "rail(p, h, 0mm, 1mm)"][(r.next() % 2) as usize];
    // (The locators name a length of their own: it decides nothing.)
    let said = r.mm(1.0, 30.0);
    body += &format!(
        "    let p = provide(base.pin, Fit {{ d: 8mm }}, move(cylinder(8mm, {said}mm, datum_z()), 0mm, 0mm, {0}mm));\n    let h = provide(hub.bore, Fit {{ d: 8.4mm }}, move(cylinder(8.4mm, {1}mm, datum_z()), 0mm, 0mm, {0}mm));\n    {kind};\n",
        hub.0,
        hub.1 - hub.0
    );
    body += &fixed;
    if !missing {
        body += &match over {
            Some(over) => format!(
                "    let cap = rotate(slab({}mm, 26mm, -12mm, 12mm, {cap}mm, {}mm), 0, 0, 1, {}deg);\n",
                10.0 - over,
                cap + thick,
                r.mm(0.0, 360.0)
            ),
            None => format!(
                "    let cap = cut(slab(-12mm, 30mm, -12mm, 12mm, {cap}mm, {}mm), cylinder(12mm, 90mm, datum_z()));\n",
                cap + thick
            ),
        };
        let (a, at) = if to_hub {
            ("hub", format!("9.5mm, 0mm, {}mm", hub.1))
        } else {
            ("base", format!("30mm, 0mm, {cap}mm"))
        };
        body += &glued(a, "cap", 9, &at);
        members += ", cap";
    }
    Drawn {
        src: machine(&body, &members),
        off,
        proven: if sure { proven } else { 0.0 },
        clear,
        caught,
        turned,
        stop: (!missing && !to_hub).then_some(gap),
    }
}

/// A carriage with a T-shaped tenon in a groove along x, open at both ends; the groove's two lips
/// in one part with the base or glued on, each in one or two lengths with a gap between them; a
/// stop across the way of the carriage, fixed to the base, to the carriage, or missing.
fn tenon_in_a_groove(r: &mut Random) -> Drawn {
    let len = r.mm(8.0, 40.0);
    let glue = r.one_in(2);
    let mut lips: Vec<(usize, f64, f64)> = Vec::new();
    for side in 0..2 {
        let first = r.mm(3.0, 60.0);
        lips.push((side, -60.0, first));
        if r.one_in(2) {
            let from = first + r.mm(2.0, 30.0);
            lips.push((side, from, from + r.mm(5.0, 40.0)));
        }
    }
    let mut along: Vec<(f64, f64)> = lips.iter().map(|&(_, a, b)| (a, b)).collect();
    along.sort_by(|p, q| p.0.total_cmp(&q.0));
    // The tenon's wings, all along the carriage or at one end of it: they alone are held.
    let wing = r.mm(2.0, len / 2.0);
    let wings = match r.next() % 4 {
        0 => (-wing, 0.0),
        1 => (-len, wing - len),
        _ => (-len, 0.0),
    };
    let off = leaves(wings, &along, 0.0);
    // Shown where both lips hold the carriage, and over a gap where enough of it is on either side.
    let both = |side: usize| {
        let own = lips.iter().filter(|l| l.0 == side).map(|l| (l.1, l.2));
        leaves(wings, &own.collect::<Vec<_>>(), len / 8.0)
    };
    let proven = both(0).min(both(1));
    let (thick, gap) = (r.mm(0.1, 3.0), r.mm(0.2, off + 5.0));
    let to_carriage = r.one_in(6);
    let missing = r.one_in(8);
    let mut body = String::new();
    let mut base = vec!["low".to_string()];
    let mut members = "base, car".to_string();
    let mut fixed = String::new();
    body += "    let low = cut(slab(-70mm, 150mm, -20mm, 20mm, 0mm, 12.2mm), slab(-71mm, 151mm, -10.2mm, 10.2mm, 5mm, 13mm));\n";
    for (k, &(side, a, b)) in lips.iter().enumerate() {
        let (y0, y1) = if side == 0 {
            (6.2, 20.0)
        } else {
            (-20.0, -6.2)
        };
        body += &format!("    let lip{k} = slab({a}mm, {b}mm, {y0}mm, {y1}mm, 12.2mm, 18mm);\n");
        if glue {
            let y = if side == 0 { 15 } else { -15 };
            fixed += &glued(
                "base",
                &format!("lip{k}"),
                k,
                &format!("{}mm, {y}mm, 12.2mm", a + 1.0),
            );
            members += &format!(", lip{k}");
        } else {
            base.push(format!("lip{k}"));
        }
    }
    body += &format!("    let base = {};\n", one_part(&base, r));
    body += &format!(
        "    let car = fuse(slab({}mm, {}mm, -10mm, 10mm, 5.2mm, 12mm), slab(-{len}mm, 0mm, -6mm, 6mm, 6mm, 30mm));\n",
        wings.0, wings.1
    );
    let said = r.mm(1.0, 90.0);
    body += &format!(
        "    rail(provide(base.way, Fit {{ d: 6mm }}, alongx(6mm, {said}mm, -{len}mm, 0mm, 8mm)), provide(car.body, Fit {{ d: 5.8mm }}, alongx(5.8mm, {len}mm, -{len}mm, 0mm, 8mm)), 0mm, 1mm);\n"
    );
    body += &fixed;
    if !missing {
        // (Above the lips, across the carriage's neck.)
        body += &format!(
            "    let stop = fuse(slab({gap}mm, {}mm, -25mm, 25mm, 20mm, 28mm), slab({gap}mm, {}mm, -25mm, -21mm, 0mm, 28mm));\n",
            gap + thick,
            gap + thick
        );
        let (a, at) = if to_carriage {
            ("car", "0mm, 0mm, 25mm".to_string())
        } else {
            ("base", format!("{gap}mm, -20mm, 5mm"))
        };
        body += &glued(a, "stop", 9, &at);
        members += ", stop";
    }
    Drawn {
        src: machine(&body, &members),
        off,
        proven,
        clear: f64::INFINITY,
        caught: true,
        turned: false,
        stop: (!missing && !to_carriage).then_some(gap),
    }
}

// Value: protects=the verdict on a slide-off follows from where the part meets its stop and where it
// leaves its pin / guide, on random machines: a thin stop at any place, a pin or groove in one or
// several glued parts with or without gaps, a pin with thinner pieces, a hub with a slot and
// counterbores, a tab the hub may pass by its play, locators of any length, a stop that moves along
// or is missing, either part on the ground; fails_when=a stop is counted past the guide's end (a false pass), a held part is called
// loose or a loose one undecided; why_new=issue #363 and guides made of several parts; seam=none;
// no_claim=a stop met within 0.1 mm of the guide's end (0.5 mm in a counterbore or at a tab), past
// the end of a groove, where only one of its lips holds the carriage, where only a pin little thicker
// than the slot is left in the hub, or at a tab it hardly fails to pass (undecided there)
#[test]
fn a_part_is_loose_exactly_when_it_leaves_its_guide_before_its_stop() {
    type Draw = fn(&mut Random) -> Drawn;
    let kinds: [(&str, usize, Draw); 2] =
        [("hub", 2, hub_on_a_pin), ("tenon", 0, tenon_in_a_groove)];
    let mut wrong = Vec::new();
    for (kind, axis, draw) in kinds {
        for seed in 0..cases() {
            let Drawn {
                src,
                off,
                proven,
                clear,
                caught,
                turned,
                stop,
            } = draw(&mut Random(seed * 7919 + axis as u64));
            let [on, back] = slides_off(&src, axis);
            let (ahead, why) = if turned { back } else { on };
            let right = match (ahead, stop) {
                (Pass, Some(s)) => s < off && caught,
                (Pass, None) => false,
                (Fail, Some(s)) => s > off - NEAR_MM,
                (Fail, None) => true,
                (Indeterminate, Some(s)) => s > proven - NEAR_MM && s < clear + NEAR_MM,
                (Indeterminate, None) => false,
            };
            if !right {
                wrong.push(format!(
                    "{kind} {seed}: off after {off:.2} (shown {proven:.2}, clear {clear:.2}), stop {stop:?} caught {caught}: {ahead:?}, {why}\n{src}"
                ));
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// A convex shape in plan view, and from where to where it stands.
#[derive(Clone)]
struct Slab {
    corners: Vec<[f64; 2]>,
    from: f64,
    to: f64,
}

/// A bar `wide` across from `a` to `b` mm along the direction `angle` (rad).
fn bar(a: f64, b: f64, wide: f64, angle: f64, (from, to): (f64, f64)) -> Slab {
    let (s, c) = angle.sin_cos();
    let h = wide / 2.0;
    let corner = |(x, y): (f64, f64)| [x * c - y * s, x * s + y * c];
    let corners = [(a, -h), (b, -h), (b, h), (a, h)].map(corner).to_vec();
    Slab { corners, from, to }
}

fn disc(r: f64, (from, to): (f64, f64)) -> Slab {
    let corner = |k: i32| {
        let (s, c) = (std::f64::consts::TAU * f64::from(k) / 64.0).sin_cos();
        [r * c, r * s]
    };
    let corners = (0..64).map(corner).collect();
    Slab { corners, from, to }
}

impl Slab {
    /// How deep (mm) the two lie in each other in plan view, this one turned by `by`; negative: how
    /// far they are apart at least.
    fn deep(&self, by: f64, other: &Slab) -> f64 {
        let (s, c) = by.sin_cos();
        let own: Vec<[f64; 2]> = (self.corners.iter())
            .map(|[x, y]| [x * c - y * s, x * s + y * c])
            .collect();
        let past = |a: &[[f64; 2]], b: &[[f64; 2]]| {
            let mut least = f64::INFINITY;
            for (k, p) in a.iter().enumerate() {
                let q = a[(k + 1) % a.len()];
                let len = (q[0] - p[0]).hypot(q[1] - p[1]);
                let n = [(q[1] - p[1]) / len, (p[0] - q[0]) / len];
                let far = |v: &[f64; 2]| -(n[0] * (v[0] - p[0]) + n[1] * (v[1] - p[1]));
                least = least.min(b.iter().map(far).fold(f64::NEG_INFINITY, f64::max));
            }
            least
        };
        past(&own, &other.corners).min(past(&other.corners, &own))
    }
}

/// The steps in which the drawing of a lever is turned (rad).
const HALF_DEGREE: f64 = std::f64::consts::PI / 360.0;
/// The play of the lever on its pin (mm, to one side).
const PLAY_MM: f64 = 0.2;

/// How far (mm) from the axis no part of the base may be beside a hub (bore Ø8.4) for it to be off the
/// end of its pin: as far as its wall is read.
const WALL_MM: f64 = 9.1;

/// A lever (a boss with up to three arms) on a pin, under up to four bars that reach in from a wall
/// all round, at different heights; some of them as far as the boss. Beside its arms there may be thin
/// posts. With a range or without; either part on the ground.
struct Lever {
    src: String,
    arms: Vec<Slab>,
    bars: Vec<Slab>,
    /// The turns it can make, in steps of [`HALF_DEGREE`].
    turns: std::ops::RangeInclusive<i64>,
    free: bool,
    off: f64,
    turned: bool,
}

fn lever_under_bars(r: &mut Random) -> Lever {
    let (foot, thick) = (r.mm(2.0, 4.0), r.mm(3.0, 7.0));
    let own = (foot, foot + thick);
    let boss = r.mm(6.5, 11.0);
    let mut arms = vec![disc(boss, own)];
    let mut hub = vec![format!("cylinder({}mm, {thick}mm, datum_z())", 2.0 * boss)];
    for _ in 0..r.next() % 4 {
        let (long, wide, at) = (r.mm(14.0, 30.0), r.mm(3.0, 9.0), r.mm(0.0, 360.0));
        arms.push(bar(0.0, long, wide, at.to_radians(), own));
        hub.push(format!(
            "rotate(slab(0mm, {long}mm, {}mm, {}mm, 0mm, {thick}mm), 0, 0, 1, {at}deg)",
            -wide / 2.0,
            wide / 2.0
        ));
    }
    let mut bars = Vec::new();
    let mut base = vec![
        "slab(-46mm, 46mm, -46mm, 46mm, -5mm, 0mm)".to_string(),
        "cut(move(cylinder(90mm, 41mm, datum_z()), 0mm, 0mm, -1mm), move(cylinder(70mm, 43mm, datum_z()), 0mm, 0mm, -2mm))".to_string(),
    ];
    let level = r.one_in(2).then(|| own.1 + r.mm(0.5, 6.0));
    for _ in 0..1 + r.next() % 4 {
        let from = level.unwrap_or(own.1 + r.mm(0.5, 8.0));
        let (inner, wide, tall) = (r.mm(5.0, 28.0), r.mm(3.0, 30.0), r.mm(0.5, 5.0));
        let at = r.mm(0.0, 360.0);
        let to = from + tall;
        bars.push(bar(inner, 36.0, wide, at.to_radians(), (from, to)));
        base.push(format!(
            "rotate(slab({inner}mm, 36mm, {}mm, {}mm, {from}mm, {to}mm), 0, 0, 1, {at}deg)",
            -wide / 2.0,
            wide / 2.0
        ));
    }
    for _ in 0..(r.next() % 6).saturating_sub(3) {
        let (inner, wide, at) = (r.mm(boss + 1.0, 28.0), r.mm(0.6, 3.0), r.mm(0.0, 360.0));
        let to = own.1 + r.mm(-1.0, 14.0);
        let post = bar(inner, inner + wide, wide, at.to_radians(), (-1.0, to));
        if arms.iter().all(|arm| arm.deep(0.0, &post) < -0.5) {
            bars.push(post);
            base.push(format!(
                "rotate(slab({inner}mm, {}mm, {}mm, {}mm, -1mm, {to}mm), 0, 0, 1, {at}deg)",
                inner + wide,
                -wide / 2.0,
                wide / 2.0
            ));
        }
    }
    let top = own.1 + r.mm(3.0, 16.0);
    base.push(format!(
        "move(cylinder(8mm, {}mm, datum_z()), 0mm, 0mm, -1mm)",
        top + 1.0
    ));
    // (The wall and the floor hold nothing: the floor is under it.)
    let turned = r.one_in(3);
    let free = r.one_in(2);
    let (kind, turns) = if free {
        ("pivot(p, h)".to_string(), 0..=719)
    } else {
        let (lo, hi) = (r.next() % 120, 1 + r.next() % 120);
        let turns = -(lo as i64) * 2..=(hi as i64) * 2;
        (format!("pivot(p, h, -{lo}deg, {hi}deg)"), turns)
    };
    let mut body = format!(
        "    let base = {};
",
        one_part(&base, r)
    );
    body += &format!(
        "    let hub = move(cut({}, move(cylinder(8.4mm, 30mm, datum_z()), 0mm, 0mm, -1mm)), 0mm, 0mm, {foot}mm);
",
        match &hub[..] {
            [one] => one.clone(),
            all => format!("fuse({})", all.join(", ")),
        }
    );
    body += &format!(
        "    let p = provide(base.pin, Fit {{ d: 8mm }}, move(cylinder(8mm, {thick}mm, datum_z()), 0mm, 0mm, {foot}mm));
    let h = provide(hub.bore, Fit {{ d: 8.4mm }}, move(cylinder(8.4mm, {thick}mm, datum_z()), 0mm, 0mm, {foot}mm));
    {kind};
"
    );
    Lever {
        src: machine(&body, ["base, hub", "hub, base"][usize::from(turned)]),
        arms,
        bars,
        turns,
        free,
        off: top - foot,
        turned,
    }
}

impl Lever {
    /// How deep (mm) the lever lies in a bar when it is turned so far and lifted by `s`.
    fn deep(&self, turn: i64, s: f64) -> f64 {
        let mut most = f64::NEG_INFINITY;
        for arm in &self.arms {
            for bar in &self.bars {
                if arm.from + s < bar.to && bar.from < arm.to + s {
                    most = most.max(arm.deep(turn as f64 * HALF_DEGREE, bar));
                }
            }
        }
        most
    }

    /// The heights at which something begins or ends, and one in every stretch between two of them.
    fn heights(&self) -> Vec<f64> {
        let own = &self.arms[0];
        let mut at: Vec<f64> = (self.bars.iter())
            .flat_map(|b| [b.from - own.to, b.to - own.from])
            .filter(|s| (0.0..self.off).contains(s))
            .chain([0.0, self.off])
            .collect();
        at.sort_by(f64::total_cmp);
        at.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect()
    }

    /// Whether every angle is shut at one height by more than `by` mm.
    fn walled(&self, by: f64) -> bool {
        (self.heights().iter()).any(|&s| self.turns.clone().all(|t| self.deep(t, s) > by))
    }

    /// Whether the lever gets off its pin, turned and lifted in any order, where it may lie up to
    /// `by` mm deep in a bar.
    fn gets_off(&self, by: f64) -> bool {
        let n = self.turns.clone().count();
        let first = *self.turns.start();
        let open = |k: usize, s: f64| self.deep(first + k as i64, s) < by;
        let mut here: Vec<bool> = (0..n).map(|k| k as i64 + first == 0).collect();
        for s in self.heights() {
            let mut next: Vec<bool> = (0..n).map(|k| here[k] && open(k, s)).collect();
            // It turns there as far as it can.
            for _ in 0..2 {
                for k in (0..2 * n).chain((0..2 * n).rev()) {
                    let beside = |k: usize| self.free || !k.is_multiple_of(n);
                    let k = k % n;
                    if next[k] {
                        let up = (k + 1) % n;
                        if beside(k + 1) && open(up, s) {
                            next[up] = true;
                        }
                        let down = (k + n - 1) % n;
                        if beside(k) && open(down, s) {
                            next[down] = true;
                        }
                    }
                }
            }
            here = next;
        }
        here.contains(&true)
    }

    /// The angles the lever can be turned to where it stands with `by` mm to spare.
    fn round(&self, by: f64) -> Vec<i64> {
        let there = |t: &i64| self.deep(*t, 0.0) < -by;
        let (first, last) = (*self.turns.start(), *self.turns.end());
        let mut out: Vec<i64> = (0..=last).take_while(there).collect();
        let back = if self.free { -last } else { first };
        out.extend((back..0).rev().take_while(there));
        out
    }

    /// Whether the angle `t` is one of `angles`, a full turn on or back for a lever that turns freely.
    fn among(&self, angles: &[i64], t: i64) -> bool {
        let same = |a: &i64| *a == t || (self.free && (*a - t) % 720 == 0);
        angles.iter().any(same)
    }

    /// How many steps next to each other the lever can be turned to where it stands and lifted
    /// straight off with `by` mm to spare.
    fn straight(&self, by: f64) -> usize {
        let (heights, round) = (self.heights(), self.round(by));
        let (mut most, mut run) = (0, 0);
        for t in self.turns.clone() {
            let clear = self.among(&round, t) && heights.iter().all(|&s| self.deep(t, s) < -by);
            run = if clear { run + 1 } else { 0 };
            most = most.max(run);
        }
        most
    }

    /// Whether a bar is beside the lever's bore where it leaves its pin: there it is not known to be
    /// off it ([`WALL_MM`]).
    fn beside_the_end(&self) -> bool {
        let own = &self.arms[0];
        let wall = disc(WALL_MM, (0.0, 0.0));
        let there = |b: &&Slab| own.from + self.off < b.to && b.from < own.to + self.off + 1.5;
        self.bars
            .iter()
            .filter(there)
            .any(|b| wall.deep(0.0, b) > 0.0)
    }
}

// Value: protects=a stop holds a part that turns only where it is in the way at every angle the part
// can turn to and wherever its play lets it be, judged against the drawing in plan view: random
// levers under bars at different heights, free and ranged; one that is loose names an angle at which the drawing shows it clear; fails_when=the drawn angle alone is judged
// (issue #374: held, a false pass), a bar that covers the whole range counts as none, or an angle is
// named at which the lever hits a bar; why_new=nothing turned the part before; seam=none;
// no_claim=undecided: a lever caught by less than its play and 0.3 mm, one that has to turn between two
// heights to get off or cannot turn to where it would, one that is free over less than two degrees, and
// one beside whose bore a bar is where it leaves its pin
#[test]
fn a_lever_is_held_exactly_when_it_is_at_every_angle() {
    let mut wrong = Vec::new();
    let mut counts = [0usize; 4];
    for seed in 0..cases() {
        let lever = lever_under_bars(&mut Random(seed * 6151 + 11));
        let [on, back] = slides_off(&lever.src, 2);
        let (up, why) = if lever.turned { back } else { on };
        let named = why.split("turned by ").nth(1).and_then(|w| {
            let turn: f64 = w.split("deg").next()?.parse().ok()?;
            Some((turn * 2.0).round() as i64)
        });
        let right = match up {
            // (Half a step of the drawing's turn is 0.13 mm at the end of the longest arm.)
            Pass => !lever.gets_off(-0.15),
            Fail => {
                let drawn = lever.heights().iter().all(|&s| lever.deep(0, s) < 0.0);
                let there = |t: i64| lever.heights().iter().all(|&s| lever.deep(t, s) < 0.15);
                match named {
                    Some(t) => there(t) && lever.among(&lever.round(-0.15), t),
                    None => drawn,
                }
            }
            Indeterminate => {
                !lever.walled(PLAY_MM + 0.3) && (lever.straight(0.3) <= 4 || lever.beside_the_end())
            }
        };
        counts[up as usize] += 1;
        if up == Indeterminate {
            let near = lever.walled(0.0);
            counts[3] += usize::from(near);
        }
        if !right {
            wrong.push(format!("{seed}: {up:?}, {why}\n{}", lever.src));
        }
    }
    println!("pass, fail, undecided (as listed in Status), of those shut at v=0: {counts:?}");
    assert!(
        wrong.is_empty(),
        "{} wrong\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// A T-tenon carriage (30 mm long) in a closed 100 mm channel of the base, its two lips glued on.
/// `LIPS` the end of the lips, `MARK` the guide's locator from the carriage's end, `EXTRA` more
/// lines, `HOLD` what the lips are fixed to.
const GLUED_LIPS: &str = r#"
    let base = cut(slab(-70mm, 70mm, -20mm, 20mm, 0mm, 12.2mm), slab(-50mm, END, -10.2mm, 10.2mm, 5mm, 13mm));
    let car = fuse(slab(-15mm, 15mm, -10mm, 10mm, 5.2mm, 12mm), slab(-15mm, 15mm, -6mm, 6mm, 6mm, 30mm));
    let north = slab(-70mm, LIPS, 6.2mm, 20mm, 12.2mm, 20mm);
    let south = slab(-70mm, LIPS, -20mm, -6.2mm, 12.2mm, 20mm);
    rail(provide(base.way, Fit { d: 6mm }, alongx(6mm, MARK, -15mm, 0mm, 8mm)),
         provide(car.body, Fit { d: 5.8mm }, alongx(5.8mm, 30mm, -15mm, 0mm, 8mm)), -30mm, 30mm);
"#;

/// [`GLUED_LIPS`] with the lips glued to the base and `extra` parts.
fn glued_lips(end: &str, lips: &str, mark: &str, extra: &str, members: &str) -> String {
    let body = GLUED_LIPS
        .replace("END", end)
        .replace("LIPS", lips)
        .replace("MARK", mark)
        + &glued("base", "north", 1, "-30mm, 15mm, 12.2mm")
        + &glued("base", "south", 2, "-30mm, -15mm, 12.2mm")
        + extra;
    machine(&body, &format!("base, car, north, south{members}"))
}

// Value: protects=a guide holds with all it is rigidly made of, whatever its locator's length, and
// with nothing else: held between the channel's ends; loose where an end is cut away, or where the
// only stop rides on the carriage; undecided where the lips end before the stop; fails_when=the
// guide is read on the part with the locator only (undecided or loose), or one of the four broken
// ones is reported held; why_new=a guide glued from three parts was never held; seam=none;
// no_claim=none
#[test]
fn a_guide_counts_whole_however_many_parts_it_is_made_of() {
    for mark in ["10mm", "30mm", "65mm"] {
        let [(ahead, why), (back, not)] = slides_off(&glued_lips("50mm", "70mm", mark, "", ""), 0);
        assert_eq!((ahead, back), (Pass, Pass), "locator {mark}: {why} / {not}");
    }
    let [(ahead, why), (back, _)] = slides_off(&glued_lips("71mm", "70mm", "30mm", "", ""), 0);
    assert_eq!((ahead, back), (Fail, Pass), "{why}");
    assert!(
        why.contains("nothing is in the way of part #1 (`car`) over"),
        "{why}"
    );
    // The carriage's tail leaves the lips after 25 mm, the channel's end is 35 mm away.
    let [(ahead, why), (back, _)] = slides_off(&glued_lips("50mm", "10mm", "30mm", "", ""), 0);
    assert_eq!((ahead, back), (Indeterminate, Pass), "{why}");
    // A stop that the carriage takes along.
    let stop = "    let stop = slab(40mm, 45mm, -6mm, 6mm, 20.5mm, 29mm);\n".to_string()
        + &glued("car", "stop", 9, "0mm, 0mm, 29mm");
    let [(ahead, why), _] = slides_off(&glued_lips("71mm", "70mm", "30mm", &stop, ", stop"), 0);
    assert_eq!(ahead, Fail, "{why}");
}

// Value: protects=a part that is off its pin before a stop that does not hold it is loose, whatever wall is near: a plate
// that a key still stands in, a ring in a housing whose lid it may pass; fails_when=a stop that comes after the end of the
// pin takes the certified way off it away (undecided); why_new=the stop came last, and the room was asked alone;
// seam=none; no_claim=a rail on a bar beside walls as near (cli_held_known's walls_beyond_its_bar)
#[test]
fn a_part_that_is_off_its_pin_before_its_stop_is_loose() {
    const UP: &str = "fn up(d: Length, x: Length, z0: Length, z1: Length) -> Solid { return move(cylinder(d, z1 - z0, datum_z()), x, 0mm, z0); }\n";
    let joint = |kind: &str, pin: &str, bore: &str, range: &str| {
        format!("    {kind}(provide(base.way, Fit {{ d: {pin} }}, up({pin}, 0mm, 2mm, 4mm)), provide(part.way, Fit {{ d: {bore} }}, up({bore}, 0mm, 2mm, 4mm)){range});\n")
    };
    let plate = |pin: &str| {
        "    let base = fuse(slab(-20mm, 40mm, -12mm, 12mm, -5mm, 0mm), up(12mm, 0mm, -1mm, PIN), slab(25mm, 31mm, -3mm, 3mm, -1mm, 20mm));
    let part = cut(slab(-15mm, 35mm, -10mm, 10mm, 1mm, 5mm), fuse(up(12.6mm, 0mm, 0mm, 6mm), slab(24.5mm, 31.5mm, -3.5mm, 3.5mm, 0mm, 6mm)));
    let lid = slab(20mm, 36mm, -8mm, 8mm, 20mm, 24mm);\n"
            .replace("PIN", pin)
            + &joint("rail", "12mm", "12.6mm", ", 0mm, 10mm")
            + &glued("base", "lid", 1, "28mm, 0mm, 20mm")
    };
    let ring = "    let base = fuse(slab(-20mm, 20mm, -20mm, 20mm, -5mm, 0mm), up(4.5mm, 0mm, -1mm, 9.8mm), cut(slab(-20mm, 20mm, -20mm, 20mm, -1mm, 14.85mm), up(17.5mm, 0mm, -2mm, 16mm)));
    let part = cut(up(15.7mm, 0mm, 0.5mm, 4.5mm), up(6.4mm, 0mm, 0mm, 5mm));
    let lid = cut(slab(-20mm, 20mm, -20mm, 20mm, 14.85mm, 18mm), move(up(16.5mm, -0.8mm, 14mm, 19mm), 0mm, 0.6mm, 0mm));\n"
            .to_string()
            + &joint("pivot", "4.5mm", "6.4mm", "")
            + &glued("base", "lid", 1, "17mm, 17mm, 14.85mm");
    for (body, right, says) in [
        (
            plate("15.5mm"),
            Fail,
            "is off part #0 (`base`) after 14.50mm",
        ),
        (plate("20mm"), Pass, "stopped by part #2"),
        (ring, Fail, "is off part #0 (`base`) after 9.30mm"),
    ] {
        let source =
            machine(&body, "base, part, lid").replacen("fn mark(", &format!("{UP}fn mark("), 1);
        let [(up, why), _] = slides_off(&source, 2);
        assert_eq!(up, right, "{why}");
        assert!(why.contains(says), "{why}");
    }
}

// Value: protects=what hangs on the guide by a joint that moves is no part of it; fails_when=the
// lips on a sliding gate hold the carriage (RETAINED: the gate slides off and the carriage lifts
// out); why_new=guides are read over rigid bodies; seam=none; no_claim=none
#[test]
fn lips_on_a_moving_gate_hold_nothing() {
    let body = GLUED_LIPS
        .replace("END", "50mm")
        .replace("LIPS", "70mm")
        .replace("MARK", "65mm")
        + &glued("north", "south", 1, "-60mm, 0mm, 21mm")
        + "    rail(provide(base.gate, Fit { d: 6mm }, alongx(6mm, 100mm, -70mm, 0mm, 40mm)),
         provide(north.gate, Fit { d: 6mm }, alongx(6mm, 100mm, -70mm, 0mm, 40mm)), 0mm, 200mm);\n";
    let src = machine(&body, "base, car, north, south");
    let [(ahead, why), (back, not)] = slides_off(&src, 0);
    assert_eq!(
        (ahead, back),
        (Indeterminate, Indeterminate),
        "{why} / {not}"
    );
}

// Value: protects=a pin and its hub are read over everything glued to them, as far as they go, and
// a stop past the pin's end is none; fails_when=the pin ends with the part that carries its
// locator (loose), or the pin is taken to reach the cap it ends below (a false pass);
// why_new=only a directly attached shaft counted; seam=none; no_claim=none
#[test]
fn a_pin_glued_on_holds_its_hub_until_it_ends() {
    let src = |tip: f64| {
        let body = format!(
            "    let base = fuse(slab(-20mm, 40mm, -20mm, 20mm, -5mm, 0mm), slab(30mm, 40mm, -20mm, 20mm, -1mm, 40mm), cylinder(8mm, 10mm, datum_z()));
    let hub = move(cut(cylinder(20mm, 6mm, datum_z()), move(cylinder(8.4mm, 8mm, datum_z()), 0mm, 0mm, -1mm)), 0mm, 0mm, 2mm);
    let tip = move(cylinder(8mm, {}mm, datum_z()), 0mm, 0mm, 10mm);
    let cap = cut(slab(-12mm, 30mm, -12mm, 12mm, 23mm, 23.2mm), cylinder(12mm, 90mm, datum_z()));
    pivot(provide(base.pin, Fit {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, 0mm, 2mm)),
          provide(hub.bore, Fit {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, 0mm, 2mm)));\n",
            tip - 10.0
        ) + &glued("base", "tip", 1, "0mm, 0mm, 9mm")
            + &glued("base", "cap", 2, "30mm, 0mm, 23mm");
        machine(&body, "base, hub, tip, cap")
    };
    // The hub's foot stands at 2 mm, its head at 8 mm, the cap at 23 mm: met after 15 mm.
    let [(up, why), (down, _)] = slides_off(&src(18.0), 2);
    assert_eq!((up, down), (Pass, Pass), "{why}");
    let [(up, why), (down, _)] = slides_off(&src(16.0), 2);
    assert_eq!((up, down), (Fail, Pass), "{why}");
    assert!(
        why.contains("part #1 (`hub`) is off part #0 (`base`) after 14.00mm"),
        "{why}"
    );
}

/// A hub on the upright Ø8 pin of a base with a post at x = 30..40: `pin` what stands on the floor,
/// `hub` the hub (z = 2..8 for most), `more` lines and the `members` they add.
fn hub_on(pin: &str, hub: &str, more: &str, members: &str) -> String {
    let body = format!(
        "    let base = fuse(slab(-20mm, 40mm, -20mm, 20mm, -5mm, 0mm), slab(30mm, 40mm, -20mm, 20mm, -1mm, 40mm), {pin});
    let hub = {hub};
    pivot(provide(base.pin, Fit {{ d: 8mm }}, up(8mm, 2mm, 8mm)), provide(hub.bore, Fit {{ d: 8.4mm }}, up(8.4mm, 2mm, 8mm)));\n{more}"
    );
    let up = "fn up(d: Length, z0: Length, z1: Length) -> Solid { return move(cylinder(d, z1 - z0, datum_z()), 0mm, 0mm, z0); }\n";
    up.to_string() + &machine(&body, &format!("base, hub{members}"))
}

/// The hub Ø20 of 6 mm with a Ø8.4 bore, and what else is cut from it.
fn bored(cut: &str) -> String {
    let bore = "up(8.4mm, 1mm, 9mm)";
    match cut {
        "" => format!("cut(up(20mm, 2mm, 8mm), {bore})"),
        _ => format!("cut(up(20mm, 2mm, 8mm), fuse({bore}, {cut}))"),
    }
}

/// A slot of the hub from the bore to the outside, 2.4 mm wide, halfway between 0 and 45 degrees.
const SLOT: &str = "rotate(slab(0mm, 20mm, -1.2mm, 1.2mm, 1mm, 9mm), 0, 0, 1, 22.5deg)";
/// A cap round the pin 15 mm above the hub, on the post.
const CAP: &str =
    "cut(slab(-12mm, 31mm, -12mm, 12mm, 23mm, 26mm), cylinder(12mm, 90mm, datum_z()))";

// Value: protects=a pin holds a hub only while it is thicker than every opening the hub's wall may
// have between the rays that measure it, made of one part or glued: with a slot no ray of a coarse
// ring meets, the hub leaves its Ø2 end sideways after 8 mm, under the cap it would meet after 15;
// fails_when=any pin material counts as a whole pin, or eight rays round the bore as a closed
// wall (RETAINED: a false pass), or the rule lets go a thick pin, or a thin one in a whole hub
#[test]
fn a_thin_pin_end_does_not_hold_a_slotted_hub() {
    let end = |d: f64| format!("up({d}mm, 9mm, 18mm)");
    let glued_on =
        format!("    let end = {};\n", end(2.0)) + &glued("base", "end", 1, "0mm, 0mm, 9.5mm");
    let one = |d: f64, cut: &str| {
        let pin = format!("up(8mm, -1mm, 10mm), {}, {CAP}", end(d));
        hub_on(&pin, &bored(cut), "", "")
    };
    let glued = |cut: &str| {
        let pin = format!("up(8mm, -1mm, 9mm), {CAP}");
        hub_on(&pin, &bored(cut), &glued_on, ", end")
    };
    for (what, src, right) in [
        ("one part", one(2.0, SLOT), Indeterminate),
        ("glued", glued(SLOT), Indeterminate),
        ("no slot", one(2.0, ""), Pass),
        ("glued, no slot", glued(""), Pass),
        ("a thick end", one(8.0, SLOT), Pass),
    ] {
        let [(up, why), (down, _)] = slides_off(&src, 2);
        assert_eq!((up, down), (right, Pass), "{what}: {why}\n{src}");
    }
}

// Value: protects=the measured length of a hub on its pin is a lower bound: a hub with a
// counterbore (or a bush in a wider housing) is on its pin until its foot leaves it, so a cap met
// before that stops it, and it is loose only where the cap comes later or is gone; fails_when=it is
// called loose where the wall next to the bore ends (after 13 mm)
#[test]
fn a_counterbored_hub_is_on_its_pin_until_its_foot_leaves_it() {
    let hub = bored("up(10.4mm, 1mm, 5mm)");
    let on = |pin: &str| slides_off(&hub_on(pin, &hub, "", ""), 2);
    let [(up, why), (down, _)] = on(&format!("up(8mm, -1mm, 18mm), {CAP}"));
    assert_eq!((up, down), (Pass, Pass), "{why}");
    for (pin, after) in [
        (format!("up(8mm, -1mm, 16.5mm), {CAP}"), "after 14.50mm"),
        ("up(8mm, -1mm, 18mm)".to_string(), "after 16.00mm"),
    ] {
        let [(up, why), (down, _)] = on(&pin);
        assert_eq!((up, down), (Fail, Pass), "{why}");
        assert!(why.contains(after), "{why}");
    }
    let bush = "    let bush = cut(up(16mm, 5mm, 8mm), up(8.4mm, 4mm, 9mm));\n".to_string()
        + &glued("hub", "bush", 1, "6mm, 0mm, 5mm");
    let housing = "cut(up(20mm, 2mm, 8mm), fuse(up(9.2mm, 1mm, 9mm), up(16mm, 5mm, 9mm)))";
    let pin = format!("up(8mm, -1mm, 18mm), {CAP}");
    let [(up, why), (down, _)] = slides_off(&hub_on(&pin, housing, &bush, ", bush"), 2);
    assert_eq!((up, down), (Pass, Pass), "{why}");
}

// Value: protects=a stop holds only if it is in the way wherever the play of the pin lets the hub be:
// a tab 1 mm over its rim does not hold a hub that only a wide counterbore or a thin pin end is left
// to guide, one 5 mm over it does, and so does the 1 mm one while the hub is in its fit;
// fails_when=only the hub in the middle of its pin is tried (RETAINED: a false pass), or any
// loose fit is refused
#[test]
fn a_stop_counts_only_if_the_play_does_not_lead_past_it() {
    let tab = |x: f64| format!("slab({x}mm, 31mm, -3mm, 3mm, 23mm, 26mm)");
    let (thin, thick) = (
        "up(8mm, -1mm, 10mm), up(3mm, 9mm, 19mm)",
        "up(8mm, -1mm, 19mm)",
    );
    let wide = "up(13mm, 1mm, 5mm)";
    for (what, pin, cut, x, right) in [
        ("counterbore", thick, wide, 9.0, Indeterminate),
        ("counterbore, long tab", thick, wide, 5.0, Pass),
        ("thin end", thin, "", 9.0, Indeterminate),
        ("in its fit", thick, "", 9.0, Pass),
    ] {
        let src = hub_on(&format!("{pin}, {}", tab(x)), &bored(cut), "", "");
        let [(up, why), (down, _)] = slides_off(&src, 2);
        assert_eq!((up, down), (right, Pass), "{what}: {why}\n{src}");
    }
}

// Value: protects=pins that are no full cylinder still hold their hub: slit for a snap fit, slit and
// hollow, a tube, flat on one side, half, of two crossed ribs; and a slit pin without its lips does
// not; fails_when=a pin counts only where a full ring of rays is in it
#[test]
fn a_slit_a_hollow_and_a_flat_pin_hold_their_hub() {
    let head = "up(9.6mm, 12mm, 14mm)";
    let shank = "up(8mm, -1mm, 12mm)";
    let slit = "slab(-10mm, 10mm, -1mm, 1mm, 1mm, 20mm)";
    let ribs = "slab(-3.9mm, 3.9mm, -0.8mm, 0.8mm, -1mm, 12mm), slab(-0.8mm, 0.8mm, -3.9mm, 3.9mm, -1mm, 12mm)";
    for (what, pin, right) in [
        ("slit", format!("cut(fuse({shank}, {head}), {slit})"), Pass),
        (
            "slit twice and hollow",
            format!("cut(fuse({shank}, {head}), fuse({slit}, up(5mm, 0.5mm, 20mm), slab(-1mm, 1mm, -10mm, 10mm, 1mm, 20mm)))"),
            Pass,
        ),
        ("tube", format!("cut(fuse({shank}, {head}), up(6.4mm, 0mm, 20mm))"), Pass),
        (
            "flat",
            format!("cut({shank}, slab(3mm, 10mm, -10mm, 10mm, 0mm, 20mm)), {head}"),
            Pass,
        ),
        (
            "half",
            format!("cut({shank}, slab(0.2mm, 10mm, -10mm, 10mm, 0mm, 20mm)), {head}"),
            Pass,
        ),
        ("ribs", format!("{ribs}, {head}"), Pass),
        ("no lips", format!("cut({shank}, {slit})"), Fail),
    ] {
        let src = hub_on(&pin, &bored(""), "", "");
        let [(up, why), (down, _)] = slides_off(&src, 2);
        assert_eq!((up, down), (right, Pass), "{what}: {why}\n{src}");
    }
}

/// A Ø7 pin of 16 mm in a bore of the base, its Ø20 flange `flange` mm thick on the base's face, under
/// a cap `cap` mm thick with a hole of Ø`hole`, `gap` mm above the flange.
fn flange_under_a_cap(flange: f64, cap: f64, hole: f64, gap: f64) -> String {
    let under = 16.0 + flange + gap;
    let body = format!(
        "    let post = slab(24mm, 30mm, -15mm, 15mm, 0mm, {under}mm);
    let bore = cylinder(7.8mm, 16mm, datum_z());
    let base = cut(fuse(slab(-10mm, 30mm, -15mm, 15mm, 0mm, 16mm), post), bore);
    let pin = cylinder(7mm, 16mm, datum_z());
    let rotor = fuse(pin, move(cylinder(20mm, {flange}mm, datum_z()), 0mm, 0mm, 16mm));
    let cap = cut(slab(-10mm, 30mm, -15mm, 15mm, {under}mm, {}mm), cylinder({hole}mm, 90mm, datum_z()));
    pivot(provide(rotor.pin, Fit {{ d: 7mm }}, pin), provide(base.bore, Fit {{ d: 7.8mm }}, bore));\n",
        under + cap
    ) + &glued("base", "cap", 1, &format!("27mm, 0mm, {under}mm"));
    machine(&body, "base, rotor, cap")
}

// Value: protects=a thin cap is found wherever the flange meets it: within the first 0.05 mm, and
// where the motion check first sees them touch only after they shared most (at 12.51 of
// 12.32..12.52 mm); a cap the flange fits through stops nothing; fails_when=the way is certified
// from 0.05 mm on (loose), or the overlap is looked for only farther on (undecided)
#[test]
fn a_thin_cap_is_found_at_the_start_and_before_the_first_touch() {
    for (flange, cap, hole, gap) in [
        (0.02, 0.02, 12.0, 0.005),
        (0.015, 0.015, 12.0, 0.01),
        (0.1, 0.1, 18.0, 12.32),
        (0.02, 0.02, 18.2, 0.236),
    ] {
        let [(up, why), _] = slides_off(&flange_under_a_cap(flange, cap, hole, gap), 2);
        assert_eq!(up, Pass, "{flange} {cap} {gap}: {why}");
        let [(up, why), _] = slides_off(&flange_under_a_cap(flange, cap, 21.0, gap), 2);
        assert_eq!(up, Fail, "{flange} {cap} {gap}: {why}");
    }
}

// Value: protects=a carriage on two round rods (`slide`) whose bores are wider at the foot is on them
// until its foot leaves them: held under a roof met after 16 mm, loose under one after 19;
// fails_when=a `slide` is read by another rule than a `pivot` (loose after 14 mm); why_new=the
// measured length was taken for the whole one; seam=none; no_claim=none
#[test]
fn a_carriage_on_two_rods_is_read_like_a_hub() {
    let at = |d: f64, x: f64, z0: f64, z1: f64| {
        format!(
            "move(cylinder({d}mm, {}mm, datum_z()), {x}mm, 0mm, {z0}mm)",
            z1 - z0
        )
    };
    // (A roof over one rod only holds, too: the other rod does not let the carriage turn.)
    for (roof, left, right) in [(26.0, -12.0, Pass), (26.0, 42.0, Pass), (29.0, -12.0, Fail)] {
        let both = |d: f64, z0: f64, z1: f64| [0.0, 40.0].map(|x| at(d, x, z0, z1)).join(", ");
        let mut body = format!(
            "    let base = fuse(slab(-20mm, 80mm, -20mm, 20mm, -5mm, 0mm), slab(70mm, 80mm, -20mm, 20mm, -1mm, 50mm), {});
    let car = cut(slab(-12mm, 52mm, -12mm, 12mm, 2mm, 10mm), fuse({}, {}));
    let roof = slab({left}mm, 72mm, -12mm, 12mm, {roof}mm, 32mm);\n",
            both(8.0, -1.0, 20.0),
            both(8.4, 1.0, 11.0),
            both(11.0, 1.0, 6.0)
        );
        for (name, x) in [("a", 0.0), ("b", 40.0)] {
            body += &format!(
                "    slide(provide(base.{name}, Fit {{ d: 8mm }}, {}), provide(car.{name}, Fit {{ d: 8.4mm }}, {}), 0mm, 1mm);\n",
                at(8.0, x, 2.0, 10.0),
                at(8.4, x, 2.0, 10.0)
            );
        }
        body += &glued("base", "roof", 1, &format!("71mm, 0mm, {roof}mm"));
        let [(up, why), (down, _)] = slides_off(&machine(&body, "base, car, roof"), 2);
        assert_eq!(
            (up, down),
            (right, Pass),
            "a roof at {roof} from {left}: {why}"
        );
    }
}

/// [`hub_on`] with a lever: a boss of Ø20 with an arm 8 mm wide and 25 mm long along +x. `turned`
/// from there (degrees) it is drawn, `range` the pivot's.
fn lever_on(pin: &str, turned: f64, range: &str) -> String {
    let arm = format!("rotate(slab(0mm, 25mm, -4mm, 4mm, 2mm, 8mm), 0, 0, 1, {turned}deg)");
    let hub = format!("cut(fuse(up(20mm, 2mm, 8mm), {arm}), up(8.4mm, 1mm, 9mm))");
    let src = hub_on(&format!("up(8mm, -1mm, 18mm), {pin}"), &hub, "", "");
    src.replace(
        "up(8.4mm, 2mm, 8mm)));",
        &format!("up(8.4mm, 2mm, 8mm)){range});"),
    )
}

// Value: protects=issue #374: a tab over a lever holds it only if it covers every angle the lever can
// turn to; a loose one is named with an angle at which it comes off; a boss under the same tab, a
// cover all round and a tab over the whole range hold; a range that the lever cannot leave without
// running into a post must be written down; fails_when=the drawn angle alone is judged (a false
// pass), or an ordinary stop of a lever is refused; why_new=the issue; seam=none; no_claim=none
#[test]
fn a_tab_holds_a_lever_only_over_all_its_turn() {
    let tab =
        |from: f64, half: f64| format!("slab({from}mm, 31mm, -{half}mm, {half}mm, 12mm, 15mm)");
    let (narrow, wide, boss) = (tab(18.0, 5.0), tab(18.0, 15.0), tab(9.0, 5.0));
    let cover = "cut(slab(-20mm, 31mm, -20mm, 20mm, 12mm, 15mm), up(16mm, 0mm, 20mm))";
    let posts = format!(
        "{narrow}, slab(14mm, 31mm, 5mm, 9mm, -1mm, 20mm), slab(14mm, 31mm, -9mm, -5mm, -1mm, 20mm)"
    );
    for (what, stop, turned, range, right, says) in [
        (
            "free",
            &narrow[..],
            0.0,
            "",
            Fail,
            "with its `pivot` turned by ",
        ),
        (
            "drawn clear of it",
            &narrow,
            45.0,
            "",
            Fail,
            "after 16.00mm",
        ),
        (
            "a range past it",
            &narrow,
            0.0,
            ", -60deg, 10deg",
            Fail,
            "with its `pivot` turned by -",
        ),
        (
            "a range under it",
            &wide,
            0.0,
            ", -20deg, 20deg",
            Pass,
            "part #0",
        ),
        ("a boss under it", &boss, 0.0, "", Pass, "part #0"),
        ("a cover", cover, 0.0, "", Pass, "part #0"),
        (
            "posts",
            &posts,
            0.0,
            "",
            Indeterminate,
            "so give the `pivot` the range it has",
        ),
        (
            "posts and a range",
            &posts,
            0.0,
            ", -4deg, 4deg",
            Pass,
            "part #0",
        ),
    ] {
        let src = lever_on(stop, turned, range);
        let [(up, why), (down, _)] = slides_off(&src, 2);
        assert_eq!((up, down), (right, Pass), "{what}: {why}\n{src}");
        assert!(why.contains(says), "{what}: {why}");
    }
}

// Value: protects=a stop of the same outline as the hub under it, or of the same on one side, is one: a
// washer as wide as the hub and its bore, with the outside or the bore alone, half of such a ring, a
// square plate over a square hub; fails_when=a stop is only looked for where the edge of one body lies
// in the other (undecided); why_new=no stop had the outline of its hub; seam=none; no_claim=none
#[test]
fn a_stop_of_the_same_outline_holds() {
    let bored = |solid: &str, d: f64| format!("cut({solid}, up({d}mm, 1mm, 30mm))");
    let ring = |d: f64, bore: f64| bored(&format!("up({d}mm, 10mm, 20mm)"), bore);
    let square = |z0: f64, z1: f64| {
        bored(
            &format!("slab(-10mm, 10mm, -10mm, 10mm, {z0}mm, {z1}mm)"),
            8.4,
        )
    };
    let round = bored("up(20mm, 2mm, 8mm)", 8.4);
    let half = format!(
        "intersect({}, slab(-20mm, 20mm, -20mm, 0mm, 0mm, 30mm))",
        ring(20.0, 8.4)
    );
    for (what, hub, stop, range) in [
        ("the same ring", &round, ring(20.0, 8.4), ""),
        ("the same outside", &round, ring(20.0, 12.0), ""),
        ("the same bore", &round, ring(26.0, 8.4), ""),
        ("half of the ring", &round, half, ""),
        (
            "a square on a square",
            &square(2.0, 8.0),
            square(10.0, 20.0),
            "",
        ),
        (
            "a square that turns a little",
            &square(2.0, 8.0),
            square(10.0, 20.0),
            ", -30deg, 30deg",
        ),
    ] {
        // (Off its pin after 11 mm; the bridge to the post is met after 11.5.)
        let pin = format!("up(8mm, -1mm, 13mm), {stop}, slab(8mm, 31mm, -3mm, 0mm, 19.5mm, 23mm)");
        let src = hub_on(&pin, hub, "", "").replace(
            "up(8.4mm, 2mm, 8mm)));",
            &format!("up(8.4mm, 2mm, 8mm)){range});"),
        );
        let [(up, why), (down, _)] = slides_off(&src, 2);
        assert_eq!((up, down), (Pass, Pass), "{what}: {why}\n{src}");
    }
}

// Value: protects=an angle at which a lever would come off is named only where the lever can be turned
// to it: not behind two posts 1.5 mm thick that a long arm passes within one coarse step; and it lies in
// the range of the `pivot`; fails_when=the way round is looked at in steps longer than a post (E0366 for
// a lever that is held), or an angle is written the shorter way round out of its range; why_new=no
// post was thinner than a step; seam=none; no_claim=none
#[test]
fn the_angle_a_lever_comes_off_at_is_one_it_can_turn_to() {
    let tab = "slab(18mm, 31mm, -5mm, 5mm, 12mm, 15mm)";
    let bridge =
        "slab(18mm, 115mm, -3mm, 3mm, 14.5mm, 20mm), slab(-20mm, 120mm, -20mm, 20mm, -5mm, 0mm)";
    let posts = [2.6177, -2.6177]
        .map(|y| format!("move(cylinder(1.5mm, 25mm, datum_z()), 99.96573mm, {y}mm, -4mm)"))
        .join(", ");
    let long = |more: &str| {
        let arm = "slab(0mm, 25mm, -4mm, 4mm, 2mm, 8mm)";
        let post = "slab(30mm, 40mm, -20mm, 20mm, -1mm, 40mm)";
        lever_on(&format!("{tab}, {bridge}{more}"), 0.0, "")
            .replace(arm, "slab(0mm, 105mm, -1mm, 1mm, 2mm, 8mm)")
            .replace(post, "slab(110mm, 120mm, -20mm, 20mm, -1mm, 20mm)")
    };
    let [(up, why), _] = slides_off(&long(&format!(", {posts}")), 2);
    assert_eq!(up, Indeterminate, "{why}");
    assert!(
        why.contains("so give the `pivot` the range it has"),
        "{why}"
    );
    let [(up, why), _] = slides_off(&long(""), 2);
    assert_eq!(up, Fail, "{why}");
    let [(up, why), _] = slides_off(&lever_on(tab, 0.0, ", 0deg, 330deg"), 2);
    let turn = why
        .split("turned by ")
        .nth(1)
        .and_then(|w| w.split("deg").next());
    let turn: f64 = turn.and_then(|t| t.parse().ok()).expect(&why);
    assert!(up == Fail && (20.0..=330.0).contains(&turn), "{why}");
}

// Value: protects=a stop that reaches less far over a hub than the play of an ordinary fit lets the
// hub move holds nothing (0.16 mm over a Ø40 rim, 0.2 mm play), one that reaches farther does;
// fails_when=play below 0.5 mm is not looked at (a false pass), or a stop needs more than the play;
// why_new=only loose fits were judged; seam=none; no_claim=none
#[test]
fn a_stop_that_reaches_less_far_than_the_play_holds_nothing() {
    let hub = "cut(up(40mm, 2mm, 8mm), up(8.4mm, 1mm, 9mm))";
    for (inner, right) in [(19.84, Indeterminate), (19.7, Pass)] {
        let pin = format!("up(8mm, -1mm, 18mm), slab({inner}mm, 31mm, -5mm, 5mm, 10mm, 17mm)");
        let [(up, why), (down, _)] = slides_off(&hub_on(&pin, hub, "", ""), 2);
        assert_eq!((up, down), (right, Pass), "{inner}: {why}");
    }
}

// Value: protects=the first thing in the way of a hub is not the end of the question: past a tab that it
// can get by it is held by a cap farther on, and only by that; fails_when=the first stop decides
// (undecided under the cap), or a stop that is passed holds (a false pass without the cap);
// why_new=the first hit ended the search; seam=none; no_claim=none
#[test]
fn a_stop_behind_one_that_is_passed_holds() {
    let pin = "up(8mm, -1mm, 10mm), up(3mm, 9mm, 24mm), slab(9mm, 31mm, -3mm, 3mm, 23mm, 24mm)";
    let cap = "cut(slab(-12mm, 31mm, -12mm, 12mm, 27mm, 30mm), up(12mm, 20mm, 90mm))";
    for (pin, right) in [
        (format!("{pin}, {cap}"), Pass),
        (pin.to_string(), Indeterminate),
    ] {
        let [(up, why), (down, _)] = slides_off(&hub_on(&pin, &bored(""), "", ""), 2);
        assert_eq!((up, down), (right, Pass), "{why}");
    }
}

// Value: protects=a slotted spring pin (a tube with a slit, whichever way that points) holds its hub as
// a whole one does, under a cap, and lets it go where nothing is above it; but not in a hub whose
// wall is a post narrower than the slit; fails_when=a pin counts only as thick as a full ring of rays
// shows (undecided both ways), or a slit is no way out for a narrow wall (a false pass);
// why_new=rays fell into the slit; seam=none; no_claim=none
#[test]
fn a_slotted_spring_pin_holds_like_a_whole_one() {
    for turn in [0.0, 10.0, 22.5] {
        let slit = format!("rotate(slab(0mm, 10mm, -0.5mm, 0.5mm, 0mm, 20mm), 0, 0, 1, {turn}deg)");
        let pin = format!("cut(up(8mm, -1mm, 18mm), fuse(up(6.4mm, 0mm, 20mm), {slit}))");
        for (pin, right) in [(format!("{pin}, {CAP}"), Pass), (pin, Fail)] {
            let [(up, why), (down, _)] = slides_off(&hub_on(&pin, &bored(""), "", ""), 2);
            assert_eq!((up, down), (right, Pass), "{turn}: {why}");
        }
    }
}

/// The rocker of a parallel crank (arms of 20 mm, the crank from -20 to 20 degrees) under a plate
/// from `left` to 75 mm: the rocker turns on its pin at x = 60 as the crank does, its own `pivot`
/// has no range.
fn rocker_under_a_plate(left: f64) -> String {
    let pin = |x: f64, y: f64, z0: f64, z1: f64, d: f64| {
        format!(
            "move(cylinder({d}mm, {}mm, datum_z()), {x}mm, {y}mm, {z0}mm)",
            z1 - z0
        )
    };
    let arm = |x: f64| {
        format!(
            "fuse(cut(fuse({}, slab({}mm, {}mm, 0mm, 24mm, 0.5mm, 4.5mm)), {}), {})",
            pin(x, 0.0, 0.5, 4.5, 14.0),
            x - 4.0,
            x + 4.0,
            pin(x, 0.0, 0.0, 5.0, 6.4),
            pin(x, 20.0, 4.0, 9.0, 4.0)
        )
    };
    let joint = |a: &str, pa: String, b: &str, pb: String, more: &str| {
        format!(
            "    pivot(provide({a}, Fit {{ d: 6mm }}, {pa}), provide({b}, Fit {{ d: 6.4mm }}, {pb}){more});\n"
        )
    };
    let mut body = format!(
        "    let plate = fuse(slab({left}mm, 80mm, 8mm, 13mm, 5.5mm, 7.5mm), slab(75mm, 80mm, 8mm, 13mm, -1mm, 7.5mm));
    let base = fuse(slab(-20mm, 80mm, -20mm, 40mm, -5mm, 0mm), {}, {}, plate);
    let rocker = {};
    let crank = {};
    let link = cut(slab(-5mm, 65mm, 16mm, 24mm, 5mm, 8mm), fuse({}, {}));\n",
        pin(0.0, 0.0, -1.0, 14.0, 6.0),
        pin(60.0, 0.0, -1.0, 14.0, 6.0),
        arm(60.0),
        arm(0.0),
        pin(0.0, 20.0, 4.0, 9.0, 4.4),
        pin(60.0, 20.0, 4.0, 9.0, 4.4)
    );
    let low = |x: f64, d: f64| pin(x, 0.0, 0.5, 4.5, d);
    let high = |x: f64, d: f64| pin(x, 20.0, 5.0, 8.0, d);
    body += &joint(
        "base.a",
        low(0.0, 6.0),
        "crank.a",
        low(0.0, 6.4),
        ", -20deg, 20deg",
    );
    body += &joint("base.b", low(60.0, 6.0), "rocker.b", low(60.0, 6.4), "");
    let small = |s: String| {
        s.replace("d: 6mm", "d: 4mm")
            .replace("d: 6.4mm", "d: 4.4mm")
    };
    body += &small(joint(
        "crank.c",
        high(0.0, 4.0),
        "link.c",
        high(0.0, 4.4),
        "",
    ));
    body += &small(joint(
        "rocker.d",
        high(60.0, 4.0),
        "link.d",
        high(60.0, 4.4),
        "",
    ));
    machine(&body, "base, rocker, crank, link")
}

// Value: protects=a link in a loop turns only as far as the drives of the loop take it: a rocker
// without a range of its own is held by a plate over the 40 degrees its crank gives it, and is loose
// where the plate ends before; fails_when=it is taken to turn to any angle (loose under the plate), or
// to stand still (held by the short one: a false pass); why_new=nothing turned a part before;
// seam=none; no_claim=none
#[test]
fn a_rocker_is_held_over_the_angles_its_crank_gives_it() {
    let [(up, why), (down, not)] = slides_off(&rocker_under_a_plate(48.0), 2);
    assert_eq!((up, down), (Pass, Pass), "{why} / {not}");
    let [(up, why), (down, _)] = slides_off(&rocker_under_a_plate(62.0), 2);
    assert_eq!((up, down), (Fail, Pass), "{why}");
    let turn = why
        .split("turned by ")
        .nth(1)
        .and_then(|w| w.split("deg").next());
    let turn: f64 = turn.and_then(|t| t.parse().ok()).expect(&why);
    assert!((5.0..=20.1).contains(&turn), "{why}");
}

/// What keeps the pinion of [`pinion_under_a_tab`] in its rack: a collar on the post, 0.1 mm below it.
const COLLAR: &str =
    ", move(rotate(cylinder(5mm, 6.4mm, datum_z()), 1, 0, 0, -90deg), 2.75mm, 3.5mm, 0mm)";

/// A pinion (module 0.5, 12 teeth) on the post of a carriage that travels `turns` turns of it along a
/// straight rack, with 0.1 mm of play in a groove; an arm on top of the pinion lies under a tab of the carriage beside the post. With
/// `cover` nothing guides the carriage, and the arm swings a rocker by 20 degrees to and fro, through a link: on a second post, 30 mm
/// beside, under a plate that reaches `cover` mm past the middle of the rocker's arm.
fn pinion_under_a_tab(turns: f64, cover: Option<f64>) -> String {
    let on = |solid: &str| format!("on_path({solid}, path, home)");
    let up = |d: f64, x: f64, y0: f64, y1: f64| {
        format!(
            "move(rotate(cylinder({d}mm, {}mm, datum_z()), 1, 0, 0, -90deg), {x}mm, {y0}mm, 0mm)",
            y1 - y0
        )
    };
    let gear = "rotate(rotate(spur_gear(0.5mm, 12, 20deg, 4mm), 0, 0, 1, 15deg), 1, 0, 0, -90deg)";
    // (The groove holds the foot of the carriage up and down, its back and the wall of the rack to the sides.)
    let floor =
        "sweep(polygon_profile([(-15mm, -8mm), (15mm, -8mm), (15mm, 0mm), (-15mm, 0mm)]), path)";
    let groove = "sweep(polygon_profile([(-12mm, -1mm), (-8.3mm, -1mm), (-8.3mm, 0.9mm), (-10.1mm, 0.9mm), (-10.1mm, 4.1mm), \
         (-8.3mm, 4.1mm), (-8.3mm, 6mm), (-12mm, 6mm)]), path)";
    let (floor, foot) = match cover {
        None => (
            format!("fuse({floor}, {groove})"),
            "slab(-10mm, 6.25mm, 1mm, 4mm, -8mm, 8mm)",
        ),
        Some(_) => (floor.to_string(), "slab(-8mm, 3mm, 1mm, 4mm, -8mm, 8mm)"),
    };
    let mut body = vec![
        "let path = point_path([(0mm, 0mm, 0mm), (80mm, 0mm, 0mm), (160mm, 0mm, 0mm)], (0, 0, 1));
    let home = 20.70796mm;".to_string(),
        format!("let floor = {floor};"),
        "let rack = rack_along(path, 0.5mm, 20deg, 6mm, (5.85mm, 12mm), (-1, 0), 5mm, 155mm);".to_string(),
        // (Walls near both ends of its way: the carriage's own claims are quick then.)
        format!(
            "let end = slab(-14mm, 5mm, -1mm, 6mm, -1mm, 1mm);
    let track = fuse(floor, sweep(polygon_profile([(6.35mm, -1mm), (12mm, -1mm), (12mm, 15mm), (6.35mm, 15mm)]), path), rack, on_path(end, path, home - 10.5mm), on_path(end, path, home + {}mm));",
            turns * 3.0 * std::f64::consts::TAU + 10.5
        ),
        format!(
            "let post = fuse({foot}, {}{COLLAR});",
            up(3.0, 2.75, 3.0, 24.0)
        ),
        "let tab = fuse(slab(-8mm, -5mm, 1mm, 22mm, -8mm, 8mm), slab(-6mm, 4mm, 19mm, 22mm, 4.5mm, 8mm));".to_string(),
        match cover {
            None => format!("let car = {};", on("fuse(post, tab)")),
            Some(cover) => format!(
                "let side = fuse(slab(-60mm, 0mm, 1mm, 4mm, -8mm, 8mm), {}, slab(-60mm, -55mm, 1mm, 18mm, -8mm, 9mm), slab(-60mm, {}mm, 15.5mm, 17mm, 6.5mm, 9mm));
    let car = {};",
                up(3.0, -30.0, 3.0, 24.0),
                cover - 30.0,
                on("fuse(post, side)")
            ),
        },
        format!(
            "let wheel = cut(fuse(move({gear}, 2.75mm, 10mm, 0mm), slab(1.75mm, 3.75mm, 15.5mm, 18mm, 0mm, 7mm), {}, move({}, 0mm, 0mm, 4.5mm)), {});
    let pinion = {};",
            up(5.0, 2.75, 13.5, 18.0),
            up(2.0, 2.75, 17.0, if cover.is_some() { 22.0 } else { 18.0 }),
            up(3.6, 2.75, 9.0, 19.0),
            on("wheel")
        ),
        format!(
            "let here = {};
    rail_along(track, provide(car.rail, Fit {{ d: 4mm }}, here), path, home, home + {}mm);",
            on("cylinder(0.1mm, 0.1mm, datum_z())"),
            turns * 3.0 * std::f64::consts::TAU
        ),
        format!(
            "pivot(provide(car.post, Fit {{ d: 3mm }}, {}), provide(pinion.bore, Fit {{ d: 3.6mm }}, {}));
    rack_drive(rack, pinion);",
            on(&up(3.0, 2.75, 10.0, 14.0)),
            on(&up(3.6, 2.75, 10.0, 14.0))
        ),
    ];
    if cover.is_some() {
        let at = |d: f64, x: f64, y0: f64, y1: f64, z: f64| {
            format!("move({}, 0mm, 0mm, {z}mm)", up(d, x, y0, y1))
        };
        let (across, along) = (32.75_f64, 7.5_f64);
        body.push(format!(
            "let rocker = {};
    let link = {};",
            on(&format!(
                "cut(fuse({}, slab(-33mm, -27mm, 10mm, 14mm, 0mm, 14mm), {}), {})",
                up(12.0, -30.0, 10.0, 14.0),
                at(2.0, -30.0, 13.0, 22.0, 12.0),
                up(3.6, -30.0, 9.0, 15.0)
            )),
            on(&format!(
                "cut(move(rotate(slab(-2.5mm, {}mm, 18.5mm, 21mm, -2.5mm, 2.5mm), 0, 1, 0, {}rad), 2.75mm, 0mm, 4.5mm), fuse({}, {}))",
                across.hypot(along) + 2.5,
                std::f64::consts::PI + along.atan2(across),
                at(2.4, 2.75, 18.0, 22.0, 4.5),
                at(2.4, -30.0, 18.0, 22.0, 12.0)
            ))
        ));
        let mut joint = |a: &str, b: &str, pin: (f64, f64, f64, f64, f64), wide: f64| {
            let (d, x, y0, y1, z) = pin;
            body.push(format!(
                "pivot(provide({a}, Fit {{ d: {d}mm }}, {}), provide({b}, Fit {{ d: {wide}mm }}, {}));",
                on(&at(d, x, y0, y1, z)),
                on(&at(wide, x, y0, y1, z))
            ));
        };
        joint(
            "car.side",
            "rocker.bore",
            (3.0, -30.0, 10.0, 14.0, 0.0),
            3.6,
        );
        joint("pinion.pin", "link.a", (2.0, 2.75, 18.5, 21.0, 4.5), 2.4);
        joint("rocker.pin", "link.b", (2.0, -30.0, 18.5, 21.0, 12.0), 2.4);
    }
    let members = match cover {
        None => "track, car, pinion",
        Some(_) => "track, car, pinion, rocker, link",
    };
    machine(&format!("    {}\n", body.join("\n    ")), members)
}

// Value: protects=the turn of a pinion is all that its carriage rolls it: under a tab over a sixteenth
// of a turn it is held where the carriage hardly moves, and loose where it travels six turns to the
// place where the pinion stands as it is drawn; fails_when=a turn is read back modulo one turn (a false
// pass), or a pinion on a rack is taken to turn to any angle; why_new=no pinion was asked before;
// seam=none; no_claim=none
#[test]
fn a_pinion_turns_as_far_as_its_carriage_rolls_it() {
    for (turns, right) in [(6.0, Fail), (0.02, Pass)] {
        let [(up, why), (down, _)] = slides_off_of(2, &pinion_under_a_tab(turns, None), 2);
        assert_eq!((up, down), (right, Pass), "{turns}: {why}");
    }
    // With its axis 0.25 mm off the pitch line, half a module: in its play and 0.3 mm aside on its pin it turns 7.8 deg past
    // the 7.2 deg of its carriage's way, and the tab holds it up to 28 deg.
    let farther = pinion_under_a_tab(0.02, None).replace("(5.85mm, 12mm)", "(6mm, 12mm)");
    let [(up, why), (down, _)] = slides_off_of(2, &farther, 2);
    assert_eq!((up, down), (Pass, Pass), "{why}");
    // Without the collar it goes 6 mm down: its teeth, 10 to 14 mm up, are out of the rack then, 9 to 15 mm up, and it turns
    // beside the tab.
    let falls = pinion_under_a_tab(0.02, None).replace(COLLAR, "");
    let [(up, why), _] = slides_off_of(2, &falls, 2);
    assert_eq!(up, Fail, "{why}");
}

// Value: protects=what a pinion drives through a loop turns as far as the carriage's whole way takes it,
// over several turns: a rocker that swings 20 degrees is held by a plate over all its swing, and loose
// at the end of one under a plate over the place where it is drawn; fails_when=the rack ties nothing
// but its pinion (loose under the plate), or whole turns are taken for none (a false pass); why_new=a
// rack was no drive of a loop; seam=none; no_claim=none
#[test]
fn a_rocker_that_a_pinion_drives_is_followed_over_all_its_turns() {
    for (cover, right) in [(4.0, Pass), (-1.5, Fail)] {
        let src = pinion_under_a_tab(1.5, Some(cover));
        let [(up, why), (down, _)] = slides_off_of(3, &src, 2);
        assert_eq!((up, down), (right, Pass), "{cover}: {why}");
    }
}
