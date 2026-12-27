//! Whether a part can slide off its pin / guide, against the answer the drawing gives by itself:
//! where the part meets its stop, and where it leaves what guides it.

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::Status::{self, Fail, Indeterminate, Pass};
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// The verdict on the part on the guide (part #1) sliding off, along `+` and against the axis `i`.
fn slides_off(src: &str, i: usize) -> [(Status, String); 2] {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}\n{src}", compiled.diagnostics);
    let design = compiled.design.unwrap();
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let of = |sign: f64| {
        let mut ways = report.results.iter().filter(|r| {
            r.member == 1 && r.claim.kind == ClaimKind::Axial && r.claim.axis[i] * sign > 0.5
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

/// A machine with its answers: how far (mm) the part slides until it is off its guide, how far of
/// that must be shown, and where it meets its stop, if it has one.
struct Drawn {
    src: String,
    off: f64,
    proven: f64,
    stop: Option<f64>,
}

/// A hub (ring) on an upright pin of the base; the pin's upper part in up to three pieces, in one
/// part with the base or glued to it, maybe with gaps; a thin cap round the pin above the hub,
/// fixed to the base, to the hub, or missing.
fn hub_on_a_pin(r: &mut Random) -> Drawn {
    let hub = (r.mm(2.0, 6.0), r.mm(3.0, 9.0));
    let hub = (hub.0, hub.0 + hub.1);
    let glue = r.one_in(2);
    let mut top = hub.1 + r.mm(0.5, 4.0);
    let mut pin = vec![(0.0, top)];
    for _ in 0..r.next() % 3 {
        let from = top + if r.one_in(3) { r.mm(1.0, 12.0) } else { 0.0 };
        top = from + r.mm(2.0, 8.0);
        pin.push((from, top));
    }
    let off = leaves(hub, &pin, 0.0);
    let (thick, gap) = (r.mm(0.1, 2.0), r.mm(0.2, off + 3.0));
    let cap = hub.1 + gap;
    let to_hub = r.one_in(5);
    let missing = r.one_in(8);
    let mut body = String::new();
    let mut base = vec![
        "slab(-20mm, 40mm, -20mm, 20mm, -5mm, 0mm)".to_string(),
        "slab(30mm, 40mm, -20mm, 20mm, -1mm, 80mm)".to_string(),
        format!("cylinder(8mm, {}mm, datum_z())", pin[0].1),
    ];
    let mut members = "base, hub".to_string();
    let mut fixed = String::new();
    for (k, &(a, b)) in pin.iter().enumerate().skip(1) {
        // (Its own post beside the hub's way, so that a piece past a gap stands on something.)
        let piece = format!(
            "move(cylinder(8mm, {}mm, datum_z()), 0mm, 0mm, {a}mm)",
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
    body += &format!(
        "    let hub = move(cut(cylinder(20mm, {}mm, datum_z()), move(cylinder(8.4mm, 30mm, datum_z()), 0mm, 0mm, -1mm)), 0mm, 0mm, {}mm);\n",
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
        body += &format!(
            "    let cap = cut(slab(-12mm, 30mm, -12mm, 12mm, {cap}mm, {}mm), cylinder(12mm, 90mm, datum_z()));\n",
            cap + thick
        );
        let (a, at) = if to_hub {
            ("hub", format!("8mm, 0mm, {}mm", hub.1))
        } else {
            ("base", format!("30mm, 0mm, {cap}mm"))
        };
        body += &glued(a, "cap", 9, &at);
        members += ", cap";
    }
    Drawn {
        src: machine(&body, &members),
        off,
        proven: off,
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
        stop: (!missing && !to_carriage).then_some(gap),
    }
}

// Value: protects=the verdict on a slide-off follows from where the part meets its stop and where it
// leaves its pin / guide, on random machines: a thin stop at any place, a pin or groove in one or
// several glued parts with or without gaps, locators of any length, a stop that moves along or is
// missing; fails_when=a stop is counted past the guide's end (a false pass), a held part is called
// loose or a loose one undecided; why_new=issue #363 and guides made of several parts; seam=none;
// no_claim=a stop met within 0.1 mm of the guide's end, past the end of a groove, or where only
// one of its lips holds the carriage (undecided there)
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
                stop,
            } = draw(&mut Random(seed * 7919 + axis as u64));
            let [(ahead, why), _] = slides_off(&src, axis);
            let right = match (ahead, stop) {
                (Pass, Some(s)) => s < off,
                (Pass, None) => false,
                (Fail, Some(s)) => s > off - NEAR_MM,
                (Fail, None) => true,
                (Indeterminate, Some(s)) => {
                    s > proven - NEAR_MM && (kind == "tenon" || s < off + NEAR_MM)
                }
                (Indeterminate, None) => false,
            };
            if !right {
                wrong.push(format!(
                    "{kind} {seed}: off after {off:.2}, stop {stop:?}: {ahead:?}, {why}\n{src}"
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
