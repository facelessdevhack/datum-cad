//! The search with springs takes the machine apart: where it goes back to an earlier step, and that a part
//! that never goes in is known after one walk.

#![cfg(feature = "occt")]

use std::process::Command;

struct Out {
    code: Option<i32>,
    out: String,
    err: String,
}

impl Out {
    /// How many states of the machine the search looked at.
    fn states(&self) -> usize {
        self.err.matches("mounting search: state with").count()
    }

    /// The line of the insertion order.
    fn order(&self) -> &str {
        let said = |l: &&str| l.contains("withdrawals verified") || l.contains("insertion order");
        let found = self.out.lines().find(said);
        found.unwrap_or_else(|| panic!("no word of the order: {}\n{}", self.out, self.err))
    }
}

fn datum(command: &str, source: &str) -> Out {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("machine.datum");
    std::fs::write(&path, source).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .arg(command)
        .arg(&path)
        .output()
        .unwrap();
    Out {
        code: out.status.code(),
        out: String::from_utf8(out.stdout).unwrap(),
        err: String::from_utf8(out.stderr).unwrap(),
    }
}

/// A cap over a spring on a stand, `pegs` beside it that all come out by themselves, and the bought
/// `cords` around it: each closed through an eye of the stand, over the cap (`true`) or the first peg.
fn stand(pegs: usize, cords: &[bool]) -> String {
    let long = 60 + 10 * pegs;
    let mut holes = vec![format!(
        "move(box(9mm, 40mm, 4mm), {}mm, -8mm, 4mm)",
        long + 35
    )];
    let mut parts = String::new();
    let mut names = vec!["stand".to_string()];
    for i in 0..pegs {
        let at = format!(
            "{}mm, {}mm, 6mm",
            54 + 10 * i,
            if i % 2 == 0 { 20 } else { 4 }
        );
        holes.push(format!("move(cylinder(4.4mm, 6mm, z), {at})"));
        parts += &format!(
            "    let peg_{i} = move(cylinder(4mm, 10mm, z), {at});
    glue(provide(stand.peg_{i}, Seat {{ d: 1mm }}, move(m, {at})), provide(peg_{i}.foot, Seat {{ d: 1mm }}, move(m, {at})));\n"
        );
        names.push(format!("peg_{i}"));
    }
    names.push("cap".to_string());
    for (i, over_the_cap) in cords.iter().enumerate() {
        // (Its far end, where it goes over, and how high.)
        let (far, near) = (long + 37 + 4 * i, if *over_the_cap { 30 } else { 53 });
        let (wide, top) = (far + 1 - near, if *over_the_cap { 45 } else { 20 });
        // (Each a bit wider than the one before.)
        let (low, high, across) = (4 + 3 * i, 27 + 3 * i, 32 + 6 * i);
        parts += &format!(
            "    let cord_{i} = reference(fuse(
        move(box(1mm, {across}mm, 1mm), {far}mm, -{low}mm, 5.5mm), move(box(1mm, {across}mm, 1mm), {near}mm, -{low}mm, {top}mm),
        move(box(1mm, 1mm, {up}mm), {far}mm, -{low}mm, 5.5mm), move(box(1mm, 1mm, {up}mm), {far}mm, {high}mm, 5.5mm),
        move(box({wide}mm, 1mm, 1mm), {near}mm, -{low}mm, {top}mm), move(box({wide}mm, 1mm, 1mm), {near}mm, {high}mm, {top}mm)));
    attach(provide(stand.eye_{i}, Seat {{ d: 1mm }}, move(m, {far}mm, 12mm, 5.5mm)),
           provide(cord_{i}.knot, Seat {{ d: 1mm }}, move(m, {far}mm, 12mm, 5.5mm)));\n",
            up = top - 5,
        );
        names.push(format!("cord_{i}"));
    }
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let pin = move(cylinder(13mm, 34mm, z), 12mm, 12mm, 4mm);
    let bore = move(cylinder(13.6mm, 5mm, z), 12mm, 12mm, 36mm);
    let stand = cut(fuse(box(48mm, 24mm, 4mm), move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm), pin,
                         move(box({long}mm, 24mm, 12mm), 48mm, 0mm, 0mm)), union({}));
    let cap = cut(move(box(48mm, 24mm, 4mm), 0mm, 0mm, 36mm), bore);
    glue(provide(stand.deck, Seat {{ d: 1mm }}, move(m, 44mm, 12mm, 36mm)),
         provide(cap.deck, Seat {{ d: 1mm }}, move(m, 44mm, 12mm, 36mm)));
    spring(provide(stand.seat, Seat {{ d: 18mm }}, pin), provide(cap.seat, Seat {{ d: 18mm }}, bore),
           compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh),
           spring_rod(provide(stand.rod, Seat {{ d: 13mm }}, pin), 0.7mm));
{parts}    emit assembly({});
}}\n",
        holes.join(", "),
        names.join(", ")
    )
}

// Value: protects=a part that goes in in no order (a cap under a bought cord that is closed through the
// stand) is known after one walk: every part leaves once, and once more to see that the machine goes
// together without the cord; and both commands say which part it is, what is in its way and what to write;
// fails_when=the other parts are tried in every other order (69 states with four pegs, 263 with six, twice
// as many with each more), or the cure is a matter of `assembly` alone; why_new=it was so (#452);
// seam=none; no_claim=how long one state takes.
#[test]
fn a_part_that_never_goes_in_is_named_after_one_walk() {
    for pegs in [4, 12] {
        let source = stand(pegs, &[true]);
        let found = datum("assembly", &source);
        assert_eq!(found.code, Some(3), "{}", found.out);
        let (states, walks) = (found.states(), 2 * (pegs + 1));
        assert!(states <= walks, "{states} states with {pegs} pegs");
        let [cap, cord] = [pegs + 1, pegs + 2];
        let named = format!(
            "`cap` (part #{cap}) finds no way in: the straight way out with the fewest parts in it \
             does not get past `cord_0` (part #{cord}), and ways with turns were not looked for; there \
             is an order only without `cord_0`"
        );
        let verified = datum("verify", &source);
        for order in [found.order(), verified.order()] {
            assert!(order.starts_with("INDETERMINATE: "), "{order}");
            assert!(order.contains(&named), "{order}");
            assert!(order.ends_with("write `place(cord_0);`"), "{order}");
        }
    }
}

// Value: protects=two bought cords that each keep another part out are both named, for no more states;
// fails_when=only the first is, or the second makes the search start over; why_new=one cord is the test
// above; seam=none; no_claim=the way in of a cord that is open.
#[test]
fn two_parts_that_never_go_in_are_both_named() {
    let found = datum("assembly", &stand(8, &[true, false]));
    assert_eq!(found.code, Some(3), "{}", found.out);
    let order = found.order();
    // (No path with turns is looked for where a part takes a spring, as the cap does.)
    for (kept, cord, turns) in [
        ("`cap` (part #9)", 0, "were not looked for"),
        ("`peg_0` (part #1)", 1, "were tried without finding one"),
    ] {
        let named = format!(
            "{kept} finds no way in: the straight way out with the fewest parts in it does not get \
             past `cord_{cord}` (part #{}), and ways with turns {turns}",
            10 + cord
        );
        assert!(order.contains(&named), "{order}");
    }
    assert!(
        order.ends_with("write `place(cord_0);` `place(cord_1);`"),
        "{order}"
    );
    assert!(found.states() <= 2 * 9, "{} states", found.states());
}

// Value: protects=a part is not said to be kept in by what it gets past: a key turns through a slot, and
// while a shutter in closed guides stands across it, straight ways alone show the frame; the shutter is the
// one named; fails_when=the key is said to find no way in, as "the frame is always in its way" was, or a
// part is named without paths with turns having been searched; why_new=it was so (#452); seam=none;
// no_claim=that no path exists where none was found.
#[test]
fn a_part_that_turns_past_what_is_on_its_straight_way_is_not_named() {
    let found = datum("assembly", SHUTTER);
    assert_eq!(found.code, Some(3), "{}", found.out);
    let order = found.order();
    let named = "`shutter` (part #2) finds no way in: the straight way out with the fewest parts in \
                 it does not get past `base` (part #0), and ways with turns were tried without finding one";
    assert!(order.contains(named), "{order}");
    assert!(!order.contains("`key` (part #1) finds"), "{order}");
    assert!(!order.contains("always"), "{order}");
    assert!(!order.contains("place("), "{order}");
}

const SHUTTER: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let floor = move(box(12.5mm, 14mm, 1mm), -12mm, 6mm, 3mm);
    let roof = move(box(12mm, 14mm, 1mm), -12mm, 6mm, 6.5mm);
    let left = move(box(1mm, 14mm, 4mm), -12mm, 6mm, 3mm);
    let right = move(box(1mm, 14mm, 4mm), -1mm, 6mm, 3mm);
    let back = move(box(12mm, 1mm, 4mm), -12mm, 6mm, 3mm);
    let face_a = move(box(5.2mm, 1mm, 4mm), -12mm, 17mm, 3mm);
    let face_b = move(box(5.2mm, 1mm, 4mm), -5.2mm, 17mm, 3mm);
    // Closed guides before the slot, open only through a second one, and a shutter that slides in them.
    let front_a = move(box(5.2mm, 0.9mm, 4mm), -12mm, 19.1mm, 3mm);
    let front_b = move(box(5.2mm, 0.9mm, 4mm), -5.2mm, 19.1mm, 3mm);
    let shutter = move(box(9.8mm, 1mm, 2.45mm), -10.9mm, 18.05mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, floor, roof, left, right, back, face_a, face_b, front_a, front_b);
    let key = move(box(4mm, 1mm, 1mm), -8mm, 11.5mm, 4.6mm);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    let spot = move(marker, -6mm, 12mm, 4mm);
    glue(provide(base.key, Seat { d: 1mm }, spot), provide(key.seat, Seat { d: 1mm }, spot));
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let sill = move(marker, -6mm, 18.5mm, 4mm);
    rest(provide(base.sill, Seat { d: 1mm }, sill), provide(shutter.sill, Seat { d: 1mm }, sill));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, key, shutter, cap);
}
"#;

/// The machine goes together as `expected` says, which the search finds only when it goes back: it looks
/// at more states than there are `parts` that leave.
fn goes_back(source: &str, code: i32, parts: usize, expected: &str) {
    let found = datum("assembly", source);
    assert_eq!(found.code, Some(code), "{}\n{}", found.out, found.err);
    let order = format!("place the ground, then insert parts {expected}");
    assert!(found.order().ends_with(&order), "{}", found.order());
    assert!(found.states() > parts, "{} states", found.states());
}

// Value: protects=a part that a spring needs is not taken for one that is only in the way: the rod of a
// coil comes out of it first, by itself, and then the cap cannot close over the coil any more, so the cap
// goes first; fails_when=a step is never taken back once nothing more gets out; why_new=the search goes
// back only where that helps (#452); seam=none; no_claim=printed coils, whose rod is not tried first.
#[test]
fn the_search_goes_back_for_the_rod_of_a_spring() {
    goes_back(ROD, 0, 2, "#1, #2");
}

const ROD: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let marker = cylinder(1mm, 1mm, datum_z());
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let foot = move(marker, 12mm, 12mm, 4mm);
    glue(provide(base.pin, Seat { d: 1mm }, foot), provide(pin.base, Seat { d: 1mm }, foot));
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), 0mm, 0mm, 36mm), hole);
    let deck = move(marker, 44mm, 12mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, deck));
    let a = provide(base.spring_seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 4mm));
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(pin.spring_guide, Seat { d: 13mm }, move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm));
    spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(rod, 0.7mm));
    emit assembly(base, pin, cap);
}
"#;

// Value: protects=only one lid is held by hand at a time: the keepers of the lower one come out first, but
// it stays under the upper one, whose keepers would then begin a second hold; so those go first;
// fails_when=the keepers of a lid that is held count as parts that are only in the way; why_new=as above;
// seam=none; no_claim=more than two lids.
#[test]
fn the_search_goes_back_for_a_lid_that_is_held() {
    let order = "#1, #3, #4, #2, #5, #6; #1 is held until #4 is in; #2 is held until #6 is in";
    goes_back(HELD, 0, 6, order);
}

const HELD: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let rod_a = move(cylinder(16.3mm, 14mm, z), 15mm, 15mm, 3mm);
    let rod_b = move(rod_a, 0mm, 40mm, 0mm);
    let base = fuse(box(34mm, 70mm, 3mm), rod_a, rod_b);
    let bores = union(move(cylinder(17mm, 4mm, z), 15mm, 15mm, 0mm), move(cylinder(5mm, 4mm, z), 29mm, 6mm, -0.5mm),
                      move(cylinder(5mm, 4mm, z), 29mm, 24mm, -0.5mm));
    // Two lids on their coils, a tongue of the first one under the second.
    let tongue = fuse(move(box(3mm, 6mm, 7mm), 0mm, 24mm, -5mm), move(box(3mm, 20mm, 2mm), 0mm, 24mm, -5mm));
    let first = cut(fuse(box(34mm, 30mm, 3mm), tongue), bores);
    let second = move(cut(box(34mm, 30mm, 3mm), bores), 0mm, 40mm, 0mm);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(provide(base.seat_a, Seat { d: 20mm }, rod_a),
           provide(first.seat, Seat { d: 20mm }, move(cylinder(17mm, 4mm, z), 15mm, 15mm, 0mm)), coil,
           spring_rod(provide(base.rod_a, Seat { d: 16.3mm }, rod_a), 0.6mm));
    spring(provide(base.seat_b, Seat { d: 20mm }, rod_b),
           provide(second.seat, Seat { d: 20mm }, move(cylinder(17mm, 4mm, z), 15mm, 55mm, 0mm)), coil,
           spring_rod(provide(base.rod_b, Seat { d: 16.3mm }, rod_b), 0.6mm));
    let keeper = fuse(move(cylinder(4mm, 16mm, z), 29mm, 0mm, 3mm), move(cylinder(8mm, 4mm, z), 29mm, 0mm, 18mm));
    let keepers = [move(keeper, 0mm, y, 0mm) for y in [6mm, 24mm, 46mm, 64mm]];
    stop(base, keepers[0], first, 6mm, 1mm);
    stop(base, keepers[1], first, 24mm, 0mm);
    stop(base, keepers[2], second, 46mm, 1mm);
    stop(base, keepers[3], second, 64mm, 0mm);
    emit assembly(base, first, second, ..keepers);
}
fn stop(base: Solid, keeper: Solid, lid: Solid, y: Length, leads: Length) {
    let z = datum_z();
    let foot = move(cylinder(1mm, 1mm, z), 29mm, y, 3mm);
    glue(provide(base.keeper, Seat { d: 1mm }, foot), provide(keeper.base, Seat { d: 1mm }, foot));
    let pin = provide(keeper.guide, Seat { d: 4mm }, move(cylinder(4mm, 16mm, z), 29mm, y, 3mm));
    let bush = provide(lid.bush, Seat { d: 5mm }, move(cylinder(5mm, 15.5mm, z), 29mm, y, -12mm));
    if leads == 1mm { slide(pin, bush, -2mm, 0mm, 0mm); } else { slide(pin, bush, -2mm, 0mm); }
}
"#;

// Value: protects=what holds others together is not taken for a part that is only in the way: the strap over
// two halves comes out alone, and then neither half leaves its shelf, but all three do as one; fails_when=as
// above; why_new=as above; seam=none; no_claim=the units of a carry (the same rule).
#[test]
fn the_search_goes_back_for_what_leaves_as_one() {
    let order = "#3, #2, #4, #1; parts #3, #2, #4 go in pre-assembled";
    goes_back(HALVES, 3, 4, order);
}

const HALVES: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let marker = cylinder(1mm, 1mm, datum_z());
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    // A shelf beside the spring, open toward -Y, its roof open over the strap.
    let floor = move(box(92mm, 40mm, 4mm), 48mm, 0mm, -4mm);
    let sides = union(move(box(4mm, 40mm, 12mm), 48mm, 0mm, 0mm), move(box(4mm, 40mm, 12mm), 136mm, 0mm, 0mm));
    let back = move(box(92mm, 4mm, 16mm), 48mm, 36mm, -4mm);
    let roof = union(move(box(28mm, 40mm, 4mm), 48mm, 0mm, 8.5mm), move(box(28mm, 40mm, 4mm), 112mm, 0mm, 8.5mm));
    let bridge = move(box(8mm, 24mm, 8mm), 44mm, 0mm, -4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, floor, sides, back, roof, bridge);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), 0mm, 0mm, 36mm), hole);
    let deck = move(marker, 44mm, 12mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, deck));
    spring(provide(base.spring_seat, Seat { d: 18mm }, pin), provide(cap.spring_seat, Seat { d: 18mm }, hole),
           compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(base.rod, Seat { d: 13mm }, pin), 0.7mm));
    // Two halves with a tongue in a notch, and the strap that is bonded over both.
    let left = fuse(move(box(41.5mm, 30mm, 8mm), 52.5mm, 4mm, 0mm), move(box(10mm, 10mm, 8mm), 93mm, 14mm, 0mm));
    let right = cut(move(box(41mm, 30mm, 8mm), 94.5mm, 4mm, 0mm), move(box(10mm, 10.6mm, 10mm), 94mm, 13.7mm, -1mm));
    let strap = move(box(24mm, 20mm, 3mm), 82mm, 9mm, 8mm);
    let one = move(marker, 85mm, 19mm, 8mm);
    let two = move(marker, 104mm, 12mm, 8mm);
    glue(provide(left.strap, Seat { d: 1mm }, one), provide(strap.left, Seat { d: 1mm }, one));
    glue(provide(strap.right, Seat { d: 1mm }, two), provide(right.strap, Seat { d: 1mm }, two));
    rest(provide(base.shelf, Seat { d: 1mm }, move(marker, 60mm, 10mm, 0mm)), provide(left.shelf, Seat { d: 1mm }, move(marker, 60mm, 10mm, 0mm)));
    emit assembly(base, cap, strap, left, right);
}
"#;

// Value: protects=a nut that turns off its screw is not taken for a part that is only in the way: only as
// long as it is there the screw is led out of its thread and leans past the collar; fails_when=as above (the
// screw goes in first then, on a path with turns); why_new=as above; seam=none; no_claim=that path.
#[test]
fn the_search_goes_back_for_the_nut_of_a_screw() {
    goes_back(LEANS, 0, 3, "#1, #2, #3");
}

const LEANS: &str = r#"
// A nut on a ledge, with the screw in it from below: once its thread is clear the screw stands in a low
// collar over a floor, leans over, sinks past the collar and leaves through the open side. The nut can be
// turned off upward first, but then nothing holds the screw that leans.
struct Seat { d: Length }
fn turned(s: Solid) -> Solid { return move(rotate(s, 1, 0, 0, 180deg), 0mm, 24mm, 3mm); }
fn main() {
    process fdm;
    let marker = cylinder(1mm, 1mm, datum_z());
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let slab = move(box(40mm, 24mm, 15mm), -39mm, 0mm, 0mm);
    let room = move(cylinder(21mm, 13mm, datum_z()), -20mm, 12mm, -1mm);
    let pocket = move(box(14mm, 12mm, 6mm), -27mm, 6mm, 11mm);
    let wall = move(box(3mm, 24mm, 32mm), -33mm, 0mm, 11.9mm);
    let floor = move(box(16mm, 24mm, 3mm), -33mm, 0mm, 33mm);
    let frame = cut(fuse(slab, wall, floor), union(room, pocket));
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, turned(frame));
    let hole = move(printed_thread_hole(6mm, 1mm, 6mm), -20mm, 12mm, -9mm);
    let nut = cut(move(cylinder(20mm, 7mm, datum_z()), -20mm, 12mm, -9mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let bolt = fuse(move(extrude(regular_profile(6, 9mm), 11mm, datum_z()), 0mm, 0mm, -11mm), move(cylinder(15mm, 1.5mm, datum_z()), 0mm, 0mm, -11mm), thread);
    screw(hole, thread, turning(hole, thread));
    // (The nut hangs on the screw alone, whose rim lies on a pad of the floor.)
    let pad = move(marker, -20mm, 12mm, -20mm);
    glue(provide(base.pad, Seat { d: 1mm }, pad), provide(bolt.rim, Seat { d: 1mm }, move(marker, 0mm, 0mm, -11mm)));
    let bore = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), 0mm, 0mm, 36mm), bore);
    let deck = move(marker, 44mm, 12mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, deck));
    spring(provide(base.spring_seat, Seat { d: 18mm }, pin), provide(cap.spring_seat, Seat { d: 18mm }, bore),
           compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(base.rod, Seat { d: 13mm }, pin), 0.7mm));
    emit assembly(base, nut, bolt, cap);
}
"#;
