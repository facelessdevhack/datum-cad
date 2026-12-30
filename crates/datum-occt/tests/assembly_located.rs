//! LOCATED connectors against the REAL OCCT kernel: frame-mated placement, the
//! `nest` retention proof (lift + spin), `glue` / `panel_mount`, the generalized
//! insertion order (independent of a connector's operand order and of which connector is
//! declared first) and located-bolt accessibility.
//!
//! Measured values are asserted with tolerance bands (OCCT geometry is not promised
//! bit-reproducible across platforms).

mod common;

use common::orders::{says, Says, BOLTS, COLLIDE};
use datum_core::accessibility::check_accessibility;
use datum_core::assembly::{
    build_graph, connector_is_located, loose_parts, member_display_names, solve, ClaimKind,
    LooseReason,
};
use datum_core::assembly_collision::check_collisions;
use datum_core::discharge::Status;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{
    solve_order, solve_order_with_search, HardwareStep, InsertionOrder, OrderSearch,
};
use datum_core::ir::Design;
use datum_core::mounting::instructions;
use datum_core::pipeline::{compile, compile_path};
use datum_core::retention::{apply_retention, prove_retention, retention_diagnostics};
use datum_core::ride_motion::check_rides;
use datum_occt::OcctBackend;
use std::path::PathBuf;

fn example_source() -> String {
    let path = PathBuf::from(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ));
    std::fs::read_to_string(path).expect("the glued_assembly example exists")
}

fn design_of(src: &str) -> Design {
    datum_occt::measure_stacks();
    let r = compile(src);
    assert!(r.accepted(), "front end rejected: {:?}", r.diagnostics);
    r.design.expect("an IR")
}

// Value: protects=a round part whose pocket touches its floor in one point is retained in its nest, one whose
// pocket lies beside its axis is not, and in between, where the difference is within what the kernel can lose,
// nothing is claimed; fails_when=any difference above one part in a million is a FAIL (issue #106); why_new=
// the discs in nests were plain cylinders; seam=probe_spin, round_by_construction; no_claim=how far beside
// the axis a pocket has to lie to be felt
#[test]
fn a_round_disc_is_retained_and_one_within_the_kernels_doubt_is_undecided() {
    let source = example_source();
    let spin = |at: &str| {
        let pocket = format!("move(sphere(5mm), {at}, 0mm, 2.5mm)");
        let plain = "cylinder(20.0mm, 2.5mm, datum_z())";
        assert_eq!(source.matches(plain).count(), 1);
        let source = source.replace(
            plain,
            &format!("move(cut({plain}, {pocket}), 0mm, 0mm, 0mm)"),
        );
        let d = design_of(&source.replace("}, disc)", &format!("}}, {plain})")));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let loose = loose_parts(&d, &g, &s);
        let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
        let mut spins = report.results.into_iter();
        let spin = spins.find(|r| r.member == 1 && r.claim.kind == ClaimKind::Spin);
        spin.expect("the disc's spin claim").status
    };
    assert_eq!(spin("0mm"), Status::Pass);
    assert_eq!(spin("0.001mm"), Status::Indeterminate);
    assert_eq!(spin("0.02mm"), Status::Fail);
}

/// What holds the parts of `demo`, listed as they are given: of each of `of` its lift-out and its spin.
fn held(body: &str, members: &str, of: [&str; 2]) -> [[Status; 2]; 2] {
    let d = design_of(&format!(
        "struct Fit {{ d: Length }}
        fn slab(x0: Length, x1: Length, y0: Length, y1: Length, z0: Length, z1: Length) -> Solid {{ return move(box(x1 - x0, y1 - y0, z1 - z0), x0, y0, z0); }}
        fn at(d: Length, x: Length, z: Length, h: Length) -> Solid {{ return move(cylinder(d, h, datum_z()), x, 0mm, z); }}
        fn side(d: Length, x: Length, z: Length) -> Solid {{ return move(rotate(cylinder(d, 1mm, datum_z()), 0, 1, 0, 90deg), x, 0mm, z); }}
        fn ring(o: Length, i: Length, z: Length) -> Solid {{ return move(cut(cylinder(o, 0.6mm, datum_z()), cylinder(i, 3mm, datum_z())), 0mm, 0mm, z); }}
        fn main() {{ process fdm; {body} let demo = assembly({members}); emit demo; }}"
    ));
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    of.map(|name| {
        let member = members.split(", ").position(|m| m == name);
        [ClaimKind::Lift, ClaimKind::Spin].map(|kind| {
            let mut claims = report.results.iter();
            let claim = claims.find(|r| Some(r.member) == member && r.claim.kind == kind);
            claim.expect("a claim").status
        })
    })
}

const PASS: Status = Status::Pass;
const FAIL: Status = Status::Fail;
const OPEN: Status = Status::Indeterminate;

// Value: protects=a part whose own spin is not decided leaves what it stops undecided, also where a loose lip is in the
// way before it, and one that comes off leaves it loose; fails_when=a claim asked again without the loose stops leaves
// out the undecided ones, too, and calls the part loose; why_new=a disc under a floating lip under an undecided disc;
// seam=prove_retention; no_claim=what the undecided disc's own claim says
#[test]
fn a_part_under_an_undecided_one_is_undecided() {
    const LIP: &str = r"
    let low = move(cylinder(11mm, 34mm, datum_z()), 0mm, 0mm, 2mm);
    let high = move(cylinder(21mm, 24mm, datum_z()), 0mm, 0mm, 14mm);
    let tray = cut(cut(move(box(40mm, 40mm, 32mm), -20mm, -20mm, 0mm), low), high);
    let disc = cylinder(10mm, 6mm, datum_z());
    let plain = cylinder(20mm, 6mm, datum_z());
    let upper = cut(plain, move(sphere(5mm), 0.002mm, 0mm, 6mm));
    nest(provide(tray.seat, Fit {d: 1mm}, low), provide(disc.seat, Fit {d: 1mm}, disc));
    nest(provide(tray.rim, Fit {d: 1mm}, high), provide(upper.seat, Fit {d: 1mm}, plain));
    let lip = move(box(4mm, 4mm, 0.6mm), -5mm, -2mm, 9mm);
    rest(provide(tray.s1, Fit {d: 1mm}, at(1mm, -3mm, 9mm, 1mm)), provide(lip.foot, Fit {d: 1mm}, at(1mm, -3mm, 9mm, 1mm)));
    let cover = move(box(10mm, 4mm, 0.6mm), 6mm, -2mm, 23mm);
    glue(provide(tray.anchor, Fit {d: 1mm}, at(1mm, 12mm, 23mm, 1mm)), provide(cover.foot, Fit {d: 1mm}, at(1mm, 12mm, 23mm, 1mm)));
    ";
    let sound = LIP.replace("cut(plain, move(sphere(5mm), 0.002mm, 0mm, 6mm))", "plain");
    for members in [
        "tray, disc, lip, upper, cover",
        "tray, disc, upper, lip, cover",
    ] {
        let held = |body: &str| held(body, members, ["disc", "upper"]);
        assert_eq!(held(LIP), [[OPEN, PASS], [PASS, OPEN]]);
        assert_eq!(held(&sound), [[PASS, PASS], [PASS, PASS]]);
    }
}

// Value: protects=a stop holds in ALL of its own claims, and what a claim is asked without is still there; fails_when=a
// wheel that may turn passes for round while the key beside it is left out, and holds what it covers; why_new=a disc
// under a wheel with flats and a floating key; seam=prove_retention, nest::spin; no_claim=what a wheel does alone in a
// round pocket
#[test]
fn a_part_under_a_wheel_that_spins_is_loose() {
    const SPIN: &str = r"
    let low = move(cylinder(11mm, 34mm, datum_z()), 0mm, 0mm, 2mm);
    let mid = move(cylinder(21mm, 26mm, datum_z()), 0mm, 0mm, 14mm);
    let top = move(cylinder(31mm, 24mm, datum_z()), 0mm, 0mm, 20.5mm);
    let tray = cut(cut(cut(move(cylinder(40mm, 34mm, datum_z()), 0mm, 0mm, 0mm), low), mid), top);
    let small = cylinder(10mm, 6mm, datum_z());
    let wheel = extrude(regular_profile(6, 17.3205mm), 5mm, datum_z());
    let big = cut(cylinder(30mm, 4mm, datum_z()), cylinder(14mm, 10mm, datum_z()));
    nest(provide(tray.seat, Fit {d: 1mm}, low), provide(small.seat, Fit {d: 1mm}, small));
    nest(provide(tray.rim, Fit {d: 1mm}, mid), provide(wheel.seat, Fit {d: 1mm}, cylinder(20mm, 5mm, datum_z())));
    nest(provide(tray.brim, Fit {d: 1mm}, top), provide(big.seat, Fit {d: 1mm}, big));
    let ring1 = ring(30.9mm, 16mm, 21mm);
    glue(provide(tray.a1, Fit {d: 1mm}, at(1mm, 12mm, 21mm, 1mm)), provide(ring1.foot, Fit {d: 1mm}, at(1mm, 12mm, 21mm, 1mm)));
    let ring2 = ring(30.9mm, 24mm, 30mm);
    glue(provide(tray.a2, Fit {d: 1mm}, at(1mm, 14mm, 30mm, 1mm)), provide(ring2.foot, Fit {d: 1mm}, at(1mm, 14mm, 30mm, 1mm)));
    let key = move(cylinder(1mm, 3mm, datum_z()), 9.5mm, 0mm, 15mm);
    rest(provide(tray.s1, Fit {d: 1mm}, at(1mm, 9.5mm, 15mm, 1mm)), provide(key.foot, Fit {d: 1mm}, at(1mm, 9.5mm, 15mm, 1mm)));
    let lip = move(box(4mm, 3mm, 0.4mm), -15mm, -1.5mm, 28mm);
    rest(provide(tray.s2, Fit {d: 1mm}, at(1mm, -13mm, 28mm, 1mm)), provide(lip.foot, Fit {d: 1mm}, at(1mm, -13mm, 28mm, 1mm)));
    ";
    let fixed = SPIN.replace("rest(provide(", "glue(provide(");
    for members in [
        "tray, small, wheel, big, key, lip, ring1, ring2",
        "tray, wheel, small, big, key, lip, ring1, ring2",
    ] {
        let held = |body: &str| held(body, members, ["small", "wheel"]);
        assert_eq!(held(SPIN), [[FAIL, PASS], [PASS, FAIL]]);
        assert_eq!(held(&fixed), [[PASS, PASS], [PASS, PASS]]);
    }
}

// Value: protects=two parts that only hold each other are held where the one leaves up and the other one down (a rivet
// of two halves) or across it (a strap over a peg), and not where they leave as one; fails_when=what is glued to a part counts as held before that part
// does (#677), or parts of a circle never hold; why_new=arms glued to nested parts; seam=prove_retention; no_claim=a
// strap that slides off the peg before it is stopped
#[test]
fn two_parts_that_hold_each_other() {
    const ARMS: &str = r"
    let b1 = slab(-13.2mm, -6.8mm, -3.2mm, 3.2mm, 2mm, 8mm);
    let b2 = slab(6.8mm, 13.2mm, -3.2mm, 3.2mm, 2mm, 8mm);
    let tray = cut(cut(slab(-22mm, 22mm, -14mm, 14mm, 0mm, 8mm), b1), b2);
    let d1 = slab(-13mm, -7mm, -3mm, 3mm, 2mm, 8mm);
    let d2 = slab(7mm, 13mm, -3mm, 3mm, 2mm, 8mm);
    nest(provide(tray.p1, Fit {d: 1mm}, b1), provide(d1.seat, Fit {d: 1mm}, d1));
    nest(provide(tray.p2, Fit {d: 1mm}, b2), provide(d2.seat, Fit {d: 1mm}, d2));
    let arm1 = fuse(slab(-11mm, -9mm, 1mm, 3mm, 8mm, 11mm), slab(-11mm, 13mm, 1mm, 3mm, 10mm, 11mm));
    let arm2 = fuse(slab(9mm, 11mm, -3mm, -1mm, 8mm, 14mm), slab(-13mm, 11mm, -3mm, -1mm, 13mm, 14mm));
    glue(provide(d1.top, Fit {d: 1mm}, at(1mm, -10mm, 8mm, 1mm)), provide(arm1.foot, Fit {d: 1mm}, at(1mm, -10mm, 8mm, 1mm)));
    glue(provide(d2.top, Fit {d: 1mm}, at(1mm, 10mm, 8mm, 1mm)), provide(arm2.foot, Fit {d: 1mm}, at(1mm, 10mm, 8mm, 1mm)));
    ";
    const LID: &str = r"
    let lid = fuse(slab(-22mm, 22mm, -14mm, 14mm, 15mm, 17mm), slab(-22mm, -18mm, -14mm, 14mm, 8mm, 16mm));
    glue(provide(tray.side, Fit {d: 1mm}, at(1mm, -20mm, 8mm, 1mm)), provide(lid.foot, Fit {d: 1mm}, at(1mm, -20mm, 8mm, 1mm)));
    ";
    const RIVET: &str = r"
    let above = slab(-6.2mm, 6.2mm, -6.2mm, 6.2mm, 6mm, 12mm);
    let below = slab(-6.2mm, 6.2mm, -6.2mm, 6.2mm, -1mm, 3mm);
    let wall = cut(cut(cut(slab(-20mm, 20mm, -20mm, 20mm, 0mm, 10mm), above), below), slab(-4.5mm, 4.5mm, -4.5mm, 4.5mm, -1mm, 12mm));
    let knob = cut(slab(-6mm, 6mm, -6mm, 6mm, 6mm, 10mm), slab(-2.4mm, 2.4mm, -2.4mm, 2.4mm, 5mm, 12mm));
    let foot = slab(-6mm, 6mm, -6mm, 6mm, -1mm, 3mm);
    nest(provide(wall.top, Fit {d: 1mm}, above), provide(knob.seat, Fit {d: 1mm}, slab(-6mm, 6mm, -6mm, 6mm, 6mm, 12mm)));
    nest(provide(wall.bottom, Fit {d: 1mm}, rotate(slab(-6.2mm, 6.2mm, -6.2mm, 6.2mm, -3mm, 1mm), 1, 0, 0, 180deg)), provide(foot.seat, Fit {d: 1mm}, rotate(slab(-6mm, 6mm, -6mm, 6mm, -3mm, 1mm), 1, 0, 0, 180deg)));
    let stem = fuse(slab(-2mm, 2mm, -2mm, 2mm, 3mm, 11mm), slab(-4mm, 4mm, -4mm, 4mm, 10.2mm, 12mm));
    glue(provide(foot.top, Fit {d: 1mm}, at(1mm, 0mm, 3mm, 1mm)), provide(stem.foot, Fit {d: 1mm}, at(1mm, 0mm, 3mm, 1mm)));
    ";
    // The strap on the plug that goes in from the side has a hole for the peg's finger.
    const STRAP: &str = r"
    let block = cut(slab(-10mm, 20mm, -10mm, 10mm, 0mm, 20mm), fuse(slab(-4.2mm, 4.2mm, -4.2mm, 4.2mm, 12mm, 21mm), slab(12mm, 21mm, -4.2mm, 4.2mm, 5.8mm, 14.2mm)));
    let peg = slab(-4mm, 4mm, -4mm, 4mm, 12mm, 20mm);
    let plug = slab(12mm, 20mm, -4mm, 4mm, 6mm, 14mm);
    let finger = at(3mm, 0mm, 20mm, 4mm);
    let strap = cut(fuse(slab(20mm, 22mm, -4mm, 4mm, 6mm, 22mm), slab(-3mm, 22mm, -4mm, 4mm, 20.3mm, 22mm)), at(3.4mm, 0mm, 19mm, 5mm));
    nest(provide(block.top, Fit {d: 1mm}, at(1mm, 0mm, 12mm, 1mm)), provide(peg.foot, Fit {d: 1mm}, at(1mm, 0mm, 12mm, 1mm)));
    nest(provide(block.side, Fit {d: 1mm}, side(1mm, 12mm, 10mm)), provide(plug.foot, Fit {d: 1mm}, side(1mm, 12mm, 10mm)));
    glue(provide(peg.head, Fit {d: 1mm}, at(1mm, 0mm, 20mm, 1mm)), provide(finger.foot, Fit {d: 1mm}, at(1mm, 0mm, 20mm, 1mm)));
    glue(provide(plug.face, Fit {d: 1mm}, side(1mm, 20mm, 10mm)), provide(strap.foot, Fit {d: 1mm}, side(1mm, 20mm, 10mm)));
    ";
    // As ARMS, but the arms turn on pins.
    const TURNING: &str = r"
    let b1 = slab(-13.2mm, -6.8mm, -3.2mm, 3.2mm, 2mm, 8mm);
    let b2 = slab(6.8mm, 13.2mm, -3.2mm, 3.2mm, 2mm, 8mm);
    let tray = cut(cut(slab(-22mm, 22mm, -14mm, 14mm, 0mm, 8mm), b1), b2);
    let d1 = fuse(slab(-13mm, -7mm, -3mm, 3mm, 2mm, 8mm), at(2mm, -10mm, 7mm, 4mm), at(4mm, -10mm, 9.4mm, 1mm));
    let d2 = fuse(slab(7mm, 13mm, -3mm, 3mm, 2mm, 8mm), at(2mm, 10mm, 7mm, 7mm), at(4mm, 10mm, 12.4mm, 1mm));
    nest(provide(tray.p1, Fit {d: 1mm}, b1), provide(d1.seat, Fit {d: 1mm}, d1));
    nest(provide(tray.p2, Fit {d: 1mm}, b2), provide(d2.seat, Fit {d: 1mm}, d2));
    let arm1 = cut(slab(-12mm, 13mm, -2.5mm, 2.5mm, 8.2mm, 9.2mm), fuse(at(2.2mm, -10mm, 8mm, 2mm), at(5mm, 10mm, 8mm, 2mm), slab(3mm, 9mm, -0.2mm, 0.2mm, 8mm, 10mm)));
    let arm2 = cut(slab(-13mm, 12mm, -2.5mm, 2.5mm, 11.2mm, 12.2mm), at(2.2mm, 10mm, 11mm, 2mm));
    pivot(provide(d1.pin, Fit {d: 2mm}, at(2mm, -10mm, 8.2mm, 1mm)), provide(arm1.hub, Fit {d: 2.2mm}, at(2.2mm, -10mm, 8.2mm, 1mm)), -1deg, 1deg);
    pivot(provide(d2.pin, Fit {d: 2mm}, at(2mm, 10mm, 11.2mm, 1mm)), provide(arm2.hub, Fit {d: 2.2mm}, at(2.2mm, 10mm, 11.2mm, 1mm)), -1deg, 1deg);
    ";
    for members in [
        "block, peg, plug, finger, strap",
        "block, strap, plug, peg, finger",
    ] {
        assert_eq!(held(STRAP, members, ["peg", "plug"]), [[PASS, PASS]; 2]);
    }
    assert_eq!(
        held(TURNING, "tray, d1, d2, arm1, arm2", ["d1", "d2"]),
        [[FAIL, PASS]; 2]
    );
    let covered = format!("{ARMS}{LID}");
    for [arms, lid] in [
        ["tray, d1, d2, arm1, arm2", "tray, d1, d2, arm1, arm2, lid"],
        ["tray, d2, d1, arm2, arm1", "tray, lid, arm2, d2, arm1, d1"],
    ] {
        assert_eq!(held(ARMS, arms, ["d1", "d2"]), [[FAIL, PASS]; 2]);
        assert_eq!(held(&covered, lid, ["d1", "d2"]), [[PASS, PASS]; 2]);
    }
    // (The same in a hole that goes through: the two halves fall out of it as one.)
    let pockets = "cut(cut(cut(slab(-20mm, 20mm, -20mm, 20mm, 0mm, 10mm), above), below), slab(-4.5mm, 4.5mm, -4.5mm, 4.5mm, -1mm, 12mm))";
    let hole = "cut(slab(-20mm, 20mm, -20mm, 20mm, 0mm, 10mm), slab(-6.2mm, 6.2mm, -6.2mm, 6.2mm, -1mm, 12mm))";
    let through = RIVET.replace(pockets, hole);
    assert_ne!(through, RIVET);
    for members in ["wall, knob, foot, stem", "wall, stem, foot, knob"] {
        assert_eq!(held(RIVET, members, ["knob", "foot"]), [[PASS, PASS]; 2]);
        assert_eq!(held(&through, members, ["knob", "foot"]), [[FAIL, PASS]; 2]);
    }
}

// Value: protects=a nest held by a fixed cover even when loose parts obscure it;
// fails_when=the search gives up after removing sixteen stops, so the order of the
// last two changes the answer (#668); why_new=seventeen loose lips along the lift;
// seam=none; no_claim=whether the lips themselves can be assembled
#[test]
fn a_fixed_cover_holds_past_any_number_of_loose_lips_in_either_order() {
    // Each lip is set down on a rest with air under it. The fixed cover, when
    // present, reaches in from the other side at the height of the last lip.
    let mut src = String::from(
        r#"
        struct Fit { d: Length }
        fn pin(x: Length, z: Length) -> Solid {
            return move(cylinder(1mm, 1mm, datum_z()), x, 0mm, z);
        }
        fn main() {
            process fdm;
            let pocket = move(cylinder(21mm, 34mm, datum_z()), 0mm, 0mm, 2mm);
            let tray = cut(move(box(40mm, 40mm, 32mm), -20mm, -20mm, 0mm), pocket);
            let disc = cylinder(20mm, 6mm, datum_z());
            nest(provide(tray.seat, Fit {d: 1mm}, pocket), provide(disc.seat, Fit {d: 1mm}, disc));
        "#,
    );
    let mut lips = Vec::new();
    for z in 9..=25 {
        src.push_str(&format!(
            r#"
            let lip{z} = move(box(8mm, 4mm, 0.6mm), -9mm, -2mm, {z}mm);
            rest(provide(tray.s{z}, Fit {{d: 1mm}}, pin(-5mm, {z}mm)),
                 provide(lip{z}.foot, Fit {{d: 1mm}}, pin(-5mm, {z}mm)));
            "#,
        ));
        lips.push(format!("lip{z}"));
    }
    let lips = lips.join(", ");
    let cover = r#"
        let cover = move(box(15mm, 4mm, 0.6mm), 1mm, -2mm, 25mm);
        glue(provide(tray.anchor, Fit {d: 1mm}, pin(12mm, 25mm)),
             provide(cover.foot, Fit {d: 1mm}, pin(12mm, 25mm)));
    "#;
    let lift = |lid: &str, stops: &str| {
        let d = design_of(&format!(
            "{src}{lid} let demo = assembly(tray, disc, {stops}); emit demo; }}"
        ));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let loose = loose_parts(&d, &g, &s);
        let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
        assert_eq!(report.rests.len(), 17);
        assert!(report.rests.iter().all(|r| r.status == Status::Fail));
        let disc = report
            .results
            .iter()
            .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Lift)
            .expect("the disc's lift");
        (disc.status, disc.holder)
    };
    assert_eq!(lift("", &lips), (Status::Fail, None));
    assert_eq!(
        lift(cover, &format!("cover, {lips}")),
        (Status::Pass, Some(2))
    );
    assert_eq!(
        lift(cover, &format!("{lips}, cover")),
        (Status::Pass, Some(19))
    );
}

// Value: protects=a stop that becomes retained itself after an earlier retry;
// fails_when=stops left out once stay out for good; why_new=both discs first
// run into a floating lip; seam=none; no_claim=mounting order
#[test]
fn a_stop_excluded_on_the_first_retry_can_hold_on_the_next() {
    // The fixed cover catches only the wider upper disc. It is that disc,
    // once the cover holds it, that must keep the smaller one in the tray.
    let d = design_of(
        r#"
        struct Fit { d: Length }
        fn pin(x: Length, z: Length) -> Solid {
            return move(cylinder(1mm, 1mm, datum_z()), x, 0mm, z);
        }
        fn main() {
            process fdm;
            let low = move(cylinder(11mm, 34mm, datum_z()), 0mm, 0mm, 2mm);
            let high = move(cylinder(21mm, 24mm, datum_z()), 0mm, 0mm, 14mm);
            let tray = cut(cut(move(box(40mm, 40mm, 32mm), -20mm, -20mm, 0mm), low), high);
            let disc = cylinder(10mm, 6mm, datum_z());
            let upper = cylinder(20mm, 6mm, datum_z());
            nest(provide(tray.seat, Fit {d: 1mm}, low), provide(disc.seat, Fit {d: 1mm}, disc));
            nest(provide(tray.rim, Fit {d: 1mm}, high), provide(upper.seat, Fit {d: 1mm}, upper));
            let lip1 = move(box(4mm, 4mm, 0.6mm), -5mm, -2mm, 9mm);
            let lip2 = move(box(8mm, 4mm, 0.6mm), -9mm, -2mm, 21mm);
            rest(provide(tray.s1, Fit {d: 1mm}, pin(-3mm, 9mm)),
                 provide(lip1.foot, Fit {d: 1mm}, pin(-3mm, 9mm)));
            rest(provide(tray.s2, Fit {d: 1mm}, pin(-5mm, 21mm)),
                 provide(lip2.foot, Fit {d: 1mm}, pin(-5mm, 21mm)));
            let cover = move(box(10mm, 4mm, 0.6mm), 6mm, -2mm, 23mm);
            glue(provide(tray.anchor, Fit {d: 1mm}, pin(12mm, 23mm)),
                 provide(cover.foot, Fit {d: 1mm}, pin(12mm, 23mm)));
            let demo = assembly(tray, disc, upper, lip1, lip2, cover);
            emit demo;
        }
        "#,
    );
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    assert_eq!(report.rests.len(), 2);
    assert!(report.rests.iter().all(|r| r.status == Status::Fail));
    let holder = |member| {
        let lift = report
            .results
            .iter()
            .find(|r| r.member == member && r.claim.kind == ClaimKind::Lift)
            .expect("a disc's lift");
        assert_eq!(lift.status, Status::Pass, "{lift:?}");
        lift.holder
    };
    assert_eq!(holder(2), Some(5));
    assert_eq!(holder(1), Some(2));
}

#[test]
fn the_glued_assembly_example_is_fully_constrained_clear_ordered_and_reachable() {
    let path = PathBuf::from(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ));
    let r = compile_path(&path);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    // The disc sits on the round pocket floor, the board in its pocket corner, the
    // lid on the tray top, the pad on the lid top — all derived from the frames.
    assert_eq!(s.placement(1).unwrap().trans, [18.0, 20.0, 9.0]);
    assert_eq!(s.placement(2).unwrap().trans, [36.0, 13.8, 10.0]);
    assert_eq!(s.placement(3).unwrap().trans, [0.0, 0.0, 12.0]);
    assert_eq!(s.placement(4).unwrap().trans, [40.0, 26.0, 14.0]);

    let mut b = OcctBackend::new();
    let mut loose = loose_parts(&d, &g, &s);
    assert!(!loose.has_definite_loose());
    let report = prove_retention(&d, &g, &s, &loose, &mut b);
    assert_eq!(report.results.len(), 4, "disc + board, lift + spin each");
    for r in &report.results {
        assert_eq!(r.status, Status::Pass, "{r:?}");
    }
    let disc_spin = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert!(
        disc_spin.detail.contains("axisymmetric"),
        "{}",
        disc_spin.detail
    );
    let board_spin = report
        .results
        .iter()
        .find(|r| r.member == 2 && r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert_eq!(
        board_spin.blockers,
        vec![0],
        "the square pocket form-locks the board"
    );
    apply_retention(&mut loose, &report);
    assert!(!loose.has_loose(), "{loose:?}");

    let collisions = check_collisions(&d, &g, &mut b);
    assert!(!collisions.has_collision());
    assert_eq!(collisions.indeterminate(), 0);

    let access = check_accessibility(&d, &g, &s, &mut b);
    assert_eq!(access.reachable(), 3, "{:?}", access.fasteners);

    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
    let pos = |m: usize| order.order.iter().position(|&x| x == m).unwrap();
    assert!(
        pos(1) < pos(3) && pos(2) < pos(3),
        "seat disc + board before the lid"
    );
    assert!(pos(3) < pos(4), "the pad goes on the lid");
}

#[test]
fn insertion_order_is_found_whatever_order_the_members_are_written_in() {
    // Lid listed FIRST: an insertion-greedy would place it and strand the nested
    // parts; the disassembly search still finds "nest first, then close the lid".
    let src = example_source().replace(
        "assembly(base, disc, board, cover, pad)",
        "assembly(base, cover, pad, disc, board)",
    );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let order = solve_order(&d, &g, &s, &mut OcctBackend::new());
    assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
    let pos = |m: usize| order.order.iter().position(|&x| x == m).unwrap();
    // members: 0 base, 1 cover, 2 pad, 3 disc, 4 board
    assert!(pos(3) < pos(1) && pos(4) < pos(1), "{:?}", order.order);
}

#[test]
fn without_the_lid_the_nested_parts_are_not_retained_e0366() {
    let src = example_source()
        .replace("    bolt(base.h1, cover.h1, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h2, cover.h2, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h3, cover.h3, cap_screw(M2, 6));\n", "")
        .replace(
            "    glue(cover.pad_spot, pad.bottom);       // adhesive bond\n",
            "",
        )
        .replace(
            "assembly(base, disc, board, cover, pad)",
            "assembly(base, disc, board)",
        );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let disc_lift = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(disc_lift.status, Status::Fail);
    assert!(
        disc_lift.detail.contains("nothing blocks"),
        "{}",
        disc_lift.detail
    );
    apply_retention(&mut loose, &report);
    assert!(loose.has_definite_loose());
    assert!(loose
        .loose
        .iter()
        .all(|l| l.reason == LooseReason::Unretained));
    let diags = retention_diagnostics(&d, &report);
    assert!(diags.iter().all(|d| d.code.as_deref() == Some("E0366")));
    assert!(
        diags[0]
            .message
            .contains("lifting out along (0.000, 0.000, 1.000)"),
        "{}",
        diags[0].message
    );
}

#[test]
fn a_cover_fastened_only_to_the_nested_part_does_not_retain_it() {
    // The lid is bolted to the DISC, not the tray: it would lift out with the disc,
    // so it cannot count as the disc's retainer.
    let src = example_source()
        .replace("bolt(base.h1, cover.h1, cap_screw(M2, 6));", "glue(disc.top, cover.under);")
        .replace("    bolt(base.h2, cover.h2, cap_screw(M2, 6));\n", "")
        .replace("    bolt(base.h3, cover.h3, cap_screw(M2, 6));\n", "")
        .replace(
            "provide(disc.seat,   Disc  { d: 20.0mm }, disc);",
            "provide(disc.seat,   Disc  { d: 20.0mm }, disc);
             provide(disc.top, Disc { d: 20.0mm }, move(disc, 0.0mm, 0.0mm, 2.5mm));
             provide(cover.under, Disc { d: 20.0mm }, move(cylinder(2.0mm, 1.0mm, datum_z()), 18.0mm, 20.0mm, 0.0mm));",
        );
    let d = design_of(&src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let disc_lift = report
        .results
        .iter()
        .find(|r| r.member == 1 && r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(disc_lift.status, Status::Fail, "{disc_lift:?}");
    assert!(
        disc_lift.blockers.is_empty(),
        "the lid goes along: {disc_lift:?}"
    );
}

#[test]
fn a_square_board_in_a_round_pocket_is_free_to_spin() {
    let src = r#"
        struct Seat { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let pocket = move(cylinder(30.0mm, 5.0mm, z), 25.0mm, 25.0mm, 8.0mm);
            let tray = cut(box(50.0mm, 50.0mm, 10.0mm), pocket);
            provide(tray.seat, Seat { d: 30.0mm }, pocket);
            let board = move(box(12.0mm, 12.0mm, 1.6mm), -6.0mm, -6.0mm, 0.0mm);
            provide(board.seat, Seat { d: 30.0mm }, cylinder(1.0mm, 1.0mm, z));
            nest(tray.seat, board.seat);
            return assembly(tray, board);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut OcctBackend::new());
    let spin = report
        .results
        .iter()
        .find(|r| r.claim.kind == ClaimKind::Spin)
        .unwrap();
    assert_eq!(spin.status, Status::Fail, "{spin:?}");
    assert!(spin.detail.contains("free to spin"));
}

#[test]
fn a_panel_mounted_socket_passes_through_its_hole_and_is_fully_constrained() {
    let src = r#"
        struct Panel { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let plate = cut(box(40.0mm, 40.0mm, 2.0mm), move(cylinder(10.0mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
            provide(plate.hole, Panel { d: 10.0mm }, move(cylinder(10.0mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            // flange (above the contact plane) + body (below it, through the hole)
            let socket = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(9.6mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
            provide(socket.flange, Panel { d: 10.0mm }, cylinder(14.0mm, 1.5mm, z));
            panel_mount(plate.hole, socket.flange);
            return assembly(plate, socket);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    assert_eq!(s.placement(1).unwrap().trans, [20.0, 20.0, 2.0]);
    assert!(!loose_parts(&d, &g, &s).has_loose());
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(
        !col.has_collision() && col.indeterminate() == 0,
        "{:?}",
        col.pairs
    );
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
}

#[test]
fn a_located_bayonet_is_not_ordered_by_a_straight_withdrawal_alone() {
    // The plug sits on the plate top (a straight +Z withdrawal is clear), but its
    // bayonet twist is not swept: Indeterminate, never Ordered.
    let src = r#"
        struct Lug { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let plate = box(40.0mm, 40.0mm, 2.0mm);
            provide(plate.mouth, Lug { d: 10.0mm }, move(cylinder(10.0mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            let plug = cylinder(14.0mm, 3.0mm, z);
            provide(plug.seat, Lug { d: 10.0mm }, cylinder(10.0mm, 1.0mm, z));
            bayonet(plate.mouth, plug.seat, 30deg);
            return assembly(plate, plug);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(says(&order), Says::NotMeasured, "{}", order.detail);
    assert!(order.detail.contains("bayonet"), "{}", order.detail);
    // Value: protects=the place a machine is locked into needs no twist of its own, located or not;
    // fails_when=the twist is asked for before the place is left out (INDETERMINATE); why_new=no place had
    // a turned placement; seam=none
    let plug = "let plug = cylinder(14.0mm, 3.0mm, z);";
    assert!(src.contains(plug), "the design changed");
    let placed = src
        .replace(plug, "let plug = reference(cylinder(14.0mm, 3.0mm, z));")
        .replace("return assembly", "place(plug); return assembly");
    let bare = ", move(cylinder(10.0mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm)";
    let unlocated = placed
        .replace(bare, "")
        .replace("}, cylinder(10.0mm, 1.0mm, z))", "})");
    for (src, located) in [(placed, true), (unlocated, false)] {
        let d = design_of(&src);
        let mut kinds = d.connectors.iter();
        assert_eq!(kinds.all(|c| connector_is_located(&d, c)), located);
        let g = build_graph(&d);
        let order = solve_order(&d, &g, &solve(&d, &g), &mut b);
        assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
        assert_eq!(order.order, [0]);
    }
}

#[test]
fn a_part_nested_in_a_tilted_pocket_is_placed_and_collision_free() {
    // A 30°-tilted round pocket (the cutter is the locator) in a thick block.
    let src = r#"
        struct Seat { d: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let cutter = move(rotate(cylinder(20.4mm, 30.0mm, z), 1, 0, 0, 30deg), 30.0mm, 30.0mm, 10.0mm);
            let block = cut(box(60.0mm, 60.0mm, 30.0mm), cutter);
            provide(block.seat, Seat { d: 20.0mm }, cutter);
            let disc = cylinder(20.0mm, 3.0mm, z);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            nest(block.seat, disc.seat);
            return assembly(block, disc);
        }
    "#;
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(!col.has_collision(), "{:?}", col.pairs);
    assert_eq!(col.indeterminate(), 0);
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
    // Nothing closes over it: lifting out along the tilted axis is free.
    let loose = loose_parts(&d, &g, &s);
    let report = prove_retention(&d, &g, &s, &loose, &mut b);
    let lift = report
        .results
        .iter()
        .find(|r| r.claim.kind == ClaimKind::Lift)
        .unwrap();
    assert_eq!(lift.status, Status::Fail);
    let [_, y, zz] = lift.claim.axis;
    assert!((y + 0.5).abs() < 1e-9 && (zz - 0.75f64.sqrt()).abs() < 1e-9);
}

/// A LONG beam withdrawn past a post whose arm reaches over its far end: the sweep measures
/// only the beam's end near the post (the moving body CLIPPED to where it can meet the
/// static one) and still finds it blocked — the beam goes in before the post. Without the
/// arm over it, the beam is free and comes out first (goes in last).
#[test]
fn a_long_beam_under_a_post_arm_goes_in_before_the_post() {
    let src = |arm_y: &str| {
        r#"
        struct Spot { w: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let plate = box(400.0mm, 60.0mm, 5.0mm);
            provide(plate.beam_spot, Spot { w: 20.0mm }, move(box(300.0mm, 20.0mm, 1.0mm), 20.0mm, 20.0mm, 5.0mm));
            provide(plate.post_spot, Spot { w: 10.0mm }, move(box(10.0mm, 10.0mm, 1.0mm), 300.0mm, 45.0mm, 5.0mm));
            let beam = box(300.0mm, 20.0mm, 20.0mm);
            provide(beam.bottom, Spot { w: 20.0mm }, box(300.0mm, 20.0mm, 1.0mm));
            let post = fuse(box(10.0mm, 10.0mm, 30.0mm), move(box(10.0mm, 30.0mm, 5.0mm), 0.0mm, ARM_Y, 25.0mm));
            provide(post.bottom, Spot { w: 10.0mm }, box(10.0mm, 10.0mm, 1.0mm));
            glue(plate.beam_spot, beam.bottom);
            glue(plate.post_spot, post.bottom);
            return assembly(plate, beam, post);
        }
    "#
        .replace("ARM_Y", arm_y)
    };
    for (arm_y, want) in [("-25.0mm", vec![0, 1, 2]), ("0.0mm", vec![0, 2, 1])] {
        let d = design_of(&src(arm_y));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut b = OcctBackend::new();
        let order = solve_order(&d, &g, &s, &mut b);
        assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
        assert_eq!(order.order, want, "arm at y {arm_y}: {}", order.detail);
    }
}

/// A committed fixture under `tests/fixtures/`.
fn fixture(name: &str) -> String {
    let path = PathBuf::from(format!(
        "{}/tests/fixtures/{name}",
        env!("CARGO_MANIFEST_DIR")
    ));
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// `src` with every `(from, to)` replaced — each must occur (a fixture edit that drops one
/// would silently test the unswapped design).
fn swapped(src: &str, pairs: &[(&str, &str)]) -> String {
    let mut out = src.to_string();
    for (from, to) in pairs {
        assert!(
            out.contains(from),
            "the fixture no longer contains `{from}`"
        );
        out = out.replace(from, to);
    }
    out
}

/// The insertion order of `src` under the pruned search, asserted equal to the exhaustive
/// reference's.
fn order_both_searches(src: &str) -> InsertionOrder {
    let d = design_of(src);
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let pruned = solve_order_with_search(
        &d,
        &g,
        &s,
        &mut OcctBackend::new(),
        &[],
        OrderSearch::Pruned,
    );
    let exhaustive = solve_order_with_search(
        &d,
        &g,
        &s,
        &mut OcctBackend::new(),
        &[],
        OrderSearch::Exhaustive,
    );
    assert_eq!(
        pruned, exhaustive,
        "the pruned search diverged from the reference"
    );
    pruned
}

const BEAM_SWAP: &[(&str, &str)] = &[
    ("glue(left.top, beam.l);", "glue(beam.l, left.top);"),
    ("glue(right.top, beam.r);", "glue(beam.r, right.top);"),
];
const POST_SWAP: &[(&str, &str)] = &[
    ("glue(base.p1, left.bottom);", "glue(left.bottom, base.p1);"),
    (
        "glue(base.p2, right.bottom);",
        "glue(right.bottom, base.p2);",
    ),
];

/// A user's frame: `glue(post.top, beam.l)` and `glue(beam.l, post.top)` place the beam
/// identically, so they must order identically. Before, each part withdrew along its
/// first connector's axis with the SIGN taken from the operand order: with the beam
/// written first it "withdrew" down into the posts and the frame was reported trapped.
#[test]
fn glue_operand_order_never_changes_the_insertion_verdict_or_order() {
    let fwd = fixture("glue_frame.datum");
    let variants = [
        ("as written", fwd.clone()),
        ("beam glue swapped", swapped(&fwd, BEAM_SWAP)),
        ("post glue swapped", swapped(&fwd, POST_SWAP)),
        (
            "every glue swapped",
            swapped(&swapped(&fwd, BEAM_SWAP), POST_SWAP),
        ),
    ];
    for (what, src) in &variants {
        let order = order_both_searches(src);
        assert_eq!(says(&order), Says::Ordered, "{what}: {}", order.detail);
        // The beam lifts off first, then the posts: it goes in last.
        assert_eq!(order.order, vec![0, 2, 1, 3], "{what}: {}", order.detail);
    }
}

const FLOOR_FIRST: &str =
    "    glue(ground.floor_spot, bracket.bottom);\n    glue(ground.wall_spot, bracket.side);\n";
const WALL_FIRST: &str =
    "    glue(ground.wall_spot, bracket.side);\n    glue(ground.floor_spot, bracket.bottom);\n";

/// A bracket glued to a floor (lifting off hits the arm above it) AND to a wall (sliding
/// off it is clear): it leaves along whichever connector's axis is clear, so the order
/// does not depend on which glue line is written first (before: floor first = trapped).
#[test]
fn a_part_leaves_along_whichever_of_its_connectors_axes_is_clear() {
    let src = fixture("glue_corner.datum");
    let variants = [
        ("floor glue first", src.clone()),
        (
            "wall glue first",
            swapped(&src, &[(FLOOR_FIRST, WALL_FIRST)]),
        ),
        (
            "wall glue first, operands swapped",
            swapped(
                &src,
                &[
                    (FLOOR_FIRST, WALL_FIRST),
                    (
                        "glue(ground.wall_spot, bracket.side);",
                        "glue(bracket.side, ground.wall_spot);",
                    ),
                ],
            ),
        ),
    ];
    for (what, src) in &variants {
        let order = order_both_searches(src);
        assert_eq!(says(&order), Says::Ordered, "{what}: {}", order.detail);
        assert_eq!(order.order, vec![0, 1], "{what}");
    }
}

/// A second wall closes both mate axes. The bracket can still slide sideways
/// to the open end of the channel. The fallback must record that path.
#[test]
fn a_bracket_with_blocked_mate_axes_can_leave_through_an_open_end() {
    let src = swapped(
        &fixture("glue_corner.datum"),
        &[(
            "let ground = fuse(floor, wall, arm);",
            "let ground = fuse(floor, wall, arm, move(box(5.0mm, 40.0mm, 45.0mm), 25.0mm, 0.0mm, 0.0mm));",
        )],
    );
    let order = order_both_searches(&src);
    assert_eq!(says(&order), Says::Ordered, "{}", order.detail);
    let path = &order.rigid_paths[&1];
    assert!(path.poses.last().unwrap().offset[1].abs() > 20.0);
}

/// A 0.5 mm shim glued on a 1 mm sheet, under a roof, can only be placed sideways. Down passes through the
/// sheet within 1.5 mm of travel — under the 2 mm sample step, caught by the near-seat
/// resampling. Under a THICK roof every sample that reaches it holds the shim wholly
/// INSIDE the roof — caught by the boolean because the kernel separation of a nested pair is
/// 0 (before, the pruned search took the positive BOUNDARY distance as proof of clearance
/// and ordered the trapped shim; the exhaustive reference did not).
#[test]
fn a_thin_part_never_passes_through_material_between_two_samples() {
    let src = fixture("glue_shim.datum");
    let thick = swapped(
        &src,
        &[(
            "roof_z: Length = 2.0mm, roof_h: Length = 2.0mm",
            "roof_z: Length = 6.0mm, roof_h: Length = 10.0mm",
        )],
    );
    for (what, src) in [("thin roof", src), ("thick roof", thick)] {
        let order = order_both_searches(&src);
        assert_eq!(says(&order), Says::Ordered, "{what}: {}", order.detail);
        let path = &order.rigid_paths[&1];
        assert!(
            path.poses.iter().all(|p| p.offset[2].abs() < 1e-8),
            "{what}: {path:?}"
        );
    }
}

/// The kernel SEPARATION is `0` for touching, overlapping AND nested solids — also when
/// the container is a COMPOUND (a boolean result), where OCCT's boundary distance (and its
/// own "inner solution") reads the nested body as apart; a body in a VOID of a hollow solid
/// is apart.
#[test]
fn the_kernel_separation_of_a_solid_nested_in_a_boolean_result_is_zero() {
    let mut b = OcctBackend::new();
    let slab = b.box3(40.0, 40.0, 10.0).unwrap();
    let post = b.box3(5.0, 40.0, 30.0).unwrap();
    let holder = b.fuse(slab, post).unwrap();
    let chip = b.box3(10.0, 10.0, 0.5).unwrap();
    let inside = b.translate(chip, 15.0, 15.0, 4.0).unwrap();
    assert_eq!(
        b.separation(inside, holder).unwrap(),
        0.0,
        "nested in the fused slab"
    );
    assert_eq!(
        b.separation(holder, inside).unwrap(),
        0.0,
        "either argument order"
    );
    let above = b.translate(chip, 15.0, 15.0, 12.0).unwrap();
    let d = b.separation(above, holder).unwrap();
    assert!((d - 2.0).abs() < 1e-6, "2 mm above the slab: {d}");
    // A hollow block (an inner void) with the chip inside the void: apart, no overlap.
    let block = b.box3(30.0, 30.0, 30.0).unwrap();
    let void = b.box3(20.0, 20.0, 20.0).unwrap();
    let void = b.translate(void, 5.0, 5.0, 5.0).unwrap();
    let hollow = b.cut(block, void).unwrap();
    let in_void = b.translate(chip, 10.0, 10.0, 10.0).unwrap();
    let d = b.separation(in_void, hollow).unwrap();
    assert!((d - 5.0).abs() < 1e-6, "5 mm from the void's floor: {d}");
    assert!(b.common_volume(in_void, hollow).unwrap().abs() < 1e-6);
}

/// `separation` measures the BOUNDARY gap without BRepExtrema's per-vertex inner solution
/// (minutes on a swept B-spline body against a big compound) and decides nesting with one
/// probe per piece instead: a bare solid inside a bare solid, and a loose FACE (no solid
/// holds it) inside a solid, still read 0 — in either argument order — and a piece that
/// is outside stays apart.
#[test]
fn the_kernel_separation_of_bare_nested_solids_and_loose_faces_is_zero() {
    let mut b = OcctBackend::new();
    let outer = b.box3(40.0, 40.0, 10.0).unwrap();
    let chip = b.box3(10.0, 10.0, 0.5).unwrap();
    let inside = b.translate(chip, 15.0, 15.0, 4.0).unwrap();
    assert_eq!(
        b.separation(inside, outer).unwrap(),
        0.0,
        "bare solid in bare solid"
    );
    assert_eq!(
        b.separation(outer, inside).unwrap(),
        0.0,
        "either argument order"
    );
    // A compound of a far solid and a loose square face lifted into the box.
    let face = b
        .profile(&[(5.0, 5.0), (8.0, 5.0), (8.0, 8.0), (5.0, 8.0)])
        .unwrap();
    let face_in = b.translate(face, 0.0, 0.0, 5.0).unwrap();
    let far = b.translate(chip, 100.0, 0.0, 0.0).unwrap();
    let mixed = b.compound(&[far, face_in]).unwrap();
    assert_eq!(
        b.separation(mixed, outer).unwrap(),
        0.0,
        "a loose face inside the box"
    );
    assert_eq!(
        b.separation(outer, mixed).unwrap(),
        0.0,
        "either argument order"
    );
    let face_out = b.translate(face, 0.0, 0.0, 13.0).unwrap();
    let apart = b.compound(&[far, face_out]).unwrap();
    let d = b.separation(apart, outer).unwrap();
    assert!((d - 3.0).abs() < 1e-6, "the face 3 mm above the box: {d}");
}

// Value: protects=the pruned search and its exhaustive reference agree on every order with
// hardware in it: the members, the bolts' and nuts' places, their ways, and what is stuck; a bolt
// waits for a part its head would stop, also where it has no position;
// fails_when=a box gate, a memo or the mesh judgement treats an item of hardware otherwise than
// the reference sweeps it, or the order does not ask whether a part passes a bolt's head; why_new=hardware is swept by the same tables as the parts now;
// seam=none; no_claim=a design with a mechanism or springs.
#[test]
fn both_searches_agree_on_the_hardware() {
    let bolted = |name: &str| {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../datum-cli/tests/fixtures/hardware/"
        );
        std::fs::read_to_string(format!("{path}{name}.datum")).expect("read the fixture")
    };
    let nut = include_str!("../../../examples/panel_mount_nut.datum");
    let washer = include_str!("../../../examples/glued_assembly.datum");
    // The ring lies round the post, under the bolt's head: that is wider than its bore.
    let ring = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { process cnc_mill; emit posted(); }
        fn drilled(d: Length) -> Solid {
            let body = bore_hole(cylinder(d, 6mm, datum_z()), 8mm, datum_z());
            provide(body.bore, Bore { d: 8mm, fit: H12 });
            return body;
        }
        fn posted() -> Part {
            let base = drilled(40mm);
            let post = drilled(12mm);
            let ring = move(bore_hole(cylinder(30mm, 4mm, datum_z()), 12.5mm, datum_z()), 0mm, 0mm, 6mm);
            bolt(base.bore, post.bore, cap_screw(M8, 20));
            return assembly(base, post, ring);
        }
    "#;
    // How many parts are in when each piece goes in, and how many cannot.
    let cases: [(String, &[usize], usize); 10] = [
        (bolted("recessed_bolt_under_cover"), &[2, 2], 0),
        (bolted("bolt_in_the_way"), &[3], 0),
        (bolted("one_bolt_waits"), &[2, 3], 0),
        (bolted("mixed_bolts"), &[2, 2, 2, 2, 2], 0),
        (bolted("bolt_under_roof"), &[], 1),
        (bolted("roof_of_the_clamped"), &[], 1),
        (nut.to_string(), &[1], 0),
        (washer.to_string(), &[4, 4, 4], 0),
        (
            include_str!("../../../examples/blocked_screw.datum").to_string(),
            &[],
            2,
        ),
        (ring.to_string(), &[3], 0),
    ];
    for (src, after, stuck) in cases {
        let order = order_both_searches(&src);
        let found: Vec<usize> = order.hardware.iter().map(|h| h.after).collect();
        assert_eq!(
            (&found[..], order.stuck_hardware.len()),
            (after, stuck),
            "{order:#?}"
        );
        assert_eq!(order.is_ordered(), stuck == 0, "{}", order.detail);
    }
}

// Value: protects=the bolts of a design with a ride: what a link carries is bolted on the bench,
// before the cap over the bolt; a bolt in the way of the chain goes in after it; and there is no
// order when a bolt has no room of its own, hits another link of the closed chain, or is all that
// tells its link from one that fits through (by its washer, by the part it clamps, by going in
// before the chain); one into a `reference(…)` on a link waits for the chain; fails_when=bolts are judged past their own link
// alone, or with everything a link ever carries already on it, or links alike but for their bolts
// share one verdict, or the circulation moves the chain without its bolts; why_new=no design had
// both a ride and a bolt; seam=none; no_claim=how a carried part without a bolt gets onto its
// link.
#[test]
fn bolts_on_and_beside_a_rides_chain() {
    let good = include_str!("../../datum-cli/tests/fixtures/mounting/bolted_chain.datum");
    let edit = |src: &str, edits: &[(&str, &str)]| {
        edits.iter().fold(src.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the fixture changed: {from}");
            src.replace(from, to)
        })
    };
    let edited = |edits: &[(&str, &str)]| edit(good, edits);
    // Two links alike, a roof just over their bolts, and a washer under one of these.
    let one_washer = edited(&[
        ("b1, arm1, pad1, a2", "b1, a2"),
        ("tag5, cap5, a6", "tag5, a6"),
        ("    glue(b1.pin, arm1.pin);\n", ""),
        ("    glue(arm1.end, pad1.end);\n", ""),
        ("    bolt(arm1.hole, pad1.hole, cap_screw(M3, 6));\n", ""),
        ("    glue(tag5.rim, cap5.rim);\n", ""),
        ("roof(top + 11mm", "roof(top + 6.2mm"),
        (
            "bolt(b5.hole, tag5.hole, cap_screw(M3, 8)",
            "bolt(b5.hole, tag5.hole, cap_screw(M3, 8), plain_washer(M3)",
        ),
    ]);
    // A washer under both, but one of the tags is bought: its bolt is not in yet when the chain is
    // pulled in.
    let one_waits = edit(
        &one_washer,
        &[
            ("let tag7 = tag(top)", "let tag7 = reference(tag(top))"),
            (
                "bolt(b7.hole, tag7.hole, cap_screw(M3, 8)",
                "bolt(b7.hole, tag7.hole, cap_screw(M3, 8), plain_washer(M3)",
            ),
        ],
    );
    // Every ball link with the same tag, cap and bolt. That of `b1` holds the cap and stands on
    // it, the others hold the tag and are under the cap: were they one kind, two pitches would
    // stand for the whole way round, and `b1` is not under the roof in these.
    let one_over_its_cap = {
        let src = edited(&[
            (
                "b1, arm1, pad1, a2, b3,",
                "b1, tag1, cap1, a2, b3, tag3, cap3,",
            ),
            ("b7, tag7", "b7, tag7, cap7"),
            ("roof(top + 11mm", "roof(top + 9.5mm"),
            (
                "    let body = cut(hood, move(box(8mm, 8mm, 4mm), 9mm, -4mm, top + 3mm));\n",
                "    let shank = move(cylinder(3.4mm, 9mm, datum_z()), 13mm, 0mm, top);
    let body = cut(cut(hood, move(box(8mm, 8mm, 4mm), 9mm, -4mm, top + 3mm)), shank);
    provide(body.hole, Hole { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 13mm, 0mm, top));
    provide(body.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, top));\n",
            ),
        ]);
        let (before, rest) = src.split_once("    let arm1 =").expect("the carried parts");
        let (_, after) = rest.split_once("    let floor =").expect("the structure");
        let carried = [(1, "cap"), (3, "tag"), (5, "tag"), (7, "tag")].map(|(k, held)| {
            format!(
                "    let tag{k} = tag(top);
    let cap{k} = cap(top);
    glue(b{k}.pin, tag{k}.pin);
    glue(b{k}.pin, cap{k}.pin);
    bolt(b{k}.hole, {held}{k}.hole, cap_screw(M3, 12));\n"
            )
        });
        format!("{before}{}    let floor ={after}", carried.concat())
    };
    let no_order = [
        (
            edited(&[("cylinder(2.5mm, 4mm", "cylinder(2.5mm, 1mm")]),
            "`b7` (part #15) has no hole for its shank there",
            BOLTS,
        ),
        (
            edited(&[(
                "pad1.hole, cap_screw(M3, 6)",
                "pad1.hole, cap_screw(M3, 10)",
            )]),
            "`ISO 4762 M3x10` runs into `b3` (part #9) in the closed chain",
            COLLIDE,
        ),
        (
            one_washer.clone(),
            "link 5's tag5 collides with cover while threaded along the path",
            COLLIDE,
        ),
        (
            one_waits,
            "link 5's tag5 collides with cover while threaded along the path",
            COLLIDE,
        ),
        // (Under the roof there is no room for its tool then.)
        (
            edited(&[("let tag5 = tag(top)", "let tag5 = reference(tag(top))")]),
            "`cover` (part #2) is in the way of its tool",
            Says::NotFound,
        ),
    ];
    std::thread::scope(|s| {
        s.spawn(|| {
            let order = order_both_searches(good);
            assert!(order.is_ordered(), "{}", order.detail);
            let design = design_of(good);
            let names = member_display_names(&design, &build_graph(&design));
            let after = |h: &HardwareStep| names[order.order[h.after - 1]].as_str();
            let bolts = order.hardware.iter().map(|h| (after(h), h.bench));
            let wanted = [
                ("pad1", true),
                ("tag5", true),
                ("tag7", true),
                ("tag7", false),
            ];
            assert_eq!(bolts.collect::<Vec<_>>(), wanted);
            // And so it is told: the cap has a step of its own after the bolt it covers.
            let solved = solve(&design, &build_graph(&design));
            let steps = instructions(&design, &build_graph(&design), &solved, &order).steps;
            let at = |what: &str| {
                let step = steps.iter().position(|s| s.text.contains(what));
                step.unwrap_or_else(|| panic!("no {what:?}: {steps:#?}"))
            };
            let sequence = [
                "Snap the 8 links",
                "Bond `tag5` to `b5`",
                "holds `tag5` to `b5`",
                "Bond `cap5` to `tag5`",
                "Put the open chain into its track",
                "holds `guard1` to `track`",
            ];
            for pair in sequence.windows(2) {
                assert!(at(pair[0]) < at(pair[1]), "{pair:?}: {steps:#?}");
            }
        });
        for (src, why, said) in &no_order {
            s.spawn(move || {
                let design = design_of(src);
                let graph = build_graph(&design);
                let solved = solve(&design, &graph);
                let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
                assert_eq!(says(&order), *said, "{}", order.detail);
                assert!(order.detail.contains(why), "{}", order.detail);
                // (And only of the rest is it said that there is an order.)
                let told = order.detail.matches("insertion order exists").count();
                let rest =
                    "the rest of the assembly orders: a collision-free insertion order exists";
                assert_eq!(order.detail.matches(rest).count(), told, "{}", order.detail);
            });
        }
        // A bought tag: its bolt goes in when the chain is where it stays.
        s.spawn(|| {
            let design = design_of(&edited(&[(
                "let tag7 = tag(top)",
                "let tag7 = reference(tag(top))",
            )]));
            let graph = build_graph(&design);
            let solved = solve(&design, &graph);
            let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
            assert!(order.is_ordered(), "{}", order.detail);
            let steps = instructions(&design, &graph, &solved, &order).steps;
            let at = |what: &str| steps.iter().position(|s| s.text.contains(what));
            let (closed, bolt) = (at("that closes the chain"), at("holds `tag7` to `b7`"));
            assert!(closed.is_some() && closed < bolt, "{steps:#?}");
        });
        // Round and round, only the higher bolt meets the roof.
        for (src, higher) in [(&one_washer, "tag5"), (&one_over_its_cap, "cap1")] {
            s.spawn(move || {
                let design = design_of(src);
                let graph = build_graph(&design);
                let names = member_display_names(&design, &graph);
                let motion = check_rides(&design, &graph, &mut OcctBackend::new()).remove(0);
                let pairs = motion.expect("a ride").clearance.expect("measured").pairs;
                let hit: Vec<_> = pairs
                    .iter()
                    .filter(|p| p.status != Status::Pass)
                    .map(|p| (names[p.a].as_str(), names[p.b].as_str()))
                    .collect();
                assert_eq!(hit, [(higher, "cover")]);
            });
        }
    });
}

// Value: protects=a step that puts something onto a link of a chain is checked with the chain as it
// is by then (#191): in its straight line, the links beside that one in place; where that is blocked
// it goes on before its link is snapped on, and where the loaded link cannot be snapped on either
// there is no order and no proof that there is none; fails_when=the steps snap the chain together
// first and then slide a tag along it through the lugs of the links beside, or its bolt through a slot
// too narrow for the shank that no sample of the way meets, or a hood that is in the way of the next
// link is refused although it goes on afterwards, bolted or glued; why_new=each load was judged past
// its own link alone; seam=none; no_claim=whether the loads clear each other all the way round
#[test]
fn what_a_link_carries_goes_on_past_the_links_beside_it() {
    let fixture = include_str!("../../datum-cli/tests/fixtures/mounting/bolted_chain.datum");
    let edit = |src: &str, edits: &[(&str, &str)]| {
        edits.iter().fold(src.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the fixture changed: {from}");
            src.replace(from, to)
        })
    };
    let one_load = edit(
        fixture,
        &[
            ("b1, arm1, pad1, a2", "b1, a2"),
            ("tag5, cap5, a6, b7, tag7", "tag5, a6, b7"),
            ("    glue(b1.pin, arm1.pin);\n", ""),
            ("    glue(arm1.end, pad1.end);\n", ""),
            ("    bolt(arm1.hole, pad1.hole, cap_screw(M3, 6));\n", ""),
            ("    glue(tag5.rim, cap5.rim);\n", ""),
            ("    glue(b7.pin, tag7.pin);\n", ""),
            ("    bolt(b7.hole, tag7.hole, cap_screw(M3, 8));\n", ""),
        ],
    );
    // The tag of `b5` goes into a channel along the chain, and `b3` and `b7` have a lug as high.
    let in_a_channel = edit(
        &one_load,
        &[
            ("(b3, b3r, b3f) = ball_link", "(b3, b3r, b3f) = lugged"),
            ("(b7, b7r, b7f) = ball_link", "(b7, b7r, b7f) = lugged"),
            ("(b5, b5r, b5f) = ball_link", "(b5, b5r, b5f) = channelled"),
            (
                "/// Keeps what a bolt holds from turning.",
                "fn lugged(j: Joint, pitch: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = ball_link(j, pitch);
    return (fuse(link, move(box(4mm, 8mm, 5mm), 11mm, -4mm, j.mover_top + 4mm)), rear, front);
}

fn channelled(j: Joint, pitch: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = ball_link(j, pitch);
    let top = j.mover_top + 4mm;
    let inside = move(box(10mm, 8.4mm, 3.4mm), 8mm, -4.2mm, top);
    let channel = cut(move(box(10mm, 14mm, 7mm), 8mm, -7mm, top - 2mm), inside);
    let open = cut(channel, move(cylinder(7mm, 6mm, datum_z()), 13mm, 0mm, top));
    let body = cut(fuse(link, open), move(cylinder(2.5mm, 4mm, datum_z()), 13mm, 0mm, top - 4mm));
    provide(body.hole, Hole { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 13mm, 0mm, top));
    provide(body.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, top));
    return (body, rear, front);
}

/// Keeps what a bolt holds from turning.",
            ),
        ],
    );
    // What is bolted on below `a4` reaches over the bar of `b5`, which comes down onto `a4`.
    let over_the_next = edit(
        &one_load,
        &[
            ("- 4.5mm;", "- 12mm;"),
            ("a4, b5, tag5, a6", "a4, hood4, b5, a6"),
            ("    let tag5 = tag(top);\n", ""),
            ("    glue(b5.pin, tag5.pin);\n", ""),
            ("    let cap5 = cap(top);\n", ""),
            (
                "    bolt(b5.hole, tag5.hole, cap_screw(M3, 8));\n",
                "    let hood4 = hood(j);
    glue(a4.pin, hood4.pin);
    bolt(a4.hole, hood4.hole, cap_screw(M3, 6));\n",
            ),
            (
                "    let (a4, a4r, a4f) = cup_link(j, pitch);",
                "    let (raw4, a4r, a4f) = cup_link(j, pitch);
    let a4 = cut(raw4, move(cylinder(2.5mm, 4mm, datum_z()), 13mm, 0mm, 0mm));
    provide(a4.hole, Hole { d: 3mm }, below());
    provide(a4.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, 0mm));",
            ),
            (
                "/// Keeps what a bolt holds from turning.",
                "fn below() -> Solid {
    return move(rotate(cylinder(3mm, 1mm, datum_z()), 1, 0, 0, 180deg), 13mm, 0mm, 0mm);
}

fn hood(j: Joint) -> Solid {
    let over = 4mm + j.receiver_bottom + j.mover_top + 4.5mm;
    let foot = move(box(8mm, 13mm, 3mm), 9mm, -9mm, -3mm);
    let column = move(box(8mm, 4mm, over + 6mm), 9mm, -9mm, -3mm);
    let plate = move(box(23mm, 13mm, 3mm), 9mm, -9mm, over);
    let hole = move(cylinder(3.4mm, 5mm, datum_z()), 13mm, 0mm, -4mm);
    let body = cut(fuse(fuse(foot, column), plate), hole);
    provide(body.hole, Hole { d: 3mm }, below());
    provide(body.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, 0mm));
    return body;
}

/// Keeps what a bolt holds from turning.",
            ),
        ],
    );
    let only_glued = edit(
        &over_the_next,
        &[("    bolt(a4.hole, hood4.hole, cap_screw(M3, 6));\n", "")],
    );
    // A roof over the tag's bolt, which goes on along the chain above the tag: through a slot in a thin
    // wall on `b1`, or into the wall without one on `b5`. (Just where it stands between two samples 2 mm
    // apart.)
    let through_a_slot = |wide: &str| {
        let slot = format!("(b1, b1r, b1f) = walled(j, pitch, {wide})");
        edit(
            &one_load,
            &[
                ("(b1, b1r, b1f) = ball_link(j, pitch)", &slot),
                (
                    "(b5, b5r, b5f) = ball_link(j, pitch)",
                    "(b5, b5r, b5f) = walled(j, pitch, 0mm)",
                ),
                ("(b3, b3r, b3f) = ball_link", "(b3, b3r, b3f) = roofed"),
                ("glue(b5.pin, tag5.pin)", "glue(b3.pin, tag5.pin)"),
                (
                    "bolt(b5.hole, tag5.hole, cap_screw(M3, 8))",
                    "bolt(b3.hole, tag5.hole, cap_screw(M3, 25))",
                ),
                // (`b3` stands straight in the track, and the structure is out of the way.)
                ("b7], 0mm, slide", "b7], -1mm, slide"),
                ("top + 11mm", "top + 60mm"),
                ("top + 17mm", "top + 71mm"),
                (
                    "/// Keeps what a bolt holds from turning.",
                    "fn walled(j: Joint, pitch: Length, slot: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = ball_link(j, pitch);
    let top = j.mover_top + 4mm;
    let foot = move(box(6mm, 18mm, 4mm), 9.4mm, -9mm, top - 4mm);
    let wall = move(box(0.25mm, 18mm, 30mm), 12.4mm, -9mm, top - 1mm);
    let under = move(box(6mm, 8.6mm, 6mm), 9.4mm, -4.3mm, top);
    let open = move(box(6mm, slot + 0.001mm, 40mm), 9.4mm, -slot / 2, top);
    return (fuse(fuse(link, foot), cut(wall, fuse(under, open))), rear, front);
}

fn roofed(j: Joint, pitch: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = ball_link(j, pitch);
    let top = j.mover_top + 4mm;
    let house = move(box(10mm, 12mm, 57mm), 8mm, -6mm, top - 4mm);
    let raw = fuse(link, cut(house, move(box(10mm, 8.6mm, 51mm), 8mm, -4.3mm, top)));
    let body = cut(raw, move(cylinder(2.5mm, 4mm, datum_z()), 13mm, 0mm, top - 4mm));
    provide(body.hole, Hole { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 13mm, 0mm, top));
    provide(body.pin, Hole { d: 1mm }, move(pin(), 10mm, 0mm, top));
    return (body, rear, front);
}

/// Keeps what a bolt holds from turning.",
                ),
            ],
        )
    };
    let [wide_slot, narrow_slot] = ["4.2mm", "2.66mm"].map(through_a_slot);
    // And a wall on `b5` is in the way of the hood from the side.
    let walled_in = edit(
        &over_the_next,
        &[(
            "    let (b5, b5r, b5f) = ball_link(j, pitch);",
            "    let (raw5, b5r, b5f) = ball_link(j, pitch);
    let wall = move(box(9mm, 1.5mm, 8mm), 2mm, -11.2mm, j.mover_top);
    let b5 = fuse(fuse(raw5, move(box(3mm, 8mm, 4mm), 8mm, -11.2mm, j.mover_top)), wall);",
        )],
    );
    let solved = |src: &str| {
        let design = design_of(src);
        let graph = build_graph(&design);
        let solved = solve(&design, &graph);
        let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
        let steps = instructions(&design, &graph, &solved, &order).steps;
        (order, steps)
    };
    let in_turn = |src: &str, wanted: [&str; 4]| {
        let (order, steps) = solved(src);
        assert!(order.is_ordered(), "{}", order.detail);
        let at = wanted.map(|what| {
            let step = steps.iter().position(|s| s.text.contains(what));
            step.unwrap_or_else(|| panic!("no {what:?}: {steps:#?}"))
        });
        assert!(at.is_sorted(), "{at:?}: {steps:#?}");
    };
    std::thread::scope(|s| {
        // (Down past everything beside it.)
        s.spawn(|| {
            in_turn(
                &one_load,
                [
                    "Snap the 8 links",
                    "Bond `tag5` to `b5`",
                    "holds `tag5` to `b5`",
                    "Put the open chain into its track",
                ],
            );
        });
        s.spawn(|| {
            in_turn(
                &in_a_channel,
                [
                    "Take `b5` on its own",
                    "Bond `tag5` to `b5`",
                    "holds `tag5` to `b5`",
                    "Snap the 8 links",
                ],
            );
        });
        s.spawn(|| {
            in_turn(
                &over_the_next,
                [
                    "Snap the 8 links",
                    "Bond `hood4` to `a4`",
                    "holds `hood4` to `a4`",
                    "Put the open chain into its track",
                ],
            );
        });
        s.spawn(|| {
            in_turn(
                &only_glued,
                [
                    "Snap the 8 links",
                    "Snap the 8 links",
                    "Bond `hood4` to `a4`",
                    "Put the open chain into its track",
                ],
            );
        });
        s.spawn(|| {
            in_turn(
                &wide_slot,
                [
                    "Snap the 8 links",
                    "Bond `tag5` to `b3`",
                    "holds `tag5` to `b3`",
                    "Put the open chain into its track",
                ],
            );
        });
        s.spawn(|| {
            in_turn(
                &narrow_slot,
                [
                    "Take `b3` on its own",
                    "Bond `tag5` to `b3`",
                    "holds `tag5` to `b3`",
                    "Snap the 8 links",
                ],
            );
        });
        s.spawn(|| {
            let (order, _) = solved(&walled_in);
            assert!(
                order.is_indeterminate(),
                "{:?}: {}",
                says(&order),
                order.detail
            );
            let told = "not shown to go on past the links beside its own";
            assert!(order.detail.contains(told), "{}", order.detail);
            let codes: Vec<_> = order.chain_diagnostics.iter().map(|d| &d.code).collect();
            assert_eq!(codes, [&Some("W0750".to_string())]);
        });
    });
}

// Value: protects=what a link carries before it is snapped on goes on past the lock collars of that
// link as the snap needs them, parked, whether it has a step of its own or is told with its link;
// fails_when=a tag is slid along the link through the place where the collar waits; why_new=the bench
// had each collar in its lock, where it only gets after the snap; seam=none; no_claim=whether the lugs
// let the joints of the closed chain turn
#[test]
fn a_link_is_loaded_past_its_parked_lock_collars() {
    let chain = include_str!("../../../examples/stand_in_locked_chain.datum");
    // The channel for a tag beside `a4` leads past both its sockets, `inner` from the middle of them (a
    // collar reaches 12.8 mm); lugs on `b3` and `b5` end it when the chain is together.
    let beside = |inner: &str, fastened: &str| {
        let inner = format!("    let pitch = 32mm;\n    let inner = {inner};");
        let tag = format!(
            "    let tag4 = tag(inner);\n    tag4.material = pla;\n    glue(a4.pin, tag4.pin);
{fastened}    let c0 = collar(j, pitch);"
        );
        let edits = [
            (
                "struct Seat { d: Length }",
                "struct Seat { d: Length }\nstruct Hole { d: Length }",
            ),
            ("(b3, b3r, b3f) = ball_link", "(b3, b3r, b3f) = lugged"),
            ("(b5, b5r, b5f) = ball_link", "(b5, b5r, b5f) = lugged"),
            (
                "(a4, a4r, a4f) = cup_link(j, pitch)",
                "(a4, a4r, a4f) = channelled(j, pitch, inner)",
            ),
            ("    let pitch = 32mm;", &inner),
            ("    let c0 = collar(j, pitch);", &tag),
            ("a4, b5, a6, b7, c0", "a4, tag4, b5, a6, b7, c0"),
            (
                "/// The joint-centre line",
                "fn lugged(j: Joint, pitch: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = ball_link(j, pitch);
    let low = 6mm - j.receiver_bottom;
    let arm = move(box(4mm, 24mm, 4mm), 14mm, -24mm, j.mover_top);
    let lug = move(box(4mm, 9mm, j.mover_top + 4mm - low), 14mm, -24mm, low);
    return (fuse(link, fuse(arm, lug)), rear, front);
}

fn seat() -> Solid {
    return move(cylinder(3mm, 1mm, datum_z()), 16mm, -17mm, 9mm);
}

fn pin() -> Solid {
    return move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 13mm, -17mm, 9mm);
}

fn channelled(j: Joint, pitch: Length, inner: Length) -> (Solid, Solid, Solid) {
    let (link, rear, front) = cup_link(j, pitch);
    let foot = move(box(10mm, 24mm, 4mm), 11mm, -24mm, 0mm);
    let block = move(box(10mm, 26mm - inner, 11mm), 11mm, -24mm, 4mm);
    let slot = move(box(10mm, 22.4mm - inner, 3.4mm), 11mm, -22.2mm, 9mm);
    let open = move(cylinder(7mm, 6mm, datum_z()), 16mm, -17mm, 9mm);
    let hole = move(cylinder(2.5mm, 6mm, datum_z()), 16mm, -17mm, 3mm);
    let body = cut(fuse(link, fuse(foot, block)), fuse(fuse(slot, open), hole));
    provide(body.hole, Hole { d: 3mm }, seat());
    provide(body.pin, Hole { d: 1mm }, pin());
    return (body, rear, front);
}

fn tag(inner: Length) -> Solid {
    let plate = move(box(10mm, 22mm - inner, 3mm), 11mm, -22mm, 9mm);
    let body = cut(plate, move(cylinder(3.4mm, 5mm, datum_z()), 16mm, -17mm, 8mm));
    provide(body.hole, Hole { d: 3mm }, seat());
    provide(body.pin, Hole { d: 1mm }, pin());
    return body;
}

/// The joint-centre line",
            ),
        ];
        edits.iter().fold(chain.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the example changed: {from}");
            src.replace(from, to)
        })
    };
    let bolted = "    bolt(a4.hole, tag4.hole, cap_screw(M3, 8));\n";
    std::thread::scope(|s| {
        for (inner, fastened) in [("11.3mm", bolted), ("11.3mm", ""), ("13.2mm", bolted)] {
            s.spawn(move || {
                let design = design_of(&beside(inner, fastened));
                let graph = build_graph(&design);
                let solved = solve(&design, &graph);
                let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
                let detail = &order.detail;
                if inner == "11.3mm" {
                    assert!(order.is_indeterminate(), "{:?}: {detail}", says(&order));
                    let told = "with the lock collars of the link parked, as its snaps need them";
                    assert!(detail.contains("`tag4`"), "{detail}");
                    assert!(detail.contains(told), "{detail}");
                    return;
                }
                assert!(order.is_ordered(), "{detail}");
                let steps = instructions(&design, &graph, &solved, &order).steps;
                let at = ["Take `a4` on its own", "holds `tag4`", "Snap the 8 links"].map(|what| {
                    let step = steps.iter().position(|s| s.text.contains(what));
                    step.unwrap_or_else(|| panic!("no {what:?}: {steps:#?}"))
                });
                assert!(at.is_sorted(), "{at:?}: {steps:#?}");
            });
        }
    });
}

/// `main` of a design of two parts, `block` and `part`, glued together at `seat`.
fn glued(parts: &str, seat: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z: Axis = datum_z();
{parts}
    let at = {seat};
    glue(provide(block.s, Seat {{ d: 1mm }}, at), provide(part.s, Seat {{ d: 1mm }}, at));
    emit assembly(block, part);
}}"
    )
}

// Value: protects=a wall is in the way of a part however little the two share as it goes through, and so is a
// lip right over a tight coaxial seat (issue #322); fails_when=what counts as nothing on a way is measured
// for parts that touch, and a thin pin through a thin wall is less than that; why_new=up to 1 mm³ was
// nothing; seam=none; no_claim=a wall thinner than 0.01 mm
#[test]
fn a_thin_wall_is_in_the_way_of_a_thin_part() {
    let trapped = |what: &str, src: &str| {
        let order = order_both_searches(src);
        // (A thin wall is none for the proof: a way may share as much with a part as passing it takes.)
        assert_eq!(says(&order), Says::NotFound, "{what}: {}", order.detail);
        assert_eq!(order.blocked, [1], "{what}");
    };
    for (d, wall) in [(1.0, 0.05), (1.6, 0.3)] {
        let along = |d: f64, long: f64, x: f64| {
            format!("move(rotate(cylinder({d}mm, {long}mm, z), 0, 1, 0, 90deg), {x}mm, 5mm, 5mm)")
        };
        let pin = format!(
            "    let wall = move(box({wall}mm, 9mm, 9mm), 9.3mm, 0.5mm, 0.5mm);
    let block = fuse(cut(box(20mm, 10mm, 10mm), {}), wall);
    let part = {};",
            along(d + 0.4, 20.0, 2.9),
            along(d, 6.0, 3.0)
        );
        trapped(
            &format!("a pin of {d}, a wall of {wall}"),
            &glued(&pin, &along(0.5, 1.0, 3.0)),
        );
    }
    // The seat itself shares 1.5 mm³, and the lip over it 2.2.
    let seat = "struct Bore { d: Length, fit: FitClass }
struct Shaft { d: Length, fit: FitClass }
fn main() {
    process fdm;
    let seat = move(box(9mm, 9mm, 0.12mm), 5.5mm, 5.5mm, 1mm);
    let room = move(box(12mm, 12mm, 20mm), 4mm, 4mm, 1.12mm);
    let hole = move(box(2mm, 2mm, 5mm), 9mm, 9mm, 1mm);
    let wide = move(box(8.5mm, 8.5mm, 5mm), 5.75mm, 5.75mm, 1mm);
    let lip = cut(move(box(14mm, 14mm, 0.08mm), 3mm, 3mm, 1.12mm), wide);
    let housing = fuse(cut(box(20mm, 20mm, 10mm), fuse(seat, room, hole)), lip);
    let flange = move(box(10mm, 10mm, 0.08mm), 5mm, 5mm, 1mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 1mm);
    connect(provide(housing.b, Bore { d: 10mm, fit: H7 }, at), provide(flange.s, Shaft { d: 10mm, fit: p6 }, at));
    emit assembly(housing, flange);
}";
    trapped("a lip over a tight seat", seat);
}

// Value: protects=two parts that touch come apart, and slide on each other, with the film the kernel sees
// between them, and one that sits deeper in the other than a contact does not; fails_when=what they share at
// their place counts as something in the way; why_new=it was less than 1 mm³ like everything else; seam=none;
// no_claim=how thick a film of real parts is
#[test]
fn parts_that_touch_come_apart() {
    // Sunk into the block by so much, and in a groove it has to leave upwards or along.
    let sunk = |by: f64, roof: &str| {
        let parts = format!(
            "    let slot = move(box(60mm, 10.4mm, 20mm), 10mm, 9.8mm, {}mm);
    let block = fuse(cut(box(50mm, 30mm, 20mm), slot), {roof});
    let part = move(box(12mm, 10mm, 6mm), 20mm, 10mm, 5mm);",
            5.0 + by
        );
        order_both_searches(&glued(
            &parts,
            "move(cylinder(1mm, 1mm, z), 26mm, 15mm, 5mm)",
        ))
    };
    let open = "move(box(50mm, 1mm, 20mm), 0mm, 0mm, 0mm)";
    let roofed = "move(box(50mm, 30mm, 2mm), 0mm, 0mm, 19mm)";
    // (In a hall behind the slot: up, and then along.)
    let turns = |by: f64| {
        let parts = format!(
            "    let hall = move(box(40mm, 10.4mm, 10mm), 9.8mm, 9.8mm, 14mm);
    let slot = move(box(12.4mm, 10.4mm, 19mm), 9.8mm, 9.8mm, {}mm);
    let block = cut(box(40mm, 30mm, 30mm), fuse(slot, hall));
    let part = move(box(12mm, 10mm, 6mm), 10mm, 10mm, 5mm);",
            5.0 + by
        );
        order_both_searches(&glued(
            &parts,
            "move(cylinder(1mm, 1mm, z), 16mm, 15mm, 5mm)",
        ))
    };
    let order = turns(0.0012);
    assert!(order.is_ordered(), "{}", order.detail);
    assert!(order.rigid_paths.contains_key(&1), "{order:?}");
    for (by, roof, comes_out) in [
        (0.001, open, true),
        (0.003, open, true),
        (0.001, roofed, true),
        (0.006, open, false),
    ] {
        let order = sunk(by, roof);
        assert_eq!(order.is_ordered(), comes_out, "{by}: {}", order.detail);
    }
}

// Value: protects=a bolt goes only as deep as its hole and through no skin, with a place of its own and
// without one (issue #218); fails_when=up to 1 mm³ of its core may be in material; why_new=as for the parts;
// seam=none; no_claim=a hole less than 0.002 mm too shallow
#[test]
fn a_bolt_does_not_go_into_material() {
    let bolted = |deep: f64, skin: &str, locate: bool| {
        let at = if locate {
            ", cylinder(1mm, 1mm, z)"
        } else {
            ""
        };
        design_of(&format!(
            "struct Hole {{ d: Length }}
fn main() {{
    process fdm;
    let z: Axis = datum_z();
    let base = cut(move(box(40mm, 40mm, 40mm), -20mm, -20mm, -40mm), move(cylinder(2.5mm, {deep}mm, z), 0mm, 0mm, -{deep}mm));
    let bored = cut(move(box(40mm, 40mm, 20mm), -20mm, -20mm, 0mm), fuse(move(cylinder(3.4mm, 30mm, z), 0mm, 0mm, -5mm), move(cylinder(6.1mm, 30mm, z), 0mm, 0mm, 5mm)));
    let plate = {skin};
    bolt(provide(base.h, Hole {{ d: 3mm }}{at}), provide(plate.h, Hole {{ d: 3mm }}{at}), cap_screw(M3, 16));
    emit assembly(base, plate);
}}"
        ))
    };
    let skin = "fuse(bored, move(cylinder(4mm, 0.05mm, z), 0mm, 0mm, 2mm))";
    // (Where it has a locator it stands only 0.05 mm deep in the material: too little for a proof.)
    for (what, deep, plate, locate, said) in [
        ("deep enough", 11.0, "bored", true, Says::Ordered),
        ("too shallow", 10.95, "bored", true, Says::NotFound),
        ("a skin over the hole", 20.0, skin, true, Says::NotFound),
        ("deep enough", 11.0, "bored", false, Says::Ordered),
        ("too shallow", 10.95, "bored", false, BOLTS),
    ] {
        let d = bolted(deep, plate, locate);
        let g = build_graph(&d);
        let order = solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new());
        assert_eq!(says(&order), said, "{what}, {locate}: {}", order.detail);
    }
}
