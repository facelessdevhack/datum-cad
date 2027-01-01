//! The teeth that datum's gears are built with, measured by the kernel against the textbook: how thick a
//! tooth is on the pitch circle, how far two gears stand apart at their distance.

use datum_core::discharge::{discharge, Status};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::PI;

/// What the kernel measures for each `obligation(<what> >= …)` of a design, in order.
fn measured(shapes: &str, whats: &[&str]) -> Vec<f64> {
    let obligations: String = whats
        .iter()
        .map(|w| format!("    obligation({w}, fdm);\n"))
        .collect();
    let src = format!(
        "fn main() {{\n    process fdm;\n    let z = datum_z();\n{shapes}\n{obligations}}}\n"
    );
    let r = compile(&src);
    assert!(r.accepted(), "{:#?}\n{src}", r.diagnostics);
    let report = discharge(&r.design.unwrap(), &mut OcctBackend::new());
    assert_eq!(report.results.len(), whats.len());
    report
        .results
        .iter()
        .map(|r| {
            assert_ne!(r.status, Status::Indeterminate, "{}", r.detail);
            r.measured.expect("a measured value")
        })
        .collect()
}

/// The thickness (mm, along the pitch circle) of the teeth of `gear` (`teeth` of them, 6 mm wide, pitch
/// diameter `d`): from the volume it has in a tube 0.1 mm thick round that circle.
fn thickness_at(gear: &str, teeth: f64, d: f64) -> f64 {
    let shapes = format!(
        "    let core = move(cylinder({}mm, 8mm, z), 0mm, 0mm, -1mm);\n    \
         let teeth = intersect({gear}, cut(cylinder({}mm, 6mm, z), core));\n    emit teeth;",
        d - 0.1,
        d + 0.1
    );
    measured(&shapes, &["volume(teeth) >= 0mm * 1mm * 1mm"])[0] / (teeth * 0.1 * 6.0)
}

// Value: protects=`backlash` of a spur gear takes exactly that much from every tooth on the pitch circle;
// fails_when=it is taken from each flank, across the flank or not at all; why_new=the argument is new;
// seam=the kernel's volume; no_claim=the flat pieces a flank is drawn from (they take 0.003 mm)
#[test]
fn backlash_takes_its_length_from_every_tooth_on_the_pitch_circle() {
    let whole = thickness_at("spur_gear(2mm, 18, 20deg, 6mm)", 18.0, 36.0);
    // Half of the pitch, π · module.
    assert!((whole - PI).abs() < 5e-3, "{whole}");
    for thinner in [0.0, 0.2, 0.7] {
        let gear = format!("spur_gear(2mm, 18, 20deg, 6mm, {thinner}mm)");
        let got = thickness_at(&gear, 18.0, 36.0);
        assert!((whole - got - thinner).abs() < 1e-4, "{thinner}: {got}");
    }
}

// Value: protects=two thinned gears at the sum of their pitch radii leave the play of both, along the
// whole tooth pitch; fails_when=only one gear's `backlash` reaches its teeth or the teeth are thinned off
// their middle; why_new=the argument is new; seam=the kernel's distance; no_claim=other distances
#[test]
fn two_thinned_gears_stand_apart_by_half_the_play_of_both_across_the_flanks() {
    let mut shapes = String::new();
    let mut whats = Vec::new();
    for k in 0..4 {
        // A quarter of the wheel's tooth pitch each time; the pinion turns 30 / 18 of it back.
        let turn = 3.0 * f64::from(k);
        shapes += &format!(
            "    let a{k} = rotate(spur_gear(1mm, 18, 20deg, 4mm, 0.1mm), 0, 0, 1, {}deg);\n    \
             let b{k} = move(rotate(spur_gear(1mm, 30, 20deg, 4mm, 0.15mm), 0, 0, 1, {}deg), 24mm, 0mm, 0mm);\n    \
             emit union(a{k}, b{k});\n",
            -turn * 30.0 / 18.0,
            6.0 + turn
        );
        whats.push(format!("clearance(a{k}, b{k}) >= 0mm"));
    }
    let whats: Vec<&str> = whats.iter().map(String::as_str).collect();
    // Each flank has half of the play, and across the flanks it is shorter by cos 20°.
    let right = (0.1 + 0.15) / 2.0 * 20f64.to_radians().cos();
    for (k, gap) in measured(&shapes, &whats).into_iter().enumerate() {
        assert!(
            (gap - right).abs() < 3e-3,
            "place {k}: {gap}, right is {right}"
        );
    }
}

// Value: protects=a helical gear loses its `backlash` on the pitch circle too; fails_when=the last argument is
// dropped for it; why_new=the argument is new; seam=the kernel's volume; no_claim=the flats between turned
// copies of the outline (they take up to 0.03 mm, with and without `backlash`)
#[test]
fn a_helical_gear_is_thinned_like_a_spur_gear() {
    let gear = |more: &str| format!("helical_gear(2mm, 18, 20deg, 6mm, 15deg{more})");
    let whole = thickness_at(&gear(""), 18.0, 36.0);
    let thinned = thickness_at(&gear(", 0.2mm"), 18.0, 36.0);
    assert!(
        (whole - thinned - 0.2).abs() < 1e-3,
        "{whole} and {thinned}"
    );
}

// Value: protects=a long helical gear has the volume of its section, however far its teeth turn (#702: 3.7 % were missing);
// fails_when=the number of turned copies that it is drawn from stops growing with the twist; why_new=the cap was
// 64 copies without a word; seam=the kernel's volume; no_claim=the flats between two copies 0.12 rad apart, which take
// 0.12² / 6 of the section
#[test]
fn a_helical_gear_does_not_get_thinner_the_further_its_teeth_turn() {
    // The section with the exact involute, integrated outside of datum.
    for (gear, section, width) in [
        (
            "helical_gear(1mm, 10, 20deg, 150mm, 45deg)",
            74.487699,
            150.0,
        ),
        (
            "helical_gear(1mm, 10, 20deg, 60mm, -45deg)",
            74.487699,
            60.0,
        ),
    ] {
        let shapes = format!("    let g = {gear};\n    emit g;");
        let got = measured(&shapes, &["volume(g) >= 1mm * 1mm * 1mm"])[0] / (section * width);
        assert!((0.9965..1.0).contains(&got), "{gear}: {got}");
    }
}

// Value: protects=a ring gear is the textbook's internal gear: volume (from the exact involute, integrated outside of
// datum), teeth on the pitch circle, tips 1 module inside it, roots 1.25 outside; fails_when=the outline of the
// opening is that of an outer gear, thinning makes its teeth thicker, or a small ring gets teeth below its base circle;
// why_new=`ring_gear` is new; seam=the kernel's volume and distance; no_claim=how it meshes (below)
#[test]
fn a_ring_gear_has_the_teeth_of_the_textbook() {
    for (gear, volume) in [
        ("ring_gear(1mm, 60, 20deg, 6mm, 72mm)", 7413.135),
        (
            "ring_gear(1mm, 60, 20deg, 6mm, 72mm, 0deg, 0.2mm)",
            7250.460,
        ),
        // Its tips stand on the base circle, 14.095 mm from the axis and not 14.
        ("ring_gear(1mm, 30, 20deg, 6mm, 40mm)", 3263.956),
        (
            "ring_gear(1.5mm, 24, 25deg, 5mm, 50mm, 0deg, 0.1mm)",
            4674.486,
        ),
    ] {
        let shapes = format!("    let r = {gear};\n    emit r;");
        let got = measured(&shapes, &["volume(r) >= 1mm * 1mm * 1mm"])[0];
        assert!(
            (volume - 1.0..=volume + 1e-3).contains(&got),
            "{gear}: {got}, right is {volume}"
        );
    }
    let whole = thickness_at("ring_gear(1mm, 60, 20deg, 6mm, 72mm)", 60.0, 60.0);
    assert!((whole - PI / 2.0).abs() < 2e-3, "{whole}");
    let thinned = thickness_at(
        "ring_gear(1mm, 60, 20deg, 6mm, 72mm, 0deg, 0.2mm)",
        60.0,
        60.0,
    );
    assert!((whole - thinned - 0.2).abs() < 1e-4, "{thinned}");
    let shapes = "    let r = ring_gear(1mm, 60, 20deg, 6mm, 72mm);\n    \
        let core = cylinder(57.8mm, 6mm, z);\n    \
        let finger = move(box(0.5mm, 0.02mm, 4mm), 30.7mm, -0.01mm, 1mm);\n    \
        emit union(r, core, finger);";
    let got = measured(
        shapes,
        &["clearance(r, core) >= 0mm", "clearance(r, finger) >= 0mm"],
    );
    for (got, right) in got.into_iter().zip([29.0 - 28.9, 31.25 - 31.2]) {
        assert!(
            (-1e-6..2e-3).contains(&(got - right)),
            "{got}, right is {right}"
        );
    }
}

/// A planet of `teeth` teeth in a ring of 60 (module 1), a quarter of its tooth pitch further each time: what the kernel
/// measures as `what(ring, planet)` at these four places. While the planet turns by `turn` about its own axis, that axis
/// goes round the ring's, which stands still.
fn in_the_ring(what: &str, ring: &str, planet: &str, teeth: u32) -> Vec<f64> {
    let mut shapes = format!("    let r = {ring};\n    let p = {planet};\n");
    let mut whats = Vec::new();
    for k in 0..4 {
        let teeth = f64::from(teeth);
        let turn = 360.0 / teeth * f64::from(k) / 4.0;
        shapes += &format!(
            "    let p{k} = rotate(move(rotate(p, 0, 0, 1, {turn}deg), {}mm, 0mm, 0mm), 0, 0, 1, {}deg);\n",
            (60.0 - teeth) / 2.0,
            -turn * teeth / 60.0
        );
        whats.push(what.replace("(a, b)", &format!("(r, p{k})")));
    }
    shapes += "    emit union(r, p0, p1, p2, p3);";
    let whats: Vec<&str> = whats.iter().map(String::as_str).collect();
    measured(&shapes, &whats)
}

// Value: protects=a gear moved out by the difference of the pitch radii stands in the ring's teeth without being
// turned, and the play is what both are thinned by; fails_when=a tooth and not a space of the ring is on +X, its pitch
// circle lies elsewhere, or its flats dig into a gear without play; why_new=`ring_gear` is new; seam=the kernel's
// distance and common volume; no_claim=few teeth between ring and planet (`gear::roll`)
#[test]
fn a_planet_rolls_in_the_ring_with_the_play_of_both() {
    // Without play both flanks touch, and nothing is inside the other.
    let ring = |more: &str| format!("ring_gear(1mm, 60, 20deg, 4mm, 72mm, 0deg{more})");
    let planet = |more: &str| format!("spur_gear(1mm, 18, 20deg, 4mm{more})");
    let without = "spur_gear(1mm, 24, 20deg, 4mm)";
    for common in in_the_ring("interference(a, b) <= 1.0", &ring(""), without, 24) {
        assert!(common < 1e-9, "{common}");
    }
    for (more, both) in [(["", ", 0.1mm"], 0.1), ([", 0.1mm", ", 0.15mm"], 0.25)] {
        let right = both / 2.0 * 20f64.to_radians().cos();
        for gap in in_the_ring(
            "clearance(a, b) >= 0mm",
            &ring(more[1]),
            &planet(more[0]),
            18,
        ) {
            assert!(
                (-1e-4..3e-3).contains(&(gap - right)),
                "{gap}, right is {right}"
            );
        }
    }
}

// Value: protects=in a ring gears of the same hand mesh, and the flats of a twisted ring take from its teeth only;
// fails_when=the ring turns the other way than a `helical_gear` of the same angle, or its flats stand in the planet's
// way; why_new=`ring_gear` is new; seam=the kernel's distance and common volume; no_claim=how much play the flats add; between
// two turned copies they stand up to 0.001 mm beside the exact teeth
#[test]
fn a_helical_planet_has_the_hand_of_its_ring() {
    // Across the flanks the play is shorter by cos 20° and by the cosine of the helix on the base circle.
    let on_base = (20f64.to_radians().tan() * 20f64.to_radians().cos()).atan();
    let right = 0.05 * 20f64.to_radians().cos() * on_base.cos();
    for gap in in_the_ring("clearance(a, b) >= 0mm", RING_20, &planet_20("20deg"), 18) {
        assert!(
            (-1e-3..2e-2).contains(&(gap - right)),
            "{gap}, right is {right}"
        );
    }
}

/// A right-handed ring of 60 and a planet of 18 of the given helix angle, both at 20 degrees.
const RING_20: &str = "ring_gear(1mm, 60, 20deg, 10mm, 72mm, 20deg, 0.1mm)";

fn planet_20(helix: &str) -> String {
    format!("helical_gear(1mm, 18, 20deg, 10mm, {helix})")
}

#[test]
fn a_helical_planet_of_the_other_hand_does_not_go_into_the_ring() {
    for common in in_the_ring(
        "interference(a, b) <= 1.0",
        RING_20,
        &planet_20("-20deg"),
        18,
    ) {
        assert!(common > 1.0, "{common}");
    }
}

// Value: protects=`connect` puts a planet inside its ring and a sun inside the planets, teeth into spaces, whichever
// of them is named first; fails_when=the planet lands outside or the sun outside the ring, or a tooth stands on a
// tooth; why_new=`ring_gear` is new; seam=the kernel's distance; no_claim=trains bent by an even driven gear (W0420)
#[test]
fn connect_puts_ring_planet_and_sun_into_each_other() {
    let machine = |order: &str| {
        let src = format!(
            "struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
            fn mesh_of(n: Count) -> GearMesh {{ return GearMesh {{ module: 1mm, pa: 20deg, teeth: n }}; }}
            fn main() {{
                process fdm;
                let ring = ring_gear(1mm, 60, 20deg, 6mm, 72mm, 0deg, 0.1mm);
                let planet = spur_gear(1mm, 18, 20deg, 6mm, 0.1mm);
                let sun = spur_gear(1mm, 24, 20deg, 6mm, 0.1mm);
                provide(ring.axis, mesh_of(60));
                provide(planet.axis, mesh_of(18));
                provide(sun.axis, mesh_of(24));
                {order}
                obligation(clearance(ring, planet) >= 0mm, fdm);
                obligation(clearance(sun, planet) >= 0mm, fdm);
                obligation(clearance(ring, sun) >= 0mm, fdm);
            }}"
        );
        let r = compile(&src);
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        let report = discharge(&r.design.unwrap(), &mut OcctBackend::new());
        let got = report.results.iter().map(|r| r.measured.expect(&r.detail));
        got.collect::<Vec<_>>()
    };
    // The play of two teeth thinned by 0.1 mm; the ring's tips 29 mm from the axis, the sun's 13 mm.
    let play = 0.1 * 20f64.to_radians().cos();
    for order in [
        "connect(mesh(ring), mesh(planet)); connect(mesh(planet), mesh(sun)); emit assembly(ring, planet, sun);",
        "connect(mesh(planet), mesh(ring)); connect(mesh(sun), mesh(planet)); emit assembly(planet, ring, sun);",
    ] {
        let got = machine(order);
        for (got, right) in got.into_iter().zip([play, play, 16.0]) {
            assert!((got - right).abs() < 5e-3, "{order}: {got}, right is {right}");
        }
    }
}

// Value: protects=a worm is the textbook's: volume (the exact involute helicoid, integrated outside of datum), threads 1 module
// outside and roots 1.25 inside the pitch radius, the middle of a thread on +X at z = 0, right hand up for a positive lead
// angle; fails_when=the thread starts elsewhere, has the other hand, or the numbers are taken across the axis;
// why_new=`worm` is new; seam=the kernel's volume and distance; no_claim=how it turns a wheel (below)
#[test]
fn a_worm_has_the_threads_of_the_textbook() {
    for (worm, volume) in [
        ("worm(1mm, 1, 20deg, 16mm, 5deg)", 1648.1807),
        ("worm(1mm, 2, 20deg, 16mm, 10deg, 0.1mm)", 1581.4240),
        ("worm(1mm, 4, 20deg, 18mm, -20deg)", 1703.3989),
        // Its base circle lies outside the roots.
        ("worm(1mm, 4, 20deg, 5mm, 30deg)", 184.9445),
    ] {
        let shapes = format!("    let w = {worm};\n    emit w;");
        let got = measured(&shapes, &["volume(w) >= 1mm * 1mm * 1mm"])[0];
        assert!(
            (got / volume - 1.0).abs() < 1e-4,
            "{worm}: {got}, right is {volume}"
        );
    }
    // Pitch radius 1 / (2 · tan 5°) = 5.715 mm, one turn in π mm. A quarter of a turn up the thread is on +Y, and the
    // groove on -Y; a left-hand one the other way round.
    let rise = PI / 4.0;
    let tip = 1.0 / (2.0 * 5f64.to_radians().tan()) + 1.0;
    let root = tip - 2.25;
    for (lead, side) in [("5deg", 1.0), ("-5deg", -1.0)] {
        // Small blocks 0.05 mm outside a thread, and as far outside the roots in a groove.
        let block = |x: f64, y: f64, z: f64| {
            format!(
                "move(box(0.02mm, 0.02mm, 0.02mm), {}mm, {}mm, {}mm)",
                x - 0.01,
                y - 0.01,
                z - 0.01
            )
        };
        let shapes = format!(
            "    let w = worm(1mm, 1, 20deg, 16mm, {lead});
                let a = {};
                let b = {};
                let c = {};
                let d = {};
                emit union(w, a, b, c, d);",
            block(tip + 0.06, 0.0, 4.0 * PI),
            block(-root - 0.06, 0.0, 4.0 * PI),
            block(0.0, side * (tip + 0.06), 4.0 * PI + rise),
            block(0.0, -side * (root + 0.06), 4.0 * PI + rise),
        );
        let whats = ["a", "b", "c", "d"].map(|x| format!("clearance(w, {x}) >= 0mm"));
        let whats = whats.each_ref().map(String::as_str);
        for gap in measured(&shapes, &whats) {
            assert!((gap - 0.05).abs() < 1e-3, "{lead}: {gap}");
        }
    }
}

/// What the kernel measures as `what(worm, wheel)` at these places (parts of a tooth pitch) of a worm of module 1 with `starts`
/// starts and its wheel of 30 teeth, both thinned by 0.05 mm, their middles on the line between the axes. The shafts
/// cross at 90° at the sum of the pitch radii. `sense`: 1 where the wheel turns as the threads push it.
fn worm_drive(what: &str, starts: f64, lead: f64, sense: f64, places: &[f64]) -> Vec<f64> {
    let slope = lead.abs().to_radians().tan();
    let distance = starts / (2.0 * slope) + 15.0;
    // From its foot to its middle a worm turns by its half length over its rise, the wheel by the same rule.
    let (length, width) = (18.0, 8.0);
    let hand = lead.signum();
    let to_middle = hand * (length / starts).to_degrees();
    let wheel_to_middle = hand * (width / 2.0 * slope / 15.0).to_degrees();
    let mut shapes = format!(
        "    let w = move(worm(1mm, {starts}, 20deg, {length}mm, {lead}deg, 0.05mm), 0mm, 0mm, {}mm);
            let g = move(helical_gear(1mm, 30, 20deg, {width}mm, {lead}deg, 0.05mm), 0mm, 0mm, {}mm);\n",
        -length / 2.0,
        -width / 2.0
    );
    let mut whats = Vec::new();
    for (k, place) in places.iter().enumerate() {
        let turn = 360.0 / starts * place;
        // A space of the wheel faces the worm, and its axis points to -Y.
        let wheel = 180.0 / 30.0 + sense * hand * turn * starts / 30.0;
        shapes += &format!(
            "    let w{k} = rotate(w, 0, 0, 1, {}deg);
                let g{k} = move(rotate(rotate(g, 0, 0, 1, {}deg), 1, 0, 0, 90deg), {distance}mm, 0mm, 0mm);\n",
            turn - to_middle,
            wheel - wheel_to_middle
        );
        whats.push(what.replace("(a, b)", &format!("(w{k}, g{k})")));
    }
    let all: Vec<_> = (0..places.len()).map(|k| format!("w{k}, g{k}")).collect();
    shapes += &format!("    emit union({});", all.join(", "));
    let whats: Vec<&str> = whats.iter().map(String::as_str).collect();
    measured(&shapes, &whats)
}

// Value: protects=a worm turns the `helical_gear` with its module, pressure angle and lead angle: at the sum of the pitch radii,
// turned by starts / teeth, both are apart by the play of the textbook at every place of a tooth pitch;
// fails_when=the flanks are straight along the axis or of another angle, one of the two has the other hand, or the
// backlash of the worm is taken elsewhere; why_new=`worm` is new; seam=the kernel's distance and common volume;
// no_claim=other shaft angles, contact ratio
#[test]
fn a_worm_turns_the_helical_gear_of_its_lead_angle() {
    // Across the flanks a play along the pitch circle is shorter by the cosine of the helix and of the normal angle.
    let right = |lead: f64| {
        let lead = lead.abs().to_radians();
        let normal = (20f64.to_radians().tan() * lead.cos()).atan();
        0.05 * lead.cos() * normal.cos()
    };
    for (starts, lead, places) in [
        (4.0, 20.0, &[0.0, 0.25, 0.5, 0.75][..]),
        (1.0, -5.0, &[0.25][..]),
    ] {
        // (The flats of the wheel take from its teeth.)
        for gap in worm_drive("clearance(a, b) >= 0mm", starts, lead, 1.0, places) {
            assert!(
                (-1e-4..3e-3).contains(&(gap - right(lead))),
                "{lead}°: {gap}, right is {}",
                right(lead)
            );
        }
    }
    for common in worm_drive("interference(a, b) <= 1.0", 4.0, 20.0, -1.0, &[0.25, 0.75]) {
        assert!(common > 1.0, "{common}");
    }
}

// Value: protects=a bevel gear is the textbook's: the volume of the spherical involute (integrated outside of datum) between
// two planes for each tooth, across the pitch cone in its middle, the tip of the cone in the origin, a tooth on +X, the outer diameter `module · (teeth + 2 · cos(cone angle))`;
// fails_when=the module is taken in the middle of the teeth, the width along the axis, the teeth roll in a plane instead of on a
// sphere, or the teeth end across the axis; why_new=`bevel_gear` is new; seam=the kernel's volume and distance; no_claim=how two
// mesh (below)
#[test]
fn a_bevel_gear_has_the_teeth_of_the_textbook() {
    for (gear, volume) in [
        ("bevel_gear(1mm, 18, 20deg, 4mm, 45deg)", 637.4355),
        (
            "bevel_gear(2mm, 14, 20deg, 8mm, 26.565051177deg)",
            3581.2992,
        ),
        (
            "bevel_gear(2mm, 28, 20deg, 8mm, 63.434948823deg)",
            9699.1262,
        ),
        ("bevel_gear(1.5mm, 20, 25deg, 5mm, 30deg, 0.1mm)", 2754.5821),
    ] {
        let shapes = format!("    let g = {gear};\n    emit g;");
        let got = measured(&shapes, &["volume(g) >= 1mm * 1mm * 1mm"])[0];
        // (The flats of the teeth lie inside.)
        assert!(
            (-5e-4..0.0).contains(&(got / volume - 1.0)),
            "{gear}: {got}, right is {volume}"
        );
    }
    // 18 teeth at 45°: the pitch circle 9 mm from the axis and 9 mm above the tip of the cone. The tips of the teeth are 1 mm
    // further along the back cone, the roots 1.25 mm the other way; both ends are smaller by 4 / 12.728 at the front.
    let along = 0.5f64.sqrt();
    let tip = [9.0 + along, 9.0 - along];
    let front = 1.0 - 4.0 / (9.0 / along);
    let above = 9.0 + 1.25 * along;
    // A thin plate 0.05 mm above the back, one as far below the middle of the front, and a small block as far outside the tip of
    // the tooth on +X, along its back cone.
    let shapes = format!(
        "    let g = bevel_gear(1mm, 18, 20deg, 4mm, 45deg);
            let back = move(cylinder(4mm, 0.1mm, z), 0mm, 0mm, {}mm);
            let front = move(cylinder(4mm, 0.1mm, z), 0mm, 0mm, {}mm);
            let block = move(rotate(box(0.1mm, 0.02mm, 0.1mm), 0, 1, 0, 45deg), {}mm, -0.01mm, {}mm);
            emit union(g, back, front, block);",
        above + 0.05,
        front * above - 0.15,
        tip[0] + 0.05 * along,
        tip[1] - 0.05 * along
    );
    let whats = ["back", "front", "block"].map(|x| format!("clearance(g, {x}) >= 0mm"));
    let whats = whats.each_ref().map(String::as_str);
    for (gap, what) in measured(&shapes, &whats).into_iter().zip(whats) {
        assert!((gap - 0.05).abs() < 1e-3, "{what}: {gap}");
    }
}

/// What the kernel measures as `what(a, b)` at these places (parts of a tooth pitch) of two bevel gears of module 1 whose shafts
/// meet at `shafts` degrees, 5 mm wide, both thinned by `backlash`: the first on `+Z`, the tips of both cones in the origin.
/// `sense`: 1 where the second one turns as the teeth of the first one push it.
fn bevel_pair(what: &str, teeth: [u32; 2], shafts: f64, sense: f64, places: &[f64]) -> Vec<f64> {
    let [a, b] = teeth.map(f64::from);
    // The pitch cones roll on each other: sin(first) / sin(second) = a / b, and both angles make up that of the shafts.
    let angle = shafts.to_radians();
    let first = angle.sin().atan2(b / a + angle.cos()).to_degrees();
    let mut shapes = format!(
        "    let a = bevel_gear(1mm, {a}, 20deg, 5mm, {first}deg, 0.1mm);
            let b = bevel_gear(1mm, {b}, 20deg, 5mm, {}deg, 0.1mm);\n",
        shafts - first
    );
    let mut whats = Vec::new();
    for (k, place) in places.iter().enumerate() {
        let turn = 360.0 / a * place;
        // The second one has a space where the first one has its tooth on +X: on its own -X.
        let space = if teeth[1].is_multiple_of(2) {
            180.0 / b
        } else {
            0.0
        };
        shapes += &format!(
            "    let a{k} = rotate(a, 0, 0, 1, {turn}deg);
                let b{k} = rotate(rotate(b, 0, 0, 1, {}deg), 0, 1, 0, {shafts}deg);\n",
            space - sense * turn * a / b
        );
        whats.push(what.replace("(a, b)", &format!("(a{k}, b{k})")));
    }
    let all: Vec<_> = (0..places.len()).map(|k| format!("a{k}, b{k}")).collect();
    shapes += &format!("    emit union({});", all.join(", "));
    let whats: Vec<&str> = whats.iter().map(String::as_str).collect();
    measured(&shapes, &whats)
}

// Value: protects=two bevel gears whose cone angles make up the angle of the shafts, and whose sines are as their teeth, roll on
// each other with the tips of their cones in one point: apart by the play of the textbook at every place of a tooth pitch;
// fails_when=the teeth do not roll on the sphere, the flats dig in, or the backlash is taken elsewhere than at the large
// end; why_new=`bevel_gear` is new; seam=the kernel's distance and common volume; no_claim=contact ratio
#[test]
fn two_bevel_gears_roll_with_their_cones_tip_to_tip() {
    let places = [0.0, 0.25, 0.5, 0.75];
    for (teeth, shafts) in [
        ([18, 18], 90.0),
        ([14, 28], 90.0),
        ([17, 23], 60.0),
        ([17, 30], 100.0),
    ] {
        // Each flank has half of the play of both, 0.1 mm at the large end; across the flanks it is shorter by cos 20°, and at
        // the small end smaller as everything is.
        let [a, b] = teeth.map(f64::from);
        let angle = f64::to_radians(shafts);
        let distance = a / 2.0 / angle.sin().atan2(b / a + angle.cos()).sin();
        let right = 0.1 * (1.0 - 5.0 / distance) * 20f64.to_radians().cos();
        for gap in bevel_pair("clearance(a, b) >= 0mm", teeth, shafts, 1.0, &places) {
            assert!(
                (-1e-4..2e-3).contains(&(gap - right)),
                "{teeth:?} at {shafts}°: {gap}, right is {right}"
            );
        }
        let wrong = bevel_pair(
            "interference(a, b) <= 1.0",
            teeth,
            shafts,
            -1.0,
            &[0.25, 0.75],
        );
        assert!(
            wrong.iter().all(|&common| common >= 12.0),
            "{teeth:?} at {shafts}°: {wrong:?}"
        );
    }
}

// Value: protects=the module and both backlashes are measured at the large end;
// fails_when=the gap across the flanks does not taper; why_new=bevel drive; seam=kernel
#[test]
fn small_end_gaps_of_bevel_pairs() {
    // At the toe: half the sum of the backlashes times (1 - width/R) cos 20°.
    // Split the thinning unequally without changing the sum.
    for (a, b, shafts, cone, module, width, gap) in [
        (18, 18, 90.0, 45.0, 1, 4, 0.0644),
        (14, 28, 90.0, 26.565051177, 2, 8, 0.1399),
        (17, 23, 60.0, 25.050389317, 1, 5, 0.0706),
        (17, 30, 100.0, 31.756024405, 1, 5, 0.0649),
    ] {
        let phase = if b % 2 == 0 {
            180.0 / f64::from(b)
        } else {
            0.0
        };
        let src = format!(
            "let a = bevel_gear({module}mm, {a}, 20deg, {width}mm, {cone}deg, 0.08mm * {module});
             let wheel = bevel_gear({module}mm, {b}, 20deg, {width}mm, {}deg, 0.12mm * {module});
             let b = rotate(rotate(wheel, 0, 0, 1, {phase}deg), 0, 1, 0, {shafts}deg);
             emit union(a, b);",
            shafts - cone
        );
        let actual = measured(&src, &["clearance(a, b) >= 0mm"])[0];
        assert!((actual - gap).abs() < 0.002, "{a} on {b}: {actual}");
    }
}
