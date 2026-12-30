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
