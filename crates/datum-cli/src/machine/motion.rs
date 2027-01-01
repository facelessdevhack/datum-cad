//! A pose in the text report.

use crate::report;
use datum_gate::records::AssemblyPose;
use datum_gate::told::unit_sign;

pub(super) fn print_pose(pose: &AssemblyPose) {
    let (Some(step), Some(steps), Some(value), Some(drive), Some(unit)) = (
        pose.step,
        pose.steps,
        pose.drive_value,
        &pose.drive,
        &pose.unit,
    ) else {
        let of = pose
            .drive
            .as_ref()
            .map_or_else(String::new, |name| format!(" of {name}"));
        let why = pose.reason.as_deref().unwrap_or("the motion was not swept");
        report::line(format_args!("no poses{of}: {why}"));
        return;
    };
    let others: Vec<String> = pose
        .joints
        .iter()
        .filter(|j| &j.joint != drive)
        .map(|j| format!("{} {}{}", j.joint, j.value, unit_sign(&j.unit)))
        .collect();
    report::line(format_args!(
        "pose {step} of {steps}, {drive} at {value}{}: {}",
        unit_sign(unit),
        match &pose.reason {
            Some(why) => why.clone(),
            None if others.is_empty() => "no other joint".to_string(),
            None => others.join(", "),
        }
    ));
    for b in &pose.bodies {
        let text = match (b.shift_mm, b.turn_axis, b.turn_deg) {
            (Some([x, y, z]), Some([u, v, w]), Some(turn)) => {
                format!("shift ({x}, {y}, {z}) mm, turn {turn}° about ({u}, {v}, {w})")
            }
            _ => "nothing places it".to_string(),
        };
        report::line(format_args!("  `{}`: {text}", b.body));
    }
}
