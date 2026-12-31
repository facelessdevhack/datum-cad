//! How numbers, joints and verdicts are told.

use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_core::motion_check::Shown;

/// Every digit that means something: a nanometre, a billionth of a degree. (No `-0`.)
pub fn exact(v: f64) -> f64 {
    (v * 1e9).round() / 1e9 + 0.0
}

pub fn status(s: Status) -> String {
    s.tag().to_lowercase()
}

/// How a driver or joint value is told: in the unit of the source.
#[derive(Clone, Copy)]
pub struct Scale {
    pub shown: Shown,
    angular: bool,
}

impl Scale {
    pub fn of(design: &Design, joint: usize) -> Scale {
        Self::component(design, joint, 0)
    }

    pub fn component(design: &Design, joint: usize, component: usize) -> Scale {
        Scale {
            shown: Shown::component(design, joint, component),
            angular: design.mech_joints[joint].kind.angular(component),
        }
    }

    pub fn unit(self) -> &'static str {
        if self.angular {
            "deg"
        } else {
            "mm"
        }
    }

    /// Of a value that already counts as the source does.
    pub fn counted(self, v: f64) -> f64 {
        exact(if self.angular { v.to_degrees() } else { v })
    }

    pub fn value(self, q: f64) -> f64 {
        self.counted(self.shown.value(q))
    }

    pub fn sign(self) -> &'static str {
        unit_sign(self.unit())
    }
}

pub fn unit_sign(unit: &str) -> &str {
    if unit == "deg" {
        "°"
    } else {
        unit
    }
}

/// A joint as the texts name it: `rail #0`.
pub fn joint_name(design: &Design, joint: usize) -> String {
    format!("{} #{joint}", design.mech_joints[joint].kind.form())
}
