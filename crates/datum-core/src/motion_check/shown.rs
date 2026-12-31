//! How a driver value is written: with its unit, as the source counts it.

use crate::ir::Design;

/// The coordinate of one joint as the reports write it: mm of travel (along a path the arc
/// length, not the travel from home), degrees of a turn.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shown {
    /// Added to the coordinate.
    offset: f64,
    angular: bool,
}

impl Shown {
    pub fn of(design: &Design, joint: usize) -> Shown {
        Shown {
            offset: crate::mechanism::shown_value(design, joint, 0.0),
            angular: design
                .mech_joints
                .get(joint)
                .is_some_and(|j| j.kind.is_angular()),
        }
    }

    /// The value the report means, in mm or rad.
    pub fn value(self, q: f64) -> f64 {
        q + self.offset
    }

    /// Keep a narrow range or collision witness distinct from nearby poses.
    pub fn witness(self, q: f64) -> String {
        let (x, scale, suffix) = if self.angular {
            (self.value(q).to_degrees(), 100., "°")
        } else {
            (self.value(q), 1000., "mm")
        };
        if (x - (x * scale).round() / scale).abs() <= 1e-9 {
            return self.text(q);
        }
        let shown = format!("{x:.9}");
        format!("{}{suffix}", shown.trim_end_matches('0'))
    }

    pub fn text(self, q: f64) -> String {
        // (No `-0.00`.)
        let v = |v: f64, unit: f64| (v * unit).round() / unit + 0.0;
        if self.angular {
            format!("{:.2}°", v(self.value(q).to_degrees(), 100.0))
        } else {
            format!("{:.3}mm", v(self.value(q), 1000.0))
        }
    }
}
