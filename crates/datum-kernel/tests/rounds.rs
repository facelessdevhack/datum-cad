//! Rounds of whole bodies, against Steiner's formula.
#![cfg(feature = "kernel")]

use std::f64::consts::PI;

use datum_kernel::{new_ctx, Digests};

/// A body between a rectangle on the ground and another one above it.
struct Tower {
    low: [f64; 2],
    top: [f64; 2],
    height: f64,
}

impl Tower {
    /// How much each side leans in: mm per mm of height.
    fn lean(&self) -> [f64; 2] {
        [0, 1].map(|i| (self.low[i] - self.top[i]) / 2.0 / self.height)
    }

    /// What is left when every face moves in by `r`.
    fn shrunk(&self, r: f64) -> Tower {
        let half = |i: usize, z: f64| {
            let s = self.lean()[i];
            self.low[i] / 2.0 - s * z - r * s.hypot(1.0)
        };
        Tower {
            low: [0, 1].map(|i| 2.0 * half(i, r)),
            top: [0, 1].map(|i| 2.0 * half(i, self.height - r)),
            height: self.height - 2.0 * r,
        }
    }

    /// The volume when a ball of radius `r` has rolled round all edges: the shrunk body and all that is no
    /// further than `r` from it, V + S r + M r² + 4/3 π r³.
    fn rounded(&self, r: f64) -> f64 {
        let inner = self.shrunk(r);
        let ([a, b], [c, d], h) = (inner.low, inner.top, inner.height);
        let [s, t] = self.lean();
        let volume = h / 6.0 * (a * b + (a + c) * (b + d) + c * d);
        let area = a * b + c * d + (b + d) * h * s.hypot(1.0) + (a + c) * h * t.hypot(1.0);
        // Half the sum of length times the angle between the two normals, over the edges.
        let lean = |s: f64| s / s.hypot(1.0);
        let below = |s: f64| (-lean(s)).acos();
        let above = |s: f64| lean(s).acos();
        let rising = 4.0 * h * (1.0 + s * s + t * t).sqrt() * (lean(s) * lean(t)).acos();
        let bend =
            (2.0 * (b * below(s) + a * below(t) + d * above(s) + c * above(t)) + rising) / 2.0;
        volume + area * r + bend * r * r + 4.0 / 3.0 * PI * r.powi(3)
    }
}

/// The corners of a rounded body with straight edges are parts of the ball. A corner that is only a free
/// surface between its three rounds took up to 3 mm³ too much.
#[test]
fn the_corners_of_a_rounded_tower_are_parts_of_a_ball() {
    for (low, top, height, r) in [
        ([16.0, 12.0], [10.0, 8.0], 10.0, 1.0),
        ([10.9, 24.8], [25.1, 11.6], 14.4, 2.332),
        ([9.4, 11.6], [18.1, 23.5], 20.8, 1.986),
        ([23.4, 9.7], [15.0, 16.1], 5.8, 2.344),
        ([14.6, 5.6], [22.7, 14.5], 20.6, 1.785),
    ] {
        let tower = Tower { low, top, height };
        let mut c = new_ctx(Digests {
            mesh_key: |_, _| false,
            face_key: |_| [0; 32],
        });
        let mut section = |[x, y]: [f64; 2], z: f64| {
            let (x, y) = (x / 2.0, y / 2.0);
            let face = c.pin_mut().profile(&[-x, -y, x, -y, x, y, -x, y]).unwrap();
            c.pin_mut().translate(face, 0.0, 0.0, z).unwrap()
        };
        let sections = [section(low, 0.0), section(top, height)];
        let solid = c.pin_mut().loft(&sections, false).unwrap();
        let round = c.pin_mut().fillet(solid, r).unwrap();
        let (volume, exact) = (c.volume(round).unwrap(), tower.rounded(r));
        assert!(
            (volume - exact).abs() < 1e-3,
            "{low:?} {top:?} {height} r {r}: {volume} is not {exact}"
        );
    }
}
