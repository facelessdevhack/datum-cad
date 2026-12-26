//! Rounds against the ball that rolls along the edge.
#![cfg(feature = "kernel")]

use std::f64::consts::PI;

use datum_kernel::{new_ctx, Digests};

const DIGESTS: Digests = Digests {
    mesh_key: |_, _| false,
    face_key: |_| [0; 32],
};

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
        let mut c = new_ctx(DIGESTS);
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

/// The edge between the wall of a cylinder and a slot that leans. Rounds within 1e-5 mm of the ball give a
/// face there whose outline crosses itself; within 1e-4 mm the round builds.
#[test]
fn an_edge_that_only_a_wider_tolerance_rounds_is_rounded() {
    let mut c = new_ctx(DIGESTS);
    let post = c.pin_mut().cylinder(24.63, 25.05).unwrap();
    let slot = c.pin_mut().box3(12.37, 11.11, 60.0).unwrap();
    let slot = (c.pin_mut().translate(slot, -12.37 / 2.0, -11.11 / 2.0, 0.0)).unwrap();
    let slot = (c.pin_mut().rotate(slot, 1.0, 0.3, 0.0, 0.3851352560316231)).unwrap();
    let slot = c.pin_mut().translate(slot, -0.48, 3.61, -20.0).unwrap();
    let solid = c.pin_mut().cut(post, slot).unwrap();
    let edge = [9.302783, -8.007356, 10.609796, 21.476727];
    let one = c.pin_mut().fillet_edges(solid, &edge, 0.43).unwrap();
    // A box round that edge.
    let region = c.pin_mut().box3(3.0, 3.0, 22.5).unwrap();
    let region = c.pin_mut().translate(region, 8.0, -9.4, -1.0).unwrap();
    let other = c.pin_mut().round_in(solid, region, 0.43, false).unwrap();
    // What the ball does not reach, summed over 64 million points drawn at random: 6.0516 ± 0.0018 mm³.
    for round in [one, other] {
        let gone = c.volume(solid).unwrap() - c.volume(round).unwrap();
        assert!((gone - 6.0516).abs() < 0.006, "{gone} mm³");
    }
}
