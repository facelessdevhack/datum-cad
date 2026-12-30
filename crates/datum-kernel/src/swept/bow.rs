//! The arc of a rounding: from the direction of the one face to that of the other, round an edge or a corner.
//!
//! Beside a thin rim these two lie nearly back to back, and then they do not say which way round the arc goes: a tenth of a
//! degree at its ends, as a corner asks for it that several faces share, can turn its middle by ninety. So a third
//! direction does, the one straight out from the edge. The arc is the part of the circle through all three, on the ball of
//! radius 1 round the place.

use occt_gp::Vec3;

use super::grower::turn_between;

/// Below this the three directions are in one line for all that is known.
const STRAIGHT: f64 = 1e-18;

#[derive(Clone, Copy, Debug)]
pub(super) struct Bow {
    /// The middle of the circle, and from there the way to where the arc begins, and a way as long square to that.
    pub middle: Vec3,
    pub from: Vec3,
    pub side: Vec3,
    /// Square to the circle, of length 1.
    pub up: Vec3,
    /// By so much (radians) the arc goes round.
    pub turn: f64,
}

impl Bow {
    /// From `a` through `out` to `b`, all of length 1.
    pub fn new(a: &Vec3, out: &Vec3, b: &Vec3) -> Bow {
        let mut up = (*out - *a).crossed(&(*b - *out));
        if up.magnitude() < STRAIGHT {
            up = a.crossed(b);
        }
        let size = up.magnitude();
        if size < STRAIGHT {
            let none = Vec3::new(0.0, 0.0, 0.0);
            return Bow {
                middle: none,
                from: *a,
                side: none,
                up: none,
                turn: 0.0,
            };
        }
        up = up * (1.0 / size);
        let middle = up * up.dot(a);
        let [from, over, to] = [a, out, b].map(|x| *x - middle);
        Bow {
            middle,
            from,
            side: up.crossed(&from),
            up,
            turn: turn_between(&from, &over) + turn_between(&over, &to),
        }
    }

    /// The direction at part `s` of the arc.
    pub fn at(&self, s: f64) -> Vec3 {
        let (sin, cos) = (s * self.turn).sin_cos();
        self.middle + self.from * cos + self.side * sin
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turned(degrees: f64) -> Vec3 {
        let a = degrees.to_radians();
        Vec3::new(a.cos(), a.sin(), 0.0)
    }

    #[test]
    fn an_arc_goes_evenly_from_one_direction_to_the_other() {
        let bow = Bow::new(&turned(0.0), &turned(45.0), &turned(90.0));
        assert!((bow.at(1.0 / 3.0) - turned(30.0)).magnitude() < 1e-12);
        assert!((bow.at(1.0) - turned(90.0)).magnitude() < 1e-12);
        let none = Bow::new(&turned(10.0), &turned(10.0), &turned(10.0));
        assert!((none.at(0.5) - turned(10.0)).magnitude() < 1e-12);
        // As narrow as the rounding of an edge that runs out.
        for turn in [1e-3, 1e-5, 1e-8] {
            let bow = Bow::new(&turned(0.0), &turned(turn / 2.0), &turned(turn));
            assert!((bow.at(0.5) - turned(turn / 2.0)).magnitude() < 1e-13);
            assert!((bow.at(1.0) - turned(turn)).magnitude() < 1e-13);
        }
    }

    #[test]
    fn what_a_corner_takes_from_the_ends_does_not_turn_the_middle() {
        // Back to back, and nearly so: one end half a degree along the edge, which runs along z.
        let out = turned(90.0);
        for turn in [180.0, 179.5, 170.0] {
            let aside = |n: Vec3| (n + Vec3::new(0.0, 0.0, 0.01)).normalized().unwrap();
            let (a, b) = (aside(turned(90.0 - turn / 2.0)), turned(90.0 + turn / 2.0));
            let bow = Bow::new(&a, &out, &b);
            assert!((bow.at(0.0) - a).magnitude() < 1e-12 && (bow.at(1.0) - b).magnitude() < 1e-12);
            for i in 0..=20 {
                let n = bow.at(f64::from(i) / 20.0);
                assert!(
                    (n.magnitude() - 1.0).abs() < 1e-12 && n.z().abs() <= 0.0101,
                    "{n:?}"
                );
            }
        }
    }
}
