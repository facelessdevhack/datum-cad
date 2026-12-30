//! The arc of a rounding: from the direction of the one face to that of the other, round an edge or a corner.
//!
//! It takes the short way. Only beside a thin rim that will not do: there the two lie nearly back to back, and hardly say which
//! way round is the short one. A tenth of a degree at its ends, as a corner asks for it that several faces share, can turn its
//! middle by ninety. Then the arc goes through a third direction, straight out from the edge: it is the part of the circle
//! through all three, on the ball of radius 1 round the place.

use occt_gp::Vec3;

use super::grower::turn_between;

/// Below this the three directions are in one line for all that is known.
const STRAIGHT: f64 = 1e-18;
/// Radians. An arc that goes round by less is one place.
const NONE: f64 = 1e-9;

#[derive(Clone, Copy, Debug)]
pub(super) struct Bow {
    /// The directions where it begins and ends.
    pub ends: [Vec3; 2],
    /// By so much (radians) it goes round.
    pub turn: f64,
    /// Its circle, if it does not take the short way.
    circle: Option<Askew>,
}

/// A circle on the ball that need not go round the middle of that.
#[derive(Clone, Copy, Debug)]
struct Askew {
    middle: Vec3,
    /// From the middle to where the arc begins, and as far square to that.
    from: Vec3,
    side: Vec3,
    up: Vec3,
}

impl Bow {
    /// The short way from `a` to `b`, both of length 1.
    pub fn short(a: &Vec3, b: &Vec3) -> Bow {
        Bow {
            ends: [*a, *b],
            turn: turn_between(a, b),
            circle: None,
        }
    }

    /// From `a` through `out` to `b`, all of length 1.
    pub fn through(a: &Vec3, out: &Vec3, b: &Vec3) -> Bow {
        let up = (*out - *a).crossed(&(*b - *out));
        let size = up.magnitude();
        if size < STRAIGHT {
            return Bow::short(a, b);
        }
        let up = up * (1.0 / size);
        let middle = up * up.dot(a);
        let [from, over, to] = [a, out, b].map(|x| *x - middle);
        Bow {
            ends: [*a, *b],
            turn: turn_between(&from, &over) + turn_between(&over, &to),
            circle: Some(Askew {
                middle,
                from,
                side: up.crossed(&from),
                up,
            }),
        }
    }

    /// The direction at part `s` of the arc.
    pub fn at(&self, s: f64) -> Vec3 {
        let ([a, b], turn) = (self.ends, self.turn);
        if let Some(c) = &self.circle {
            let (sin, cos) = (s * turn).sin_cos();
            return c.middle + c.from * cos + c.side * sin;
        }
        if turn < NONE {
            return a;
        }
        (a * ((1.0 - s) * turn).sin() + b * (s * turn).sin()) * (1.0 / turn.sin())
    }

    /// Of its circle: the middle, the way square to it, that to where the arc begins, and the radius.
    pub fn circle(&self) -> (Vec3, Vec3, Vec3, f64) {
        match &self.circle {
            Some(c) => (c.middle, c.up, c.from, c.from.magnitude()),
            None => {
                let [a, b] = &self.ends;
                (Vec3::new(0.0, 0.0, 0.0), a.crossed(b), *a, 1.0)
            }
        }
    }

    /// As a rational spline of degree two with a ball of radius `by`: the weight of the pole between the two ends, and that
    /// pole times its weight.
    pub fn pole(&self, by: f64) -> (Vec3, f64) {
        let [a, b] = self.ends;
        match &self.circle {
            Some(c) => {
                let w = (self.turn / 2.0).cos();
                let to = (a + b - c.middle * 2.0) * (1.0 / (2.0 * w)) + c.middle * w;
                (to * by, w)
            }
            None => {
                let w = ((1.0 + a.dot(&b).clamp(-1.0, 1.0)) / 2.0).sqrt();
                ((a + b) * (by / (2.0 * w)), w)
            }
        }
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
        let bow = Bow::through(&turned(0.0), &turned(45.0), &turned(90.0));
        assert!((bow.at(1.0 / 3.0) - turned(30.0)).magnitude() < 1e-12);
        assert!((bow.at(1.0) - turned(90.0)).magnitude() < 1e-12);
        let short = Bow::short(&turned(0.0), &turned(90.0));
        assert!((short.at(0.7) - turned(63.0)).magnitude() < 1e-12);
        let none = Bow::through(&turned(10.0), &turned(10.0), &turned(10.0));
        assert!((none.at(0.5) - turned(10.0)).magnitude() < 1e-12);
        // As narrow as the rounding of an edge that runs out.
        for turn in [1e-3, 1e-5, 1e-7] {
            let bow = Bow::through(&turned(0.0), &turned(turn / 2.0), &turned(turn));
            assert!((bow.at(0.5) - turned(turn / 2.0)).magnitude() < 1e-13);
            assert!((bow.at(1.0) - turned(turn)).magnitude() < 1e-13);
        }
    }

    #[test]
    fn the_short_way_is_the_one_through_its_middle() {
        let (a, b) = (turned(0.0), turned(100.0));
        let (short, other) = (Bow::short(&a, &b), Bow::through(&a, &turned(50.0), &b));
        assert!((short.turn - other.turn).abs() < 1e-12);
        for i in 0..=10 {
            let s = f64::from(i) / 10.0;
            assert!((short.at(s) - other.at(s)).magnitude() < 1e-12);
        }
        let ((p, w), (q, x)) = (short.pole(2.0), other.pole(2.0));
        assert!((p - q).magnitude() < 1e-12 && (w - x).abs() < 1e-12);
        // The pole lies where the tangents at both ends meet.
        assert!((p * (1.0 / w) - turned(50.0) * (2.0 / w)).magnitude() < 1e-12);
        let (c, d) = (short.circle(), other.circle());
        assert!((c.0 - d.0).magnitude() < 1e-12 && (c.3 - d.3).abs() < 1e-12);
        assert!(c.1.crossed(&d.1).magnitude() < 1e-12 && (c.2 - d.2).magnitude() < 1e-12);
    }

    #[test]
    fn what_a_corner_takes_from_the_ends_does_not_turn_the_middle() {
        // Back to back, and nearly so: one end half a degree along the edge, which runs along z.
        let out = turned(90.0);
        for turn in [180.0, 179.5, 170.0] {
            let aside = |n: Vec3| (n + Vec3::new(0.0, 0.0, 0.01)).normalized().unwrap();
            let (a, b) = (aside(turned(90.0 - turn / 2.0)), turned(90.0 + turn / 2.0));
            let bow = Bow::through(&a, &out, &b);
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
