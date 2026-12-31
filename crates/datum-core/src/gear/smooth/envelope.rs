//! Test reference in module units. Intersect each circle of the blank with
//! the actual line and rounded corner in 20,000 successive cutter positions.
use datum_core::gear::GearTeeth;
use std::f64::consts::PI;

pub struct Rack {
    pitch: f64,
    angle: f64,
    radius: f64,
    x: f64,
    places: Vec<[f64; 5]>,
}

impl Rack {
    pub fn rolled(g: GearTeeth) -> Self {
        let pitch = f64::from(g.teeth) / 2.0;
        let angle = g.pressure_angle;
        let (s, c) = angle.sin_cos();
        // Distance from the sharp corner to a tangency point along either edge.
        let slope = (PI / 4.0 - angle / 2.0).tan();
        let land = PI / 4.0 - 1.25 * angle.tan();
        let along = if (angle.to_degrees() - 20.0).abs() < 1e-10 {
            0.38 * slope
        } else {
            (0.25 / c).min(land).min(0.38 * slope)
        };
        let radius = along / slope;
        let x = pitch - 1.25 + radius;
        let side = PI / 4.0 - g.backlash / (2.0 * g.module);
        let centre = side + 1.25 * angle.tan() + along;
        let span = ((pitch + 1.0).powi(2) - (pitch - 1.25).powi(2)).sqrt();
        let places = (0..20_000)
            .map(|k| {
                let travel = centre + span * (f64::from(k) / 10_000.0 - 1.0);
                let y = centre - travel;
                [
                    travel / pitch,
                    (side - travel) * c + pitch * s,
                    y,
                    x.hypot(y),
                    y.atan2(x),
                ]
            })
            .collect();
        Self {
            pitch,
            angle,
            radius,
            x,
            places,
        }
    }

    /// The smallest angle a cutting edge reaches at this radius.
    pub fn angle_at(&self, r: f64) -> f64 {
        let mut least = f64::INFINITY;
        let corner = self.x - self.radius * self.angle.sin();
        for &[turn, normal, y, d, angle] in &self.places {
            if normal.abs() <= r {
                let a = (normal / r).asin() - self.angle;
                if r * a.cos() >= corner {
                    least = least.min(turn + a);
                }
            }
            if (r - d).abs() <= self.radius + 1e-12 {
                let cosine = (r * r + d * d - self.radius * self.radius) / (2.0 * r * d);
                let a = angle - cosine.clamp(-1.0, 1.0).acos();
                if r * a.cos() <= corner && r * a.sin() <= y {
                    least = least.min(turn + a);
                }
            }
        }
        assert!(least.is_finite(), "uncut at {r}");
        least
    }
}

pub fn area(g: GearTeeth) -> f64 {
    let rack = Rack::rolled(g);
    let root = rack.pitch - 1.25;
    // A solid disc and z teeth, each integrated as 2 angle(r) r dr.
    let dr = 2.25 / 512.0;
    let half: f64 = (0..512)
        .map(|i| {
            let r = root + (f64::from(i) + 0.5) * dr;
            rack.angle_at(r) * r * dr
        })
        .sum();
    (PI * root * root + 2.0 * f64::from(g.teeth) * half) * g.module.powi(2)
}
