// Written for datum since 2026-12-26, not a part of Open CASCADE Technology: see NOTICE.
//! A plate with a round hole from above and a bore that crosses it: through it, beside its axis, along its bottom, at its
//! end, askew. How much is cut away is summed up here from the heights at which the bore lies over each point of the hole.
use std::f64::consts::PI;

use occt_bop::{BooleanOperation, Operation};
use occt_check::Analyzer;
use occt_gp::{Ax2, Dir, Pnt};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::Shape;

const PLATE: [f64; 3] = [90.0, 80.0, 45.0];
/// How far the hole and the bore reach out of the plate.
const OUT: f64 = 1.0;

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-7, false, false).unwrap().0.mass()
}

fn of_two(op: Operation, a: &Shape, b: &Shape) -> Result<Shape, String> {
    let mut o = BooleanOperation::with_shapes(a.clone(), b.clone(), op);
    o.build();
    if o.has_errors() {
        return Err(format!("{op:?}: {:?}", o.report().errors()));
    }
    let made = o.shape().clone();
    if Analyzer::new(&made, true).unwrap().is_valid_shape().unwrap() { Ok(made) } else { Err(format!("{op:?} is not valid")) }
}

#[derive(Debug, Clone, Copy)]
struct Bored {
    radius: f64,
    depth: f64,
    /// The bore: its radius, how high its axis lies over the bottom of the hole, how far it passes the axis of the hole, its
    /// turn about the axis of the hole, and its tilt out of the plane of the plate.
    bore: f64,
    level: f64,
    beside: f64,
    turn: f64,
    tilt: f64,
}

impl Bored {
    const LONG: f64 = 20.0;

    /// The hole and the bore, for a plate whose upper side is z = 0. The seam of the hole points along X.
    fn tools(&self) -> [Shape; 2] {
        let round = |at: Pnt, axis: Dir, x: Dir, r: f64, h: f64| {
            MakeOneAxis::cylinder_axes(Ax2::new(at, axis, x).unwrap(), r, h).solid().unwrap().into_shape()
        };
        let hole = round(Pnt::new(0.0, 0.0, -self.depth), Dir::DZ, Dir::DX, self.radius, self.depth + OUT);
        let (along, up) = ([self.turn.cos(), self.turn.sin()], self.tilt.sin());
        let axis = Dir::new(along[0] * self.tilt.cos(), along[1] * self.tilt.cos(), up).unwrap();
        let back = 0.5 * Self::LONG;
        let at = Pnt::new(
            -self.beside * along[1] - back * axis.x(),
            self.beside * along[0] - back * axis.y(),
            self.level - self.depth - back * axis.z(),
        );
        [hole, round(at, axis, Dir::new(-along[1], along[0], 0.0).unwrap(), self.bore, Self::LONG)]
    }

    /// What the hole and the bore share. The bore ends outside of the hole.
    fn shared(&self) -> f64 {
        let n = 600;
        let mut sum = 0.0;
        for i in 0..n {
            // The sines take the steep ends of the bore's circle away.
            let t = PI * ((i as f64 + 0.5) / n as f64 - 0.5);
            let across = self.beside + self.bore * t.sin();
            let half = (self.radius * self.radius - across * across).max(0.0).sqrt();
            let thick = self.bore * t.cos() / self.tilt.cos();
            for j in 0..n {
                let x = half * (2.0 * (j as f64 + 0.5) / n as f64 - 1.0);
                let middle = self.level + x * self.tilt.tan();
                let height = (middle + thick).min(self.depth + OUT) - (middle - thick).max(0.0);
                sum += height.max(0.0) * 2.0 * half / n as f64 * self.bore * t.cos() * PI / n as f64;
            }
        }
        sum
    }

    fn check(&self) -> Result<(), String> {
        let [hole, bore] = self.tools();
        let drilled = |h: f64| PI * self.radius * self.radius * h;
        let round = PI * self.bore * self.bore * Self::LONG;
        let shared = self.shared();
        let made = |what: &str, op: Operation, a: &Shape, b: &Shape, right: f64| {
            let s = of_two(op, a, b).map_err(|e| format!("{self:?}: {what}: {e}"))?;
            let v = volume(&s);
            if (v - right).abs() < 1e-3 { Ok(s) } else { Err(format!("{self:?}: {what} {v}, right is {right}")) }
        };
        let (cut, whole) = (Operation::Cut, PLATE[0] * PLATE[1] * PLATE[2]);
        let mut plate = MakeBox::from_pnt(&Pnt::new(-45.0, -40.0, -PLATE[2]), PLATE[0], PLATE[1], PLATE[2]);
        let plate = plate.solid().unwrap().into_shape();
        // At once, and one after the other.
        let away = drilled(self.depth) + round - shared;
        let both = made("hole and bore", Operation::Fuse, &hole, &bore, away + drilled(OUT))?;
        made("both cut", cut, &plate, &both, whole - away)?;
        made("both shared", Operation::Common, &plate, &both, away)?;
        let once = made("hole cut", cut, &plate, &hole, whole - drilled(self.depth))?;
        made("then the bore", cut, &once, &bore, whole - away)?;
        let once = made("bore cut", cut, &plate, &bore, whole - round)?;
        made("then the hole", cut, &once, &hole, whole - away)?;
        Ok(())
    }
}

/// The holes for threads from M3 to M12, with a bore along the bottom, over it, half under it, beside the axis, turned
/// about it, and askew.
#[test]
fn bores_across_holes_for_threads() {
    let mut wrong = vec![];
    for (radius, depth) in [(1.25, 7.0), (1.65, 8.25), (2.1, 9.0), (2.5, 10.0), (3.4, 14.0), (4.25, 17.0), (5.1, 20.0)] {
        let bore = 0.6 * radius;
        let plain = Bored { radius, depth, bore, level: bore, beside: 0.0, turn: 0.0, tilt: 0.0 };
        let cases = [
            plain,
            Bored { turn: PI / 6.0, ..plain },
            Bored { turn: PI / 2.0, ..plain },
            Bored { level: 0.5 * depth, ..plain },
            Bored { level: 0.0, ..plain },
            Bored { beside: 0.3 * radius, ..plain },
            Bored { beside: 0.4 * radius, ..plain },
            Bored { level: 0.5 * depth, turn: 0.4, tilt: 0.2, ..plain },
        ];
        wrong.extend(cases.iter().filter_map(|c| c.check().err()));
    }
    assert!(wrong.is_empty(), "{} are wrong:\n{}", wrong.len(), wrong.join("\n"));
}
