//! Random gear trains against the hand method: every body's turn is worked out while the train is put together, by the
//! product of the teeth on fixed axes and by Willis' formula where a carrier turns. No equations are solved here.

use datum_core::assembly::build_graph;
use datum_core::mechanism::solve_pose;
use datum_core::pipeline::compile;

/// SplitMix64.
struct Dice(u64);

impl Dice {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next() as f64 / u64::MAX as f64
    }

    fn teeth(&mut self) -> u32 {
        14 + self.below(24) as u32
    }
}

/// How far a body turns for one turn of the first and of the second input.
type Turn = [f64; 2];

struct Body {
    /// The body that holds its pivot, and where that is (mm).
    on: usize,
    at: [f64; 2],
    turn: Turn,
    gears: Vec<usize>,
}

#[derive(Clone, Copy)]
struct Gear {
    teeth: u32,
    /// Its axis (mm), its place along that, and where a tooth points (deg).
    at: [f64; 2],
    level: usize,
    spin: f64,
}

/// Body 0 is the frame.
struct Train {
    bodies: Vec<Body>,
    gears: Vec<Gear>,
    drives: Vec<[usize; 2]>,
    inputs: Vec<usize>,
    level: usize,
}

/// Module 1, the axes 0.1 mm farther apart than the pitch circles touch.
fn distance(a: u32, b: u32) -> f64 {
    f64::from(a + b) / 2.0 + 0.1
}

fn mixed(of: &[(f64, Turn)]) -> Turn {
    std::array::from_fn(|k| of.iter().map(|(by, turn)| by * turn[k]).sum())
}

impl Train {
    fn body(&mut self, on: usize, at: [f64; 2], turn: Turn) -> usize {
        self.bodies.push(Body {
            on,
            at,
            turn,
            gears: Vec::new(),
        });
        self.bodies.len() - 1
    }

    fn gear(&mut self, body: usize, gear: Gear) -> usize {
        self.gears.push(gear);
        self.bodies[body].gears.push(self.gears.len() - 1);
        self.gears.len() - 1
    }

    /// A gear on `body` at `at` that meshes with gear `with`, a tooth in the middle of a gap.
    fn meshing(&mut self, (body, at): (usize, [f64; 2]), teeth: u32, with: usize) -> usize {
        let first = self.gears[with];
        let way = (at[1] - first.at[1]).atan2(at[0] - first.at[0]);
        let way = way.to_degrees();
        let pitch = |n: u32| 360.0 / f64::from(n);
        // The line of the axes is this many pitches past a tooth of the first gear, so as many short of a gap of the new one.
        let past = ((way - first.spin) / pitch(first.teeth)).rem_euclid(1.0);
        let spin = way + 180.0 - (0.5 - past) * pitch(teeth);
        let gear = Gear {
            teeth,
            at,
            level: first.level,
            spin,
        };
        let gear = self.gear(body, gear);
        self.drives.push([with, gear]);
        gear
    }

    fn on_a_new_level(
        &mut self,
        dice: &mut Dice,
        (body, at): (usize, [f64; 2]),
        teeth: u32,
    ) -> usize {
        self.level += 1;
        let gear = Gear {
            teeth,
            at,
            level: self.level,
            spin: dice.between(0.0, 360.0),
        };
        self.gear(body, gear)
    }

    /// A gear beside the last one of `from`, on an axis of the frame.
    fn beside(&mut self, dice: &mut Dice, from: usize) -> usize {
        // On a gear of its own (two gears on one shaft), or on the last one there is (an idler).
        let last = self.bodies[from].gears.last().copied();
        let with = match last.filter(|_| dice.below(2) == 0) {
            Some(gear) => gear,
            None => {
                let teeth = dice.teeth();
                self.on_a_new_level(dice, (from, self.bodies[from].at), teeth)
            }
        };
        let (first, second) = (self.gears[with].teeth, dice.teeth());
        let (way, far) = (
            dice.between(0.0, std::f64::consts::TAU),
            distance(first, second),
        );
        let [x, y] = self.bodies[from].at;
        // On fixed axes the turns are as the teeth, the wrong way round.
        let turn = mixed(&[(
            -f64::from(first) / f64::from(second),
            self.bodies[from].turn,
        )]);
        let at = [x + far * way.cos(), y + far * way.sin()];
        let body = self.body(0, at, turn);
        self.meshing((body, at), second, with);
        body
    }

    /// Two suns and a carrier on the axis of `from`, which is one of them; one more stands still or is the second input.
    /// Returns the third one.
    fn epicyclic(&mut self, dice: &mut Dice, from: usize) -> usize {
        // Sun a (za) on the planet (z1), the planet (z2) on sun b (zb); or the planet (z2) on a second one (z3), and that
        // (z4) on sun b.
        let is_double = dice.below(2) == 0;
        let (za, z1, z2, zb, z3, z4) = loop {
            let [za, z1, z2, zb, z3, z4] = std::array::from_fn(|_| dice.teeth());
            // One planet stands at one distance from both suns.
            if is_double || za + z1 == z2 + zb && za * z2 != z1 * zb {
                break (za, z1, z2, zb, z3, z4);
            }
        };
        let [fa, f1, f2, fb, f3, f4] = [za, z1, z2, zb, z3, z4].map(f64::from);
        // The turn of sun b for one of sun a where the carrier stands still.
        let fixed = match is_double {
            true => -(fa / f1) * (f2 / f3) * (f4 / fb),
            false => (fa / f1) * (f2 / fb),
        };
        let at = self.bodies[from].at;
        // Who is what: 0 sun a, 1 sun b, 2 the carrier.
        let role = dice.below(3);
        let known = (role + 1 + dice.below(2)) % 3;
        let third = 3 - role - known;
        let mut who = [usize::MAX; 3];
        who[role] = from;
        who[known] = match self.inputs.len() < 2 && dice.below(2) == 0 {
            true => {
                let body = self.body(0, at, [0.0, 1.0]);
                self.inputs.push(body);
                body
            }
            false => 0,
        };
        let turn = |k: usize| self.bodies[who[k]].turn;
        // Willis: (b - c) = fixed (a - c).
        let turn = match third {
            0 => mixed(&[(1.0 / fixed, turn(1)), (1.0 - 1.0 / fixed, turn(2))]),
            1 => mixed(&[(fixed, turn(0)), (1.0 - fixed, turn(2))]),
            _ => mixed(&[
                (1.0 / (1.0 - fixed), turn(1)),
                (-fixed / (1.0 - fixed), turn(0)),
            ]),
        };
        who[third] = self.body(0, at, turn);
        let [a, b, carrier] = who;
        let [ta, tb, tc] = who.map(|k| self.bodies[k].turn);
        let on_carrier = |by: f64, sun: Turn| mixed(&[(-by, sun), (1.0 + by, tc)]);
        let sun = self.on_a_new_level(dice, (a, at), za);
        let (way, far) = (dice.between(0.0, std::f64::consts::TAU), distance(za, z1));
        let beside = |way: f64, far: f64| [at[0] + far * way.cos(), at[1] + far * way.sin()];
        let pin = beside(way, far);
        let first = self.body(carrier, pin, on_carrier(fa / f1, ta));
        self.meshing((first, pin), z1, sun);
        let inner = self.on_a_new_level(dice, (first, pin), z2);
        if is_double {
            // The two planets and the axis of the suns are a triangle of three distances.
            let (out, between) = (distance(z4, zb), distance(z2, z3));
            let cos = (far * far + out * out - between * between) / (2.0 * far * out);
            let way = way + cos.clamp(-1.0, 1.0).acos();
            let pin = beside(way, out);
            let second = self.body(carrier, pin, on_carrier(fb / f4, tb));
            self.meshing((second, pin), z3, inner);
            let outer = self.on_a_new_level(dice, (second, pin), z4);
            self.meshing((b, at), zb, outer);
        } else {
            self.meshing((b, at), zb, inner);
        }
        who[third]
    }

    fn random(dice: &mut Dice) -> Train {
        let mut train = Train {
            bodies: Vec::new(),
            gears: Vec::new(),
            drives: Vec::new(),
            inputs: Vec::new(),
            level: 0,
        };
        train.body(0, [0.0, 0.0], [0.0, 0.0]);
        let mut last = train.body(0, [0.0, 0.0], [1.0, 0.0]);
        train.inputs.push(last);
        for _ in 0..1 + dice.below(4) {
            last = match dice.below(2) {
                0 => train.beside(dice, last),
                _ => train.epicyclic(dice, last),
            };
        }
        train
    }

    /// The source, and per body (from 1 on) the sense in which its pivot counts it. The pivots stand upright or upside
    /// down, with either body named first, the gears lie on either face, and the assembly begins with any of the bodies.
    fn source(&self, dice: &mut Dice) -> (String, Vec<f64>) {
        let mut out = String::from(
            "struct Seat { d: Length }\n\
             fn pin(x: Length, y: Length) -> Solid { return move(cylinder(6mm, 6mm, datum_z()), x, y, 0mm); }\n\
             fn nip(x: Length, y: Length) -> Solid { return move(rotate(cylinder(6mm, 6mm, datum_z()), 1, 0, 0, 180deg), x, y, 0mm); }\n\
             fn cog(n: Count, spin: Angle, z: Length) -> Solid { return move(rotate(spur_gear(1mm, n, 20deg, 6mm), 0, 0, 1, spin), 0mm, 0mm, z); }\n\
             fn goc(n: Count, spin: Angle, z: Length) -> Solid { return move(rotate(rotate(spur_gear(1mm, n, 20deg, 6mm), 1, 0, 0, 180deg), 0, 0, 1, spin), 0mm, 0mm, z + 6mm); }\n\
             fn main() {\n    process fdm;\n",
        );
        for (b, body) in self.bodies.iter().enumerate() {
            let [x, y] = body.at;
            let mut solid = format!("move(cylinder(6mm, 9mm, datum_z()), {x}mm, {y}mm, 0mm)");
            for &g in &body.gears {
                let (gear, way) = (self.gears[g], ["cog", "goc"][dice.below(2)]);
                let z = 10 * gear.level;
                let [x, y] = gear.at;
                out += &format!(
                    "    let g{g} = move({way}({}, {}deg, {z}mm), {x}mm, {y}mm, 0mm);\n",
                    gear.teeth, gear.spin
                );
                solid += &format!(", g{g}");
            }
            out += &format!("    let b{b} = fuse(box(5mm, 5mm, 5mm), {solid});\n");
        }
        let mut senses = Vec::new();
        for (b, body) in self.bodies.iter().enumerate().skip(1) {
            let (pin, up) = [("pin", 1.0), ("nip", -1.0)][dice.below(2)];
            let [x, y] = body.at;
            let frame = format!("{pin}({x}mm, {y}mm)");
            let axle = |k: usize| format!("provide(b{k}.a{b}, Seat {{ d: 6mm }}, {frame})");
            let hub = |k: usize| format!("provide(b{k}.h{b}, Seat {{ d: 6.6mm }}, {frame})");
            let is_hub = dice.below(2) == 0;
            let (first, second) = match is_hub {
                true => (axle(body.on), hub(b)),
                false => (axle(b), hub(body.on)),
            };
            out += &format!("    pivot({first}, {second});\n");
            senses.push(if is_hub { up } else { -up });
        }
        for [a, b] in &self.drives {
            let [a, b] = match dice.below(2) {
                0 => [a, b],
                _ => [b, a],
            };
            out += &format!("    gear_drive(g{a}, g{b});\n");
        }
        let first = dice.below(self.bodies.len());
        let names = (0..self.bodies.len()).map(|k| (k + first) % self.bodies.len());
        let names: Vec<String> = names.map(|k| format!("b{k}")).collect();
        out += &format!("    emit assembly({});\n}}\n", names.join(", "));
        (out, senses)
    }
}

// Value: protects=the turn of every gear of a train, whatever it is made of: idlers, two gears on a shaft, planets on
// carriers that turn or stand, one input or two, driven from either end; fails_when=a sign, a carrier or the axis that a
// pivot is counted about is wrong somewhere; why_new=trains were checked one by one; seam=pipeline to solve_pose;
// no_claim=ring gears and other kinds
#[test]
fn random_trains_turn_as_worked_out_by_willis() {
    let mut dice = Dice(20261231);
    let (mut carriers, mut twice, mut longest) = (0, 0, 0);
    for round in 0..TRAINS {
        let train = Train::random(&mut dice);
        let (source, senses) = train.source(&mut dice);
        let result = compile(&source);
        assert!(
            !result.has_errors(),
            "{round}: {:?}\n{source}",
            result.diagnostics
        );
        let design = result.design.expect("a design");
        let graph = build_graph(&design);
        // What pivot k (of body k + 1) stands at for the turns `by` of the two inputs.
        let want = |k: usize, by: Turn| {
            let body = &train.bodies[k + 1];
            let turn = |b: usize| -> f64 { (0..2).map(|i| train.bodies[b].turn[i] * by[i]).sum() };
            senses[k] * (turn(k + 1) - turn(body.on))
        };
        let pivots = 0..senses.len();
        for _ in 0..3 {
            let by = [dice.between(-4.0, 4.0), dice.between(-4.0, 4.0)];
            // Driven at its inputs, or (one input) at any pivot that turns fast enough to tell.
            let mut set: Vec<usize> = train.inputs.iter().map(|b| b - 1).collect();
            let k = dice.below(senses.len());
            if set.len() == 1 && (want(k, [1.0, 0.0])).abs() > 0.05 {
                set = vec![k];
            }
            let set: Vec<_> = set.iter().map(|&k| (k, 0, want(k, by))).collect();
            let pose = solve_pose(&design, &graph, &set);
            assert!(pose.reached(), "{round}: {set:?}\n{source}");
            let fastest = pivots
                .clone()
                .map(|k| want(k, by).abs())
                .fold(1.0, f64::max);
            for k in pivots.clone() {
                let (is, want) = (pose.coords[k][0], want(k, by));
                assert!(
                    (is - want).abs() < 1e-9 * fastest,
                    "{round}: pivot #{k} at {is} for {want}, driven by {set:?}\n{source}"
                );
            }
        }
        carriers += usize::from(train.bodies.iter().any(|b| b.on != 0));
        twice += usize::from(train.inputs.len() == 2);
        longest = longest.max(train.drives.len());
    }
    // The dice made all kinds.
    assert!(
        carriers > TRAINS / 2 && twice > TRAINS / 5 && longest >= 8,
        "{carriers} {twice} {longest}"
    );
}

const TRAINS: usize = 2000;
