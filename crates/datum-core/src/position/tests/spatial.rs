//! Machines in space against their formulas: planar ones with every member and joint turned and
//! moved in its own frame, a universal joint, a linkage of four skew axes, two loops that share a
//! bar; and random ranges against the first place where a formula leaves one.

use super::edges::{turned, wired, Wire};
use super::*;

/// The rigid motion of a turn by `a` about X or Z and a shift along it.
fn about(axis: usize, a: f64, shift: f64) -> Transform {
    let (s, c) = a.sin_cos();
    match axis {
        0 => turned(
            [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
            [shift, 0.0, 0.0],
        ),
        _ => turned(
            [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            [0.0, 0.0, shift],
        ),
    }
}

fn anywhere(random: &mut Random, far: f64) -> Transform {
    let mut turn = |axis| about(axis, random.between(-PI, PI), 0.0);
    let turn = turn(2).compose(&turn(0)).compose(&turn(2));
    turned(turn.rot, [0; 3].map(|_| random.between(-far, far)))
}

/// A machine whose joint 0 is driven, and where each member is, seen from member 0.
struct Known {
    joints: Vec<Wire>,
    poses: Box<dyn Fn(f64) -> Option<Vec<Transform>>>,
}

impl Known {
    /// The same machine with its members' frames anywhere, and the joints anywhere on their axes.
    fn hidden(self, random: &mut Random) -> Known {
        let members = (self.poses)(0.0).expect("a pose as drawn").len();
        let g: Vec<Transform> = (0..members).map(|_| anywhere(random, 50.0)).collect();
        let joints = self
            .joints
            .into_iter()
            .map(|Wire(kind, (a, b), (fa, fb), range)| {
                let on = about(2, random.between(-PI, PI), random.between(-20.0, 20.0));
                let put = |m: usize, f: &Transform| g[m].compose(f).compose(&on);
                Wire(kind, (a, b), (put(a, &fa), put(b, &fb)), range)
            });
        let joints = joints.collect();
        let poses = self.poses;
        Known {
            joints,
            poses: Box::new(move |t| {
                let from = |(m, p): (usize, Transform)| g[0].compose(&p).compose(&g[m].inverse());
                Some(poses(t)?.into_iter().enumerate().map(from).collect())
            }),
        }
    }

    /// Hold what is proven over `range` against the poses. How much of the range is proven.
    fn hold(
        &self,
        range: (f64, f64),
        random: &mut Random,
        tally: &mut Tally,
    ) -> Option<(f64, f64)> {
        let members = (self.poses)(0.0).expect("a pose as drawn").len();
        let d = wired(members, &self.joints);
        tally.ways += 1;
        let clock = std::time::Instant::now();
        let way = Way::prove(&d, &build_graph(&d), (0, range), &[], 20_000);
        tally.seconds += clock.elapsed().as_secs_f64();
        let mut way = match way {
            Ok(way) => way,
            Err(stop) => {
                tally.undecided.push((stop.why, 0.0));
                return None;
            }
        };
        for stop in [way.low, way.high] {
            match stop {
                None => tally.whole += 1,
                Some(s) if s.shown => tally.turned_back += 1,
                Some(s) => tally.undecided.push((s.why, s.after)),
            }
        }
        let (lo, hi) = way.covers()?;
        let mut window = (random.between(lo, hi), random.between(lo, hi));
        if window.0 > window.1 {
            window = (window.1, window.0);
        }
        let mut tight = true;
        for m in 1..members {
            let mut place = |member| Place {
                member,
                frame: anywhere(random, 40.0),
            };
            let (a, b) = (place(0), place(m));
            let close = |e: &Extent, by: f64| {
                e.least.seen - e.least.bound <= by && e.greatest.bound - e.greatest.seen <= by
            };
            let good = |e: &Extent| close(e, 0.05);
            let near = |e: &Extent| close(e, 0.05 * DEG);
            let known = |t: &Travel| t.back.1 - t.back.0 <= 0.05 && t.on.1 - t.on.0 <= 0.05;
            let line = anywhere(random, 1.0).rot[0];
            let found = (
                way.distance(&a, &b, window, good),
                way.angle(&a, &b, window, near),
                way.travel(&a, &b, line, window, known),
            );
            let (Ok(distance), Ok(angle), Ok(travel)) = found else {
                tally.undecided.push((Why::Close, window.0));
                return None;
            };
            tight &= good(&distance) && near(&angle);
            let (mut most, mut least, mut back, mut on) = (f64::MIN, f64::MAX, 0.0_f64, 0.0_f64);
            for k in 0..=200 {
                let t = window.0 + (window.1 - window.0) * f64::from(k) / 200.0;
                let Some(poses) = (self.poses)(t) else {
                    tally.outside.push(format!("no pose at {t}"));
                    return None;
                };
                let to = a.frame.inverse().compose(&poses[m]).compose(&b.frame);
                let r = &to.rot;
                let across = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
                let size = |v: [f64; 3]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
                let turn = size(across).atan2(r[0][0] + r[1][1] + r[2][2] - 1.0);
                let (far, x) = (
                    size(to.trans),
                    (0..3).map(|i| to.trans[i] * line[i]).sum::<f64>(),
                );
                if far < distance.least.bound || far > distance.greatest.bound {
                    tally
                        .outside
                        .push(format!("member {m}: {far} at {t}: {distance:?}"));
                }
                if turn < angle.least.bound || turn > angle.greatest.bound {
                    tally
                        .outside
                        .push(format!("member {m}: {turn} at {t}: {angle:?}"));
                }
                (most, least) = (most.max(x), least.min(x));
                (back, on) = (back.max(most - x), on.max(x - least));
            }
            if back > travel.back.1 || on > travel.on.1 {
                tally
                    .outside
                    .push(format!("member {m}: {back} {on}: {travel:?}"));
            }
            if back < travel.back.0 - 0.1 || on < travel.on.0 - 0.1 {
                tally
                    .outside
                    .push(format!("member {m}: only {back} {on}: {travel:?}"));
            }
        }
        tally.tight += usize::from(tight);
        tally.solved.push(way.solved());
        Some((lo, hi))
    }
}

/// A frame at `p` with its X at the angle `a`: a bar lies along it.
fn lying(p: P, a: f64) -> Transform {
    Transform::translation(p[0], p[1], 0.0).compose(&about(2, a, 0.0))
}

fn beyond(l: f64) -> Transform {
    Transform::translation(l, 0.0, 0.0)
}

fn pivot(sides: (usize, usize), a: Transform, b: Transform) -> Wire {
    Wire("pivot", sides, (a, b), None)
}

/// Each bar lies along the X of its own frame, its pins at 0 and at its length. `spin` is what a
/// joint has to read 0 as drawn.
fn four_bar(l: FourBar) -> Known {
    let (_, rod, rocker) = l.pose(l.drawn).expect("a pose as drawn");
    let spin = |f: Transform, a: f64| f.compose(&about(2, a, 0.0));
    let o = Transform::IDENTITY;
    let joints = vec![
        pivot((0, 1), spin(o, l.drawn), o),
        pivot((0, 3), spin(beyond(l.ground), rocker), o),
        pivot((1, 2), spin(beyond(l.crank), rod - l.drawn), o),
        pivot((3, 2), spin(beyond(l.rocker), rod - rocker), beyond(l.rod)),
    ];
    let poses = move |t: f64| {
        let (pin, rod, rocker) = l.pose(l.drawn + t)?;
        let at = |p, a| lying(p, a);
        Some(vec![
            o,
            at([0.0; 2], l.drawn + t),
            at(pin, rod),
            at([l.ground, 0.0], rocker),
        ])
    };
    Known {
        joints,
        poses: Box::new(poses),
    }
}

/// The rocker of one four-bar is the crank of another: two loops share it.
fn six_bar(l: FourBar, m: FourBar, lead: f64) -> Option<Known> {
    let (_, _, rocker) = l.pose(l.drawn)?;
    let from = rocker + lead;
    let (_, rod, last) = m.pose(from)?;
    let mut all = four_bar(l);
    let o = Transform::IDENTITY;
    let q = [l.ground, 0.0];
    let turn = |a: f64| about(2, a, 0.0);
    all.joints.extend([
        pivot(
            (3, 4),
            turn(lead)
                .compose(&beyond(m.crank))
                .compose(&turn(rod - from)),
            o,
        ),
        pivot((0, 5), lying([l.ground + m.ground, 0.0], last), o),
        pivot(
            (5, 4),
            beyond(m.rocker).compose(&turn(rod - last)),
            beyond(m.rod),
        ),
    ]);
    let first = all.poses;
    let poses = move |t: f64| {
        let mut all = first(t)?;
        let (_, _, rocker) = l.pose(l.drawn + t)?;
        let (pin, rod, last) = m.pose(rocker + lead)?;
        all.push(lying([q[0] + pin[0], q[1] + pin[1]], rod));
        all.push(lying([q[0] + m.ground, 0.0], last));
        Some(all)
    };
    Some(Known {
        joints: all.joints,
        poses: Box::new(poses),
    })
}

/// A universal joint: shafts that meet at the angle `bend`, the cross between them. The crosswise
/// axis of the driven fork is square to that of the other and to its own shaft.
fn universal(bend: f64, drawn: f64) -> Known {
    let to = about(0, bend, 0.0);
    // The driving fork's pin lies along X of the frame turned by `a`; the other's follows.
    let follow = move |a: f64| {
        let pin = [a.cos(), a.sin(), 0.0];
        let shaft = [to.rot[0][2], to.rot[1][2], to.rot[2][2]];
        let v = [
            shaft[1] * pin[2] - shaft[2] * pin[1],
            shaft[2] * pin[0] - shaft[0] * pin[2],
            shaft[0] * pin[1] - shaft[1] * pin[0],
        ];
        // In the frame of the driven shaft: its angle there.
        let on = |k: usize| (0..3).map(|i| to.rot[i][k] * v[i]).sum::<f64>();
        on(1).atan2(on(0))
    };
    let (a0, b0) = (drawn, follow(drawn));
    // A pin's frame: Z along the X of its shaft's frame.
    let pin = turned(
        [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        [0.0; 3],
    );
    let o = Transform::IDENTITY;
    let place = move |t: f64| {
        let driving = about(2, a0 + t, 0.0);
        let driven = to.compose(&about(2, follow(a0 + t), 0.0));
        let (u, v) = (driving.compose(&pin), driven.compose(&pin));
        // The cross: Z along the first pin, X along the second.
        let col = |f: &Transform| [f.rot[0][2], f.rot[1][2], f.rot[2][2]];
        let (z, x) = (col(&u), col(&v));
        let y = [
            z[1] * x[2] - z[2] * x[1],
            z[2] * x[0] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ];
        let rot = [0, 1, 2].map(|i| [x[i], y[i], z[i]]);
        vec![o, driving, turned(rot, [0.0; 3]), driven]
    };
    let drawn = place(0.0);
    let second = pin;
    let seen = |m: usize, f: Transform| drawn[m].inverse().compose(&f);
    let joints = vec![
        pivot((0, 1), about(2, a0, 0.0), o),
        pivot((0, 3), to.compose(&about(2, b0, 0.0)), o),
        pivot((1, 2), pin, seen(2, drawn[1].compose(&pin))),
        pivot((3, 2), second, seen(2, drawn[3].compose(&second))),
    ];
    Known {
        joints,
        poses: Box::new(move |t| Some(place(t))),
    }
}

/// Four bars on four skew axes (Bennett): it moves only because the lengths are as the sines of the
/// twists, so three equations are left over.
fn skew(a: f64, twist: (f64, f64), drawn: f64) -> Known {
    let (al, be) = twist;
    let b = a * be.sin() / al.sin();
    let k = ((be + al) / 2.0).sin() / ((be - al) / 2.0).sin();
    let second = move |t: f64| 2.0 * k.atan2((t / 2.0).tan());
    let turn = |a: f64| about(2, a, 0.0);
    let (one, two) = (about(0, al, a), about(0, be, b));
    let poses = move |t: f64| {
        let (x, y) = (drawn + t, second(drawn + t));
        let first = turn(x);
        let next = first.compose(&one).compose(&turn(y));
        let last = next.compose(&two).compose(&turn(-x));
        Some(vec![Transform::IDENTITY, first, next, last])
    };
    let (x, y) = (drawn, second(drawn));
    let o = Transform::IDENTITY;
    let joints = vec![
        pivot((0, 1), turn(x), o),
        pivot((1, 2), one.compose(&turn(y)), o),
        pivot((2, 3), two.compose(&turn(-x)), o),
        pivot((3, 0), one.compose(&turn(-y)), two.inverse()),
    ];
    Known {
        joints,
        poses: Box::new(poses),
    }
}

// Value: protects=places, angles and travels in space are inside of what is proven: planar four-bars turned member by member, universal joints, skew axes, two loops with a common bar; fails_when=a row, a sign or an arm is only right in a plane, or loops that share a bar are not solved together; why_new=only planar machines were tried; seam=none; no_claim=how tight the bounds are is only printed
#[test]
fn machines_in_space_are_where_their_formulas_say() {
    let mut random = Random(0x1234_5678_9abc_def1);
    let mut tallies = [0; 4].map(|_| Tally::default());
    for _ in 0..rounds(6) {
        let range = (random.between(-1.5, 0.0), random.between(0.0, 1.5));
        let l = random_four_bar(&mut random, 1.0);
        let two = loop {
            let (l, m) = (
                random_four_bar(&mut random, 1.0),
                random_four_bar(&mut random, 1.0),
            );
            if let Some(two) = six_bar(l, m, random.between(-PI, PI)) {
                break two;
            }
        };
        let bend = random.between(0.05, 1.0) * random.sign();
        let twist = (random.between(0.3, 0.9), random.between(1.0, 1.6));
        let start = random.between(0.5, 2.6);
        let bennett = skew(random.between(10.0, 60.0), twist, start);
        // It takes many pieces, and at half a turn its formula jumps.
        let short = (
            range.0.max(0.3 - start) / 3.0,
            range.1.min(2.8 - start) / 3.0,
        );
        let all = [
            (four_bar(l), range),
            (universal(bend, random.between(-PI, PI)), range),
            (bennett, short),
            (two, range),
        ];
        for ((machine, range), tally) in all.into_iter().zip(&mut tallies) {
            machine.hidden(&mut random).hold(range, &mut random, tally);
        }
    }
    let names = [
        "four-bar in space",
        "universal joint",
        "skew axes",
        "two loops",
    ];
    for (tally, name) in tallies.into_iter().zip(names) {
        let tally = tally.checked(name);
        assert!(
            tally.solved.len() * 10 >= tally.ways * 8,
            "{name}: {:?}",
            tally.undecided
        );
    }
}

// Value: protects=with random ranges on the undriven bearings the way goes on as long as the formula stays inside of them and no farther, and a stop that is shown is where it leaves one; fails_when=a range is not looked at between solved positions, or held against the wrong turn; why_new=ranges were tried on one machine; seam=none; no_claim=a range that is only touched may end undecided
#[test]
fn a_way_ends_where_a_range_does() {
    let mut random = Random(0x0dd0_beef_cafe_f00d);
    let mut tally = Tally::default();
    let mut stops = 0;
    for _ in 0..rounds(30) {
        let l = random_four_bar(&mut random, 1.0);
        let mut machine = four_bar(l);
        let mut ranges = [None; 4];
        for j in 1..4 {
            if random.between(0.0, 1.0) < 0.6 {
                let r = (-random.between(0.0, 2.5), random.between(0.0, 2.5));
                (machine.joints[j].3, ranges[j]) = (Some(r), Some(r));
            }
        }
        let d = wired(4, &machine.joints);
        let to = random.between(0.0, 3.0) * random.sign();
        tally.ways += 1;
        // The first place beyond a range, joint by joint, as datum reads its turn.
        let past = |t: f64, by: f64| {
            let all = l.joints(t)?;
            let past = (all.iter().zip(&ranges)).position(|(x, r)| {
                r.is_some_and(|(lo, hi)| {
                    let x = unwound(*x, (lo + hi) / 2.0);
                    x < lo - by || x > hi + by
                })
            });
            Some(past)
        };
        let way = Way::prove(
            &d,
            &build_graph(&d),
            (0, (to.min(0.0), to.max(0.0))),
            &[],
            20_000,
        );
        let Ok(way) = way else {
            tally.undecided.push((Why::Close, 0.0));
            continue;
        };
        let stop = if to > 0.0 { way.high } else { way.low };
        let end = match (way.covers(), stop) {
            (_, None) => to,
            (_, Some(s)) => s.after,
        };
        for k in 0..=2000 {
            let t = end * f64::from(k) / 2000.0;
            if past(t, 2e-7) != Some(None) {
                tally
                    .outside
                    .push(format!("{t} of {end}: {l:?} {ranges:?} {stop:?}"));
                break;
            }
        }
        match stop {
            None => tally.whole += 1,
            Some(s) if !s.shown => tally.undecided.push((s.why, s.after)),
            Some(s) => {
                tally.turned_back += 1;
                stops += usize::from(matches!(s.why, Why::PastRange(_)));
                // Between what is proven and what is told the formula leaves the range, or ends.
                let gone = (0..=200).any(|k| {
                    let t = s.after + (s.before - s.after) * f64::from(k) / 200.0;
                    past(t, 0.0) != Some(None)
                });
                if !gone {
                    tally
                        .outside
                        .push(format!("{s:?} is no end: {l:?} {ranges:?}"));
                }
            }
        }
    }
    let tally = tally.checked("ranges");
    assert!(stops * 4 > tally.ways, "{stops} stops");
}
