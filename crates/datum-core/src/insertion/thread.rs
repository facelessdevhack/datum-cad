//! A worm on its way out by its own thread.
//!
//! It turns many times on it, and a pose lies within reach of the next one only a few micrometres on. Two things hold for the
//! whole way at once. Turned about its axis a body stays in the rings that its faces sweep round, so what is clear of
//! these, drawn along the way, is never met. And the thread itself runs on in the room that a longer worm fills: what
//! is clear of that is never met by the thread, either.

use super::rigid_path::{Budget, Screw, Solid, KERNEL_WORK, MARGIN};
use crate::assembly::Transform;
use crate::bearing::off_axis;
use crate::collide::{
    clear_of_region, dot, halved, sub, BoxTree, MeshInstance, MAX_MESH_DEVIATION_MM,
};
use crate::gear::worm::Worm;
use crate::gear_drive::flanks::beside_the_involute;
use crate::geom::GeometryBackend;
use std::cell::Cell;
use std::f64::consts::{PI, TAU};

/// The first part of the way (mm). Behind it the faces of two bodies that stood on each other are farther apart than their meshes may
/// lie beside them.
const LIFT: f64 = 4.0 * MAX_MESH_DEVIATION_MM;
/// As far (in modules) the distance from a flank is told, at most.
const NEAR: f64 = 0.2;
/// The most pieces that the triangles of one body are halved into, for each of them.
const MOST_PIECES: usize = 40;
/// The work of looking at one pair of bodies: the rings of all their triangles, and how far one is from the thread.
const WORK: usize = 10 * KERNEL_WORK;

/// A worm (own frame: that of `worm`) and where it stands.
#[derive(Clone, Copy, Debug)]
pub(super) struct Thread {
    pub worm: Worm,
    pub at: Transform,
}

/// What is known of a body on its way past another one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Past {
    Clear,
    /// So far (mm) from its seat on; what happens before is to be looked at.
    ClearFrom(f64),
    /// The thread meets it, or may do so.
    Blocked,
    /// Something else of the body may meet it.
    Unknown,
}

/// What a triangle sweeps when it is turned about the axis: from which to which radius, and from which to which height along
/// the way, with the real face that it stands for.
#[derive(Clone, Copy)]
struct Ring {
    r: [f64; 2],
    z: [f64; 2],
}

/// The triangles of a body in the frame of the worm, and their rings; `up`: 1 where the way goes along its `+Z`, else -1.
fn rings(mesh: &MeshInstance, own: &Transform, up: f64) -> (Vec<[[f64; 3]; 3]>, Vec<Ring>) {
    let triangles = mesh.triangles(own);
    let ring = |(k, t): (usize, &[[f64; 3]; 3])| {
        let z = t.map(|p| p[2] * up);
        let [low, high] = [z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2])];
        let far = t.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
        let beside = mesh.mesh.reach(k as u32);
        // (A face square to the axis may end beside its triangles, but is as high.)
        let over = match high - low <= 1e-9 {
            true => mesh.mesh.off_the_plane(k as u32),
            false => beside,
        };
        Ring {
            r: [off_axis(t) - beside, far + beside],
            z: [low - over, high + over],
        }
    };
    let rings = triangles.iter().enumerate().map(ring).collect();
    (triangles, rings)
}

impl Thread {
    /// Whether `body` meets nothing of `still` on its way out along `screw`.
    pub(super) fn past(
        &self,
        backend: &mut impl GeometryBackend,
        (body, still): (Solid, Solid),
        screw: &Screw,
        budget: &Budget,
    ) -> Past {
        let [moving, there] = [body.0, still.0].map(|h| backend.collision_mesh(h));
        let (Some(moving), Some(there)) = (moving, there) else {
            return Past::Unknown;
        };
        if !budget.spend(WORK) {
            return Past::Blocked;
        }
        let own = self.at.inverse();
        let up = dot(screw.along, self.at.z_axis()).signum();
        let (triangles, swept) = rings(&moving, &own, up);
        let (_, stands) = rings(&there, &own, up);
        let boxes: Vec<[[f64; 3]; 3]> = (stands.iter())
            .map(|s| {
                [
                    [s.r[0], s.z[0], 0.0],
                    [s.r[1], s.z[0], 0.0],
                    [s.r[1], s.z[1], 0.0],
                ]
            })
            .collect();
        let tree = BoxTree::of(&boxes);
        // Whether the ring of a triangle meets one of `still` on the way, `from` its seat on.
        let met = |ring: &Ring, from: f64| {
            let apart = |low: [f64; 2], high: [f64; 2]| {
                let beside = ring.r[1] < low[0] || high[0] < ring.r[0];
                let along = ring.z[1] + screw.length < low[1] || high[1] < ring.z[0] + from;
                beside || along
            };
            let (most, found) = (Cell::new(0.5), Cell::new(false));
            let key = |low: [f64; 3], high: [f64; 3]| {
                f64::from(apart([low[0], low[1]], [high[0], high[1]]))
            };
            tree.search(key, &most, |t| {
                let s = &stands[t as usize];
                if !apart([s.r[0], s.z[0]], [s.r[1], s.z[1]]) {
                    found.set(true);
                    most.set(-1.0);
                }
            });
            found.get()
        };
        let near = beside_the_involute(&self.worm);
        let mut pieces = MOST_PIECES * triangles.len();
        let mut room = Ring {
            r: [self.worm.radii().dedendum, self.worm.radii().addendum],
            z: [f64::INFINITY, f64::NEG_INFINITY],
        };
        let mut beside: f64 = 0.0;
        let mut found = Past::Clear;
        for (k, ring) in swept.iter().enumerate() {
            if !met(ring, 0.0) {
                continue;
            }
            if !met(ring, LIFT) {
                found = Past::ClearFrom(LIFT);
                continue;
            }
            if !self.is_in_the_thread(&triangles[k], near, &mut pieces) {
                return Past::Unknown;
            }
            room.r[0] = room.r[0].min(ring.r[0]).max(0.0);
            room.z = [room.z[0].min(ring.z[0]), room.z[1].max(ring.z[1])];
            beside = beside.max(moving.mesh.reach(k as u32));
        }
        if room.z[0] > room.z[1] {
            return found;
        }
        // (`is_in_the_thread` allows `near` along the axis and across it.)
        let margin = std::f64::consts::SQRT_2 * near + beside + MARGIN;
        let is_clear = |from: f64| {
            let ends = [room.z[0] + from, room.z[1] + screw.length].map(|z| z * up);
            let room = Ring {
                z: [ends[0].min(ends[1]), ends[0].max(ends[1])],
                ..room
            };
            let inside = [
                0.5 * (room.r[0] + self.worm.radii().dedendum),
                0.0,
                0.5 * (room.z[0] + room.z[1]),
            ];
            clear_of_region(&there, margin, self.at.apply(inside), |p| {
                self.beside_the_thread(own.apply(p), &room)
            })
        };
        if is_clear(0.0) {
            found
        } else if is_clear(LIFT) {
            Past::ClearFrom(LIFT)
        } else {
            Past::Blocked
        }
    }

    /// At most how far (mm) the point `p` is from the thread, as long as `room` is high, and from its core as far inward as `room` goes.
    fn beside_the_thread(&self, p: [f64; 3], room: &Ring) -> f64 {
        let radii = self.worm.radii();
        let rise = self.per_rad();
        let r = p[0].hypot(p[1]);
        let beyond = (room.z[0] - p[2])
            .max(p[2] - room.z[1])
            .max(room.r[0] - r)
            .max(0.0);
        let core = beyond.max(r - radii.dedendum);
        // Along the axis from the nearest flank; what that is across it follows from how fast it changes at most, as near as `NEAR`.
        let pitch = PI * self.worm.module;
        let from = p[2] - rise * p[1].atan2(p[0]);
        let from = (from - (from / pitch).round() * pitch).abs();
        let along = from
            - self
                .worm
                .half_thread(r.clamp(radii.dedendum, radii.addendum));
        // (0 where that reaches the axis: nothing is told then.)
        let nearest = (r.max(radii.dedendum) - NEAR * self.worm.module).max(0.0);
        let thinner = rise
            * (radii.addendum.powi(2) - radii.base.powi(2))
                .max(0.0)
                .sqrt()
            / (radii.base * radii.addendum);
        let fast = (1.0 + (rise / nearest).powi(2) + thinner * thinner).sqrt();
        let flank = (along / fast).min(NEAR * self.worm.module);
        core.min(beyond.max(r - radii.addendum).max(flank))
    }

    /// How far (mm) the thread rises for each rad about `+Z`.
    fn per_rad(&self) -> f64 {
        (self.worm.lead() / TAU).copysign(self.worm.lead_angle)
    }

    /// Whether a triangle lies in the worm, however long that is, or at most `near` (mm) beside it along and across the axis.
    /// `pieces`: how many may still be looked at.
    fn is_in_the_thread(&self, triangle: &[[f64; 3]; 3], near: f64, pieces: &mut usize) -> bool {
        let radii = self.worm.radii();
        let rise = self.per_rad();
        let pitch = PI * self.worm.module;
        let mut open = vec![*triangle];
        while let Some(t) = open.pop() {
            let Some(left) = pieces.checked_sub(1) else {
                return false;
            };
            *pieces = left;
            let r = t.map(|p| p[0].hypot(p[1]));
            // (The distance from the axis is greatest at a corner.)
            if r.iter().all(|r| *r <= radii.dedendum + near) {
                continue;
            }
            if r.iter().any(|r| *r > radii.addendum + near) {
                return false;
            }
            let edge = (0..3)
                .map(|k| sub(t[(k + 1) % 3], t[k]))
                .map(|e| dot(e, e).sqrt())
                .fold(0.0, f64::max);
            let least = off_axis(&t);
            if least > 0.5 * radii.dedendum {
                // How far from the middle of a thread, along the axis: at a corner farthest, but for what the angle bends over
                // the triangle (at most `rise / r^2` for each mm and mm). A thread gets thinner outward ever faster.
                let bend = rise.abs() / (least * least) * edge * edge / 6.0;
                let middle: [f64; 2] = [0, 1].map(|k| t.iter().map(|p| p[k]).sum());
                let about = middle[1].atan2(middle[0]);
                let from = t.map(|[x, y, z]| {
                    let on = [x * middle[0] + y * middle[1], y * middle[0] - x * middle[1]];
                    z - rise * (about + on[1].atan2(on[0]))
                });
                let thread = (from.iter().sum::<f64>() / 3.0 / pitch).round() * pitch;
                let inside = |k: usize| {
                    (from[k] - thread).abs() + bend <= self.worm.half_thread(r[k]) + near
                };
                if (0..3).all(inside) {
                    continue;
                }
            }
            if edge < near {
                return false;
            }
            open.extend(halved(t));
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Half of the thickness of a thread along the axis at the radius `r`, by the book. (Involute helicoid: along the axis a thread
    /// gets thinner by `lead / 2 pi` times the involute function of the angle between the radius and the base circle's tangent.)
    fn half(worm: &Worm, r: f64) -> f64 {
        let lead = PI * worm.module * f64::from(worm.starts);
        let pitch = lead / (TAU * worm.lead_angle.abs().tan());
        let across = (worm.pressure_angle.tan() / worm.lead_angle.abs().tan()).atan();
        let base = pitch * across.cos();
        let inv = |a: f64| a.tan() - a;
        0.5 * (0.5 * PI * worm.module - worm.backlash)
            + lead / TAU * (inv(across) - inv((base / r.max(base)).acos()))
    }

    /// A point of the worm: `on` (part of half a thread, 1.0 is the flank) from the middle of thread `n`, at the radius `r` and the
    /// angle `angle`.
    fn point(worm: &Worm, n: f64, on: f64, r: f64, angle: f64) -> [f64; 3] {
        let lead = PI * worm.module * f64::from(worm.starts);
        let z = worm.lead_angle.signum() * lead * angle / TAU
            + n * PI * worm.module
            + on * half(worm, r);
        [r * angle.cos(), r * angle.sin(), z]
    }

    /// Module 1, 20 degrees, 0.05 mm thinner.
    fn worm(starts: u32, lead_angle: f64) -> Worm {
        Worm {
            module: 1.0,
            starts,
            pressure_angle: 20f64.to_radians(),
            length: 10.0,
            lead_angle: lead_angle.to_radians(),
            backlash: 0.05,
        }
    }

    // Value: protects=nothing that reaches out of the thread between its corners is taken for a part of it; fails_when=the corners of a
    // triangle speak for all of it; why_new=the room of a thread is new; seam=none
    #[test]
    fn a_triangle_in_the_thread_is_there_with_all_of_its_points() {
        let mut seed = 7u64;
        let mut random = |lo: f64, hi: f64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            lo + (hi - lo) * ((seed >> 33) as f64 / (1u64 << 31) as f64)
        };
        let (mut taken, mut left) = (0, 0);
        for (starts, lead) in [(1, 5.0), (12, 45.0), (6, -30.0)] {
            let worm = worm(starts, lead);
            let thread = Thread {
                worm,
                at: Transform::IDENTITY,
            };
            let radii = worm.radii();
            for _ in 0..600 {
                let (angle, span) = (random(0.0, 6.0), random(0.0, 2.0));
                let corner = |on, r, part: f64| point(&worm, 0.0, on, r, angle + part * span);
                let t = [0.0, 0.5, 1.0].map(|part| {
                    corner(
                        random(-1.0, 1.0).signum(),
                        random(radii.dedendum, radii.addendum),
                        part,
                    )
                });
                if !thread.is_in_the_thread(&t, 0.002, &mut 100_000) {
                    left += 1;
                    continue;
                }
                taken += 1;
                for (i, j) in (0..=20).flat_map(|i| (0..=20 - i).map(move |j| (i, j))) {
                    let share = [f64::from(i) / 20.0, f64::from(j) / 20.0];
                    let share = [share[0], share[1], 1.0 - share[0] - share[1]];
                    let p: [f64; 3] =
                        std::array::from_fn(|k| (0..3).map(|c| share[c] * t[c][k]).sum());
                    let r = p[0].hypot(p[1]);
                    let turn = p[1].atan2(p[0]) - angle;
                    let turn = angle + turn - TAU * (turn / TAU).round();
                    let from = p[2] - point(&worm, 0.0, 0.0, r, turn)[2];
                    let out = (from.abs() - half(&worm, r)).min(r - radii.dedendum);
                    assert!(out < 0.0021, "{worm:?}: {out} at {p:?} of {t:?}");
                }
            }
        }
        assert!(taken > 300 && left > 100, "{taken} in, {left} not");
    }

    // Value: protects=a worm that carries something in its groove is not turned out through its wheel; fails_when=a point beside the
    // flank counts as thread, or the thread is looked for at the wrong turn, hand or start; why_new=the room of a thread is
    // new; seam=kernel (`gear_worm_insertion.rs`)
    #[test]
    fn what_lies_in_the_thread_is_told_from_what_lies_beside_it() {
        let deg = f64::to_radians;
        for (starts, lead, module) in [
            (1, 5.0, 1.0),
            (1, -5.0, 1.0),
            (3, 30.0, 2.0),
            (12, -45.0, 1.0),
        ] {
            let worm = Worm {
                module,
                starts,
                pressure_angle: deg(20.0),
                length: 10.0,
                lead_angle: deg(lead),
                backlash: 0.05,
            };
            let thread = Thread {
                worm,
                at: Transform::IDENTITY,
            };
            let radii = worm.radii();
            let is_in = |t: [[f64; 3]; 3]| thread.is_in_the_thread(&t, 0.0015 * module, &mut 1000);
            // Corners on a flank, a few degrees and half of the height of the thread apart: the triangle hangs through a little.
            let on = |on: f64, r: f64, angle: f64| {
                let n = (angle * 7.0).round();
                [(r, 0.0), (r + 0.2 * module, deg(0.5)), (r, deg(1.0))]
                    .map(|(r, more)| point(&worm, n, on, r, angle + more))
            };
            for k in 0..40 {
                let angle = 0.7 * f64::from(k);
                let r = radii.dedendum + module * (0.2 + 0.03 * f64::from(k % 10));
                for side in [-1.0, 0.3, 1.0] {
                    assert!(is_in(on(side, r, angle)), "{worm:?} {k} {side}");
                }
                // 0.02 modules beside the flank, and in the middle of the groove.
                let mut t = on(1.0, r, angle);
                t.iter_mut().for_each(|p| p[2] += 0.02 * module);
                assert!(!is_in(t), "{worm:?} {k}");
                let t = [0.0, 0.01, 0.02].map(|a| point(&worm, 2.5, a, r, angle + a));
                assert!(!is_in(t), "{worm:?} {k}");
                // The core, and past the tips.
                let round = |r: f64| {
                    [0.0, 0.1, 0.2].map(|a| [r * f64::cos(angle + a), r * f64::sin(angle + a), a])
                };
                assert!(is_in(round(radii.dedendum)));
                assert!(!is_in(round(radii.addendum + 0.01 * module)));
            }
            // From one thread to the next one, both corners in a thread.
            let r = 0.5 * (radii.dedendum + radii.addendum);
            let across = [0.0, 1.0, 1.0].map(|n| point(&worm, n, 0.0, r, 0.1 * n));
            assert!(!is_in(across), "{worm:?}");
        }
    }

    // Value: protects=a wheel is told clear of a thread only where it is; fails_when=the distance from a flank is told along the axis, or for
    // the wrong radius, hand or start; why_new=the distance from an endless thread is new; seam=`clear_of_region`
    #[test]
    fn no_point_is_told_farther_from_a_thread_than_it_is() {
        for (starts, lead) in [(1, 5.0), (2, -12.0), (6, 30.0)] {
            let worm = worm(starts, lead);
            let thread = Thread {
                worm,
                at: Transform::IDENTITY,
            };
            let radii = worm.radii();
            let room = Ring {
                r: [radii.dedendum - 0.5, radii.addendum],
                z: [-200.0, 200.0],
            };
            let apart = |p: [f64; 3], q: [f64; 3]| dot(sub(p, q), sub(p, q)).sqrt();
            for k in 0..24 {
                let (n, angle) = (f64::from(k % 5), 0.9 * f64::from(k));
                let r = radii.dedendum + 0.3 + 0.08 * f64::from(k % 20);
                let away = 0.02 + 0.006 * f64::from(k);
                let mut p = point(&worm, n, 1.0, r, angle);
                p[2] += away;
                // The nearest point of that flank, on a grid round it.
                let steps = || (-60..=60).map(f64::from);
                let nearest = steps()
                    .flat_map(|i| steps().map(move |j| (r + i * 0.004, angle + j * 0.004 / r)))
                    .filter(|(r, _)| *r <= radii.addendum)
                    .map(|(r, a)| apart(p, point(&worm, n, 1.0, r, a)))
                    .fold(f64::INFINITY, f64::min);
                let told = thread.beside_the_thread(p, &room);
                assert!(told <= nearest + 1e-9, "{worm:?} {k}: {told} for {nearest}");
                assert!(told >= 0.9 * nearest, "{worm:?} {k}: {told} for {nearest}");
            }
            // In the thread and in the core, past the tips, below the end, and in the hollow of the core.
            let at = |r: f64, z: f64| {
                let mut p = point(&worm, 0.0, 0.0, r, 0.4);
                p[2] += z;
                p
            };
            assert!(thread.beside_the_thread(at(radii.addendum - 0.1, 0.0), &room) <= 0.0);
            assert!(thread.beside_the_thread(at(radii.dedendum - 0.1, 0.7), &room) <= 0.0);
            let past = thread.beside_the_thread(at(radii.addendum + 3.0, 0.0), &room);
            assert!((past - 3.0).abs() < 1e-9, "{past}");
            let below = thread.beside_the_thread([radii.dedendum - 0.1, 0.0, -202.0], &room);
            assert!((below - 2.0).abs() < 1e-9, "{below}");
            let hollow = thread.beside_the_thread([radii.dedendum - 1.5, 0.0, 5.0], &room);
            assert!((hollow - 1.0).abs() < 1e-9, "{hollow}");
        }
    }
}
