//! Whether the tips of gears on crossed shafts pass the finished mate wherever no flanks touch: its roots, and what lies
//! between these and the beginning of its flanks. (Of a wheel with few teeth the tips of a worm come there.)
//!
//! Where a tip is at a turn of its gear, the mate may stand anywhere in the play as long as none of its material is
//! there. What is left free of the play by all points of the tips at once tells whether the gears pass, and by how much
//! the tips push before the flanks would. Material counts, whatever face it has ([`Body`]).

use super::crossed::shafts;
use super::flanks::{Flank, Flanks};
use super::section::between;
use super::{Gear, GearDrive, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, scale};
use crate::geom::TriMesh;
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// In how many parts a tooth pitch is told, the heights of a [`Body`], the way from one pair of teeth to the next, and the
/// play (the bits of a `u64`).
const ANGLES: usize = 2048;
const SLABS: usize = 16;
const PHASES: usize = 120;
const CELLS: usize = u64::BITS as usize;

/// In how many parts a tooth pitch is told where it is only asked whether anything is near.
const COARSE: usize = 32;

/// From one point of a tip to the next one (as a part of the module across the teeth).
const POINTS: f64 = 0.1;

/// How far (mm) a tip may go into the mate: what the triangles of both may lie beside the parts.
const NEAR_MM: f64 = 4.0 * ON_GEAR_MM;

/// The most pairs of teeth that are looked at one by one.
const MOST_STEPS: f64 = 1e6;

/// How far (mm from the axis) the material of a gear goes, tooth by tooth, over some heights in its own frame.
#[derive(Clone, Debug)]
pub(crate) struct Body {
    z: [f64; 2],
    /// By height and tooth, each from half a pitch before its middle to half a pitch behind it, taken back to height 0.
    out: Vec<Vec<[f32; ANGLES]>>,
    /// Transverse envelope over all heights where the root turns back.
    undercut: Option<crate::gear::roll::Outline>,
}

impl Body {
    fn empty(gear: &Gear, z: [f64; 2]) -> Body {
        let teeth = vec![[0.0f32; ANGLES]; gear.teeth.max(1) as usize];
        Body {
            z,
            out: vec![teeth; SLABS],
            undercut: None,
        }
    }

    /// With the material as far out as `out` says for a tooth, an angle (rad) from its middle and a height.
    #[cfg(test)]
    pub(crate) fn told(
        gear: &Gear,
        z: Option<[f64; 2]>,
        out: impl Fn(usize, f64, f64) -> f64,
    ) -> Body {
        let z = z.unwrap_or_default();
        let mut body = Body::empty(gear, z);
        let pitch = TAU / f64::from(gear.teeth);
        for (k, slab) in body.out.iter_mut().enumerate() {
            let height = z[0] + (z[1] - z[0]) * (k as f64 + 0.5) / SLABS as f64;
            for (tooth, parts) in slab.iter_mut().enumerate() {
                for (n, part) in parts.iter_mut().enumerate() {
                    let ends = [n, n + 1].map(|n| (n as f64 / ANGLES as f64 - 0.5) * pitch);
                    let r = ends.map(|angle| out(tooth, angle, height));
                    *part = r[0].max(r[1]) as f32;
                }
            }
        }
        body
    }

    /// Of the finished part's `mesh`, in which the gear's own frame is `at`, between the heights `z` (`None`: nowhere).
    pub(crate) fn of(gear: &Gear, mesh: &TriMesh, at: &Transform, z: Option<[f64; 2]>) -> Body {
        let own = at.inverse();
        let mut body = Body::empty(gear, z.unwrap_or_default());
        let Some(z) = z else {
            return body;
        };
        if gear.worm.is_none()
            && crate::gear::smooth::Flank::new(gear.form).is_ok_and(|f| f.undercut())
        {
            let room = super::section::Room {
                heights: z,
                radii: [
                    (gear.pitch_radius() - 2.0 * gear.module).max(0.0),
                    f64::INFINITY,
                ],
            };
            body.undercut = Some(super::section::outline(gear, mesh, at, &room));
        }
        let corners: Vec<[f64; 5]> = (mesh.positions.iter())
            .map(|p| own.apply(*p))
            .map(|[x, y, h]| [0.0, 0.0, h, x, y])
            .collect();
        let slab = (z[1] - z[0]) / SLABS as f64;
        for tri in &mesh.tris {
            let tri = tri.map(|k| corners[k as usize]);
            let ends = tri.iter().map(|c| (c[2] - z[0]) / slab);
            let lo = ends.clone().fold(f64::INFINITY, f64::min).max(0.0) as usize;
            let hi = ends.fold(-1.0, f64::max);
            if hi < 0.0 {
                continue;
            }
            for (k, teeth) in body.out.iter_mut().enumerate().skip(lo) {
                if k as f64 > hi {
                    break;
                }
                let within = [0, 1].map(|end| z[0] + slab * (k + end) as f64);
                let shape = between(tri, within);
                for (i, p) in shape.iter().enumerate() {
                    let q = &shape[(i + 1) % shape.len()];
                    edge(gear, teeth, [p, q].map(|c| [c[3], c[4], c[2]]));
                }
            }
        }
        body
    }

    /// The least and the greatest height of the slab that `z` is in, and its number.
    fn slab(&self, z: f64) -> Option<usize> {
        let part = (z - self.z[0]) / (self.z[1] - self.z[0]);
        (0.0..=1.0)
            .contains(&part)
            .then(|| ((part * SLABS as f64) as usize).min(SLABS - 1))
    }

    /// All teeth as far out as any of them.
    fn widest(&self) -> Body {
        let all = |teeth: &Vec<[f32; ANGLES]>| {
            let mut most = [0.0; ANGLES];
            for tooth in teeth {
                for (most, r) in most.iter_mut().zip(tooth) {
                    *most = r.max(*most);
                }
            }
            vec![most]
        };
        Body {
            z: self.z,
            out: self.out.iter().map(all).collect(),
            undercut: self.undercut.clone(),
        }
    }

    /// The farthest that any tooth goes out at each height, by coarse parts of a pitch.
    fn coarse(&self) -> Vec<[f32; COARSE]> {
        let most = |teeth: &Vec<[f32; ANGLES]>| {
            let mut most = [0.0f32; COARSE];
            for tooth in teeth {
                for (k, r) in tooth.iter().enumerate() {
                    let most = &mut most[k * COARSE / ANGLES];
                    *most = r.max(*most);
                }
            }
            most
        };
        self.out.iter().map(most).collect()
    }

    /// The least that any tooth goes out at a height: the ground between the teeth.
    fn ground(&self, slab: usize) -> f64 {
        let all = self.out[slab].iter().flatten();
        f64::from(all.copied().fold(f32::INFINITY, f32::min))
    }

    /// Which teeth are one, but for what lies at the edge of a part: by tooth the number of the first one like it.
    fn kinds(&self) -> Vec<usize> {
        let teeth = self.out[0].len();
        let under = |a: &[f32; ANGLES], b: &[f32; ANGLES]| {
            (0..ANGLES).all(|k| {
                let near = &b[k.saturating_sub(1)..=(k + 1).min(ANGLES - 1)];
                near.iter().any(|b| a[k] <= b + 1e-3)
            })
        };
        let like = |a: usize, b: usize| {
            let mut slabs = self.out.iter();
            self.undercut
                .as_ref()
                .is_none_or(|outline| outline.same_tooth(a, b))
                && slabs.all(|s| under(&s[a], &s[b]) && under(&s[b], &s[a]))
        };
        let mut kinds: Vec<usize> = Vec::new();
        for tooth in 0..teeth {
            let known = kinds.iter().copied().find(|k| like(*k, tooth));
            kinds.push(known.unwrap_or(tooth));
        }
        kinds
    }
}

/// Marks what lies under the straight edge between two points (x, y, height).
fn edge(gear: &Gear, teeth: &mut [[f32; ANGLES]], [p, q]: [[f64; 3]; 2]) {
    let pitch = TAU / teeth.len() as f64;
    let all = teeth.len() * ANGLES;
    let cell = TAU / all as f64;
    let polar = |t: f64| {
        let [x, y, z] = [0, 1, 2].map(|i| p[i] + t * (q[i] - p[i]));
        [y.atan2(x) - gear.turn_at(z), x.hypot(y)]
    };
    // Straight in the part, bent when the teeth are taken back: in steps of a small turn.
    let round =
        |a: [f64; 3], b: [f64; 3]| (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
    let spans = round(p, q).abs() + (gear.turn_at(q[2]) - gear.turn_at(p[2])).abs();
    let steps = (spans / 0.02).ceil().clamp(1.0, 1e4);
    let mut before = polar(0.0);
    for k in 1..=steps as usize {
        let mut here = polar(k as f64 / steps);
        here[0] -= TAU * ((here[0] - before[0]) / TAU).round();
        let [a, b] = if before[0] <= here[0] {
            [before, here]
        } else {
            [here, before]
        };
        let ends = [a[0], b[0]].map(|x| ((x + 0.5 * pitch) / cell).floor());
        for n in ends[0] as i64..=ends[1] as i64 {
            let within = [n, n + 1].map(|n| (n as f64 * cell - 0.5 * pitch).clamp(a[0], b[0]));
            let r = within.map(|x| match b[0] - a[0] > 1e-12 {
                true => a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]),
                false => a[1].max(b[1]),
            });
            let n = n.rem_euclid(all as i64) as usize;
            let out = &mut teeth[n / ANGLES][n % ANGLES];
            *out = out.max(r[0].max(r[1]) as f32);
        }
        before = here;
    }
}

/// What the tips of two gears on crossed shafts do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Tips {
    /// They pass. Some push up to `early` mm (across the teeth) before the flanks would.
    Free { early: f64 },
    /// At some turn there is no place for them, wherever in the play the gears stand.
    Blocked(Stands),
    /// Too many pairs of teeth.
    TooMany,
}

/// Where tips do not pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Stands {
    /// Whose tips they are, and how far out (mm) they are there.
    pub(crate) side: usize,
    pub(crate) tip: f64,
    /// How near (mm) they come to the axis of the mate, and how far out its material goes in the ground between its teeth.
    pub(crate) near: f64,
    pub(crate) ground: f64,
    /// The turn (rad) of the first gear about its own `+Z`.
    pub(crate) turn: f64,
}

/// A point of the tip of tooth 0 of gear `side`, where it is when the flanks of that gear have run on by `s` on the line of
/// contact.
#[derive(Clone, Copy)]
struct Point {
    side: usize,
    /// Which teeth of its gear have a tip like that ([`Flanks::of`]).
    kinds: [usize; 2],
    tip: f64,
    s: f64,
    /// In the mate: the slab of its [`Body`], the distance from the axis and the angle at height 0.
    slab: usize,
    r: f64,
    angle: f64,
}

/// How far out a tooth with these flanks goes at the height `z`.
fn tip_at(flanks: [&Flank; 2], z: f64) -> Option<f64> {
    let there = |s: &&super::flanks::Strip| s.z.iter().any(|h| h[0] <= z && z <= h[1]);
    let ends = flanks.map(|f| f.iter().rfind(there).map(|s| s.r[1]));
    ends.into_iter().flatten().reduce(f64::max)
}

/// The two gears along the line on which one side of their flanks touches.
struct Rolling {
    /// From one pair of teeth to the next.
    pitch: f64,
    rate: [f64; 2],
    /// The turn of the second gear that puts its teeth in the middle of the play.
    repair: f64,
    /// Half of the play, on the line.
    half: f64,
    teeth: [f64; 2],
}

/// Which stretch of the way is looked at, how long it is, and the number of its pair of teeth.
#[derive(Clone, Copy)]
struct Stretch {
    from: f64,
    long: f64,
}

impl Rolling {
    /// How far (in pitches) a tip may stand in the material of the mate without being told, whichever way it would get out:
    /// [`NEAR_MM`], and what is marked in a [`Body`] may be one part too wide.
    fn unseen(&self) -> f64 {
        NEAR_MM / self.pitch + 1.0 / ANGLES as f64
    }

    /// How far the second gear is ahead in a part of the play.
    fn ahead(&self, cell: usize) -> f64 {
        self.half * ((2 * cell + 1) as f64 / CELLS as f64 - 1.0)
    }

    /// Where a point that gear `own` has there when its flanks have run on by `s` is in the pattern of the mate's teeth, in
    /// pitches from its tooth 0, with the second gear `ahead`; and how far the flanks of the first gear have run on then.
    fn on(&self, own: usize, (s, angle): (f64, f64), ahead: f64) -> (f64, f64) {
        let mate = 1 - own;
        let first = [s, s - ahead][own];
        let other = [s + ahead, first][own];
        let turned = other / self.rate[mate] + [0.0, self.repair][mate];
        ((angle - turned) * self.teeth[mate] / TAU, first)
    }

    /// Calls `at` with the phase and the part of the play wherever `point` stands in the mate.
    fn blocks(
        &self,
        (flanks, bodies): ([&Flanks; 2], [&Body; 2]),
        point: &Point,
        way: Stretch,
        mut at: impl FnMut(usize, usize),
    ) {
        let (own, mate) = (point.side, 1 - point.side);
        let body = &bodies[mate].out[point.slab];
        let sign = self.rate.map(f64::signum);
        for cell in 0..CELLS {
            let (on, first) = self.on(own, (point.s, point.angle), self.ahead(cell));
            // The pair of teeth that is there in this stretch.
            let step = ((first - way.from) / self.pitch).floor();
            let phase = (first - way.from) / self.pitch - step;
            if phase * self.pitch > way.long {
                continue;
            }
            let deep = self.unseen();
            let there = |on: f64| {
                let tooth = on.round();
                let number = (tooth + step * sign[mate]) as i64;
                let index = number.rem_euclid(body.len() as i64) as usize;
                let out = &body[index];
                let part = ((on - tooth + 0.5) * ANGLES as f64) as usize;
                f64::from(out[part.min(ANGLES - 1)]) > point.r + NEAR_MM
                    && bodies[mate].undercut.as_ref().is_none_or(|outline| {
                        outline.at_tooth(index, (on - tooth) * TAU / self.teeth[mate], point.r)
                    })
            };
            if !(there(on - deep) && there(on + deep)) {
                continue;
            }
            let of = &flanks[own].of;
            let own_tooth = ((step * sign[own]) as i64).rem_euclid(of.len() as i64) as usize;
            if of[own_tooth] == point.kinds {
                at(((phase * PHASES as f64) as usize).min(PHASES - 1), cell);
            }
        }
    }

    /// How much of the play (mm on the line) tips take at most in a stretch, on either side; `Err`: the phase at which they
    /// leave nothing of it, or nothing that goes on.
    fn taken(
        &self,
        of: ([&Flanks; 2], [&Body; 2]),
        points: &[Point],
        way: Stretch,
    ) -> Result<f64, usize> {
        let mut taken = [0u64; PHASES];
        for point in points {
            self.blocks(of, point, way, |phase, cell| taken[phase] |= 1 << cell);
        }
        let phases = ((way.long / self.pitch * PHASES as f64).ceil() as usize).clamp(1, PHASES);
        let mut most = 0;
        let unseen = self.unseen() * self.pitch * CELLS as f64 / (2.0 * self.half);
        for phase in 0..phases {
            let before = match phase {
                0 if phases == PHASES => PHASES - 1,
                _ => phase.saturating_sub(1),
            };
            let free = !taken[phase];
            if free & !taken[before] == 0 {
                return Err(phase);
            }
            // The longest free stretch.
            let mut free_of = [0, 0];
            let mut from = 0;
            for cell in 0..=CELLS {
                if cell == CELLS || free >> cell & 1 == 0 {
                    if cell - from > free_of[1] - free_of[0] {
                        free_of = [from, cell];
                    }
                    from = cell + 1;
                }
            }
            let gone = free_of[0].max(CELLS - free_of[1]);
            // (On either side tips may be in the material by as much without being told: then nothing may be free.)
            if gone > 0 && ((free_of[1] - free_of[0]) as f64) < 2.0 * unseen {
                return Err(phase);
            }
            most = most.max(gone);
        }
        Ok(2.0 * self.half * most as f64 / CELLS as f64)
    }
}

impl GearDrive {
    /// Between which heights the [`Body`] of gear `own` is asked for. `None`: its mate does not come to its teeth.
    pub(super) fn body_heights(&self, frames: &[Transform; 2], own: usize) -> Option<[f64; 2]> {
        let z = self.mate_within(frames, own)?;
        let z = z.map(|z| z.clamp(0.0, self.gears[own].width));
        (z[1] - z[0] > ON_GEAR_MM).then_some(z)
    }

    /// The points of the tips of gear `side` that can come to the teeth of its mate, the shafts `farther` apart.
    fn points(
        &self,
        frames: &[Transform; 2],
        (rolling, side): (&Rolling, usize),
        (flanks, bodies): ([&Flanks; 2], [&Body; 2]),
        farther: f64,
    ) -> Option<Vec<Point>> {
        let (gear, mate) = (&self.gears[side], &self.gears[1 - side]);
        let shafts = shafts(frames)?;
        let Some([lo, hi]) = self.body_heights(frames, side) else {
            return Some(Vec::new());
        };
        let step = POINTS * self.normal_form().0;
        let to_mate = [1.0, -1.0][side];
        let d = frames[side]
            .inverse()
            .apply_dir(scale(shafts.apart, to_mate));
        let facing = d[1].atan2(d[0]);
        let apart = scale(shafts.apart, -to_mate * farther);
        let home = frames[1 - side].inverse();
        let middle = shafts.nearest[side].clamp(lo, hi);
        let heights = |k: i64| middle + k as f64 * step;
        let (below, above) = (((lo - middle) / step) as i64, ((hi - middle) / step) as i64);
        let mut kinds: Vec<[usize; 2]> = flanks[side].of.clone();
        kinds.sort_unstable();
        kinds.dedup();
        let coarse = bodies[1 - side].coarse();
        let (rate, repair) = (rolling.rate[side], [0.0, rolling.repair][side]);
        let mut out = Vec::new();
        for kinds in kinds {
            let of = kinds.map(|k| &flanks[side].kinds[k]);
            for z in (below..=above).map(heights) {
                let Some(tip) = tip_at(of, z) else {
                    continue;
                };
                let cos = (shafts.distance + farther - mate.radii().addendum) / tip;
                if cos >= 1.0 {
                    continue;
                }
                let round = cos.max(-1.0).acos();
                let half = gear.half_at(tip).max(0.0);
                let across = (half * tip / step).ceil().max(1.0) as i64;
                let turns = (round * tip / step).ceil() as i64;
                for k in -turns..=turns {
                    let angle = facing + k as f64 * step / tip;
                    let (sin, cos) = angle.sin_cos();
                    let there = frames[side].apply([tip * cos, tip * sin, z]);
                    let [x, y, h] = home.apply(add(there, apart));
                    let Some(slab) = bodies[1 - side].slab(h) else {
                        continue;
                    };
                    let r = x.hypot(y);
                    let at_mate = y.atan2(x) - mate.turn_at(h);
                    for j in -across..=across {
                        let on = half * j as f64 / across as f64;
                        let s = rate * (angle - on - gear.turn_at(z) - repair);

                        // (Most points have nothing beside them, wherever in the play the gears stand.)
                        let ends = [-rolling.half, rolling.half]
                            .map(|ahead| rolling.on(side, (s, at_mate), ahead).0 + 0.5);
                        let ends = [ends[0].min(ends[1]), ends[0].max(ends[1])]
                            .map(|x| (x * COARSE as f64).floor() as i64);
                        let part = |k: i64| coarse[slab][k.rem_euclid(COARSE as i64) as usize];
                        if (ends[0]..=ends[1]).all(|k| f64::from(part(k)) <= r + NEAR_MM) {
                            continue;
                        }
                        out.push(Point {
                            side,
                            kinds,
                            tip,
                            s,
                            slab,
                            r,
                            angle: at_mate,
                        });
                    }
                }
            }
        }
        Some(out)
    }

    /// Whether the finished tips pass while the first gear turns over `turn` (rad, about its own `+Z`; `None`: any angle),
    /// the shafts `farther` (mm) apart than they stand. `None`: the gears have no line on which they touch.
    pub(super) fn tips_across(
        &self,
        frames: &[Transform; 2],
        (flanks, bodies): ([&Flanks; 2], [&Body; 2]),
        turn: Option<[f64; 2]>,
        farther: f64,
    ) -> Option<Tips> {
        let sits = self.crossing(frames)?;
        let cos = self.normal_form().1.cos();
        let [line, _] = self.lines(frames, farther)?;
        // (What tips go in without being told, they push, too.)
        let free = |taken: f64| Tips::Free {
            early: if taken > 0.0 {
                (taken + NEAR_MM) / cos
            } else {
                0.0
            },
        };
        let teeth = self.gears.map(|g| f64::from(g.teeth.max(1)));
        let rolling = Rolling {
            pitch: line.pitch,
            rate: line.rate,
            repair: sits.repair,
            half: (0.5 * self.play_across(sits.distance + farther) * cos).max(1e-6),
            teeth,
        };
        let way = turn.map(|t| {
            let ends = t.map(|t| t * line.rate[0]);
            let more = 2.0 * rolling.half;
            [ends[0].min(ends[1]) - more, ends[0].max(ends[1]) + more]
        });
        let all_round = teeth[0] * teeth[1] / gcd(teeth[0] as i128, teeth[1] as i128) as f64;
        let points_of = |flanks: [&Flanks; 2]| -> Option<Vec<Point>> {
            let of = (flanks, bodies);
            let mut all = self.points(frames, (&rolling, 0), of, farther)?;
            all.extend(self.points(frames, (&rolling, 1), of, farther)?);
            Some(all)
        };
        // What the farthest teeth of both do not do, none does.
        // A single radial envelope has no tooth number with which
        // to find the pocket when only some teeth were cut.
        if bodies
            .iter()
            .all(|body| body.undercut.as_ref().is_none_or(|o| o.uniform()))
        {
            let alike = flanks.map(Flanks::farthest);
            let alike = [&alike[0], &alike[1]];
            let widest = bodies.map(Body::widest);
            let once = match way {
                Some([lo, hi]) if hi - lo < line.pitch => Stretch {
                    from: lo,
                    long: hi - lo,
                },
                _ => Stretch {
                    from: 0.0,
                    long: line.pitch,
                },
            };
            let of = (alike, [&widest[0], &widest[1]]);
            if let Ok(taken) = rolling.taken(of, &points_of(alike)?, once) {
                return Some(free(taken));
            }
        }
        // One pair of teeth after the other, equal ones once.
        let [from, to] = match way {
            Some([lo, hi]) if hi - lo < all_round * line.pitch => [lo, hi],
            _ => [0.0, all_round * line.pitch],
        };
        let steps = ((to - from) / line.pitch).ceil();
        if steps > MOST_STEPS {
            return Some(Tips::TooMany);
        }
        let points = points_of(flanks)?;
        // The numbers of the teeth of either gear that come to a point, where the first pair is there.
        let sign = line.rate.map(f64::signum);
        let mut near = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
        for point in &points {
            let (own, mate) = (point.side, 1 - point.side);
            let step = (point.s / line.pitch).floor();
            let tooth = rolling.on(own, (point.s, point.angle), 0.0).0.round();
            for (k, n) in [(own, 0.0), (mate, tooth)] {
                let n = n + step * sign[k];
                near[k] = [near[k][0].min(n), near[k][1].max(n)];
            }
        }
        let kinds = [0, 1].map(|k| bodies[k].kinds());
        let of = (flanks, bodies);
        let mut known: BTreeMap<(Vec<[usize; 3]>, u64), f64> = BTreeMap::new();
        let mut most: f64 = 0.0;
        for step in 0..steps as i64 {
            let way = Stretch {
                from: from + step as f64 * line.pitch,
                long: line.pitch.min(to - from - step as f64 * line.pitch),
            };
            let there = |k: usize| {
                let all = flanks[k].of.len() as i64;
                let first = -sign[k] * (way.from / line.pitch).floor();
                let ends = near[k].map(|n| (n + first) as i64);
                let numbers = (ends[0] - 2..=ends[1] + 2).take(all as usize);
                numbers.map(move |n| n.rem_euclid(all) as usize)
            };
            let teeth = [0, 1]
                .into_iter()
                .flat_map(|k| there(k).map(move |n| (k, n)));
            let teeth = teeth.map(|(k, n)| [flanks[k].of[n][0], flanks[k].of[n][1], kinds[k][n]]);
            let name = (teeth.collect(), way.long.to_bits());
            let taken = match known.get(&name) {
                Some(taken) => *taken,
                None => match rolling.taken(of, &points, way) {
                    Ok(taken) => *known.entry(name).or_insert(taken),
                    Err(phase) => {
                        let place = (phase as f64 + 0.5) / PHASES as f64 * line.pitch;
                        return Some(Tips::Blocked(rolling.stands(of, &points, way, place)));
                    }
                },
            };
            most = most.max(taken);
        }
        Some(free(most))
    }
}

impl Rolling {
    /// What stands in the way in a stretch that is blocked at `place` (mm on the line from its beginning): the tip that comes
    /// nearest to the ground of the mate.
    fn stands(
        &self,
        of: ([&Flanks; 2], [&Body; 2]),
        points: &[Point],
        way: Stretch,
        place: f64,
    ) -> Stands {
        let mut worst: Option<(f64, Stands)> = None;
        for point in points {
            let mut there = false;
            self.blocks(of, point, way, |_, _| there = true);
            if !there {
                continue;
            }
            let ground = of.1[1 - point.side].ground(point.slab);
            let deep = ground - point.r;
            if worst.as_ref().is_none_or(|w| deep > w.0) {
                let stands = Stands {
                    side: point.side,
                    tip: point.tip,
                    near: point.r,
                    ground,
                    turn: (way.from + place) / self.rate[0],
                };
                worst = Some((deep, stands));
            }
        }
        worst.map_or(
            Stands {
                side: 0,
                tip: 0.0,
                near: 0.0,
                ground: 0.0,
                turn: 0.0,
            },
            |w| w.1,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_tip_sample_stores_only_one_distance_from_the_axis() {
        // Four indices (side, two flanks, slab), four measures
        // (tip radius, travel, mate radius, angle).
        assert_eq!(
            size_of::<Point>(),
            4 * size_of::<usize>() + 4 * size_of::<f64>()
        );
    }
}
