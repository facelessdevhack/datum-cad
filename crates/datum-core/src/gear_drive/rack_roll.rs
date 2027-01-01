//! Whether the finished pinion and rack of a `rack_drive` pass each other beside the flanks that push: the tips of either
//! against the roots and the tips of the other.
//!
//! A rack is a wheel with the radius of its bend, a ring where the bend is hollow, and a very large wheel where it goes straight
//! on. So it rolls on its pinion as two gears do ([`crate::gear::roll`]), stretch by stretch of one bend. Each of its teeth (in
//! a ring each gap) is read where it stands along the path.

use super::parallel::{least_hundredths, rolls, Rolls, RUN_OUT_MM};
use super::racks::Finished;
use super::section::{between, edges, outline, Room};
use super::ON_GEAR_MM;
use crate::gear::roll::{Outline, Rolling, Side};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// The teeth of the wheel that a straight rack is: over 5 mm it is off a straight line by 0.0003 mm with module 1.
const STRAIGHT: usize = 100_000;
/// How many teeth before and behind a stretch are read with it.
const BESIDE: i64 = 3;

/// Teeth of a rack one after the other, from the first to the last one, that stand round one bend.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Bend {
    teeth: [i64; 2],
    /// How many teeth its whole circle would have.
    round: usize,
    hollow: bool,
}

/// A part of the way of the pinion on one bend.
struct Stretch {
    bend: usize,
    /// How far (mm) it has rolled at both ends of it, from the first tooth of the rack, and where that is on its lap.
    rolled: [f64; 2],
    lap: f64,
}

/// What the outlines of a pinion and its rack do beside the place where the flanks push.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Passing {
    /// They pass. The driven part may be ahead by up to `early` mm (along the pitch line) where tips touch before the flanks do;
    /// on bends by up to `bent` mm, where the flat flanks of the rack do so as well.
    Free { early: f64, bent: f64 },
    /// They do not, with the carriage somewhere between these arc lengths of the rack's path.
    Blocked { rolls: Rolls, at: [f64; 2] },
}

const LOST: &str = "the path of the rack cannot be worked out there";
const LONG: &str = "its way is too long";
const TIGHT: &str = "the rack bends as tightly as its pinion";

/// What is changed to see whether the teeth pass then (mm): the pinion farther off the rack, and more backlash.
#[derive(Clone, Copy, Default)]
struct Change {
    farther: f64,
    backlash: f64,
}

/// The most heights that are looked at one by one.
const MOST_HEIGHTS: usize = 32;

/// How a finished rack and its pinion pass each other over the `way` of the carriage (arc lengths of the rack's path), one part
/// pushing the other at either end of the play; and what helps where they do not. (How far what is driven lags where only an edge
/// pushes belongs to the next pair of teeth, which comes in from there: [`super::lag`].)
pub(super) fn passing(
    teeth: &Finished,
    way: [f64; 2],
) -> Result<(Passing, Vec<String>), &'static str> {
    let all = common(teeth);
    let whole = Rolled::over(teeth, way, all)?;
    let mut said = whole.passes()?;
    if matches!(said, Passing::Free { .. }) {
        return Ok((said, Vec::new()));
    }
    // What stands in the way at one height need not meet anything there: each height by itself.
    let [mut early, mut bent] = [0.0f64; 2];
    for heights in heights(teeth, all) {
        let part = Rolled::over(teeth, way, heights)?;
        said = part.passes()?;
        match said {
            Passing::Free {
                early: by,
                bent: on_bends,
            } => (early, bent) = (early.max(by), bent.max(on_bends)),
            Passing::Blocked { .. } => return Ok((said, part.helps())),
        }
    }
    Ok((Passing::Free { early, bent }, Vec::new()))
}

/// The stretches of the heights `[low, high]` across the rack on which both parts have the same flanks everywhere.
fn heights(teeth: &Finished, [low, high]: [f64; 2]) -> Vec<[f64; 2]> {
    let (from, up) = own_height(teeth);
    let rack = teeth.rack.iter().flatten().flatten();
    let pinion = teeth.pinion.kinds.iter().flatten();
    let ends = |z: &[f64; 2]| [z[0], z[1]];
    let mut stops: Vec<f64> = (rack.flat_map(|s| s.z.iter().flat_map(ends)))
        .chain(
            pinion
                .flat_map(|s| s.z.iter().flat_map(ends))
                .map(|z| from + up * z),
        )
        .filter(|z| low < *z && *z < high)
        .chain([low, high])
        .collect();
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|b, a| *b - *a < 4.0 * ON_GEAR_MM);
    // (Of too many some are left out: two heights at once have to pass then.)
    let every = stops.len().div_ceil(MOST_HEIGHTS);
    let last = stops.len() - 1;
    let mut kept: Vec<f64> = stops.iter().copied().step_by(every).collect();
    if !last.is_multiple_of(every) {
        kept.push(stops[last]);
    }
    kept.array_windows().copied().collect()
}

/// A finished pinion on its way along the finished rack.
struct Rolled<'f> {
    teeth: &'f Finished<'f>,
    /// Over which heights across the rack (mm, from the middle of its face).
    heights: [f64; 2],
    bends: Vec<Bend>,
    pinion: Outline,
    wheels: Vec<Outline>,
    stretches: Vec<Stretch>,
    way: [f64; 2],
    /// `±1`: whether the pinion turns about its own `+Z` as it goes along the path.
    ahead: f64,
    /// Where (rad) its first tooth stands from the direction to the rack, as it is drawn.
    turned: f64,
    /// How far (mm) the path has rolled the pinion at the first tooth of the rack, and from there to where it is drawn.
    first: f64,
    home: f64,
}

impl<'f> Rolled<'f> {
    fn over(
        teeth: &'f Finished<'f>,
        way: [f64; 2],
        heights: [f64; 2],
    ) -> Result<Self, &'static str> {
        let mesh = &teeth.mesh;
        let rolled = |s: f64| mesh.drive.rolled(s).ok_or(LOST);
        let first = rolled(mesh.drive.rack_s0)?;
        let (ahead, to_rack) = mesh.sense().ok_or(LOST)?;
        let bends = bends(teeth);
        let ends = [rolled(way[0])? - first, rolled(way[1])? - first];
        let mut out = Rolled {
            teeth,
            heights,
            pinion: pinion_outline(teeth, heights),
            wheels: Vec::new(),
            stretches: stretches(teeth, &bends, ends)?,
            bends,
            way,
            ahead,
            turned: -to_rack[1].atan2(to_rack[0]),
            first,
            home: rolled(mesh.home)? - first,
        };
        let tris = teeth.rack_faces();
        out.wheels = (out.bends.iter().enumerate())
            .map(
                |(k, bend)| match out.stretches.iter().any(|s| s.bend == k) {
                    true => out.rack_outline(bend, &tris),
                    false => Outline::some(bend.round, BTreeMap::new(), [0.0, 1.0], bend.hollow),
                },
            )
            .collect();
        Ok(out)
    }

    fn passes(&self) -> Result<Passing, &'static str> {
        let mut out = [0.0f64; 2];
        for stretch in &self.stretches {
            match self.rolls(stretch, Change::default())? {
                Rolls::Free { early } => {
                    let of = &mut out[usize::from(self.bends[stretch.bend].round < STRAIGHT)];
                    *of = of.max(early);
                }
                rolls => {
                    let s_at = |x| {
                        self.teeth
                            .mesh
                            .drive
                            .s_at(self.first + x, self.way[0], self.way[1])
                    };
                    let at = stretch.rolled.map(s_at);
                    return Ok(Passing::Blocked { rolls, at });
                }
            }
        }
        let [early, bent] = out;
        Ok(Passing::Free { early, bent })
    }

    /// What helps where the teeth do not pass each other, each tried.
    fn helps(&self) -> Vec<String> {
        let (drive, sits) = (self.teeth.mesh.drive, &self.teeth.mesh.sits);
        let half = 0.5 * drive.module;
        let pass = |change: Change| {
            let mut all = self.stretches.iter();
            all.all(|s| matches!(self.rolls(s, change), Ok(Rolls::Free { .. })))
        };
        let farther = least_hundredths(half - sits.offset, |farther| {
            pass(Change {
                farther,
                ..Change::default()
            })
        });
        let backlash = least_hundredths(half, |backlash| {
            pass(Change {
                backlash,
                ..Change::default()
            })
        });
        let farther = farther.map(|by| format!("the pinion {by:.2}mm farther from the rack"));
        let backlash = backlash.map(|by| {
            let all = drive.rack_backlash + drive.gear_backlash + by;
            format!("a `backlash` of {all:.2}mm, that of the rack and that of the pinion together")
        });
        farther.into_iter().chain(backlash).collect()
    }

    /// Whether the teeth of the rack follow each other (`1`) the way the wheel turns that is seen from the pinion's `+Z`.
    fn sense(&self, bend: &Bend) -> f64 {
        self.ahead * if bend.hollow { -1.0 } else { 1.0 }
    }

    /// The finished rack round one of its bends, seen as the pinion is: from its `+Z`. `tris`: its faces in the frame of the path.
    fn rack_outline(&self, bend: &Bend, tris: &[[[f64; 3]; 3]]) -> Outline {
        let (drive, laid) = (self.teeth.mesh.drive, &self.teeth.mesh.laid);
        let m = drive.module;
        let radius = 0.5 * m * bend.round as f64;
        let [low, high] = self.heights;
        let heights = [low + ON_GEAR_MM, high - ON_GEAR_MM];
        let up = if bend.hollow { -1.0 } else { 1.0 };
        let count = self.sense(bend);
        // The roots of the rack are not deeper than drawn.
        let floor = radius - up * 1.5 * m;
        let room = match bend.hollow {
            true => [0.0, floor],
            false => [floor, f64::INFINITY],
        };
        let pitch = TAU / bend.round as f64;
        let [first, last] = bend.teeth;
        // (Those of the stretch before what is beside it, where that goes round a whole circle.)
        let last = last + i64::from(bend.hollow);
        let beside = (1..=BESIDE).flat_map(|k| [first - k, last + k]);
        // No point of a cell is farther from its middle.
        let far = drive.pitch().hypot(2.0 * m).hypot(0.5 * drive.rack_width);
        let mut teeth: BTreeMap<usize, (Vec<Side>, f64)> = BTreeMap::new();
        for cell in (first..=last).chain(beside) {
            let index = (count as i64 * (cell - first)).rem_euclid(bend.round as i64) as usize;
            let Some(at) = laid.cell(cell, bend.hollow) else {
                continue;
            };
            if teeth.contains_key(&index) {
                continue;
            }
            let into = at.inverse();
            let mut sides = Vec::new();
            let mut tip = if bend.hollow { room[1] } else { room[0] };
            let is_near = |tri: &&[[f64; 3]; 3]| {
                (0..3).all(|x| {
                    let [a, b, c] = tri.map(|p| p[x] - at.trans[x]);
                    a.min(b).min(c) <= far && a.max(b).max(c) >= -far
                })
            };
            for tri in tris.iter().filter(is_near) {
                let corners = tri.map(|p| {
                    let [x, y, z] = into.apply(p);
                    let [out, along] = [radius + up * y, count * x];
                    [out, along, z, out, along]
                });
                for edge in edges(&between(corners, heights), room, bend.hollow) {
                    if let Some(side) = edge.side_of(0.0, pitch) {
                        sides.push(side);
                        tip = match bend.hollow {
                            true => tip.min(edge.tip),
                            false => tip.max(edge.tip),
                        };
                    }
                }
            }
            teeth.insert(index, (sides, tip));
        }
        Outline::some(bend.round, teeth, room, bend.hollow)
    }

    fn rolls(&self, stretch: &Stretch, change: Change) -> Result<Rolls, &'static str> {
        let (drive, sits) = (self.teeth.mesh.drive, &self.teeth.mesh.sits);
        let bend = &self.bends[stretch.bend];
        let [own, round] = [f64::from(drive.teeth), bend.round as f64];
        let (count, up) = match bend.hollow {
            true => (round - own, -1.0),
            false => (round + own, 1.0),
        };
        let nominal = 0.5 * drive.module * count;
        let offset = sits.offset + change.farther;
        if nominal + up * offset <= 2.0 * RUN_OUT_MM {
            return Err(TIGHT);
        }
        let turn = |x: f64| self.ahead * (x - self.home) / drive.pitch_radius();
        let ends = stretch.rolled.map(turn);
        let way = Some([ends[0].min(ends[1]), ends[0].max(ends[1])]);
        // The first tooth of the stretch, in a ring the gap before it, from where the pinion stands as it is drawn.
        let first = bend.teeth[0] as f64 - if bend.hollow { 0.5 } else { 0.0 };
        let first = first + (stretch.lap - self.home) / drive.pitch();
        let angle = [self.turned, self.sense(bend) * first * TAU / round];
        let lean = drive.pressure_angle.tan();
        let gears = [&self.pinion, &self.wheels[stretch.bend]];
        rolls(|farther| {
            let play = sits.backlash + change.backlash + 2.0 * (change.farther + farther) * lean;
            let distance = nominal + up * (offset + farther);
            let rolling = Rolling {
                gears,
                distance,
                angle,
                over: false,
            };
            (rolling, way, 0.5 * play.max(0.0) * count / distance)
        })
        .ok_or(LONG)
    }
}

/// The rack as the wheels that it is, bend by bend.
fn bends(teeth: &Finished) -> Vec<Bend> {
    let mut out: Vec<Bend> = Vec::new();
    let laid = &teeth.mesh.laid;
    for k in 0..laid.count() {
        let turned = laid.gap(k).inverse().compose(&laid.gap(k + 1));
        let by = turned.rot[1][0].atan2(turned.rot[0][0]);
        let round = (TAU / by.abs()).round().min(STRAIGHT as f64) as usize;
        let hollow = by > 0.0 && round < STRAIGHT;
        let k = k as i64;
        match out.last_mut() {
            Some(last)
                if (last.round, last.hollow) == (round, hollow)
                    && k - last.teeth[0] < round as i64 / 2 =>
            {
                last.teeth[1] = k
            }
            _ => out.push(Bend {
                teeth: [k; 2],
                round,
                hollow,
            }),
        }
    }
    out
}

/// The parts of the way on each of `bends`, the way as how far (mm) the pinion has rolled from the first tooth at both `ends`.
/// What is whole is there once for all laps that bring the same teeth of the pinion to it.
fn stretches(
    teeth: &Finished,
    bends: &[Bend],
    ends: [f64; 2],
) -> Result<Vec<Stretch>, &'static str> {
    const MOST_LAPS: f64 = 1e5;
    let drive = teeth.mesh.drive;
    let round = (drive.frames.0.is_closed()).then(|| drive.locus.0.length());
    let laps = match round {
        None => 0..=0,
        Some(lap) => {
            let count = ends.map(|x| (x / lap).floor());
            let laps = count[1] - count[0];
            if !laps.is_finite() || laps > MOST_LAPS {
                return Err(LONG);
            }
            count[0] as i64 - 1..=count[1] as i64
        }
    };
    let last = teeth.mesh.laid.count() as i64 - 1;
    let around = round.map_or(0, |lap| (lap / drive.pitch()).round() as i64);
    let mut out = Vec::new();
    let mut whole = BTreeSet::new();
    for lap in laps {
        let brings = (lap * around).rem_euclid(i64::from(drive.teeth.max(1)));
        let lap = lap as f64 * round.unwrap_or(0.0);
        for (k, bend) in bends.iter().enumerate() {
            let [a, b] = bend.teeth;
            // (Past the ends of a rack that has some, too.)
            let own = [
                match a == 0 && round.is_none() {
                    true => f64::NEG_INFINITY,
                    false => (a as f64 - 0.5) * drive.pitch() + lap,
                },
                match b == last && round.is_none() {
                    true => f64::INFINITY,
                    false => (b as f64 + 0.5) * drive.pitch() + lap,
                },
            ];
            let rolled = [own[0].max(ends[0]), own[1].min(ends[1])];
            if rolled[1] < rolled[0] || whole.contains(&(k, brings)) {
                continue;
            }
            if rolled == own {
                whole.insert((k, brings));
            }
            out.push(Stretch {
                bend: k,
                rolled,
                lap,
            });
        }
    }
    Ok(out)
}

/// Where across the rack (mm, from the middle of its face) the pinion's own `z = 0` stands, and which way its `+Z` looks there.
fn own_height(teeth: &Finished) -> (f64, f64) {
    let own = teeth.mesh.drive.tooth_plane().inverse();
    let own = own.compose(&teeth.mesh.local);
    (own.trans[2], own.z_axis()[2].signum())
}

/// The heights across the rack at which the faces of both reach over each other, as they are drawn.
fn common(teeth: &Finished) -> [f64; 2] {
    let drive = teeth.mesh.drive;
    let (from, up) = own_height(teeth);
    let half = 0.5 * drive.rack_width;
    let ends = [from, from + up * drive.gear_width];
    [
        ends[0].min(ends[1]).max(-half),
        ends[0].max(ends[1]).min(half),
    ]
}

fn pinion_outline(teeth: &Finished, heights: [f64; 2]) -> Outline {
    let drive = teeth.mesh.drive;
    let (from, up) = own_height(teeth);
    let own = heights.map(|z| up * (z - from));
    let axis = drive.pitch_radius() + teeth.mesh.sits.offset;
    // (As for gears: what stands out of the mate farther than a module is not looked for.)
    let room = Room {
        heights: [own[0].min(own[1]), own[0].max(own[1])],
        radii: [(axis - 2.0 * drive.module).max(0.0), f64::INFINITY],
    };
    let (mesh, at) = &teeth.cog;
    outline(&teeth.mesh.gear, mesh, at, &room)
}

#[cfg(test)]
mod tests;
