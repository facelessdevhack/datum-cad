//! Whether the finished teeth of a rack and its pinion hold each other over the whole way of the carriage.
//!
//! Every flank of the rack is a plane ([`crate::path_frame::rack_layout`]): it is read in the frame of the tooth gap that it
//! was cut with, over its height above the pitch line and across the rack (`(y, z)` of that frame, mm). Where the pinion
//! stands at one place of its way, the involute of a tooth touches such a plane at one point of each height, wherever the
//! plane stands. So a bend asks the same question as a straight rack.

use super::seat::{RackSeat, RackTies};
use super::{frame_transform, DriveGeometry, RackDrive};
use crate::assembly::{AssemblyGraph, Transform};
use crate::collide::{add, cross, dot, scale, sub};
use crate::gear_drive::flanks::{
    columns, follows, joined, strips, Column, Flank, Flanks, Piece, Strip,
};
use crate::gear_drive::lag::{least_lag, MOST_LAG};
use crate::gear_drive::parallel::RUN_OUT_MM;
use crate::gear_drive::{Gear, ON_GEAR_MM};
use crate::geom::TriMesh;
use crate::ir::Design;
use crate::path_frame::{rack_layout, RackSpec};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// Into how many pieces the way over one tooth pitch is cut, and how often one is halved where the teeth change in it.
const PIECES: f64 = 32.0;
const HALVINGS: u32 = 10;
/// The most pieces of a way.
const MOST_PIECES: f64 = 1e6;

const LOST: &str = "the path of the rack cannot be worked out there";

/// One side of a tooth of the rack: the frame of the gap beside it, `side` = `±1`: on which side of that gap, and which
/// way of the path it looks.
#[derive(Clone, Copy, Debug)]
struct Face {
    gap: Transform,
    side: f64,
}

/// A rack as it is laid out: its teeth with the side that looks back along the path and the one that looks ahead.
#[derive(Clone, Debug)]
pub(crate) struct Laid {
    faces: Vec<[Face; 2]>,
    /// The frame in the middle of each tooth, on the pitch line as those of the gaps are.
    middles: Vec<Transform>,
    /// Whether the last tooth stands before the first one, all round a loop.
    closed: bool,
    /// The arc lengths of the middles of the teeth.
    stations: Vec<f64>,
    /// Half of the width of a gap at the pitch line, and how much wider it gets on each side per mm of height.
    half_gap: f64,
    lean: f64,
    /// Of the roots and of the tips where the rack goes straight on.
    height: [f64; 2],
    /// How high the tip of each flank stands in the frame of its gap: the tips lie along the path, so round a hollow bend they
    /// are a little higher there.
    tips: Vec<[f64; 2]>,
    width: f64,
}

/// The flanks of the finished rack, tooth by tooth as [`Laid`]: strips in height over the pitch line and across the rack.
pub(crate) type RackFlanks = Vec<[Flank; 2]>;

impl Laid {
    pub(crate) fn of(drive: &RackDrive) -> Option<Laid> {
        let m = drive.module;
        let rail = &drive.frames.0;
        // (To the last tooth: a little past it, that it is not lost.)
        let mut last = drive.rack_s1 + 0.25 * drive.pitch();
        if !rail.is_closed() {
            last = last.min(rail.length());
        } else {
            last = last.min(drive.rack_s0 + rail.length());
        }
        let spec = RackSpec {
            module: m,
            pressure_angle: drive.pressure_angle,
            width: drive.rack_width,
            pitch_point: drive.pitch_point,
            pitch_z: drive.pitch_z,
            dir: drive.dir,
            s0: drive.rack_s0,
            s1: last,
            backing: 0.0,
            backlash: drive.rack_backlash,
        };
        let laid = rack_layout(rail, &spec).ok()?;
        let face = |k: usize, side| {
            let gap = frame_transform(laid.gaps.get(k)?);
            Some(Face { gap, side })
        };
        let faces = (0..laid.teeth.len()).map(|k| Some([face(k, 1.0)?, face(k + 1, -1.0)?]));
        let plane = drive.tooth_plane();
        let middle = |s: &f64| Some(drive.frames.frame(*s)?.compose(&plane));
        let round = drive.pitch() * laid.teeth.len() as f64;
        let mut out = Laid {
            faces: faces.collect::<Option<_>>()?,
            tips: Vec::new(),
            middles: laid.teeth.iter().map(middle).collect::<Option<_>>()?,
            closed: rail.is_closed()
                && (drive.locus.0.length() - round).abs() < 0.5 * drive.pitch(),
            stations: laid.teeth,
            half_gap: crate::gear::smooth::rack_half_gap(m, drive.rack_backlash),
            lean: drive.pressure_angle.tan(),
            height: [-crate::gear::smooth::rack_depth(m, drive.pressure_angle), m],
            width: drive.rack_width,
        };
        let stations = laid.gap_stations.array_windows::<2>();
        out.tips = (out.faces.iter().zip(stations))
            .map(|(faces, at)| Some([0, 1].map(|k| out.tip_of(drive, &faces[k], at[k]))))
            .map(|tips| tips.and_then(|[a, b]| Some([a?, b?])))
            .collect::<Option<_>>()?;
        Some(out)
    }

    /// How high (mm) over the pitch line of its gap, which stands at the arc length `s`, a flank meets the band that the tips
    /// lie on.
    fn tip_of(&self, drive: &RackDrive, face: &Face, mut s: f64) -> Option<f64> {
        const STEPS: usize = 16;
        let plane = drive.tooth_plane();
        let mut height = self.height[1];
        for _ in 0..STEPS {
            let along = face.side * (self.half_gap + height * self.lean);
            let point = face.gap.apply([along, height, 0.0]);
            // In the section of the band that it lies in.
            let own = drive
                .frames
                .frame(s)?
                .compose(&plane)
                .inverse()
                .apply(point);
            s += own[0];
            height += self.height[1] - own[1];
        }
        let more = self.more();
        Some(height.clamp(self.height[1] - more, self.height[1] + more))
    }

    /// How far (mm) past its tip and its root a flank is looked for.
    fn more(&self) -> f64 {
        0.25 * (self.height[1] - self.height[0])
    }

    /// The line that a flank on the side `+1` of its gap lies on, some way past its tip and its root.
    fn drawn(&self) -> [[f64; 2]; 2] {
        let more = self.more();
        let at = |v: f64| [self.half_gap + v * self.lean, v];
        [at(self.height[1] + more), at(self.height[0] - more)]
    }

    /// How many teeth it has.
    pub(crate) fn count(&self) -> usize {
        self.faces.len()
    }

    /// The frame of the gap before the tooth `k`; behind the last one there is one more.
    pub(crate) fn gap(&self, k: usize) -> Transform {
        match self.faces.get(k) {
            Some(tooth) => tooth[0].gap,
            None => self.faces[self.faces.len() - 1][1].gap,
        }
    }

    /// The frame of the tooth `k`, or of the `gap` before it, all round a loop also past its ends. `None`: there is none.
    pub(crate) fn cell(&self, k: i64, gap: bool) -> Option<Transform> {
        let count = self.faces.len() as i64;
        let k = match self.closed {
            true => k.rem_euclid(count),
            false => k,
        };
        let k = usize::try_from(k).ok()?;
        match gap {
            true => (k <= self.faces.len()).then(|| self.gap(k)),
            false => self.middles.get(k).copied(),
        }
    }

    pub(crate) fn whole(&self) -> RackFlanks {
        let half = 0.5 * self.width;
        let strip = |tip: f64| {
            vec![Strip {
                r: [self.height[0], tip],
                z: vec![[-half, half]],
            }]
        };
        self.tips.iter().map(|tips| tips.map(strip)).collect()
    }

    /// Read off the finished parts' `meshes`, in which the coordinates of the rack's path are at `at`.
    pub(crate) fn finished(&self, meshes: &[&TriMesh], at: &Transform) -> RackFlanks {
        let own = at.inverse();
        let drawn = self.drawn();
        // No point of a flank is farther from the middle of its gap; the gaps by the cells of that size they lie in.
        let high = drawn[0][1].abs().max(drawn[1][1].abs());
        let far = drawn[0][0].hypot(high).hypot(0.5 * self.width) + ON_GEAR_MM;
        let cell = |p: [f64; 3]| p.map(|x| (x / far).floor() as i64);
        let mut near: BTreeMap<[i64; 3], Vec<(usize, usize)>> = BTreeMap::new();
        for (tooth, faces) in self.faces.iter().enumerate() {
            for (k, face) in faces.iter().enumerate() {
                near.entry(cell(face.gap.trans))
                    .or_default()
                    .push((tooth, k));
            }
        }
        let mut pieces: Vec<[Vec<Piece>; 2]> = vec![Default::default(); self.faces.len()];
        for mesh in meshes {
            let points: Vec<[f64; 3]> = mesh.positions.iter().map(|p| own.apply(*p)).collect();
            for tri in &mesh.tris {
                let [a, b, c] = tri.map(|i| points[i as usize]);
                let normal = cross(sub(b, a), sub(c, a));
                if dot(normal, normal) == 0.0 {
                    continue;
                }
                let at = cell(a);
                let around =
                    (0..27).map(|k| [at[0] + k / 9 - 1, at[1] + k / 3 % 3 - 1, at[2] + k % 3 - 1]);
                for &(tooth, k) in around.filter_map(|c| near.get(&c)).flatten() {
                    let face = &self.faces[tooth][k];
                    let gap = face.gap.inverse();
                    let out = gap.apply_dir(normal);
                    if self.lean * out[1] - face.side * out[0] <= 0.0 {
                        continue;
                    }
                    let corners = [a, b, c].map(|p| gap.apply(p));
                    let off = |[x, y, _]: [f64; 3]| {
                        (face.side * x - self.half_gap - y * self.lean).abs() / self.lean.hypot(1.0)
                    };
                    if corners.iter().all(|p| {
                        p[1] >= drawn[1][1] - ON_GEAR_MM && p[1] <= drawn[0][1] + ON_GEAR_MM
                    }) && follows(corners, crate::gear_drive::meshing::DEFLECTION_MM, off)
                    {
                        pieces[tooth][k].push(corners.map(|[_, y, z]| [y, z]));
                    }
                }
            }
        }
        let wide = [-0.5 * self.width, 0.5 * self.width];
        let read = |(of, tips): (&[Vec<Piece>; 2], &[f64; 2])| {
            [0, 1].map(|k| strips(&of[k], [[self.height[0], tips[k]], wide]))
        };
        pieces.iter().zip(&self.tips).map(read).collect()
    }
}

/// The width (mm) of the widest flank of a finished rack.
fn width_of(rack: &RackFlanks) -> f64 {
    let strips = rack.iter().flatten().flatten();
    let width = |s: &Strip| s.z.iter().map(|z| z[1] - z[0]).sum::<f64>();
    strips.map(width).fold(0.0, f64::max)
}

/// A place where the carriage's pinion lets go of the rack.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Loose {
    /// How many pairs of teeth touch on average, on the side that has fewer.
    pub(crate) ratio: f64,
    /// The arc lengths of the rack's path between which too little touches.
    pub(crate) from: f64,
    pub(crate) to: f64,
    /// The longest stretch that reaches into the way, as the pinion rolls on it (mm).
    pub(crate) longest: f64,
    /// As [`Held::Whole`] has it.
    pub(crate) uneven: f64,
    /// The width (mm) that the touching teeth have to share.
    pub(crate) least: f64,
    /// The flanks that would touch in the middle of it and are not there.
    pub(crate) short: Vec<Short>,
}

/// A flank that is not there where it would be touched.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Short {
    /// Of the rack's tooth at that arc length, so high over the pitch line.
    Rack { station: f64, height: f64 },
    /// Of the pinion's tooth at that angle (rad, from the `+X` that the gear was drawn on), at that radius.
    Pinion { angle: f64, radius: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Held {
    /// Over the whole way, with so many pairs of teeth on average. Where no flanks touch the edge of a tooth pushes on, and
    /// what is driven lags by up to `lag` mm (along the pitch line). A rack that is bent turns the pinion unevenly by itself,
    /// by no more than about `uneven` mm (up to twice as much as it is).
    Whole {
        ratio: f64,
        lag: f64,
        uneven: f64,
    },
    Loose(Loose),
    /// Something of the way cannot be worked out.
    Unknown(&'static str),
}

/// A pinion on its way along a rack.
pub(crate) struct Mesh<'a> {
    pub(crate) drive: &'a RackDrive,
    pub(crate) laid: Laid,
    pub(crate) gear: Gear,
    /// The frame of the gear, as it is drawn, in the path's frame at `home`.
    pub(crate) local: Transform,
    pub(crate) home: f64,
    pub(crate) sits: DriveGeometry,
}

/// How [`Mesh::held`] is asked.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ask {
    /// How far (mm) the axis of the pinion gets nearer to the rack and farther off than it is drawn.
    pub(crate) aside: f64,
    /// Which part of the width that teeth are asked for has to touch.
    pub(crate) part: f64,
    /// How far past the ends of the way (mm along the pitch line) a stretch without contact is followed that reaches into it.
    pub(crate) beyond: f64,
    /// The most (modules) that what is driven may lag where no flanks touch.
    pub(crate) lag: f64,
}

/// As a sweep has it: the axis as a pivot beside the axis of its gear takes it.
pub(crate) const AS_DRAWN: Ask = Ask {
    aside: RUN_OUT_MM,
    part: 1.0,
    beyond: 0.0,
    lag: MOST_LAG,
};

/// One place on the way: the frame that the drawn gear is carried to (it does not turn), and how far (rad) the pinion has
/// then turned about its own `+Z`.
struct Place {
    /// The arc length of the rack's path.
    s: f64,
    gear: Transform,
    turned: f64,
    /// The direction from the pinion to the rack, and the one that the pinion goes, in the gear's frame.
    to_rack: [f64; 3],
    ahead: [f64; 3],
    /// From the rack's first tooth (mm of rolling).
    rolled: f64,
}

/// A pair of flanks that touches at one place, over the heights `z` of the pinion.
#[derive(Clone, Debug)]
struct Touch {
    /// The rack's tooth on its lap, the pinion's, and of both the column and which of its stretches.
    pair: (i64, i64, [usize; 4]),
    z: Vec<[f64; 2]>,
    /// How far (mm along the pitch line) the pinion has to turn on from where the rolling has it till these two meet: on a bend
    /// the flat flanks of the rack do not stand where an even turn asks for them.
    off: f64,
}

/// The flanks of a pinion and of a rack by their widths.
struct Read {
    /// As [`Flanks`].
    pinion: Vec<Vec<Column>>,
    of: Vec<[usize; 2]>,
    rack: Vec<[Vec<Column>; 2]>,
}

impl Read {
    fn of(pinion: &Flanks, rack: &RackFlanks) -> Read {
        Read {
            pinion: pinion.kinds.iter().map(columns).collect(),
            of: pinion.of.clone(),
            rack: (rack.iter()).map(|t| t.each_ref().map(columns)).collect(),
        }
    }
}

/// How far the edges of teeth push on where no flanks touch.
#[derive(Clone, Copy)]
struct Edges<'a> {
    /// What is driven is behind by up to so many mm (along the pitch line).
    lag: f64,
    /// An edge pushes on only up to the next pair of teeth.
    flanked: &'a BTreeMap<i64, Flanked>,
}

/// Where the flanks of a tooth of the rack (on its lap) touch: from which place of the way (arc length) to which one, and at
/// which heights of the pinion.
#[derive(Clone, Debug)]
struct Flanked {
    from: f64,
    to: f64,
    z: Vec<[f64; 2]>,
}

/// One height of the pinion, where the line of a flank of the rack would touch the involute `t` mm from the base circle
/// `base` (mm), `h` over the pitch line (mm). `rises`: of the height, per mm that the point of contact goes along the flank
/// away from the pinion's axis; `pitch`: the pinion's pitch radius.
struct Across {
    t: f64,
    h: f64,
    rises: f64,
    base: f64,
    pitch: f64,
}

/// What the edges at the ends of two flanks do that do not touch.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Edge {
    /// One pushes, with the driven part no more behind than it may be.
    Pushes,
    Free,
    /// That of a tip is past the tip of the mate: one would come end on the other.
    EndOn,
}

impl Across {
    /// `unrolled`: what is there of the pinion's flank (from the base circle), `heights`: of the rack's (over the pitch line);
    /// `tips`: how far both reach where they reach farthest.
    ///
    /// Each end of either flank is asked, not only the one that the line of contact is past: below the base circle no
    /// involute goes on, and there the rack's tip touches the flank beside it.
    fn edges(&self, unrolled: [f64; 2], heights: [f64; 2], tips: [f64; 2], lag: f64) -> Edge {
        const ON_EDGE_MM: f64 = 1e-9;
        let on = |x: f64, [lo, hi]: [f64; 2]| lo - ON_EDGE_MM <= x && x <= hi + ON_EDGE_MM;
        // How far the pinion turns until its own edge is on the line of the rack's flank, and how high it is there.
        let own = unrolled.map(|u| {
            let part = self.t / u.hypot(self.base);
            let turned = part.asin() - u.atan2(self.base);
            let out = self.base * (turned.cos() - 1.0) - u * turned.sin();
            let behind = turned - (self.t - u) / self.base;
            let at = self.h + out * self.rises;
            let met = u == unrolled[1] && self.t > tips[0] && at > tips[1];
            (part.abs() < 1.0).then(|| (behind, on(at, heights), met))
        });
        // The same until its flank is on the edge of the rack's tooth, and where on it.
        let mate = heights.map(|h| {
            let out = self.base + (h - self.h) / self.rises;
            let there = self.t * self.t + out * out - self.base * self.base;
            let there = (there >= 0.0).then(|| there.sqrt())?;
            let behind = self.t.atan2(out) - (self.t - there) / self.base - there.atan2(self.base);
            let met = h == heights[1] && self.h > tips[1] && there > tips[0];
            Some((behind, on(there, unrolled), met))
        });
        let mut out = Edge::Free;
        for (behind, there, met) in own.into_iter().chain(mate).flatten() {
            match behind * self.pitch <= lag {
                true if there => return Edge::Pushes,
                true if met => out = Edge::EndOn,
                _ => {}
            }
        }
        out
    }
}

/// Which `t` of `lo..hi` give `a + b t` between the two `ends`.
fn within([a, b]: [f64; 2], ends: [f64; 2], [lo, hi]: [f64; 2]) -> [f64; 2] {
    if b.abs() < 1e-12 {
        let there = ends[0] <= a && a <= ends[1];
        return if there { [lo, hi] } else { [lo, lo] };
    }
    let [p, q] = ends.map(|e| (e - a) / b);
    [lo.max(p.min(q)), hi.min(p.max(q))]
}

impl Mesh<'_> {
    /// `±1`: whether the pinion turns about its own `+Z` as it goes along the path, and the direction from it to the rack in
    /// its own frame.
    pub(crate) fn sense(&self) -> Option<(f64, [f64; 3])> {
        let d = self.drive;
        let frame = d.frames.frame(self.home)?;
        let away = frame.apply_dir([d.dir.0, d.dir.1, 0.0]);
        let gear = frame.compose(&self.local);
        let ahead = dot(cross(gear.z_axis(), away), frame.z_axis()).signum();
        Some((ahead, gear.inverse().apply_dir(scale(away, -1.0))))
    }

    fn place(&self, s: f64, farther: f64) -> Option<Place> {
        let d = self.drive;
        let frame = d.frames.frame(s)?;
        let away = frame.apply_dir([d.dir.0, d.dir.1, 0.0]);
        let mut gear = frame.compose(&self.local);
        gear.trans = add(gear.trans, scale(away, farther));
        let ahead = dot(cross(gear.z_axis(), away), frame.z_axis()).signum();
        let rolled = d.rolled(s)?;
        Some(Place {
            s,
            to_rack: gear.inverse().apply_dir(scale(away, -1.0)),
            ahead: gear.inverse().apply_dir(frame.z_axis()),
            turned: ahead * (rolled - d.rolled(self.home)?) / d.pitch_radius(),
            rolled: rolled - d.rolled(d.rack_s0)?,
            gear,
        })
    }

    /// The teeth of the rack that may touch the pinion at `at`: laps of a closed path, and the tooth on it.
    fn near(&self, at: &Place) -> Vec<(i64, usize)> {
        let d = self.drive;
        let (sin, cos) = d.pressure_angle.sin_cos();
        // As far as the line of contact can lie on the rack's teeth, and a tooth more.
        let reach = 2.0 * d.module / (sin * cos) + 1.5 * d.pitch();
        let laps = match d.frames.0.is_closed() {
            false => 0..=0,
            true => {
                let lap = d.locus.0.length();
                let ends = [at.rolled - reach, at.rolled + reach].map(|x| (x / lap).floor() as i64);
                ends[0] - 1..=ends[1]
            }
        };
        let count = self.laid.faces.len() as i64;
        let mut out = Vec::new();
        for lap in laps {
            let own = at.rolled - lap as f64 * d.locus.0.length() * f64::from(lap != 0);
            let first = ((own - reach) / d.pitch()).ceil().max(0.0) as i64;
            let last = (((own + reach) / d.pitch()).floor() as i64).min(count - 1);
            out.extend((first..=last).map(|k| (lap, k as usize)));
        }
        out
    }

    /// Where the pinion's teeth touch the side `side` of the rack's teeth, or push on with an `edge`. `seen` is told of each
    /// pair, whether it touches or not: the pinion's tooth, the radius on it and the height on the rack's in the middle of
    /// the pinion's width.
    fn touches(
        &self,
        at: &Place,
        side: usize,
        read: &Read,
        edges: Option<Edges>,
        mut seen: impl FnMut(usize, usize, [f64; 2]),
    ) -> Vec<Touch> {
        let base = self.gear.radii().base;
        let tooth_angle = TAU / f64::from(self.gear.teeth);
        let into = at.gear.inverse();
        let mut out = Vec::new();
        for (lap, k) in self.near(at) {
            let Face { gap, side: way } = &self.laid.faces[k][side];
            let own = into.compose(gap);
            // The plane of the flank: a point of it, and the normal that looks out of the tooth.
            let point = own.apply([way * self.laid.half_gap, 0.0, 0.0]);
            let normal = own.apply_dir([-way, self.laid.lean, 0.0]);
            let flat = normal[0].hypot(normal[1]);
            let normal = normal.map(|x| x / flat);
            // At the height z of the gear its line lies `line[0] + line[1] z` from the axis along that normal.
            let line = [dot(normal, point), -normal[2]];
            // The flank of the pinion that looks against it leaves the base circle on the rack's side.
            let turn = [-normal[1], normal[0]];
            let ccw = turn[0] * at.to_rack[0] + turn[1] * at.to_rack[1] > 0.0;
            let sign = if ccw { 1.0 } else { -1.0 };
            let foot = turn.map(|x| x * sign * base);
            // How far it is unrolled there (mm): `t[0] + t[1] z`.
            let t = line.map(|x| -x);
            let middle = 0.5 * self.gear.width;
            let ahead = sign * (normal[1].atan2(normal[0]) - at.turned)
                + 0.5 * PI
                + (t[0] + t[1] * middle) / base
                - self.gear.half_at_base()
                - 0.5 * self.sits.backlash / self.drive.pitch_radius();
            let count = (ahead / tooth_angle).round();
            // (A tooth that comes a quarter of a pitch later than the rack asks for does not hold it.)
            if (ahead - count * tooth_angle).abs() > 0.25 * tooth_angle {
                continue;
            }
            let tooth = sign as i64 * count as i64;
            let of = tooth.rem_euclid(i64::from(self.gear.teeth)) as usize;
            // The point of contact at the height z, in the frame of the gap: straight on with z.
            let at_height = |z: f64| {
                let on = t[0] + t[1] * z;
                let p = [foot[0] - on * normal[0], foot[1] - on * normal[1], z];
                own.inverse().apply(p)
            };
            let [low, up] = [at_height(0.0), at_height(1.0)];
            let go = |x: usize| [low[x], up[x] - low[x]];
            let (height, across) = (go(1), go(2));
            seen(
                k,
                of,
                [
                    base.hypot((t[0] + t[1] * middle).max(0.0)),
                    height[0] + height[1] * middle,
                ],
            );
            let Some(flank) = (read.of.get(of)).map(|of| &read.pinion[of[usize::from(!ccw)]])
            else {
                continue;
            };
            let off = (ahead - count * tooth_angle) * self.drive.pitch_radius();
            let tooth_on = lap * self.laid.faces.len() as i64 + k as i64;
            // Past the end of the pinion's flank it is where the pinion goes on that way; then the next tooth takes over.
            let goes_on = dot(normal, at.ahead).signum() as i64;
            let up = own
                .inverse()
                .apply_dir([sign * turn[0], sign * turn[1], 0.0])[1];
            let tip = |of: &[Column]| {
                let ends = of.iter().flat_map(|c| &c.r).map(|r| r[1]);
                ends.fold(f64::NEG_INFINITY, f64::max)
            };
            let own_tip = tip(flank);
            let tips = [
                (own_tip * own_tip - base * base).max(0.0).sqrt(),
                tip(&read.rack[k][side]),
            ];
            let across_at = |z: f64| Across {
                t: t[0] + t[1] * z,
                h: height[0] + height[1] * z,
                rises: up,
                base,
                pitch: self.drive.pitch_radius(),
            };
            for (i, a) in flank.iter().enumerate() {
                for (j, b) in read.rack[k][side].iter().enumerate() {
                    let wide = within(across, b.z, a.z);
                    if wide[1] <= wide[0] {
                        continue;
                    }
                    for (n, r) in a.r.iter().enumerate() {
                        let unrolled = r.map(|r| (r * r - base * base).max(0.0).sqrt());
                        if unrolled[1] <= 0.0 {
                            continue;
                        }
                        for (m, heights) in b.r.iter().enumerate() {
                            let there = within(height, *heights, within(t, unrolled, wide));
                            let mut z = Vec::new();
                            if there[1] > there[0] {
                                z.push(there);
                            }
                            if let Some(Edges { lag, flanked }) = edges {
                                let of = |z: f64| across_at(z).edges(unrolled, *heights, tips, lag);
                                let Some(pushes) = pushing(there, wide, of) else {
                                    return Vec::new();
                                };
                                for on in pushes {
                                    let middle = across_at(0.5 * (on[0] + on[1]));
                                    let past = middle.t > unrolled[1] || middle.h < heights[0];
                                    let way = if past { goes_on } else { -goes_on };
                                    let next = flanked.get(&(tooth_on + way));
                                    // (One that has touched before does not take over any more.)
                                    let next = next.filter(|n| match way > 0 {
                                        true => at.s <= n.to,
                                        false => n.from <= at.s,
                                    });
                                    let beside = next.into_iter().flat_map(|n| &n.z);
                                    let both = beside.map(|b| [on[0].max(b[0]), on[1].min(b[1])]);
                                    z.extend(both.filter(|z| z[1] > z[0]));
                                }
                            }
                            if !z.is_empty() {
                                let pair = (tooth_on, tooth, [i, j, n, m]);
                                let (z, off) = (joined(z), off);
                                out.push(Touch { pair, z, off });
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// The arc length at which the pinion has rolled `by` mm farther than at `s`.
    pub(crate) fn rolled_on(&self, s: f64, by: f64) -> Option<f64> {
        const DOUBLED: u32 = 16;
        if by == 0.0 {
            return Some(s);
        }
        let target = self.drive.rolled(s)? + by;
        let far = (0..DOUBLED).map(|k| s + by * f64::from(1u32 << k));
        let mut past = far.filter(|s| {
            let there = self.drive.rolled(*s);
            there.is_some_and(|there| (there - target) * by >= 0.0)
        });
        let far = past.next()?;
        Some(self.drive.s_at(target, s.min(far), s.max(far)))
    }

    /// Whether the teeth hold each other while the pinion goes from `way[0]` to `way[1]` (arc lengths of the rack's path),
    /// with its axis as far from the rack as it is drawn and as `ask` has it, and wherever it slides from `slid[0]` to `slid[1]`
    /// mm along its own `+Z`. The flanks on both sides are asked: which part pushes the other is not known.
    /// Where none touch, the edge of a tooth may push on with little lag.
    pub(crate) fn held(
        &self,
        way: [f64; 2],
        (pinion, slid): (&Flanks, [f64; 2]),
        rack: &RackFlanks,
        ask: Ask,
    ) -> Held {
        let m = self.drive.module;
        let least = m.min(pinion.width()).min(width_of(rack));
        let least = ask.part * (least - ON_GEAR_MM).max(0.5 * least).max(1e-6);
        let lasting = pinion.lasting(slid);
        let pinion = if slid == [0.0; 2] { pinion } else { &lasting };
        let ends = [(way[0], -ask.beyond), (way[1], ask.beyond)];
        let [Some(from), Some(to)] = ends.map(|(s, by)| self.rolled_on(s, by)) else {
            return Held::Unknown(LOST);
        };
        let pieces = ((to - from) / self.drive.pitch() * PIECES).ceil().max(1.0);
        if pieces > MOST_PIECES {
            return Held::Unknown("its way is too long");
        }
        let count = pieces as usize;
        let at = |k: usize| from + (to - from) * (k as f64 / count as f64);
        let read = Read::of(pinion, rack);
        let mut loose: Vec<[f64; 2]> = Vec::new();
        let (mut lag, mut uneven): (f64, f64) = (0.0, 0.0);
        let mut ratio = f64::INFINITY;
        for farther in [0.0, -ask.aside, ask.aside] {
            for side in [0, 1] {
                let touch = |s: f64| {
                    let place = self.place(s, farther)?;
                    Some(self.touches(&place, side, &read, None, |_, _, _| {}))
                };
                let mut gaps: Vec<[f64; 2]> = Vec::new();
                let mut pairs = 0.0;
                let mut first = [f64::INFINITY, f64::NEG_INFINITY];
                let Some(mut before) = touch(from) else {
                    return Held::Unknown(LOST);
                };
                let teeth = |t: &[Touch]| {
                    let mut teeth: Vec<i64> = t.iter().map(|t| t.pair.0).collect();
                    teeth.dedup();
                    teeth.len() as f64
                };
                for k in 0..count {
                    let Some(next) = touch(at(k + 1)) else {
                        return Held::Unknown(LOST);
                    };
                    pairs += 0.5 * (teeth(&before) + teeth(&next));
                    // (The pair that meets first turns the pinion. One of them may let go between the two places.)
                    let both = before.iter().filter_map(|t| {
                        let there = next.iter().find(|n| n.pair == t.pair)?;
                        Some(t.off.max(there.off))
                    });
                    let ends = before.iter().chain(&next).map(|t| t.off);
                    first[0] = ends.fold(first[0], f64::min);
                    first[1] = both
                        .reduce(f64::min)
                        .map_or(first[1], |by| first[1].max(by));
                    let ends = [(at(k), &before), (at(k + 1), &next)];
                    if too_little(ends, least, &touch, HALVINGS, &mut gaps).is_none() {
                        return Held::Unknown(LOST);
                    }
                    before = next;
                }
                if farther == 0.0 {
                    ratio = ratio.min(pairs / pieces);
                    uneven = uneven.max(first[1] - first[0]);
                }
                // (Where one pair takes over from the next the last halves say nothing.)
                let resolved = 2.5 * (to - from) / pieces / f64::from(1u32 << HALVINGS);
                gaps.retain(|g| g[1] - g[0] > resolved || to - from <= resolved);
                gaps.retain(|g| g[0] <= way[1] && g[1] >= way[0]);
                for gap in gaps {
                    let of = (farther, side, least, resolved, ask.lag);
                    match self.lag_over(gap, of, &read) {
                        Some(by) => lag = lag.max(by),
                        None => loose.push(gap),
                    }
                }
            }
        }
        let rolls = |g: &[f64; 2]| {
            let [a, b] = [self.drive.rolled(g[0]), self.drive.rolled(g[1])];
            a.zip(b).map_or(f64::INFINITY, |(a, b)| (b - a).abs())
        };
        let longest = loose.iter().map(rolls).fold(0.0, f64::max);
        let near = |g: &[f64; 2]| (g[0] - self.home).max(self.home - g[1]).max(0.0);
        // (By trying up to a tenth more than between the pairs whose flanks touch, or down to half of it.)
        let uneven = 1.2 * uneven;
        let Some([from, to]) = loose.into_iter().min_by(|a, b| near(a).total_cmp(&near(b))) else {
            return Held::Whole { ratio, lag, uneven };
        };
        Held::Loose(Loose {
            ratio,
            from,
            to,
            longest,
            uneven,
            least,
            short: self.short(0.5 * (from + to), pinion, rack),
        })
    }

    /// How far (mm along the pitch line) what is driven lags over the stretch `gap` of the way, on which no flanks touch, till
    /// the edges of the teeth push on over `least` mm of width. `None`: farther than it may.
    fn lag_over(
        &self,
        gap: [f64; 2],
        (farther, side, least, resolved, most): (f64, usize, f64, f64, f64),
        read: &Read,
    ) -> Option<f64> {
        let step = self.drive.pitch() / PIECES;
        // Which teeth of the rack touch with their flanks a little before and behind.
        let mut flanked: BTreeMap<i64, Flanked> = BTreeMap::new();
        let beside = 1.5 * self.drive.pitch();
        let count = ((gap[1] - gap[0] + 2.0 * beside) / step).ceil();
        if count > 100.0 * PIECES {
            return None;
        }
        for k in 0..=count as usize {
            let s = gap[0] - beside + step * k as f64;
            let place = self.place(s, farther)?;
            for touch in self.touches(&place, side, read, None, |_, _, _| {}) {
                let of = flanked.entry(touch.pair.0).or_insert(Flanked {
                    from: s,
                    to: s,
                    z: Vec::new(),
                });
                of.to = s;
                of.z.extend(touch.z);
            }
        }
        for of in flanked.values_mut() {
            of.z = joined(std::mem::take(&mut of.z));
        }
        let pieces = ((gap[1] - gap[0]) / step).ceil().max(1.0);
        let at = |k: usize| gap[0] + (gap[1] - gap[0]) * (k as f64 / pieces);
        least_lag(most * self.drive.module, |lag| {
            let edges = Edges {
                lag,
                flanked: &flanked,
            };
            let touch = |s: f64| {
                let place = self.place(s, farther)?;
                Some(self.touches(&place, side, read, Some(edges), |_, _, _| {}))
            };
            let mut left = Vec::new();
            let mut before = touch(gap[0])?;
            for k in 0..pieces as usize {
                let next = touch(at(k + 1))?;
                let ends = [(at(k), &before), (at(k + 1), &next)];
                too_little(ends, least, &touch, HALVINGS, &mut left)?;
                if left.iter().any(|g: &[f64; 2]| g[1] - g[0] > resolved) {
                    return Some(false);
                }
                before = next;
            }
            Some(true)
        })
    }

    /// The flanks that would touch at `s` as they are drawn and are not there.
    fn short(&self, s: f64, pinion: &Flanks, rack: &RackFlanks) -> Vec<Short> {
        let Some(place) = self.place(s, 0.0) else {
            return Vec::new();
        };
        let (drawn, whole) = (Flanks::drawn(&self.gear), self.laid.whole());
        let as_drawn = Read::of(&drawn, &whole);
        let (this_rack, this_pinion) = (Read::of(&drawn, rack), Read::of(pinion, &whole));
        let mut out = Vec::new();
        for side in [0, 1] {
            let mut where_: BTreeMap<usize, (usize, [f64; 2])> = BTreeMap::new();
            let all = self.touches(&place, side, &as_drawn, None, |k, of, at| {
                where_.insert(k, (of, at));
            });
            let there = |of: &Read, k: usize| {
                let of = self.touches(&place, side, of, None, |_, _, _| {});
                of.iter()
                    .any(|t| t.pair.0.rem_euclid(whole.len() as i64) == k as i64)
            };
            for touch in all {
                let k = touch.pair.0.rem_euclid(whole.len() as i64) as usize;
                let Some((of, [radius, height])) = where_.remove(&k) else {
                    continue;
                };
                if !there(&this_rack, k) {
                    let station = self.laid.stations[k];
                    out.push(Short::Rack { station, height });
                }
                if !there(&this_pinion, k) {
                    let angle = of as f64 * TAU / f64::from(self.gear.teeth);
                    out.push(Short::Pinion { angle, radius });
                }
            }
        }
        out
    }
}

/// How often the end of the heights at which an edge pushes is halved.
const ENDS: u32 = 24;

/// The heights of `wide` beside `there`, where the flanks touch, at which `of` says that an edge pushes. (Where they touch at
/// none of `wide`, one end of it is nearest to that.) `None`: at an end of it a tooth comes end on.
fn pushing(there: [f64; 2], wide: [f64; 2], of: impl Fn(f64) -> Edge) -> Option<Vec<[f64; 2]>> {
    let ends = wide.map(&of);
    if ends.contains(&Edge::EndOn) {
        return None;
    }
    let to_end = |mut from: f64, mut to: f64| {
        for _ in 0..ENDS {
            let middle = 0.5 * (from + to);
            match of(middle) {
                Edge::Pushes => from = middle,
                _ => to = middle,
            }
        }
        from
    };
    let [first, last] = ends.map(|e| e == Edge::Pushes);
    Some(if there[1] > there[0] {
        let low = if first {
            wide[0]
        } else {
            to_end(there[0], wide[0])
        };
        let high = if last {
            wide[1]
        } else {
            to_end(there[1], wide[1])
        };
        vec![[low, there[0]], [there[1], high]]
    } else {
        match (first, last) {
            (true, true) => vec![wide],
            (true, false) => vec![[wide[0], to_end(wide[0], wide[1])]],
            (false, true) => vec![[to_end(wide[1], wide[0]), wide[1]]],
            (false, false) => Vec::new(),
        }
    })
}

/// Adds the stretches between two places on which less than `least` mm of width touches. What touches at both ends of a
/// piece does so in between: a contact runs over each flank one way. `None`: a place cannot be worked out.
fn too_little(
    [a, b]: [(f64, &Vec<Touch>); 2],
    least: f64,
    touch: &impl Fn(f64) -> Option<Vec<Touch>>,
    halvings: u32,
    out: &mut Vec<[f64; 2]>,
) -> Option<()> {
    // (Of one pair of teeth each height once.)
    let mut both: BTreeMap<(i64, i64), Vec<[f64; 2]>> = BTreeMap::new();
    for t in a.1 {
        for other in b.1.iter().filter(|o| o.pair == t.pair) {
            let pairs =
                (t.z.iter()).flat_map(|p| other.z.iter().map(|q| [p[0].max(q[0]), p[1].min(q[1])]));
            let of = both.entry((t.pair.0, t.pair.1)).or_default();
            of.extend(pairs.filter(|z| z[1] > z[0]));
        }
    }
    let width: f64 = (both.into_values().flat_map(joined))
        .map(|z| z[1] - z[0])
        .sum();
    if width >= least {
        return Some(());
    }
    if halvings == 0 {
        match out.last_mut() {
            Some(last) if last[1] == a.0 => last[1] = b.0,
            _ => out.push([a.0, b.0]),
        }
        return Some(());
    }
    let middle = 0.5 * (a.0 + b.0);
    let there = touch(middle)?;
    too_little([a, (middle, &there)], least, touch, halvings - 1, out)?;
    too_little([(middle, &there), b], least, touch, halvings - 1, out)
}

/// The way that the carriage of `ties` takes along the rack over the `range` of its rail.
pub(crate) fn way_of(ties: &RackTies, (lo, hi): (f64, f64)) -> [f64; 2] {
    let ends = [lo, hi].map(|u| ties.home + ties.way * u);
    [ends[0].min(ends[1]), ends[0].max(ends[1])]
}

/// The members of the body of `rack` that are made with the rack of `drive`: it may be in several parts.
pub(crate) fn also_racks(
    design: &Design,
    graph: &AssemblyGraph,
    drive: &RackDrive,
    rack: usize,
) -> Vec<usize> {
    let body = crate::retention::rigid_clusters(design, graph);
    let has_it = |&m: &usize| {
        let made = |shape| crate::seating::construction_of(design, &[shape])[drive.rack.0];
        m != rack && body[m] == body[rack] && made(graph.parts[m].shape)
    };
    (0..graph.parts.len()).filter(has_it).collect()
}

/// The members of the rack and the pinion of `seat`, and the frames of their teeth on them.
pub(crate) fn members(seat: &RackSeat) -> Option<[(usize, Transform); 2]> {
    let of = |k: usize| {
        let (member, on) = seat.on[k].as_ref()?;
        Some((*member, *on.as_ref().ok()?))
    };
    Some([of(0)?, of(1)?])
}

#[cfg(test)]
pub(crate) mod tests;
