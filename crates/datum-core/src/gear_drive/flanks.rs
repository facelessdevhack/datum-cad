//! The flanks of a gear as the finished part has them.
//!
//! A flank is read in the plane of its radius and its height in the gear's own frame `(r, z)` (mm): what of
//! the drawn flank is still a face of the part. Whatever is cut off, drilled away or covered is not there.
//! A helical gear is read as if its teeth were straight: each point is taken back to the outline that its section is
//! a turned and smaller copy of ([`crate::gear::GearTeeth::section`]).

use super::{Gear, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{cross, dot, sub};
use crate::gear::worm::Worm;
use crate::geom::TriMesh;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// How often a piece of a flank that is there in part is halved, along the radius and along the height.
const HALVINGS: [u32; 2] = [4, 6];

/// A stretch of a flank along the radius, with the heights at which all of it is there.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Strip {
    pub(crate) r: [f64; 2],
    /// In ascending order, apart from each other.
    pub(crate) z: Vec<[f64; 2]>,
}

/// One flank, root to tip; a radius that no strip has is not there at any height.
pub(crate) type Flank = Vec<Strip>;

/// All flanks of a gear, equal ones once.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Flanks {
    pub(crate) kinds: Vec<Flank>,
    /// Per tooth (in a ring per space), counted the way the gear turns from the one on its `+X`: which of `kinds` the
    /// flank is that lies on that side of it, and the one on the other side.
    pub(crate) of: Vec<[usize; 2]>,
}

/// What of a flank is there at the heights `z`: the stretches `r` along the radius, in order and apart from each other.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Column {
    pub(crate) z: [f64; 2],
    pub(crate) r: Vec<[f64; 2]>,
}

/// A flank by heights, in ascending order: where one of its strips begins or ends another column does.
pub(crate) fn columns(flank: &Flank) -> Vec<Column> {
    let mut stops: Vec<f64> = (flank.iter())
        .flat_map(|s| s.z.iter().flatten().copied())
        .collect();
    stops.sort_by(f64::total_cmp);
    stops.dedup();
    let mut out: Vec<Column> = Vec::new();
    for &[lo, hi] in stops.array_windows() {
        let there = |s: &&Strip| s.z.iter().any(|z| z[0] <= lo && hi <= z[1]);
        let r = joined(flank.iter().filter(there).map(|s| s.r).collect());
        match out.last_mut() {
            _ if r.is_empty() => {}
            Some(last) if last.z[1] == lo && last.r == r => last.z[1] = hi,
            _ => out.push(Column { z: [lo, hi], r }),
        }
    }
    out
}

/// Stretches in order, those that touch or overlap as one.
pub(crate) fn joined(mut all: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    all.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(all.len());
    for [lo, hi] in all {
        match out.last_mut() {
            Some(last) if lo <= last[1] + 1e-9 => last[1] = last[1].max(hi),
            _ => out.push([lo, hi]),
        }
    }
    out
}

/// A triangle of a flank in `(r, z)`.
pub(crate) type Piece = [[f64; 2]; 3];

impl Flanks {
    /// Read off the finished part's `mesh`, in which the gear's own frame is `at`.
    pub(crate) fn of(gear: &Gear, mesh: &TriMesh, at: &Transform) -> Flanks {
        if let Some(worm) = gear.worm {
            let whole = [gear.flank_reach(), [0.0, gear.width]];
            let pieces = threads(gear, &worm, mesh, at);
            return Flanks::sorted(&pieces, |tiles| tiled(tiles, whole));
        }
        let own = at.inverse();
        let straight = |[x, y, z]: [f64; 3]| {
            if gear.bevel.is_some() {
                return [x, y, z];
            }
            let section = gear.section(z);
            let (sin, cos) = section.turn.sin_cos();
            let [x, y] = [cos * x + sin * y, cos * y - sin * x].map(|v| v / section.scale);
            [x, y, z]
        };
        let points: Vec<[f64; 3]> =
            (mesh.positions.iter().map(|p| straight(own.apply(*p)))).collect();
        let cone = gear.bevel.map(super::bevel::Projection::new);
        let ordinary;
        let drawn = match &cone {
            None => {
                ordinary = gear.flank();
                &ordinary
            }
            Some(c) => &c.flank,
        };
        let radial = |[x, y]: [f64; 2]| if cone.is_some() { x } else { x.hypot(y) };
        let teeth = gear.teeth.max(1) as usize;
        let pitch = TAU / teeth as f64;
        let mut pieces: Vec<[Vec<Piece>; 2]> = vec![Default::default(); teeth];
        for tri in &mesh.tris {
            let [a, b, c] = tri.map(|i| points[i as usize]);
            let normal = cross(sub(b, a), sub(c, a));
            let middle: [f64; 2] = std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0);
            let angle = middle[1].atan2(middle[0]);
            let tooth = (angle / pitch).round();
            // To the tooth on +X, and what looks back mirrored to what looks ahead.
            let back = angle < tooth * pitch;
            let (sin, cos) = (tooth * pitch).sin_cos();
            let ahead = |[x, y]: [f64; 2]| {
                let y_there = cos * y - sin * x;
                [cos * x + sin * y, if back { -y_there } else { y_there }]
            };
            let section = |[x, y, z]: [f64; 3]| {
                let xy = ahead([x, y]);
                match &cone {
                    None => Some((xy, z)),
                    Some(c) => c.project(xy, z),
                }
            };
            let [Some(a), Some(b), Some(c)] = [a, b, c].map(section) else {
                continue;
            };
            if let Some(piece) = piece_of(drawn, [a, b, c], radial) {
                // (Outside is where the flank looks.)
                let mut out = ahead([normal[0], normal[1]]);
                if let Some(cone) = &cone {
                    out[0] = cone.across(out[0], normal[2]);
                }
                let of = drawn_normal(drawn).map(|x| if gear.ring { -x } else { x });
                if dot(normal, normal) > 0.0 && out[0] * of[0] + out[1] * of[1] > 0.0 {
                    let tooth = (tooth as i64).rem_euclid(teeth as i64) as usize;
                    pieces[tooth][usize::from(back)].push(piece);
                }
            }
        }
        let r = |p: Option<&[f64; 2]>| p.copied().map_or(0.0, radial);
        let width = cone.as_ref().map_or(gear.width, |c| c.width);
        let whole = [[r(drawn.last()), r(drawn.first())], [0.0, width]];
        Flanks::sorted(&pieces, |pieces| {
            let flank = strips(pieces, whole);
            match &cone {
                Some(c) => c.on_sphere(flank),
                None => built(flank, gear),
            }
        })
    }

    /// Of the `pieces` of all flanks, `read` one by one.
    fn sorted(pieces: &[[Vec<Piece>; 2]], read: impl Fn(&[Piece]) -> Flank) -> Flanks {
        let mut kinds: Vec<Flank> = Vec::new();
        let of = pieces.iter().map(|sides| {
            sides.each_ref().map(|pieces| {
                let flank = read(pieces);
                let known = kinds.iter().position(|k| is_like(k, &flank));
                known.unwrap_or_else(|| {
                    kinds.push(flank);
                    kinds.len() - 1
                })
            })
        });
        let of = of.collect();
        Flanks { kinds, of }
    }

    /// What of the flanks is there at one height wherever the gear slides from `lo` to `hi` (mm along its own `+Z`).
    pub(crate) fn lasting(&self, [lo, hi]: [f64; 2]) -> Flanks {
        let strip = |s: &Strip| Strip {
            r: s.r,
            z: (s.z.iter().map(|z| [z[0] + hi, z[1] + lo]))
                .filter(|z| z[1] > z[0])
                .collect(),
        };
        Flanks {
            kinds: (self.kinds.iter().map(|k| k.iter().map(strip).collect())).collect(),
            of: self.of.clone(),
        }
    }

    /// The width (mm) of the widest flank: that of the finished gear.
    pub(crate) fn width(&self) -> f64 {
        let strips = self.kinds.iter().flatten();
        let width = |s: &Strip| s.z.iter().map(|z| z[1] - z[0]).sum::<f64>();
        strips.map(width).fold(0.0, f64::max)
    }

    /// With every tooth as far out at each height as any of them; what is missing below its tip is not told.
    pub(crate) fn farthest(&self) -> Flanks {
        if self.kinds.len() == 1 {
            return self.clone();
        }
        let mut all: Flank = self.kinds.iter().flatten().cloned().collect();
        all.sort_by(|a, b| a.r[1].total_cmp(&b.r[1]));
        Flanks {
            kinds: vec![all],
            of: vec![[0, 0]; self.of.len()],
        }
    }

    /// As drawn, nothing taken away.
    pub(crate) fn drawn(gear: &Gear) -> Flanks {
        let flank = match gear.bevel {
            Some(g) => super::bevel::Projection::new(g).drawn(),
            None => vec![Strip {
                r: gear.flank_reach(),
                z: vec![[0.0, gear.width]],
            }],
        };
        Flanks {
            kinds: vec![flank],
            of: vec![[0, 0]; gear.teeth.max(1) as usize],
        }
    }
}

/// A flank that was read off a gear with straight teeth, at the radii it has as built ([`crate::gear::GearTeeth::section`]):
/// between two heights those are there that every section between them has.
fn built(flank: Flank, gear: &Gear) -> Flank {
    if gear.scales() == [1.0; 2] {
        return flank;
    }
    by_height(&flank, [], |z, r| {
        let [least, most] = gear.scales_in(z);
        [r[0] * most, r[1] * least]
    })
}

/// Map the uninterrupted radial stretches at each height back into flank strips.
/// `extra` gives any additional breaks along the height (mm).
pub(super) fn by_height(
    flank: &Flank,
    extra: impl IntoIterator<Item = f64>,
    reach: impl Fn([f64; 2], [f64; 2]) -> [f64; 2],
) -> Flank {
    let ordered = |mut all: Vec<f64>| {
        all.sort_by(f64::total_cmp);
        all.dedup();
        all
    };
    let heights = ordered(
        flank
            .iter()
            .flat_map(|s| s.z.iter().flatten().copied())
            .chain(extra)
            .collect(),
    );
    let mut there: Vec<Strip> = Vec::new();
    for z in heights.array_windows() {
        let mut joined: Vec<[f64; 2]> = Vec::new();
        let has = |s: &&Strip| s.z.iter().any(|h| h[0] <= z[0] && z[1] <= h[1]);
        for strip in flank.iter().filter(has) {
            match joined.last_mut() {
                Some(last) if last[1] == strip.r[0] => last[1] = strip.r[1],
                _ => joined.push(strip.r),
            }
        }
        let as_built = joined.into_iter().map(|r| reach(*z, r));
        there.extend(
            as_built
                .filter(|r| r[0] < r[1])
                .map(|r| Strip { r, z: vec![*z] }),
        );
    }
    let radii = ordered(there.iter().flat_map(|s| s.r).collect());
    let mut out: Flank = Vec::new();
    for r in radii.array_windows() {
        let mut z: Vec<[f64; 2]> = Vec::new();
        let here = there.iter().filter(|s| s.r[0] <= r[0] && r[1] <= s.r[1]);
        for h in here.flat_map(|s| &s.z) {
            match z.last_mut() {
                Some(last) if last[1] == h[0] => last[1] = h[1],
                _ => z.push(*h),
            }
        }
        match out.last_mut() {
            _ if z.is_empty() => {}
            Some(last) if last.r[1] == r[0] && last.z == z => last.r[1] = r[1],
            _ => out.push(Strip { r: *r, z }),
        }
    }
    out
}

/// How far (mm) the threads of a worm may lie beside the exact involute, along its axis.
pub(crate) fn beside_the_involute(worm: &Worm) -> f64 {
    ON_GEAR_MM + 5e-4 * worm.module
}

/// How far (mm) a triangle of a thread may lie beside its flank between the corners, and into how many parts its sides are cut
/// to see it.
const CHORD_MM: f64 = 0.01;
const BETWEEN: u32 = 4;

/// The triangles of the flanks of a worm, by thread, each corner turned back along the thread to height 0: there they fill
/// the rectangle of radii and heights that is drawn.
fn threads(gear: &Gear, worm: &Worm, mesh: &TriMesh, at: &Transform) -> Vec<[Vec<Piece>; 2]> {
    let own = at.inverse();
    let points: Vec<[f64; 3]> = mesh.positions.iter().map(|p| own.apply(*p)).collect();
    let count = gear.teeth.max(1);
    let pitch = TAU / f64::from(count);
    let (base, lead) = (gear.radii().base, worm.lead());
    let turn = gear.turn_per_mm();
    // (What a turn about the axis is across the flank.)
    let across = base / (TAU * base / lead).hypot(1.0);
    let near = beside_the_involute(worm);
    // How far a point is beside the flank on that side (`1.0`: the one ahead) of the thread that is nearest there, and which it is.
    let beside = |[x, y, z]: [f64; 3], side: f64| {
        let half = worm.half_thread(x.hypot(y)) * TAU / lead;
        let angle = y.atan2(x) - turn * z - side * half;
        let thread = (angle / pitch).round();
        ((angle - thread * pitch).abs() * across, thread as i64)
    };
    let on = |p: [f64; 3], side: f64| {
        let (off, thread) = beside(p, side);
        (off <= near).then(|| thread.rem_euclid(i64::from(count)))
    };
    // Whether the triangle goes along with the flank between its corners, too.
    let goes_along = |[a, b, c]: [[f64; 3]; 3], side: f64| {
        let parts = (0..=BETWEEN).flat_map(|i| (0..=BETWEEN - i).map(move |j| [i, j]));
        parts.into_iter().all(|of| {
            let [u, v] = of.map(|k| f64::from(k) / f64::from(BETWEEN));
            let p = [0, 1, 2].map(|k| a[k] + u * (b[k] - a[k]) + v * (c[k] - a[k]));
            beside(p, side).0 <= near + CHORD_MM
        })
    };
    let mut pieces: Vec<[Vec<Piece>; 2]> = vec![Default::default(); count as usize];
    for tri in &mesh.tris {
        let corners = tri.map(|i| points[i as usize]);
        let normal = cross(sub(corners[1], corners[0]), sub(corners[2], corners[0]));
        let [x, y] = [0, 1].map(|k| corners.iter().map(|p| p[k]).sum::<f64>() / 3.0);
        let r = x.hypot(y);
        let steep = ((r / base).powi(2) - 1.0).max(0.0).sqrt();
        for (k, side) in [1.0, -1.0].into_iter().enumerate() {
            let [a, b, c] = corners.map(|p| on(p, side));
            let (Some(thread), true) = (a, a == b && b == c) else {
                continue;
            };
            // Out of the thread: away from the axis, round it, and against the way that the thread rises.
            let out = [
                (x * steep - side * y) / r,
                (y * steep + side * x) / r,
                -side * turn * r,
            ];
            if dot(normal, out) > 0.0 && goes_along(corners, side) {
                let piece = corners.map(|[x, y, z]| [x.hypot(y), z]);
                pieces[thread as usize][k].push(piece);
            }
        }
    }
    pieces
}

/// What is this near (mm) counts as one place on a flank.
const ONE_PLACE: f64 = 1e-4;

/// As [`strips`], where the pieces lie side by side and share their corners: what is there ends at the edges that only one
/// piece has.
fn tiled(pieces: &[Piece], [r, z]: [[f64; 2]; 2]) -> Flank {
    // (The kernel has a corner once for each face that ends there.)
    let mut known: BTreeMap<[i64; 2], usize> = BTreeMap::new();
    let mut number = |p: &[f64; 2]| {
        let cell = p.map(|x| (x / ONE_PLACE).round() as i64);
        let near = (0..9).find_map(|k| known.get(&[cell[0] + k / 3 - 1, cell[1] + k % 3 - 1]));
        near.copied().unwrap_or_else(|| {
            let next = known.len();
            known.insert(cell, next);
            next
        })
    };
    let mut edges: BTreeMap<[usize; 2], (usize, [[f64; 2]; 2])> = BTreeMap::new();
    for piece in pieces {
        let own = piece.each_ref().map(&mut number);
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let name = [own[a].min(own[b]), own[a].max(own[b])];
            edges.entry(name).or_insert((0, [piece[a], piece[b]])).0 += 1;
        }
    }
    let ends: Vec<[[f64; 2]; 2]> = edges.values().filter(|e| e.0 == 1).map(|e| e.1).collect();
    let inner = ends.iter().flatten().map(|p| p[0]);
    let inner = inner.filter(|x| *x > r[0] + ONE_PLACE && *x < r[1] - ONE_PLACE);
    let mut radii: Vec<f64> = inner.chain(r).collect();
    radii.sort_by(f64::total_cmp);
    radii.dedup_by(|b, a| *b - *a < ONE_PLACE);
    let mut out: Flank = Vec::new();
    for part in radii.array_windows() {
        band(pieces, &ends, (*part, z), HALVINGS[0], &mut out);
    }
    out
}

/// Adds the strips of the radii `r`, halved while an end of the flank runs across them.
fn band(
    pieces: &[Piece],
    ends: &[[[f64; 2]; 2]],
    (r, z): ([f64; 2], [f64; 2]),
    halvings: u32,
    out: &mut Flank,
) {
    // The heights between which something ends inside of the band.
    let within = [r[0] + ONE_PLACE, r[1] - ONE_PLACE];
    let mut stops: Vec<[f64; 2]> = vec![[z[0]; 2], [z[1]; 2]];
    for [p, q] in ends {
        let [p, q] = if p[0] <= q[0] { [p, q] } else { [q, p] };
        if q[0] <= within[0] || p[0] >= within[1] {
            continue;
        }
        let height = |r: f64| match q[0] - p[0] > 1e-12 {
            true => p[1] + (q[1] - p[1]) * ((r - p[0]) / (q[0] - p[0])).clamp(0.0, 1.0),
            false => p[1],
        };
        let mut over = [height(within[0]), height(within[1])];
        if q[0] - p[0] <= 1e-12 {
            over = [p[1], q[1]];
        }
        stops.push([over[0].min(over[1]), over[0].max(over[1])]);
    }
    stops.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let middle = 0.5 * (r[0] + r[1]);
    let mut there: Vec<[f64; 2]> = Vec::new();
    let (mut reached, mut in_part) = (z[0], false);
    for [lo, hi] in stops {
        in_part |= hi - lo > ONE_PLACE;
        let is_there = |p: [f64; 2]| pieces.iter().any(|t| is_on(t, p));
        if lo > reached + 1e-9 && is_there([middle, 0.5 * (reached + lo)]) {
            match there.last_mut() {
                Some(last) if reached - last[1] <= ONE_PLACE => last[1] = lo,
                _ => there.push([reached, lo]),
            }
        }
        reached = reached.max(hi);
    }
    if in_part && halvings > 0 {
        band(pieces, ends, ([r[0], middle], z), halvings - 1, out);
        band(pieces, ends, ([middle, r[1]], z), halvings - 1, out);
    } else if !there.is_empty() {
        match out.last_mut() {
            Some(last) if last.r[1] == r[0] && last.z == there => last.r[1] = r[1],
            _ => out.push(Strip { r, z: there }),
        }
    }
}

/// Whether `p` lies on a triangle, its edges with it.
fn is_on(piece: &Piece, p: [f64; 2]) -> bool {
    let side =
        |a: [f64; 2], b: [f64; 2]| (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    let [a, b, c] = *piece;
    let sides = [side(a, b), side(b, c), side(c, a)];
    sides.iter().all(|s| *s >= -1e-9) || sides.iter().all(|s| *s <= 1e-9)
}

/// The way that the drawn flank of an outer gear looks, on the whole (any length).
fn drawn_normal(drawn: &[[f64; 2]]) -> [f64; 2] {
    match (drawn.first(), drawn.last()) {
        (Some(tip), Some(root)) => [tip[1] - root[1], root[0] - tip[0]].map(|x| -x),
        _ => [0.0, 0.0],
    }
}

/// A triangle in `(r, z)` where all of it lies on one of the plane faces of the drawn flank.
fn piece_of(
    drawn: &[[f64; 2]],
    corners: [([f64; 2], f64); 3],
    radial: impl Fn([f64; 2]) -> f64,
) -> Option<Piece> {
    lies_on(drawn, &corners).then(|| corners.map(|(p, z)| [radial(p), z]))
}

/// Whether a triangle lies on one of the plane faces of a drawn flank.
pub(crate) fn lies_on(drawn: &[[f64; 2]], corners: &[([f64; 2], f64); 3]) -> bool {
    let on = |[p, q]: &[[f64; 2]; 2]| {
        let along = [q[0] - p[0], q[1] - p[1]];
        let length = along[0].hypot(along[1]);
        corners.iter().all(|([x, y], _)| {
            let from = [x - p[0], y - p[1]];
            let there = (from[0] * along[0] + from[1] * along[1]) / length;
            let off = (from[0] * along[1] - from[1] * along[0]) / length;
            off.abs() <= ON_GEAR_MM && there >= -ON_GEAR_MM && there <= length + ON_GEAR_MM
        })
    };
    drawn.array_windows().any(on)
}

/// The area (mm²) of a triangle inside `r[0]..r[1]`, `z[0]..z[1]`.
fn area_in(piece: &Piece, r: [f64; 2], z: [f64; 2]) -> f64 {
    let mut shape = piece.to_vec();
    for (axis, bound, keep) in [
        (0, r[0], 1.0),
        (0, r[1], -1.0),
        (1, z[0], 1.0),
        (1, z[1], -1.0),
    ] {
        let depth = |p: &[f64; 2]| keep * (p[axis] - bound);
        let mut kept = Vec::with_capacity(shape.len() + 1);
        for (k, p) in shape.iter().enumerate() {
            let q = &shape[(k + 1) % shape.len()];
            let (at_p, at_q) = (depth(p), depth(q));
            if at_p >= 0.0 {
                kept.push(*p);
            }
            if (at_p > 0.0 && at_q < 0.0) || (at_p < 0.0 && at_q > 0.0) {
                let t = at_p / (at_p - at_q);
                kept.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]);
            }
        }
        shape = kept;
        if shape.is_empty() {
            return 0.0;
        }
    }
    let twice: f64 = (0..shape.len())
        .map(|k| {
            let (p, q) = (shape[k], shape[(k + 1) % shape.len()]);
            p[0] * q[1] - p[1] * q[0]
        })
        .sum();
    0.5 * twice.abs()
}

/// How much of a rectangle may be missing (part of it) where it lies between corners of the finished flank.
const MISSING: f64 = 1e-3;

/// How much of a rectangle the pieces cover: all of it but this part (`missing`), nothing or a part.
fn covered(pieces: &[&Piece], r: [f64; 2], z: [f64; 2], missing: f64) -> Option<bool> {
    let sides = [r[1] - r[0], z[1] - z[0]];
    let whole = sides[0] * sides[1];
    let there: f64 = pieces.iter().map(|p| area_in(p, r, z)).sum();
    // (Corners are where the kernel has them, some 1e-7 mm beside the drawn ones.)
    let nothing = missing * whole + 1e-6 * (sides[0] + sides[1]);
    match (whole - there <= nothing, there <= nothing) {
        (true, _) => Some(true),
        (_, true) => Some(false),
        _ => None,
    }
}

/// `values` inside `range` in order, its ends with them, equal ones once.
fn stops(values: impl Iterator<Item = f64>, range: [f64; 2]) -> Vec<f64> {
    let mut all: Vec<f64> = values
        .filter(|v| *v > range[0] + 1e-6 && *v < range[1] - 1e-6)
        .chain(range)
        .collect();
    all.sort_by(f64::total_cmp);
    all.dedup_by(|b, a| *b - *a < 1e-6);
    all
}

/// What the pieces of a flank leave of it, `whole` as it is drawn.
pub(crate) fn strips(pieces: &[Piece], [r, z]: [[f64; 2]; 2]) -> Flank {
    let all: Vec<&Piece> = pieces.iter().collect();
    // (A small part of a large flank can be a groove all across the other gear.)
    match covered(&all, r, z, 0.0) {
        Some(true) => return vec![Strip { r, z: vec![z] }],
        Some(false) => return Vec::new(),
        None => {}
    }
    let mut out: Flank = Vec::new();
    let radii = stops(pieces.iter().flatten().map(|p| p[0]), r);
    for part in radii.array_windows() {
        strip(&all, *part, z, HALVINGS[0], &mut out);
    }
    out
}

/// The strips of the radii `r`, halved while a height is there in part.
fn strip(pieces: &[&Piece], r: [f64; 2], z: [f64; 2], halvings: u32, out: &mut Flank) {
    let near: Vec<&Piece> = (pieces.iter().copied())
        .filter(|p| p.iter().any(|c| c[0] > r[0]) && p.iter().any(|c| c[0] < r[1]))
        .collect();
    let heights = stops(near.iter().flat_map(|p| p.iter().map(|c| c[1])), z);
    let mut there = Vec::new();
    let mut in_part = false;
    for part in heights.array_windows() {
        in_part |= heights_of(&near, r, *part, HALVINGS[1], &mut there);
    }
    if in_part && halvings > 0 {
        let middle = 0.5 * (r[0] + r[1]);
        strip(&near, [r[0], middle], z, halvings - 1, out);
        strip(&near, [middle, r[1]], z, halvings - 1, out);
        return;
    }
    if there.is_empty() {
        return;
    }
    match out.last_mut() {
        Some(last) if last.r[1] == r[0] && last.z == there => last.r[1] = r[1],
        _ => out.push(Strip { r, z: there }),
    }
}

/// Adds the heights inside `z` at which all radii `r` are there. Whether some height is there in part.
fn heights_of(
    pieces: &[&Piece],
    r: [f64; 2],
    z: [f64; 2],
    halvings: u32,
    out: &mut Vec<[f64; 2]>,
) -> bool {
    match covered(pieces, r, z, MISSING) {
        Some(true) => {
            match out.last_mut() {
                Some(last) if last[1] == z[0] => last[1] = z[1],
                _ => out.push(z),
            }
            false
        }
        Some(false) => false,
        None if halvings == 0 => true,
        None => {
            let middle = 0.5 * (z[0] + z[1]);
            let low = heights_of(pieces, r, [z[0], middle], halvings - 1, out);
            heights_of(pieces, r, [middle, z[1]], halvings - 1, out) || low
        }
    }
}

/// Whether two flanks are one, the kernel's rounding aside.
fn is_like(a: &Flank, b: &Flank) -> bool {
    let near = |p: &[f64; 2], q: &[f64; 2]| p.iter().zip(q).all(|(x, y)| (x - y).abs() < 1e-5);
    a.len() == b.len()
        && a.iter().zip(b).all(|(s, t)| {
            near(&s.r, &t.r)
                && s.z.len() == t.z.len()
                && s.z.iter().zip(&t.z).all(|(x, y)| near(x, y))
        })
}

#[cfg(test)]
mod tests;
