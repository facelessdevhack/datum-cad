//! What a body takes up in one turn about an axis, and what it has there at every angle: rings in slices across the axis, read
//! off its mesh.

use crate::collide::{clip_polygon, MeshInstance};
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::mechanism::{build_bands, EnvelopeBand, Transform};

/// Into how many pieces along the axis the outline of a turned body is cut, beside where it has a flat face.
const SLICES: usize = 16;
/// How many flat faces across the axis are told apart.
const FLATS: usize = 64;
/// Two of them this near to each other (mm) are one cut; what the body has only there gets a ring of its own.
const SAME_CUT: f64 = 1e-6;
/// How much (mm) the surface next to a cut may be wider than the slices there: it is rounded so.
const SAME_RADIUS: f64 = 1e-5;
/// Of a ring that is narrower than this (mm) it is not asked whether it is in the body.
const NARROW_MM: f64 = 0.02;
/// So many pieces of the surface in a slice are held one by one at most.
const MERGED: usize = 512;

/// From where to where (mm) from the axis.
type Ring = [f64; 2];

/// All that the `solid` takes up in one turn about the `axis`, or a little more.
pub(crate) fn swept(
    backend: &mut impl GeometryBackend,
    solid: Handle,
    axis: &Transform,
) -> GeometryResult<Handle> {
    match backend.coarse_mesh(solid).map(|m| outlines(&m, axis)) {
        Some([bands, _]) if !bands.is_empty() => build_bands(backend, &bands, axis),
        _ => Err(GeometryError::new("it has no mesh")),
    }
}

/// What the `solid` has at every angle about the `axis`, or a little less. `None`: nothing, or nobody knows.
pub(crate) fn kept(
    backend: &mut impl GeometryBackend,
    solid: Handle,
    axis: &Transform,
) -> GeometryResult<Option<Handle>> {
    match kept_bands(backend, solid, axis)[..] {
        [] => Ok(None),
        ref bands => build_bands(backend, bands, axis).map(Some),
    }
}

/// [`kept`], as bands about the `axis`.
pub(crate) fn kept_bands(
    backend: &mut impl GeometryBackend,
    solid: Handle,
    axis: &Transform,
) -> Vec<EnvelopeBand> {
    let bands = backend.coarse_mesh(solid).map(|m| outlines(&m, axis));
    bands.map_or(Vec::new(), |[_, kept]| kept)
}

/// How near the convex polygon comes to the origin, seen along the third coordinate.
fn nearest(polygon: &[[f64; 3]]) -> f64 {
    let edges = || (0..polygon.len()).map(|k| (polygon[k], polygon[(k + 1) % polygon.len()]));
    let sides = edges().map(|(p, q)| p[0] * q[1] - p[1] * q[0]);
    let (low, high) = sides.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), s| {
        (low.min(s), high.max(s))
    });
    if low > 0.0 || high < 0.0 {
        return 0.0;
    }
    let to_edge = |(p, q): ([f64; 3], [f64; 3])| {
        let d = [q[0] - p[0], q[1] - p[1]];
        let along = -(p[0] * d[0] + p[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-30);
        let along = along.clamp(0.0, 1.0);
        (p[0] + along * d[0]).hypot(p[1] + along * d[1])
    };
    edges().map(to_edge).fold(f64::INFINITY, f64::min)
}

/// The rings that the surface comes into in one slice, from where to where it is there, and how far (mm) it is beside its mesh.
#[derive(Clone)]
struct Walls {
    rings: Vec<Ring>,
    span: [f64; 2],
    beside: f64,
}

impl Walls {
    /// Takes in what a `face` has from `z[0]` to `z[1]`, `own` wider than its mesh; the surface is up to `reach` beside that.
    fn add(&mut self, face: &[[f64; 3]; 3], z: [f64; 2], [own, reach]: [f64; 2]) {
        let part = clip_polygon(&clip_polygon(face, |p| p[2] - z[0]), |p| z[1] - p[2]);
        if part.is_empty() {
            return;
        }
        let far = part.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
        // (To a millionth, so that slices of one prism are the same.)
        let [near, far] = [nearest(&part) - own, far + own].map(|r| r * 1e6);
        self.rings.push([near.floor() / 1e6, far.ceil() / 1e6]);
        for p in part {
            self.span = [self.span[0].min(p[2]), self.span[1].max(p[2])];
        }
        self.beside = self.beside.max(reach);
        if self.rings.len() > MERGED {
            merge(&mut self.rings);
        }
    }
}

/// What the body of the mesh takes up in one turn about the `axis`, and what it has there at every angle, both in slices across
/// that. A ring in a slice that nothing of the surface comes into at any angle is all in the body, or all beside it.
fn outlines(mesh: &MeshInstance, axis: &Transform) -> [Vec<EnvelopeBand>; 2] {
    let faces = mesh.triangles(&axis.inverse());
    let span = |f: &[[f64; 3]; 3]| {
        let z = f.map(|p| p[2]);
        [z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2])]
    };
    let spans = faces.iter().map(span);
    let mut flats: Vec<f64> = spans
        .clone()
        .filter(|[from, to]| to - from <= SAME_CUT)
        .map(|[from, _]| from)
        .collect();
    flats.sort_by(f64::total_cmp);
    flats.dedup_by(|b, a| *b - *a <= SAME_CUT);
    let [low, high] = spans.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], [a, b]| {
        [low.min(a), high.max(b)]
    });
    // (A flat face is where its triangles are, a round one up to the deviation beside them.)
    let is_face = |z: f64| flats.iter().any(|f| (f - z).abs() <= SAME_CUT);
    let off = mesh.mesh.farthest_reach();
    let ends = [low, high].map(|z| if is_face(z) { 0.0 } else { off });
    let mut cuts = if flats.len() > FLATS {
        Vec::new()
    } else {
        flats
    };
    cuts.extend((0..=SLICES).map(|k| low + (high - low) * k as f64 / SLICES as f64));
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|b, a| *b - *a <= SAME_CUT);
    // How far from the axis the surface is in each slice, and at each cut. (A flat face at the end of a slice is no wall of it.)
    let none = Walls {
        rings: Vec::new(),
        span: [f64::INFINITY, f64::NEG_INFINITY],
        beside: 0.0,
    };
    let mut walls = vec![none.clone(); cuts.len().saturating_sub(1)];
    let mut at_cuts = vec![none; cuts.len()];
    for (t, face) in faces.iter().enumerate() {
        let ([from, to], own) = (span(face), mesh.mesh.reach(t as u32));
        let first = cuts.partition_point(|&z| z < from - SAME_CUT);
        for (cut, z) in at_cuts[first..].iter_mut().zip(&cuts[first..]) {
            if *z > to + SAME_CUT {
                break;
            }
            // (A face ends at others, which are as wide there as they are.)
            cut.add(face, [z - SAME_CUT, z + SAME_CUT], [0.0, own]);
        }
        let first = cuts.partition_point(|&z| z <= from + SAME_CUT);
        for k in first.saturating_sub(1)..walls.len() {
            if cuts[k] >= to - SAME_CUT {
                break;
            }
            walls[k].add(face, [cuts[k], cuts[k + 1]], [own; 2]);
        }
    }
    let (mut most, mut least) = (Vec::new(), Vec::new());
    for (k, walls) in walls.into_iter().enumerate() {
        let (z0, z1, mut walls) = (cuts[k], cuts[k + 1], walls.rings);
        merge(&mut walls);
        // The rings between the walls, from the axis on. (What is narrow counts as body for the one, as none for the other.)
        let from = std::iter::once(0.0).chain(walls.iter().map(|w| w[1]));
        let rings = from.zip(&walls).map(|(from, wall)| [from, wall[0]]);
        let rings: Vec<Ring> = rings.filter(|r| r[1] > r[0]).collect();
        let is_in = |[from, to]: &Ring| {
            let middle = axis.apply([0.5 * (from + to), 0.0, 0.5 * (z0 + z1)]);
            let is_asked = to - from > NARROW_MM;
            is_asked.then(|| mesh.around(middle)).flatten().map(|m| m.2)
        };
        let known: Vec<Option<bool>> = rings.iter().map(is_in).collect();
        let inside = |narrow: bool| {
            let known = rings.iter().zip(&known);
            let inside = known.filter(move |(_, is_in)| is_in.unwrap_or(narrow));
            inside.map(|(ring, _)| *ring)
        };
        least.push(inside(false).collect::<Vec<Ring>>());
        walls.extend(inside(true));
        merge(&mut walls);
        if let Some(first) = walls.first_mut() {
            first[0] = first[0].max(0.0);
        }
        most.push(walls);
    }
    let kept = through(&least, &cuts, off);
    // What is thinner than two cuts are apart, and in neither of the slices there.
    let mut thin = Vec::new();
    for (k, cut) in at_cuts.into_iter().enumerate() {
        let mut beside: Vec<Ring> = [k.checked_sub(1), Some(k)]
            .into_iter()
            .flatten()
            .filter_map(|k| most.get(k))
            .flatten()
            .map(|r| [r[0] - SAME_RADIUS, r[1] + SAME_RADIUS])
            .collect();
        merge(&mut beside);
        let mut own = cut.rings;
        merge(&mut own);
        own.retain(|r| !beside.iter().any(|b| b[0] <= r[0] && r[1] <= b[1]));
        thin.extend(own.into_iter().map(|[r_in, r]| EnvelopeBand {
            z0: cut.span[0],
            z1: cut.span[1],
            r: r + cut.beside,
            r_in: (r_in - cut.beside).max(0.0),
        }));
    }
    let slices = most.into_iter().enumerate();
    let mut most = stacked(slices.map(|(k, rings)| (cuts[k], cuts[k + 1], rings)));
    let [first, last] = [cuts.first(), cuts.last()];
    for b in &mut most {
        b.z0 -= if Some(&b.z0) == first { ends[0] } else { 0.0 };
        b.z1 += if Some(&b.z1) == last { ends[1] } else { 0.0 };
    }
    most.extend(thin);
    [most, kept]
}

/// The rings of the slices between the `cuts`, all of them in a body whose surface is `off` from its mesh at most, as far as they
/// are in it: from one slice into the next where that one has them, too. (A gap thinner than [`SAME_CUT`] counts as body.)
fn through(slices: &[Vec<Ring>], cuts: &[f64], off: f64) -> Vec<EnvelopeBand> {
    let has = |k: Option<usize>, ring: &Ring| {
        let is_thick = |k: &usize| *k < slices.len() && cuts[k + 1] - cuts[*k] >= 2.0 * off;
        let rings = k.filter(is_thick).and_then(|k| slices.get(k));
        rings.is_some_and(|all| all.iter().any(|r| r[0] <= ring[0] && ring[1] <= r[1]))
    };
    let mut bands: Vec<EnvelopeBand> = Vec::new();
    for (k, rings) in slices.iter().enumerate() {
        for ring in rings {
            let beyond = |there: bool| if there { off } else { -off };
            let z0 = cuts[k] - beyond(has(k.checked_sub(1), ring));
            let z1 = cuts[k + 1] + beyond(has(Some(k + 1), ring));
            let is_same = |b: &&mut EnvelopeBand| [b.r_in, b.r] == *ring && b.z1 >= z0;
            match bands.iter_mut().rev().find(is_same) {
                Some(below) => below.z1 = z1,
                None => bands.push(EnvelopeBand {
                    z0,
                    z1,
                    r: ring[1],
                    r_in: ring[0],
                }),
            }
        }
    }
    bands.retain(|b| b.z1 - b.z0 > SAME_CUT);
    bands
}

/// Makes one of those that overlap or touch, in order.
fn merge(all: &mut Vec<Ring>) {
    all.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut out: Vec<Ring> = Vec::new();
    for &[from, to] in all.iter() {
        match out.last_mut() {
            Some(last) if from <= last[1] => last[1] = last[1].max(to),
            _ => out.push([from, to]),
        }
    }
    *all = out;
}

/// The rings of the slices as bands: slices on each other with the same rings are one.
fn stacked(slices: impl Iterator<Item = (f64, f64, Vec<Ring>)>) -> Vec<EnvelopeBand> {
    let mut out: Vec<(f64, f64, Vec<Ring>)> = Vec::new();
    for (z0, z1, rings) in slices {
        match out.last_mut() {
            Some((_, end, last)) if *end == z0 && *last == rings => *end = z1,
            _ => out.push((z0, z1, rings)),
        }
    }
    let bands = out.into_iter().flat_map(|(z0, z1, rings)| {
        rings
            .into_iter()
            .map(move |[r_in, r]| EnvelopeBand { z0, z1, r, r_in })
    });
    bands.collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collide::CollisionMesh;
    use std::sync::Arc;

    /// Numbers from 0 to 1, always the same ones.
    struct Dice(u64);

    impl Dice {
        fn roll(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        fn between(&mut self, from: f64, to: f64) -> f64 {
            from + (to - from) * self.roll()
        }

        /// The same with each order of magnitude as likely.
        fn of_any_size(&mut self, from: f64, to: f64) -> f64 {
            self.between(from.ln(), to.ln()).exp()
        }
    }

    /// A box with one corner in its own origin, and where that is.
    #[derive(Clone, Copy)]
    struct Block {
        size: [f64; 3],
        at: Transform,
    }

    impl Block {
        fn corner(&self, k: usize) -> [f64; 3] {
            let own = [0, 1, 2].map(|i| self.size[i] * ((k >> i) & 1) as f64);
            self.at.apply(own)
        }

        /// How deep the point is in it, negative outside.
        fn depth(&self, p: [f64; 3]) -> f64 {
            let own = self.at.inverse().apply(p);
            let each = (0..3).map(|i| own[i].min(self.size[i] - own[i]));
            each.fold(f64::INFINITY, f64::min)
        }
    }

    /// The faces of a box by its corners, wound outward.
    const FACES: [[usize; 4]; 6] = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];

    fn mesh(blocks: &[Block]) -> MeshInstance {
        let corners = blocks.iter().flat_map(|b| (0..8).map(|k| b.corner(k)));
        let positions: Vec<[f64; 3]> = corners.collect();
        let mut triangles = Vec::new();
        for (b, face) in (0..blocks.len()).flat_map(|b| FACES.map(|f| (b, f))) {
            let [p, q, r, s] = face.map(|k| (8 * b + k) as u32);
            triangles.extend([[p, q, r], [p, r, s]]);
        }
        let mesh = CollisionMesh::new(&positions, &triangles, 0.0).expect("closed");
        MeshInstance {
            mesh: Arc::new(mesh),
            pose: Transform::IDENTITY,
        }
    }

    /// How far (mm) a point may be outside of all bands, along the axis and across it.
    const BESIDE: [f64; 2] = [2.1e-6, 2.5e-5];

    fn has(bands: &[EnvelopeBand], [r, z]: [f64; 2], [up, out]: [f64; 2]) -> bool {
        bands
            .iter()
            .any(|b| b.z0 - up <= z && z <= b.z1 + up && b.r_in - out <= r && r <= b.r + out)
    }

    fn hub_with_fin(thick: f64) -> [Block; 2] {
        let fin = Transform::translation(0.0, -1.0, 8.0);
        let hub = Transform::translation(-3.0, -3.0, 0.0);
        [([6.0, 6.0, 8.0], hub), ([30.0, 2.0, thick], fin)].map(|(size, at)| Block { size, at })
    }

    // Value: protects=a turned body takes up at least all that its thinnest fin reaches: a post on the other side of the axis is
    // measured against that; fails_when=two cuts nearer than they are told apart lose what is between them; why_new=a fin of less than
    // a millionth of a millimetre left no trace; seam=none; no_claim=how a kernel builds so thin a ring
    #[test]
    fn a_fin_as_thin_as_two_cuts_are_apart_is_in_the_envelope() {
        for thick in [5e-8, 8e-7, 1e-6, 3e-6, 1e-3] {
            let [most, _] = outlines(&mesh(&hub_with_fin(thick)), &Transform::IDENTITY);
            assert!(has(&most, [29.9, 8.0], BESIDE), "{thick}: {most:?}");
            // (And only there.)
            assert!(!has(&most, [29.9, 7.999], [0.0; 2]), "{thick}: {most:?}");
            assert!(!has(&most, [29.9, 8.002], [0.0; 2]), "{thick}: {most:?}");
        }
    }

    // Value: protects=against random bodies of blocks and fins in every position, from a hair to a hand wide, some with faces a hair
    // apart: no point of an edge or a face is outside of the envelope at its own height, and what is said to be there at every angle
    // is in a block at each of 40; fails_when=a slice loses a part of the surface, or a ring beside the axis counts as body;
    // why_new=the envelope was compared with bodies of revolution only; seam=none; no_claim=how much larger it is
    #[test]
    fn random_blocks_are_in_their_envelope_and_have_their_core_at_every_angle() {
        let dice = &mut Dice(0x9e37_79b9_7f4a_7c15);
        let mut cores = 0;
        for round in 0..400 {
            let mut blocks = Vec::new();
            let mut top = 0.0;
            for _ in 0..1 + (dice.roll() * 5.0) as usize {
                let mut size = [0; 3].map(|_| dice.between(2.0, 30.0));
                let thin = (dice.roll() * 4.0) as usize;
                if thin < 3 {
                    size[thin] = dice.of_any_size(1e-7, 1.0);
                }
                let [x, y] = [0; 2].map(|_| dice.between(-20.0, 4.0));
                let turned = Transform::rotation(0.0, 0.0, 1.0, dice.between(0.0, 6.0));
                let mut at = turned.map(|t| t.compose(&Transform::translation(x, y, top)));
                if dice.roll() < 0.3 {
                    let [a, b, c] = [0; 3].map(|_| dice.between(-1.0, 1.0));
                    let tilt = dice.of_any_size(1e-8, 3.0);
                    let tilt = Transform::rotation(a, b, c + 1e-3, tilt);
                    at = at.zip(tilt).map(|(at, tilt)| tilt.compose(&at));
                }
                let at = at.expect("a rotation");
                blocks.push(Block { size, at });
                // The next one on this one, a hair above, or somewhere.
                top += match (dice.roll() * 3.0) as usize {
                    0 => size[2],
                    1 => size[2] + dice.of_any_size(1e-8, 1e-4),
                    _ => dice.between(-20.0, 20.0),
                };
            }
            let axis = Transform::translation(dice.between(-3.0, 3.0), 0.0, 0.0);
            let [most, least] = outlines(&mesh(&blocks), &axis);
            for (block, face) in blocks.iter().flat_map(|b| FACES.map(|f| (b, f))) {
                for k in 0..4 {
                    let [p, q, r] = [k, (k + 1) % 4, (k + 2) % 4].map(|k| block.corner(face[k]));
                    let (along, across) = (dice.roll(), dice.roll());
                    // The corner, a point of the edge from it, and one of the face.
                    for (s, t) in [(0.0, 0.0), (along, 0.0), (along, across)] {
                        let p = [0, 1, 2].map(|i| p[i] + s * (q[i] - p[i]) + t * (r[i] - q[i]));
                        let own = axis.inverse().apply(p);
                        let at = [own[0].hypot(own[1]), own[2]];
                        assert!(has(&most, at, BESIDE), "{round}: {at:?} in {most:?}");
                    }
                }
            }
            for band in &least {
                cores += 1;
                for _ in 0..40 {
                    let r = dice.between(band.r_in, band.r);
                    let (angle, z) = (dice.between(0.0, 7.0), dice.between(band.z0, band.z1));
                    let p = axis.apply([r * angle.cos(), r * angle.sin(), z]);
                    let is_in = blocks.iter().any(|b| b.depth(p) >= -BESIDE[1]);
                    assert!(is_in, "{round}: {p:?} of {band:?}");
                }
            }
        }
        assert!(cores > 100, "{cores}");
    }
}
