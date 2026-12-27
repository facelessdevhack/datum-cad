//! The triangles of a body as one closed surface: along each edge all faces have the same points, a slit between two
//! edges is filled, and each side of a triangle has one beside it that runs the other way.
//!
//! The mesher gives each face points of its own on an edge. They are in the same places, but where the faces lie in frames
//! of their own the last digits differ, and a file has these digits near 0. And it leaves a face without triangles that is
//! a sliver between two edges which meet within their tolerance: no hole, but the points of the two edges are not the same.

use std::collections::BTreeMap;

use occt_gp::Pnt;
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum};

use crate::error::Answer;
use crate::meshed::{triangles_of, Triangles, GAP, MANY_SIDES};

/// A side of a triangle, by its corners, as it runs round the triangle.
pub(crate) type Way = (u32, u32);

/// The corners that are one point: by corner another one of these, itself at the first of them.
pub(crate) struct Same(Vec<u32>);

impl Same {
    /// `count` corners, each one point.
    pub(crate) fn new(count: usize) -> Same {
        Same((0..count as u32).collect())
    }

    pub(crate) fn first(&mut self, mut n: u32) -> u32 {
        while self.0[n as usize] != n {
            work::tick();
            let next = self.0[n as usize];
            self.0[n as usize] = self.0[next as usize];
            n = next;
        }
        n
    }

    pub(crate) fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.first(a), self.first(b));
        self.0[a.max(b) as usize] = a.min(b);
    }
}

/// The triangles of all faces of `s`, and how many of their sides have none beside them, with the middle of the first of
/// these. The outline of a sheet does not count.
pub(crate) fn closed_triangles_of(s: &Shape) -> Answer<(Triangles, Option<(usize, Pnt)>)> {
    let mut out = triangles_of(s)?;
    let mut same = Same::new(out.corners.len());
    let outline = join_along_edges(s, &mut same);
    for n in 0..out.corners.len() {
        work::tick();
        out.corners[n] = out.corners[same.first(n as u32) as usize];
    }
    let mut ways = Vec::with_capacity(3 * out.triangles.len());
    for t in &out.triangles {
        work::tick();
        let [a, b, c] = t.map(|n| same.first(n));
        ways.extend([(a, b), (b, c), (c, a)]);
    }
    let mut open = alone(ways);
    if open.is_empty() {
        return Ok((out, None));
    }
    let mut outline: Vec<Way> = outline
        .into_iter()
        .map(|(a, b)| (same.first(a), same.first(b)))
        .flat_map(|(a, b)| [(a, b), (b, a)])
        .collect();
    outline.sort_unstable();
    open.retain(|way| outline.binary_search(way).is_err());
    let filled = fill(&out.corners, &mut open);
    // (They are of no face in particular: of the last, so that the faces stay in their order.)
    let last = out.faces.last().copied().unwrap_or(0);
    out.triangles.extend(filled);
    out.faces.resize(out.triangles.len(), last);
    let first = open.first().map(|&(a, b)| {
        let [a, b] = [a, b].map(|n| out.corners[n as usize].xyz());
        (open.len(), Pnt::from_xyz((a + b) * 0.5))
    });
    Ok((out, first))
}

/// Makes the points that the faces of `s` have on an edge one each. The sides on edges at which a surface ends.
fn join_along_edges(s: &Shape, same: &mut Same) -> Vec<Way> {
    let mut edges = IndexedMapOfShape::default();
    // By edge its points in the first face, and how many faces run along it forwards less those that run backwards.
    let mut known: Vec<(Vec<u32>, i32)> = Vec::new();
    let mut base = 0;
    for face in Explorer::find(s, ShapeEnum::Face) {
        work::tick();
        let (mesh, at) = tool::triangulation(&Face::from_shape_unchecked(face.clone()));
        for edge in Explorer::find(&face, ShapeEnum::Edge) {
            work::tick();
            let k = edges.add(&edge) - 1;
            if k == known.len() {
                known.push((Vec::new(), 0));
            }
            known[k].1 += match edge.orientation() {
                Orientation::Forward => 1,
                Orientation::Reversed => -1,
                _ => 0,
            };
            let edge = Edge::from_shape_unchecked(edge);
            let Some(line) = tool::polygon_on_triangulation(&edge, mesh.as_ref(), &at) else {
                continue;
            };
            let points: Vec<u32> = line.nodes.iter().map(|&n| base + n as u32 - 1).collect();
            if tool::degenerated(&edge) {
                points.windows(2).for_each(|n| same.join(n[0], n[1]));
            } else if known[k].0.is_empty() {
                known[k].0 = points;
            } else if known[k].0.len() == points.len() {
                for (&a, &b) in known[k].0.iter().zip(&points) {
                    work::tick();
                    same.join(a, b);
                }
            }
        }
        base += mesh.map_or(0, |mesh| mesh.read().nodes.len()) as u32;
    }
    let ends = known.iter().filter(|(_, runs)| *runs != 0);
    ends.flat_map(|(points, _)| points.windows(2).map(|n| (n[0], n[1])))
        .collect()
}

/// Those of `ways` that have none that runs back, sorted.
pub(crate) fn alone(ways: Vec<Way>) -> Vec<Way> {
    let mut sides: Vec<(Way, bool)> = ways
        .into_iter()
        .filter(|(a, b)| a != b)
        .map(|(a, b)| ((a.min(b), a.max(b)), a < b))
        .collect();
    sides.sort_unstable();
    let mut out = Vec::new();
    for uses in sides.chunk_by(|a, b| a.0 == b.0) {
        work::tick();
        let (a, b) = uses[0].0;
        let up = uses.iter().filter(|side| side.1).count();
        let down = uses.len() - up;
        let way = if up > down { (a, b) } else { (b, a) };
        out.extend(std::iter::repeat_n(way, up.abs_diff(down)));
    }
    out.sort_unstable();
    out
}

// ---- slits ---------------------------------------------------------------------------------------------

/// Triangles for the slits that the sides `open` go round. What stays in `open` goes round a hole wider than `GAP`.
fn fill(corners: &[Pnt], open: &mut Vec<Way>) -> Vec<[u32; 3]> {
    let mut out = Vec::new();
    if open.len() > MANY_SIDES {
        return out;
    }
    let mut rings = rings_of(open);
    while let Some(ring) = rings.pop() {
        work::tick();
        let mut filled = triangles_in(corners, &ring);
        if filled.is_none() && !rings.is_empty() {
            // A slit all the way round something has two rings.
            let (k, both) = with_nearest(corners, &ring, &rings);
            filled = triangles_in(corners, &both);
            if filled.is_some() {
                rings.swap_remove(k);
            }
        }
        match filled {
            Some(triangles) => out.extend(triangles),
            None => open.extend((0..ring.len()).map(|k| (ring[(k + 1) % ring.len()], ring[k]))),
        }
    }
    open.sort_unstable();
    out
}

/// The rings that the sides `open` make, which are taken out of these, as the triangles that are missing run round them.
fn rings_of(open: &mut Vec<Way>) -> Vec<Vec<u32>> {
    let mut next: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for (a, b) in open.drain(..) {
        next.entry(b).or_default().push(a);
    }
    let mut rings = Vec::new();
    while let Some((&start, _)) = next.first_key_value() {
        let mut line = vec![start];
        loop {
            work::tick();
            let at = line[line.len() - 1];
            let Some(to) = next.get_mut(&at).and_then(Vec::pop) else {
                break;
            };
            match line.iter().position(|&n| n == to) {
                Some(k) => rings.push(line.split_off(k)),
                None => {
                    line.push(to);
                    continue;
                }
            }
            line.push(to);
        }
        next.retain(|_, to| !to.is_empty());
        // (A line that ends goes round nothing.)
        open.extend(line.windows(2).map(|n| (n[1], n[0])));
    }
    rings
}

/// `ring` with that of `rings` that comes nearest to it as one, there and back between the two nearest points.
fn with_nearest(corners: &[Pnt], ring: &[u32], rings: &[Vec<u32>]) -> (usize, Vec<u32>) {
    let mut best = (f64::INFINITY, 0, 0, 0);
    for (k, other) in rings.iter().enumerate() {
        for (j, &b) in other.iter().enumerate() {
            work::ticks(ring.len() / 16 + 1);
            for (i, &a) in ring.iter().enumerate() {
                let off = corners[a as usize].square_distance(&corners[b as usize]);
                if off < best.0 {
                    best = (off, k, i, j);
                }
            }
        }
    }
    let (_, k, i, j) = best;
    let round = |ring: &[u32], from: usize| -> Vec<u32> {
        (0..=ring.len())
            .map(|n| ring[(from + n) % ring.len()])
            .collect()
    };
    (k, [round(ring, i), round(&rings[k], j)].concat())
}

/// The triangles that fill the ring, the shortest cut first. None where one of them would be wider than a slit.
fn triangles_in(corners: &[Pnt], ring: &[u32]) -> Option<Vec<[u32; 3]>> {
    let mut ring = ring.to_vec();
    let mut out = Vec::with_capacity(ring.len());
    while ring.len() > 2 {
        work::ticks(ring.len() / 16 + 1);
        let count = ring.len();
        let ear = |k: usize| [ring[k], ring[(k + 1) % count], ring[(k + 2) % count]];
        let cut = |k: usize| {
            let [a, b, c] = ear(k).map(|n| corners[n as usize].xyz());
            let sides = [b - a, c - b, a - c].map(|side| side.modulus());
            let longest = sides.into_iter().fold(0.0, f64::max);
            let thin = (b - a).crossed(c - a).modulus() <= 2.0 * GAP * longest;
            thin.then_some((sides[2], k))
        };
        let (_, k) = (0..count)
            .filter_map(cut)
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        let [a, b, c] = ear(k);
        if a != b && b != c && c != a {
            out.push([a, b, c]);
        }
        ring.remove((k + 1) % count);
    }
    Some(out)
}
