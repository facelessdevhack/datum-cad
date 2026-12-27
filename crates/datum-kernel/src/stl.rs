//! STL files, read: triangles, each a plane face.
//!
//! The kernel has a reader that passes over what it cannot read. Here a file that ends too early, or holds anything
//! else, is an error: nobody would see that a part of the body is missing.

use std::collections::HashMap;

use occt_brepbuilder::make_shape_on_mesh;
use occt_gp::{precision, Pnt, XYZ};
use occt_parallel::work;
use occt_topo::poly::Triangulation;
use occt_topo::Shape;

use crate::closed::{alone, Same, Way};
use crate::error::{fail, Answer};

type Triangle = [[f64; 3]; 3];

/// The plane faces of an STL file. They share their edges, and are no solid. A triangle that is a line to the kernel's
/// tolerance has no face: a file that holds nothing else is read, and its body has no extent.
pub(crate) fn read(bytes: &[u8]) -> Answer<Shape> {
    crate::error::allow_for_bytes(bytes.len());
    let mesh = joined(&triangles(bytes)?);
    match make_shape_on_mesh(&mesh)? {
        Some(faces) => Ok(faces.into()),
        _ => fail!(whole "STL read failed: the file holds no triangle"),
    }
}

/// The triangles of a binary or a text file.
fn triangles(bytes: &[u8]) -> Answer<Vec<Triangle>> {
    // A binary file may begin like a text, with the word `solid`. Only its length tells for certain.
    let is_binary = block(bytes).is_some_and(|(_, rest)| rest.is_empty())
        || !bytes
            .windows(5)
            .any(|word| word.eq_ignore_ascii_case(b"facet"));
    if is_binary {
        binary(bytes)
    } else {
        text(bytes)
    }
}

/// The records of the first binary block, and what comes behind them. Nothing where the file ends before.
fn block(bytes: &[u8]) -> Option<(&[u8], &[u8])> {
    let (head, rest) = bytes.split_at_checked(84)?;
    let count = u32::from_le_bytes(head[80..].try_into().ok()?);
    rest.split_at_checked(usize::try_from(count).ok()?.checked_mul(50)?)
}

fn binary(mut bytes: &[u8]) -> Answer<Vec<Triangle>> {
    let mut out = Vec::new();
    // Some files are several of them, one behind the other.
    while !bytes.trim_ascii().is_empty() {
        work::tick();
        let Some((records, rest)) = block(bytes) else {
            fail!(whole "STL read failed: the file ends before the last of its triangles");
        };
        for record in records.as_chunks::<50>().0 {
            work::tick();
            // (The first three numbers are the normal, which the corners tell better.)
            let number = |k: usize| {
                let at = 12 + 4 * k;
                f32::from_le_bytes([record[at], record[at + 1], record[at + 2], record[at + 3]])
            };
            let corner = |c: usize| std::array::from_fn(|k| f64::from(number(3 * c + k)));
            out.push(sound([corner(0), corner(1), corner(2)])?);
        }
        bytes = rest;
    }
    Ok(out)
}

/// `solid name`, then for each triangle `facet normal x y z`, `outer loop`, three times `vertex x y z`, `endloop` and
/// `endfacet`, then `endsolid name`: a line for each. There may be several solids.
fn text(bytes: &[u8]) -> Answer<Vec<Triangle>> {
    let mut out = Vec::new();
    let mut corners: Option<Vec<[f64; 3]>> = None;
    let mut ended = false;
    for (number, line) in (1..).zip(bytes.split(|b| *b == b'\n')) {
        work::tick();
        let line = String::from_utf8_lossy(line);
        let mut words = line.split_whitespace();
        let Some(first) = words.next() else {
            continue;
        };
        ended = false;
        match (first.to_ascii_lowercase().as_str(), &mut corners) {
            ("facet", None) => corners = Some(Vec::new()),
            ("outer" | "endloop", Some(_)) => {}
            ("vertex", Some(corners)) => {
                let place: Vec<f64> = words.filter_map(|w| w.parse().ok()).collect();
                let Ok(place) = <[f64; 3]>::try_from(place) else {
                    fail!(whole "STL read failed: line {number} is no corner of a triangle");
                };
                corners.push(place);
            }
            ("endfacet", Some(three)) => {
                let Ok(triangle) = Triangle::try_from(std::mem::take(three)) else {
                    fail!(whole "STL read failed: the facet that ends in line {number} is no triangle");
                };
                out.push(sound(triangle)?);
                corners = None;
            }
            ("solid", None) => {}
            ("endsolid", None) => ended = true,
            // (Whatever the first line says is the name.)
            _ if number == 1 => {}
            _ => fail!(whole "STL read failed: line {number} does not belong there"),
        }
    }
    if !ended {
        fail!(whole "STL read failed: the file ends before its last solid does");
    }
    Ok(out)
}

fn sound(triangle: Triangle) -> Answer<Triangle> {
    if !triangle.iter().flatten().all(|x| x.is_finite()) {
        fail!(whole "STL read failed: a corner of a triangle has a coordinate that is no number");
    }
    Ok(triangle)
}

/// Corners no farther apart than this (mm) in each direction may be one, whatever the size of the body.
const SAME_CORNER: f64 = 1e-5;

/// The same for each mm of the largest coordinate of a file: a step of a number with seven digits, which is up to nine
/// steps of a 32-bit number. The digits of a file cannot tell two walls apart that are nearer than this: where the rim of
/// such a wall has a side without one beside it, its corners on both sides may become one.
const STEP: f64 = 9.0 * f32::EPSILON as f64;

/// The triangles with one corner for all that are one but for the last digits of the file, wherever these stand in it.
///
/// Only at a side of a triangle that has none beside it two places may be one: a small triangle or a thin wall whose sides
/// all have their neighbours stays as it is. And they are joined no farther apart than closes the surface. All that
/// become one lie within the limit, whatever lies between them.
fn joined(triangles: &[Triangle]) -> Triangulation {
    let (places, triangles) = places_of(triangles);
    let mut one = Joined {
        same: Same::new(places.len()),
        boxes: places.iter().map(|p| [*p; 2]).collect(),
        places,
    };
    // What is nearer than this is one place to the kernel, everywhere.
    let near = precision::confusion();
    one.join_near((0..one.places.len() as u32).collect(), near, near);
    let numbers = one.places.iter().flatten();
    let largest = numbers.fold(0.0, |most: f64, x| most.max(x.abs()));
    let farthest = SAME_CORNER.max(STEP * largest);
    // (A triangle without area closes a line, and is no reason to move a corner.)
    let mut of_surface = vec![false; one.places.len()];
    for t in &triangles {
        work::tick();
        if !is_line(t.map(|n| one.at(n))) {
            t.iter()
                .for_each(|&n| of_surface[one.same.first(n) as usize] = true);
        }
    }
    let sides = triangles
        .iter()
        .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)]);
    let mut open = alone_once(sides, &mut one.same);
    for halved in (0..7).rev() {
        work::tick();
        let mut ends: Vec<u32> = open.iter().flat_map(|&(a, b)| [a, b]).collect();
        ends.retain(|&n| of_surface[n as usize]);
        ends.sort_unstable();
        ends.dedup();
        one.join_near(ends, farthest / f64::from(1 << halved), farthest);
        // (The sides that have one beside them keep it, whatever is joined.)
        open = alone_once(open.into_iter(), &mut one.same);
    }
    let mut mesh = Triangulation::default();
    let mut number = vec![0; one.places.len()];
    for t in triangles {
        work::tick();
        let corners = t.map(|n| {
            let n = one.same.first(n) as usize;
            if number[n] == 0 {
                mesh.nodes.push(Pnt::from_xyz(one.at(n as u32)));
                number[n] = mesh.nodes.len();
            }
            number[n]
        });
        let [a, b, c] = corners;
        if a != b && b != c && c != a {
            mesh.triangles.push(corners);
        }
    }
    without_lines(&mut mesh);
    mesh
}

/// Whether a triangle is as flat as a line, or less (as `make_shape_on_mesh` sees it).
fn is_line([a, b, c]: [XYZ; 3]) -> bool {
    let (ab, bc) = (b - a, c - b);
    ab.crossed(bc).modulus() <= precision::confusion() * (ab.modulus() * bc.modulus())
}

/// The places of all corners, each once, and by triangle the numbers of its three. The least place is the first, whatever
/// the order of the triangles.
fn places_of(triangles: &[Triangle]) -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
    let corners = triangles.iter().flatten().enumerate();
    // (0 and -0 are one place.)
    let mut corners: Vec<([f64; 3], usize)> =
        corners.map(|(k, p)| (p.map(|x| x + 0.0), k)).collect();
    corners.sort_unstable_by(|(p, j), (q, k)| {
        let [x, y, z] = [0, 1, 2].map(|i| p[i].total_cmp(&q[i]));
        x.then(y).then(z).then(j.cmp(k))
    });
    let mut places: Vec<[f64; 3]> = Vec::new();
    let mut out = vec![[0; 3]; triangles.len()];
    for (p, k) in corners {
        work::tick();
        if places.last() != Some(&p) {
            places.push(p);
        }
        out[k / 3][k % 3] = places.len() as u32 - 1;
    }
    (places, out)
}

/// Those of `sides` that have none that runs back, once the corners in `same` are one.
fn alone_once(sides: impl Iterator<Item = Way>, same: &mut Same) -> Vec<Way> {
    alone(sides.map(|(a, b)| (same.first(a), same.first(b))).collect())
}

/// The places of a file, and which of them are one.
struct Joined {
    places: Vec<[f64; 3]>,
    same: Same,
    /// By the first of those that are one, the box around all of them.
    boxes: Vec<[[f64; 3]; 2]>,
}

impl Joined {
    fn at(&self, n: u32) -> XYZ {
        let [x, y, z] = self.places[n as usize];
        XYZ::new(x, y, z)
    }

    /// Makes those of `corners` one that no gap wider than `near` parts, in any direction. But where all that would be one
    /// then are farther apart than `farthest` in a direction they stay: they are the corners of something small.
    ///
    /// They are divided at the gaps, in one direction after the other, until there is none. So neither the work nor what
    /// is remembered depends on how many lie close together.
    fn join_near(&mut self, mut corners: Vec<u32>, near: f64, farthest: f64) {
        // (Each time costs a sort. Mostly three or four are enough, and what still hangs together then may do so.)
        const TIMES: usize = 48;
        // Parts of the list, how many times each was divided, and in how many directions, up to the last one, it has no gap.
        let mut parts = vec![(0..corners.len(), 0, 0)];
        while let Some((part, times, whole)) = parts.pop() {
            work::ticks(part.len() + 1);
            let there = &mut corners[part.clone()];
            if there.len() < 2 {
                continue;
            }
            if whole == 3 || times == TIMES {
                self.join(there, farthest);
                continue;
            }
            let along = |n: u32| self.places[n as usize][times % 3];
            there.sort_unstable_by(|&a, &b| along(a).total_cmp(&along(b)).then(a.cmp(&b)));
            let mut end = part.start;
            for piece in there.chunk_by(|&a, &b| along(b) - along(a) <= near) {
                work::tick();
                let piece = end..end + piece.len();
                end = piece.end;
                let whole = if piece == part { whole + 1 } else { 1 };
                parts.push((piece, times + 1, whole));
            }
        }
    }

    /// Makes `corners`, each the first of its own, one if all are within `farthest`.
    fn join(&mut self, corners: &[u32], farthest: f64) {
        let mut around = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        let mut first = corners[0];
        for &n in corners {
            work::tick();
            let [low, high] = self.boxes[n as usize];
            around[0] = [0, 1, 2].map(|i| around[0][i].min(low[i]));
            around[1] = [0, 1, 2].map(|i| around[1][i].max(high[i]));
            first = first.min(n);
        }
        if (0..3).all(|i| around[1][i] - around[0][i] <= farthest) {
            corners.iter().for_each(|&n| self.same.join(first, n));
            self.boxes[first as usize] = around;
        }
    }
}

/// Gives the triangles that are as flat as a line to those beside them. A mesh has such a triangle where the line of one
/// face has a corner that the line of the next has not, and without its face the surface would be open there. The
/// triangle on its longest side is divided at the corner over that side, and the two have the same outline as before.
fn without_lines(mesh: &mut Triangulation) {
    let long = |t: [usize; 3], k: usize| {
        mesh.nodes[t[k] - 1].square_distance(&mesh.nodes[t[(k + 1) % 3] - 1])
    };
    // The triangle turned so that its longest side is the last, when it is flat.
    let flat = |t: [usize; 3]| {
        let k = (0..3).max_by(|&j, &k| long(t, j).total_cmp(&long(t, k)));
        let k = k.unwrap_or(2);
        is_line(t.map(|n| mesh.nodes[n - 1].xyz())).then(|| [t[(k + 1) % 3], t[(k + 2) % 3], t[k]])
    };
    let mut lines: Vec<usize> = (0..mesh.triangles.len())
        .filter(|&k| flat(mesh.triangles[k]).is_some())
        .collect();
    if lines.is_empty() {
        return;
    }
    let mut triangles: Vec<Option<[usize; 3]>> = mesh.triangles.iter().copied().map(Some).collect();
    let ways = |[a, b, c]: [usize; 3]| [(a, b), (b, c), (c, a)];
    // By side, as it runs round a triangle, the triangles that have it.
    let mut on: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (k, &t) in mesh.triangles.iter().enumerate() {
        work::tick();
        for way in ways(t) {
            on.entry(way).or_default().push(k);
        }
    }
    // (Each division leaves one line less, or moves it on to the next triangle.)
    let mut left = 16 * lines.len();
    while let (Some(k), true) = (lines.pop(), left > 0) {
        work::tick();
        left -= 1;
        let Some([a, b, c]) = triangles[k].and_then(flat) else {
            continue;
        };
        let beside = on.get(&(a, c)).into_iter().flatten();
        let Some(&other) = beside.filter(|&&n| n != k).min() else {
            continue;
        };
        let Some(d) = triangles[other].and_then(|t| t.into_iter().find(|&n| n != a && n != c))
        else {
            continue;
        };
        for (n, t) in [(k, [a, b, c]), (other, [a, c, d])] {
            for way in ways(t) {
                on.entry(way).or_default().retain(|&m| m != n);
            }
        }
        // (Two that lie back to back are nothing.)
        let parts = [(k, [a, b, d]), (other, [b, c, d])];
        for (n, t) in parts {
            triangles[n] = (b != d).then_some(t);
            if b != d {
                for way in ways(t) {
                    on.entry(way).or_default().push(n);
                }
                lines.push(n);
            }
        }
    }
    mesh.triangles = triangles.into_iter().flatten().collect();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The corners and faces of a cube with sides of 2 mm.
    fn cube() -> Vec<Triangle> {
        let corner = |k: usize| [k & 1, (k >> 1) & 1, k >> 2].map(|x| 2.0 * x as f64);
        let sides = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let halves = |[a, b, c, d]: [usize; 4]| [[a, b, c], [a, c, d]];
        let all = sides.into_iter().flat_map(halves);
        all.map(|t| t.map(corner)).collect()
    }

    fn as_text(triangles: &[Triangle]) -> String {
        let vertex = |p: &[f64; 3]| format!("      vertex {:e} {:e} {:e}\n", p[0], p[1], p[2]);
        let facet = |t: &Triangle| {
            let corners: String = t.iter().map(vertex).collect();
            format!("  facet normal 0 0 0\n    outer loop\n{corners}    endloop\n  endfacet\n")
        };
        let facets: String = triangles.iter().map(facet).collect();
        format!("solid facet of a cube\n{facets}endsolid\n")
    }

    fn as_binary(head: &[u8], triangles: &[Triangle]) -> Vec<u8> {
        let mut out = head.to_vec();
        out.resize(80, b' ');
        out.extend((triangles.len() as u32).to_le_bytes());
        for t in triangles {
            work::tick();
            out.extend([0; 12]);
            t.iter()
                .flatten()
                .for_each(|x| out.extend((*x as f32).to_le_bytes()));
            out.extend([0; 2]);
        }
        out
    }

    #[test]
    fn a_text_and_a_binary_file_hold_the_same_triangles() {
        let cube = cube();
        for bytes in [
            as_text(&cube).into_bytes(),
            as_binary(b"solid facet", &cube),
        ] {
            assert_eq!(triangles(&bytes).unwrap(), cube);
        }
        // Two solids in one file.
        for bytes in [as_text(&cube).into_bytes(), as_binary(b"", &cube)] {
            assert_eq!(triangles(&bytes.repeat(2)).unwrap().len(), 24);
        }
        let upper = as_text(&cube).to_uppercase();
        assert_eq!(triangles(upper.as_bytes()).unwrap(), cube);
    }

    #[test]
    fn faces_share_their_corners_and_edges() {
        let mesh = joined(&cube());
        assert_eq!((mesh.nodes.len(), mesh.triangles.len()), (8, 12));
        // 0 and -0 are one place.
        let flat = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let up = [[1.0, 0.0, 0.0], [-0.0, 0.0, 0.0], [0.0, 0.0, -1.0]];
        assert_eq!(joined(&[flat, up]).nodes.len(), 4);
    }

    /// Numbers from 0 to 1 that look random.
    fn numbers() -> impl FnMut() -> f64 {
        let mut last = 134_u64;
        move || {
            last = last.wrapping_mul(6364136223846793005);
            last = last.wrapping_add(1442695040888963407);
            (last >> 33) as f64 / (1_u64 << 31) as f64
        }
    }

    /// Triangles that hang on nothing, each with one corner in the same heap.
    #[test]
    fn what_becomes_one_lies_within_the_limit() {
        let mut next = numbers();
        for round in 0..400 {
            work::tick();
            let count = 2 + round % 40;
            // (The largest coordinate is that of one of the other corners.)
            let limit = STEP * 1010.0;
            let wide = [0.5, 1.0, 2.0, 4.0, 8.0][round % 5] * limit;
            let mut around = |k: usize| {
                let turn = k as f64 / count as f64;
                let [y, z] = [turn, turn + 0.4 / count as f64].map(|t| (6.0 * t).sin_cos());
                let heap = [1000.0 + wide * next(), wide * next(), wide * next()];
                [heap, [1010.0, y.0, y.1], [1010.0, z.0, z.1]]
            };
            let loose: Vec<Triangle> = (0..count).map(&mut around).collect();
            let mesh = joined(&loose);
            assert_eq!(mesh.triangles.len(), count);
            let mut boxes = vec![[[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]]; mesh.nodes.len()];
            for (t, read) in loose.iter().zip(&mesh.triangles) {
                for (p, n) in t.iter().zip(read) {
                    work::tick();
                    let [low, high] = &mut boxes[n - 1];
                    for i in 0..3 {
                        (low[i], high[i]) = (low[i].min(p[i]), high[i].max(p[i]));
                    }
                }
            }
            for [low, high] in boxes {
                let spans = [0, 1, 2].map(|i| (high[i] - low[i]) / limit);
                assert!(spans.iter().all(|x| *x <= 1.0 + 1e-9), "{round}: {spans:?}");
            }
        }
    }

    /// Thousands of corners a few steps of a number apart, all in one place or a little more than the limit apart.
    #[test]
    fn a_heap_of_corners_takes_no_more_work_than_a_mesh() {
        let mut next = numbers();
        const COUNT: usize = 30_000;
        for (wide, left) in [(6e-8, 1), (3e-6, 1), (9e-6, 1), (1e-3, COUNT), (0.1, COUNT)] {
            let mut place = || [wide * next(), wide * next(), wide * next()];
            let heap: Vec<Triangle> = (0..COUNT)
                .map(|_| [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], place()])
                .collect();
            let mesh = work::limited(200 * COUNT as u64, || joined(&heap));
            let Ok(mesh) = mesh else {
                panic!("{wide}: too much work");
            };
            assert_eq!(mesh.triangles.len(), COUNT, "{wide}");
            assert!(mesh.nodes.len() <= left + 2, "{wide}: {}", mesh.nodes.len());
        }
    }

    #[test]
    fn a_file_that_is_cut_or_damaged_is_an_error() {
        let cube = cube();
        let text = as_text(&cube);
        for end in (1..text.len() - "endsolid\n".len()).step_by(7) {
            work::tick();
            assert!(triangles(&text.as_bytes()[..end]).is_err(), "cut at {end}");
        }
        let binary = as_binary(b"", &cube);
        for end in 1..binary.len() {
            work::tick();
            assert!(read(&binary[..end]).is_err(), "cut at {end}");
        }
        assert!(triangles(&[binary.clone(), b"more".to_vec()].concat()).is_err());
        let nan = text.replacen("2e0", "nan", 1);
        for wrong in [
            text.replacen("endfacet", "endfact", 1),
            text.replacen("2e0", "2e0x", 1),
            text.replacen("2e0", "", 1),
            text.replacen("facet normal", "facette", 1),
            nan,
        ] {
            assert!(triangles(wrong.as_bytes()).is_err(), "{wrong}");
        }
        for nothing in [&b""[..], b"solid\nendsolid\n", b"solid\n"] {
            assert!(read(nothing).is_err());
        }
    }

    #[test]
    fn a_triangle_that_is_as_flat_as_a_line_is_read_and_has_no_face() {
        let sliver = [[50.0, 0.0, 0.0], [1050.0, 0.0, 0.0], [550.0, 3e-6, 0.0]];
        let body = read(as_text(&[sliver]).as_bytes()).unwrap();
        assert_eq!(body.nb_children(), 0);
    }

    /// The cube with corners on one side of some edges only, and flat triangles between these and the edges.
    #[test]
    fn a_line_of_a_triangle_gives_its_corners_to_the_next_one() {
        let mut cube = cube();
        let [a, b, c] = cube[0];
        let at = |t: f64| std::array::from_fn(|i| a[i] + t * (b[i] - a[i]));
        // Three triangles to the points in the side, and three lines that fill what is between them and the side.
        let points = [a, at(0.25), at(0.5), at(0.75), b];
        cube[0] = [points[0], points[1], c];
        cube.extend((1..4).map(|k| [points[k], points[k + 1], c]));
        cube.extend((1..4).map(|k| [points[k + 1], points[k], a]));
        let body = read(as_text(&cube).as_bytes()).unwrap();
        // The triangle beyond the side is four now.
        assert_eq!(body.nb_children(), 12 + 3 + 3);
        let mut edges = occt_topo::IndexedMapOfShape::default();
        occt_topo::top_exp::map_shapes(&body, occt_topo::ShapeEnum::Edge, &mut edges);
        assert_eq!(2 * edges.extent(), 3 * body.nb_children());
    }
}
