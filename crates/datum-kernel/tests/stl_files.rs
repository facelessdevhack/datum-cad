//! STL files: what is written reads back as the same closed body, and what others wrote is closed where its corners differ
//! by no more than their last digits.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use datum_kernel::{import_stl, new_ctx, Digests, OcctCtx, UniquePtr};

type Triangle = [[f64; 3]; 3];

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// Numbers that look random, the same ones each time.
struct Numbers(u64);

impl Numbers {
    fn next(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        self.0 >> 33
    }

    fn below(&mut self, n: usize) -> usize {
        self.next() as usize % n
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * (self.next() as f64 / (1_u64 << 31) as f64)
    }

    /// Of one that is round, or of any size.
    fn of(&mut self, round: &[f64], low: f64, high: f64) -> f64 {
        match self.below(2) {
            0 => round[self.below(round.len())],
            _ => self.between(low, high),
        }
    }
}

/// A body with its middle near the origin.
fn body(c: &mut UniquePtr<OcctCtx>, n: &mut Numbers) -> usize {
    let mut c = c.pin_mut();
    let sizes = [2.0, 5.0, 10.0, 20.0];
    let mut size = || n.of(&sizes, 1.5, 25.0);
    let (a, b, high) = (size(), size(), size());
    let (made, down) = match n.below(6) {
        0 => (c.as_mut().box3(a, b, high), [a, b, high]),
        1 => (c.as_mut().cylinder(a, high), [0.0, 0.0, high]),
        2 => (
            c.as_mut().cone(a, [0.0, 0.5 * a][n.below(2)], high),
            [0.0, 0.0, high],
        ),
        3 => (c.as_mut().sphere(a), [0.0; 3]),
        _ => {
            let corners = 3 + n.below(6);
            let turned = n.of(&[0.0], 0.0, PI);
            let at = |k: usize| 2.0 * PI * k as f64 / corners as f64 + turned;
            let points = (0..corners).map(at);
            let points: Vec<f64> = points
                .flat_map(|t| [0.5 * a * t.cos(), 0.5 * a * t.sin()])
                .collect();
            let outline = c.as_mut().profile(&points).unwrap();
            (c.as_mut().extrude(outline, high), [0.0, 0.0, high])
        }
    };
    let [x, y, z] = down.map(|x| -0.5 * x);
    c.translate(made.unwrap(), x, y, z).unwrap()
}

fn turned(c: &mut UniquePtr<OcctCtx>, h: usize, n: &mut Numbers) -> usize {
    let axes = [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.48, -0.6, 0.64],
    ];
    let [x, y, z] = axes[n.below(4)];
    let degrees = n.of(&[0.0, 30.0, 45.0, 60.0, 90.0, 180.0, 270.0], 0.0, 360.0);
    c.pin_mut()
        .rotate(h, x, y, z, degrees.to_radians())
        .unwrap()
}

fn moved(c: &mut UniquePtr<OcctCtx>, h: usize, n: &mut Numbers, far: f64) -> usize {
    let mut by = || n.of(&[0.0, 0.5 * far], -far, far);
    let (x, y, z) = (by(), by(), by());
    c.pin_mut().translate(h, x, y, z).unwrap()
}

/// A few bodies put together or cut from one another, somewhere. Nothing where the kernel refuses one of the steps.
fn design(c: &mut UniquePtr<OcctCtx>, n: &mut Numbers) -> Option<usize> {
    let mut whole = body(c, n);
    for _ in 0..n.below(4) {
        let tool = body(c, n);
        let tool = turned(c, tool, n);
        let tool = moved(c, tool, n, 10.0);
        let made = match n.below(3) {
            0 => c.pin_mut().fuse(whole, tool),
            _ => c.pin_mut().cut(whole, tool),
        };
        whole = made.ok()?;
    }
    let whole = turned(c, whole, n);
    let far = [0.0, 10.0, 300.0, 2000.0][n.below(4)];
    Some(moved(c, whole, n, far))
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|k| a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3])
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}

fn from(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|k| b[k] - a[k])
}

/// The volume and the area of triangles.
fn measured(mesh: &[Triangle]) -> (f64, f64) {
    let first = mesh[0][0];
    let across = |[a, b, c]: &Triangle| cross(from(*a, *b), from(*a, *c));
    let volume = mesh.iter().map(|t| dot(from(first, t[0]), across(t)) / 6.0);
    let area = mesh.iter().map(|t| dot(across(t), across(t)).sqrt() / 2.0);
    (volume.sum(), area.sum())
}

fn triangles(c: &mut UniquePtr<OcctCtx>, h: usize, within: f64) -> Result<Vec<Triangle>, String> {
    let (mut corners, mut out) = (Vec::new(), Vec::new());
    let made = c.pin_mut().triangulate(h, within, &mut corners, &mut out);
    made.map_err(|e| e.what().to_string())?;
    let (corners, _) = corners.as_chunks::<3>();
    let (three, _) = out.as_chunks::<3>();
    Ok(three
        .iter()
        .map(|t| t.map(|k| corners[k as usize]))
        .collect())
}

/// What is told of an STL file that was read.
#[derive(Debug)]
struct Told {
    volume: f64,
    area: f64,
    faces: f64,
    /// Sides that a triangle has alone, and others that do not cancel out.
    open: f64,
    through_itself: bool,
}

fn read(path: &str) -> Result<Told, String> {
    let mut c = ctx();
    let read = import_stl(c.pin_mut(), path).map_err(|e| e.what().to_string())?;
    let told = c.pin_mut().survey(read.handle);
    let told = told.map_err(|e| e.what().to_string())?;
    let last = &told[told.len() - 9..];
    Ok(Told {
        volume: told[0],
        area: told[1],
        faces: told[25],
        open: last[2] + last[3],
        through_itself: last[4] != 0.0,
    })
}

/// The file `name` with `text`, read.
fn read_text(name: &str, text: &str) -> Told {
    let path = std::env::temp_dir().join(format!("stl-files-{}-{name}.stl", std::process::id()));
    std::fs::write(&path, text).unwrap();
    let told = read(path.to_str().unwrap()).unwrap();
    std::fs::remove_file(path).unwrap();
    told
}

/// A text file with these triangles, every coordinate as `digits` writes it.
fn text_of(mesh: &[Triangle], mut digits: impl FnMut(f64) -> String) -> String {
    let mut text = "solid\n".to_string();
    for t in mesh {
        text += "facet normal 0 0 0\nouter loop\n";
        for p in t {
            let [x, y, z] = p.map(&mut digits);
            text += &format!("vertex {x} {y} {z}\n");
        }
        text += "endloop\nendfacet\n";
    }
    text + "endsolid\n"
}

/// How many sides of triangles in the text of an STL file have none beside them, by the digits that are written.
fn open_sides(text: &str) -> usize {
    let corners = text.lines().filter_map(|l| l.trim().strip_prefix("vertex"));
    let corners: Vec<&str> = corners.collect();
    let mut sides: BTreeMap<(&str, &str), i32> = BTreeMap::new();
    for &[p, q, r] in corners.as_chunks().0 {
        for (a, b) in [(p, q), (q, r), (r, p)] {
            *sides.entry((a.min(b), a.max(b))).or_default() += (a < b) as i32 - (b < a) as i32;
        }
    }
    sides.values().filter(|n| **n != 0).count()
}

/// How many random designs are made. (`DATUM_STL_ROUNDS=850` is what the issue had.)
fn rounds() -> usize {
    let more = std::env::var("DATUM_STL_ROUNDS").ok();
    more.and_then(|n| n.parse().ok()).unwrap_or(40)
}

/// The random designs, each with its number, how far its triangles may be from it, and these.
fn designs() -> impl Iterator<Item = (usize, UniquePtr<OcctCtx>, usize, f64, Vec<Triangle>)> {
    (0..rounds()).filter_map(|k| {
        let mut n = Numbers(k as u64 * 7919 + 134);
        let mut c = ctx();
        let h = design(&mut c, &mut n)?;
        if c.volume(h).unwrap() < 1e-3 {
            return None; // (nothing is left of it)
        }
        let within = [0.01, 0.05, 0.2][n.below(3)];
        let mesh = triangles(&mut c, h, within).unwrap_or_else(|e| panic!("{k}: {e}"));
        Some((k, c, h, within, mesh))
    })
}

/// Whether what was read is the closed body of `mesh` with no corner farther than `off` from its place.
fn is_body(told: &Told, mesh: &[Triangle], off: f64) -> bool {
    let (volume, area) = measured(mesh);
    let sides: f64 = sides(mesh).sum();
    told.open == 0.0
        && !told.through_itself
        && (told.volume - volume).abs() <= area * off + 1e-9 * volume
        && (told.area - area).abs() <= sides * off + 1e-9 * area
}

/// How long the sides of the triangles are.
fn sides(mesh: &[Triangle]) -> impl Iterator<Item = f64> + '_ {
    let ways = mesh.iter().flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)]);
    ways.map(|(a, b)| dot(from(a, b), from(a, b)).sqrt())
}

/// The largest coordinate.
fn farthest(mesh: &[Triangle]) -> f64 {
    let all = mesh.iter().flatten().flatten();
    all.fold(0.0, |most, x| most.max(x.abs()))
}

#[test]
fn a_design_is_read_back_from_its_file_as_the_same_closed_body() {
    let (mut wrong, mut count) = (Vec::new(), 0);
    for (k, c, h, within, mesh) in designs() {
        count += 1;
        let path = std::env::temp_dir().join(format!("stl-files-{}-{k}.stl", std::process::id()));
        let path = path.to_str().unwrap();
        c.write_stl(h, path, within).unwrap();
        let open = open_sides(&std::fs::read_to_string(path).unwrap());
        let told = read(path);
        std::fs::remove_file(path).unwrap();
        // (What the digits leave out, in each direction.)
        let off = match farthest(&mesh) {
            far if far < 1000.0 => 1e-6 * far,
            _ => 1e-6,
        };
        if open > 0 || !told.as_ref().is_ok_and(|told| is_body(told, &mesh, off)) {
            let right = measured(&mesh);
            wrong.push(format!(
                "{k}: {open} open sides, not {right:?} but {told:?}"
            ));
        }
    }
    println!("{count} designs");
    assert!(count > rounds() / 2 && wrong.is_empty(), "{wrong:#?}");
}

/// Each triangle has its corners a step of the last digit off, or not, as writers have them that round each face for
/// itself; and they come in any order.
#[test]
fn corners_that_differ_in_the_last_digits_are_one() {
    type Digits = fn(f64, f64) -> String;
    let ways: [(&str, Digits, f64); 4] = [
        (
            "the last bits",
            |x, by| format!("{:?}", x + by * 1e-14),
            0.0,
        ),
        (
            "32 bits",
            |x, by| {
                let near = x as f32;
                let step = f32::from_bits(near.abs().to_bits() + 1) - near.abs();
                format!("{:?}", near + by as f32 * step)
            },
            f64::from(f32::EPSILON),
        ),
        (
            "seven digits",
            |x, by| {
                let digit = 10_f64.powf(x.abs().max(1e-3).log10().floor() - 6.0);
                format!("{:.6e}", x + by * digit)
            },
            1e-6,
        ),
        ("six decimals", |x, by| format!("{:.6}", x + by * 1e-6), 0.0),
    ];
    let (mut wrong, mut count) = (Vec::new(), [0; 2]);
    for (k, .., mut mesh) in designs() {
        let mut n = Numbers(k as u64 + 1);
        let (most, shortest) = (farthest(&mesh), sides(&mesh).fold(f64::MAX, f64::min));
        let right = mesh.clone();
        mesh.sort_by_key(|t| (t[0][0] * 1e3 + t[1][1] * 7e5) as i64 % 1009);
        for (name, digits, step) in ways {
            // (What is as small as the last digit is lost with it.)
            let lost = shortest < 4.0 * step * most;
            count[usize::from(lost)] += 1;
            if lost {
                continue;
            }
            let text = text_of(&mesh, |x| digits(x, n.below(2) as f64));
            let told = read_text(&format!("digits-{k}"), &text);
            if !is_body(&told, &right, 1e-5_f64.max(4.0 * step * most)) {
                let (right, open) = (measured(&right), open_sides(&text));
                wrong.push(format!(
                    "{k}, {name}: {open} open sides in the file, not {right:?} but {told:?}"
                ));
            }
        }
    }
    println!("{count:?} files");
    assert!(count[0] > 2 * rounds(), "{count:?}");
    assert!(wrong.is_empty(), "{} of {count:?}: {wrong:#?}", wrong.len());
}

/// A box, its lowest corner at `at`.
fn cuboid(at: [f64; 3], [x, y, z]: [f64; 3]) -> Vec<Triangle> {
    let corner = |k: usize| {
        let by = [
            (k & 1) as f64 * x,
            ((k >> 1) & 1) as f64 * y,
            (k >> 2) as f64 * z,
        ];
        [0, 1, 2].map(|i| at[i] + by[i])
    };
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

/// A cylinder of `n` sides without its lid.
fn cup(r: f64, high: f64, n: usize) -> Vec<Triangle> {
    let at = |k: usize, z: f64| {
        let turn = 2.0 * PI * (k % n) as f64 / n as f64;
        [r * turn.cos(), r * turn.sin(), z]
    };
    let side = |k: usize| {
        let [a, b, c, d] = [at(k, 0.0), at(k + 1, 0.0), at(k + 1, high), at(k, high)];
        [[a, b, c], [a, c, d], [[0.0; 3], b, a]]
    };
    (0..n).flat_map(side).collect()
}

#[test]
fn what_is_small_or_thin_stays_as_it_is() {
    let exact = |x: f64| format!("{x:?}");
    for (name, mesh) in [
        ("a grain", cuboid([0.0; 3], [4e-6; 3])),
        ("a grain far away", cuboid([700.0, 0.0, 0.0], [3e-5; 3])),
        ("a foil", cuboid([0.0, 0.0, 900.0], [80.0, 50.0, 2e-5])),
        ("a foil and a hole", {
            let mut foil = cuboid([0.0, 0.0, 900.0], [80.0, 50.0, 0.002]);
            foil.pop();
            foil
        }),
        // (In metres, as some programs write their files: the corners at its rim are 6e-6 apart.)
        ("a cup", cup(0.002, 0.01, 2000)),
    ] {
        let told = read_text("small", &text_of(&mesh, exact));
        let (volume, area) = measured(&mesh);
        assert_eq!(told.faces, mesh.len() as f64, "{name}: {told:?}");
        assert!((told.area - area).abs() <= 1e-9 * area, "{name}: {told:?}");
        if name == "a foil" {
            assert!(
                (told.volume - volume).abs() <= 1e-6 * volume,
                "{name}: {told:?}"
            );
        }
    }
}

/// A cube whose lid is too far off, or not, and small triangles that lie between it and the corners of the walls.
#[test]
fn a_lid_that_is_off_is_not_closed_by_what_lies_between() {
    // (A step of 32 bits is 6e-5 there: corners may be 0.0011 apart.)
    let exact = |x: f64| format!("{x:?}");
    let with_lid_off = |off: f64| {
        let mut mesh = cuboid([1000.0, 0.0, 0.0], [10.0; 3]);
        for t in mesh.iter_mut().filter(|t| t.iter().all(|p| p[2] == 10.0)) {
            t.iter_mut().for_each(|p| p[2] += off);
        }
        mesh
    };
    let corners = [[1000.0, 0.0], [1010.0, 0.0], [1000.0, 10.0], [1010.0, 10.0]];
    // Each a line, a place, or a triangle that has an area.
    type Between = fn([f64; 2], f64) -> Triangle;
    let line: Between = |[x, y], z| [[x, y, z], [x, y, z + 2e-4], [x, y, z + 5e-4]];
    let place: Between = |[x, y], z| [[x, y, z]; 3];
    let small: Between = |[x, y], z| [[x, y, z], [x + 4e-4, y, z + 2e-4], [x, y + 4e-4, z + 5e-4]];
    for (name, between) in [("lines", line), ("places", place), ("triangles", small)] {
        let mut mesh = with_lid_off(0.003);
        let steps = (1..6).flat_map(|k| corners.map(|at| between(at, 10.0 + 5e-4 * f64::from(k))));
        mesh.extend(steps);
        let told = read_text("lid", &text_of(&mesh, exact));
        assert!(told.open >= 8.0, "{name}: {told:?}");
    }
    // Lines take no part: they keep nothing open, either.
    let mut mesh = with_lid_off(5.5e-4);
    for z in [3e-4, 8e-4] {
        mesh.extend(corners.map(|at| line(at, 10.0 + z)));
    }
    let told = read_text("lid", &text_of(&mesh, exact));
    assert!((told.volume - 1000.0).abs() < 0.1, "{told:?}");
}

/// Walls that are thinner than a step of the seventh digit.
#[test]
fn a_thin_wall_far_out_is_as_thick_in_the_file() {
    let mut wrong = Vec::new();
    for at in [
        0.0,
        20.0,
        150.00046,
        999.9999,
        1000.00046,
        1234.00046,
        20000.00046,
    ] {
        for thick in [8e-5, 1e-3] {
            let mut c = ctx();
            let wall = c.pin_mut().box3(thick, 1.0, 1.0).unwrap();
            let wall = c.pin_mut().translate(wall, at, 0.0, 0.0).unwrap();
            let name = format!("stl-files-{}-wall.stl", std::process::id());
            let path = std::env::temp_dir().join(name);
            let path = path.to_str().unwrap();
            c.write_stl(wall, path, 0.01).unwrap();
            let told = read(path);
            std::fs::remove_file(path).unwrap();
            // (Half a step of 1e-6 on each side; or 1/20 on each.)
            let off = 1.1e-6_f64.max(0.11 * thick);
            if !told
                .as_ref()
                .is_ok_and(|told| (told.volume - thick).abs() <= off)
            {
                wrong.push(format!("{thick} at {at}: {told:?}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The four triangles of these corners, facing outwards.
fn tetrahedron([a, b, c, d]: [[f64; 3]; 4]) -> Vec<Triangle> {
    let mesh = vec![[a, b, c], [a, c, d], [a, d, b], [b, d, c]];
    match measured(&mesh).0 > 0.0 {
        true => mesh,
        false => turned_over(mesh),
    }
}

fn turned_over(mesh: Vec<Triangle>) -> Vec<Triangle> {
    mesh.into_iter().map(|[a, b, c]| [a, c, b]).collect()
}

/// A box of 10 mm and in it a tetrahedron, with which it shares an edge: a body in it, a hollow in it, or a body beside it
/// that touches it there.
#[test]
fn a_surface_that_shares_an_edge_with_one_around_it_is_in_the_body_twice() {
    let mut n = Numbers(213);
    for k in 0..90 {
        let mut inside = || [0; 3].map(|_| n.between(0.5, 9.5));
        let (mut c, mut d) = (inside(), inside());
        let (a, b) = ([0.0; 3], [10.0, 0.0, 0.0]);
        // (On the other side of the edge.)
        if k % 3 == 2 {
            (c, d) = ([c[0], -c[1], c[2]], [d[0], -d[1], -d[2]]);
        }
        let mut small = tetrahedron([a, b, c, d]);
        let held = measured(&small).0;
        if held < 1.0 {
            continue;
        }
        let volume = match k % 3 {
            0 => 0.0,
            1 => {
                small = turned_over(small);
                1000.0 - held
            }
            _ => 1000.0 + held,
        };
        let mut mesh = cuboid([0.0; 3], [10.0; 3]);
        mesh.extend(small);
        // Every second one the other way round, and askew.
        if k % 2 == 1 {
            mesh.reverse();
        }
        for p in mesh.iter_mut().flatten() {
            let [x, y, z] = *p;
            *p = [0.6 * x - 0.8 * z + 3.0, y, 0.8 * x + 0.6 * z].map(|x| x as f32 as f64);
        }
        let told = read_text("edge", &text_of(&mesh, |x| format!("{x:?}")));
        assert_eq!(told.through_itself, k % 3 == 0, "{k}: {told:?}");
        assert!(
            (told.volume - volume).abs() < 1e-3,
            "{k}: {volume}, {told:?}"
        );
    }
    // One box in the corner of another, whose walls have its corners: they share edges, and triangles too.
    let grid = |count: usize, size: f64| {
        let step = size / count as f64;
        let cells =
            (0..count * count * count).map(|k| [k % count, k / count % count, k / count / count]);
        let sides = cells.flat_map(|at| cuboid(at.map(|i| i as f64 * step), [step; 3]));
        // (Only what is on the outside.)
        let out =
            |t: &Triangle| (0..3).any(|i| [0.0, size].iter().any(|x| t.iter().all(|p| p[i] == *x)));
        sides.filter(out).collect::<Vec<_>>()
    };
    for count in [1, 2] {
        let mut mesh = grid(4, 10.0);
        assert!((measured(&mesh).0 - 1000.0).abs() < 1e-9);
        mesh.extend(grid(count, 5.0));
        let told = read_text("corner", &text_of(&mesh, |x| format!("{x:?}")));
        assert!(
            told.through_itself && told.volume == 0.0,
            "{count}: {told:?}"
        );
    }
}

/// Two boxes that touch, and as much in a third one that faces inwards: the volumes add up to 0, but for the last bits, and
/// those hang on the order of the triangles.
#[test]
fn what_adds_up_to_nothing_is_told_the_same_in_any_order() {
    let mut n = Numbers(214);
    let mut mesh = cuboid([0.0; 3], [10.0; 3]);
    mesh.extend(cuboid([10.0, 3.0, 2.0], [10.0; 3]));
    mesh.extend(turned_over(cuboid([40.0, 0.0, 0.0], [20.0, 10.0, 10.0])));
    for p in mesh.iter_mut().flatten() {
        let [x, y, z] = *p;
        *p = [0.6 * x - 0.8 * z + 0.3, y / 3.0, 0.8 * x + 0.6 * z];
    }
    for order in 0..40 {
        for k in 1..mesh.len() {
            mesh.swap(k, n.below(k + 1));
        }
        let told = read_text("nothing", &text_of(&mesh, |x| format!("{x:?}")));
        assert!(told.through_itself, "{order}: {told:?}");
    }
}
