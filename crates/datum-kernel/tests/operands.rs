//! Booleans whose operands have several solids, against formulas: each solid stays a body of its own in a cut and an
//! intersect, a fuse makes one of them, and what two of them share counts once in the whole. (Which face each face was: the
//! tests in `src/groups.rs`.)

use std::f64::consts::PI;

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

const CUT: u8 = 0;
const INTERSECT: u8 = 1;
const FUSE: u8 = 2;

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// `x` is `y` but for a billionth.
#[track_caller]
fn near(x: f64, y: f64) {
    assert!((x - y).abs() <= 1e-9 * y.abs().max(1.0), "{x} is not {y}");
}

/// Builds shapes; a box and a cylinder by their place and size.
struct Build(UniquePtr<OcctCtx>);

impl Build {
    fn cube(&mut self, at: [f64; 3], size: [f64; 3]) -> usize {
        let h = self.0.pin_mut().box3(size[0], size[1], size[2]).unwrap();
        self.at(h, at)
    }
    fn pin(&mut self, at: [f64; 3], diameter: f64, height: f64) -> usize {
        let h = self.0.pin_mut().cylinder(diameter, height).unwrap();
        self.at(h, at)
    }
    fn at(&mut self, h: usize, [x, y, z]: [f64; 3]) -> usize {
        self.0.pin_mut().translate(h, x, y, z).unwrap()
    }
    fn union(&mut self, parts: &[usize]) -> usize {
        self.0.pin_mut().compound(parts).unwrap()
    }
    fn boolean(&mut self, op: u8, a: usize, b: usize) -> usize {
        let mut c = self.0.pin_mut();
        match op {
            CUT => c.cut(a, b),
            INTERSECT => c.intersect(a, b),
            _ => c.fuse(a, b),
        }
        .unwrap()
    }
    /// The solids of `h`, which overlap or touch, as one body.
    fn welded(&mut self, h: usize) -> usize {
        let solids = self.0.pin_mut().solids_of(h).unwrap();
        match solids[..] {
            [only] => only,
            _ => self.0.pin_mut().fuse_many(&solids).unwrap(),
        }
    }
    /// The volume of each solid of `h`.
    fn volumes(&mut self, h: usize) -> Vec<f64> {
        if self.0.face_total(h).unwrap() == 0 {
            return Vec::new();
        }
        let solids = self.0.pin_mut().solids_of(h).unwrap();
        solids.iter().map(|&s| self.0.volume(s).unwrap()).collect()
    }
    /// `h` has solids of these volumes, in this order.
    #[track_caller]
    fn has(&mut self, h: usize, volumes: &[f64]) {
        let got = self.volumes(h);
        assert_eq!(got.len(), volumes.len(), "{got:?} is not {volumes:?}");
        for (x, y) in got.iter().zip(volumes) {
            near(*x, *y);
        }
    }
    /// Volume, area, solids and faces of `h`, which is valid.
    #[track_caller]
    fn is(&mut self, h: usize, volume: f64, area: f64, solids: usize, faces: usize) {
        near(self.0.volume(h).unwrap(), volume);
        near(self.0.pin_mut().surface_area(h).unwrap(), area);
        assert!(self.0.pin_mut().brep_check_valid(h).unwrap());
        assert_eq!(
            self.0.pin_mut().solids_of(h).unwrap().len(),
            solids,
            "solids"
        );
        assert_eq!(self.0.face_total(h).unwrap(), faces, "faces");
    }
}

/// Two boxes of 20 x 20 x 20 that run through each other by 10 x 15 x 15, and a pin of 6 mm along z through
/// both: over a height of 20 through the one, from 5 to 25 through the other.
#[test]
fn two_boxes_through_each_other_are_cut_and_intersected_each_and_fused_into_one() {
    let b = &mut Build(ctx());
    let one = b.cube([0.0; 3], [20.0; 3]);
    let two = b.cube([10.0, 5.0, 5.0], [20.0; 3]);
    let both = b.union(&[one, two]);
    let pin = b.pin([14.0, 10.0, -10.0], 6.0, 60.0);
    let (disc, wall) = (9.0 * PI, 6.0 * PI);
    // Together: the volume and the surface of both without what they share.
    let volume = 16000.0 - 10.0 * 15.0 * 15.0;
    let area = 4800.0 - 2.0 * (15.0 * 15.0 + 2.0 * 10.0 * 15.0);
    let faces = 12;

    let cut = b.boolean(CUT, both, pin);
    b.has(cut, &[8000.0 - 20.0 * disc, 8000.0 - 20.0 * disc]);
    let walls = 4800.0 - 4.0 * disc + 40.0 * wall;
    b.is(cut, 16000.0 - 40.0 * disc, walls, 2, faces + 2);
    // Together: one bore, whose wall is of the one, of both, and of the other.
    let cut = b.welded(cut);
    let bored = area - 2.0 * disc + 25.0 * wall;
    b.is(cut, volume - 25.0 * disc, bored, 1, faces + 3);
    let left = b.boolean(CUT, pin, both);
    b.is(left, 35.0 * disc, 4.0 * disc + 35.0 * wall, 2, 6);
    let fused = [b.boolean(FUSE, both, pin), b.boolean(FUSE, pin, both)];
    let grown = area + 35.0 * wall;
    for fused in fused {
        b.is(fused, volume + 35.0 * disc, grown, 1, faces + 4);
    }
    // The pin within each, and within both together.
    for (x, y) in [(both, pin), (pin, both)] {
        let shared = b.boolean(INTERSECT, x, y);
        b.has(shared, &[20.0 * disc, 20.0 * disc]);
        b.is(shared, 40.0 * disc, 4.0 * disc + 40.0 * wall, 2, 6);
        let shared = b.welded(shared);
        b.is(shared, 25.0 * disc, 2.0 * disc + 25.0 * wall, 1, 5);
    }
}

/// The two examples of issue #92 whose cut was wrong without a word, and the third.
#[test]
fn a_slot_of_two_boxes_and_a_bore_through_a_doubled_hub_are_cut_whole() {
    let b = &mut Build(ctx());
    let slots = [
        b.cube([1.0, 2.0, 0.0], [5.0, 1.0, 3.0]),
        b.cube([1.0, 2.0, 2.0], [2.0, 3.0, 3.0]),
    ];
    let slots = b.union(&slots);
    let block = b.cube([0.0, 1.0, 1.0], [5.0, 5.0, 3.0]);
    let slotted = b.boolean(CUT, block, slots);
    // In the block: 4 x 1 x 2 of the one, 2 x 3 x 2 of the other, 2 x 1 x 1 in both.
    near(b.0.volume(slotted).unwrap(), 75.0 - 8.0 - 12.0 + 2.0);

    let hub = b.pin([0.0; 3], 9.0, 2.0);
    let arm = b.cube([-38.0, -7.0, 0.0], [38.0, 14.0, 2.0]);
    let lever = b.boolean(FUSE, hub, arm);
    let doubled = b.union(&[lever, hub]);
    let bore = b.pin([0.0; 3], 4.0, 2.0);
    let bored = b.boolean(CUT, doubled, bore);
    // The arm, and the half of the hub beside it.
    let whole = 38.0 * 14.0 * 2.0 + PI * 4.5 * 4.5;
    let plug = PI * 4.0 * 2.0;
    b.has(bored, &[whole - plug, PI * 4.5 * 4.5 * 2.0 - plug]);
    let together = b.welded(bored);
    b.has(together, &[whole - plug]);
    let pin = b.pin([0.0; 3], 3.0, 2.0);
    let shared = b.boolean(INTERSECT, bored, pin);
    near(b.0.volume(shared).unwrap(), 0.0);

    // A box and three boxes that overlap each other in it: 6, 4 and 6 of its nine cells of 1, and together all.
    let plate = b.cube([0.0; 3], [3.0, 3.0, 1.0]);
    let three = [
        b.cube([-1.0, 0.0, -1.0], [3.0, 3.0, 3.0]),
        b.cube([1.0, 0.0, -1.0], [3.0, 2.0, 3.0]),
        b.cube([0.0, 1.0, -1.0], [3.0, 3.0, 3.0]),
    ];
    let three = b.union(&three);
    for (x, y) in [(plate, three), (three, plate)] {
        let shared = b.boolean(INTERSECT, x, y);
        b.has(shared, &[6.0, 4.0, 6.0]);
        let shared = b.welded(shared);
        b.has(shared, &[9.0]);
        near(b.0.pin_mut().surface_area(shared).unwrap(), 18.0 + 12.0);
    }
}

/// A ball within a box, and boxes within each other: each stays, and the inner one adds nothing to the whole, wherever the
/// tool is.
#[test]
fn a_solid_inside_another_one_of_its_operand_stays_and_adds_nothing() {
    let b = &mut Build(ctx());
    let outer = b.cube([-10.0; 3], [20.0; 3]);
    let ball = b.0.pin_mut().sphere(8.0).unwrap();
    let inner = b.cube([-3.0; 3], [6.0; 3]);
    // What a round hole of 2 mm takes from the middle of the ball: its bore, and a cap at each end.
    let half = 15_f64.sqrt();
    let from_ball = 4.0 / 3.0 * PI * (64.0 - half.powi(3));
    for (x, y) in [
        (outer, ball),
        (ball, outer),
        (outer, inner),
        (inner, outer),
        (outer, outer),
    ] {
        let both = b.union(&[x, y]);
        // Beside the inner one, and through its middle.
        for (at, middle) in [([7.0, 7.0, -20.0], false), ([0.0, 0.0, -20.0], true)] {
            let pin = b.pin(at, 2.0, 40.0);
            let taken = |solid: usize| match solid {
                _ if solid == outer => 20.0 * PI,
                _ if !middle => 0.0,
                _ if solid == ball => from_ball,
                _ => 6.0 * PI,
            };
            let taken = [taken(x), taken(y)];
            let before = [b.0.volume(x).unwrap(), b.0.volume(y).unwrap()];
            let cut = b.boolean(CUT, both, pin);
            b.has(cut, &[before[0] - taken[0], before[1] - taken[1]]);
            for (part, solid) in
                b.0.pin_mut()
                    .solids_of(cut)
                    .unwrap()
                    .into_iter()
                    .zip([x, y])
            {
                if solid == outer {
                    b.is(part, 8000.0 - 20.0 * PI, 2400.0 + 38.0 * PI, 1, 7);
                }
            }
            let cut = b.welded(cut);
            b.has(cut, &[8000.0 - 20.0 * PI]);
            near(b.0.pin_mut().surface_area(cut).unwrap(), 2400.0 + 38.0 * PI);

            let shared = b.boolean(INTERSECT, both, pin);
            let there: Vec<f64> = taken.into_iter().filter(|v| *v > 0.0).collect();
            b.has(shared, &there);
            let shared = b.welded(shared);
            b.has(shared, &[20.0 * PI]);
            let fused = b.boolean(FUSE, both, pin);
            b.has(fused, &[8000.0 + 20.0 * PI]);
        }
    }
}

/// Two boxes that touch, and a plug in the hole of a plate, stay two bodies, and no line is drawn into a face.
#[test]
fn solids_that_touch_stay_apart_in_a_cut_and_are_welded_by_a_fuse() {
    let b = &mut Build(ctx());
    let large = b.cube([0.0; 3], [20.0; 3]);
    let small = b.cube([20.0, 5.0, 5.0], [5.0; 3]);
    let both = b.union(&[large, small]);
    let pin = b.pin([10.0, 10.0, -10.0], 6.0, 60.0);
    let (disc, wall) = (9.0 * PI, 6.0 * PI);
    let cut = b.boolean(CUT, both, pin);
    b.is(
        cut,
        8125.0 - 20.0 * disc,
        2550.0 - 2.0 * disc + 20.0 * wall,
        2,
        13,
    );
    let fused = b.boolean(FUSE, both, pin);
    let area = 2550.0 - 50.0 + 40.0 * wall;
    b.is(fused, 8125.0 + 40.0 * disc, area, 1, 11 + 4);

    // The plug stands out of the hole on both sides, so the boxes of the two lie in each other.
    let plate = b.cube([-10.0, -10.0, 0.0], [20.0, 20.0, 5.0]);
    let plug = b.pin([0.0, 0.0, -2.0], 8.0, 9.0);
    let holed = b.boolean(CUT, plate, plug);
    let plugged = b.union(&[holed, plug]);
    let bore = b.pin([6.0, 6.0, -5.0], 2.0, 20.0);
    let cut = b.boolean(CUT, plugged, bore);
    let volume = 2000.0 - 80.0 * PI - 5.0 * PI + 144.0 * PI;
    near(b.0.volume(cut).unwrap(), volume);
    assert_eq!(b.0.pin_mut().solids_of(cut).unwrap().len(), 2);
    assert_eq!(b.0.face_total(cut).unwrap(), 8 + 3);
}

/// A tool that misses leaves a base of solids that overlap as it is.
#[test]
fn a_miss_leaves_the_base_as_it_is() {
    let b = &mut Build(ctx());
    let one = b.cube([0.0; 3], [20.0; 3]);
    let two = b.cube([10.0, 5.0, 5.0], [20.0; 3]);
    let both = b.union(&[one, two]);
    let beside = b.cube([100.0, 0.0, 0.0], [1.0; 3]);
    let cut = b.boolean(CUT, both, beside);
    b.is(cut, 16000.0, 4800.0, 2, 12);
    let shared = b.boolean(INTERSECT, both, beside);
    near(b.0.volume(shared).unwrap(), 0.0);
}

#[test]
fn a_swept_body_and_the_pieces_of_a_shape() {
    let b = &mut Build(ctx());
    let block = b.cube([0.0; 3], [2.0, 3.0, 4.0]);
    // Its box drawn along: what its outline sweeps over, and itself.
    let swept = b.0.pin_mut().prism_solid(block, 10.0, 0.0, 0.0).unwrap();
    near(b.0.volume(swept).unwrap(), 144.0);
    let slanted = b.0.pin_mut().prism_solid(block, 1.0, 1.0, 1.0).unwrap();
    near(b.0.volume(slanted).unwrap(), 24.0 + 12.0 + 8.0 + 6.0);
    assert!(b.0.pin_mut().prism_solid(block, 0.0, 0.0, 0.0).is_err());
    // Along each edge of a box, both ways, less far than the box is long, just so far, and farther (issue #169).
    let bar = b.cube([0.0; 3], [10.0, 20.0, 30.0]);
    for (axis, long) in [10.0, 20.0, 30.0].into_iter().enumerate() {
        for by in [5.0, long, 200.0, -5.0, -long, -200.0] {
            let mut way = [0.0; 3];
            way[axis] = by;
            let [x, y, z] = way;
            let swept = b.0.pin_mut().prism_solid(bar, x, y, z).unwrap();
            near(
                b.0.volume(swept).unwrap(),
                6000.0 / long * (long + by.abs()),
            );
        }
    }
    // A post along its axis, and askew, where its wall looks both ahead and back.
    let post = b.pin([0.0; 3], 10.0, 10.0);
    let longer = b.0.pin_mut().prism_solid(post, 0.0, 0.0, -5.0).unwrap();
    near(b.0.volume(longer).unwrap(), 25.0 * PI * 15.0);
    let askew = b.0.pin_mut().prism_solid(post, 3.0, 2.0, 5.0).unwrap_err();
    assert!(askew.what().starts_with("E0417"), "{}", askew.what());

    let mut pieces = |parts: &[usize]| {
        let all = b.union(parts);
        b.0.pin_mut().connected_pieces(all).unwrap()
    };
    assert_eq!(pieces(&[block]), 1);
    assert_eq!(pieces(&[block, swept]), 1);
    let touching = b.cube([2.0, 0.0, 0.0], [1.0; 3]);
    let apart = b.cube([20.0, 0.0, 0.0], [1.0; 3]);
    let ball = b.0.pin_mut().sphere(1.0).unwrap();
    let ball = b.at(ball, [1.0, 1.0, 1.0]);
    // A ball inside, cut out: a cavity is no piece, and a ball in the cavity is one.
    let hollow = b.boolean(CUT, block, ball);
    let core = b.0.pin_mut().sphere(0.5).unwrap();
    let core = b.at(core, [1.0, 1.0, 1.0]);
    let mut pieces = |parts: &[usize]| {
        let all = b.union(parts);
        b.0.pin_mut().connected_pieces(all).unwrap()
    };
    assert_eq!(pieces(&[block, touching]), 1);
    assert_eq!(pieces(&[block, apart, touching]), 2);
    assert_eq!(pieces(&[hollow]), 1);
    assert_eq!(pieces(&[hollow, core, apart]), 3);

    let two = b.union(&[block, apart]);
    let mut single = |h| b.0.pin_mut().valid_single_solid(h).unwrap();
    assert!(single(block) && single(hollow) && !single(two));
}

/// How many of the `cells` hang together by their sides, piece by piece.
fn pieces(mut cells: Vec<[i32; 3]>) -> Vec<f64> {
    let mut pieces = Vec::new();
    while let Some(first) = cells.pop() {
        let mut piece = vec![first];
        let mut at = 0;
        while let Some(&[x, y, z]) = piece.get(at) {
            at += 1;
            let beside =
                |c: &mut [i32; 3]| (c[0] - x).abs() + (c[1] - y).abs() + (c[2] - z).abs() == 1;
            piece.extend(cells.extract_if(.., beside));
        }
        pieces.push(piece.len() as f64);
    }
    pieces
}

/// A union is a group of solids. Some of them only touch each other, some overlap: each is cut and clipped by itself, and
/// what all of them hold together is what the cells say.
#[test]
fn a_box_and_a_group_of_boxes_that_touch_or_overlap() {
    type Block = [i32; 6];
    fn holds([x, y, z, dx, dy, dz]: Block, [i, j, k]: [i32; 3]) -> bool {
        (dx..dx + x).contains(&i) && (dy..dy + y).contains(&j) && (dz..dz + z).contains(&k)
    }
    let mut n = 92_u64;
    let mut number = |low: i32, high: i32| {
        n = n
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        low + ((n >> 33) % (high - low + 1) as u64) as i32
    };
    let mut wrong = Vec::new();
    for k in 0..160 {
        let b = &mut Build(ctx());
        let all: [Block; 4] = std::array::from_fn(|_| {
            [
                number(1, 5),
                number(1, 5),
                number(1, 5),
                number(0, 4),
                number(0, 4),
                number(0, 4),
            ]
        });
        let made = all.map(|block| {
            let [x, y, z, dx, dy, dz] = block.map(f64::from);
            b.cube([dx, dy, dz], [x, y, z])
        });
        let group = b.union(&made[1..]);
        // By turns the group is what is cut from the box, what it is cut from, and either side of what is shared.
        let (op, x, y) = match k % 4 {
            0 => (INTERSECT, group, made[0]),
            1 => (CUT, made[0], group),
            2 => (INTERSECT, made[0], group),
            _ => (CUT, group, made[0]),
        };
        let cells = |holds: &dyn Fn([i32; 3]) -> bool| {
            let cells = (0..1000).map(|n| [n % 10, n / 10 % 10, n / 100]);
            cells.filter(|&at| holds(at)).collect::<Vec<_>>()
        };
        let in_box = |at| holds(all[0], at);
        // The volumes of the solids, and of all together.
        let (mut solids, whole) = if k % 4 == 1 {
            let left = cells(&|at| in_box(at) && !all[1..].iter().any(|&b| holds(b, at)));
            let whole = left.len();
            (pieces(left), whole)
        } else {
            let keeps = |at, block| holds(block, at) && in_box(at) == (k % 4 != 3);
            let each = all[1..]
                .iter()
                .flat_map(|&block| pieces(cells(&|at| keeps(at, block))));
            let whole = cells(&|at| all[1..].iter().any(|&block| keeps(at, block)));
            (each.collect(), whole.len())
        };
        let mut c = b.0.pin_mut();
        let result = match op {
            CUT => c.as_mut().cut(x, y),
            _ => c.as_mut().intersect(x, y),
        };
        let result = match result {
            Ok(h) => h,
            Err(e) => {
                wrong.push(format!("{k} {all:?}: {}", e.what()));
                continue;
            }
        };
        let mut got = b.volumes(result);
        got.sort_by(f64::total_cmp);
        solids.sort_by(f64::total_cmp);
        let fits = |x: &f64, y: &f64| (x - y).abs() < 1e-6;
        if got.len() != solids.len() || !got.iter().zip(&solids).all(|(x, y)| fits(x, y)) {
            wrong.push(format!("{k} {all:?}: solids of {got:?}, not {solids:?}"));
        }
        if !solids.is_empty() {
            let together = b.welded(result);
            let together = b.0.volume(together).unwrap();
            if !fits(&together, &(whole as f64)) {
                wrong.push(format!("{k} {all:?}: {together} instead of {whole}"));
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} of 160:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// Issue #329: a pocket as long as it is wide, with two round ends that touch in its middle, turned by 120 degrees and written
/// to nine digits, and a slot through its floor there.
#[test]
fn a_pocket_with_round_ends_that_touch_and_a_slot() {
    let b = &mut Build(ctx());
    let turned = |b: &mut Build, h: usize| {
        let h = b.0.pin_mut().rotate_z(h, 2.0 * PI / 3.0).unwrap();
        b.at(h, [20.0, -17.1, 0.0])
    };
    let pocket = b.cube([-4.0; 3], [8.0, 8.0, 5.0]);
    let pocket = turned(b, pocket);
    let ends = [
        b.pin([18.0, -13.635898385, -4.0], 8.0, 5.0),
        b.pin([22.0, -20.564101615, -4.0], 8.0, 5.0),
    ];
    let slot = b.cube([-1.2, -1.2, -10.0], [2.4, 2.4, 6.5]);
    let slot = turned(b, slot);
    let all = [pocket, ends[0], ends[1], slot];
    let all = b.0.pin_mut().fuse_many(&all).unwrap();
    let volume = b.0.volume(all).unwrap();
    let wanted = 320.0 + 80.0 * PI + 2.4 * 2.4 * 6.0;
    assert!((volume - wanted).abs() < 1e-5, "{volume} is not {wanted}");
}

/// Issue #332: a pin on a ball, built twice, once with one more ball whose circle goes through the pole of the first.
#[test]
fn two_bodies_that_hold_the_same_ball() {
    let b = &mut Build(ctx());
    let ball = |b: &mut Build, at: [f64; 3], diameter: f64| {
        let h = b.0.pin_mut().sphere(diameter).unwrap();
        b.at(h, at)
    };
    let body = |b: &mut Build| {
        let pin = b.pin([4.0; 3], 8.0, 12.0);
        let ball = ball(b, [-2.0, -1.0, 0.0], 16.0);
        b.boolean(FUSE, pin, ball)
    };
    let (one, other) = (body(b), body(b));
    let small = ball(b, [1.0, -1.0, -4.0], 10.0);
    let more = b.boolean(FUSE, other, small);
    let wanted = b.0.volume(more).unwrap();
    let all = b.boolean(FUSE, one, more);
    let volume = b.0.volume(all).unwrap();
    assert!((volume - wanted).abs() < 1e-3, "{volume} is not {wanted}");
    // By lines through the formulas of the bodies.
    assert!((volume - 2819.196).abs() < 0.02, "{volume}");
}
