//! Bodies out of boxes, whose way apart is known from how they are made.
//!
//! `DATUM_APART=20000 cargo test --release -p datum-core apart` draws so many of each family.

use super::*;
use crate::assembly::Transform;
use crate::collide::CollisionMesh;
use std::sync::Arc;

type Block = [V; 2];

/// The body of the boxes `add` without the boxes `cut`.
fn solid(add: &[Block], cut: &[Block]) -> CollisionMesh {
    let lines: [Vec<f64>; 3] = std::array::from_fn(|k| {
        let mut at: Vec<f64> = add.iter().chain(cut).flatten().map(|p| p[k]).collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        at
    });
    cells(&lines, |p| {
        let has = |all: &[Block]| {
            all.iter()
                .any(|b| (0..3).all(|k| b[0][k] < p[k] && p[k] < b[1][k]))
        };
        has(add) && !has(cut)
    })
}

/// The body of the cells between the `lines` whose middle is `full`.
fn cells(lines: &[Vec<f64>; 3], full: impl Fn(V) -> bool) -> CollisionMesh {
    let n = [0, 1, 2].map(|k| lines[k].len() - 1);
    let index = |c: [usize; 3]| (c[2] * n[1] + c[1]) * n[0] + c[0];
    let mut there = vec![false; n[0] * n[1] * n[2]];
    let every =
        (0..n[2]).flat_map(|z| (0..n[1]).flat_map(move |y| (0..n[0]).map(move |x| [x, y, z])));
    for c in every.clone() {
        let middle = std::array::from_fn(|k| 0.5 * (lines[k][c[k]] + lines[k][c[k] + 1]));
        there[index(c)] = full(middle);
    }
    let (mut points, mut faces) = (Vec::new(), Vec::new());
    for c in every.filter(|c| there[index(*c)]) {
        for k in 0..3 {
            for up in [false, true] {
                let beside = if up {
                    (c[k] + 1 < n[k]).then(|| c[k] + 1)
                } else {
                    c[k].checked_sub(1)
                };
                let covered = beside.is_some_and(|b| {
                    let mut c = c;
                    c[k] = b;
                    there[index(c)]
                });
                if covered {
                    continue;
                }
                let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                let first = points.len() as u32;
                for (a, b) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
                    let mut p = [0.0; 3];
                    p[k] = lines[k][c[k] + usize::from(up)];
                    p[i] = lines[i][c[i] + a];
                    p[j] = lines[j][c[j] + b];
                    points.push(p);
                }
                let turn = |t: [u32; 3]| if up { t } else { [t[0], t[2], t[1]] };
                faces.push(turn([first, first + 1, first + 2]));
                faces.push(turn([first, first + 2, first + 3]));
            }
        }
    }
    CollisionMesh::new(&points, &faces, 0.0).expect("a closed body")
}

fn body(mesh: CollisionMesh, at: Transform, work: &Work) -> Body<'_> {
    let mesh = MeshInstance {
        mesh: Arc::new(mesh),
        pose: at,
    };
    Body::new(mesh, crate::insertion::MOTION_CLEARANCE_ALLOWANCE, work)
}

fn proven(one: CollisionMesh, other: CollisionMesh, at: Transform) -> Option<(bool, Apart)> {
    let work = Work::default();
    never(&body(one, at, &work), &body(other, at, &work))
}

/// Numbers drawn with a fixed seed (splitmix64).
struct Draw(u64);

impl Draw {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (self.next() >> 11) as f64 / (1_u64 << 53) as f64 * (hi - lo)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn pose(&mut self) -> Transform {
        let axis: V = std::array::from_fn(|_| self.within(-1.0, 1.0));
        let turn = match self.below(3) {
            0 => None,
            1 => Transform::rotation(0.0, 0.0, 1.0, self.within(0.0, 1.5)),
            _ => Transform::rotation(axis[0], axis[1], axis[2], self.within(0.1, 3.0)),
        };
        let off: V = std::array::from_fn(|_| self.within(-50.0, 50.0));
        let off = Transform::translation(off[0], off[1], off[2]);
        turn.map_or(off, |t| off.compose(&t))
    }
}

fn many(few: usize) -> u64 {
    let asked = std::env::var("DATUM_APART")
        .ok()
        .and_then(|n| n.parse().ok());
    asked.unwrap_or(few as u64)
}

/// Of `n` machines each drawn from its number, side by side: how many are proven.
fn count(n: u64, one: impl Fn(u64) -> Option<(bool, Apart)> + Sync) -> usize {
    use rayon::prelude::*;
    (0..n).into_par_iter().filter(|&k| one(k).is_some()).count()
}

// Value: protects=a post with a head on both ends is shut into a hole exactly where no head can pass it,
// and the numbers told are the true ones to a tenth; fails_when=a disc or a hole is measured too wide or too narrow.
#[test]
fn a_post_with_two_heads_stays_in_a_narrower_hole() {
    let post = |head: f64| {
        let bar = |w: f64, z0: f64, z1: f64| [[-0.5 * w, -0.5 * w, z0], [0.5 * w, 0.5 * w, z1]];
        solid(
            &[
                bar(head, 0.0, 4.0),
                bar(8.0, 4.0, 30.0),
                bar(head, 30.0, 34.0),
            ],
            &[],
        )
    };
    let plate = |hole: f64| {
        let half = 0.5 * hole;
        solid(
            &[[[-30.0, -30.0, 10.0], [30.0, 30.0, 16.0]]],
            &[[[-half, -half, 9.0], [half, half, 17.0]]],
        )
    };
    // A square hole of 10 mm is 14.14 mm across.
    let Some((true, Apart::Threaded { hole, ends })) =
        proven(plate(10.0), post(16.0), Transform::IDENTITY)
    else {
        panic!("a head of 16 mm does not go through a hole that is 14.1 mm across");
    };
    assert!((14.14..14.9).contains(&hole), "{hole}");
    assert!((15.3..16.0).contains(&ends), "{ends}");
    for head in [9.0, 12.0, 14.0] {
        assert_eq!(
            proven(plate(10.0), post(head), Transform::IDENTITY),
            None,
            "{head}"
        );
    }
    // One head is enough to get it out over the other end.
    let one_head = solid(
        &[
            [[-8.0, -8.0, 0.0], [8.0, 8.0, 4.0]],
            [[-4.0, -4.0, 4.0], [4.0, 4.0, 34.0]],
        ],
        &[],
    );
    assert_eq!(proven(plate(10.0), one_head, Transform::IDENTITY), None);
}

// Value: protects=a wall counts only where passing it would share more than a way may; fails_when=a film
// is taken for a wall, or a wall of a millimetre for none.
#[test]
fn a_film_is_no_wall() {
    let boxed = |wall: f64| {
        let far = 20.0 + wall;
        solid(&[[[-wall; 3], [far; 3]]], &[[[0.0; 3], [20.0; 3]]])
    };
    let key = || solid(&[[[5.0, 5.0, 0.0], [15.0, 12.0, 6.0]]], &[]);
    assert!(proven(key(), boxed(1.0), Transform::IDENTITY).is_some());
    for film in [0.005, 0.02, 0.2] {
        assert_eq!(
            proven(key(), boxed(film), Transform::IDENTITY),
            None,
            "{film}"
        );
    }
}

/// A part of some boxes in a block with a channel along a way of straight legs. `shut`: it has no mouth.
fn channel(seed: u64, shut: bool) -> [CollisionMesh; 2] {
    let mut r = Draw(seed);
    let play = [0.05, 0.2, 0.6, 2.0][r.below(4)];
    let mut limbs: Vec<Block> = Vec::new();
    for i in 0..1 + r.below(3) {
        let from = limbs
            .first()
            .map_or([0.0; 3], |b| b[1].map(|far| r.within(0.0, far - 1.0)));
        let least = if i == 0 { 4.0 } else { 1.5 };
        limbs.push([from, from.map(|x| x + r.within(least, 20.0))]);
    }
    let far: V = std::array::from_fn(|k| limbs.iter().fold(0.0, |m, b| b[1][k].max(m)));
    let (mut at, mut way) = ([0.0; 3], vec![[0.0; 3]]);
    for _ in 0..1 + r.below(4) {
        let k = r.below(3);
        at[k] += [-1.0, 1.0][r.below(2)] * r.within(0.4, 1.8) * far[k];
        way.push(at);
    }
    let wall = r.within(0.6, 6.0);
    let lo: V = std::array::from_fn(|k| way.iter().fold(0.0, |m, p| p[k].min(m)) - play - wall);
    let hi: V =
        std::array::from_fn(|k| way.iter().fold(0.0, |m, p| p[k].max(m)) + far[k] + play + wall);
    if !shut {
        let (k, up) = (r.below(3), r.below(2) == 1);
        at[k] = if up {
            hi[k] + 1.0
        } else {
            lo[k] - far[k] - 1.0
        };
        way.push(at);
    }
    let room: Vec<Block> = way
        .windows(2)
        .flat_map(|leg| limbs.iter().map(move |b| (leg, b)))
        .map(|(leg, b)| {
            [
                std::array::from_fn(|k| leg[0][k].min(leg[1][k]) + b[0][k] - 0.5 * play),
                std::array::from_fn(|k| leg[0][k].max(leg[1][k]) + b[1][k] + 0.5 * play),
            ]
        })
        .collect();
    [solid(&limbs, &[]), solid(&[[lo, hi]], &room)]
}

// Value: protects=no part in a channel with a mouth is told that it never gets out, however the machine is turned;
// fails_when=a wide place is taken for a narrow one, or a leak in a wall is overlooked.
#[test]
fn a_part_in_an_open_channel_is_never_proven_shut_in() {
    let wrong = |k: u64| {
        let [part, block] = channel(k, false);
        let found = proven(part, block, Draw(!k).pose());
        assert_eq!(found, None, "channel {k} has a mouth");
        found
    };
    assert_eq!(count(many(12), wrong), 0);
}

// Value: protects=most parts in a channel without a mouth are proven to be shut in; fails_when=the filling leaks
// through walls.
#[test]
fn a_part_in_a_shut_channel_is_proven_shut_in() {
    let n = many(8);
    let shut = count(n, |k| {
        let [part, block] = channel(1_000_000 + k, true);
        proven(part, block, Draw(!k).pose())
    });
    println!("{shut} of {n} shut channels proven");
    assert!(shut as u64 * 4 >= n * 3, "{shut} of {n}");
}

/// A part of some boxes, and the cells of a block that it does not touch on a way with turns out of it.
fn tumbled(seed: u64) -> [CollisionMesh; 2] {
    let mut r = Draw(seed);
    let mut limbs: Vec<Block> = Vec::new();
    for i in 0..1 + r.below(3) {
        let from = limbs
            .first()
            .map_or([0.0; 3], |b| b[1].map(|far| r.within(0.0, far - 1.0)));
        let least = if i == 0 { 3.0 } else { 1.5 };
        limbs.push([from, from.map(|x| x + r.within(least, 14.0))]);
    }
    let middle: V = std::array::from_fn(|k| 0.5 * limbs[0][1][k]);
    let around = |t: Transform, off: V| {
        let to = Transform::translation(middle[0] + off[0], middle[1] + off[1], middle[2] + off[2]);
        let back = Transform::translation(-middle[0], -middle[1], -middle[2]);
        to.compose(&t).compose(&back)
    };
    // Each leg turns about an axis and moves, in steps so small that no point gets on by more than a quarter.
    const REACH: f64 = 40.0;
    let mut poses = vec![Transform::IDENTITY];
    let (mut turn, mut off) = (Transform::IDENTITY, [0.0; 3]);
    let legs = 1 + r.below(3);
    for leg in 0..=legs {
        let axis: V = std::array::from_fn(|_| r.within(-1.0, 1.0));
        let angle = if leg == legs { 0.0 } else { r.within(0.0, 1.6) };
        let long = if leg == legs {
            90.0
        } else {
            r.within(0.0, 12.0)
        };
        let way = unit(std::array::from_fn(|_| r.within(-1.0, 1.0))).unwrap_or([0.0, 0.0, 1.0]);
        let steps = ((angle * REACH + long) / 0.25).ceil().max(1.0) as usize;
        let (from, at) = (turn, off);
        for s in 1..=steps {
            let part = s as f64 / steps as f64;
            let by = Transform::rotation(axis[0], axis[1], axis[2], angle * part);
            turn = by.map_or(from, |by| by.compose(&from));
            off = along(at, way, long * part);
            poses.push(around(turn, off));
        }
    }
    let cell = r.within(1.2, 2.5);
    let lines: [Vec<f64>; 3] = std::array::from_fn(|k| {
        let (lo, hi) = (
            -r.within(2.0, 9.0),
            limbs.iter().fold(0.0, |m: f64, b| b[1][k].max(m)) + r.within(2.0, 9.0),
        );
        let n = ((hi - lo) / cell).ceil() as usize;
        (0..=n).map(|i| lo + i as f64 * cell).collect()
    });
    let backs: Vec<Transform> = poses.iter().map(Transform::inverse).collect();
    // (Every point of a cell is within half its diagonal of its middle.)
    let near = 0.5 * cell * 3_f64.sqrt() + 0.27;
    let swept = |p: V| {
        backs.iter().any(|back| {
            let q = back.apply(p);
            limbs.iter().any(|b| {
                let off = [0, 1, 2].map(|k| (b[0][k] - q[k]).max(q[k] - b[1][k]).max(0.0));
                dot(off, off).sqrt() < near
            })
        })
    };
    [solid(&limbs, &[]), cells(&lines, |p| !swept(p))]
}

// Value: protects=no part is told that it never comes out of a block that it was turned and drawn out of;
// fails_when=a proof holds only for a part that does not turn.
#[test]
fn a_part_that_was_turned_out_of_a_block_is_never_proven_shut_in() {
    let wrong = |k: u64| {
        let [part, block] = tumbled(k);
        let found = proven(part, block, Draw(!k).pose());
        assert_eq!(found, None, "part {k} has a way out");
        found
    };
    assert_eq!(count(many(4), wrong), 0);
}

#[derive(Clone, Copy, PartialEq)]
enum Heads {
    /// One of them goes through the hole as it stands, or a quarter turned; or the hole has a mouth.
    Out,
    /// A disc in each of them is wider than the hole, by 2 mm.
    Stay,
    /// Nobody knows.
    Open,
}

/// A bar with two heads in a plate with a hole, all of them rectangles.
/// Then how wide the widest disc in the smaller head is, and how far it is across the hole.
fn headed(seed: u64) -> ([CollisionMesh; 2], Heads, [f64; 2]) {
    let mut r = Draw(seed);
    let neck = r.within(2.0, 8.0);
    let across = neck * 2_f64.sqrt() + 0.1;
    let hole = [0, 1].map(|_| across + r.within(0.0, 14.0));
    let heads = [0, 1].map(|_| {
        let wide = r.within(neck, 2.4 * hole[0].max(hole[1]));
        [wide, (wide * r.within(0.7, 1.4)).max(neck)]
    });
    let (thick, below, above) = (r.within(1.0, 10.0), r.within(0.1, 6.0), r.within(0.1, 6.0));
    let slab =
        |[w, d]: [f64; 2], z0: f64, z1: f64| [[-0.5 * w, -0.5 * d, z0], [0.5 * w, 0.5 * d, z1]];
    let top = thick + above;
    let high = [0, 1].map(|_| r.within(0.6, 5.0));
    let bar = [
        slab(heads[0], -below - high[0], -below),
        slab([neck, neck], -below - 0.1, top + 0.1),
        slab(heads[1], top, top + high[1]),
    ];
    let mut cuts = vec![slab(hole, -1.0, thick + 1.0)];
    // Some holes have a mouth at the side of the plate.
    let mouth = r.below(4) == 0;
    if mouth {
        cuts.push([
            [0.0, -0.5 * across, -1.0],
            [60.0, 0.5 * across, thick + 1.0],
        ]);
    }
    let fits = |[w, d]: [f64; 2]| {
        let through = |w: f64, d: f64| w < hole[0] - 0.01 && d < hole[1] - 0.01;
        through(w, d) || through(d, w)
    };
    let disc = heads.map(|h| h[0].min(h[1]));
    // (A proof may lose what is thin.)
    let thin = high[0].min(high[1]) < 1.0 || thick < 1.5;
    let known = match () {
        _ if mouth || heads.into_iter().any(fits) => Heads::Out,
        _ if disc[0].min(disc[1]) > hole[0].hypot(hole[1]) + 2.0 && !thin => Heads::Stay,
        _ => Heads::Open,
    };
    let mut plate = [[-40.0, -40.0, 0.0], [40.0, 40.0, thick]];
    // (Some plates end shortly beside the hole.)
    if r.below(3) == 0 {
        plate[1][1] = 0.5 * hole[1] + r.within(1.5, 4.0);
    }
    (
        [solid(&bar, &[]), solid(&[plate], &cuts)],
        known,
        [disc[0].min(disc[1]), hole[0].hypot(hole[1])],
    )
}

// Value: protects=no bar is told that it never leaves a hole that one of its heads goes through, or that has a mouth,
// and those with two wider heads are; fails_when=a head counts as wide as its longer side, or a hole as wide as its shorter one.
#[test]
fn a_bar_whose_head_goes_through_is_never_proven_to_stay() {
    let n = many(60);
    let stay = std::sync::atomic::AtomicUsize::new(0);
    let shown = count(n, |k| {
        let ([bar, plate], known, [disc, across]) = headed(k);
        let found = proven(bar, plate, Draw(!k).pose());
        match found {
            Some((false, Apart::Threaded { hole, ends })) => {
                assert!(known != Heads::Out, "bar {k} has a way out");
                assert!(
                    ends <= disc && hole >= across && ends > hole,
                    "bar {k}: {ends} {hole}"
                );
            }
            None => {}
            other => panic!("bar {k}: {other:?}"),
        }
        if known != Heads::Stay {
            return None;
        }
        stay.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        found
    });
    let stay = stay.into_inner();
    println!("{shown} of {stay} bars that stay are proven to, of {n}");
    assert!(stay > 5 && shown * 10 >= stay * 9, "{shown} of {stay}");
}
