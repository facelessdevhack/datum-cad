//! Pins that stand as pieces round their axis at a level: prongs, tubes with slits, ribs, splines.

use super::{bored, hub_on, slides_off, Fail, Indeterminate, Pass, Random, CAP, SLOT};
use std::collections::VecDeque;
use std::f64::consts::TAU;

/// A hub (z = 2..8) on a pin `core` that ends at z = 3 in `pieces` up to z = 10, the lower 4 mm of the
/// hub cut by `slots`, a tab over its rim on one side 5 mm above it. Pin Ø80, bore Ø83.4, hub Ø160.
fn hub_on_prongs(pieces: &str, slots: &str) -> String {
    let bore = "up(83.4mm, 1mm, 9mm)";
    let holes = match slots {
        "" => bore.to_string(),
        _ => format!("fuse({bore}, {slots})"),
    };
    let body = format!(
        "    let frame = fuse(slab(-110mm, 110mm, -40mm, 40mm, -5mm, 0mm), slab(100mm, 110mm, -29mm, 29mm, -1mm, 15mm), slab(45mm, 110mm, -29mm, 29mm, 13mm, 15mm));
    let base = fuse(frame, up(80mm, -1mm, 3mm), {pieces});
    let hub = cut(up(160mm, 2mm, 8mm), {holes});
    pivot(provide(base.pin, Fit {{ d: 80mm }}, up(80mm, 2mm, 8mm)), provide(hub.bore, Fit {{ d: 83.4mm }}, up(83.4mm, 2mm, 8mm)));\n"
    );
    UP.to_string() + &super::machine(&body, "base, hub")
}

const UP: &str = "fn up(d: Length, z0: Length, z1: Length) -> Solid { return move(cylinder(d, z1 - z0, datum_z()), 0mm, 0mm, z0); }\n";

fn prong(d: f64, x: f64, y: f64) -> String {
    format!("move(cylinder({d}mm, 7.1mm, datum_z()), {x:.4}mm, {y:.4}mm, 2.9mm)")
}

/// A slot of the hub's lower 4 mm along +x, `wide` mm, at `y`.
fn slot(wide: f64, y: f64) -> String {
    let half = 0.5 * wide;
    let (from, to) = (y - half, y + half);
    format!("slab(0mm, 90mm, {from:.4}mm, {to:.4}mm, 1mm, 6mm)")
}

// Value: protects=thin prongs that stand apart are not a pin as thick as they are apart: a hub lifts off
// the foot and leaves two, three, four or sixteen prongs sideways through slots that lie between the rays
// that measure its wall, clear of its stop; in a hub without slots three and more hold; fails_when=a
// ring of pieces counts as a disc wherever no ray falls into a slot of the hub (RETAINED: a false
// pass), or prongs in a closed hub are refused; why_new=no pin had pieces thinner than a slot the
// rays miss; seam=none; no_claim=two prongs in a closed hub (undecided)
#[test]
fn thin_prongs_do_not_hold_a_hub_with_slots_for_them() {
    // (At angles of the rays that measure the pin.)
    let sixteen: Vec<u32> = (0..16).collect();
    for steps in [&[1, 9][..], &[0, 5, 11], &[1, 5, 9, 13], &sixteen] {
        let n = steps.len();
        let of = |piece: &dyn Fn(f64, f64) -> String| -> Vec<String> {
            let angles = steps.iter().map(|&k| (22.5 * f64::from(k)).to_radians());
            angles
                .map(|a| piece(36.0 * a.cos(), 36.0 * a.sin()))
                .collect()
        };
        let pieces = of(&|x, y| prong(0.4, x, y)).join(", ");
        let mut slots = of(&|_, y| slot(0.6, y));
        slots.sort();
        slots.dedup();
        let [(up, why), (down, _)] = slides_off(&hub_on_prongs(&pieces, &slots.join(", ")), 2);
        assert_eq!((up, down), (Indeterminate, Pass), "{n}: {why}");
        if n > 2 {
            let [(up, why), _] = slides_off(&hub_on_prongs(&pieces, ""), 2);
            assert_eq!(up, Pass, "{n} in a closed hub: {why}");
        }
    }
}

// Value: protects=ordinary pins that are no full cylinder hold their hub under a cap, and let it go where
// nothing is above it: a tube with one, two or four slits, a cross, a shaft with a flat or a keyway,
// a splined one; all but the cross in a clamp hub (slotted on one side) too; fails_when=pieces hold
// nowhere (undecided); why_new=pieces were counted without a look at what is between them; seam=none;
// no_claim=a cross in a slotted hub (undecided)
#[test]
fn pins_in_pieces_hold_an_ordinary_hub() {
    let shank = "up(8mm, -1mm, 18mm)";
    let bar = |half: f64, turn: f64| {
        format!("rotate(slab(-10mm, 10mm, -{half}mm, {half}mm, 0mm, 20mm), 0, 0, 1, {turn}deg)")
    };
    let slit = "slab(0mm, 10mm, -0.5mm, 0.5mm, 0mm, 20mm)";
    let tube = |cuts: &str| format!("cut({shank}, fuse(up(6.4mm, 0mm, 20mm), {cuts}))");
    let teeth: Vec<String> = (0..10)
        .map(|k| {
            format!(
                "rotate(slab(0mm, 3.98mm, -0.6mm, 0.6mm, -1mm, 18mm), 0, 0, 1, {}deg)",
                36 * k
            )
        })
        .collect();
    let hollow = format!("cut({shank}, up(6.4mm, 0mm, 20mm))");
    for (what, pin, clamped) in [
        ("one slit", tube(slit), true),
        ("two slits", tube(&bar(0.5, 10.0)), true),
        (
            "four slits",
            tube(&[bar(0.5, 10.0), bar(0.5, 100.0)].join(", ")),
            true,
        ),
        ("tube", hollow, true),
        (
            "cross",
            format!(
                "intersect({shank}, fuse({}, {}))",
                bar(0.8, 0.0),
                bar(0.8, 90.0)
            ),
            false,
        ),
        (
            "flat",
            format!("cut({shank}, slab(3mm, 10mm, -10mm, 10mm, 0mm, 20mm))"),
            true,
        ),
        (
            "keyway",
            format!("cut({shank}, slab(2.2mm, 10mm, -1.5mm, 1.5mm, 0mm, 20mm))"),
            true,
        ),
        (
            "splines",
            format!("up(6.6mm, -1mm, 18mm), {}", teeth.join(", ")),
            true,
        ),
    ] {
        for cut in ["", SLOT].into_iter().take(1 + usize::from(clamped)) {
            let hub = bored(cut);
            let [(up, why), (down, _)] =
                slides_off(&hub_on(&format!("{pin}, {CAP}"), &hub, "", ""), 2);
            assert_eq!((up, down), (Pass, Pass), "{what} {cut}: {why}");
            let [(up, why), _] = slides_off(&hub_on(&pin, &hub, "", ""), 2);
            assert_eq!(up, Fail, "{what} {cut}: {why}");
        }
    }
    // Half a tube, by its wall of 1.5 mm, in a hub with a slot of 0.3 mm that no ray meets.
    let half = format!(
        "cut({shank}, fuse(up(5mm, 0mm, 20mm), slab(-10mm, -0.2mm, -10mm, 10mm, 0mm, 20mm)))"
    );
    let thin = "rotate(slab(0mm, 20mm, -0.15mm, 0.15mm, 1mm, 9mm), 0, 0, 1, 2.8deg)";
    let src = hub_on(&format!("{half}, {CAP}"), &bored(thin), "", "");
    let [(up, why), (down, _)] = slides_off(&src, 2);
    assert_eq!((up, down), (Pass, Pass), "{why}");
}

/// The pin's and the bore's radius, and the grid of [`Sideways::leaves`] (mm).
const R: f64 = 20.0;
const BORE: f64 = 20.5;
const GRID: f64 = 0.5;

/// A pin of round pieces `(x, y, radius)` in a round hub cut by slots along +x, `(y, half width)`, seen
/// along the axis.
struct Sideways {
    pieces: Vec<[f64; 3]>,
    slots: Vec<(f64, f64)>,
    /// The hub's outer radius.
    rim: f64,
}

impl Sideways {
    /// Whether the pieces, `more` mm fatter, are clear of the hub when moved by `(x, y)` and turned.
    fn clear(&self, (x, y, turn): (f64, f64, f64), more: f64) -> bool {
        let hub = |x: f64, y: f64| {
            let slot = |s: &(f64, f64)| x > 0.0 && (y - s.0).abs() < s.1;
            (BORE..self.rim).contains(&x.hypot(y)) && !self.slots.iter().any(slot)
        };
        let (s, c) = turn.sin_cos();
        self.pieces.iter().all(|&[a, b, r]| {
            let (px, py) = (x + c * a - s * b, y + s * a + c * b);
            let round = |k: u32| {
                let (s, c) = (TAU * f64::from(k) / 12.0).sin_cos();
                hub(px + (r + more) * c, py + (r + more) * s)
            };
            px.hypot(py) + r + more < BORE || (!hub(px, py) && !(0..12).any(round))
        })
    }

    /// Whether a way out was found: straight along +x once turned by `turn`, or step by step over
    /// places and turns [`GRID`] apart. The pieces are taken so much fatter that every way found is one.
    fn leaves(&self, turn: f64) -> bool {
        let mut along = (0..600).map(|k| (0.1 * f64::from(k), 0.0, turn));
        if along.all(|at| self.clear(at, 0.06)) {
            return true;
        }
        let round = (TAU * R / GRID).ceil() as i32;
        let turn = |k: i32| TAU * f64::from(k) / f64::from(round);
        let far = (self.rim + R + 1.0) / GRID;
        let side = 2 * far as i32 + 5;
        let place =
            |(x, y, k): (i32, i32, i32)| ((k * side + y + side / 2) * side + x + side / 2) as usize;
        let mut seen = vec![false; (round * side * side) as usize];
        let mut next = VecDeque::from([(0, 0, 0)]);
        while let Some((x, y, k)) = next.pop_front() {
            if f64::from(x).hypot(f64::from(y)) > far {
                return true;
            }
            for to in [
                (x + 1, y, k),
                (x, y + 1, k),
                (x - 1, y, k),
                (x, y - 1, k),
                (x, y, (k + 1) % round),
                (x, y, (k + round - 1) % round),
            ] {
                let at = (f64::from(to.0) * GRID, f64::from(to.1) * GRID, turn(to.2));
                if !std::mem::replace(&mut seen[place(to)], true)
                    && self.clear(at, 0.5 * GRID + 0.05)
                {
                    next.push_back(to);
                }
            }
        }
        false
    }
}

struct Drawn {
    src: String,
    /// How far (mm) the hub slides until its foot leaves the pin's; until the pieces are only in its lower,
    /// slotted part; until they are out.
    foot: f64,
    closed: f64,
    off: f64,
    leaves: bool,
    /// The pieces are ones the rays must see.
    seen: bool,
    stop: Option<f64>,
}

/// A hub on a pin whose foot carries pieces: prongs, or a tube with slits. The hub's lower 4 mm may have
/// slots, for every piece or for some; its upper 2 mm are closed. A cap round the pin above it, or none.
fn hub_on_pieces(r: &mut Random) -> Drawn {
    let on_rays = r.one_in(2);
    let thin = r.one_in(2);
    let mut pieces: Vec<[f64; 3]> = Vec::new();
    let (foot, end) = (r.mm(0.5, 3.0), 8.0 + r.mm(1.0, 12.0));
    let tall = |solid: &str| format!("move({solid}, 0mm, 0mm, {}mm)", 1.9 + foot);
    let len = end - foot - 1.9;
    let (made, seen) = if r.one_in(3) {
        // A tube with slits, as round pieces side by side.
        let (wall, slits, wide) = (
            r.mm(2.2, 5.0),
            [1, 2, 4][(r.next() % 3) as usize],
            r.mm(0.5, 8.0),
        );
        let first = r.mm(0.0, 3.6) * 100.0;
        let middle = R - 0.5 * wall;
        let mut cuts = vec![format!(
            "cylinder({}mm, {}mm, datum_z())",
            2.0 * (R - wall),
            len
        )];
        for k in 0..slits {
            let turn = first + 360.0 / f64::from(slits) * f64::from(k);
            cuts.push(format!(
                "rotate(slab(0mm, 25mm, -{0}mm, {0}mm, 0mm, {len}mm), 0, 0, 1, {turn}deg)",
                0.5 * wide
            ));
        }
        for k in 0..480 {
            let at = 0.75 * f64::from(k);
            let free = (0..slits).all(|n| {
                let off = (at - first - 360.0 / f64::from(slits) * f64::from(n)).to_radians();
                off.cos() < 0.0 || (R * off.sin()).abs() > 0.5 * wide
            });
            if free {
                let (s, c) = at.to_radians().sin_cos();
                pieces.push([middle * c, middle * s, 0.5 * wall]);
            }
        }
        let tube = format!(
            "cut(cylinder({}mm, {len}mm, datum_z()), fuse({}))",
            2.0 * R,
            cuts.join(", ")
        );
        (vec![tall(&tube)], true)
    } else {
        let n = 2 + r.next() % 4;
        let mut at: Vec<f64> = Vec::new();
        let ring = [0.9, 0.75, 0.6][(r.next() % 3) as usize] * R;
        while (at.len() as u64) < n {
            let a = match on_rays {
                true => 22.5 * (r.next() % 16) as f64,
                false => r.mm(0.0, 3.6) * 100.0,
            };
            if at
                .iter()
                .all(|b| (a - b + 540.0_f64).rem_euclid(360.0) - 180.0 != 0.0)
            {
                at.push(a);
            }
        }
        at.sort_by(f64::total_cmp);
        let fat = if thin { r.mm(0.2, 0.4) } else { r.mm(0.5, 1.9) };
        for a in &at {
            let (s, c) = a.to_radians().sin_cos();
            pieces.push([ring * c, ring * s, fat]);
        }
        let mut gaps = (0..at.len()).map(|k| {
            let next = at.get(k + 1).copied().unwrap_or(at[0] + 360.0);
            next - at[k]
        });
        let seen = on_rays && gaps.all(|g| g < 140.0);
        let prong = |p: &[f64; 3]| {
            tall(&format!(
                "move(cylinder({}mm, {len}mm, datum_z()), {}mm, {}mm, 0mm)",
                2.0 * p[2],
                p[0],
                p[1]
            ))
        };
        (pieces.iter().map(prong).collect(), seen)
    };
    // The slots: at the height of each piece as the hub is turned to them, some left out.
    let mut turn = r.mm(0.0, 3.6) * 100.0;
    let along = |turn: f64, p: &[f64; 3]| {
        let (s, c) = (-turn).to_radians().sin_cos();
        s * p[0] + c * p[1]
    };
    let mut slots: Vec<(f64, f64)> = Vec::new();
    if !r.one_in(4) && pieces.len() < 10 {
        let play = r.mm(0.12, 0.8);
        // (Turned so that 64 rays round the bore meet no slot, if there is such a turn.)
        let missed = |turn: f64| {
            pieces.iter().all(|p| {
                let ray = |k: i32| (5.625 * f64::from(k) - turn).to_radians();
                (0..64)
                    .map(ray)
                    .all(|a| a.cos() < 0.0 || (20.8 * a.sin() - along(turn, p)).abs() > p[2] + play)
            })
        };
        let hidden = (0..500)
            .map(|k| turn + 0.72 * f64::from(k))
            .find(|t| missed(*t));
        turn = hidden.unwrap_or(turn);
        for p in &pieces {
            if !r.one_in(12) {
                slots.push((along(turn, p), p[2] + play));
            }
        }
    } else if r.one_in(2) {
        slots.push((0.0, r.mm(0.3, 14.0)));
    }
    let rim = if r.one_in(2) { 36.0 } else { r.mm(22.0, 30.0) };
    let seen_along = Sideways {
        rim,
        pieces: pieces.clone(),
        slots: slots.clone(),
    };
    let leaves = !slots.is_empty() && seen_along.leaves(-turn.to_radians());
    let mut holes = vec![format!("up({}mm, 1mm, 9mm)", 2.0 * BORE)];
    for (y, half) in &slots {
        holes.push(format!(
            "rotate(slab(0mm, 50mm, {}mm, {}mm, 1mm, 6mm), 0, 0, 1, {turn}deg)",
            y - half,
            y + half
        ));
    }
    let gap = match r.next() % 6 {
        0 => None,
        1 | 2 => Some(r.mm(0.2, end)),
        _ => Some((end - r.mm(2.0, 6.0)).max(foot)),
    };
    let mut base = vec![
        "slab(-50mm, 70mm, -50mm, 50mm, -5mm, 0mm)".to_string(),
        "slab(65mm, 70mm, -50mm, 50mm, -1mm, 50mm)".to_string(),
        format!("up({}mm, -1mm, {}mm)", 2.0 * R, 2.0 + foot),
    ];
    base.extend(made);
    if let Some(gap) = gap {
        base.push(format!(
            "cut(slab(-50mm, 70mm, -50mm, 50mm, {}mm, {}mm), up(40.6mm, 0mm, 60mm))",
            8.0 + gap,
            10.0 + gap
        ));
    }
    let body = format!(
        "    let base = fuse({});
    let hub = cut(up({}mm, 2mm, 8mm), {});
    pivot(provide(base.pin, Fit {{ d: 40mm }}, up(40mm, 2mm, 8mm)), provide(hub.bore, Fit {{ d: 41mm }}, up(41mm, 2mm, 8mm)));\n",
        base.join(", "),
        2.0 * rim,
        match &holes[..] {
            [bore] => bore.clone(),
            _ => format!("fuse({})", holes.join(", ")),
        }
    );
    Drawn {
        src: UP.to_string() + &super::machine(&body, "base, hub"),
        foot,
        closed: if slots.is_empty() {
            end - 2.0
        } else {
            end - 6.0
        },
        off: end - 2.0,
        leaves,
        seen,
        stop: gap,
    }
}

// Value: protects=random prongs and slitted tubes in hubs with and without slots for them: a cap is a
// stop only where the hub cannot have left the pieces sideways before it, by a search over every place and
// turn of the hub in plan view; what is closed holds; fails_when=pieces count as a whole where the hub has slots for them
// (a false pass), or do not hold a closed hub (undecided); why_new=no pin was in pieces; seam=none;
// no_claim=pieces in the slotted part of a hub that the search finds no way out of, prongs no ray
// meets or that leave more than 140 degrees free
#[test]
fn a_hub_on_pieces_is_held_only_where_it_cannot_leave_them_sideways() {
    let mut wrong = Vec::new();
    let mut count = [0; 4];
    for seed in 0..super::cases() {
        let d = hub_on_pieces(&mut Random(seed * 6101 + 5));
        let [(up, why), (down, _)] = slides_off(&d.src, 2);
        let near = super::NEAR_MM;
        // From here on it can be off, and up to here it is shown to be held.
        let may = if d.leaves {
            d.foot.max(d.off - 4.0)
        } else {
            d.off
        };
        let must = if d.seen { d.foot.max(d.closed) } else { d.foot };
        let right = match (up, d.stop) {
            (Pass, Some(s)) => s < may + near,
            (Pass, None) => false,
            (Fail, Some(s)) => s > d.off - near,
            (Fail, None) => true,
            (Indeterminate, Some(s)) => s > must - near && (s < d.off + near || !d.seen),
            (Indeterminate, None) => false,
        };
        count[up as usize % 3] += 1;
        count[3] += usize::from(d.leaves && d.stop.is_some_and(|s| s > may && s < d.off));
        if !right || down != Pass {
            wrong.push(format!(
                "{seed}: foot {:.2} closed {:.2} off {:.2} leaves {} seen {} stop {:?}: {up:?} {down:?}, {why}\n{}",
                d.foot, d.closed, d.off, d.leaves, d.seen, d.stop, d.src
            ));
        }
    }
    println!(
        "verdicts {:?}, a way out before the stop {}",
        &count[..3],
        count[3]
    );
    assert!(
        wrong.is_empty(),
        "{} wrong\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}
