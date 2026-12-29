//! A second look at a boolean whose volumes say that one operand lies wholly in another, or that they share nothing.
//!
//! The operands allow such a volume whether it is right or not. A point well inside a solid tells: the kernel's
//! classifier says whether it lies in the other operand as well. A point near a wall says nothing, and neither does one
//! whose place cannot be told.

use std::f64::consts::PI;

use occt_bop::Operation;
use occt_gp::Pnt;
use occt_parallel::work;
use occt_topo::Shape;

use crate::bounds::wide_box;
use crate::error::Answer;
use crate::operands::{common_room, Operands, Placed, NEAR_A_WALL};

/// As much of a solid, as a part of its volume, may lie outside of another one that it is said to lie wholly in, or inside
/// of one that it is said to share nothing with.
const ALL_BUT: f64 = 1e-6;

/// How far a sum of volumes may be off by rounding, as a part of it.
const ROUNDING: f64 = 1e-11;

/// How far (mm³) volumes that are `sum` together may be off, where their errors are `unsure` together.
pub(crate) fn off(sum: f64, unsure: f64) -> f64 {
    ROUNDING * sum + unsure
}

/// Whether `volume` is next to nothing for a solid of the volume `whole`. The volumes are off by `off` at most.
pub(crate) fn is_little(volume: f64, whole: f64, off: f64) -> bool {
    volume <= ALL_BUT * whole + off
}

/// A ball around a point well inside a solid that lies in that solid, and wholly in or wholly outside of another one.
pub(crate) struct Ball {
    pub at: Pnt,
    room: f64,
}

impl Ball {
    /// Its volume (mm³).
    pub fn volume(&self) -> f64 {
        4.0 / 3.0 * PI * self.room.powi(3)
    }

    /// Whether it is certainly more than `volume` (mm³).
    pub fn exceeds(&self, volume: f64) -> bool {
        0.99 * self.volume() > volume
    }
}

/// The largest ball that lies in both solids around a point deep in one of them.
pub(crate) fn ball_in_both(a: &Placed, b: &Placed) -> Answer<Option<Ball>> {
    let mut largest: Option<Ball> = None;
    let Some(common) = a.common_box(b)? else {
        return Ok(largest);
    };
    for (solid, other) in [(a, b), (b, a)] {
        let there = other.towards(solid);
        for deep in solid.known.middles()? {
            work::tick();
            let at = deep.at.transformed(solid.place().transformation());
            if !common.holds(&at) {
                continue;
            }
            let room = other.known.room_around(&deep.at.transformed(&there));
            let mut room = room.unwrap_or(0.0);
            if room > NEAR_A_WALL {
                room = room.min(solid.known.room_of(deep));
            }
            if room > largest.as_ref().map_or(NEAR_A_WALL, |ball| ball.room) {
                largest = Some(Ball { at, room });
            }
        }
    }
    Ok(largest)
}

/// A ball of more than `most` mm³ in `solid` that lies outside of all of the solids `around`, around one of a few points
/// of `solid`.
pub(crate) fn ball_outside(solid: &Placed, around: &[Placed], most: f64) -> Answer<Option<Ball>> {
    let there: Vec<_> = around.iter().map(|other| other.towards(solid)).collect();
    let points = solid.known.centre()?.into_iter();
    for deep in points.chain(solid.known.across()?) {
        work::tick();
        let mut places = around.iter().zip(&there);
        // (Where that cannot be told it may lie in there.)
        if places.any(|(other, to)| other.known.has(&deep.at.transformed(to)).unwrap_or(true)) {
            continue;
        }
        let mut room = solid.known.room_of(deep);
        for (other, to) in around.iter().zip(&there) {
            work::tick();
            if room > NEAR_A_WALL {
                let wall = other.known.to_the_wall(&deep.at.transformed(to));
                room = room.min(wall.unwrap_or(0.0));
            }
        }
        let at = deep.at.transformed(solid.place().transformation());
        let ball = Ball { at, room };
        if room > NEAR_A_WALL && ball.exceeds(most) {
            return Ok(Some(ball));
        }
    }
    Ok(None)
}

/// What the volumes of a boolean say of its operands, which are told by their numbers.
#[derive(Clone, Debug, PartialEq)]
enum Said {
    /// All of `small` but `rest` (mm³) lies in those `around`.
    Inside {
        small: usize,
        around: Vec<usize>,
        rest: f64,
    },
    /// Two share no more than this (mm³).
    Nothing([usize; 2], f64),
}

/// What it says that a `kind` of operands with these `volumes` has the volume `result`. They are off by `off` at most, all
/// together. Nothing for most booleans.
fn said(kind: Operation, volumes: &[f64], result: f64, off: f64) -> Vec<Said> {
    let mut all = Vec::new();
    if !off.is_finite() || volumes.len() < 2 {
        return all;
    }
    let little = |volume: f64, i: usize| is_little(volume, volumes[i], off);
    let count = volumes.len();
    let sum: f64 = volumes.iter().sum();
    if kind == Operation::Fuse {
        let largest = (1..count).fold(0, |k, i| if volumes[i] > volumes[k] { i } else { k });
        let (rest, shared) = (result - volumes[largest], sum - result);
        for i in 0..count {
            work::tick();
            if i != largest && little(rest, i) {
                let around = vec![largest];
                all.push(Said::Inside {
                    small: i,
                    around,
                    rest,
                });
            }
            let lesser = |j: &usize| little(shared, i) && little(shared, *j);
            all.extend((0..i).filter(lesser).map(|j| Said::Nothing([j, i], shared)));
        }
        return all;
    }
    // What the first shares with the others together.
    let shared = match kind {
        Operation::Cut => volumes[0] - result,
        _ => result,
    };
    let others = sum - volumes[0];
    if little(volumes[0] - shared, 0) {
        all.push(Said::Inside {
            small: 0,
            around: (1..count).collect(),
            rest: volumes[0] - shared,
        });
    }
    for i in 1..count {
        work::tick();
        if little(others - shared, i) {
            all.push(Said::Inside {
                small: i,
                around: vec![0],
                rest: others - shared,
            });
        }
        if little(shared, i) && little(shared, 0) {
            all.push(Said::Nothing([0, i], shared));
        }
    }
    all
}

/// A point that shows that the `kind` of the operands `shapes`, of these `volumes`, has not the volume `result`, in words
/// that go behind "the geometry kernel returned a wrong solid: ". The volumes are `unsure` by so much together. `in_both`:
/// what [`ball_in_both`] said of the two operands, if it was asked.
pub(crate) fn against(
    kept: &Operands,
    kind: Operation,
    shapes: &[Shape],
    volumes: &[f64],
    (result, unsure): (f64, f64),
    in_both: Option<&Option<Ball>>,
) -> Answer<Option<String>> {
    let off = off(volumes.iter().sum(), unsure);
    let all = said(kind, volumes, result, off);
    if all.is_empty() {
        return Ok(None);
    }
    // (No solids for one that has faces which bound none.)
    let solids = |i: usize| -> Answer<Vec<Placed>> {
        let pieces = kept.pieces(&kept.of(&shapes[i])?)?;
        let solids = pieces.into_iter().map(|piece| piece.body.ok());
        Ok(solids.collect::<Option<_>>().unwrap_or_default())
    };
    let told = |at: Pnt, what: &str| {
        let [x, y, z] = [at.x(), at.y(), at.z()];
        Ok(Some(format!("{what} ({x:.4}, {y:.4}, {z:.4})")))
    };
    for one in all {
        work::tick();
        match one {
            Said::Inside {
                small,
                around,
                rest,
            } => {
                let around = around.into_iter().map(solids);
                let around = around.collect::<Answer<Vec<_>>>()?;
                if around.iter().any(Vec::is_empty) {
                    continue;
                }
                let around = around.concat();
                for solid in &solids(small)? {
                    work::tick();
                    if let Some(ball) = ball_outside(solid, &around, rest.max(0.0) + off)? {
                        let what = "one as if all of an operand lay in the others, and it alone holds the point";
                        return told(ball.at, what);
                    }
                }
            }
            Said::Nothing(two, shared) => {
                let what = "one as if the operands shared nothing, and two of them hold the point";
                let most = shared.max(0.0) + off;
                if let Some(ball) = in_both {
                    if let Some(ball) = ball.as_ref().filter(|ball| ball.exceeds(most)) {
                        return told(ball.at, what);
                    }
                    continue;
                }
                // (Before anything is known of their solids, which takes longer.)
                let [a, b] = two.map(|k| wide_box(&shapes[k]));
                if common_room(&a?, &b?).is_none() {
                    continue;
                }
                let (xs, ys) = (solids(two[0])?, solids(two[1])?);
                for x in &xs {
                    work::tick();
                    for y in &ys {
                        work::tick();
                        if let Some(ball) = ball_in_both(x, y)?.filter(|ball| ball.exceeds(most)) {
                            return told(ball.at, what);
                        }
                    }
                }
            }
        }
    }
    Ok(None)
}

#[cfg(test)]
pub(crate) mod tests;
