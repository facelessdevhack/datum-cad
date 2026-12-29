//! Whether a cavity can be cut with a swept volume: one is cut with it, by the same boolean as in a `cut` of datum's, with
//! its second try.
//!
//! A volume can be a valid solid, seen from both sides, and the volume of its part all over, and still every block it is cut
//! from comes out wrong or not at all. No look at the volume alone tells all the reasons for that.
//!
//! The block stands square to the move, with the part in it and as much room on every side as the part is wide. The volume
//! comes out of its upper side ([`opening`]). The kernel looks closer at two faces only if their boxes meet, and those of
//! walls are thin only where they stand upright: for a move along 1 2 3 a block that lies along the axes takes two to four
//! times the work.
//!
//! What is left has to be a valid solid that has every face of the volume below the opening once, none above it, and the
//! other sides of the block whole. There is but one solid with that surface: the block without what of the volume is in it.
//! So its volume need not be measured, which takes as long as the cut.

use occt_bop::Operation;
use occt_gp::Pnt;
use occt_parallel::work;
use occt_prim::api::MakeBox;
use occt_topo::brep::tool;
use occt_topo::{topods, Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use super::spots::{spots, Spot};
use super::{Step, Stop};
use crate::booleans::{built, sound, what_is_wrong};
use crate::bounds::{tight_box, wide_box};
use crate::brep::is_valid;
use crate::error::{in_words, Answer, Failure};

/// How a refusal begins.
const NO_CUT: &str = "a block cannot be cut with it";

/// Why no cavity comes of a volume, and the places that are known to be the reason.
pub(super) struct NoCavity {
    pub why: String,
    pub at: Vec<Spot>,
}

/// A face of the volume, and from which height to which it reaches.
struct Reach {
    face: Shape,
    from: f64,
    to: f64,
}

/// Cuts `volume` out of a block: what a part in the box from `low` to `high` passes through on a move of `travel` along +z.
/// None if a cavity comes of it. Of a wrong cavity the edges looser than `loose` (mm) are told as well, and about `most`
/// places.
pub(super) fn no_cavity(
    volume: &Shape,
    [low, high]: [[f64; 3]; 2],
    travel: f64,
    (loose, most): (f64, usize),
) -> Step<Option<NoCavity>> {
    let room = (0..3).map(|i| high[i] - low[i]).fold(0.0, f64::max);
    // So low that there is nothing but upright walls, if the travel is a third longer than the part is high. That is the way
    // to cut a cavity, and the cheapest.
    let above = room.min(travel / 6.0);
    let mut window = [high[2] + above / 2.0, high[2] + above * 1.5];
    if above / 2.0 < loose {
        // No side of a block fits between faces that are as near to each other as an edge may be loose. The volume stays
        // inside.
        window = [1.0, 2.0].map(|part| high[2] + travel + room * part);
    }
    let (faces, level) = opening(volume, window)?;
    let mut block = MakeBox::from_corners(
        &Pnt::new(low[0] - room, low[1] - room, low[2] - room),
        &Pnt::new(high[0] + room, high[1] + room, level),
    );
    let block = block.solid()?.into_shape();
    let mut at = None;
    let cut = in_words(NO_CUT, || {
        let (blocks, volumes) = ([block.clone()], [volume.clone()]);
        let made = built(Operation::Cut, &blocks, &volumes);
        at = what_is_wrong(&made).and_then(|wrong| wrong.at);
        sound(made, &blocks, &volumes).map_err(Failure::without_code)
    });
    let refused = |what: &str, at| {
        Ok(Some(NoCavity {
            why: format!("{NO_CUT}: {what}"),
            at,
        }))
    };
    let cut = match cut {
        Ok(cut) => cut,
        Err(why) => {
            // A place on the block's own edges is none of the volume.
            let is_of_volume = |p: &Pnt| {
                let p = [p.x(), p.y()];
                (0..2).all(|i| (low[i] - room / 2.0..high[i] + room / 2.0).contains(&p[i]))
            };
            let at = at.filter(is_of_volume);
            let at = at.map(|at| Spot { at, why: NO_CUT });
            return Ok(Some(NoCavity {
                why,
                at: at.into_iter().collect(),
            }));
        }
    };
    let left = cut.shape();
    let is_solid = Explorer::find(left, ShapeEnum::Solid).more()
        && !Explorer::new(left, ShapeEnum::Face, ShapeEnum::Solid).more();
    if !is_solid {
        return refused("no solid is left", Vec::new());
    }
    if !is_valid(left)? {
        let what = "what is left is not a valid solid";
        return refused(what, spots(left, loose, most)?);
    }
    let mut there = IndexedMapOfShape::new();
    for face in Explorer::find(left, ShapeEnum::Face) {
        work::tick();
        if there.contains(&face) {
            return refused("what is left has a face twice", corner_of(&face)?);
        }
        there.add(&face);
    }
    // Whether all of a face, or nothing of it, is a part of what is left.
    let is_there = |face: &Shape, all: bool| match cut.modified(face) {
        [] => there.contains(face) == all,
        pieces => pieces.iter().all(|piece| there.contains(piece) == all),
    };
    for Reach { face, from, to } in &faces {
        work::tick();
        if (*to < level && !is_there(face, true)) || (*from > level && !is_there(face, false)) {
            let what = "what is left does not have the faces of the volume";
            return refused(what, corner_of(face)?);
        }
    }
    for side in Explorer::find(&block, ShapeEnum::Face) {
        let (_, _, from, ..) = wide_box(&side)?.get()?;
        if from < high[2] && !is_there(&side, true) {
            return refused("a side of the block is not whole", Vec::new());
        }
    }
    Ok(None)
}

/// The faces of `volume`, and at which height between `from` and `to` the block ends: there the volume goes on. No face of
/// the volume may lie in that side of the block or only touch it, for that is a question of its own. So of all heights in
/// between where a face begins or ends the two next to it are the farthest apart.
fn opening(volume: &Shape, [from, to]: [f64; 2]) -> Answer<(Vec<Reach>, f64)> {
    let mut faces = Vec::new();
    let mut heights = vec![from, to];
    for face in Explorer::find(volume, ShapeEnum::Face) {
        let reach = reach_of(face, from, to)?;
        heights.extend(
            [reach.from, reach.to]
                .iter()
                .filter(|z| (from..to).contains(z)),
        );
        faces.push(reach);
    }
    heights.sort_by(f64::total_cmp);
    let mut widest = (0.0, (from + to) / 2.0);
    for pair in heights.windows(2) {
        if pair[1] - pair[0] > widest.0 {
            widest = (pair[1] - pair[0], (pair[0] + pair[1]) / 2.0);
        }
    }
    Ok((faces, widest.1))
}

/// Exactly, if one of the two heights may lie between `from` and `to`.
fn reach_of(face: Shape, from: f64, to: f64) -> Answer<Reach> {
    work::tick();
    // This box may be larger than the face.
    let (_, _, mut low, _, _, mut high) = wide_box(&face)?.get()?;
    if low < to && high > from {
        // Most of these go all the way through: the upright walls. Their corners say so, and an exact box takes long.
        let (mut lowest, mut highest) = (f64::INFINITY, f64::NEG_INFINITY);
        for corner in Explorer::find(&face, ShapeEnum::Vertex) {
            let z = tool::pnt(&topods::vertex(&corner)?).z();
            (lowest, highest) = (lowest.min(z), highest.max(z));
        }
        if lowest > from || highest < to {
            (_, _, low, _, _, high) = tight_box(&face)?.get()?;
        }
    }
    Ok(Reach {
        face,
        from: low,
        to: high,
    })
}

fn corner_of(face: &Shape) -> Step<Vec<Spot>> {
    let Some(corner) = Iterator::next(&mut Explorer::find(face, ShapeEnum::Vertex)) else {
        return Ok(Vec::new());
    };
    let at = tool::pnt(&topods::vertex(&corner)?);
    Ok::<_, Stop>(vec![Spot { at, why: NO_CUT }])
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::mend::polyhedron;
    use super::super::Sweep;
    use super::*;
    use crate::context::private_copy;

    /// How loose an edge may be, and how many places are told.
    const TOLD: (f64, usize) = (1e-2, 40);

    fn cuboid(from: [f64; 3], to: [f64; 3]) -> Shape {
        let [from, to] = [from, to].map(|p| Pnt::new(p[0], p[1], p[2]));
        let solid = MakeBox::from_corners(&from, &to).solid().unwrap();
        solid.into_shape()
    }

    /// A box of 10 x 8 x 6 mm that moved up by 20, with a tongue on its side at x = 10, from height 2 to 25: it leaves the
    /// box where y is 3 to 3.2, by 0.0001 mm, and comes back into it through that side at y = 3.75.
    pub(in crate::swept) fn with_a_tongue() -> Shape {
        let mut points = Vec::new();
        for z in [0.0, 26.0] {
            points.extend([[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]].map(|p| (p, z)));
        }
        let tongue = [[10.0, 3.0], [10.0001, 3.5], [9.9999, 4.0], [10.0, 3.2]];
        for z in [2.0, 25.0] {
            points.extend(tongue.map(|p| (p, z)));
        }
        let points: Vec<Pnt> = (points.iter())
            .map(|&([x, y], z)| Pnt::new(x, y, z))
            .collect();
        let faces = [
            vec![0, 3, 2, 1],
            vec![4, 5, 6, 7],
            vec![0, 1, 5, 4],
            vec![3, 7, 6, 2],
            vec![0, 4, 7, 3],
            vec![1, 2, 6, 15, 11, 8],
            vec![1, 8, 12, 15, 6, 5],
            vec![8, 9, 13, 12],
            vec![9, 10, 14, 13],
            vec![10, 11, 15, 14],
            vec![9, 8, 11, 10],
            vec![13, 14, 15, 12],
        ];
        polyhedron(&points, &faces).unwrap()
    }

    fn swept(part: &Shape, travel: f64) -> (Shape, [[f64; 3]; 2]) {
        let mut sweep = Sweep::default();
        let volume = sweep.run(part, travel).unwrap();
        (volume, [sweep.lo, sweep.hi])
    }

    #[test]
    fn a_volume_that_nothing_can_be_cut_with_is_told_with_the_place() {
        let part = [[0.0; 3], [10.0, 8.0, 6.0]];
        let wrong = with_a_tongue();
        assert!(is_valid(&wrong).unwrap() && is_valid(&wrong.reversed()).unwrap());
        let no = no_cavity(&wrong, part, 20.0, TOLD).unwrap().unwrap();
        assert!(no.why.starts_with(NO_CUT), "{}", no.why);
        assert!(no.why.contains("do not fit together"), "{}", no.why);
        let [spot] = no.at[..] else {
            panic!("{:?}", no.at)
        };
        let off = [spot.at.x() - 10.0, spot.at.y() - 3.5];
        assert!(off[0].abs() < 1e-3 && off[1].abs() < 0.51, "{spot:?}");
    }

    #[test]
    fn a_block_ends_above_the_part_and_on_no_face_of_the_volume() {
        // Steps of 1 mm, 10 mm long: 0 to 6 mm high.
        let mut ctx = crate::context::empty_ctx();
        let mut c = ctx.pin_mut();
        let mut part = c.box3(6.0, 10.0, 1.0).unwrap();
        for i in 1..6 {
            let step = c.box3(6.0 - f64::from(i), 10.0, 1.1).unwrap();
            let step = c.translate(step, 0.0, 0.0, f64::from(i) - 0.1).unwrap();
            part = c.fuse(part, step).unwrap();
        }
        let part = private_copy(c.shape(part).unwrap()).unwrap();
        // Shorter than the part is high, just as long, longer, and longer than any block.
        for travel in [0.5, 2.0, 5.0, 6.0, 8.0, 12.0, 20.0, 300.0] {
            let (volume, around) = swept(&part, travel);
            let above = travel.min(60.0) / 6.0;
            let window = [6.0 + above / 2.0, 6.0 + above * 1.5];
            let (faces, level) = opening(&volume, window).unwrap();
            assert!(level > 6.0 && level < 6.0 + travel, "{level} for {travel}");
            let near = |z: f64| (z - level).abs() < 0.1 * travel.min(1.0);
            let on = faces.iter().filter(|f| near(f.from) || near(f.to));
            assert_eq!(on.count(), 0, "{level} for {travel}");
            assert!(faces.iter().any(|f| f.from < level && f.to > level));
            let no = no_cavity(&volume, around, travel, TOLD).unwrap();
            assert!(no.is_none(), "{travel}: {}", no.unwrap().why);
        }
    }

    #[test]
    fn what_is_round_leaves_a_cavity() {
        let mut ctx = crate::context::empty_ctx();
        let mut c = ctx.pin_mut();
        let (ball, post) = (c.sphere(10.0).unwrap(), c.cone(4.0, 1.0, 9.0).unwrap());
        let both = c.fuse(ball, post).unwrap();
        for part in [ball, post, both] {
            let part = private_copy(c.shape(part).unwrap()).unwrap();
            // After the shortest one the volume ends too near to the part for a block to end in between.
            for travel in [0.05, 1.0, 5.0, 10.0, 60.0] {
                let (volume, around) = swept(&part, travel);
                let no = no_cavity(&volume, around, travel, TOLD).unwrap();
                assert!(no.is_none(), "{travel}: {}", no.unwrap().why);
            }
        }
    }

    #[test]
    fn the_steps_of_the_cut_are_counted() {
        let part = [[0.0; 3], [10.0, 8.0, 6.0]];
        let volume = cuboid(part[0], [10.0, 8.0, 26.0]);
        let cut = || no_cavity(&volume, part, 20.0, TOLD).unwrap().is_none();
        let (is_good, steps) = work::limited(u64::MAX, || (cut(), work::used())).unwrap();
        assert!(is_good && steps > 1000, "{steps}");
        assert!(work::limited(steps, cut).unwrap());
        assert!(work::limited(steps - 1, cut).is_err());
    }
}
