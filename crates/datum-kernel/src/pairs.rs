//! How far two shapes are apart, and what they share.
//!
//! The three measurements are [`distance_of`], [`separation_of`] and [`common_volume_of`]. The functions of
//! the bridge ask for one pair, a batch of pairs or all pairs within a shape, with the same answers.

use std::f64::consts::PI;
use std::slice::from_ref;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

use occt_bndbase::BndBox;
use occt_bop::Operation;
use occt_brepextrema::nearest::{crossing, nearest, within, ONE_POINT};
use occt_gp::XYZ;
use occt_parallel::work;
use occt_topo::brep::tool::{degenerated, tolerance_edge};
use occt_topo::top_exp::map_shapes;
use occt_topo::{Edge, Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use crate::batch::side_by_side;
use crate::booleans::boolean_of_groups;
use crate::bounds::wide_box;
use crate::context::{OcctCtx, UniquePtr};
use crate::error::{
    at_most, called, fail, in_words, keep_a_reserve, message, Answer, Failure, Result,
};
use crate::integral::{volume_properties, Integral};
use crate::operands::{common_room, Operands, Piece, Placed};
use crate::second_look::{ball_in_both, ball_outside, is_little, off, Ball};
use crate::skins::remedy_for;
use crate::transforms::{placed, placement};
use crate::types::PairAnswerRaw;
use crate::volumes::{area_of, centre_of, measured_volume_of};

/// What the queries of one batch learn about the operands they share. (Nothing: the context keeps that in its
/// [`Operands`], for all queries.)
#[derive(Debug, Default)]
pub struct SolidFacts {}

pub fn new_solid_facts() -> UniquePtr<SolidFacts> {
    UniquePtr::new(SolidFacts::default())
}

/// Below this (mm) two surfaces touch.
const TOUCHING: f64 = 1e-7;

/// Two solids that share no more than this (mm³) only touch.
const NOTHING_SHARED: f64 = 1e-6;

/// The distance of two points may be off by so much of the size of their coordinates: some digits of the last place.
const ROUNDING: f64 = 4.0 * f64::EPSILON;

/// How far (mm) the surfaces of `a` and `b` are apart, one inside the other or not. Exactly 0 when they touch or
/// cross: there the two points found are apart by the rounding of their coordinates.
fn gap_of(a: &Placed, b: &Placed) -> Answer<f64> {
    let Some(place) = nearest(&a.known.body, &b.known.body, &a.towards(b))? else {
        fail!("there is nothing to measure from");
    };
    let rounding = ONE_POINT.max(ROUNDING * (a.farthest() + b.farthest()));
    Ok(if place.distance <= rounding {
        0.0
    } else {
        place.distance
    })
}

/// Whether the surfaces of `a` and `b` are farther apart than `reach` (mm).
pub(crate) fn apart(a: &Placed, b: &Placed, reach: f64) -> Answer<bool> {
    Ok(within(&a.known.body, &b.known.body, &a.towards(b), reach)?.is_none())
}

/// Whether a solid of one holds a piece of the other. Their surfaces must be apart.
fn one_in_the_other(kept: &Operands, a: &Placed, b: &Placed) -> Answer<bool> {
    Ok(kept.holds(a, b)? || kept.holds(b, a)?)
}

/// How far (mm) `a` and `b` are apart. 0 when their surfaces touch or cross, and when one is a solid with the
/// other inside. (Inside of a solid in a compound it is the distance to the wall.)
fn distance_of(a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    let is_solid = |s: &Placed| s.shape.shape_type() == ShapeEnum::Solid;
    if gap > TOUCHING && ((is_solid(a) && a.holds(b)?) || (is_solid(b) && b.holds(a)?)) {
        return Ok(0.0);
    }
    Ok(gap)
}

/// How far (mm) `a` and `b` are apart, and 0 also when one lies inside a solid of the other.
fn separation_of(kept: &Operands, a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    if gap > TOUCHING && one_in_the_other(kept, a, b)? {
        return Ok(0.0);
    }
    Ok(gap)
}

/// Whether [`separation_of`] is more than `eps` (mm). That is known from the parts alone that come so near.
fn separation_exceeds_of(kept: &Operands, a: &Placed, b: &Placed, eps: f64) -> Answer<bool> {
    if eps < TOUCHING {
        return Ok(separation_of(kept, a, b)? > eps);
    }
    Ok(apart(a, b, eps)? && !one_in_the_other(kept, a, b)?)
}

/// What two bodies share: its volume (mm³), and itself if there is anything.
struct Shared {
    volume: Integral,
    body: Option<Shape>,
}

/// So many pairs of faces a boolean may cross. A million takes seconds and hundreds of megabytes. (The long triangles of
/// a round end face all meet in one corner: each meets every other.)
const MOST_FACE_PAIRS: usize = 5_000_000;

/// An error where a boolean of the two would take forever.
fn require_few_faces(a: &Placed, b: &Placed) -> Answer<()> {
    let faces = |s: &Placed| -> Answer<Vec<BndBox>> {
        let faces = Explorer::find(&s.shape, ShapeEnum::Face);
        faces.map(|f| wide_box(&f)).collect()
    };
    let count = |s: &Placed| Explorer::find(&s.shape, ShapeEnum::Face).count();
    let (n, m) = (count(a), count(b));
    if (n + m) * (n + m) / 2 < MOST_FACE_PAIRS {
        return Ok(());
    }
    // All faces near the other body with one another: those of one side share edges.
    let (around_a, around_b) = (wide_box(&a.shape)?, wide_box(&b.shape)?);
    let mut near = faces(a)?;
    near.retain(|f| !f.is_out(&around_b));
    let mut others = faces(b)?;
    others.retain(|f| !f.is_out(&around_a));
    near.append(&mut others);
    let start = |b: &BndBox| b.get().map_or(f64::INFINITY, |b| b.0);
    near.sort_by(|a, b| start(a).total_cmp(&start(b)));
    let mut pairs = 0;
    for (k, one) in near.iter().enumerate() {
        work::tick();
        let end = one.get().map_or(f64::INFINITY, |b| b.3);
        let beside = near[k + 1..].iter().take_while(|other| start(other) <= end);
        pairs += beside.filter(|other| !other.is_out(one)).count();
        if pairs > MOST_FACE_PAIRS {
            fail!("too many faces (or long triangles of a mesh) lie where the two meet to intersect them");
        }
    }
    Ok(())
}

/// What lies in one of `xs` and in one of `ys`. All go into one boolean, which crosses those of one side with
/// each other too, so that a place in two of `xs` counts once.
fn in_both(xs: &[Placed], ys: &[Placed]) -> Answer<Shared> {
    let solids = |of: &[Placed]| of.iter().map(|p| p.shape.clone()).collect();
    let made = boolean_of_groups(Operation::Common, solids(xs), solids(ys))
        .map_err(Failure::without_code)?;
    Ok(Shared {
        volume: measured_volume_of(made.shape())?,
        body: Some(made.shape().clone()),
    })
}

/// What two solids share. For an operation that keeps a reserve ([`keep_a_reserve`]): where the boolean uses up all the work,
/// it still tells between which volumes that lies.
fn shared_by(a: &Placed, b: &Placed) -> Answer<Shared> {
    // (Where that cannot be told the boolean has to say it.)
    if apart(a, b, TOUCHING).unwrap_or(false) {
        // One of them is wholly in the other or has all of the other around it. (Where each holds a part of
        // the surface of the other, one lies around a hollow of the other.)
        let whole = |s: &Placed| -> Answer<Shared> {
            let body = Some(s.shape.clone());
            Ok(Shared {
                volume: s.known.volume()?,
                body,
            })
        };
        match (a.holds(b)?, b.holds(a)?) {
            (false, false) => {
                return Ok(Shared {
                    volume: Integral::default(),
                    body: None,
                })
            }
            (true, false) => return whole(b),
            (false, true) => return whole(a),
            (true, true) => {}
        }
    }
    // (Kept for later, so it is not made with what is left for this boolean. An error is told where the volume is needed.)
    let _ = (a.known.volume(), b.known.volume());
    let shared = || {
        require_few_faces(a, b)?;
        let shared = in_both(from_ref(a), from_ref(b))?;
        require_shared(a, b, shared.volume)?;
        Ok(shared)
    };
    at_most(SHARED_WORK.load(Relaxed), shared).map_err(|why| still_known(a, b, why))
}

/// So many steps of work what two solids share may take: one to four minutes of computing. Few pairs need a tenth of it. The
/// limit of an operation grows with the faces of its shapes, and a check asks for many pairs: two meshes in nearly the same
/// place, or a mesh in the body it was made from, would take all of it each time.
static SHARED_WORK: AtomicU64 = AtomicU64::new(2_000_000_000);

/// For the tests: it may take so many.
pub(crate) fn set_shared_work(steps: u64) {
    SHARED_WORK.store(steps, Relaxed);
}

/// `why` nobody can tell what two solids share, with what is certain all the same: they share the largest ball that is seen
/// in both, and no more than the smaller one of them.
fn still_known(a: &Placed, b: &Placed, why: Failure) -> Failure {
    let bounds = || -> Answer<(f64, f64)> {
        let of = [a.known.volume()?, b.known.volume()?];
        let most = of.map(|of| (of.value + off(of.value, of.error)).next_up());
        let least = ball_in_both(a, b)?.map_or(0.0, |ball| 0.99 * ball.volume());
        Ok((least, f64::min(most[0], most[1])))
    };
    match bounds() {
        Ok((least, most)) if least <= most => why.between(least, most),
        _ => why,
    }
}

/// An error where it cannot be that `a` and `b` share `shared`, as a boolean says.
pub(crate) fn require_shared(a: &Placed, b: &Placed, shared: Integral) -> Answer<()> {
    let volume = shared.value;
    let remedy = || remedy_for(&[&a.shape, &b.shape]);
    let (of_a, of_b) = (a.known.volume()?, b.known.volume()?);
    let most = f64::min(of_a.value, of_b.value);
    if volume > most * (1.0 + 1e-6) + NOTHING_SHARED {
        fail!(
            "the boolean says that they share {volume} mm3, and one of them has only {most}{}",
            remedy()
        );
    }
    let least = shared_at_least(a, b, volume)?.map_or(0.0, |ball| ball.volume());
    if volume < 0.99 * least {
        fail!(
            "the boolean says that they share {volume} mm3, and it is more than {least:.3}{}",
            remedy()
        );
    }
    // (Else a collision would pass for none.)
    if volume <= NOTHING_SHARED {
        if let Some([x, y, z]) = where_they_cross(a, b)? {
            fail!(
                "the boolean says that they share nothing, but their faces cross at \
                 ({x:.4}, {y:.4}, {z:.4}){}",
                remedy()
            );
        }
    }
    // (Else one that only touches another would pass for one inside of it.)
    let off = off(
        of_a.value + of_b.value,
        of_a.error + of_b.error + shared.error,
    );
    for (solid, whole, other) in [(a, of_a.value, b), (b, of_b.value, a)] {
        let rest = whole - volume;
        if !off.is_finite() || !is_little(rest, whole, off) {
            continue;
        }
        if let Some(ball) = ball_outside(solid, from_ref(other), rest.max(0.0) + off)? {
            let [x, y, z] = [ball.at.x(), ball.at.y(), ball.at.z()];
            fail!(
                "the boolean says that they share {volume} mm3, all of one of them, but the point \
                 ({x:.4}, {y:.4}, {z:.4}) in it lies outside of the other{}",
                remedy()
            );
        }
    }
    Ok(())
}

/// A volume that two solids share for certain and that is cheap to see: the largest ball in both around the middle
/// of one of them. A boolean that takes one for apart from the other says far less. None where `volume`, what a boolean
/// says, is most of one of them: then nobody has to look.
fn shared_at_least(a: &Placed, b: &Placed, volume: f64) -> Answer<Option<Ball>> {
    if volume >= 0.5 * f64::min(a.known.volume()?.value, b.known.volume()?.value) {
        return Ok(None);
    }
    ball_in_both(a, b)
}

/// A place where a face of the one goes through the other, by a search of its own that ends soon. (The boolean looks for all
/// of them, and says so itself when it cannot tell.)
pub(crate) fn where_they_cross(a: &Placed, b: &Placed) -> Answer<Option<[f64; 3]>> {
    let place = crossing(&a.known.body, &b.known.body, &a.towards(b))?;
    let point = place.map(|place| place.points[0].transformed(a.place().transformation()));
    Ok(point.map(|p| [p.x(), p.y(), p.z()]))
}

/// For a boolean of two solids that says that they share `volume`: a ball that they share for certain, and where their faces
/// cross if it says that they share nothing.
pub(crate) fn seen_shared(
    kept: &Operands,
    a: &Shape,
    b: &Shape,
    volume: f64,
) -> Answer<(Option<Ball>, Option<[f64; 3]>)> {
    let (a, b) = (kept.of(a)?, kept.of(b)?);
    let least = shared_at_least(&a, &b, volume)?;
    let cross = if volume > NOTHING_SHARED {
        None
    } else {
        where_they_cross(&a, &b)?
    };
    Ok((least, cross))
}

/// For a boolean of operands that are not two single solids, such as results of earlier ones, that says that they share
/// `volume`: where a face of a solid of `a` goes through one of a solid of `b`, if it says that they share nothing.
pub(crate) fn seen_crossing(
    kept: &Operands,
    a: &Shape,
    b: &Shape,
    volume: f64,
) -> Answer<Option<[f64; 3]>> {
    // (The boxes first: most operands that share nothing only touch.)
    if volume > NOTHING_SHARED || common_room(&wide_box(a)?, &wide_box(b)?).is_none() {
        return Ok(None);
    }
    // (A face that bounds no solid shares nothing.)
    let solids = |s: &Shape| -> Answer<Vec<_>> {
        let pieces = kept.pieces(&kept.of(s)?)?;
        Ok(pieces.into_iter().filter_map(|p| p.body.ok()).collect())
    };
    let (xs, ys) = (solids(a)?, solids(b)?);
    for x in &xs {
        work::tick();
        for y in &ys {
            work::tick();
            if x.common_box(y)?.is_some() {
                if let Some(place) = where_they_cross(x, y)? {
                    return Ok(Some(place));
                }
            }
        }
    }
    Ok(None)
}

/// What two bodies share. An error of `what` where one is no body and may meet the other.
fn share(x: &Piece, y: &Piece, what: &str) -> Answer<Shared> {
    if x.body.is_err() || y.body.is_err() {
        let around = |p: &Piece| wide_box(&p.shape().shape);
        if around(x)?.is_out(&around(y)?) {
            return Ok(Shared {
                volume: Integral::default(),
                body: None,
            });
        }
    }
    shared_by(x.solid(what)?, y.solid(what)?)
}

/// The volume (mm³) that `a` and `b` share. Two solids of one operand that overlap count once.
///
/// Where that cannot be told for two of their solids, the error says between which volumes the whole lies: it is no less
/// than what any two share, and no more than all pairs together do.
fn common_volume_of(kept: &Operands, a: &Shape, b: &Shape) -> Answer<f64> {
    keep_a_reserve();
    let pieces = |s: &Shape| kept.pieces(&kept.of(s)?);
    let (xs, ys) = (pieces(a)?, pieces(b)?);
    // Solid by solid: one boolean of two compounds of many solids takes far more memory.
    let mut total = 0.0;
    // Of the range: how much two share at least, and all together at most (with how far each volume may be off, and every
    // sum rounded up: thousands of small ones are lost beside a large one). With one pair nobody asks.
    let (mut largest, mut most, mut untold) = (0.0_f64, 0.0_f64, None);
    let several = xs.len() * ys.len() > 1;
    let (mut of_x, mut of_y) = (vec![Vec::new(); xs.len()], vec![Vec::new(); ys.len()]);
    for (i, x) in xs.iter().enumerate() {
        work::tick();
        for (j, y) in ys.iter().enumerate() {
            work::tick();
            let shared = match share(x, y, "common_volume") {
                Ok(shared) => shared,
                Err(Failure::Between(low, high, why)) => {
                    largest = largest.max(low);
                    most = (most + high).next_up();
                    untold = untold.or(Some(*why));
                    continue;
                }
                Err(why) => return Err(why),
            };
            if several && shared.body.is_some() {
                // (A volume that is known is no error because nobody can say this of it.)
                let unsure = off_by(&shared).unwrap_or(f64::INFINITY);
                let shared = shared.volume.value;
                let off = off(shared, unsure);
                largest = largest.max((shared - off).next_down());
                most = (most + (shared + off).next_up()).next_up();
            }
            let shared = shared.volume.value;
            total += shared;
            if shared > NOTHING_SHARED {
                of_x[i].push(j);
                of_y[j].push(i);
            }
        }
    }
    let within_all = |why: Failure| why.between(largest, most);
    if let Some(why) = untold {
        return Err(within_all(why));
    }
    // That counts a place twice that lies in two solids of one operand. Those both meet the same solid of
    // the other one.
    let (groups_x, some_x) = overlapping(&xs, &of_y).map_err(within_all)?;
    let (groups_y, some_y) = overlapping(&ys, &of_x).map_err(within_all)?;
    if !some_x && !some_y {
        return Ok(total);
    }
    // By piece the number of its group.
    let mut in_group = vec![0; ys.len()];
    for (g, group) in groups_y.iter().enumerate() {
        work::tick();
        group.iter().for_each(|&j| in_group[j] = g);
    }
    let mut once = 0.0;
    for x in &groups_x {
        work::tick();
        let mut met: Vec<usize> = x
            .iter()
            .flat_map(|&i| &of_x[i])
            .map(|&j| in_group[j])
            .collect();
        met.sort_unstable();
        met.dedup();
        for y in met {
            work::tick();
            let of = |pieces: &[Piece], group: &[usize]| -> Answer<Vec<Placed>> {
                let solid = |&k: &usize| Ok(pieces[k].solid("common_volume")?.clone());
                group.iter().map(solid).collect()
            };
            let (x, y) = (of(&xs, x)?, of(&ys, &groups_y[y])?);
            let shared =
                at_most(SHARED_WORK.load(Relaxed), || in_both(&x, &y)).map_err(within_all)?;
            once += shared.volume.value;
        }
    }
    Ok(once)
}

/// `pieces` by their numbers in groups, so that no two groups share volume where the other operand is; and
/// whether any group has more than one. `partners`: for each solid of the other operand, those it shares
/// volume with.
fn overlapping(pieces: &[Piece], partners: &[Vec<usize>]) -> Answer<(Vec<Vec<usize>>, bool)> {
    // By piece the first one of its group.
    let mut first: Vec<usize> = (0..pieces.len()).collect();
    let mut some = false;
    for (n, of_one) in partners.iter().enumerate() {
        work::tick();
        for (at, &i) in of_one.iter().enumerate() {
            work::tick();
            for &j in &of_one[..at] {
                work::tick();
                let together = |of: &Vec<usize>| of.contains(&i) && of.contains(&j);
                if first[i] == first[j]
                    || partners[..n].iter().any(together)
                    || share(&pieces[i], &pieces[j], "common_volume")?.volume.value
                        <= NOTHING_SHARED
                {
                    continue;
                }
                let (from, to) = (first[i].max(first[j]), first[i].min(first[j]));
                first
                    .iter_mut()
                    .filter(|f| **f == from)
                    .for_each(|f| *f = to);
                some = true;
            }
        }
    }
    let group = |k| (0..pieces.len()).filter(|&i| first[i] == k).collect();
    let groups = (0..pieces.len())
        .map(group)
        .filter(|g: &Vec<_>| !g.is_empty());
    Ok((groups.collect(), some))
}

impl OcctCtx {
    pub(crate) fn operand(&self, h: usize) -> Answer<Placed> {
        self.operands.of(self.shape(h)?)
    }

    /// How far (mm) two shapes are apart; 0 when they touch or overlap.
    pub fn distance(&mut self, a: usize, b: usize) -> Result<f64> {
        called("distance", || {
            distance_of(&self.operand(a)?, &self.operand(b)?)
        })
    }

    /// The same, and also 0 when one lies inside of the other. So above 0 they share nothing.
    pub fn separation(&mut self, a: usize, b: usize) -> Result<f64> {
        called("separation", || {
            separation_of(&self.operands, &self.operand(a)?, &self.operand(b)?)
        })
    }

    /// Whether `separation` is more than `eps` (mm, at least 1e-7).
    pub fn separation_exceeds(&mut self, a: usize, b: usize, eps: f64) -> Result<bool> {
        called("separation", || {
            separation_exceeds_of(&self.operands, &self.operand(a)?, &self.operand(b)?, eps)
        })
    }

    /// The volume (mm³) that two shapes share.
    pub fn common_volume(&self, a: usize, b: usize) -> Result<f64> {
        called("common_volume", || {
            common_volume_of(&self.operands, self.shape(a)?, self.shape(b)?)
        })
    }

    /// One query of a batch, which only reads the arena: `a` and `b`, each moved as by `locate` when the
    /// first of its eight numbers in `place` is not 0, measured by `measure`: 0 `distance`, 1
    /// `separation`, 2 `common_volume`, 3 `separation` and then, unless that is above `apart_above`,
    /// `common_volume`. The answer is that of these calls.
    ///
    /// `_inner_parallel` is for the C++ kernel. The loops of this one take the cores that are free.
    pub fn pair_query(
        &self,
        a: usize,
        b: usize,
        place: &[f64],
        measure: u8,
        apart_above: f64,
        _inner_parallel: bool,
        _facts: &SolidFacts,
    ) -> PairAnswerRaw {
        let mut out = PairAnswerRaw::default();
        let ([at_a, at_b], []) = place.as_chunks::<8>() else {
            out.first_error = "pair_query: a malformed query".to_string();
            return out;
        };
        let moves = |at: &[f64; 8]| at[0] != 0.0;
        let operand = |h: usize, at: &[f64; 8]| {
            message("locate", || {
                let &[_, ax, ay, az, angle, dx, dy, dz] = at;
                let s = self.shape(h)?;
                if !moves(at) {
                    return Ok(s.clone());
                }
                Ok(placed(s, &placement([ax, ay, az], angle, [dx, dy, dz])?))
            })
        };
        // (Told as if each was asked for on its own: a move that fails ends it all, and a shape that is not there is told by
        // each measurement.)
        let (a, b) = match (operand(a, at_a), operand(b, at_b)) {
            (Ok(a), Ok(b)) => (a, b),
            (Err(why), _) if moves(at_a) => {
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                }
            }
            (_, Err(why)) if moves(at_b) => {
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                }
            }
            (Err(why), _) | (_, Err(why)) => {
                if measure == 3 {
                    (out.then_state, out.then_error) = (2, why.clone());
                }
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                };
            }
        };
        let kept = &self.operands;
        let common = || message("common_volume", || common_volume_of(kept, &a, &b));
        let first = match measure {
            0 => message("distance", || distance_of(&kept.of(&a)?, &kept.of(&b)?)),
            1 | 3 => message("separation", || {
                separation_of(kept, &kept.of(&a)?, &kept.of(&b)?)
            }),
            2 => common(),
            _ => Err("pair_query: a malformed query".to_string()),
        };
        let apart = matches!(first, Ok(gap) if gap.is_finite() && gap > apart_above);
        if measure == 3 && !apart {
            match common() {
                Ok(volume) => (out.then_state, out.then) = (1, volume),
                Err(why) => (out.then_state, out.then_error) = (2, why),
            }
        }
        match first {
            Ok(value) => (out.first_ok, out.first) = (true, value),
            Err(why) => out.first_error = why,
        }
        out
    }

    /// `separation_exceeds` (where `apart_first`) and then, unless that says yes, `common_volume` of every
    /// pair, on up to `threads` threads. By pair, `codes` gets `[0 not asked, 1 no, 2 yes, 3 failed; 0 not
    /// measured, 1 measured, 3 failed; the volume]`, and `errors` two messages.
    pub fn exact_pairs(
        &mut self,
        a: &[usize],
        b: &[usize],
        apart_first: &[u8],
        eps: f64,
        threads: usize,
        codes: &mut Vec<f64>,
        errors: &mut Vec<String>,
    ) -> Result<()> {
        called("exact_pairs", || {
            if a.len() != b.len() || a.len() != apart_first.len() {
                fail!("the pair lists differ in length");
            }
            let this = &*self;
            let costs: Vec<usize> = a.iter().zip(b).map(|(&a, &b)| this.cost(&[a, b])).collect();
            let measured = side_by_side(&costs, threads, |k| {
                let apart = (apart_first[k] != 0).then(|| {
                    message("separation", || {
                        separation_exceeds_of(
                            &this.operands,
                            &this.operand(a[k])?,
                            &this.operand(b[k])?,
                            eps,
                        )
                    })
                });
                let common = (apart != Some(Ok(true))).then(|| {
                    message("common_volume", || {
                        common_volume_of(&this.operands, this.shape(a[k])?, this.shape(b[k])?)
                    })
                });
                (apart, common)
            });
            for (apart, common) in measured {
                work::tick();
                let (code, why) = match apart {
                    None => (0.0, String::new()),
                    Some(Ok(apart)) => (if apart { 2.0 } else { 1.0 }, String::new()),
                    Some(Err(why)) => (3.0, why),
                };
                codes.push(code);
                errors.push(why);
                let (code, volume, why) = match common {
                    None => (0.0, 0.0, String::new()),
                    Some(Ok(volume)) => (1.0, volume, String::new()),
                    Some(Err(why)) => (3.0, 0.0, why),
                };
                codes.extend([code, volume]);
                errors.push(why);
            }
            Ok(())
        })
    }

    /// Every two solids of `h` that share volume. (`lib.rs`, `decode_overlaps` reads the numbers.)
    pub fn interference_within(&mut self, h: usize) -> Result<Vec<f64>> {
        called("interference", || {
            let whole = self.operand(h)?;
            keep_a_reserve();
            let pieces = self.operands.pieces(&whole)?;
            let (mut found, mut untold) = (Vec::new(), None);
            for (x, y) in pairs_of(&pieces).filter(|(x, y)| x.path != y.path) {
                work::tick();
                let overlap = match share(x, y, "interference") {
                    Ok(shared) if shared.volume.value <= NOTHING_SHARED => continue,
                    Ok(shared) => Overlap::of(&shared)?,
                    Err(Failure::Between(low, high, why)) => {
                        untold = untold.or(Some(*why));
                        Overlap::between(low, high)
                    }
                    Err(why) => return Err(why),
                };
                found.push(([&x.path[..], &y.path], overlap));
            }
            // (How far a volume may be off is told only beside one that is not known.)
            let is_told = untold.is_none();
            if let Some(why) = untold {
                // Where no two overlap for certain, the reason says more than the pairs, and all together no more than this.
                let ends = |o: &Overlap| [o.volume - o.error, o.volume + o.error];
                if found.iter().all(|(_, o)| ends(o)[0] <= NOTHING_SHARED) {
                    let most = |sum: f64, (_, o): &(_, Overlap)| (sum + ends(o)[1]).next_up();
                    return Err(why.between(0.0, found.iter().fold(0.0, most)));
                }
            }
            let mut told = Vec::new();
            for (paths, mut overlap) in found {
                work::tick();
                overlap.error = match is_told {
                    true => 0.0,
                    false => off(overlap.volume, overlap.error),
                };
                overlap.tell(paths, [0.0; 2], &mut told);
            }
            Ok(told)
        })
    }

    /// The same for all that `volume` of `h` adds up, the bodies of a mesh as well, however little
    /// they share. `unknown`: why a pair could not be measured, else empty.
    pub fn volume_overlaps(&self, h: usize, unknown: &mut Vec<String>) -> Result<Vec<f64>> {
        called("volume_overlaps", || {
            let whole = self.shape(h)?;
            keep_a_reserve();
            let loose = Explorer::new(whole, ShapeEnum::Face, ShapeEnum::Solid).more();
            if !loose && Explorer::find(whole, ShapeEnum::Solid).take(2).count() < 2 {
                return Ok(Vec::new());
            }
            let pieces = self.operands.bodies_that_add_up(whole)?;
            let mut told = Vec::new();
            for (x, y) in pairs_of(&pieces) {
                work::tick();
                let (Ok(a), Ok(b)) = (&x.body, &y.body) else {
                    continue;
                };
                let measured = in_words("volume", || match shared_by(a, b) {
                    Ok(shared) if shared.volume.value > 0.0 => {
                        Ok(Some((Overlap::or_nothing(&shared)?, String::new())))
                    }
                    Ok(_) => Ok(None),
                    Err(Failure::Between(low, high, why)) => {
                        Ok(Some((Overlap::between(low, high), why.told("volume"))))
                    }
                    Err(why) => Err(why),
                });
                let volumes =
                    || Ok::<_, Failure>([a.known.volume()?.value, b.known.volume()?.value]);
                let (overlap, why) = match measured {
                    Ok(None) => continue,
                    Ok(Some(told)) => told,
                    // Anything from nothing to all of the smaller one.
                    Err(why) => {
                        let [a, b] = volumes()?;
                        (Overlap::between(0.0, a.min(b)), why)
                    }
                };
                unknown.push(why);
                overlap.tell([&x.own_path, &y.own_path], volumes()?, &mut told);
            }
            Ok(told)
        })
    }
}

/// So many places that several bodies share are looked at for one centre of mass.
const MOST_SHARED: usize = 2_000;

/// A volume that counts too often (-1) or not often enough (1) where the bodies of a shape are added up.
pub(crate) struct Correction {
    pub sign: f64,
    /// Its volume (mm³). What that may be off by is somewhere in the shape.
    pub volume: Integral,
    pub centre: XYZ,
    pub centre_error: f64,
}

impl Correction {
    /// `body`, whose volume is off by no more than `error` (mm³).
    fn of(sign: f64, body: &Shape, error: f64) -> Answer<Correction> {
        let all = volume_properties(body)?;
        Ok(Correction {
            sign,
            volume: Integral { error, ..all.mass },
            centre: all.centre,
            centre_error: all.centre_error,
        })
    }

    /// Nothing, give or take `error` (mm³).
    fn unsure(error: f64) -> Correction {
        Correction {
            sign: 1.0,
            volume: Integral { value: 0.0, error },
            centre: XYZ::default(),
            centre_error: 0.0,
        }
    }
}

/// What has to be added to the bodies of `s` one by one, or taken off them, so that every place counts once.
pub(crate) fn counted_too_often(kept: &Operands, s: &Shape) -> Answer<Vec<Correction>> {
    let mut parts = Vec::new();
    let loose = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Solid).more();
    if loose || Explorer::find(s, ShapeEnum::Solid).take(2).count() > 1 {
        keep_a_reserve();
        shared_among(kept, &kept.bodies_that_add_up(s)?, -1.0, &mut parts)?;
    }
    Ok(parts)
}

/// What a body shares with another one: the number of that, the volume they share, and how far (mm³) it is off.
type SharedWith = (usize, Shape, f64);

/// All bodies hold together what each one holds, less what it shares with those before it. That again are bodies that
/// may overlap. One that lies in another adds nothing, and nobody has to ask what else it shares.
fn shared_among(
    kept: &Operands,
    bodies: &[Piece],
    sign: f64,
    parts: &mut Vec<Correction>,
) -> Answer<()> {
    // By number those that lie in no other one so far, each with what it shares with those before it.
    let mut own: Vec<(usize, Vec<SharedWith>)> = Vec::new();
    for (k, x) in bodies.iter().enumerate() {
        let (mut shares, mut within, mut gone) = (Vec::new(), false, Vec::new());
        for &(i, _) in &own {
            work::tick();
            let shared = match share(x, &bodies[i], "centroid") {
                // A range of what they share tells no middle.
                Err(Failure::Between(_, _, why)) => return Err(*why),
                told => told?,
            };
            let Integral { value, error } = shared.volume;
            let Some(body) = shared.body.as_ref().filter(|_| value > 0.0) else {
                continue;
            };
            if let Some(rest) = left_of(x, &shared)? {
                parts.push(Correction::of(sign, &x.shape().shape, rest)?);
                within = true;
                break;
            }
            if let Some(rest) = left_of(&bodies[i], &shared)? {
                parts.push(Correction::of(sign, &bodies[i].shape().shape, rest)?);
                gone.push(i);
            } else if value > NOTHING_SHARED {
                shares.push((i, body.clone(), Overlap::or_nothing(&shared)?.error));
            } else {
                parts.push(Correction::unsure(value + error));
            }
        }
        own.retain(|(i, _)| !gone.contains(i));
        if !within {
            own.push((k, shares));
        }
    }
    let stays: Vec<usize> = own.iter().map(|(k, _)| *k).collect();
    for (_, shares) in own {
        let mut both = Vec::new();
        for (_, body, error) in shares.iter().filter(|(i, ..)| stays.contains(i)) {
            work::tick();
            if parts.len() >= MOST_SHARED {
                fail!("its bodies overlap in more than {MOST_SHARED} places");
            }
            parts.push(Correction::of(sign, body, *error)?);
            both.append(&mut kept.pieces(&kept.of(body)?)?);
        }
        shared_among(kept, &both, -sign, parts)?;
    }
    Ok(())
}

/// Where all of `x` lies in the body that it shares `shared` with: how much (mm³) of it need not, for the volumes are only so
/// exact.
fn left_of(x: &Piece, shared: &Shared) -> Answer<Option<f64>> {
    let whole = x.solid("centroid")?.known.volume()?;
    let rest = whole.value - shared.volume.value;
    let off = off(
        whole.value + shared.volume.value,
        whole.error + shared.volume.error,
    );
    let little = off.is_finite() && is_little(rest, whole.value.min(1.0), off);
    Ok(little.then_some(rest.abs() + off))
}

/// Every two of `pieces`.
fn pairs_of(pieces: &[Piece]) -> impl Iterator<Item = (&Piece, &Piece)> {
    let after = |(k, x)| pieces[k + 1..].iter().map(move |y| (x, y));
    pieces.iter().enumerate().flat_map(after)
}

/// What two bodies share, as it is told.
struct Overlap {
    volume: f64,
    /// How far (mm³) that may be off.
    error: f64,
    centre: [f64; 3],
    /// From where to where (mm).
    around: [f64; 6],
}

/// A body that is thinner than this (mm) may be what is left between two faces in one place, and nothing at all.
const SLIVER: f64 = 1e-3;

/// No more than this part of a volume was ever seen to hide in the tolerances of the edges.
const MOST_IN_TOLERANCES: f64 = 1.0 / 2000.0;

/// The volume (mm³) of the tubes around the edges of `s` in which its faces need not meet.
fn in_tolerances(s: &Shape) -> Answer<f64> {
    let mut edges = IndexedMapOfShape::new();
    map_shapes(s, ShapeEnum::Edge, &mut edges);
    let mut hidden = 0.0;
    for k in 1..=edges.extent() {
        work::tick();
        let edge = Edge::from_shape_unchecked(edges.find_key(k).clone());
        if !degenerated(&edge) {
            let length = occt_gprop::linear_properties(&edge, false)?.mass();
            hidden += PI * tolerance_edge(&edge).powi(2) * length;
        }
    }
    Ok(hidden)
}

/// How far (mm³) the volume that two bodies share may be off: by its integral, and an edge that a boolean made may be no
/// better than its tolerance.
fn off_by(shared: &Shared) -> Answer<f64> {
    let Integral { value, error } = shared.volume;
    let hidden = match &shared.body {
        Some(body) if value > 0.0 => f64::min(in_tolerances(body)?, MOST_IN_TOLERANCES * value),
        _ => 0.0,
    };
    Ok(error + hidden)
}

impl Overlap {
    fn of(shared: &Shared) -> Answer<Overlap> {
        let Some(body) = &shared.body else {
            return Ok(Overlap::between(0.0, 2.0 * shared.volume.value));
        };
        let centre = centre_of(body)?;
        let (x0, y0, z0, x1, y1, z1) = wide_box(body)?.get()?;
        Ok(Overlap {
            volume: shared.volume.value,
            error: off_by(shared)?,
            centre: [centre.x(), centre.y(), centre.z()],
            around: [x0, y0, z0, x1, y1, z1],
        })
    }

    /// The same, and where that is very thin it may be nothing at all.
    fn or_nothing(shared: &Shared) -> Answer<Overlap> {
        let mut told = Overlap::of(shared)?;
        if let Some(body) = &shared.body {
            if told.volume <= 0.5 * SLIVER * area_of(body)? {
                told.error = told.volume;
            }
        }
        Ok(told)
    }

    /// A volume between these two, anywhere.
    fn between(low: f64, high: f64) -> Overlap {
        let far = f64::INFINITY;
        Overlap {
            volume: 0.5 * (low + high),
            // (With what the two numbers here may be rounded by, and their sum and difference again.)
            error: 0.5 * (high - low) + 2.0 * f64::EPSILON * high,
            centre: [0.0; 3],
            around: [-far, -far, -far, far, far, far],
        }
    }

    /// Its numbers, those of the two bodies (their volumes), and their paths, each with its length before it.
    fn tell(&self, paths: [&[usize]; 2], volumes: [f64; 2], told: &mut Vec<f64>) {
        told.extend([self.volume, self.error]);
        told.extend(self.centre);
        told.extend(self.around);
        told.extend(volumes);
        for path in paths {
            work::tick();
            told.push(path.len() as f64);
            told.extend(path.iter().map(|&k| k as f64));
        }
    }
}

/// Between which volumes (mm³) lies what two solids share for certain: the least, and `most`.
pub fn least_shared(ctx: &OcctCtx, a: usize, b: usize, most: &mut f64) -> Result<f64> {
    *most = ctx.common_volume(a, b)?;
    Ok(*most)
}
