//! Booleans whose operands have several solids: a `union`, a pattern, a line of text.
//!
//! The solids of a group stay bodies of their own. The kernel crosses the arguments of a boolean with each other, but not
//! the solids within one argument: where two of those touch or overlap, it loses one of them, or the cut. So
//!
//! - a fuse takes each of them as an argument of its own, and welds all into one body;
//! - a cut is made for each solid of the base by itself, with all the tools that reach it. The solids of the tools are
//!   arguments of their own: what two of them take away together counts once;
//! - an intersect is made for each solid of the one side with each solid of the other.
//!
//! What comes out of a cut and an intersect are the pieces of each solid, in the order of the solids. They overlap where the
//! solids did, which is what `interference` measures. A solid that nothing reaches stays as it is. (All in one boolean, two
//! solids would share the cells that both hold, and the outline of the one would stay as a line in the faces of the other.)
//!
//! A group whose solids lie apart, by their boxes, is one argument in one boolean.

use occt_bndbase::BndBox;
use occt_bop::{BooleanOperation, Operation};
use occt_parallel::work;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use crate::booleans::{boolean_of_groups, compound_of, require_volume_of};
use crate::bounds::wide_box;
use crate::error::{fail, Answer};
use crate::history::faces_of;

/// The result of a boolean, and what became of the faces of its operands.
pub(crate) struct Made {
    shape: Shape,
    faces: Faces,
}

/// Where the faces of a result come from.
enum Faces {
    /// One boolean made it.
    Of(Box<BooleanOperation>),
    /// Several did, each for solids of its own: the faces they changed, and by place what each became in any of them.
    Changed(IndexedMapOfShape, Vec<Vec<Shape>>),
}

impl Made {
    fn at_once(boolean: BooleanOperation) -> Made {
        Made {
            shape: boolean.shape().clone(),
            faces: Faces::Of(Box::new(boolean)),
        }
    }

    pub(crate) fn shape(&self) -> &Shape {
        &self.shape
    }

    /// What `part`, a face of an operand, became, where it was changed. (A solid that another boolean left alone may
    /// still have the face as it was.)
    pub(crate) fn modified(&self, part: &Shape) -> Vec<Shape> {
        match &self.faces {
            Faces::Of(boolean) => boolean.modified(part).to_vec(),
            Faces::Changed(faces, images) => {
                let place = faces.find_index(part).checked_sub(1);
                let images = place.and_then(|place| images.get(place));
                images.cloned().unwrap_or_default()
            }
        }
    }
}

/// What several booleans make, one after the other.
#[derive(Default)]
struct Pieces {
    solids: Vec<Shape>,
    faces: IndexedMapOfShape,
    images: Vec<Vec<Shape>>,
}

impl Pieces {
    /// The boolean of `solid` with `others`, and what is left of the solid at the end of the pieces.
    fn add(&mut self, kind: Operation, solid: &Shape, others: Vec<Shape>) -> Answer<()> {
        let operands: Vec<Shape> = std::iter::once(solid).chain(&others).cloned().collect();
        let boolean = boolean_of_groups(kind, vec![solid.clone()], others)?;
        require_volume_of(kind, &operands, boolean.shape())?;
        for operand in &operands {
            work::tick();
            for face in faces_of(operand).iter() {
                work::tick();
                let images = boolean.modified(face);
                if images.is_empty() {
                    continue;
                }
                let place = self.faces.add(face) - 1;
                if place == self.images.len() {
                    self.images.push(Vec::new());
                }
                self.images[place].extend_from_slice(images);
            }
        }
        let made = boolean.shape();
        if made.shape_type() == ShapeEnum::Compound {
            self.solids.extend(Children::of(made));
        } else {
            self.solids.push(made.clone());
        }
        Ok(())
    }

    fn made(self) -> Answer<Made> {
        Ok(Made {
            shape: compound_of(self.solids)?,
            faces: Faces::Changed(self.faces, self.images),
        })
    }
}

/// How deep (mm) two boxes have to lie in each other for their solids to overlap. (A box is larger than its
/// solid by the tolerance, 1e-7 mm.)
const DEEP: f64 = 1e-6;

/// How two solids of one operand stand to each other, by their boxes.
#[derive(Clone, Copy, PartialEq, PartialOrd)]
enum Meet {
    Apart,
    Touch,
    /// They may overlap.
    Deep,
}

/// The solids of `operand`, and how close any two of them come. Nothing for an operand of one solid, or one
/// that has something beside its solids.
fn solids_of(operand: &Shape) -> Answer<(Vec<Shape>, Meet)> {
    let none = (Vec::new(), Meet::Apart);
    let group = matches!(
        operand.shape_type(),
        ShapeEnum::Compound | ShapeEnum::CompSolid
    );
    if !group || Explorer::new(operand, ShapeEnum::Vertex, ShapeEnum::Solid).more() {
        return Ok(none);
    }
    let solids: Vec<Shape> = Explorer::find(operand, ShapeEnum::Solid).collect();
    if solids.len() < 2 {
        return Ok(none);
    }
    let boxes = solids.iter().map(wide_box).collect::<Answer<Vec<_>>>()?;
    let meet = closest(&boxes)?;
    Ok((solids, meet))
}

/// How close any two of these boxes come.
fn closest(boxes: &[BndBox]) -> Answer<Meet> {
    let mut sides = Vec::with_capacity(boxes.len());
    for b in boxes {
        work::tick();
        let (x0, y0, z0, x1, y1, z1) = b.get()?;
        sides.push([(x0, x1), (y0, y1), (z0, z1)]);
    }
    // Along x, so that each is held against those alone that begin before it ends.
    sides.sort_by(|a, b| a[0].0.total_cmp(&b[0].0));
    let mut meet = Meet::Apart;
    for (i, a) in sides.iter().enumerate() {
        work::tick();
        for b in sides[i + 1..].iter().take_while(|b| b[0].0 <= a[0].1) {
            work::tick();
            let depths = a.iter().zip(b).map(|(a, b)| a.1.min(b.1) - a.0.max(b.0));
            let depth = depths.fold(f64::INFINITY, f64::min);
            if depth > DEEP {
                return Ok(Meet::Deep);
            }
            if depth >= 0.0 {
                meet = Meet::Touch;
            }
        }
    }
    Ok(meet)
}

/// Whether the volume of `s` may count material twice, by the boxes of its solids.
pub(crate) fn may_overlap_itself(s: &Shape) -> Answer<bool> {
    Ok(!s.is_null() && solids_of(s)?.1 == Meet::Deep)
}

/// The boolean of the first operand with the others, of which there is at least one.
pub(crate) fn boolean_of_solids(kind: Operation, first: &Shape, others: &[Shape]) -> Answer<Made> {
    match kind {
        Operation::Fuse => {
            let objects = one_by_one(std::slice::from_ref(first))?;
            boolean_of_groups(kind, objects, one_by_one(others)?).map(Made::at_once)
        }
        Operation::Cut => cut(first, others),
        _ => match others {
            [other] => common(first, other),
            _ => fail!("an intersection takes two parts"),
        },
    }
}

/// `first` without the `tools`: each of its solids by itself where some of them touch or overlap.
fn cut(first: &Shape, tools: &[Shape]) -> Answer<Made> {
    let (solids, meet) = solids_of(first)?;
    if meet == Meet::Apart {
        let tools = one_by_one(tools)?;
        return boolean_of_groups(Operation::Cut, vec![first.clone()], tools).map(Made::at_once);
    }
    let tools = Boxed::parts_of(tools)?;
    let mut left = Pieces::default();
    for solid in solids {
        work::tick();
        let own = wide_box(&solid)?;
        let near = tools.iter().filter(|tool| tool.reaches(&own));
        let near: Vec<Shape> = near.map(|tool| tool.shape.clone()).collect();
        if near.is_empty() {
            left.solids.push(solid);
        } else {
            left.add(Operation::Cut, &solid, near)?;
        }
    }
    left.made()
}

/// What `first` and `other` share: of each solid of the one with each solid of the other where some solids of one of them
/// touch or overlap each other.
fn common(first: &Shape, other: &Shape) -> Answer<Made> {
    let kind = Operation::Common;
    if solids_of(first)?.1 == Meet::Apart && solids_of(other)?.1 == Meet::Apart {
        let made = boolean_of_groups(kind, vec![first.clone()], vec![other.clone()]);
        return made.map(Made::at_once);
    }
    let there = Boxed::parts_of(std::slice::from_ref(other))?;
    let mut shared = Pieces::default();
    for here in Boxed::parts_of(std::slice::from_ref(first))? {
        work::tick();
        for solid in there.iter().filter(|solid| solid.reaches(&here.around)) {
            work::tick();
            shared.add(kind, &here.shape, vec![solid.shape.clone()])?;
        }
    }
    shared.made()
}

/// A solid of an operand, or an operand that is no group of solids, and its box.
struct Boxed {
    shape: Shape,
    around: BndBox,
}

impl Boxed {
    fn parts_of(operands: &[Shape]) -> Answer<Vec<Boxed>> {
        let mut parts = Vec::new();
        for operand in operands {
            work::tick();
            let (mut solids, _) = solids_of(operand)?;
            if solids.is_empty() {
                solids.push(operand.clone());
            }
            for shape in solids {
                work::tick();
                let around = wide_box(&shape)?;
                parts.push(Boxed { shape, around });
            }
        }
        Ok(parts)
    }

    /// Whether it may have a part in a boolean with a solid in the box `own`. (What holds no solid always has: the boolean
    /// refuses it.)
    fn reaches(&self, own: &BndBox) -> bool {
        !self.around.is_out(own) || !Explorer::find(&self.shape, ShapeEnum::Solid).more()
    }
}

/// `operands`, those whose solids touch or overlap each other solid by solid.
fn one_by_one(operands: &[Shape]) -> Answer<Vec<Shape>> {
    let mut all = Vec::with_capacity(operands.len());
    for operand in operands {
        work::tick();
        let (solids, meet) = solids_of(operand)?;
        if meet == Meet::Apart {
            all.push(operand.clone());
        } else {
            all.extend(solids);
        }
    }
    Ok(all)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::volumes::volume_of;
    use occt_brepadaptor::BRepAdaptorSurface;
    use occt_gp::{Trsf, Vec3};
    use occt_prim::api::MakeBox;
    use occt_topo::Face;

    fn cube(at: [f64; 3], size: [f64; 3]) -> Shape {
        let solid = MakeBox::new(size[0], size[1], size[2]).solid().unwrap();
        let mut to = Trsf::default();
        to.set_translation(&Vec3::new(at[0], at[1], at[2]));
        crate::transforms::transformed(&solid.into_shape(), &to).unwrap()
    }

    /// The plane of a side of a box: its axis, and where it lies there.
    fn side(face: &Shape) -> (usize, f64) {
        let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), true);
        let plane = surface.unwrap().plane().unwrap();
        let (n, p) = (*plane.axis().direction(), *plane.location());
        let along = [n.x(), n.y(), n.z()].map(f64::abs);
        let axis = along.iter().position(|a| *a > 0.5).unwrap();
        (axis, [p.x(), p.y(), p.z()][axis])
    }

    fn volumes(s: &Shape) -> Vec<f64> {
        let solids = Explorer::find(s, ShapeEnum::Solid);
        solids.map(|s| volume_of(&s).unwrap()).collect()
    }

    /// Two boxes that run through each other, and a bar through both: every face of what comes out is a part of
    /// a face of an operand, lies in the plane of that one, and is told to be of it.
    #[test]
    fn every_face_of_a_result_is_known_by_the_face_it_was() {
        let boxes = [cube([0.0; 3], [20.0; 3]), cube([10.0, 5.0, 5.0], [20.0; 3])];
        let both = compound_of(boxes).unwrap();
        let bar = cube([5.0, 6.0, -1.0], [30.0, 7.0, 31.0]);
        for kind in [Operation::Cut, Operation::Common, Operation::Fuse] {
            let made = boolean_of_solids(kind, &both, std::slice::from_ref(&bar)).unwrap();
            let result = faces_of(made.shape());
            let mut known = vec![false; result.extent()];
            for operand in [&both, &bar] {
                for face in faces_of(operand).iter() {
                    work::tick();
                    let mut images = made.modified(face);
                    images.push(face.clone());
                    for image in images {
                        work::tick();
                        if let Some(at) = result.find_index(&image).checked_sub(1) {
                            assert_eq!(side(&image), side(face), "{kind:?}");
                            known[at] = true;
                        }
                    }
                }
            }
            assert!(known.iter().all(|k| *k), "{kind:?}: {known:?}");
        }
    }

    /// Boxes in a row, each running into the next, and a bar through the first two: what it does not reach is the solid it
    /// was, and what is made of each stands in the order of the solids.
    #[test]
    fn each_solid_of_a_group_is_cut_and_clipped_by_itself() {
        let row = (0..4).map(|i| cube([15.0 * f64::from(i), 0.0, 0.0], [20.0; 3]));
        let row = compound_of(row).unwrap();
        let solids: Vec<Shape> = Explorer::find(&row, ShapeEnum::Solid).collect();
        let bar = cube([-1.0, 5.0, 5.0], [26.0, 10.0, 10.0]);
        let near = |got: Vec<f64>, want: &[f64]| {
            let fits = got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9);
            assert!(got.len() == want.len() && fits, "{got:?} is not {want:?}");
        };
        for (one, other) in [(&row, &bar), (&bar, &row)] {
            let others = std::slice::from_ref(other);
            let made = boolean_of_solids(Operation::Common, one, others).unwrap();
            near(volumes(made.shape()), &[2000.0, 1000.0]);
        }
        let cut = boolean_of_solids(Operation::Cut, &row, std::slice::from_ref(&bar)).unwrap();
        near(volumes(cut.shape()), &[6000.0, 7000.0, 8000.0, 8000.0]);
        let left: Vec<Shape> = Explorer::find(cut.shape(), ShapeEnum::Solid).collect();
        assert!(left[2].is_same(&solids[2]) && left[3].is_same(&solids[3]));

        let far = cube([0.0, 0.0, 50.0], [10.0; 3]);
        let far = std::slice::from_ref(&far);
        let nothing = boolean_of_solids(Operation::Common, &row, far).unwrap();
        assert!(volumes(nothing.shape()).is_empty());
        let all = boolean_of_solids(Operation::Cut, &row, far).unwrap();
        near(volumes(all.shape()), &[8000.0; 4]);
        // One of them goes, the others stay.
        let around = cube([14.0, -1.0, -1.0], [22.0, 22.0, 22.0]);
        let without = boolean_of_solids(Operation::Cut, &row, &[around]).unwrap();
        near(volumes(without.shape()), &[5600.0, 5600.0, 8000.0]);
    }

    #[test]
    fn boxes_are_told_apart() {
        let row = |step: f64| {
            let boxes = (0..5).map(|i| cube([step * f64::from(i), 0.0, 0.0], [1.0; 3]));
            solids_of(&compound_of(boxes).unwrap()).unwrap().1
        };
        assert!(row(1.1) == Meet::Apart);
        assert!(row(1.0) == Meet::Touch);
        assert!(row(0.9) == Meet::Deep);
        // Above each other, given from the top down.
        let stack = (0..3).map(|i| cube([0.0, 0.0, 2.0 - f64::from(i)], [1.0, 1.0, 1.5]));
        assert!(may_overlap_itself(&compound_of(stack).unwrap()).unwrap());
        assert!(!may_overlap_itself(&cube([0.0; 3], [1.0; 3])).unwrap());
    }
}
