//! What the measurements of pairs know of a shape, kept from one question to the next: a collision check asks about the
//! same parts thousands of times, in other places.
//!
//! All of it follows from the shape alone, and none of it depends on what was asked before. So an answer is the same
//! whether the shape was known or not.

use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use occt_bndbase::BndBox;
use occt_brepbuilder::MakeVertex;
use occt_brepextrema::nearest::{nearest, Body};
use occt_classify::brep_class3d::{SolidClassifier, SolidExplorer};
use occt_classify::curves_face::CurvesFaceIntersector;
use occt_gp::{precision, Ax2, Lin, Pnt, Trsf};
use occt_parallel::work;
use occt_topo::brep::tool::pnt;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Face, Location, Orientation, Shape, ShapeEnum, State, Vertex};

use crate::booleans::compound_of;
use crate::bounds::wide_box;
use crate::error::{fail, Answer};
use crate::integral::Integral;
use crate::skins::{bodies_of, Why, OPEN};
use crate::volumes::measured_volume_of;

/// A shape where it was made: without the place it is moved to.
pub(crate) struct Operand {
    shape: Shape,
    /// Its corners, edges and faces, to measure distances from.
    pub body: Body,
    /// A corner of every shell of its solids, and of whatever else no solid holds.
    corners: Vec<Pnt>,
    /// The bodies it is made of, where the faces outside of solids may not overlap one another.
    pieces: OnceLock<Arc<Vec<Piece>>>,
    /// Which points lie in it, if it is a solid.
    side: Mutex<Option<SolidClassifier>>,
    volume: OnceLock<Integral>,
    /// The box around it.
    around: OnceLock<BndBox>,
    /// The middle of its box, where that lies well inside.
    centre: OnceLock<Option<Deep>>,
    /// Points between opposite faces ([`Operand::across`]).
    across: OnceLock<Vec<Deep>>,
    /// Its faces, to cross them with rays, once one was asked for.
    faces: Mutex<Vec<RayFace>>,
}

struct RayFace {
    around: BndBox,
    face: CurvesFaceIntersector,
}

/// A point that is meant to lie well inside a solid.
pub(crate) struct Deep {
    pub at: Pnt,
    room: OnceLock<f64>,
}

impl Deep {
    fn at(at: Pnt) -> Deep {
        Deep {
            at,
            room: OnceLock::new(),
        }
    }
}

/// One of the bodies that a shape is made of.
#[derive(Clone)]
pub(crate) struct Piece {
    /// Where it lies in the shape: the numbers of the children on the way to it. The bodies of one mesh have the same.
    pub path: Vec<usize>,
    /// That, and for the bodies of one mesh a number of their own, past those of the other children.
    pub own_path: Vec<usize>,
    /// The solid, or the faces that bound none and why.
    pub body: std::result::Result<Placed, (Placed, Why)>,
}

impl Piece {
    /// What it is made of, a body or not.
    pub fn shape(&self) -> &Placed {
        match &self.body {
            Ok(solid) | Err((solid, _)) => solid,
        }
    }

    /// Its solid. An error where there is none, for `what` cannot be measured then.
    pub fn solid(&self, what: &str) -> Answer<&Placed> {
        match &self.body {
            Ok(solid) => Ok(solid),
            Err((_, why)) => {
                let path: Vec<String> = self.path.iter().map(|k| (k + 1).to_string()).collect();
                let place = if path.is_empty() {
                    String::new()
                } else {
                    format!(" at compound path {}", path.join("."))
                };
                fail!(whole "{what}: the non-solid member{place} is {why}, so what it shares with another body cannot be measured")
            }
        }
    }
}

/// A shape and where it stands.
#[derive(Clone)]
pub(crate) struct Placed {
    pub shape: Shape,
    pub known: Arc<Operand>,
    place: Location,
}

/// The room that the boxes around two shapes have in common.
pub(crate) struct Common([[f64; 2]; 3]);

impl Common {
    pub fn holds(&self, p: &Pnt) -> bool {
        let at = [p.x(), p.y(), p.z()];
        (0..3).all(|k| self.0[k][0] <= at[k] && at[k] <= self.0[k][1])
    }
}

/// What two boxes have in common, where a ball of the radius [`NEAR_A_WALL`] has room in that. What the shapes in them
/// share is no larger where there is none.
pub(crate) fn common_room(a: &BndBox, b: &BndBox) -> Option<Common> {
    let corners = |around: &BndBox| {
        let (x, y, z, u, v, w) = around.get().ok()?;
        Some([[x, u], [y, v], [z, w]])
    };
    let (a, b) = (corners(a)?, corners(b)?);
    let common = [0, 1, 2].map(|k| [a[k][0].max(b[k][0]), a[k][1].min(b[k][1])]);
    let wide = common
        .iter()
        .all(|[low, high]| high - low > 2.0 * NEAR_A_WALL);
    wide.then_some(Common(common))
}

impl Placed {
    /// The box around it.
    fn around(&self) -> Answer<BndBox> {
        let still = match self.known.around.get() {
            Some(around) => around,
            None => {
                let _aside = occt_parallel::work::Aside::begin();
                let around = wide_box(&self.known.shape)?;
                self.known.around.get_or_init(|| around)
            }
        };
        Ok(still.transformed(self.place.transformation()))
    }

    /// [`common_room`] of its box and that of `other`.
    pub fn common_box(&self, other: &Placed) -> Answer<Option<Common>> {
        Ok(common_room(&self.around()?, &other.around()?))
    }
}

/// How far (mm) a point may be off a face to lie on it.
const ON_A_FACE: f64 = 1e-7;

/// A point no farther than this (mm) from a wall says nothing of the side of the wall it is on.
pub(crate) const NEAR_A_WALL: f64 = 1e-3;

/// From so many faces of a solid a line goes inwards for [`Operand::across`].
const FACES_CROSSED: usize = 4;

/// So often a ray that touches a face is asked again beside it, each time in another direction.
const MOST_SHIFTS: u32 = 6;
const GOLDEN: f64 = 2.399_963_229_728_653;

impl Operand {
    fn new(shape: Shape) -> Answer<Operand> {
        let mut corners = Vec::new();
        add_corners(&shape, &mut corners);
        Ok(Operand {
            body: Body::new(&shape)?,
            pieces: OnceLock::new(),
            side: Mutex::new(None),
            corners,
            volume: OnceLock::new(),
            around: OnceLock::new(),
            centre: OnceLock::new(),
            across: OnceLock::new(),
            faces: Mutex::new(Vec::new()),
            shape,
        })
    }

    /// Its volume (mm³).
    pub fn volume(&self) -> Answer<Integral> {
        if let Some(volume) = self.volume.get() {
            return Ok(*volume);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let volume = measured_volume_of(&self.shape)?;
        Ok(*self.volume.get_or_init(|| volume))
    }

    /// A box that holds it with its tolerances.
    fn around(&self) -> Answer<&BndBox> {
        if let Some(around) = self.around.get() {
            return Ok(around);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let around = wide_box(&self.shape)?;
        Ok(self.around.get_or_init(|| around))
    }

    /// How far along `line` it crosses a face, in order; an edge may be told once for each of its faces. A line that
    /// touches a free face or runs along it is asked again a little beside it, at all faces, so that it leaves
    /// what it enters. Of two opposite sides the one counts on which it crosses less: what it only touches is no crossing.
    fn crossings(&self, line: &Lin) -> Answer<Vec<f64>> {
        let mut faces = self.faces.lock().unwrap_or_else(PoisonError::into_inner);
        if faces.is_empty() {
            let _aside = occt_parallel::work::Aside::begin();
            for face in Explorer::find(&self.shape, ShapeEnum::Face) {
                work::tick();
                let mut around = BndBox::default();
                occt_bnd::brep_bnd_lib::add(&face, &mut around, false)?;
                let face = Face::from_shape_unchecked(face);
                faces.push(RayFace {
                    around,
                    face: CurvesFaceIntersector::new(&face, ON_A_FACE)?,
                });
            }
        }
        let (from, way) = (*line.location(), *line.direction());
        let frame = Ax2::from_pnt_dir(from, way);
        let beside = |far: f64, angle: f64| {
            let (sin, cos) = angle.sin_cos();
            let (x, y) = (frame.x_direction(), frame.y_direction());
            let shifted = |p: f64, x: f64, y: f64| p + far * (cos * x + sin * y);
            let from = Pnt::new(
                shifted(from.x(), x.x(), y.x()),
                shifted(from.y(), x.y(), y.y()),
                shifted(from.z(), x.z(), y.z()),
            );
            Lin::from_pnt_dir(from, way)
        };
        let mut far = 0.0;
        for turn in 0..=MOST_SHIFTS {
            work::tick();
            let angle = GOLDEN * f64::from(turn);
            match hits_of(&mut faces, &beside(far, angle))? {
                Err(aside) => far = aside.max(1.5 * far),
                Ok(hits) if far == 0.0 => return Ok(hits),
                Ok(hits) => {
                    let opposite = hits_of(&mut faces, &beside(far, angle + PI))?;
                    return Ok(match opposite {
                        Ok(fewer) if fewer.len() < hits.len() => fewer,
                        _ => hits,
                    });
                }
            }
        }
        fail!("a ray runs along a free-form face, and where it crosses it cannot be told");
    }

    /// Points deep in this solid: the middle of its box, or where that is not well inside those of [`Operand::across`].
    pub fn middles(&self) -> Answer<&[Deep]> {
        match self.centre()? {
            Some(centre) => Ok(std::slice::from_ref(centre)),
            None => self.across(),
        }
    }

    /// The middle of its box, where that lies well inside. (The centre of mass takes an integral over every face.)
    pub fn centre(&self) -> Answer<Option<&Deep>> {
        if self.centre.get().is_none() {
            let _aside = occt_parallel::work::Aside::begin();
            let around = match self.around.get() {
                Some(around) => around,
                None => {
                    let around = wide_box(&self.shape)?;
                    self.around.get_or_init(|| around)
                }
            };
            let centre = around.center().map(Deep::at);
            let deep = centre.filter(|centre| self.room_of(centre) > NEAR_A_WALL);
            self.centre.get_or_init(|| deep);
        }
        Ok(self.centre.get().and_then(Option::as_ref))
    }

    /// Points along the lines that go inwards from a few faces, as far apart as there are, each up to the next wall: in
    /// the middle of the line and near its ends. So there are some in a thin wall and at both ends of a long bar.
    pub fn across(&self) -> Answer<&[Deep]> {
        if let Some(points) = self.across.get() {
            return Ok(points);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let mut points = Vec::new();
        for face in far_apart(&self.shape)? {
            work::tick();
            // (A face without such a point, or a line that nobody can tell the end of, gives none.)
            let Ok(Some((p, _, _, along_u, along_v))) =
                SolidExplorer::find_a_point_in_the_face(&face, 0.41)
            else {
                continue;
            };
            let normal = along_u.crossed(&along_v);
            let turned = face.orientation() == Orientation::Reversed;
            let size = normal.magnitude() * if turned { 1.0 } else { -1.0 };
            let way = [normal.x(), normal.y(), normal.z()].map(|n| n / size);
            let from = [p.x(), p.y(), p.z()];
            let Ok(Some(far)) = self.body.way_out(from, way, 1e-6) else {
                continue;
            };
            points.extend([0.5, 0.125, 0.875].map(|part| {
                let [x, y, z] = [0, 1, 2].map(|k| from[k] + part * far * way[k]);
                Deep::at(Pnt::new(x, y, z))
            }));
        }
        Ok(self.across.get_or_init(|| points))
    }

    /// The radius (mm) of the largest ball around the point, one of its own, in this solid. 0 where that cannot be told.
    pub fn room_of(&self, point: &Deep) -> f64 {
        *point.room.get_or_init(|| {
            let _aside = occt_parallel::work::Aside::begin();
            self.room_around(&point.at).unwrap_or(0.0)
        })
    }

    /// The radius (mm) of the largest ball around `p` in this solid: 0 when `p` is outside.
    pub fn room_around(&self, p: &Pnt) -> Answer<f64> {
        if !self.has(p)? {
            return Ok(0.0);
        }
        self.to_the_wall(p)
    }

    /// How far (mm) `p` is from the nearest face, inside or outside.
    pub fn to_the_wall(&self, p: &Pnt) -> Answer<f64> {
        let point = Body::new(&MakeVertex::new(p).into_shape())?;
        let place = nearest(&self.body, &point, &Trsf::default())?;
        Ok(place.map_or(0.0, |place| place.distance))
    }

    /// Whether `p` lies in this solid, and not on its surface.
    pub fn has(&self, p: &Pnt) -> Answer<bool> {
        if self.shape.shape_type() == ShapeEnum::Solid {
            if let Some(inside) = self.body.holds([p.x(), p.y(), p.z()])? {
                return Ok(inside);
            }
        }
        let mut side = self.side.lock().unwrap_or_else(PoisonError::into_inner);
        let side = match &mut *side {
            Some(side) => side,
            none => {
                let _aside = occt_parallel::work::Aside::begin();
                none.insert(SolidClassifier::new(&self.shape)?)
            }
        };
        side.perform(p, ON_A_FACE)?;
        Ok(side.state() == State::In)
    }
}

/// A few faces of `s`: the largest, and then each time the one that is farthest from those before, by the middles of
/// their boxes.
fn far_apart(s: &Shape) -> Answer<Vec<Face>> {
    let mut faces = Vec::new();
    for face in Explorer::find(s, ShapeEnum::Face) {
        work::tick();
        let around = wide_box(&face)?;
        if let Some(middle) = around.center() {
            faces.push((face, middle, around.square_extent()));
        }
    }
    let mut chosen = Vec::new();
    // (Of those as far the first one.)
    while chosen.len() < FACES_CROSSED {
        work::tick();
        let mut far: Option<usize> = None;
        for (i, one) in faces.iter().enumerate() {
            work::tick();
            if one.2 > far.map_or(0.0, |k| faces[k].2) {
                far = Some(i);
            }
        }
        let Some(far) = far else { break };
        let (face, middle, _) = &faces[far];
        let (middle, first) = (*middle, chosen.is_empty());
        chosen.push(Face::from_shape_unchecked(face.clone()));
        // From now on the number of a face is how far it is from the nearest one chosen.
        for (_, other, number) in &mut faces {
            work::tick();
            let distance = middle.square_distance(other);
            *number = if first {
                distance
            } else {
                number.min(distance)
            };
        }
    }
    Ok(chosen)
}

/// How far along `line` it crosses one of `faces`, in order. `Err`: it touches a free one, and how far (mm) beside it a line
/// is clear of that.
fn hits_of(faces: &mut [RayFace], line: &Lin) -> Answer<Result<Vec<f64>, f64>> {
    let mut hits = Vec::new();
    for RayFace { around, face } in faces {
        work::tick();
        if around.is_out_lin(line) {
            continue;
        }
        face.perform(line, 0.0, precision::infinite())?;
        if let Some(aside) = face.touched() {
            return Ok(Err(aside));
        }
        if !face.is_done() {
            fail!("the crossings with a face could not be found");
        }
        hits.extend((1..=face.nb_pnt()).map(|i| face.w_parameter(i)));
    }
    hits.sort_by(f64::total_cmp);
    Ok(Ok(hits))
}

/// A corner of every shell, and of every face, wire or edge that no shell holds.
fn add_corners(s: &Shape, corners: &mut Vec<Pnt>) {
    match s.shape_type() {
        ShapeEnum::Compound | ShapeEnum::CompSolid | ShapeEnum::Solid => {
            for part in Children::of(s) {
                work::tick();
                add_corners(&part, corners);
            }
        }
        _ => {
            let first = Explorer::find(s, ShapeEnum::Vertex).take(1);
            corners.extend(first.map(|v| pnt(&Vertex::from_shape_unchecked(v))));
        }
    }
}

impl Placed {
    pub fn place(&self) -> &Location {
        &self.place
    }

    /// No coordinate of its points is larger (mm), neither here nor where it was made.
    pub fn farthest(&self) -> f64 {
        let own = self.known.body.root().map_or(0.0, |root| {
            let [x, y, z] = root.centre;
            Pnt::new(x, y, z).distance(&Pnt::default()) + root.reach
        });
        own + self.place.transformation().translation_part().modulus()
    }

    /// Where `other` stands, seen from here.
    pub fn towards(&self, other: &Placed) -> Trsf {
        let place = self.place.inverted().multiplied(&other.place);
        *place.transformation()
    }

    /// How far along `line` it crosses a face ([`Operand::crossings`]).
    pub fn crossings(&self, line: &Lin) -> Answer<Vec<f64>> {
        let back = self.place.inverted();
        self.known
            .crossings(&line.transformed(back.transformation()))
    }

    /// Whether this solid holds a shell of `other` or another piece of it. The surfaces of the two must be apart: then one
    /// corner of each piece tells.
    pub fn holds(&self, other: &Placed) -> Answer<bool> {
        let there = self.towards(other);
        for p in &other.known.corners {
            work::tick();
            if self.known.has(&moved(p, &there))? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether a corner of `other` lies in this solid, farther than `deep` (mm) from its surface. The surfaces of the two may
    /// touch and cross.
    pub fn holds_a_corner(&self, other: &Placed, deep: f64) -> Answer<bool> {
        let there = self.towards(other);
        for p in &other.known.corners {
            work::tick();
            if self.known.room_around(&moved(p, &there))? > deep {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether its box holds a corner of `other`.
    fn may_hold(&self, other: &Placed) -> Answer<bool> {
        let around = self.known.around()?;
        let there = self.towards(other);
        Ok(other
            .known
            .corners
            .iter()
            .any(|p| !around.is_out_pnt(&moved(p, &there))))
    }

    /// This one, moved on by `place`.
    fn moved(&self, place: &Location) -> Placed {
        Placed {
            shape: self.shape.moved(place),
            known: self.known.clone(),
            place: place.multiplied(&self.place),
        }
    }
}

fn moved(p: &Pnt, place: &Trsf) -> Pnt {
    let (mut x, mut y, mut z) = (p.x(), p.y(), p.z());
    place.transforms_coords(&mut x, &mut y, &mut z);
    Pnt::new(x, y, z)
}

/// The shapes that were asked about last.
#[derive(Default)]
pub(crate) struct Operands(Mutex<Vec<Arc<Operand>>>);

/// So many pieces of bodies are kept, some 400 bytes each.
const MOST_KEPT: usize = 250_000;

impl Operands {
    /// The bodies that `s` is made of, in order: its solids, and what the faces outside of them bound. The faces of one
    /// compound are one mesh, and a shell is one of its own.
    pub fn pieces(&self, s: &Placed) -> Answer<Vec<Piece>> {
        let known = match s.known.pieces.get() {
            Some(known) => known.clone(),
            None => {
                let _aside = occt_parallel::work::Aside::begin();
                let pieces = Arc::new(self.pieces_of(&s.known.shape, false)?);
                s.known.pieces.get_or_init(|| pieces).clone()
            }
        };
        let placed = |p: &Piece| {
            let body = match &p.body {
                Ok(solid) => Ok(solid.moved(&s.place)),
                Err((faces, why)) => Err((faces.moved(&s.place), *why)),
            };
            Piece { body, ..p.clone() }
        };
        Ok(known.iter().map(placed).collect())
    }

    /// The bodies that the volume of `s` adds up. They may overlap. An error where a mesh in it is no sum of bodies; an
    /// open surface has no volume.
    pub fn bodies_that_add_up(&self, s: &Shape) -> Answer<Vec<Piece>> {
        let pieces = self.pieces_of(s, true)?;
        if let Some((_, why)) = pieces.iter().find_map(|p| p.body.as_ref().err()) {
            if !why.starts_with(OPEN) {
                fail!(whole "a mesh in it is {why}");
            }
        }
        Ok(pieces)
    }

    /// The same, anew. `overlap`: whether the bodies of one mesh may overlap one another.
    pub fn pieces_of(&self, s: &Shape, overlap: bool) -> Answer<Vec<Piece>> {
        let mut pieces = Vec::new();
        self.add_pieces(s, &mut Vec::new(), overlap, &mut pieces)?;
        Ok(pieces)
    }

    fn add_pieces(
        &self,
        s: &Shape,
        path: &mut Vec<usize>,
        overlap: bool,
        pieces: &mut Vec<Piece>,
    ) -> Answer<()> {
        match s.shape_type() {
            ShapeEnum::Solid => pieces.push(Piece {
                path: path.clone(),
                own_path: path.clone(),
                body: Ok(self.of(s)?),
            }),
            ShapeEnum::Compound | ShapeEnum::CompSolid => {
                let (faces, others): (Vec<_>, Vec<_>) = Children::of(s)
                    .enumerate()
                    .partition(|(_, part)| part.shape_type() == ShapeEnum::Face);
                let from = if others.is_empty() {
                    0
                } else {
                    faces.len() + others.len()
                };
                for (k, part) in others {
                    work::tick();
                    path.push(k);
                    self.add_pieces(&part, path, overlap, pieces)?;
                    path.pop();
                }
                if !faces.is_empty() {
                    let mesh = compound_of(faces.into_iter().map(|(_, face)| face))?;
                    self.add_mesh(&mesh, path, from, overlap, pieces)?;
                }
            }
            ShapeEnum::Shell | ShapeEnum::Face => self.add_mesh(s, path, 0, overlap, pieces)?,
            // (Wires, edges and corners hold no volume.)
            _ => {}
        }
        Ok(())
    }

    fn add_mesh(
        &self,
        mesh: &Shape,
        path: &[usize],
        from: usize,
        overlap: bool,
        pieces: &mut Vec<Piece>,
    ) -> Answer<()> {
        let piece = |own_path, body| Piece {
            path: path.to_vec(),
            own_path,
            body,
        };
        match bodies_of(mesh, overlap)? {
            Err(why) => pieces.push(piece(path.to_vec(), Err((self.of(mesh)?, why)))),
            Ok(solids) => {
                let several = solids.len() > 1;
                for (k, solid) in solids.iter().enumerate() {
                    work::tick();
                    let own = several.then_some(from + k);
                    pieces.push(piece(
                        path.iter().copied().chain(own).collect(),
                        Ok(self.of(solid)?),
                    ));
                }
            }
        }
        Ok(())
    }

    /// Whether a solid of `outer` holds a piece of `inner`; the surfaces of the two must be apart.
    pub fn holds(&self, outer: &Placed, inner: &Placed) -> Answer<bool> {
        for piece in self.pieces(outer)? {
            work::tick();
            if piece.shape().may_hold(inner)? && piece.solid("separation")?.holds(inner)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn of(&self, s: &Shape) -> Answer<Placed> {
        if s.is_null() {
            fail!("the shape is null");
        }
        let still = s.located(Location::default());
        let known = match self.known(&still) {
            Some(known) => known,
            None => {
                let _aside = occt_parallel::work::Aside::begin();
                self.keep(Arc::new(Operand::new(still)?))
            }
        };
        Ok(Placed {
            shape: s.clone(),
            known,
            place: s.location().clone(),
        })
    }

    fn known(&self, still: &Shape) -> Option<Arc<Operand>> {
        let mut kept = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        let at = kept.iter().rposition(|k| k.shape.is_equal(still))?;
        // The last one asked for goes last.
        let found = kept.remove(at);
        kept.push(found.clone());
        Some(found)
    }

    fn keep(&self, new: Arc<Operand>) -> Arc<Operand> {
        // (Another thread may have been first with the same one.)
        if let Some(known) = self.known(&new.shape) {
            return known;
        }
        let mut kept = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        kept.push(new.clone());
        let mut room = MOST_KEPT;
        let from = kept
            .iter()
            .rposition(|k| match room.checked_sub(k.body.size()) {
                Some(rest) => {
                    room = rest;
                    false
                }
                None => true,
            });
        // (The new one stays, however large.)
        let old = from.map_or(0, |from| (from + 1).min(kept.len() - 1));
        kept.drain(..old);
        new
    }
}
