//! The volume a solid passes through on a straight move, with the solid's own surfaces.
//!
//! Move a solid along +z by `travel`. Over every point of the plane below, the space it passes through reaches from
//! the lowest place of the solid there to its highest place plus the travel, as long as the travel closes every gap
//! the solid has along z. If it does not the part is refused ([`Stop::Gap`]). So its boundary is known without a boolean:
//!
//! - what is seen of the solid from below, where it is;
//! - what is seen of it from above, moved up by the travel;
//! - upright walls where one of the two ends or jumps: at the outline, and where a part of the solid stands in
//!   front of another.
//!
//! What is seen keeps the solid's own surfaces, with a new border. A wall is ruled along z over its border curve: a
//! plane, a cylinder or a B-spline of degree one along z. The mesh of the solid only says where to begin searches
//! on the exact surfaces.
//!
//! The steps, in the order [`Sweep::run`] takes them:
//!
//! | file | |
//! |---|---|
//! | `source.rs` | The solid: its faces and edges, and a mesh to begin searches at. |
//! | `curves.rs` | The curves where what is seen can change: edges, and folds, where a face turns over. |
//! | `map.rs`, `refine.rs`, `tangents.rs` | These curves seen along z, cut at their crossings: a map of the plane. |
//! | `locate.rs` | The faces above a point of the plane, in order. |
//! | `borders.rs` | Which stretches of the curves are borders of what is seen from below or from above. |
//! | `gaps.rs` | Whether the travel closes every gap of the solid. |
//! | `chains.rs`, `junctions.rs` | These joined to chains from one branching point to the next. |
//! | `corners.rs`, `table.rs` | The corners, each made once: which borders end in it, and where. Loops round the regions. |
//! | `fit.rs` | For each chain, from corner to corner, the exact points on the surfaces beside it, and curves through them. |
//! | `faces.rs`, `settle.rs` | Faces, walls and their edges, each shared by two faces, as a solid. |
//! | `check.rs` | The result against the part, at places all over both and beside every border. |
//! | `play.rs` | With a clearance: the result against the part as it was given, which has to be that far from it. |
//! | `cavity.rs` | A block that the result is cut out of: whether a cavity comes of it. |
//! | `ladder.rs` | The attempts, one after the other, the mending of what they leave wrong, and the limit of work. |
//! | `spots.rs`, `mend.rs` | Where a result is wrong; one sheet carried on over the others there. |
//! | `grow.rs` | With a clearance the part is grown first: a sweep of a larger part, nothing else. |
//! | `grower.rs`, `outward.rs`, `bow.rs`, `basis.rs`, `bend.rs`, `assemble.rs` | That face by face. |
//! | `held.rs` | Each grown face held against the distance. |
//! | `tangle.rs`, `untangle.rs` | Where the grown faces run through each other: which do, and cut there. |
//! | `creases.rs` | Or left as they are, with the lines in which they cross. |
//!
//! **Corners.** Where a surface stands nearly upright, a step of 1e-8 mm sideways can be a tenth of a millimetre in
//! height, and curves run into each other in the map that are far apart in space. So the places of the map are kept
//! to [`Options::snap`], and no height is read off a face over a place of the map where a curve of that face goes
//! through it: a corner gets its place in space from the edges and folds that end in it or meet there, once for all
//! borders round it (`table.rs`).
//!
//! **Upright faces.** A flat or round face that stands upright is one line in the map ([`Trace`]), though its edges
//! lie a hair to either side of it. All of them are laid on that line, and so are its corners. A place that was
//! read off a loose edge, or where one cuts another curve, is known no better than that edge.
//!
//! **How exact it is.** The curves between the corners are exact to [`Options::fit`]. Where two of them run closer
//! to each other than that, no solid may come of them; there one face is carried on over the others ([`Mend`]). The
//! check of the result looks beside every border, at places all along it: a wall that stands more than 0.003 mm beside
//! its place there is refused. A gap that the travel leaves open by more than that is refused there, too, should `gaps.rs`
//! have missed it. With a clearance the result is held against the part as it was given as well: a place that is nearer to it
//! than the clearance less 1 % of that, or 0.002 mm if that is less, and less [`Options::fit`], is refused ([`play::least`]).
//!
//! What depends on the number of faces or curves, each for the time it takes:
//!
//! | more than | file | |
//! |---|---|---|
//! | [`SCAN`] faces | `ladder.rs` | It is mended after the first attempt, not after all of them. |
//! | `FEW` faces | `ladder.rs` | Tangent curves are not spread at first, all curves together may have the most places from the start, and nobody looks whether the result can be meshed. |
//! | `grower::MANY` faces | `grow.rs`, `grower.rs`, `outward.rs` | Its grown faces are fitted roughly first, to 1e-6 mm with cubic splines, and again only where that is off (`held.rs`). It is grown in two ways instead of four, and cut where its faces cross only if it has sharp inner edges. |
//! | `refine::MANY` curves | `refine.rs` | Chords that run side by side are just halved, not cut at matching places. |

mod assemble;
mod basis;
mod bend;
mod borders;
mod bow;
mod cavity;
mod chains;
mod check;
mod corners;
mod creases;
mod curves;
mod faces;
mod fit;
mod gaps;
mod grow;
mod grower;
mod held;
mod junctions;
mod ladder;
mod locate;
mod map;
mod mend;
mod outward;
mod play;
mod refine;
mod settle;
mod source;
mod spots;
mod table;
mod tangents;
mod tangle;
mod untangle;

pub use ladder::Mend;

use std::collections::BTreeMap;
use std::sync::OnceLock;

use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomSurface, HCurve, HSurface, SurfD1, SurfD2};
use occt_gp::{Dir, Pnt, Pnt2d, Vec3};
use occt_parallel::work::room;
use occt_topo::{Edge, Face, Shape};

use crate::context::OcctCtx;
use crate::error::{called, fail};
use crate::history::FaceHist;
use crate::primitives::finite;

/// Above so many faces one attempt takes minutes, so the part is mended before the next. (Faces of the part as
/// given: one that is grown gets a rounding along every edge.)
pub(super) const SCAN: usize = 5000;

/// A place of the map: seen along z.
pub(super) type Vec2 = [f64; 2];

pub(super) fn distance(a: Vec2, b: Vec2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[derive(Clone, Debug)]
pub(super) enum Stop {
    /// Another attempt can come out.
    Wrong(String, Option<Place>),
    /// No other attempt helps.
    Unusable(String, Option<Place>),
    /// Telling curves apart that run close to each other takes too many places.
    TooFine(String),
    TooMuch(String),
    /// The travel does not close a gap of the solid along the move, this wide (mm).
    Gap(f64),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Place {
    /// Of the map, and seen from below, from above. There it can be mended.
    Seen(Vec2, [bool; 2]),
    /// Before there was a map of the part.
    Part(Pnt),
}

pub(super) type Step<T = ()> = Result<T, Stop>;

/// Seen from below (0) or from above (1) only.
pub(super) fn only(m: usize) -> [bool; 2] {
    [m == 0, m == 1]
}

impl Stop {
    /// Adds the place, unless it has one already.
    pub fn seen_at(self, [x, y]: Vec2, seen: [bool; 2]) -> Stop {
        match self {
            Stop::Wrong(why, None) if x.is_finite() && y.is_finite() => Stop::Wrong(
                format!("{why} near {x:.5} {y:.5}"),
                Some(Place::Seen([x, y], seen)),
            ),
            other => other,
        }
    }
    pub fn on_part(self, p: Option<Pnt>) -> Stop {
        let is_known = |p: &Pnt| p.x().is_finite() && p.y().is_finite() && p.z().is_finite();
        let place = p.filter(is_known).map(Place::Part);
        match self {
            Stop::Wrong(why, None) => Stop::Wrong(why, place),
            Stop::Unusable(why, None) => Stop::Unusable(why, place),
            other => other,
        }
    }
    pub fn place(&self) -> Option<Place> {
        match self {
            Stop::Wrong(_, place) | Stop::Unusable(_, place) => *place,
            _ => None,
        }
    }
}

/// `Stop` is no `std::error::Error` itself, or this would clash with `impl From<T> for T`.
impl<E: std::error::Error> From<E> for Stop {
    fn from(e: E) -> Stop {
        Stop::Wrong(e.to_string(), None)
    }
}

/// For errors whose place is not known, or is added by the caller.
macro_rules! wrong {
    ($($what:tt)+) => { return Err($crate::swept::Stop::Wrong(format!($($what)+), None)) };
}
pub(super) use wrong;

/// `wrong!` with a place of the map, seen from the sides `seen`.
macro_rules! wrong_at {
    ($p:expr, $seen:expr, $($what:tt)+) => {
        return Err($crate::swept::Stop::Wrong(format!($($what)+), None).seen_at($p, $seen))
    };
}
pub(super) use wrong_at;

/// `make(i)` for `i` in `0..n`, on several threads; the results in order.
pub(super) fn each<T: Send>(n: usize, make: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let mut items: Vec<usize> = (0..n).collect();
    occt_parallel::map_mut(
        true,
        false,
        &mut items,
        &mut (),
        || (),
        |(), _, &mut i| make(i),
    )
}

/// A line in which two faces of a grown solid run through each other. What is seen changes over there, though it is
/// no edge of the solid.
#[derive(Clone, Debug)]
pub(super) struct Crossing {
    pub c: HCurve,
    pub from: f64,
    pub to: f64,
    pub face: [usize; 2],
    pub at: [HCurve2d; 2],
    /// The same number is the same point.
    pub end: [usize; 2],
    pub point: [Pnt; 2],
}

/// Lengths in mm.
#[derive(Clone, Debug)]
pub(super) struct Options {
    /// Points of the map closer than this are one.
    pub snap: f64,
    /// How far a chord may stray from its curve in the map (less where others are near).
    pub chord: f64,
    /// A normal whose z is below this is horizontal.
    pub gzero: f64,
    /// Deflection and angle of the mesh that says where to look for points.
    pub mesh: f64,
    pub ang: f64,
    /// How far a new curve may be from the surfaces it lies on.
    pub fit: f64,
    /// Sheets closer than this meet along their common border.
    pub zeps: f64,
    /// A sheet that ends short of its border by less is taken to its end.
    pub lax: f64,
    /// A region that is narrower than this in the map is a slit where two edges lie behind one another.
    pub thin: f64,
    /// More on all curves together are too many.
    pub places: usize,
    /// How curves that leave a place tangent to each other are kept in order: spread, or joined.
    pub spread: bool,
    /// Only the layers are asked for, no border: any mesh will do.
    pub sketch: bool,
    /// The solid was grown: its faces can fold over themselves and run through each other.
    pub grown: bool,
    /// Some of them do: it has creases tighter than the clearance, and they were left as they are.
    pub folded: bool,
    /// Where they do, as far as it is known.
    pub crossings: Vec<Crossing>,
    pub posts: Vec<mend::Post>,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            snap: 1e-8,
            chord: 2e-4,
            gzero: 1e-7,
            mesh: 0.02,
            ang: 0.2,
            fit: 2e-5,
            zeps: 5e-4,
            lax: 2e-2,
            thin: 2e-5,
            places: 6_000_000,
            spread: false,
            sketch: false,
            grown: false,
            folded: false,
            crossings: Vec::new(),
            posts: Vec::new(),
        }
    }
}

/// The line in the map that an upright face stands over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Trace {
    /// Of a flat face: through `o`, square to `across` (of length 1).
    Straight { o: Vec2, across: Vec2 },
    /// Of a round face.
    Round { middle: Vec2, radius: f64 },
}

impl Trace {
    /// How far `p` is beside it (mm), with a sign.
    pub fn off(&self, p: Vec2) -> f64 {
        match self {
            Trace::Straight { o, across } => (p[0] - o[0]) * across[0] + (p[1] - o[1]) * across[1],
            Trace::Round { middle, radius } => distance(p, *middle) - radius,
        }
    }
    /// Square to it, of length 1, to where [`Trace::off`] is more than 0.
    pub fn across(&self, p: Vec2) -> Vec2 {
        match self {
            Trace::Straight { across, .. } => *across,
            Trace::Round { middle, .. } => {
                let (x, y) = (p[0] - middle[0], p[1] - middle[1]);
                let far = x.hypot(y).max(1e-300);
                [x / far, y / far]
            }
        }
    }
    /// The place on it nearest to `p`, at the same height.
    pub fn laid(&self, p: Pnt) -> Pnt {
        let at = [p.x(), p.y()];
        let [x, y] = self.across(at);
        match self {
            Trace::Straight { .. } => {
                let off = self.off(at);
                Pnt::new(at[0] - off * x, at[1] - off * y, p.z())
            }
            Trace::Round { middle, radius } => {
                Pnt::new(middle[0] + x * radius, middle[1] + y * radius, p.z())
            }
        }
    }
}

pub(super) struct Surf {
    pub face: Face,
    pub s: HSurface,
    /// 1 where the surface's own normal points out of the solid, else -1.
    pub sign: f64,
    /// The face stands upright all over: it is seen from neither side.
    pub side: bool,
    /// The line it stands over then, if it is flat or round. All its edges and corners are laid on that.
    pub trace: Option<Trace>,
    pub u_periodic: bool,
    pub v_periodic: bool,
    pub plane: bool,
    /// The face is the whole patch.
    pub rect: bool,
    /// The bounds of the face, then of its surface, in the surface's parameters.
    pub u0: f64,
    pub u1: f64,
    pub v0: f64,
    pub v1: f64,
    pub su0: f64,
    pub su1: f64,
    pub sv0: f64,
    pub sv1: f64,
    /// The nodes of the mesh.
    pub uv: Vec<Pnt2d>,
    pub p: Vec<Pnt>,
    /// Per node: z of the outward normal, and its sign.
    pub g: Vec<f64>,
    pub sn: Vec<i8>,
    /// The triangles, and those before the steep ones were divided.
    pub t: Vec<[usize; 3]>,
    pub t0: Vec<[usize; 3]>,
    /// For [`Sweep::inside`], once it is asked.
    pub class: OnceLock<Option<FClass2d>>,
}

/// Where the surface has no value (the tip of an offset, a parameter that is no number) these give numbers that are
/// none: every search ends there without a result.
impl Surf {
    pub fn at(&self, q: Pnt2d) -> Pnt {
        self.s
            .d0(q.x(), q.y())
            .unwrap_or_else(|_| Pnt::new(f64::NAN, f64::NAN, f64::NAN))
    }
    pub fn d1(&self, u: f64, v: f64) -> SurfD1 {
        self.s.d1(u, v).unwrap_or_else(|_| {
            let none = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
            SurfD1 {
                p: Pnt::new(f64::NAN, f64::NAN, f64::NAN),
                d1u: none,
                d1v: none,
            }
        })
    }
    pub fn d2(&self, u: f64, v: f64) -> SurfD2 {
        self.s.d2(u, v).unwrap_or_else(|_| {
            let none = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
            SurfD2 {
                p: Pnt::new(f64::NAN, f64::NAN, f64::NAN),
                d1u: none,
                d1v: none,
                d2u: none,
                d2v: none,
                d2uv: none,
            }
        })
    }
}

pub(super) struct CoEdge {
    pub face: usize,
    pub edge: usize,
    pub rev: bool,
    pub pc: HCurve2d,
    /// Its nodes in the mesh of the face, and their parameters.
    pub nd: Vec<usize>,
    pub param_at: Vec<f64>,
    /// Between which nodes the face turns over, and at which parameter.
    pub trans: BTreeMap<usize, f64>,
}

pub(super) struct SrcEdge {
    /// Its corners, as places in [`Sweep::ends`]. None for a crossing.
    pub v: Option<[usize; 2]>,
    pub e: Edge,
    pub c: HCurve,
    pub f: f64,
    pub l: f64,
    pub ce: Vec<usize>,
    pub tol: f64,
    /// Of an edge of an upright face: the line that this stands over.
    pub trace: Option<Trace>,
}

#[derive(Clone, Debug)]
pub(super) struct CurveSide {
    pub face: usize,
    /// -1 where the face is seen from below, 1 from above, 0 for one that stands upright.
    pub sgn: i32,
    /// Of an edge: its curve on the face.
    pub pc: Option<HCurve2d>,
    /// Whether the face lies to the left of the curve, seen from above.
    pub left: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum EndRef {
    #[default]
    None,
    /// On an edge, at this parameter.
    Edge(usize, f64),
    /// At a point of the face that other folds may share.
    Local(usize),
}

/// A curve where what is seen can change: a piece of an edge, or a fold of a face.
#[derive(Clone, Debug, Default)]
pub(super) struct Curve {
    pub fold: bool,
    /// Of an edge: its place in [`Sweep::edges`].
    pub edge: usize,
    pub c: Option<HCurve>,
    pub ta: f64,
    pub tb: f64,
    pub s: Vec<CurveSide>,
    /// Of a fold: its places on the surface and their parameters.
    pub uv: Vec<Pnt2d>,
    pub ts: Vec<f64>,
    /// Of a fold: between which of its places it goes straight on the surface, because no smooth line was found there
    /// ([`Sweep::lay_restless`]). Empty if nowhere.
    pub straight: Vec<bool>,
    /// The parameters it is first cut at.
    pub base: Vec<f64>,
    pub r: [EndRef; 2],
    /// Its ends, as places in [`Sweep::ends`].
    pub g: [usize; 2],
    /// Of a fold, once known: 1 where its sheets lie to the left, -1 to the right.
    pub lv: i32,
    /// An edge of an upright flat face lies on its line in the map, also where the kernel's curve is a hair beside it.
    pub trace: Option<Trace>,
    /// So does one of an upright cylinder on its circle: round `middle`, at `radius`.
    pub held: bool,
    pub middle: Vec2,
    pub radius: f64,
    /// Which side's face says where an edge is. The kernel's curve for an edge is a hair beside its faces: enough
    /// for a seam to come out on the wrong side of an outline that runs along it, and on a steep face a millionth
    /// of a mm is much in height.
    pub on: Option<usize>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Tag {
    pub k: usize,
    pub t0: f64,
    pub t1: f64,
}

/// A stretch of the map between two of its points, and the curves that run along it.
#[derive(Clone, Debug)]
pub(super) struct Segment {
    pub a: usize,
    pub b: usize,
    pub tags: Vec<Tag>,
}

/// A place of a face over a point of the map.
#[derive(Clone, Copy, Debug)]
pub(super) struct Hit {
    pub face: usize,
    pub u: f64,
    pub v: f64,
    pub z: f64,
    /// -1 where the face is seen from below, else 1.
    pub sgn: i32,
}

/// A uniform grid of numbers: those of cell `c` are `it[st[c]..st[c + 1]]`.
#[derive(Clone, Debug, Default)]
pub(super) struct Grid {
    pub x0: f64,
    pub y0: f64,
    pub h: f64,
    pub nx: usize,
    pub ny: usize,
    pub st: Vec<usize>,
    pub it: Vec<u32>,
}

impl Grid {
    pub fn cx(&self, x: f64) -> usize {
        (((x - self.x0) / self.h).floor().max(0.0) as usize).min(self.nx - 1)
    }
    pub fn cy(&self, y: f64) -> usize {
        (((y - self.y0) / self.h).floor().max(0.0) as usize).min(self.ny - 1)
    }
    pub fn cell(&self, x: f64, y: f64) -> usize {
        self.cy(y) * self.nx + self.cx(x)
    }
    pub fn of(&self, cell: usize) -> &[u32] {
        &self.it[self.st[cell]..self.st[cell + 1]]
    }
    /// Puts each of `0..n` into the cells that `cells(i, emit)` names. `cells` is asked twice.
    pub fn build(&mut self, n: usize, cells: impl Fn(usize, &mut dyn FnMut(usize))) {
        /// So many cells are named in one step of work.
        const NAMED: usize = 32;
        let mut st = vec![0usize; room::<usize>(self.nx * self.ny + 1)];
        for i in 0..n {
            let mut count = 0;
            cells(i, &mut |c| {
                st[c + 1] += 1;
                count += 1;
            });
            occt_parallel::ticks(1 + count / NAMED);
        }
        for c in 0..self.nx * self.ny {
            st[c + 1] += st[c];
        }
        let mut next = st.clone();
        // Things that lie over all of the grid are in all of its cells, each of them.
        let mut it = vec![0u32; room::<u32>(st[self.nx * self.ny])];
        for i in 0..n {
            cells(i, &mut |c| {
                it[next[c]] = i as u32;
                next[c] += 1;
            });
        }
        (self.st, self.it) = (st, it);
    }
}

/// The curves cut at their crossings, seen from above. Half edges: `2i` runs along segment `i`, `2i + 1` against
/// it. `usize::MAX` is none.
#[derive(Clone, Debug, Default)]
pub(super) struct PlanarMap {
    pub points: Vec<Vec2>,
    /// `a < b` in each.
    pub segments: Vec<Segment>,
    /// Per half edge: the next one round its region, which lies on its left; and that region.
    pub next: Vec<usize>,
    pub region: Vec<usize>,
    /// Per point: the half edges leaving it, counterclockwise.
    pub out: Vec<Vec<usize>>,
    /// Per region: one half edge of each of its loops. Region 0 is outside.
    pub loops: Vec<Vec<usize>>,
    /// Per region: a point well inside it, and how far that is from its border.
    pub inside: Vec<Vec2>,
    pub clearance: Vec<f64>,
}

impl PlanarMap {
    pub fn head(&self, h: usize) -> usize {
        let s = &self.segments[h / 2];
        if h & 1 == 1 {
            s.a
        } else {
            s.b
        }
    }
    pub fn tail(&self, h: usize) -> usize {
        self.head(h ^ 1)
    }
}

/// Where a curve that leaves a point tangent to another one was joined to it, further on.
#[derive(Clone, Debug)]
pub(super) struct Junction {
    pub guest: usize,
    /// Which end of the guest and of the host the common point is: 0 or 1.
    pub gend: usize,
    pub host: usize,
    pub hend: usize,
    /// The point of the map where they part.
    pub v: Option<usize>,
    /// The parameters of host and guest there.
    pub th: f64,
    pub tg: f64,
    pub p: Vec2,
}

/// A stretch of a curve, and how near (mm) to it a place is beside it.
#[derive(Clone, Copy, Debug)]
pub(super) struct CurvePiece {
    pub k: usize,
    pub t0: f64,
    pub t1: f64,
    pub a: Vec2,
    pub b: Vec2,
    pub near: f64,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Stretches {
    pub grid: Grid,
    pub pieces: Vec<CurvePiece>,
}

/// Which curve of a face a border is: side `ks` of curve `k`; none where the border only passes over
/// the face.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Side {
    pub face: Option<usize>,
    pub k: Option<usize>,
    pub ks: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct End {
    pub reg: usize,
    /// A place of the face that is seen there. None outside of the solid's outline.
    pub h: Option<Hit>,
    pub o: Side,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Kind {
    /// An edge between two faces that meet there.
    #[default]
    Shared,
    /// A wall between a face and another one behind it, seen from one side.
    Wall,
    /// The outline: a wall from what is seen from below up to what is seen from above.
    Outline,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Fitted {
    /// None where the border has no length: it is one place, and no edge of the result.
    pub c: Option<HCurve>,
    pub t0: f64,
    pub t1: f64,
    /// How far the curve is from its places on the surfaces, at most.
    pub dev: f64,
    /// It goes past the end of its wall near one of its own ends.
    pub swings: bool,
    /// On the face, then on the wall or on the second face. (None: on a plane, where none is needed.)
    pub pc: Vec<Option<HCurve2d>>,
    /// Its ends, in space and on the same surfaces.
    pub a: Pnt,
    pub b: Pnt,
    pub qa: Vec<Pnt2d>,
    pub qb: Vec<Pnt2d>,
    /// It only stands for a border that could not be drawn, and why that could not.
    pub wrong: Option<String>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum WallKind {
    #[default]
    Plane,
    Cylinder,
    Ruled,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Wall {
    pub kind: WallKind,
    pub s: Option<HSurface>,
    pub o: Pnt,
    /// Along a plane one: the direction of its u.
    pub dir: Option<Dir>,
    pub sgn: f64,
    pub off: f64,
    pub flip: bool,
}

impl Wall {
    /// Where a point over parameter `t` of the chain's curve lies on it.
    pub fn uv(&self, t: f64, p: &Pnt) -> Pnt2d {
        match self.kind {
            WallKind::Plane => {
                let (dx, dy) = self.dir.map_or((1.0, 0.0), |d| (d.x(), d.y()));
                Pnt2d::new((p.x() - self.o.x()) * dx + (p.y() - self.o.y()) * dy, p.z())
            }
            WallKind::Cylinder => Pnt2d::new(self.sgn * t + self.off, p.z() - self.o.z()),
            WallKind::Ruled => Pnt2d::new(t, p.z()),
        }
    }
}

/// A border from one branching point to the next.
#[derive(Clone, Debug, Default)]
pub(super) struct Chain {
    pub kind: Kind,
    /// Of a wall or a shared edge: seen from below (0) or from above (1).
    pub m: usize,
    /// Its half edges of the map, in order.
    pub h: Vec<usize>,
    /// Its points of the map, and its curve between these parameters (`ta < tb`).
    pub va: usize,
    pub vb: usize,
    pub curve: usize,
    pub ta: f64,
    pub tb: f64,
    /// `e[m][0]` left of it, `e[m][1]` right of it, seen from below (`m == 0`) or above.
    pub e: [[End; 2]; 2],
    /// Of a wall: the side the solid is on.
    pub inside_left: bool,
    /// The lower and the upper border of a wall; a shared edge has only `lo`.
    pub lo: Fitted,
    pub hi: Fitted,
    pub w: Wall,
    /// Sides of the shared edge if this wall has no height after both borders are drawn.
    pub flat: Option<[Side; 2]>,
    /// Where a wall's two borders cross.
    pub split: Option<f64>,
    /// Between which parameters its curves were drawn, once they are.
    pub drawn: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum Life {
    #[default]
    Alive,
    /// It has no length: its two ends are one point, and the walk along the borders goes on through it.
    Point,
    /// It is gone, and nothing ends there.
    Gone,
}

type Known = ([f64; 2], bool, Option<usize>, Vec<f64>, Vec<bool>);

/// One attempt at the sweep of a solid, step by step. `m` is 0 for what is seen from below and 1 for what
/// is seen from above, everywhere. A half chain is `2c` along chain `c` and `2c + 1` against it.
#[derive(Default)]
pub(super) struct Sweep {
    pub options: Options,
    pub travel: f64,

    // source.rs
    pub src: Shape,
    pub faces: Vec<Surf>,
    pub coedges: Vec<CoEdge>,
    pub edges: Vec<SrcEdge>,
    /// So many faces are the part's own. Those after them belong to posts.
    pub own_faces: usize,
    /// The box of the solid, and the longest step of a mesh.
    pub lo: [f64; 3],
    pub hi: [f64; 3],
    pub maxlen: f64,

    // curves.rs
    pub curves: Vec<Curve>,
    /// Folds that are never seen: where to look for sheets, no borders.
    pub gap_folds: Vec<Curve>,
    /// The end points that curves share.
    pub ends: Vec<Pnt>,

    // map.rs
    pub map: PlanarMap,
    /// Per curve: the points of the map at its ends.
    pub v0: Vec<usize>,
    pub v1: Vec<usize>,
    /// Per curve: where it was cut before the map was made of it. Until then, where another sweep of the part cut it.
    pub cuts: Vec<Vec<f64>>,
    /// What another sweep of the same part knew of its curves: their ends, whether they are folds, on which face, where they
    /// were cut, and where they go straight.
    pub known: Vec<Known>,
    /// Per curve: its circle, if it is a round edge of an upright cylinder.
    pub ring: Vec<Option<usize>>,
    pub junctions: Vec<Junction>,
    /// The folds, and the edges that are not exact: how near to one of them its faces are uncertain, at most.
    pub folds: Stretches,
    pub loose_edges: Stretches,
    /// Of all segments.
    pub border_grid: Grid,

    // locate.rs
    /// The triangles of all faces (face, place in its `t0`), how far the surface may reach past each, and
    /// a grid of them.
    pub tr: Vec<(u32, u32)>,
    pub bulge: Vec<f32>,
    pub triangle_grid: Grid,
    /// Per region: the faces over it in order, what is seen, and whether there is anything.
    pub layers_in: Vec<Vec<Hit>>,
    pub visible: [Vec<Option<Hit>>; 2],
    pub covered: Vec<bool>,

    // borders.rs, per direction and region or segment
    pub region_of: [Vec<usize>; 2],
    pub border: [Vec<bool>; 2],
    pub kinds: [Vec<Kind>; 2],
    pub owners: [Vec<[Side; 2]>; 2],
    pub heights: [Vec<[f64; 2]>; 2],
    /// The travel (mm) that closes every gap of the solid, or 0 if this one does.
    pub needed: f64,

    // chains.rs, junctions.rs
    pub chains: Vec<Chain>,
    pub life: Vec<Life>,
    /// Per direction and point of the map: the half chains that leave it, counterclockwise.
    pub around: [BTreeMap<usize, Vec<usize>>; 2],
    pub merged_into: Vec<usize>,
    pub node_xy: Vec<Vec2>,
    /// Per junction and direction: whether it went back to the common end of its curves.
    pub moved_back: Vec<[bool; 2]>,

    // table.rs
    /// The corners, each made once for all borders that end in it.
    table: table::Table,

    // corners.rs
    /// Per direction: the loops round the regions, as half chains, and the region of each.
    pub loops: [Vec<Vec<usize>>; 2],
    pub loop_region: [Vec<usize>; 2],
    /// What of the result could not be made, and is missing in it.
    pub unmade: Vec<Stop>,
}

impl Sweep {
    /// The point that `v` became a part of.
    pub fn node_of(&self, mut v: usize) -> usize {
        while self.merged_into[v] != v {
            v = self.merged_into[v];
        }
        v
    }
}

impl OcctCtx {
    /// The volume that solid `h`, grown by `clearance` (mm, 0 for none) on every side, passes through on a straight
    /// move of `travel` (mm) along `direction`, which can have any length.
    ///
    /// At single places it may lie outside of the exact volume, by at most 0.002 mm: [`OcctCtx::swept_mends`] says
    /// where.
    pub fn swept_volume(
        &mut self,
        h: usize,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
    ) -> crate::error::Result<usize> {
        self.swept_volume_with(h, direction, travel, clearance, None)
    }

    /// With `post`, a width in mm, a place that cannot be mended is covered by a flat post, about as wide and no
    /// higher above the exact volume than that. Without it such a part is an error.
    pub fn swept_volume_with(
        &mut self,
        h: usize,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
        post: Option<f64>,
    ) -> crate::error::Result<usize> {
        called("swept_volume", || {
            if !finite(&direction) || !finite(&[travel, clearance]) {
                fail!("arguments must be finite");
            }
            if travel <= 0.0 || clearance < 0.0 {
                fail!("the travel must be positive and the clearance not negative");
            }
            if !post.is_none_or(|wide| wide.is_finite() && wide > 0.0) {
                fail!("the width of a post must be positive");
            }
            // The square of a very large or a very small number is none. A power of two changes nothing else.
            let most = direction.iter().fold(0.0f64, |most, x| most.max(x.abs()));
            let by = 2f64.powi(-most.log2().clamp(-1000.0, 1000.0) as i32);
            let [x, y, z] = direction.map(|x| x * by);
            let Ok(direction) = Dir::new(x, y, z) else {
                fail!("the direction must be non-zero");
            };
            let limits = mend::Limits { flat: post };
            let (swept, mends) =
                ladder::swept_volume(self.shape(h)?, direction, travel, clearance, &limits)?;
            let swept = self.push(swept, FaceHist::New)?;
            if !mends.is_empty() {
                self.mends.insert(swept, mends);
            }
            Ok(swept)
        })
    }

    /// Where the swept volume `h` is not the exact one.
    pub fn swept_mends(&self, h: usize) -> &[Mend] {
        self.mends.get(&h).map_or(&[], Vec::as_slice)
    }
}
