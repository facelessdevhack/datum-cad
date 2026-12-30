//! What the bolts take up, for a check that asks what runs into them: solids for each screw, washer and nut, as far as it is
//! known where it is and how it is turned.

use super::{along, Bolt, Fitted, Piece, Placed};
use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::bearing::{along as stretches, Footprint};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::reach::nut_face;
use crate::insertion::spots::{
    self,
    seats::{seats, Group, Rod, Seats},
};
use crate::ir::Design;
use crate::mechanism::place;
use crate::mechanism::turning::Standing;
use crate::stacked_bolt::Shank;
use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_3;

/// A regular hexagon is this much wider over its corners than over its flats.
pub(crate) const CORNERS: f64 = 1.154_700_538_379_251_7;

/// So much less room (mm) than it is high lets a nut into a slot, too.
const SLOT_MM: f64 = 0.01;

/// One place that a piece may be in.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Place {
    /// It is within this solid ...
    pub within: Handle,
    /// ... and has all of this one: the same where nothing about it is open. `None`: nothing is known that it has.
    pub surely: Option<Handle>,
    /// What it is made of, each as it is told ([`Told`]).
    pub made_of: Vec<(Told, Handle)>,
    /// Where its line is (mm), of a bolt without a locator.
    pub at: Option<[f64; 2]>,
    /// The height (mm) of the face that a nut bears on, along the line of its bolt, of one with a locator.
    pub face: Option<f64>,
}

impl Place {
    /// Where nothing is open.
    pub(crate) fn exact(solid: Handle, made_of: Vec<(Told, Handle)>) -> Place {
        Place {
            within: solid,
            surely: Some(solid),
            made_of,
            at: None,
            face: None,
        }
    }
}

/// What of a bolt something runs into.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Told {
    Head,
    Shank,
    Washer,
    Nut,
}

/// A screw, washer or nut of a bolt; of a bolt without a locator all of them together.
#[derive(Clone, Debug)]
pub(crate) struct Body {
    pub fitted: Fitted,
    pub places: Vec<Place>,
    /// Why it may be somewhere else, too. `None`: it is in one of these places.
    pub open: Option<String>,
    /// The first of the bodies that are alike and may be in the same places, which speaks for all of them. (Only of bolts
    /// without a locator.)
    pub like: usize,
    /// Whether a printed screw turns it: its places are then all that it takes up in a turn.
    pub turned: bool,
}

impl Body {
    /// Nothing about it is open.
    pub(crate) fn is_exact(&self) -> bool {
        let one = |p: &Place| p.surely == Some(p.within);
        self.open.is_none() && matches!(&self.places[..], [p] if one(p))
    }

    /// The part it is told to be on: the one under the head for that and the washer.
    pub(crate) fn part(&self, told: Option<Told>) -> usize {
        match self.or_nut(told) {
            Some(Told::Shank | Told::Nut) => self.fitted.joins[0],
            _ => self.fitted.joins[1],
        }
    }

    /// Nobody knows where in its part it is.
    pub(crate) fn is_loose(&self) -> bool {
        self.fitted.goes_with.fixed().is_none()
    }

    /// Its name, or that of one piece of it. `part`: [`Self::part`].
    pub(crate) fn told(&self, told: Option<Told>, part: &str) -> String {
        self.told_as(&format!("`{}`", self.fitted.name), told, part)
    }

    /// [`Self::told`] by another `name`.
    pub(crate) fn told_as(&self, name: &str, told: Option<Told>, part: &str) -> String {
        if self.turned {
            return format!("{name} on `{part}` at some angle of its printed screw");
        }
        let whole = matches!(self.fitted.piece, Piece::Screw(_));
        match self.or_nut(told) {
            Some(Told::Head) => format!("the head of {name} on `{part}`"),
            Some(Told::Shank) => format!("the shank of {name} in `{part}`"),
            Some(Told::Washer) if whole => format!("the washer of {name} on `{part}`"),
            Some(Told::Nut) if whole => format!("the nut of {name} on `{part}`"),
            Some(Told::Nut) => format!("the nut {name} on `{part}`"),
            Some(Told::Washer) | None => format!("{name} on `{part}`"),
        }
    }

    fn or_nut(&self, told: Option<Told>) -> Option<Told> {
        let is_nut = matches!(self.fitted.piece, Piece::Holder(_));
        told.or(is_nut.then_some(Told::Nut))
    }

    /// The member it moves with.
    pub(crate) fn owner(&self) -> usize {
        self.fitted.goes_with.member()
    }
}

/// The first of the bodies ([`Body::like`]) of bolts without a locator, and one of them in each place that it may be in, or why
/// these are not known.
type Known = (usize, Result<Vec<Rod>, String>);

/// Everything that the bolts of an assembly take up.
pub(crate) struct Room<'a> {
    design: &'a Design,
    at: (&'a AssemblyGraph, &'a SolveResult),
    members: Vec<Option<Handle>>,
    pub bodies: Vec<Body>,
    /// Where each bolt without a locator may be, by its body, or why that is not known. `None`: nobody has looked.
    known: Option<Vec<Known>>,
    /// Whether all of them find a place of their own there.
    all_fit: bool,
}

/// `[low, high]` along the `Z` axis of the `frame` of both boxes together.
fn heights(frame: &Transform, boxes: [Option<BBox>; 2]) -> Option<[f64; 2]> {
    let [a, b] = boxes.map(|b| Some(crate::motion_check::moved_box(&b?, &frame.inverse())));
    let (a, b) = (a?, b?);
    Some([a.min[2].min(b.min[2]), a.max[2].max(b.max[2])])
}

impl<'a> Room<'a> {
    /// `members`: their solids, in their places. A bolt without a locator is somewhere in the room over its two parts, till it is
    /// [looked](Self::look) for.
    pub(crate) fn of(
        design: &'a Design,
        at: (&'a AssemblyGraph, &'a SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Room<'a> {
        let mut own = super::list(design, at.0, &[]);
        own.retain(|f| f.piece.is_on_a_line() && f.goes_with.fixed().is_some());
        let placed = super::in_place(own, design, at, members, backend);
        Self::with(&placed, design, at, members, backend)
    }

    /// [`Self::of`]; `placed`: the screws and washers of all bolts with a locator, and maybe others.
    pub(crate) fn with(
        placed: &[Placed],
        design: &'a Design,
        at: (&'a AssemblyGraph, &'a SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Room<'a> {
        let names = crate::assembly::member_display_names(design, at.0);
        let mut room = Room {
            design,
            at,
            members: members.to_vec(),
            bodies: Vec::new(),
            known: None,
            all_fit: false,
        };
        for fitted in super::list(design, at.0, &names) {
            let is_loose = fitted.goes_with.fixed().is_none();
            let bolt = design.connectors.get(fitted.connector);
            let bolt = bolt.and_then(|c| Bolt::of(design, c));
            let body = match fitted.piece {
                Piece::PanelNut(_) => continue,
                Piece::Washer(_) | Piece::Holder(_) if is_loose => continue,
                // (An insert is in its part.)
                Piece::Holder(_) if bolt.is_some_and(|b| b.nut.is_none()) => continue,
                _ if is_loose => room.somewhere(fitted, bolt, backend),
                Piece::Holder(_) => {
                    let is_its_screw = |p: &&Placed| {
                        p.fitted.edge == fitted.edge && matches!(p.fitted.piece, Piece::Screw(_))
                    };
                    let pose = placed.iter().find(is_its_screw).and_then(|p| p.pose);
                    room.nut((fitted, pose), bolt, backend)
                }
                _ => {
                    let is_it = |p: &&Placed| {
                        (p.fitted.edge, p.fitted.piece) == (fitted.edge, fitted.piece)
                    };
                    match placed.iter().find(is_it) {
                        Some(p) => {
                            let placed = Placed {
                                fitted,
                                ..p.clone()
                            };
                            room.located(placed, bolt, backend)
                        }
                        None => continue,
                    }
                }
            };
            room.bodies.push(body);
        }
        for k in 0..room.bodies.len() {
            let alike = (0..k).find(|&first| room.is_alike(first, k));
            room.bodies[k].like = alike.unwrap_or(k);
        }
        room
    }

    /// Whether these two are the same bolt between the same two parts, and nobody knows where.
    fn is_alike(&self, a: usize, b: usize) -> bool {
        let of = |k: usize| {
            let fitted = &self.bodies[k].fitted;
            let pieces = super::of(self.design.connectors.get(fitted.connector)?);
            let bought = pieces.filter_map(|p| self.design.standard_parts.get(p.bought()?));
            let bought: Vec<_> = bought.map(|p| (p.kind, &p.designation)).collect();
            Some((fitted.joins, bought))
        };
        self.bodies[a].is_loose() && self.bodies[b].is_loose() && of(a) == of(b)
    }

    /// The bodies that this first one speaks for ([`Body::like`]).
    pub(crate) fn alike(&self, first: usize) -> impl Iterator<Item = &Body> {
        self.bodies.iter().filter(move |b| b.like == first)
    }

    fn located(
        &self,
        placed: Placed,
        bolt: Option<Bolt>,
        backend: &mut impl GeometryBackend,
    ) -> Body {
        let (fitted, pose) = (placed.fitted, placed.pose);
        let solid = match placed.solid {
            Ok(solid) => solid,
            Err(why) => return self.round_its_line(fitted, bolt, why, backend),
        };
        let made_of = match (fitted.piece, bolt, pose) {
            (Piece::Screw(_), Some(bolt), Some(pose)) => {
                let [shank, _, head, _] = bolt.bodies(None);
                let under_head = shank[2] - shank[1];
                let own = [
                    (Told::Shank, [shank[0], 0.0, under_head]),
                    (
                        Told::Head,
                        [head[0], under_head, under_head + head[2] - head[1]],
                    ),
                ];
                let own = own.map(|(told, piece)| Some((told, cylinder(piece, &pose, backend)?)));
                own.into_iter().flatten().collect()
            }
            _ => vec![(Told::Washer, solid)],
        };
        Body {
            fitted,
            places: vec![Place::exact(solid, made_of)],
            open: None,
            like: 0,
            turned: false,
        }
    }

    /// The nut of a bolt with a locator: round, with the hexagon turned any way. It bears on the lowest face of its part, or on
    /// one in a slot over that where the bolt gets into it, too. `screw`: where that is.
    fn nut(
        &self,
        (fitted, screw): (Fitted, Option<Transform>),
        bolt: Option<Bolt>,
        backend: &mut impl GeometryBackend,
    ) -> Body {
        let found = self.nut_places((&fitted, screw), bolt, backend);
        match found {
            Ok(places) => Body {
                fitted,
                places,
                open: None,
                like: 0,
                turned: false,
            },
            Err(why) => self.round_its_line(fitted, bolt, why, backend),
        }
    }

    fn nut_places(
        &self,
        (fitted, screw): (&Fitted, Option<Transform>),
        bolt: Option<Bolt>,
        backend: &mut impl GeometryBackend,
    ) -> Result<Vec<Place>, String> {
        let bolt = bolt.ok_or("its sizes are not known")?;
        let [r, high] = bolt.nut.ok_or("it is no nut")?;
        let into = self.members.get(fitted.joins[0]).copied().flatten();
        let into = into.ok_or("its part did not build")?;
        let line = self
            .line(fitted)
            .ok_or("its mate frame could not be derived")?;
        let pose = screw.ok_or("its screw could not be placed")?;
        let tip = line.inverse().compose(&pose).trans[2];
        let conn = self.design.connectors.get(fitted.connector);
        let shank = conn.and_then(|c| Shank::of(self.design, c));
        let shank = shank.ok_or("its sizes are not known")?;
        let of = |e: crate::geom::GeometryError| e.message;
        let turned = place(backend, into, &line.inverse()).map_err(of)?;
        let ring = [2.0 * bolt.shank[0], 2.0 * r];
        let lowest = nut_face(backend, turned, [0.0; 2], ring, true).map_err(of)?;
        let lowest = lowest.ok_or("it finds no face under its part")?;
        let within = Footprint {
            inner: ring[0],
            outer: ring[1],
        };
        let up_to = [f64::NEG_INFINITY, tip + shank.length];
        let all = stretches(backend, turned, within, up_to).map_err(of)?;
        let slots = all.windows(2).filter_map(|w| {
            let is_open = w[0].low - w[1].high >= high - SLOT_MM;
            (is_open && w[0].low > lowest + high).then_some(w[0].low)
        });
        let faces: Vec<f64> = std::iter::once(lowest).chain(slots).collect();
        let is_held = |face: &f64| shank.is_a_turn(face - tip);
        let mut held: Vec<f64> = faces.iter().copied().filter(is_held).collect();
        if held.is_empty() {
            held = faces;
        }
        let each = held.into_iter().map(|face| {
            let mut round = |r: f64| cylinder([r, face - high, face], &line, backend);
            let (corners, flats) = (round(r * CORNERS)?, round(r)?);
            Some(Place {
                within: corners,
                surely: Some(flats),
                made_of: vec![(Told::Nut, corners)],
                at: None,
                face: Some(face),
            })
        });
        let each: Option<Vec<Place>> = each.collect();
        each.ok_or_else(|| "it could not be built".into())
    }

    /// The nut of a bolt with a locator as the hexagon that it is, on the `face` that it bears on, turned `count` ways evenly.
    pub(crate) fn turned(
        &self,
        body: &Body,
        face: f64,
        count: usize,
        backend: &mut impl GeometryBackend,
    ) -> Vec<Handle> {
        let conn = self.design.connectors.get(body.fitted.connector);
        let nut = conn.and_then(|c| Bolt::of(self.design, c)?.nut);
        let (Some([r, high]), Some(line)) = (nut, self.line(&body.fitted)) else {
            return Vec::new();
        };
        let one = |k: usize| {
            let first = FRAC_PI_3 * k as f64 / count as f64;
            let corner = |c: usize| {
                let (y, x) = (first + FRAC_PI_3 * c as f64).sin_cos();
                (r * CORNERS * x, r * CORNERS * y)
            };
            let flat = backend.profile(&[0, 1, 2, 3, 4, 5].map(corner)).ok()?;
            let solid = backend.extrude(flat, high).ok()?;
            place(backend, solid, &along(&line, face - high)).ok()
        };
        (0..count).filter_map(one).collect()
    }

    /// The line of a bolt with a locator, `+Z` toward its head.
    fn line(&self, fitted: &Fitted) -> Option<Transform> {
        let conn = self.design.connectors.get(fitted.connector)?;
        let (graph, solved) = self.at;
        world_interface_frame(self.design, graph, solved, conn.a, fitted.joins[0])
    }

    fn boxes(&self, fitted: &Fitted, backend: &mut impl GeometryBackend) -> [Option<BBox>; 2] {
        let solids = fitted.joins.map(|m| self.members.get(m).copied().flatten());
        solids.map(|h| member_box(backend, h?))
    }

    /// How far a bolt may be from its line, and from where to where (mm) along that when its head is somewhere over `low` and at
    /// most on `high`.
    fn extent(bolt: &Bolt, [low, high]: [f64; 2]) -> [f64; 3] {
        let nut = bolt.nut.unwrap_or([0.0; 2]);
        let wide = bolt.head[0].max(bolt.washer[0]).max(nut[0] * CORNERS);
        let down = (bolt.shank[1] - bolt.washer[1]).max(nut[1]);
        [wide, low - down, high + bolt.washer[1] + bolt.head[1]]
    }

    /// Of a piece that has no place on its line: it is somewhere on that.
    fn round_its_line(
        &self,
        fitted: Fitted,
        bolt: Option<Bolt>,
        why: String,
        backend: &mut impl GeometryBackend,
    ) -> Body {
        let boxes = self.boxes(&fitted, backend);
        let line = self.line(&fitted);
        let within = line.zip(bolt).and_then(|(line, bolt)| {
            let extent = Self::extent(&bolt, heights(&line, boxes)?);
            cylinder(extent, &line, backend)
        });
        Self::open(fitted, within, format!("it could not be placed: {why}"))
    }

    fn open(fitted: Fitted, within: Option<Handle>, why: String) -> Body {
        let place = within.map(|within| Place {
            within,
            surely: None,
            made_of: Vec::new(),
            at: None,
            face: None,
        });
        Body {
            fitted,
            places: place.into_iter().collect(),
            open: Some(why),
            like: 0,
            turned: false,
        }
    }

    /// A bolt without a locator: it stands along `+Z` where both its parts are.
    fn somewhere(
        &self,
        fitted: Fitted,
        bolt: Option<Bolt>,
        backend: &mut impl GeometryBackend,
    ) -> Body {
        let boxes = self.boxes(&fitted, backend);
        let within = match (boxes, bolt) {
            ([Some(a), Some(b)], Some(bolt)) => {
                // (On each other: its head is over the lower one.)
                let lowest = a.min[2].min(b.min[2]);
                let on = |upper: &BBox, lower: &BBox| {
                    (upper.min[2] >= lower.max[2] - SLOT_MM).then_some(upper.min[2])
                };
                let low = on(&a, &b).or(on(&b, &a)).unwrap_or(lowest);
                let extent = Self::extent(&bolt, [low, a.max[2].max(b.max[2])]);
                let from = lowest.min(extent[1]) - bolt.nut.map_or(0.0, |n| n[1]);
                let [r, _, to] = extent;
                let min = [0, 1].map(|k| a.min[k].max(b.min[k]) - r);
                let max = [0, 1].map(|k| a.max[k].min(b.max[k]) + r);
                let size = [max[0] - min[0], max[1] - min[1], to - from];
                let is_solid = size.iter().all(|s| s.is_finite() && *s > 0.0);
                is_solid
                    .then(|| {
                        let block = backend.box3(size[0], size[1], size[2]).ok()?;
                        backend.translate(block, min[0], min[1], from).ok()
                    })
                    .flatten()
            }
            _ => None,
        };
        Self::open(fitted, within, "nobody has looked where its hole is".into())
    }

    /// Looks where every bolt without a locator may be.
    pub(crate) fn look(&mut self, backend: &mut impl GeometryBackend) {
        if self.known.is_some() {
            return;
        }
        let (graph, solved) = self.at;
        let mark = backend.arena_mark();
        let found = spots::settle(self.design, graph, solved, &self.members, true, backend);
        let _ = backend.arena_truncate(mark);
        let mut known = Vec::new();
        for (k, body) in self.bodies.iter().enumerate() {
            let own = |b: &&spots::Loose| {
                (b.connector, b.members) == (body.fitted.connector, body.fitted.joins)
            };
            let is_first = body.is_loose() && body.like == k;
            let Some(bolt) = found.bolts.iter().find(own).filter(|_| is_first) else {
                continue;
            };
            let why = bolt.open.clone();
            let why = || why.unwrap_or_else(|| "none is shown to be its own".into());
            let all = bolt.complete && !bolt.rods.is_empty();
            known.push((k, all.then(|| bolt.rods.clone()).ok_or_else(why)));
        }
        self.known = Some(known);
        self.all_fit = found.wrong.is_none();
        self.renew(backend);
    }

    /// Makes of each body on what a printed screw turns all that it takes up in a turn, for those that go along with only the
    /// `shared` turns of it.
    pub(crate) fn turn(
        &mut self,
        standing: &Standing,
        shared: &[usize],
        backend: &mut impl GeometryBackend,
    ) {
        for body in self.bodies.iter_mut().filter(|b| !b.turned) {
            let on = body.fitted.joins;
            let rounds = standing.turns.rounds(on, shared);
            if rounds.is_empty() {
                continue;
            }
            body.turned = true;
            for place in &mut body.places {
                let mut round = |solid| standing.piece(&rounds, solid, backend);
                let both = round(place.within).and_then(|within| {
                    Ok((within, place.surely.map(round).transpose()?.flatten()))
                });
                match both {
                    Ok((within, surely)) => {
                        (place.within, place.surely) = (within.unwrap_or(place.within), surely);
                    }
                    Err(e) => body.open = Some(format!("it could not be turned: {}", e.message)),
                }
            }
        }
    }

    /// Whether anybody has [looked](Self::look).
    pub(crate) fn is_known(&self) -> bool {
        self.known.is_some()
    }

    /// The bolts without a locator, by their first body, that do not all find a place of their own in those that are `free`
    /// (of each first body; of one that is not named all are): one of these bolts is in another one, however they are put in.
    /// None where that is not shown.
    pub(crate) fn crowded_out(&self, free: &BTreeMap<usize, &[bool]>) -> Vec<usize> {
        let (mut of, mut groups) = (Vec::new(), Vec::new());
        for (k, rods) in self.known.iter().flatten().filter(|_| self.all_fit) {
            let Ok(rods) = rods else { continue };
            let is_free = |place: usize| free.get(k).is_none_or(|f| f.get(place) == Some(&true));
            let rods = rods.iter().enumerate().filter(|(place, _)| is_free(*place));
            groups.push(Group {
                count: self.alike(*k).count(),
                rods: rods.map(|(_, rod)| rod.clone()).collect(),
            });
            of.push(*k);
        }
        let mut out = Vec::new();
        // (It tells of some that are in each other's way at a time.)
        while let Seats::TooFew { groups: few, .. } = seats(&groups) {
            if few.is_empty() {
                break;
            }
            for g in few.into_iter().rev() {
                out.push(of.remove(g));
                groups.remove(g);
            }
        }
        out
    }

    /// Builds the solids of what [`Self::look`] found, which it does itself for the arena of that call.
    pub(crate) fn renew(&mut self, backend: &mut impl GeometryBackend) {
        for (k, known) in self.known.iter().flatten() {
            let body = &mut self.bodies[*k];
            let places = known.as_ref().map(|rods| {
                let each = rods.iter().map(|rod| rod_place(rod, backend));
                each.collect::<Option<Vec<Place>>>()
            });
            match places {
                Ok(Some(places)) => {
                    (body.places, body.open, body.turned) = (places, None, false);
                }
                Ok(None) => body.open = Some("it could not be built".into()),
                Err(why) => body.open = Some(why.clone()),
            }
        }
    }
}

/// [`super::placed`], and the nuts of the bolts that have a locator: each as what it has for certain, then as what it is within
/// ([`Placed::is_room`]).
pub(crate) fn placed_with_nuts(
    design: &Design,
    at: (&AssemblyGraph, &SolveResult),
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Placed> {
    let mut all = super::placed(design, at, members, backend);
    if !super::pieces(design, at.0).any(|(.., p)| matches!(p, Piece::Holder(_))) {
        return all;
    }
    let bodies = Room::with(&all, design, at, members, backend).bodies;
    for body in bodies {
        if !matches!(body.fitted.piece, Piece::Holder(_)) {
            continue;
        }
        let as_solid = |solid: Result<Handle, String>, is_room: bool| Placed {
            fitted: body.fitted.clone(),
            pose: None,
            solid,
            is_room,
        };
        if let ([one], None) = (&body.places[..], &body.open) {
            all.extend(one.surely.map(|solid| as_solid(Ok(solid), false)));
        }
        all.extend(body.places.iter().map(|p| as_solid(Ok(p.within), true)));
        if let (true, Some(why)) = (body.places.is_empty(), &body.open) {
            all.push(as_solid(Err(why.clone()), true));
        }
    }
    all
}

/// The cylinder of this radius from there to there (mm) along the `Z` axis of a `frame`.
fn cylinder(
    [r, from, to]: [f64; 3],
    frame: &Transform,
    backend: &mut impl GeometryBackend,
) -> Option<Handle> {
    let solid = backend.cylinder(2.0 * r, to - from).ok()?;
    place(backend, solid, &along(frame, from)).ok()
}

fn rod_place(rod: &Rod, backend: &mut impl GeometryBackend) -> Option<Place> {
    let frame = Transform::translation(rod.at[0], rod.at[1], 0.0);
    let mut made = |wider: f64| -> Option<(Handle, Vec<(Told, Handle)>)> {
        let mut all = Vec::new();
        let told = [Told::Shank, Told::Washer, Told::Head, Told::Nut];
        for (told, [r, from, to]) in told.into_iter().zip(rod.pieces) {
            if to > from {
                let r = if told == Told::Nut { r * wider } else { r };
                all.push((told, cylinder([r, from, to], &frame, backend)?));
            }
        }
        let solids: Vec<Handle> = all.iter().map(|(_, h)| *h).collect();
        Some((backend.compound(&solids).ok()?, all))
    };
    let (within, made_of) = made(CORNERS)?;
    let has_nut = rod.pieces[3][2] > rod.pieces[3][1];
    let surely = if has_nut { made(1.0)?.0 } else { within };
    Some(Place {
        within,
        surely: Some(surely),
        made_of,
        at: Some(rod.at),
        face: None,
    })
}
