//! Where a `rack_drive` is in an assembly: the parts that have the teeth, the joint that moves the pinion along the rack
//! and the pivot that the pinion turns on. Each assembly is asked by itself, so a machine may be built twice.
//!
//! The CARRIER is the body (parts fixed to one another) that the pinion's pivot stands on. A `rail_along`, `rail` or
//! `slide` lies between it and the body of the rack, either of them may be the one that is named first. Along a bent
//! path only a `rail_along` on the rack's own path will do; past a straight rack every joint goes that is parallel to it.

use super::{line_angle, PathRailSpec, RackDrive, ON_PATH_MM, ON_RACK_MM};
use crate::assembly::{world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult, Transform};
use crate::ir::{ConnectorKind, Design, MechKind, MotionRef};
use crate::joint_table::Motion;
use crate::seating::Seated;
use crate::span::Span;

/// How far (mm) the axes of two guides have to be apart for them to keep a carriage from turning.
const GUIDES_APART_MM: f64 = 1.0;
/// How far (rad) a path without a bend may turn over its whole length.
const STRAIGHT_RAD: f64 = 1e-9;

/// A `rack_drive` of which an assembly has the rack or the pinion.
#[derive(Clone, Debug, PartialEq)]
pub struct RackSeat {
    /// Index into [`Design::rack_drives`].
    pub drive: usize,
    /// The members with the teeth of the rack and of the pinion, each with the frame that these were drawn in on it.
    pub on: [Option<Seated>; 2],
    pub ties: Result<RackTies, NoTies>,
}

/// The joints that a `rack_drive` couples in an assembly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RackTies {
    /// The mechanism joint that moves the pinion along the rack.
    pub rail: usize,
    rail_component: usize,
    /// The mechanism joint of the pinion's pivot, and its connector.
    pub pivot: usize,
    pub connector: usize,
    /// Whether the pinion is on the SECOND side of its pivot: it then turns by `+θ` about the pivot's axis, else by `−θ`.
    pub pinion_is_hub: bool,
    /// Whether the rack is on the FIRST side of the rail.
    pub rack_is_guide: bool,
    /// The pinion touches the rack at the arc length `home + way · u` of the rack's path where the rail stands at `u`.
    pub home: f64,
    /// `±1`.
    pub way: f64,
    /// Whether the rail is a `rail_along` on the rack's own path: `u = 0` is then its home.
    pub on_path: bool,
}

impl RackTies {
    pub(crate) fn travel(&self) -> MotionRef {
        MotionRef {
            joint: self.rail,
            component: self.rail_component,
        }
    }
}

/// Why an assembly does not couple a `rack_drive`.
#[derive(Clone, Debug, PartialEq)]
pub enum NoTies {
    /// It has only the rack or only the pinion. `joint`: with a joint that the drive would need.
    Absent { joint: bool },
    /// It has both, but not what moves them: another assembly may ([`crate::mechanism::split_drive_diagnostics`]).
    Untied(String),
    /// It has not what the call names, and what is made from the same rack and gear is driven by another call: the parts
    /// that this one means may be in another assembly.
    Taken(String),
    /// What it has is wrong. The second one: where, when it is not the call.
    Wrong(String, Option<Span>),
}

impl RackSeat {
    pub fn tied(&self) -> Option<&RackTies> {
        self.ties.as_ref().ok()
    }
}

/// The coupled ones of `graph`, each with its drive.
pub(crate) fn tied(graph: &AssemblyGraph) -> impl Iterator<Item = (usize, &RackTies)> {
    (graph.racks.iter()).filter_map(|s| Some((s.drive, s.tied()?)))
}

/// Whether a rack turns the pivot `joint` in `graph`.
pub(crate) fn is_rolled(graph: &AssemblyGraph, joint: usize) -> bool {
    tied(graph).any(|(_, t)| t.pivot == joint)
}

/// One of the joints that may lie between the rack and the carrier.
struct Candidate {
    motion: MotionRef,
    kind: MechKind,
    carrier: usize,
    rack_is_guide: bool,
    /// How far (mm) it leads the pinion off the rack's line. `None`: along a bend that is not the rack's.
    off: Option<f64>,
    on_path: Option<f64>,
    way: f64,
    /// Whether the solver places parts by it; one that closes a loop has no coordinate there.
    leads: bool,
}

/// A pivot that the pinion turns on.
struct Axle<'g> {
    edge: &'g AssemblyEdge,
    joint: usize,
    pinion_is_hub: bool,
    carrier: usize,
}

struct Scene<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    /// As drawn: every coordinate is 0.
    drawn: SolveResult,
    cluster: Vec<usize>,
    leads: Vec<bool>,
}

/// The [`RackSeat`] of every `rack_drive` of which `graph` has the rack or the pinion.
pub(crate) fn rack_seats(design: &Design, graph: &AssemblyGraph) -> Vec<RackSeat> {
    if design.rack_drives.is_empty() {
        return Vec::new();
    }
    let (drawn, parent) =
        crate::assembly::walk_with(design, graph, &crate::mechanism::drawn(design));
    let mut leads = vec![false; graph.edges.len()];
    for edge in parent.into_iter().flatten() {
        leads[edge] = true;
    }
    let scene = Scene {
        design,
        graph,
        drawn,
        cluster: crate::retention::rigid_clusters(design, graph),
        leads,
    };
    // What a drive names counts before what is only made from the same rack or gear: two stages from the same blanks have
    // each their own parts, and each its own drive.
    let mut found: Vec<(bool, usize, [Option<Seated>; 2])> = Vec::new();
    for (drive, d) in design.rack_drives.iter().enumerate() {
        let seat = |of, shape| crate::seating::seat_of(design, graph, of, shape);
        let named = [seat(d.rack_on, d.rack), seat(d.gear_on, d.gear)];
        let by_name = named.iter().all(Option::is_some);
        let [rack, gear] = named;
        // (What the source names need not be a part itself: a gear that a part was made with.)
        let on = [
            rack.or_else(|| seat(d.rack, d.rack)),
            gear.or_else(|| seat(d.gear, d.gear)),
        ];
        if on.iter().any(Option::is_some) {
            found.push((!by_name, drive, on));
        }
    }
    found.sort_by_key(|f| (f.0, f.1));
    let mut seats: Vec<RackSeat> = Vec::new();
    for (guessed, drive, on) in found {
        let mut ties = scene.ties(&design.rack_drives[drive], &on);
        if let Ok(new) = &ties {
            let duplicate = |s: &RackSeat| {
                let other = &design.rack_drives[s.drive];
                let own = &design.rack_drives[drive];
                s.tied()
                    .is_some_and(|t| t.pivot == new.pivot && t.rail == new.rail)
                    && other.rack == own.rack
                    && other.gear == own.gear
            };
            if seats.iter().any(duplicate) {
                let why = "this pinion is already driven by another `rack_drive`".to_string();
                ties = Err(match guessed {
                    true => NoTies::Taken(why),
                    false => NoTies::Wrong(why, None),
                });
            }
        }
        seats.push(RackSeat { drive, on, ties });
    }
    seats.sort_by_key(|s| s.drive);
    seats
}

impl Scene<'_> {
    fn kind(&self, e: &AssemblyEdge) -> Option<ConnectorKind> {
        Some(self.design.connectors.get(e.connector)?.kind)
    }

    /// The frames of the two sides of an edge in the world.
    fn frames(&self, e: &AssemblyEdge) -> Option<[Transform; 2]> {
        let c = self.design.connectors.get(e.connector)?;
        let at = |i, m| world_interface_frame(self.design, self.graph, &self.drawn, i, m);
        Some([at(c.a, e.a)?, at(c.b, e.b)?])
    }

    fn placed(&self, on: &Option<Seated>) -> Option<Transform> {
        let (member, frame) = on.as_ref()?;
        Some((self.drawn.placement(*member)?).compose(frame.as_ref().ok()?))
    }

    fn ties(&self, d: &RackDrive, on: &[Option<Seated>; 2]) -> Result<RackTies, NoTies> {
        let wrong = |why: String| NoTies::Wrong(why, None);
        let rails = |rack: usize| self.rails(d, self.placed(&on[0]), rack);
        let (rack, pinion) = match on {
            [Some((_, Err(why))), Some(_)] | [Some(_), Some((_, Err(why)))] => {
                return Err(wrong(why.clone()))
            }
            [Some(rack), Some(pinion)] => (rack.0, pinion.0),
            [Some(rack), None] => {
                let joint = rails(rack.0)
                    .iter()
                    .any(|r| r.off.is_some_and(|o| o <= ON_RACK_MM));
                return Err(NoTies::Absent { joint });
            }
            [None, pinion] => {
                let joint =
                    (pinion.iter()).any(|p| !self.pivots(p.0, self.placed(pinion)).is_empty());
                return Err(NoTies::Absent { joint });
            }
        };
        let pivots = self.pivots(pinion, self.placed(&on[1]));
        if pivots.is_empty() {
            return Err(NoTies::Untied(
                "the pinion turns on no `pivot`: give it one, `pivot(axle, hub)`, on the part that travels along the rack \
                 or that the rack travels past"
                    .into(),
            ));
        }
        let mut rails = rails(rack);
        rails.retain(|r| pivots.iter().any(|p| p.carrier == r.carrier));
        // Of several guides the one that goes along the rack, that parts are placed by, that is on its path.
        let rank = |r: &Candidate| {
            let along = r.off.is_some_and(|off| off <= ON_RACK_MM);
            (!along, !r.leads, r.on_path.is_none())
        };
        rails.sort_by_key(rank);
        let Some(rail) = rails.into_iter().next() else {
            return Err(NoTies::Untied(
                "nothing moves the pinion along this rack: between the part of the rack and the one with the pinion's \
                 `pivot` there has to be a `rail_along` along the path that the rack was laid on, or, for a straight rack, a \
                 `rail` parallel to it"
                    .into(),
            ));
        };
        let form = rail.kind.form();
        match rail.off {
            None => {
                return Err(wrong(format!(
                    "the rack is not laid along the path that the `{form}` travels: on a bend the rack and the `rail_along` \
                     need the same path, and the rack has to stand in the track where it was laid (it is moved \
                     differently from the track)"
                )))
            }
            Some(off) if off > ON_RACK_MM => {
                return Err(wrong(format!(
                    "the `{form}` does not go along the rack: over its way the pinion goes {off:.4}mm off the rack's pitch \
                     line (at most {ON_RACK_MM}mm) — make the two parallel"
                )))
            }
            Some(_) => {}
        }
        if rail.kind.table().spin
            && !self.is_kept_from_turning(rail.motion.joint, rack, rail.carrier)
        {
            return Err(wrong(
                "the `slide` lets the rack turn about its round guide out of the pinion's teeth: use a `rail` (a square bar, \
                 a groove, a dovetail), or a second `slide` or `rail` between the same parts beside it"
                    .into(),
            ));
        }
        let axle = (pivots.iter())
            .find(|p| p.carrier == rail.carrier)
            .ok_or(NoTies::Absent { joint: true })?;
        let home = match rail.on_path {
            Some(home) => Some(home),
            None => (self.placed(&on[0]).zip(self.placed(&on[1])))
                .and_then(|(rack, gear)| d.nearest(&rack, gear.trans)),
        };
        Ok(RackTies {
            rail: rail.motion.joint,
            rail_component: rail.motion.component,
            pivot: axle.joint,
            connector: axle.edge.connector,
            pinion_is_hub: axle.pinion_is_hub,
            rack_is_guide: rail.rack_is_guide,
            home: home.ok_or_else(|| wrong("the rack or the pinion is not placed".into()))?,
            way: rail.way,
            on_path: rail.on_path.is_some(),
        })
    }

    /// The pivots that the body of member `pinion` turns on; where there are several, those on the axis of its gear, which
    /// stands at `gear`.
    fn pivots(&self, pinion: usize, gear: Option<Transform>) -> Vec<Axle<'_>> {
        let own = self.cluster[pinion];
        let mut found: Vec<_> = (self.graph.edges.iter())
            .filter_map(|e| {
                let kind = self.kind(e)?;
                let joint = kind.mech_joint().filter(|_| kind.table().axial_turn())?;
                let (a, b) = (self.cluster[e.a], self.cluster[e.b]);
                (a != b && (a == own || b == own)).then_some(Axle {
                    edge: e,
                    joint,
                    pinion_is_hub: b == own,
                    carrier: if b == own { a } else { b },
                })
            })
            .collect();
        if found.len() > 1 {
            let on_axis = |e: &AssemblyEdge| {
                let axis = self.frames(e).map(|f| f[0]);
                axis.zip(gear).is_some_and(|(axis, gear)| {
                    let own = axis.inverse().compose(&gear);
                    own.trans[0].hypot(own.trans[1]) <= ON_RACK_MM
                        && line_angle(own.z_axis(), [0.0, 0.0, 1.0]) <= super::ON_PATH_RAD
                })
            };
            found.retain(|f| on_axis(f.edge));
        }
        found
    }

    /// The joints on which something travels past the body of member `rack`.
    fn rails(&self, d: &RackDrive, placed: Option<Transform>, rack: usize) -> Vec<Candidate> {
        let own = self.cluster[rack];
        let candidate = |(k, e): (usize, &AssemblyEdge)| {
            let joint = self.kind(e)?.mech_joint()?;
            let spec = self.design.mech_joints.get(joint)?;
            if !spec.kind.table().axial_travel() {
                return None;
            }
            let path = match spec.kind.path() {
                Some(rail) => Some(self.design.path_rails.get(rail)?),
                None => None,
            };
            let (a, b) = (self.cluster[e.a], self.cluster[e.b]);
            if a == b || (a != own && b != own) {
                return None;
            }
            let rack_is_guide = a == own;
            let (axis, placed) = (self.frames(e)?[0].z_axis(), placed?);
            let on_path = path
                .filter(|p| rack_is_guide && self.lies_on(d, &placed, p, e.a))
                .map(|p| p.home);
            let rack_way = placed.compose(&d.frames.frame(d.rack_s0)?).z_axis();
            let straight = d.frames.straight() && path.is_none_or(|p| p.frames.straight());
            let ahead = (0..3).map(|k| axis[k] * rack_way[k]).sum::<f64>().signum();
            let motion = spec.kind.motion(joint, Motion::Along(2))?;
            let range = spec.coordinate(motion.component).range;
            let length = range
                .map_or(0.0, |(lo, hi)| hi - lo)
                .max(d.rack_s1 - d.rack_s0);
            Some(Candidate {
                motion,
                kind: spec.kind,
                carrier: if rack_is_guide { b } else { a },
                rack_is_guide,
                off: match on_path {
                    Some(_) => Some(0.0),
                    None => straight.then(|| line_angle(axis, rack_way) * length),
                },
                on_path,
                way: match (on_path, rack_is_guide) {
                    (Some(_), _) => 1.0,
                    (None, true) => ahead,
                    (None, false) => -ahead,
                },
                leads: self.leads[k],
            })
        };
        let edges = self.graph.edges.iter().enumerate();
        edges.filter_map(candidate).collect()
    }

    /// Whether the rack, whose drawn frame stands at `placed`, lies along the path of `rail` as that stands in `track`.
    fn lies_on(
        &self,
        d: &RackDrive,
        placed: &Transform,
        rail: &PathRailSpec,
        track: usize,
    ) -> bool {
        let paths = &self.design.paths;
        if rail.path != d.path && paths.get(rail.path.0) != paths.get(d.path.0) {
            return false;
        }
        let part = self.graph.parts.get(track).map(|p| p.shape);
        let on =
            part.and_then(|p| crate::assembly::path_transform(self.design, p, rail.track).ok());
        let at = self.drawn.placement(track).zip(on);
        at.is_some_and(|(at, on)| {
            let off = at.compose(&on).inverse().compose(placed);
            let turned = off.axis_angle().map_or(f64::INFINITY, |a| a.1.abs());
            off.distance_from_origin() <= 1e-3 * ON_PATH_MM && turned <= STRAIGHT_RAD
        })
    }

    /// Whether another guide between the bodies of `rack` and `carrier` keeps them from turning about the `slide`.
    fn is_kept_from_turning(&self, slide: usize, rack: usize, carrier: usize) -> bool {
        let rack = self.cluster[rack];
        let guides: Vec<(&AssemblyEdge, usize, MechKind)> = (self.graph.edges.iter())
            .filter(|e| {
                let ends = [self.cluster[e.a], self.cluster[e.b]];
                ends == [rack, carrier] || ends == [carrier, rack]
            })
            .filter_map(|e| {
                let joint = self.kind(e)?.mech_joint()?;
                Some((e, joint, self.design.mech_joints.get(joint)?.kind))
            })
            .collect();
        let axis = |j: usize| {
            guides
                .iter()
                .find(|g| g.1 == j)
                .and_then(|g| self.frames(g.0))
        };
        let Some([own, _]) = axis(slide) else {
            return false;
        };
        guides.iter().any(|&(_, joint, kind)| {
            let table = kind.table();
            table.axial_travel()
                && (!table.spin
                    || axis(joint).is_some_and(|[other, _]| {
                        let off = own.inverse().compose(&other).trans;
                        off[0].hypot(off[1]) >= GUIDES_APART_MM
                    }))
        })
    }
}

impl RackDrive {
    /// The arc length of the (straight) path at which a pinion with its centre at `centre` touches the rack that was drawn
    /// in `placed`.
    pub(crate) fn nearest(&self, placed: &Transform, centre: [f64; 3]) -> Option<f64> {
        let start = placed.compose(&self.frames.frame(0.0)?);
        let along = start.z_axis();
        let s: f64 = (0..3)
            .map(|k| (centre[k] - start.trans[k]) * along[k])
            .sum();
        Some(s - self.pitch_z)
    }
}

impl super::RailFrames {
    /// Whether the path goes straight on without a bend or a twist.
    pub fn straight(&self) -> bool {
        let turning = self.0.turning(0.0, self.0.length());
        !self.0.is_closed() && turning.is_some_and(|t| t <= STRAIGHT_RAD)
    }
}
