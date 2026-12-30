//! What a drag does to the shapes. It moves bodies and builds none, and some would be built in
//! another way where they are now:
//!
//! ```text
//!  a coil spring         goes from seat to seat, and these go with their parts ─► squeezed
//!  every other spring    bends or winds between its two parts ──► pale as soon as they move apart
//!  built from a value    a string laid round the pulleys ───────► pale as soon as the value changes
//! ```
//!
//! Which are built from a value nobody can read off the source, so the design is compiled at some
//! other values and compared ([`Search`]). That takes some seconds beside the first drags. Until then,
//! and where a value does not compile, whatever only stands there may be built from it.

use std::collections::BTreeSet;
use std::sync::{Arc, OnceLock};

use datum_core::assembly::{build_graph, AssemblyGraph};
use datum_core::drag::Drag;
use datum_core::geom::memo::{shape_digests_with_imports, GeomDigest};
use datum_core::history::strip_rigid_transforms;
use datum_core::ir::{Design, ShapeId};
use datum_core::joint::scoped_design;
use datum_core::mounting_pose::Deliverable;
use datum_core::spring::{SpringBindings, SpringMount};
use datum_view_proto::{Moved, Pose, Squeezed, END_MM};

use super::super::build::{compile_for_viewer, Compiled};
use super::super::mounting::{Assembled, Made};
use super::super::protocol::REMARK;
use super::super::ways::Coil;
use crate::sources::Sources;

/// Where in the range of a row the design is compiled: unevenly, so that what repeats itself along
/// the way (a tooth, a turn) is not met in the same place each time.
const SHARES: [f64; 5] = [0.07, 0.29, 0.46, 0.73, 0.97];

/// A row whose value is this near to that of the scene has not changed, mm or rad.
const UNCHANGED: f64 = 1e-6;

/// The shapes of one assembly.
pub(super) struct Shapes {
    /// The node of every member.
    parts: Vec<Option<u32>>,
    springs: Vec<Spring>,
    /// The joint of every row.
    rows: Vec<usize>,
    built: Arc<Construction>,
    /// By row, the members that are built from its value: the ones that may be, and once the
    /// [`Search`] is done those that are.
    may: Vec<BTreeSet<usize>>,
    are: Arc<OnceLock<Vec<BTreeSet<usize>>>>,
}

struct Spring {
    /// A leaf printed onto a part has no body of its own: then it is the part.
    node: u32,
    printed_on: bool,
    /// The members it is between.
    between: [usize; 2],
    coil: Option<Coil>,
}

/// What a drag has made of the bodies beside the members of the assembly.
pub(super) struct Followed {
    /// The springs that go along with a part.
    pub moved: Vec<Moved>,
    pub squeezed: Vec<Squeezed>,
    pub pale: BTreeSet<u32>,
}

impl Shapes {
    pub fn new(
        assembled: &Assembled,
        here: &Deliverable<'_>,
        compiled: &Compiled,
        drag: &Drag,
    ) -> Shapes {
        let parts = assembled.placed.members.clone();
        let built = Construction::on_screen(assembled, here, compiled);
        let may = |parameter: &Option<String>| match parameter {
            Some(_) => built.loose.clone(),
            // Only the value of a parameter reaches anything but the joints.
            None => BTreeSet::new(),
        };
        Shapes {
            springs: springs(assembled, here),
            rows: drag.rows().iter().map(|r| r.joint).collect(),
            may: drag.rows().iter().map(|r| may(&r.parameter)).collect(),
            are: Arc::default(),
            parts,
            built: Arc::new(built),
        }
    }

    /// `(member, node)` of each spring body that takes the pose of a member.
    pub fn carried(&self) -> impl Iterator<Item = (usize, u32)> + '_ {
        let apart = self.springs.iter().filter(|s| !s.printed_on);
        apart.map(|s| (s.between[0], s.node))
    }

    /// What the scene shows when the members stand at `poses`, seen from their places in it, and the
    /// joints at `at`, which are at `home` in it.
    pub fn follow(&self, poses: &[Option<Pose>], home: &[Vec<f64>], at: &[Vec<f64>]) -> Followed {
        let mut out = self.springs_at(poses);
        let by_row = self.are.get().unwrap_or(&self.may);
        for (joint, members) in self.rows.iter().zip(by_row) {
            let value = |of: &[Vec<f64>]| of.get(*joint).and_then(|c| c.first()).copied();
            let away = value(home).zip(value(at));
            if away.is_some_and(|(a, b)| (a - b).abs() > UNCHANGED) {
                out.pale.extend(self.nodes(members));
            }
        }
        out
    }

    /// What is pale in a pose that `compiled` is the build of: that is known without the
    /// [`Search`]. `None`: it cannot be compared.
    pub fn pale_in(&self, poses: &[Option<Pose>], compiled: &Compiled) -> Option<Vec<u32>> {
        let differ = self.built.differ(compiled)?;
        let mut pale = self.springs_at(poses).pale;
        pale.extend(self.nodes(&differ));
        Some(pale.into_iter().collect())
    }

    fn nodes<'a>(&'a self, members: &'a BTreeSet<usize>) -> impl Iterator<Item = u32> + 'a {
        members.iter().filter_map(|m| *self.parts.get(*m)?)
    }

    fn springs_at(&self, poses: &[Option<Pose>]) -> Followed {
        let mut out = Followed {
            moved: Vec::new(),
            squeezed: Vec::new(),
            pale: BTreeSet::new(),
        };
        for spring in &self.springs {
            let [Some(a), Some(b)] = spring.between.map(|m| poses.get(m).copied().flatten()) else {
                continue;
            };
            let node = spring.node;
            if !spring.printed_on && !a.is_still() {
                out.moved.push(Moved { node, pose: a });
            }
            let Some(coil) = &spring.coil else {
                if !a.then(&b.inverse()).is_still() {
                    out.pale.insert(node);
                }
                continue;
            };
            let along = |from: [f64; 3], to: [f64; 3], axis: [f64; 3]| -> f64 {
                (0..3).map(|k| (to[k] - from[k]) * axis[k]).sum()
            };
            let scene = along(coil.seat, coil.end, coil.axis);
            // It starts at its first seat and stays square to that, as the build makes it.
            let now = along(
                a.point(coil.seat),
                b.point(coil.end),
                a.direction(coil.axis),
            );
            let squeezed = Squeezed {
                node,
                seat: coil.seat,
                axis: coil.axis,
                // Nothing keeps its seats from going through each other in a drag.
                length: [scene, now.max(END_MM)],
            };
            if !squeezed.is_still() {
                out.squeezed.push(squeezed);
            }
        }
        out
    }

    /// What finds out which members are built from a value. `None`: no parameter moves anything.
    pub fn search(&self, made: &Made, sources: &Sources, drag: &Drag) -> Option<Search> {
        let varied = |(row, r): (usize, &datum_core::drag::Row)| {
            let parameter = r.parameter.clone()?;
            let shown = |at: f64| drag.shown(r.joint, at);
            let turns = shown(1.0) != shown(0.0) + 1.0;
            Some(Varied {
                row,
                parameter,
                unit: if turns { "deg" } else { "mm" },
                ends: (drag.range(r.joint)).map(|(low, high)| [low, high].map(shown)),
            })
        };
        let rows: Vec<Varied> = drag.rows().iter().enumerate().filter_map(varied).collect();
        (!rows.is_empty()).then(|| Search {
            made: made.clone(),
            sources: sources.clone(),
            built: self.built.clone(),
            count: drag.rows().len(),
            rows,
            are: self.are.clone(),
        })
    }
}

fn springs(assembled: &Assembled, here: &Deliverable<'_>) -> Vec<Spring> {
    let placed = &assembled.placed;
    let bindings = SpringBindings::new(&here.design, &here.graph);
    let sites = here.design.spring_sites.iter().enumerate();
    sites
        .filter_map(|(i, site)| {
            let members = bindings.resolve(site).ok().flatten()?;
            let printed_on = matches!(site.mount, SpringMount::Leaf);
            let own = placed.springs.iter().find(|s| s.site == i);
            let node = match printed_on {
                true => placed.members.get(members.a).copied().flatten()?,
                false => own?.node,
            };
            Some(Spring {
                node,
                printed_on,
                between: [members.a, members.b],
                coil: own.and_then(|s| s.coil),
            })
        })
        .collect()
}

/// How the members of one assembly are built, to be compared with another compile.
struct Construction {
    /// Which `emit` of the source it is.
    emit: Option<usize>,
    names: Vec<String>,
    built: Vec<Option<GeomDigest>>,
    /// The members no joint and no other connector has a part in, and all that only stands for
    /// something else (`reference`): their shape is where they get their place from.
    loose: BTreeSet<usize>,
}

impl Construction {
    fn on_screen(assembled: &Assembled, here: &Deliverable<'_>, compiled: &Compiled) -> Self {
        let mut held = BTreeSet::new();
        for e in &here.graph.edges {
            held.extend([e.a, e.b]);
        }
        let parts = here.graph.parts.iter().enumerate();
        let loose = parts
            .filter(|(m, p)| !held.contains(m) || here.design.is_environment(p.shape))
            .map(|(m, _)| m)
            .collect();
        let shape = Some(ShapeId(assembled.shape));
        let emits = compiled.evaluated().map(|(_, emits)| emits);
        let mut out = Construction {
            emit: emits.and_then(|e| e.iter().position(|s| *s == shape)),
            names: super::super::mounting::names(&here.design, &here.graph),
            built: Vec::new(),
            loose,
        };
        out.built = out.digests(&here.design, &here.graph);
        out
    }

    fn digests(&self, design: &Design, graph: &AssemblyGraph) -> Vec<Option<GeomDigest>> {
        let all = shape_digests_with_imports(design);
        let parts = graph.parts.iter().enumerate();
        parts
            .map(|(m, part)| {
                // Where something is drawn does not matter when connectors put it in its place.
                let shape = match self.loose.contains(&m) {
                    true => part.shape,
                    false => strip_rigid_transforms(design, part.shape),
                };
                all.get(shape.0).copied().flatten()
            })
            .collect()
    }

    /// The members that `compiled` builds in another way. `None`: it cannot be compared.
    fn differ(&self, compiled: &Compiled) -> Option<BTreeSet<usize>> {
        let (design, emits) = compiled.evaluated()?;
        let root = (*emits.get(self.emit?)?)?;
        let design = scoped_design(design, Some(root));
        let graph = build_graph(&design);
        if super::super::mounting::names(&design, &graph) != self.names {
            return None;
        }
        let there = self.digests(&design, &graph);
        let both = self.built.iter().zip(&there).enumerate();
        let differ = both.filter(|(m, pair)| match pair {
            (Some(a), Some(b)) => a != b,
            // Nothing says how it is built.
            _ => self.loose.contains(m),
        });
        Some(differ.map(|(m, _)| m).collect())
    }
}

/// Finds which members of one assembly are built from the values of its rows.
pub(super) struct Search {
    made: Made,
    sources: Sources,
    built: Arc<Construction>,
    /// How many rows the assembly has, and those that a parameter sets.
    count: usize,
    rows: Vec<Varied>,
    are: Arc<OnceLock<Vec<BTreeSet<usize>>>>,
}

struct Varied {
    row: usize,
    parameter: String,
    unit: &'static str,
    ends: Option<[f64; 2]>,
}

impl Search {
    /// Compiles the design [`SHARES`] times, all rows at another value each time. Only if a member
    /// then differs, and there is more than one row, once more for each of them.
    pub fn run(&self) {
        let all: Vec<&Varied> = self.rows.iter().collect();
        let differ = self.differing(&all);
        let mut by_row = vec![BTreeSet::new(); self.count];
        match &all[..] {
            [one] => by_row[one.row] = differ.clone(),
            _ if differ.is_empty() => {}
            _ => {
                for one in &all {
                    by_row[one.row] = self.differing(&[one]);
                }
                // What only changes when two values do belongs to each of them.
                let known: BTreeSet<usize> = by_row.iter().flatten().copied().collect();
                for one in &all {
                    by_row[one.row].extend(differ.difference(&known));
                }
            }
        }
        for one in &all {
            let names = by_row[one.row]
                .iter()
                .filter_map(|m| self.built.names.get(*m));
            let names: Vec<&str> = names.map(String::as_str).collect();
            eprintln!("{REMARK}built from {}: {}", one.parameter, names.join(", "));
        }
        // Nobody else sets it.
        let _ = self.are.set(by_row);
    }

    fn differing(&self, rows: &[&Varied]) -> BTreeSet<usize> {
        let found: Vec<Option<BTreeSet<usize>>> = std::thread::scope(|scope| {
            let compiles: Vec<_> = (0..SHARES.len())
                .map(|i| scope.spawn(move || self.at(i, rows)))
                .collect();
            // One that broke down says nothing, like one that does not compile.
            let joined = compiles.into_iter().map(|c| c.join().ok().flatten());
            joined.collect()
        });
        let silent = found.iter().filter(|f| f.is_none()).count();
        if silent > 0 {
            eprintln!(
                "{REMARK}{silent} of {} other values cannot be compared, so what only stands there counts \
                 as built from them",
                SHARES.len()
            );
        }
        let unknown = || self.built.loose.clone();
        found
            .into_iter()
            .flat_map(|differ| differ.unwrap_or_else(unknown))
            .collect()
    }

    fn at(&self, i: usize, rows: &[&Varied]) -> Option<BTreeSet<usize>> {
        let mut args = self.made.args.clone();
        for (k, row) in rows.iter().enumerate() {
            let [low, high] = row.ends?;
            let value = low + SHARES[(i + 2 * k) % SHARES.len()] * (high - low);
            super::set(
                &mut args.sets,
                &row.parameter,
                &format!("{value}{}", row.unit),
            );
        }
        let compiled = compile_for_viewer(&self.made.design, &args);
        let read = compiled.sources(&self.made.design, args.wrapper.as_deref());
        (read.same_as(&self.sources)).then(|| self.built.differ(&compiled))?
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use datum_view_proto::{BBox, RowOf, Stand};

    use super::super::super::build::BuildArgs;
    use super::super::tests::{built_of, row_to, settled, Left};
    use super::*;

    /// A plunger over a coil. Beside it a string as long as the plunger is high, and a table that is
    /// always the same; nothing holds either. On the plunger a tag that is drawn where it will be.
    const PRESS: &str = r#"
struct Seat { d: Length }
fn dot(x: Length, z: Length) -> Solid { return move(cylinder(1mm, 1mm, datum_z()), x, 0mm, z); }
fn press(at: Length) -> Part {
    let floor = move(box(36mm, 24mm, 4mm), -12mm, -12mm, 0mm);
    let pin = move(cylinder(13mm, 42mm, datum_z()), 0mm, 0mm, 4mm);
    let key = move(box(4mm, 4mm, 43mm), 16mm, -2mm, 3mm);
    let base = fuse(floor, pin, key); base.name = "base";
    let bore = cylinder(13.6mm, 4mm, datum_z());
    let ear = move(box(11mm, 8mm, 4mm), 11mm, -4mm, 0mm);
    let slot = move(box(4.4mm, 4.4mm, 6mm), 15.8mm, -2.2mm, -1mm);
    let plunger = cut(cut(fuse(cylinder(24mm, 4mm, datum_z()), ear), bore), slot); plunger.name = "plunger";
    rail(provide(base.guide, Seat { d: 13mm }, pin), provide(plunger.guide, Seat { d: 13.6mm }, bore), 28mm, 32mm, at);
    let tag = move(box(3mm, 3mm, 3mm), 11mm, -1.5mm, at); tag.name = "tag";
    glue(provide(plunger.tag, Seat { d: 1mm }, dot(12.5mm, 4mm)), provide(tag.foot, Seat { d: 1mm }, dot(12.5mm, at)));
    let a = provide(base.spring, Seat { d: 18mm }, pin);
    let b = provide(plunger.spring, Seat { d: 18mm }, bore);
    spring(a, b, COIL, spring_rod(provide(base.rod, Seat { d: 13mm }, pin), PLAYmm));
    let string = reference(move(cylinder(2mm, at, datum_z()), 40mm, 0mm, 0mm)); string.name = "string";
    let table = reference(move(box(80mm, 80mm, 2mm), -40mm, -40mm, -3mm)); table.name = "table";
    return assembly(base, plunger, tag, string, table);
}
fn main() { process fdm; emit press(32mm); }
"#;

    fn named(left: &Left, nodes: &[u32]) -> Vec<String> {
        let name = |n: &u32| left.scene.nodes[*n as usize].name.clone();
        nodes.iter().map(name).collect()
    }

    fn spring(left: &Left) -> (u32, BBox) {
        let mut nodes = (0u32..).zip(&left.scene.nodes);
        let (node, n) = nodes.find(|(_, n)| n.kind == "spring").unwrap();
        (node, n.bbox.unwrap())
    }

    /// The height of the box around `node` when everything stands like `stand`: both ends.
    fn ends(stand: &Stand, node: u32, scene: BBox) -> [f64; 2] {
        let squeezed = stand.squeezed.iter().find(|s| s.node == node);
        let pose = stand.moved.iter().find(|m| m.node == node);
        [scene.min, scene.max].map(|p| {
            let p = squeezed.map_or(p, |s| s.point(p));
            pose.map_or(p, |m| m.pose.point(p))[2]
        })
    }

    #[test]
    fn a_coil_glides_with_the_part_its_first_seat_is_on() {
        // The base, which holds the first seat, slides on a sled.
        let sled = r#"let sled = move(box(8mm, 8mm, 4mm), 60mm, 0mm, 0mm); sled.name = "sled";
    slide(provide(sled.guide, Seat { d: 6mm }, dot(64mm, 4mm)), provide(base.shoe, Seat { d: 6.6mm }, dot(64mm, 4mm)), -5mm, 5mm, 0mm);
    return assembly(sled, base,"#;
        let source = PRESS
            .replace("return assembly(base,", sled)
            .replace(
                "COIL",
                "compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh)",
            )
            .replace("PLAY", "0.7");
        let press = built_of(&source, BuildArgs::default());
        let motion = press.motion().unwrap();
        let glide = &motion.movable.machines[0].glide;
        let link = |node| glide.iter().find(|l| l.node == node).unwrap();
        let ((coil, _), base) = (spring(&press), link(press.node("base")));
        assert_eq!(base.parent, press.node("sled"));
        assert_eq!(
            (link(coil).parent, link(coil).origin),
            (base.parent, base.origin)
        );
    }

    // Value: protects=in every pose of a drag a coil, of wire or printed, has the length and the ends
    // that a build at that value gives it, what is built from the value is pale and nothing else is;
    // fails_when=the seats of the finished geometry are not the ones used, the squeezing starts at
    // the wrong end, a part that is only drawn elsewhere counts as changed, or the search does not
    // reach the answers.
    #[test]
    fn a_coil_is_as_long_as_the_build_makes_it_and_what_the_value_builds_is_pale() {
        let wire = (
            "compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh)",
            "0.7",
        );
        let printed = (
            "printed_coil(16.3mm, 2.4mm, 1.2mm, 32.5mm, 6, pla, (0, 0, 1))",
            "0.6",
        );
        for (coil, play) in [wire, printed] {
            let source = PRESS.replace("COIL", coil).replace("PLAY", play);
            let before = built_of(&source, BuildArgs::default());
            let motion = before.motion().unwrap();
            let RowOf::Parameter { name } = &motion.movable.machines[0].rows[0].of else {
                panic!("a parameter sets it");
            };
            let home = motion.movable.machines[0].home.clone();
            let half = row_to(&motion, 0, 0, 30.0, &home);
            // Nobody has compared anything yet: both that only stand there may be built from it.
            assert_eq!(named(&before, &half.pale), ["string", "table"]);
            // Letting go compiles that very value.
            let (_, _, stands) = settled(&motion, 0, &home, &half.at);
            assert_eq!(named(&before, &stands.pale), ["string"]);

            motion.searches().iter().for_each(Search::run);
            let (node, scene) = spring(&before);
            for at in [30.0, 28.0] {
                let stand = row_to(&motion, 0, 0, at, &home);
                assert_eq!(named(&before, &stand.pale), ["string"], "{at}");
                let sets = vec![format!("{name}={at}mm")];
                let build = built_of(
                    &source,
                    BuildArgs {
                        sets,
                        ..BuildArgs::default()
                    },
                );
                let exact = spring(&build).1;
                let shown = ends(&stand, node, scene);
                let off = [shown[0] - exact.min[2], shown[1] - exact.max[2]];
                assert!(off.iter().all(|d| d.abs() < 1e-3), "{at}: {off:?}");
                let length = stand.squeezed[0].length;
                assert!((length[1] - at).abs() < 1e-3, "{length:?}");
            }
            let back = row_to(&motion, 0, 0, 32.0, &half.at);
            assert_eq!((back.pale.len(), back.squeezed.len()), (0, 0));
        }
    }

    // Value: protects=a spring that bends or winds is pale as soon as its two parts move against each
    // other, and one that is printed onto a part makes that whole part pale; fails_when=a kind of
    // spring is taken for a coil, or the leaf is looked for among the bodies.
    #[test]
    fn a_spring_that_is_no_coil_is_pale_once_its_parts_move_apart() {
        let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        for (design, to, pale) in [
            ("printed_leaf_stem", 30.0, "base"),
            ("printed_living_hinge", 15.0, "living-hinge-web-1"),
            ("torsion_spring", 20.0, "spring-1"),
        ] {
            let source = std::fs::read_to_string(examples.join(format!("{design}.datum")));
            let before = built_of(&source.unwrap(), BuildArgs::default());
            let motion = before.motion().unwrap();
            motion.searches().iter().for_each(Search::run);
            let machine = &motion.movable.machines[0];
            let away = row_to(&motion, 0, 0, to, &machine.home);
            assert_eq!(away.squeezed, [], "{design}");
            assert_eq!(named(&before, &away.pale), [pale], "{design}");
            let back = row_to(&motion, 0, 0, machine.rows[0].value, &away.at);
            assert_eq!(back.pale, [0; 0], "{design}");
        }
    }
}
