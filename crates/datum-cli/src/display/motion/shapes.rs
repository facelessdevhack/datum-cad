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
            eprintln!("built from {}: {}", one.parameter, names.join(", "));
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
