//! The bodies of the search as they are for each other where printed screws turn some of them ([`crate::mechanism::turning`]):
//! the tables of the search have each as it is for those that share no turn with it; here is what it is for the others.

use super::{member_box, LocatedGeom};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::mechanism::turning::{On, Standing};
use std::collections::BTreeMap;

type Boxed = (Handle, Option<BBox>);

#[derive(Clone, Default)]
pub(super) struct Together {
    /// Of each body, which of the `kinds` it is: those of one kind go along with the same turns.
    kind: Vec<usize>,
    kinds: Vec<On>,
    /// Which of the `scopes` two kinds share.
    shared: Vec<Vec<usize>>,
    /// Sets of turns, the empty one first.
    scopes: Vec<Vec<usize>>,
    /// By a body and one of the scopes, where it is another one there than in the tables.
    of: BTreeMap<(usize, usize), Boxed>,
}

impl Together {
    /// For bodies fixed to these: the members, then the hardware. `members`: their solids in the tables.
    pub(super) fn of(
        standing: &Standing,
        fixed_to: &[On],
        members: &[Handle],
        backend: &mut impl GeometryBackend,
    ) -> Together {
        let mut own = Together::default();
        if standing.is_trivial() {
            return own;
        }
        let turns = &standing.turns;
        own.scopes.push(Vec::new());
        for &on in fixed_to {
            let is_it = |known: &On| turns.shared(*known, *known) == turns.shared(on, on);
            let kind = own.kinds.iter().position(is_it).unwrap_or_else(|| {
                own.kinds.push(on);
                own.kinds.len() - 1
            });
            own.kind.push(kind);
        }
        for a in &own.kinds {
            let mut row = Vec::new();
            for b in &own.kinds {
                let both = turns.shared(*a, *b);
                let known = own.scopes.iter().position(|s| *s == both);
                row.push(known.unwrap_or_else(|| {
                    own.scopes.push(both);
                    own.scopes.len() - 1
                }));
            }
            own.shared.push(row);
        }
        for (m, &placed) in members.iter().enumerate() {
            for s in own.scopes_of(m) {
                let body = standing.within(m, &own.scopes[s], Some(placed));
                if let Some(body) = body.filter(|body| *body != placed) {
                    own.of.insert((m, s), (body, member_box(backend, body)));
                }
            }
        }
        own
    }

    /// What body `x` can share with another one, but for nothing.
    fn scopes_of(&self, x: usize) -> Vec<usize> {
        let mut all = self.shared[self.kind[x]].clone();
        all.sort_unstable();
        all.dedup();
        all.retain(|s| *s > 0);
        all
    }

    /// Takes in body `x`, a piece of hardware that is `solid` as it is drawn. The body and the box of it for the tables. `Err`:
    /// that could not be built.
    pub(super) fn take(
        &mut self,
        standing: &Standing,
        (x, on): (usize, On),
        solid: (Handle, BBox),
        backend: &mut impl GeometryBackend,
    ) -> Result<(Handle, BBox), String> {
        if self.kinds.is_empty() || standing.turns.rounds(on, &[]).is_empty() {
            return Ok(solid);
        }
        let mut within = |shared: &[usize]| {
            let rounds = standing.turns.rounds(on, shared);
            if rounds.is_empty() {
                return Ok(solid);
            }
            let body = standing.piece(&rounds, solid.0, backend);
            let body = body.map(|body| body.unwrap_or(solid.0));
            let body = body.and_then(|body| Ok((body, backend.measure_bbox(body)?)));
            body.map_err(|e| {
                let why = e.message;
                format!("what a bolt takes up on a printed screw is not known: {why}")
            })
        };
        for s in self.scopes_of(x) {
            let (body, bounds) = within(&self.scopes[s])?;
            self.of.insert((x, s), (body, super::trusted_box(&bounds)));
        }
        within(&[])
    }

    pub(super) fn all(&self) -> impl Iterator<Item = ((usize, usize), Handle)> + '_ {
        self.of.iter().map(|(own, body)| (*own, body.0))
    }

    /// This one of [`Self::all`] is `moved` by `t`.
    pub(super) fn moved(&mut self, own: (usize, usize), moved: Handle, t: [f64; 3]) {
        if let Some((body, bounds)) = self.of.get_mut(&own) {
            *body = moved;
            for b in bounds.iter_mut() {
                (0..3).for_each(|k| (b.min[k], b.max[k]) = (b.min[k] + t[k], b.max[k] + t[k]));
            }
        }
    }
}

impl LocatedGeom<'_> {
    /// Body `x` as it is for body `y`, with its box.
    pub(super) fn body(&self, x: usize, y: usize) -> Boxed {
        let Together {
            kind, shared, of, ..
        } = &self.together;
        let known = kind.get(x).zip(kind.get(y));
        let own = known.and_then(|(a, b)| of.get(&(x, shared[*a][*b])));
        own.copied().unwrap_or((self.handles[x], self.sboxes[x]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph_for, Transform};
    use crate::collide::{CollisionMesh, MeshInstance};
    use crate::geom::{ArenaMark, GeometryResult, StubBackend};
    use crate::mechanism::check_view;
    use std::path::Path;

    /// A backend for which every body is one and the same block to look at; it counts what it is asked.
    #[derive(Default)]
    struct Counting {
        inner: StubBackend,
        meshes: usize,
        boxes: usize,
    }

    impl GeometryBackend for Counting {
        fn coarse_mesh(&mut self, _: Handle) -> Option<MeshInstance> {
            self.meshes += 1;
            let corner = |k: usize| [0, 1, 2].map(|i| 4.0 * ((k >> i) & 1) as f64 + 3.0);
            let faces = [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ];
            let halves = faces
                .iter()
                .flat_map(|[a, b, c, d]| [[*a, *b, *c], [*a, *c, *d]]);
            let corners: Vec<[f64; 3]> = (0..8).map(corner).collect();
            let mesh = CollisionMesh::new(&corners, &halves.collect::<Vec<_>>(), 0.0)?;
            Some(MeshInstance {
                mesh: mesh.into(),
                pose: Transform::IDENTITY,
            })
        }
        fn measure_bbox(&mut self, _: Handle) -> GeometryResult<BBox> {
            self.boxes += 1;
            Ok(BBox {
                min: [3.0; 3],
                max: [7.0; 3],
            })
        }
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
            self.inner.box3(x, y, z)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, x, y, z)
        }
        fn rotate(&mut self, h: Handle, _: f64, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, 0.0, 0.0, 0.0)
        }
        fn locate(
            &mut self,
            h: Handle,
            _: [f64; 3],
            _: f64,
            [x, y, z]: [f64; 3],
        ) -> GeometryResult<Handle> {
            self.inner.translate(h, x, y, z)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, x, y, z)
        }
        fn write_step(&mut self, h: Handle, path: &Path) -> GeometryResult<()> {
            self.inner.write_step(h, path)
        }
        fn write_stl(&mut self, h: Handle, path: &Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, path, d)
        }
        fn arena_mark(&self) -> ArenaMark {
            self.inner.arena_mark()
        }
    }

    // Value: protects=the bodies of the parts on a knob, of a screw in it and of a bolt on that are made and measured once for each
    // set of turns, however many others there are; fails_when=that is done for each pair; why_new=100 parts on one knob had 9900
    // boxes measured, and a bolt was turned once for each of them; seam=GeometryBackend::{coarse_mesh, measure_bbox}; no_claim=times
    #[test]
    fn the_work_grows_with_the_bodies_and_not_with_their_pairs() {
        for n in [10usize, 100] {
            let at = |k: usize| format!("move(box(4mm, 4mm, 3mm), {k}mm, 30mm, 8mm)");
            let tags = (0..n).map(|k| {
                let (tag, at) = (at(8 * k), 8 * k + 1);
                format!(
                    "    let t{k} = {tag};
    let g{k} = move(cylinder(1mm, 1mm, z), {at}mm, 31mm, 8mm);
    glue(provide(knob.g{k}, Pin {{ d: 1mm }}, g{k}), provide(t{k}.g{k}, Pin {{ d: 1mm }}, g{k}));\n"
                )
            });
            let names = (0..n).map(|k| format!("t{k}")).collect::<Vec<_>>();
            let source = format!(
                "struct Pin {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let hole = rotate(printed_thread_hole(10mm, 2mm, 9mm), 1, 0, 0, 180deg);
    let base = cut(move(box(90mm, 90mm, 12mm), -45mm, -45mm, -12mm), hole);
    let thread = rotate(printed_thread(10mm, 2mm, 8mm), 1, 0, 0, 180deg);
    let small = move(rotate(printed_thread_hole(6mm, 1.5mm, 6mm), 1, 0, 0, 180deg), 12mm, 0mm, 8mm);
    let knob = cut(fuse(cylinder(40mm, 8mm, z), thread), small);
    let own = move(rotate(printed_thread(6mm, 1.5mm, 5mm), 1, 0, 0, 180deg), 12mm, 0mm, 8mm);
    let grub = fuse(move(cylinder(20mm, 6mm, z), 12mm, 0mm, 8mm), own);
    let cap = cut(move(cylinder(20mm, 2mm, z), 12mm, 0mm, 14mm), move(cylinder(3.4mm, 9mm, z), 18mm, 0mm, 10mm));
    screw(hole, thread);
    screw(small, own);
    let s = move(cylinder(3mm, 1mm, z), 18mm, 0mm, 14mm);
    bolt(provide(grub.s, Pin {{ d: 3mm }}, s), provide(cap.s, Pin {{ d: 3mm }}, s), cap_screw(M3, 6));
{}    emit assembly(base, knob, grub, cap, {});
}}\n",
                tags.collect::<String>(),
                names.join(", ")
            );
            let result = crate::pipeline::compile(&source);
            assert!(result.accepted(), "{:?}", result.diagnostics);
            let root = result
                .emits
                .iter()
                .find_map(|e| e.shape)
                .expect("a machine");
            let design = check_view(&result.design.expect("a design").scoped_to(root));
            let graph = build_graph_for(&design, root);
            let backend = &mut Counting::default();
            let lowered = crate::geom::lower_with_placements_with_warnings(&design, backend);
            let lowered = lowered.expect("it builds");
            // (A tag once; the cap about its own axis, then about that of the knob. The small screw is traced, and turned once.)
            assert_eq!(backend.meshes, n + 3);
            let mut fixed_to: Vec<On> = (0..n + 4).map(|m| [m; 2]).collect();
            fixed_to.push([2, 3]);
            let solids = crate::fitted::solids(&graph, &lowered.placements);
            let solids: Vec<Handle> = solids.into_iter().flatten().collect();
            backend.boxes = 0;
            backend.meshes = 0;
            let mut together = Together::of(&lowered.standing, &fixed_to, &solids, backend);
            let bolt = backend.cylinder(5.5, 9.0).expect("a bolt");
            let bounds = backend.measure_bbox(bolt).expect("a box");
            let taken = together.take(
                &lowered.standing,
                (n + 4, fixed_to[n + 4]),
                (bolt, bounds),
                backend,
            );
            taken.expect("it turns");
            // The parts on the knob for each other; the small screw and its cap for those, and for each other; the bolt beside that,
            // whose box is asked as it is drawn, too.
            assert_eq!(together.of.len(), (n + 1) + 2 * 2 + 2);
            assert_eq!([backend.boxes, backend.meshes], [(n + 1) + 2 * 2 + 3, 3]);
        }
    }
}
