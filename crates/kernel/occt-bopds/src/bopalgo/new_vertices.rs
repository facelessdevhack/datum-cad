// Written for datum on 2026-12-27, not a port. Distributed with the port, under the same licence: see NOTICE.
//! The interferences that have made a new vertex, by the shapes they are between.
//!
//! For every pair of faces OCCT goes through all interferences of the operation and asks which of them are between shapes of
//! the two. That takes the square of the number of faces: minutes for two meshes of some thousand triangles that lie in
//! nearly the same place. Here only those of the shapes of the two faces are looked at. The answer is the same, in the same
//! order.

use std::collections::HashMap;

use occt_topo::nc_map::IntSet;

use crate::bopds::{InterfBase, DS};

/// An interference with a new vertex.
#[derive(Clone, Copy, Debug)]
pub(crate) struct NewVertex {
    /// Its number, first those of two vertices, then of a vertex and an edge, of two edges, of a vertex and a face, and of an
    /// edge and a face.
    pub(crate) at: usize,
    /// The vertex as it was made; it may have become another one.
    pub(crate) vertex: i32,
    /// The other of its two shapes.
    other: i32,
}

/// Those of one data structure. It holds as long as no interference is added there.
pub(crate) struct NewVertices {
    /// By one shape of each: the one that has fewer of them.
    by_shape: HashMap<i32, Vec<NewVertex>>,
    /// The number of the first one of an edge and a face.
    first_ef: usize,
}

impl NewVertices {
    pub(crate) fn of(ds: &DS) -> Self {
        let bases = || {
            let first = ds.interf_vv().iter().map(|x| &x.base).chain(ds.interf_ve().iter().map(|x| &x.base));
            let then = first.chain(ds.interf_ee().iter().map(|x| &x.base)).chain(ds.interf_vf().iter().map(|x| &x.base));
            then.chain(ds.interf_ef().iter().map(|x| &x.base)).enumerate().filter(|(_, base)| base.has_index_new())
        };
        let mut uses: HashMap<i32, usize> = HashMap::new();
        for (_, base) in bases() {
            occt_parallel::tick();
            *uses.entry(base.index1()).or_default() += 1;
            *uses.entry(base.index2()).or_default() += 1;
        }
        let mut by_shape: HashMap<i32, Vec<NewVertex>> = HashMap::new();
        for (at, base) in bases() {
            occt_parallel::tick();
            let (one, other) = fewer_first(base, &uses);
            by_shape.entry(one).or_default().push(NewVertex { at, vertex: base.index_new(), other });
        }
        let first_ef = ds.interf_vv().len() + ds.interf_ve().len() + ds.interf_ee().len() + ds.interf_vf().len();
        NewVertices { by_shape, first_ef }
    }

    /// Those between two of the `shapes`, in the order of their numbers.
    pub(crate) fn between(&self, shapes: &IntSet) -> Vec<NewVertex> {
        let mut found: Vec<NewVertex> = Vec::new();
        for shape in shapes {
            let of_one = self.by_shape.get(shape).map_or(&[][..], Vec::as_slice);
            occt_parallel::ticks(1 + of_one.len() / 4);
            found.extend(of_one.iter().filter(|one| shapes.contains(&one.other)));
        }
        found.sort_unstable_by_key(|one| one.at);
        found
    }

    /// The number of `one` among those of an edge and a face, if it is one of them.
    pub(crate) fn edge_with_face(&self, one: &NewVertex) -> Option<usize> {
        one.at.checked_sub(self.first_ef)
    }
}

/// The two shapes of an interference, first the one with fewer `uses`.
fn fewer_first(base: &InterfBase, uses: &HashMap<i32, usize>) -> (i32, i32) {
    let (a, b) = base.indices();
    if uses.get(&b) < uses.get(&a) {
        (b, a)
    } else {
        (a, b)
    }
}
