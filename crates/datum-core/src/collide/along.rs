//! A mesh seen along the `z` axis of some frame.

use super::{Aabb, MeshInstance, V};
use crate::assembly::Transform;

/// How much nearer than the triangle found a box must be to be looked into.
const NEARER: f64 = 0.95;

impl MeshInstance {
    /// The corners of the mesh at its pose, carried on by `to`.
    pub(crate) fn corners(&self, to: &Transform) -> impl Iterator<Item = V> + '_ {
        let at = to.compose(&self.pose);
        self.mesh.verts.iter().map(move |p| at.apply(*p))
    }

    /// Every triangle of the mesh as three numbers of its [`Self::corners`].
    pub(crate) fn faces(&self) -> &[[u32; 3]] {
        &self.mesh.tris
    }

    /// The triangles that reach into the heights `lo..=hi` of the frame `to` maps the world to, by
    /// number, in that frame: all of them, and some beside them.
    pub(crate) fn between(&self, to: &Transform, (lo, hi): (f64, f64)) -> Vec<(u32, [V; 3])> {
        let at = to.compose(&self.pose);
        let meets = |b: &Aabb| {
            let b = b.moved(&at);
            b.min[2] <= hi && lo <= b.max[2]
        };
        let bvh = &self.mesh.bvh;
        let mut out = Vec::new();
        let mut open = vec![0u32];
        while let Some(k) = open.pop() {
            let Some(node) = bvh.nodes.get(k as usize).filter(|n| meets(&n.bb)) else {
                continue;
            };
            if node.count == 0 {
                open.extend([node.start, node.start + 1]);
                continue;
            }
            let leaf = node.start as usize..(node.start + node.count) as usize;
            for &t in &bvh.idx[leaf] {
                out.push((t, self.mesh.tri(t).map(|p| at.apply(p))));
            }
        }
        out
    }

    /// How far (mm) at least the mesh is from the `z` axis of the frame `to` maps the world to, where
    /// `from_axis` is how far a triangle is: at most 5 % less than it is.
    pub(crate) fn from_axis(&self, to: &Transform, from_axis: impl Fn(&[V; 3]) -> f64) -> f64 {
        let at = to.compose(&self.pose);
        let bvh = &self.mesh.bvh;
        let far = |k: u32| {
            let b = bvh.nodes[k as usize].bb.moved(&at);
            let off = |i: usize| b.min[i].max(-b.max[i]).max(0.0);
            off(0).hypot(off(1))
        };
        let mut best = f64::INFINITY;
        let mut open: Vec<(f64, u32)> = Vec::new();
        if !bvh.nodes.is_empty() {
            open.push((far(0), 0));
        }
        while let Some((least, k)) = open.pop() {
            if least >= NEARER * best {
                continue;
            }
            let node = &bvh.nodes[k as usize];
            if node.count == 0 {
                let mut both = [node.start, node.start + 1].map(|k| (far(k), k));
                // (The nearer one is looked into first.)
                both.sort_by(|a, b| b.0.total_cmp(&a.0));
                open.extend(both);
                continue;
            }
            let leaf = node.start as usize..(node.start + node.count) as usize;
            for &t in &bvh.idx[leaf] {
                best = best.min(from_axis(&self.mesh.tri(t).map(|p| at.apply(p))));
            }
        }
        NEARER * best
    }
}
