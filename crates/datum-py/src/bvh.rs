//! Deterministic median-split AABB triangle BVH in body-local coordinates (mm).
//!
//! Used by `raycast(mode="mesh")` for fast parallel Möller–Trumbore ray traversal and by
//! `raycast(mode="exact", with_origins=False)` for O(log T) nearest-triangle `(face_index,
//! normal)` lookup without invoking OCCT `closest_points`.

use datum_core::geom::display::DisplayMesh;

/// Maximum triangles stored directly in a BVH leaf node.
const LEAF_MAX_TRIS: usize = 4;

/// A single triangle intersection returned by [`MeshBvh::ray_nearest`] or [`MeshBvh::ray_all`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct BvhTriHit {
    /// Distance along the unit ray (mm).
    pub t: f64,
    /// Index into [`DisplayMesh::tris`] and [`DisplayMesh::tri_face`].
    pub tri_idx: usize,
    /// Barycentric weight for vertex `p1` (with `p0` having weight `1 - u - v`).
    pub u: f64,
    /// Barycentric weight for vertex `p2`.
    pub v: f64,
}

/// A 64-byte cache-line-aligned BVH node in body-local coordinates (mm).
#[derive(Clone, Copy, Debug)]
struct BvhNode {
    bmin: [f64; 3],
    bmax: [f64; 3],
    /// For leaves (`count > 0`): starting offset into `MeshBvh::tri_indices`.
    /// For internal nodes (`count == 0`): index of left child in `MeshBvh::nodes`.
    left_or_first: u32,
    /// For internal nodes (`count == 0`): index of right child in `MeshBvh::nodes`.
    right: u32,
    /// Number of triangles if leaf (`> 0`), or `0` for an internal node.
    count: u32,
}

/// Flat median-split AABB triangle BVH built in a body's local frame (mm).
#[derive(Clone, Debug)]
pub(crate) struct MeshBvh {
    nodes: Vec<BvhNode>,
    tri_indices: Vec<u32>,
}

impl MeshBvh {
    /// Build a deterministic median-split AABB BVH over `mesh`'s triangles (local mm).
    pub(crate) fn build(mesh: &DisplayMesh) -> Self {
        let n_tris = mesh.tris.len();
        if n_tris == 0 || mesh.positions.is_empty() {
            return Self {
                nodes: Vec::new(),
                tri_indices: Vec::new(),
            };
        }

        let n_pos = mesh.positions.len();
        let mut tri_indices = Vec::with_capacity(n_tris);
        let mut tri_bmin = Vec::with_capacity(n_tris);
        let mut tri_bmax = Vec::with_capacity(n_tris);
        let mut tri_centroid = Vec::with_capacity(n_tris);

        for (i, &[i0, i1, i2]) in mesh.tris.iter().enumerate() {
            let (u0, u1, u2) = (i0 as usize, i1 as usize, i2 as usize);
            if u0 >= n_pos || u1 >= n_pos || u2 >= n_pos {
                // Keep parallel arrays indexed by `tri_idx` aligned even if a malformed
                // mesh had an out-of-range vertex index, while omitting it from the BVH.
                tri_bmin.push([0.0; 3]);
                tri_bmax.push([0.0; 3]);
                tri_centroid.push([0.0; 3]);
                continue;
            }
            let p0 = to_f64_3(mesh.positions[u0]);
            let p1 = to_f64_3(mesh.positions[u1]);
            let p2 = to_f64_3(mesh.positions[u2]);

            let bmin = [
                p0[0].min(p1[0]).min(p2[0]),
                p0[1].min(p1[1]).min(p2[1]),
                p0[2].min(p1[2]).min(p2[2]),
            ];
            let bmax = [
                p0[0].max(p1[0]).max(p2[0]),
                p0[1].max(p1[1]).max(p2[1]),
                p0[2].max(p1[2]).max(p2[2]),
            ];
            let centroid = [
                (p0[0] + p1[0] + p2[0]) * (1.0 / 3.0),
                (p0[1] + p1[1] + p2[1]) * (1.0 / 3.0),
                (p0[2] + p1[2] + p2[2]) * (1.0 / 3.0),
            ];
            tri_bmin.push(bmin);
            tri_bmax.push(bmax);
            tri_centroid.push(centroid);
            if let Ok(idx) = u32::try_from(i) {
                tri_indices.push(idx);
            }
        }

        if tri_indices.is_empty() {
            return Self {
                nodes: Vec::new(),
                tri_indices: Vec::new(),
            };
        }

        let mut nodes = Vec::with_capacity((tri_indices.len() / 2).max(1) * 2);
        let len = tri_indices.len();
        build_node(
            &mut nodes,
            &mut tri_indices,
            0,
            len,
            &tri_bmin,
            &tri_bmax,
            &tri_centroid,
        );

        Self { nodes, tri_indices }
    }

    /// Nearest triangle hit along a body-local unit ray `(local_o, local_d)` within
    /// `0 <= t <= max_t` (mm), using near-child-first traversal and dynamic `best_t` pruning.
    pub(crate) fn ray_nearest(
        &self,
        mesh: &DisplayMesh,
        local_o: [f64; 3],
        local_d: [f64; 3],
        max_t: f64,
    ) -> Option<BvhTriHit> {
        let root = self.nodes.first()?;
        let inv_d = inv_dir(local_d);
        let root_t = ray_aabb_t_enter(local_o, inv_d, root.bmin, root.bmax, max_t)?;

        let mut best_t = max_t;
        let mut best: Option<BvhTriHit> = None;

        // Fixed stack handles balanced median-split trees up to 2^64 leaves; overflow
        // falls back to a small Vec so traversal never panics even on degenerate inputs.
        let mut stack = [(0u32, 0.0f64); 64];
        let mut sp = 1usize;
        stack[0] = (0, root_t);
        let mut spill: Vec<(u32, f64)> = Vec::new();

        while let Some((node_idx, t_enter)) = pop_pair(&mut stack, &mut sp, &mut spill) {
            if t_enter > best_t {
                continue;
            }
            let Some(&node) = self.nodes.get(node_idx as usize) else {
                continue;
            };
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for &ti_u32 in &self.tri_indices[start..end] {
                    let ti = ti_u32 as usize;
                    let Some(&[i0, i1, i2]) = mesh.tris.get(ti) else {
                        continue;
                    };
                    let p0 = to_f64_3(mesh.positions[i0 as usize]);
                    let p1 = to_f64_3(mesh.positions[i1 as usize]);
                    let p2 = to_f64_3(mesh.positions[i2 as usize]);
                    if let Some((t, u, v)) = ray_tri_mt(local_o, local_d, p0, p1, p2, best_t) {
                        let is_better = match best {
                            None => true,
                            Some(prev) => t < prev.t || (t == prev.t && ti < prev.tri_idx),
                        };
                        if is_better {
                            best_t = t;
                            best = Some(BvhTriHit {
                                t,
                                tri_idx: ti,
                                u,
                                v,
                            });
                        }
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                let t_left = self
                    .nodes
                    .get(left_idx as usize)
                    .and_then(|c| ray_aabb_t_enter(local_o, inv_d, c.bmin, c.bmax, best_t));
                let t_right = self
                    .nodes
                    .get(right_idx as usize)
                    .and_then(|c| ray_aabb_t_enter(local_o, inv_d, c.bmin, c.bmax, best_t));
                match (t_left, t_right) {
                    (Some(tl), Some(tr)) => {
                        if tl <= tr {
                            push_pair(&mut stack, &mut sp, &mut spill, (right_idx, tr));
                            push_pair(&mut stack, &mut sp, &mut spill, (left_idx, tl));
                        } else {
                            push_pair(&mut stack, &mut sp, &mut spill, (left_idx, tl));
                            push_pair(&mut stack, &mut sp, &mut spill, (right_idx, tr));
                        }
                    }
                    (Some(tl), None) => {
                        push_pair(&mut stack, &mut sp, &mut spill, (left_idx, tl));
                    }
                    (None, Some(tr)) => {
                        push_pair(&mut stack, &mut sp, &mut spill, (right_idx, tr));
                    }
                    (None, None) => {}
                }
            }
        }

        best
    }

    /// Collect all triangle hits along a body-local unit ray `(local_o, local_d)` within
    /// `0 <= t <= max_t` (mm) into `out`.
    pub(crate) fn ray_all(
        &self,
        mesh: &DisplayMesh,
        local_o: [f64; 3],
        local_d: [f64; 3],
        max_t: f64,
        out: &mut Vec<BvhTriHit>,
    ) {
        let Some(root) = self.nodes.first() else {
            return;
        };
        let inv_d = inv_dir(local_d);
        if ray_aabb_t_enter(local_o, inv_d, root.bmin, root.bmax, max_t).is_none() {
            return;
        }

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        let mut spill: Vec<u32> = Vec::new();

        while let Some(node_idx) = pop_idx(&mut stack, &mut sp, &mut spill) {
            let Some(&node) = self.nodes.get(node_idx as usize) else {
                continue;
            };
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for &ti_u32 in &self.tri_indices[start..end] {
                    let ti = ti_u32 as usize;
                    let Some(&[i0, i1, i2]) = mesh.tris.get(ti) else {
                        continue;
                    };
                    let p0 = to_f64_3(mesh.positions[i0 as usize]);
                    let p1 = to_f64_3(mesh.positions[i1 as usize]);
                    let p2 = to_f64_3(mesh.positions[i2 as usize]);
                    if let Some((t, u, v)) = ray_tri_mt(local_o, local_d, p0, p1, p2, max_t) {
                        out.push(BvhTriHit {
                            t,
                            tri_idx: ti,
                            u,
                            v,
                        });
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                if let Some(c) = self.nodes.get(right_idx as usize) {
                    if ray_aabb_t_enter(local_o, inv_d, c.bmin, c.bmax, max_t).is_some() {
                        push_idx(&mut stack, &mut sp, &mut spill, right_idx);
                    }
                }
                if let Some(c) = self.nodes.get(left_idx as usize) {
                    if ray_aabb_t_enter(local_o, inv_d, c.bmin, c.bmax, max_t).is_some() {
                        push_idx(&mut stack, &mut sp, &mut spill, left_idx);
                    }
                }
            }
        }
    }

    /// Find the closest triangle on `mesh` to body-local point `local_pt` (mm), returning
    /// `(tri_idx, u, v)` (barycentric weights for `p1`, `p2`).
    pub(crate) fn nearest_triangle(
        &self,
        mesh: &DisplayMesh,
        local_pt: [f64; 3],
    ) -> Option<(usize, f64, f64)> {
        let root = self.nodes.first()?;
        let root_d2 = point_aabb_dist_sq(local_pt, root.bmin, root.bmax);

        let mut best_d2 = f64::INFINITY;
        let mut best: Option<(usize, f64, f64)> = None;

        let mut stack = [(0u32, 0.0f64); 64];
        let mut sp = 1usize;
        stack[0] = (0, root_d2);
        let mut spill: Vec<(u32, f64)> = Vec::new();

        while let Some((node_idx, box_d2)) = pop_pair(&mut stack, &mut sp, &mut spill) {
            if box_d2 > best_d2 {
                continue;
            }
            let Some(&node) = self.nodes.get(node_idx as usize) else {
                continue;
            };
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for &ti_u32 in &self.tri_indices[start..end] {
                    let ti = ti_u32 as usize;
                    let Some(&[i0, i1, i2]) = mesh.tris.get(ti) else {
                        continue;
                    };
                    let p0 = to_f64_3(mesh.positions[i0 as usize]);
                    let p1 = to_f64_3(mesh.positions[i1 as usize]);
                    let p2 = to_f64_3(mesh.positions[i2 as usize]);
                    let (d2, u, v) = point_tri_dist_sq(local_pt, p0, p1, p2);
                    let is_better = match best {
                        None => true,
                        Some((prev_ti, _, _)) => d2 < best_d2 || (d2 == best_d2 && ti < prev_ti),
                    };
                    if is_better {
                        best_d2 = d2;
                        best = Some((ti, u, v));
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                let dl = self
                    .nodes
                    .get(left_idx as usize)
                    .map(|c| point_aabb_dist_sq(local_pt, c.bmin, c.bmax))
                    .unwrap_or(f64::INFINITY);
                let dr = self
                    .nodes
                    .get(right_idx as usize)
                    .map(|c| point_aabb_dist_sq(local_pt, c.bmin, c.bmax))
                    .unwrap_or(f64::INFINITY);
                if dl <= dr {
                    if dr <= best_d2 {
                        push_pair(&mut stack, &mut sp, &mut spill, (right_idx, dr));
                    }
                    if dl <= best_d2 {
                        push_pair(&mut stack, &mut sp, &mut spill, (left_idx, dl));
                    }
                } else {
                    if dl <= best_d2 {
                        push_pair(&mut stack, &mut sp, &mut spill, (left_idx, dl));
                    }
                    if dr <= best_d2 {
                        push_pair(&mut stack, &mut sp, &mut spill, (right_idx, dr));
                    }
                }
            }
        }

        best
    }
}

// ---------------------------------------------------------------------------
// BVH construction & low-level intersection primitives
// ---------------------------------------------------------------------------

fn build_node(
    nodes: &mut Vec<BvhNode>,
    tri_indices: &mut [u32],
    start: usize,
    end: usize,
    tri_bmin: &[[f64; 3]],
    tri_bmax: &[[f64; 3]],
    tri_centroid: &[[f64; 3]],
) -> u32 {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut cmin = [f64::INFINITY; 3];
    let mut cmax = [f64::NEG_INFINITY; 3];

    for &ti_u32 in &tri_indices[start..end] {
        let ti = ti_u32 as usize;
        let lo = tri_bmin[ti];
        let hi = tri_bmax[ti];
        let c = tri_centroid[ti];
        for k in 0..3 {
            bmin[k] = bmin[k].min(lo[k]);
            bmax[k] = bmax[k].max(hi[k]);
            cmin[k] = cmin[k].min(c[k]);
            cmax[k] = cmax[k].max(c[k]);
        }
    }

    let count = end - start;
    if count <= LEAF_MAX_TRIS {
        let idx = nodes.len() as u32;
        nodes.push(BvhNode {
            bmin,
            bmax,
            left_or_first: start as u32,
            right: 0,
            count: count as u32,
        });
        return idx;
    }

    let ex = cmax[0] - cmin[0];
    let ey = cmax[1] - cmin[1];
    let ez = cmax[2] - cmin[2];
    let axis = if ey > ex && ey >= ez {
        1
    } else if ez > ex && ez > ey {
        2
    } else {
        0
    };

    let mid = start + count / 2;
    let slice = &mut tri_indices[start..end];
    if (cmax[axis] - cmin[axis]) > 1e-12 {
        let rel_mid = mid - start;
        slice.select_nth_unstable_by(rel_mid, |&a, &b| {
            tri_centroid[a as usize][axis]
                .total_cmp(&tri_centroid[b as usize][axis])
                .then_with(|| a.cmp(&b))
        });
    } else {
        slice.sort_unstable();
    }

    let node_idx = nodes.len() as u32;
    nodes.push(BvhNode {
        bmin,
        bmax,
        left_or_first: 0,
        right: 0,
        count: 0,
    });

    let left = build_node(
        nodes,
        tri_indices,
        start,
        mid,
        tri_bmin,
        tri_bmax,
        tri_centroid,
    );
    let right = build_node(
        nodes,
        tri_indices,
        mid,
        end,
        tri_bmin,
        tri_bmax,
        tri_centroid,
    );

    nodes[node_idx as usize].left_or_first = left;
    nodes[node_idx as usize].right = right;
    node_idx
}

#[inline]
fn to_f64_3(v: [f32; 3]) -> [f64; 3] {
    [v[0] as f64, v[1] as f64, v[2] as f64]
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Precompute component-wise reciprocal of a ray direction, mapping near-zero components
/// to `f64::INFINITY` so [`ray_aabb_t_enter`] never produces `0.0 * inf = NaN`.
#[inline]
pub(crate) fn inv_dir(d: [f64; 3]) -> [f64; 3] {
    [
        if d[0].abs() < 1e-15 {
            f64::INFINITY
        } else {
            1.0 / d[0]
        },
        if d[1].abs() < 1e-15 {
            f64::INFINITY
        } else {
            1.0 / d[1]
        },
        if d[2].abs() < 1e-15 {
            f64::INFINITY
        } else {
            1.0 / d[2]
        },
    ]
}

/// Slab test returning the ray entry distance `t_enter >= 0.0` into `[bmin, bmax]` when
/// the ray intersects the box within `[0, max_t]`.
#[inline]
pub(crate) fn ray_aabb_t_enter(
    o: [f64; 3],
    inv_d: [f64; 3],
    bmin: [f64; 3],
    bmax: [f64; 3],
    max_t: f64,
) -> Option<f64> {
    const EPS: f64 = 1e-5;
    let mut tmin = 0.0_f64;
    let mut tmax = max_t;
    for k in 0..3 {
        let lo = bmin[k] - EPS;
        let hi = bmax[k] + EPS;
        if inv_d[k].is_finite() {
            let t1 = (lo - o[k]) * inv_d[k];
            let t2 = (hi - o[k]) * inv_d[k];
            let (near, far) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
            tmin = tmin.max(near);
            tmax = tmax.min(far);
            if tmin > tmax {
                return None;
            }
        } else if o[k] < lo || o[k] > hi {
            return None;
        }
    }
    if tmax >= 0.0 {
        Some(tmin)
    } else {
        None
    }
}

/// Double-sided Möller–Trumbore ray-triangle intersection returning `(t, u, v)` within
/// `0 <= t <= max_t`. A tiny barycentric pad prevents rays along shared triangle edges
/// from slipping through cracks.
#[inline]
fn ray_tri_mt(
    o: [f64; 3],
    d: [f64; 3],
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    max_t: f64,
) -> Option<(f64, f64, f64)> {
    const DET_EPS: f64 = 1e-12;
    const BARY_EPS: f64 = 1e-7;

    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let h = cross3(d, e2);
    let a = dot3(e1, h);
    if a.abs() < DET_EPS {
        return None;
    }
    let f = 1.0 / a;
    let s = [o[0] - p0[0], o[1] - p0[1], o[2] - p0[2]];
    let u = f * dot3(s, h);
    if !(-BARY_EPS..=1.0 + BARY_EPS).contains(&u) {
        return None;
    }
    let q = cross3(s, e1);
    let v = f * dot3(d, q);
    if v < -BARY_EPS || u + v > 1.0 + BARY_EPS {
        return None;
    }
    let t = f * dot3(e2, q);
    if t.is_finite() && t >= -1e-9 && t <= max_t {
        Some((t.max(0.0), u.clamp(0.0, 1.0), v.clamp(0.0, 1.0)))
    } else {
        None
    }
}

/// Squared Euclidean distance from point `p` to AABB `[bmin, bmax]`.
#[inline]
fn point_aabb_dist_sq(p: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> f64 {
    let mut d2 = 0.0;
    for k in 0..3 {
        let g = if p[k] < bmin[k] {
            bmin[k] - p[k]
        } else if p[k] > bmax[k] {
            p[k] - bmax[k]
        } else {
            0.0
        };
        d2 += g * g;
    }
    d2
}

/// Exact squared distance from point `p` to triangle `(a, b, c)`, returning `(dist_sq, u, v)`
/// where the closest point is `(1 - u - v) * a + u * b + v * c` (Ericson Voronoi regions).
#[inline]
fn point_tri_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> (f64, f64, f64) {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];

    let d1 = dot3(ab, ap);
    let d2 = dot3(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (dist_sq(p, a), 0.0, 0.0);
    }

    let bp = [p[0] - b[0], p[1] - b[1], p[2] - b[2]];
    let d3 = dot3(ab, bp);
    let d4 = dot3(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (dist_sq(p, b), 1.0, 0.0);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let u = d1 / (d1 - d3);
        let q = [a[0] + u * ab[0], a[1] + u * ab[1], a[2] + u * ab[2]];
        return (dist_sq(p, q), u, 0.0);
    }

    let cp = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
    let d5 = dot3(ab, cp);
    let d6 = dot3(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (dist_sq(p, c), 0.0, 1.0);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let v = d2 / (d2 - d6);
        let q = [a[0] + v * ac[0], a[1] + v * ac[1], a[2] + v * ac[2]];
        return (dist_sq(p, q), 0.0, v);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let q = [
            b[0] + w * (c[0] - b[0]),
            b[1] + w * (c[1] - b[1]),
            b[2] + w * (c[2] - b[2]),
        ];
        return (dist_sq(p, q), 1.0 - w, w);
    }

    let denom = 1.0 / (va + vb + vc);
    let u = vb * denom;
    let v = vc * denom;
    let q = [
        a[0] + u * ab[0] + v * ac[0],
        a[1] + u * ab[1] + v * ac[1],
        a[2] + u * ab[2] + v * ac[2],
    ];
    (dist_sq(p, q), u, v)
}

#[inline]
fn dist_sq(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

#[inline]
fn push_pair(
    stack: &mut [(u32, f64); 64],
    sp: &mut usize,
    spill: &mut Vec<(u32, f64)>,
    val: (u32, f64),
) {
    if *sp < stack.len() {
        stack[*sp] = val;
        *sp += 1;
    } else {
        spill.push(val);
    }
}

#[inline]
fn pop_pair(
    stack: &mut [(u32, f64); 64],
    sp: &mut usize,
    spill: &mut Vec<(u32, f64)>,
) -> Option<(u32, f64)> {
    if let Some(v) = spill.pop() {
        return Some(v);
    }
    if *sp > 0 {
        *sp -= 1;
        Some(stack[*sp])
    } else {
        None
    }
}

#[inline]
fn push_idx(stack: &mut [u32; 64], sp: &mut usize, spill: &mut Vec<u32>, val: u32) {
    if *sp < stack.len() {
        stack[*sp] = val;
        *sp += 1;
    } else {
        spill.push(val);
    }
}

#[inline]
fn pop_idx(stack: &mut [u32; 64], sp: &mut usize, spill: &mut Vec<u32>) -> Option<u32> {
    if let Some(v) = spill.pop() {
        return Some(v);
    }
    if *sp > 0 {
        *sp -= 1;
        Some(stack[*sp])
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_cube_mesh() -> DisplayMesh {
        // 8 corners of [0, 10]^3, 12 triangles (2 per face), face IDs 0..6.
        let positions = vec![
            [0.0, 0.0, 0.0],    // 0
            [10.0, 0.0, 0.0],   // 1
            [10.0, 10.0, 0.0],  // 2
            [0.0, 10.0, 0.0],   // 3
            [0.0, 0.0, 10.0],   // 4
            [10.0, 0.0, 10.0],  // 5
            [10.0, 10.0, 10.0], // 6
            [0.0, 10.0, 10.0],  // 7
        ];
        let tris = vec![
            [0, 2, 1],
            [0, 3, 2], // -Z (face 0)
            [4, 5, 6],
            [4, 6, 7], // +Z (face 1)
            [0, 1, 5],
            [0, 5, 4], // -Y (face 2)
            [3, 6, 2],
            [3, 7, 6], // +Y (face 3)
            [0, 4, 7],
            [0, 7, 3], // -X (face 4)
            [1, 2, 6],
            [1, 6, 5], // +X (face 5)
        ];
        let tri_face = vec![0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5];
        DisplayMesh {
            positions,
            normals: vec![[0.0, 0.0, 1.0]; 8],
            tris,
            tri_face,
            faces: Vec::new(),
            edges: Vec::new(),
        }
    }

    #[test]
    fn bvh_ray_nearest_all_and_shared_edge() {
        let mesh = unit_cube_mesh();
        let bvh = MeshBvh::build(&mesh);

        // Straight down through center (5, 5, 20) — right on the shared diagonal of +Z and -Z!
        let near = bvh
            .ray_nearest(&mesh, [5.0, 5.0, 20.0], [0.0, 0.0, -1.0], f64::INFINITY)
            .expect("should hit shared diagonal");
        assert!((near.t - 10.0).abs() < 1e-9);
        assert_eq!(mesh.tri_face[near.tri_idx], 1);

        let mut all = Vec::new();
        bvh.ray_all(
            &mesh,
            [5.0, 5.0, 20.0],
            [0.0, 0.0, -1.0],
            f64::INFINITY,
            &mut all,
        );
        assert!(all
            .iter()
            .any(|h| (h.t - 10.0).abs() < 1e-9 && mesh.tri_face[h.tri_idx] == 1));
        assert!(all
            .iter()
            .any(|h| (h.t - 20.0).abs() < 1e-9 && mesh.tri_face[h.tri_idx] == 0));

        // Miss
        assert!(bvh
            .ray_nearest(&mesh, [15.0, 5.0, 20.0], [0.0, 0.0, -1.0], f64::INFINITY)
            .is_none());

        // Clipped by max_t
        assert!(bvh
            .ray_nearest(&mesh, [5.0, 5.0, 20.0], [0.0, 0.0, -1.0], 5.0)
            .is_none());
    }

    #[test]
    fn bvh_nearest_triangle_identifies_each_face() {
        let mesh = unit_cube_mesh();
        let bvh = MeshBvh::build(&mesh);

        let (ti, _, _) = bvh.nearest_triangle(&mesh, [5.0, 5.0, 10.01]).expect("top");
        assert_eq!(mesh.tri_face[ti], 1);

        let (ti, _, _) = bvh.nearest_triangle(&mesh, [10.02, 5.0, 5.0]).expect("+X");
        assert_eq!(mesh.tri_face[ti], 5);

        let (ti, _, _) = bvh.nearest_triangle(&mesh, [5.0, -0.05, 5.0]).expect("-Y");
        assert_eq!(mesh.tri_face[ti], 2);
    }
}
