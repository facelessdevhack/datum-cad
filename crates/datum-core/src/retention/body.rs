//! The material of a RIGID BODY along rays: one part, or every part fixed to it.
//!
//! A guide is what holds a carriage, however many parts it is made of: a groove whose two lips are
//! glued on, a pin screwed into its hub. So a pin, a guide, a bore and a carriage are read over
//! all parts that move as one with the part that carries the locator. A part reached only through
//! a joint that moves is no part of the body ([`super::rigid_clusters`]).
//!
//! What is read is exact material of some part. A ray that cannot be read in one of them counts as
//! no material there, so a body is under-read, never over-read.

use super::{material_hits, merge_spans};
use crate::geom::{BBox, GeometryBackend, Handle, PointClass};

/// How far (mm) outside a part's box a ray may pass and still be asked for in it.
const NEAR_MM: f64 = 1e-3;

/// The parts of one rigid body, each with its box, in member order.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Body {
    parts: Vec<(Handle, BBox)>,
}

impl Body {
    /// The body of `members`; `None` when one of them has no geometry or no box.
    pub(super) fn of(
        members: impl IntoIterator<Item = usize>,
        handles: &[Option<Handle>],
        bboxes: &[Option<BBox>],
    ) -> Option<Body> {
        let part = |m: usize| {
            Some((
                handles.get(m).copied().flatten()?,
                bboxes.get(m).copied().flatten()?,
            ))
        };
        let parts: Option<Vec<_>> = members.into_iter().map(part).collect();
        parts.filter(|p| !p.is_empty()).map(|parts| Body { parts })
    }

    pub(super) fn boxes(&self) -> impl Iterator<Item = &BBox> {
        self.parts.iter().map(|(_, b)| b)
    }

    pub(super) fn parts(&self) -> &[(Handle, BBox)] {
        &self.parts
    }

    /// Where each of `rays` enters and leaves the body's material ([`material_hits`]: an odd
    /// number, it starts inside); `None` for a ray that cannot be read in any part, all of it
    /// when the kernel cannot answer. `spent` counts the kernel's rays.
    pub(super) fn hits(
        &self,
        backend: &mut impl GeometryBackend,
        rays: &[[f64; 6]],
        spent: &mut usize,
    ) -> Option<Vec<Option<Vec<f64>>>> {
        if let [(h, _)] = self.parts[..] {
            return material_hits(backend, h, rays, spent);
        }
        // Rays from one point are read together, so a part is asked for all of them or none.
        let fans: Vec<std::ops::Range<usize>> = rays
            .chunk_by(|a, b| a[..3] == b[..3])
            .scan(0, |from, fan| {
                let of = *from..*from + fan.len();
                *from = of.end;
                Some(of)
            })
            .collect();
        let mut spans: Vec<Option<Vec<(f64, f64)>>> = vec![Some(Vec::new()); rays.len()];
        let mut unread = vec![0usize; rays.len()];
        for (h, b) in &self.parts {
            let asked: Vec<usize> = fans
                .iter()
                .filter(|of| rays[(*of).clone()].iter().any(|r| meets(b, r)))
                .flat_map(|of| of.clone())
                .collect();
            if asked.is_empty() {
                continue;
            }
            let of: Vec<[f64; 6]> = asked.iter().map(|&k| rays[k]).collect();
            for (k, hit) in asked
                .into_iter()
                .zip(material_hits(backend, *h, &of, spent)?)
            {
                match (hit, spans[k].as_mut()) {
                    (Some(t), Some(all)) => all.extend(super::spans_of(&t)),
                    _ => unread[k] += 1,
                }
            }
        }
        for (s, &n) in spans.iter_mut().zip(&unread) {
            if n > 0 && s.as_ref().is_none_or(Vec::is_empty) {
                *s = None;
            }
        }
        Some(
            spans
                .into_iter()
                .map(|s| s.map(|s| super::joined(merge_spans(s))))
                .collect(),
        )
    }

    /// Where each point lies: in some part of the body, outside all of them, or neither shown.
    pub(super) fn classify(
        &self,
        backend: &mut impl GeometryBackend,
        points: &[[f64; 3]],
        tolerance: f64,
    ) -> Option<Vec<PointClass>> {
        let mut out = vec![PointClass::Outside; points.len()];
        for (h, _) in &self.parts {
            let of = backend.classify_points(*h, points, tolerance).ok()?;
            for (all, one) in out.iter_mut().zip(of) {
                *all = one.max(*all);
            }
        }
        Some(out)
    }
}

/// Whether the ray `r` (from its point on) meets the box `b`, or passes it by [`NEAR_MM`].
fn meets(b: &BBox, r: &[f64; 6]) -> bool {
    let (mut from, mut to) = (0.0_f64, f64::INFINITY);
    for i in 0..3 {
        let (lo, hi) = (b.min[i] - NEAR_MM - r[i], b.max[i] + NEAR_MM - r[i]);
        let d = r[i + 3];
        if d.abs() < 1e-12 {
            if lo > 0.0 || hi < 0.0 {
                return false;
            }
            continue;
        }
        let (a, c) = (lo / d, hi / d);
        from = from.max(a.min(c));
        to = to.min(a.max(c));
    }
    from <= to
}
