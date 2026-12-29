//! The bodies that turn with the same printed screw ([`crate::mechanism::turning`]): to each other they are as they are drawn,
//! to all others what they take up in a turn. The tables of the search have the latter; the former are here.

use super::{member_box, LocatedGeom};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::mechanism::turning::{swept_about, Standing};
use std::collections::BTreeMap;

type Boxed = (Handle, Option<BBox>);

/// By a body and the other one that it is so for.
#[derive(Clone, Default)]
pub(super) struct Together(BTreeMap<(usize, usize), Boxed>);

impl Together {
    /// Those of the `n` members.
    pub(super) fn of(
        standing: &Standing,
        n: usize,
        backend: &mut impl GeometryBackend,
    ) -> Together {
        let mut all = BTreeMap::new();
        if !standing.is_trivial() {
            for (m, o) in (0..n).flat_map(|m| (0..n).map(move |o| (m, o))) {
                if let Some(body) = standing.to(m, o).filter(|_| m != o) {
                    all.insert((m, o), (body, member_box(backend, body)));
                }
            }
        }
        Together(all)
    }

    /// Takes in piece `h` of the hardware, which is `solid` as it is drawn: `all` of it holds these two members each, of `n`.
    /// The body and the box of it for the tables. `Err`: that could not be built.
    pub(super) fn take(
        &mut self,
        standing: &Standing,
        (n, all): (usize, &[[usize; 2]]),
        h: usize,
        solid: (Handle, BBox),
        backend: &mut impl GeometryBackend,
    ) -> Result<(Handle, BBox), String> {
        if standing.is_trivial() {
            return Ok(solid);
        }
        let x = n + h;
        // What another body is to this one it is to the part that this one is on.
        for m in 0..n {
            if let Some(body) = standing.to(m, all[h][0]) {
                self.0.insert((m, x), (body, member_box(backend, body)));
            }
        }
        let round = standing.axes(all[h], None);
        if round.is_empty() {
            return Ok(solid);
        }
        let mut swept = |axes: &[_]| {
            let body = swept_about(axes, solid.0, backend);
            let body = body.and_then(|body| Ok((body, backend.measure_bbox(body)?)));
            body.map_err(|e| {
                format!(
                    "what a bolt takes up on a printed screw is not known: {}",
                    e.message
                )
            })
        };
        let others = (0..n).map(|m| (m, m));
        let others = others.chain(all.iter().enumerate().map(|(k, on)| (n + k, on[0])));
        for (o, on) in others.filter(|&(o, _)| o != x) {
            let axes = standing.axes(all[h], Some(on));
            if axes.len() != round.len() {
                let (body, bounds) = if axes.is_empty() {
                    solid
                } else {
                    swept(&axes)?
                };
                self.0.insert((x, o), (body, super::trusted_box(&bounds)));
            }
        }
        swept(&round)
    }

    pub(super) fn all(&self) -> impl Iterator<Item = ((usize, usize), Handle)> + '_ {
        self.0.iter().map(|(both, body)| (*both, body.0))
    }

    /// The body of these two is `moved` by `t`.
    pub(super) fn moved(&mut self, both: (usize, usize), moved: Handle, t: [f64; 3]) {
        if let Some((body, bounds)) = self.0.get_mut(&both) {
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
        let own = self.together.0.get(&(x, y)).copied();
        own.unwrap_or((self.handles[x], self.sboxes[x]))
    }
}
