//! How far a driven gear falls behind an even turn where no flanks touch and the edge of a tooth pushes on.
//!
//! A flank ends in an edge: at the tip, or where something is cut off. Past that end the edge still runs along the flank of
//! the mate, which has to come nearer for it. All of it is worked out in one section across the axes, on the line on which
//! the flanks touch (mm, from where it leaves the base circle of the first gear), with the radii and the lengths of a ring
//! gear negative as in [`super::parallel`].

/// The most that a gear may fall behind, or run ahead (part of the module, along the pitch circles). It is less than half of
/// the play that gears are given, and tips do not come end on then.
pub(crate) const MOST_LAG: f64 = 0.02;

/// Into how many steps [`MOST_LAG`] is cut, and how often one of them is halved.
const STEPS: u32 = 16;
const HALVINGS: u32 = 8;

/// How often the way of an edge over one tooth pitch is looked at, and how often a part of it is halved.
const LOOKS: u32 = 64;
const PARTS: u32 = 40;

/// An edge at the end of a stretch counts as on it (mm).
const ON_EDGE_MM: f64 = 1e-9;

/// The least of the lags up to `most` for which `holds` says so. `None`: none, or it cannot say.
pub(crate) fn least_lag(most: f64, mut holds: impl FnMut(f64) -> Option<bool>) -> Option<f64> {
    let step = most / f64::from(STEPS);
    for k in 1..=STEPS {
        let mut hi = step * f64::from(k);
        if !holds(hi)? {
            continue;
        }
        let mut lo = hi - step;
        for _ in 0..HALVINGS {
            let middle = 0.5 * (lo + hi);
            match holds(middle)? {
                true => hi = middle,
                false => lo = middle,
            }
        }
        return Some(hi);
    }
    None
}

/// The line of contact as one of the two gears sees it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Seen {
    /// The base radii of that gear and of its mate.
    pub(crate) base: [f64; 2],
    /// To where the line reaches the base circle of the mate.
    pub(crate) length: f64,
}

impl Seen {
    fn seen_by_mate(self) -> Seen {
        Seen {
            base: [self.base[1], self.base[0]],
            ..self
        }
    }

    /// The edge of a flank that ends `end` on the line, when that flank, going on, would touch `past` farther: how much
    /// the mate is behind when the edge touches it, and where on the mate's flank it does (as a length from its base
    /// circle). `None`: below that.
    fn edge(self, end: f64, past: f64) -> Option<[f64; 2]> {
        let [own, mate] = self.base;
        let (sin, cos) = (past / own).sin_cos();
        // From the axis of the mate, the line of contact along the first direction.
        let p = [
            end * cos + own * sin - self.length,
            own * cos - end * sin - own - mate,
        ];
        let unrolled = p[0] * p[0] + p[1] * p[1] - mate * mate;
        if unrolled < 0.0 {
            return None;
        }
        let there = mate.signum() * unrolled.sqrt();
        // The same point of the mate's flank when it touches on the line, and how far the mate turns from then to `p`.
        let q = [-there, -mate];
        let turn = (q[0] * p[1] - q[1] * p[0]).atan2(q[0] * p[0] + q[1] * p[1]);
        let stands = self.length - there + mate * turn;
        Some([end + past - stands, there])
    }

    /// How far past its `end`, the way `on` (`±1`) along the line, an edge holds a mate whose flank is there over `there`,
    /// and is `lag` behind at most; and how far it is behind there. Nothing where it comes to the end of that flank while the
    /// mate is behind by less: a mate that is farther behind would come end on with its next tooth.
    fn reach(self, end: f64, on: f64, there: [f64; 2], lag: f64, pitch: f64) -> [f64; 2] {
        #[derive(PartialEq)]
        enum Now {
            Holds,
            Behind,
            OffTheEnd,
        }
        let at = |by: f64| match self.edge(end, on * by) {
            Some([behind, _]) if behind > lag => (Now::Behind, behind),
            Some([behind, at]) if there[0] - ON_EDGE_MM <= at && at <= there[1] + ON_EDGE_MM => {
                (Now::Holds, behind)
            }
            other => (Now::OffTheEnd, other.map_or(0.0, |o| o[0])),
        };
        let step = pitch / f64::from(LOOKS);
        for k in 1..=LOOKS {
            let mut out = step * f64::from(k);
            if at(out).0 == Now::Holds {
                continue;
            }
            let mut holds = out - step;
            for _ in 0..PARTS {
                let middle = 0.5 * (holds + out);
                match at(middle).0 == Now::Holds {
                    true => holds = middle,
                    false => out = middle,
                }
            }
            return match at(out) {
                (Now::OffTheEnd, behind) if behind > 0.0 => [0.0; 2],
                _ => [holds, at(holds).1.max(0.0)],
            };
        }
        [pitch, at(pitch).1.max(0.0)]
    }
}

/// The stretch of the line on which two teeth hold each other with the second gear at most `lag` behind, as the first one
/// goes on: their flanks are there over the stretches `own` and `other`. With `goes_on[0]` also before their flanks touch,
/// with `goes_on[1]` also behind that. `None`: the flanks do not touch.
pub(crate) fn stretch(
    seen: Seen,
    [own, other]: [[f64; 2]; 2],
    lag: f64,
    goes_on: [bool; 2],
    pitch: f64,
) -> Option<[f64; 2]> {
    let both = [own[0].max(other[0]), own[1].min(other[1])];
    if both[1] <= both[0] {
        return None;
    }
    if lag <= 0.0 {
        return Some(both);
    }
    let mate = seen.seen_by_mate();
    // What the mate sees counts from its own end of the line, and backwards.
    let from_there = |s: [f64; 2]| [seen.length - s[1], seen.length - s[0]];
    let ends = [0, 1].map(|k: usize| {
        let on = [-1.0, 1.0][k];
        if !goes_on[k] {
            return both[k];
        }
        let of = [own, other].map(|s| (s[k] - both[k]).abs() <= ON_EDGE_MM);
        let mut far: f64 = 0.0;
        if of[0] {
            far = seen.reach(both[k], on, from_there(other), lag, pitch)[0];
        }
        if of[1] {
            // (Told by where the second gear is; the first one is ahead of that by as much as the other is behind.)
            let [by, behind] = mate.reach(seen.length - both[k], -on, own, lag, pitch);
            far = far.max(by + on * behind);
        }
        both[k] + on * far
    });
    Some(ends)
}

#[cfg(test)]
mod tests;
