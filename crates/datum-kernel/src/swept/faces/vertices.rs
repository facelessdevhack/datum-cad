//! The corners of the table as vertices of the result, one above the other over a point of the map.

use occt_gp::Pnt;
use occt_topo::{Builder, Vertex};

use crate::swept::table::{is_one, End, Groups};
use crate::swept::{wrong, wrong_at, Fitted, Kind, Life, Step, Sweep};
use occt_geom::GeomCurve;

pub(super) struct Corners {
    /// Per chain: the corners at the start and the end of its lower border, then of its upper one.
    of_chain: Vec<[Option<usize>; 4]>,
    pub point: Vec<Pnt>,
    pub vertex: Vec<Vertex>,
    /// Per point of the map: the corners over it, from below.
    pub over: Vec<Vec<usize>>,
}

impl Corners {
    /// `end`: the start (0) or the end (1) of a border of chain `c`.
    pub fn at(&self, c: usize, upper: bool, end: usize) -> Step<usize> {
        match self.of_chain[c][2 * usize::from(upper) + end] {
            Some(v) => Ok(v),
            None => wrong!("a border ends at no corner"),
        }
    }
}

impl Sweep {
    /// The lower or the upper border of chain `c` as the border of a face: in which direction that is seen, and on which
    /// side.
    fn face_of_border(&self, c: usize, upper: bool) -> Option<(usize, usize)> {
        let q = &self.chains[c];
        let m = match q.kind {
            Kind::Outline => usize::from(upper),
            _ => q.m,
        };
        let has =
            |&side: &usize| self.is_upper(c, m, side == 0) == upper && q.e[m][side].h.is_some();
        (0..2).find(has).map(|side| (m, side))
    }

    /// Each a vertex that is as wide as what ends there needs. Where two over one point of the map are no farther apart than
    /// they are exact, they are one.
    pub(super) fn corners(&self) -> Step<Corners> {
        let table = &self.table;
        let n = table.corners.len();
        let mut place = Vec::with_capacity(n);
        let mut over = vec![Vec::new(); self.map.points.len()];
        for (i, c) in table.corners.iter().enumerate() {
            let Some(p) = c.p else {
                wrong_at!(self.node_xy[c.node], [true; 2], "a corner has no place");
            };
            let up = if c.m == 1 { self.travel } else { 0.0 };
            place.push(Pnt::new(p.x(), p.y(), p.z() + up));
            over[c.node].push(i);
        }
        let mut groups = Groups::new(n);
        for over in &mut over {
            over.sort_by(|&a, &b| place[a].z().total_cmp(&place[b].z()).then(a.cmp(&b)));
            for w in over.windows(2) {
                let off = table.corners[w[0]].off + table.corners[w[1]].off;
                if is_one(place[w[0]].distance(&place[w[1]]), off) {
                    groups.join(w[0], w[1]);
                }
            }
        }
        // The ends of a border without a length are one.
        for (chain, c) in self.chains.iter().enumerate() {
            for (b, g) in [&c.lo, &c.hi].into_iter().enumerate() {
                let is_drawn = !g.qa.is_empty() && self.life[chain] == Life::Alive;
                if g.c.is_some() || !is_drawn || (b == 1 && c.kind == Kind::Shared) {
                    continue;
                }
                let Some((m, side)) = self.face_of_border(chain, b == 1) else {
                    continue;
                };
                let of = |end: usize| {
                    table.at(End {
                        chain,
                        m,
                        side,
                        end,
                    })
                };
                if let (Some(x), Some(y)) = (of(0), of(1)) {
                    groups.join(x, y);
                }
            }
        }
        let mut r = Corners {
            of_chain: vec![[None; 4]; self.chains.len()],
            point: Vec::new(),
            vertex: Vec::new(),
            over: vec![Vec::new(); self.map.points.len()],
        };
        let mut number = vec![usize::MAX; n];
        for (over, vertices) in over.iter().zip(&mut r.over) {
            for &i in over {
                let g = groups.of(i);
                if number[g] == usize::MAX {
                    number[g] = r.point.len();
                    r.point.push(place[g]);
                }
                if !vertices.contains(&number[g]) {
                    vertices.push(number[g]);
                }
                number[i] = number[g];
            }
        }
        let mut away: Vec<f64> = vec![0.0; r.point.len()];
        for (chain, c) in self.chains.iter().enumerate() {
            occt_parallel::tick();
            if self.life[chain] != Life::Alive {
                continue;
            }
            let borders = if c.kind == Kind::Shared { 1 } else { 2 };
            for (b, g) in [&c.lo, &c.hi].into_iter().enumerate().take(borders) {
                let Some((m, side)) = self.face_of_border(chain, b == 1) else {
                    continue;
                };
                let up = if m == 1 { self.travel } else { 0.0 };
                for end in 0..2 {
                    let e = End {
                        chain,
                        m,
                        side,
                        end,
                    };
                    let Some(corner) = table.at(e) else { continue };
                    let v = number[corner];
                    r.of_chain[chain][2 * b + end] = Some(v);
                    let far = self.farthest(g, end, &r.point[v], up)?;
                    away[v] = away[v].max(far).max(table.corners[corner].off);
                }
            }
        }
        r.vertex = (r.point.iter().zip(&away))
            .map(|(p, far)| Builder.make_vertex(p, f64::max(1e-7, far * 1.01 + 1e-9)))
            .collect();
        Ok(r)
    }

    /// How far (mm) a border and its curve end from corner `p` of the result.
    fn farthest(&self, g: &Fitted, end: usize, p: &Pnt, up: f64) -> Step<f64> {
        let p = Pnt::new(p.x(), p.y(), p.z() - up);
        let (t, at) = if end == 0 { (g.t0, g.a) } else { (g.t1, g.b) };
        let far = p.distance(&at);
        Ok(match &g.c {
            Some(c) => far.max(p.distance(&c.d0(t)?)),
            None => far,
        })
    }
}
