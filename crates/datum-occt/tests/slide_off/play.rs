//! What the play of a carriage in its guide lets it get past: the verdict against a search over the
//! places and turns across the way that the drawn sections leave the carriage.

use super::*;

/// A convex piece of a section across the way (x), corners `[y, z]` anticlockwise.
type Piece = Vec<[f64; 2]>;

fn slab(y: (f64, f64), z: (f64, f64)) -> Piece {
    vec![[y.0, z.0], [y.1, z.0], [y.1, z.1], [y.0, z.1]]
}

/// How deep (mm) two pieces lie in each other, 0 or less where they are apart.
fn deep(a: &Piece, b: &Piece) -> f64 {
    let along = |of: &Piece, n: [f64; 2]| of.iter().map(|p| p[0] * n[0] + p[1] * n[1]).collect();
    let mut least = f64::INFINITY;
    for (own, other) in [(a, b), (b, a)] {
        for k in 0..own.len() {
            let (p, q) = (own[k], own[(k + 1) % own.len()]);
            let long = (q[0] - p[0]).hypot(q[1] - p[1]);
            let n = [(q[1] - p[1]) / long, (p[0] - q[0]) / long];
            let from: Vec<f64> = along(other, n);
            let from = from.into_iter().fold(f64::INFINITY, f64::min);
            least = least.min(p[0] * n[0] + p[1] * n[1] - from);
        }
    }
    least
}

/// The carriage's place across the way: moved by `y` and `z` (mm), turned by the third (rad).
type At = [f64; 3];

/// The sections of a guide, of the carriage on it and of a stop further on, all the same along the way,
/// but for a guide that is wider further on.
struct Drawn {
    kind: &'static str,
    guide: Vec<Piece>,
    wider: Option<Vec<Piece>>,
    carriage: Vec<Piece>,
    stop: Piece,
    /// The middle of what is held, and the play (mm) there.
    middle: [f64; 2],
    play: f64,
    /// The radii of the round channel and of the round tenon in it, whose pieces are only near them.
    round: Option<[f64; 2]>,
    /// How thick the locators say the guide is, where they lie in the middle of it.
    thick: Option<f64>,
    /// So many of the guide's pieces, the last ones, are parts of their own that are glued on.
    glued: usize,
}

impl Drawn {
    fn placed(&self, at: At) -> Vec<Piece> {
        let (s, c) = at[2].sin_cos();
        let to = |p: &[f64; 2]| {
            let q = [p[0] - self.middle[0], p[1] - self.middle[1]];
            [
                self.middle[0] + at[0] + q[0] * c - q[1] * s,
                self.middle[1] + at[1] + q[0] * s + q[1] * c,
            ]
        };
        let piece = |p: &Piece| p.iter().map(to).collect();
        self.carriage.iter().map(piece).collect()
    }

    fn fits(&self, at: At) -> bool {
        let own = self.placed(at);
        let apart = |p: &Piece| self.guide.iter().all(|g| deep(p, g) <= 1e-9);
        own.iter().all(apart)
    }

    /// How deep the carriage lies in the stop there.
    fn caught(&self, at: At) -> f64 {
        let own = self.placed(at);
        own.iter()
            .map(|p| deep(p, &self.stop))
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// The least of [`Self::caught`] at any place the carriage can come to from where it is drawn: a
    /// flood over a grid, and from the best of it downhill.
    fn least(&self) -> f64 {
        const FINE: f64 = 5.0;
        let step = [self.play / FINE, self.play / FINE, self.play / 60.0];
        let at = |k: [i32; 3]| -> At { std::array::from_fn(|i| f64::from(k[i]) * step[i]) };
        let mut seen = std::collections::BTreeSet::from([[0; 3]]);
        let mut left = vec![[0; 3]];
        let mut best: Vec<(f64, At)> = Vec::new();
        assert!(self.fits([0.0; 3]), "{}: drawn in its guide", self.kind);
        while let Some(k) = left.pop() {
            best.push((self.caught(at(k)), at(k)));
            for i in 0..3 {
                for by in [-1, 1] {
                    let mut next = k;
                    next[i] += by;
                    assert!(next[i].abs() < 400, "{}: not held at all", self.kind);
                    if seen.insert(next) && self.fits(at(next)) {
                        left.push(next);
                    }
                }
            }
        }
        best.sort_by(|a, b| a.0.total_cmp(&b.0));
        let ways: Vec<[f64; 3]> = (0..27)
            .map(|k| [k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1].map(f64::from))
            .collect();
        let downhill = |&(mut v, mut p): &(f64, At)| {
            let mut by = 1.0;
            while by > 1e-4 {
                let next = ways
                    .iter()
                    .map(|w| std::array::from_fn(|i| p[i] + by * w[i] * step[i]));
                let better = next.filter(|q| self.fits(*q)).map(|q| (self.caught(q), q));
                match better.min_by(|a, b| a.0.total_cmp(&b.0)) {
                    Some((w, q)) if w < v - 1e-9 => (v, p) = (w, q),
                    _ => by *= 0.5,
                }
            }
            v
        };
        best.iter()
            .take(6)
            .map(downhill)
            .fold(f64::INFINITY, f64::min)
    }
}

/// A T-shaped tenon in a T-slot, maybe with a plate over the slot's lips.
fn tenon(r: &mut Random) -> Drawn {
    let (wide, high, lip) = (r.mm(5.0, 12.0), r.mm(3.0, 8.0), r.mm(2.0, 8.0));
    let neck = r.mm(2.0, wide - 2.0);
    let (side, up, beside) = (r.mm(0.05, 0.6), r.mm(0.05, 0.6), r.mm(0.05, 0.9));
    let (low, top) = (5.0 + up * r.mm(0.1, 0.9), 5.0 + high + lip);
    let head = low + high - up;
    let tall = top + r.mm(4.0, 15.0);
    let out = wide + 8.0;
    let guide = |more: f64| {
        let (wide, neck, under) = (wide + more, neck + more, 5.0 + high + more);
        vec![
            slab((-out, out), (0.0, 5.0)),
            slab((wide, out), (4.0, top)),
            slab((-out, -wide), (4.0, top)),
            slab((neck, out), (under, top)),
            slab((-out, -neck), (under, top)),
        ]
    };
    let more = r.mm(0.05, 0.8);
    let mut carriage = vec![
        slab((side - wide, wide - side), (low, head)),
        slab(
            (beside.min(neck - 1.0) - neck, neck - beside.min(neck - 1.0)),
            (low, tall),
        ),
    ];
    if r.one_in(2) {
        let half = r.mm(neck, out);
        carriage.push(slab((-half, half), (top + r.mm(0.05, 1.5), tall)));
    }
    Drawn {
        kind: "tenon",
        guide: guide(0.0),
        carriage,
        stop: Vec::new(),
        middle: [0.0, 0.5 * (low + head)],
        play: side.max(up),
        round: None,
        thick: None,
        glued: 0,
        wider: r.one_in(2).then(|| guide(more)),
    }
}

/// A tail in a dovetail groove, with a block on it.
fn dovetail(r: &mut Random) -> Drawn {
    let (wide, high) = (r.mm(6.0, 14.0), r.mm(4.0, 9.0));
    let neck = (wide - high * r.mm(0.4, 0.9)).max(1.0);
    let (side, up) = (r.mm(0.05, 0.5), r.mm(0.05, 0.3));
    let (low, top, out) = (5.0 + up, 5.0 + high, wide + 9.0);
    let at = |z: f64| wide - (wide - neck) * (z - 5.0) / high - side;
    let block = at(top) + r.mm(-1.0, 6.0);
    let tall = top + r.mm(4.0, 15.0);
    Drawn {
        kind: "dovetail",
        guide: vec![
            slab((-out, out), (0.0, 5.0)),
            vec![[wide, 5.0], [out, 5.0], [out, top], [neck, top]],
            vec![[-out, 5.0], [-wide, 5.0], [-neck, top], [-out, top]],
        ],
        carriage: vec![
            vec![
                [-at(low), low],
                [at(low), low],
                [at(top), top],
                [-at(top), top],
            ],
            slab((-at(top), at(top)), (top - 1.0, tall)),
            slab((-block, block), (top + r.mm(0.05, 1.0), tall)),
        ],
        stop: Vec::new(),
        middle: [0.0, 0.5 * (low + top)],
        play: side.max(up),
        round: None,
        thick: None,
        glued: 0,
        wider: None,
    }
}

/// A sled that grips the head of a T-bar from outside.
fn grip(r: &mut Random) -> Drawn {
    let (wide, high) = (r.mm(5.0, 12.0), r.mm(3.0, 8.0));
    let (neck, foot) = (r.mm(2.0, wide - 2.0), r.mm(5.0, 10.0));
    let (side, up, beside) = (r.mm(0.05, 0.6), r.mm(0.05, 0.6), r.mm(0.05, 0.9));
    let (under, over) = (5.0 + foot, 5.0 + foot + high);
    let gap = up * r.mm(0.1, 0.9);
    let out = wide + side + r.mm(2.0, 8.0);
    let (low, tall) = (5.0 + r.mm(0.3, foot - 2.5), over + r.mm(2.5, 12.0));
    let hook = (neck + beside).min(wide - 0.5);
    Drawn {
        kind: "grip",
        guide: vec![
            slab((-out - 4.0, out + 4.0), (0.0, 5.0)),
            slab((-neck, neck), (4.0, under + 1.0)),
            slab((-wide, wide), (under, over)),
        ],
        carriage: vec![
            slab((-out, out), (over + gap, tall)),
            slab((wide + side, out), (low, tall)),
            slab((-out, -wide - side), (low, tall)),
            slab((hook, out), (low, under - up + gap)),
            slab((-out, -hook), (low, under - up + gap)),
        ],
        stop: Vec::new(),
        middle: [0.0, 0.5 * (under + over)],
        play: side.max(up),
        round: None,
        thick: None,
        glued: 0,
        wider: None,
    }
}

/// A sled whose closed bore goes round a flat bar.
fn bore(r: &mut Random) -> Drawn {
    let (wide, high) = (r.mm(4.0, 20.0), r.mm(2.0, 8.0));
    let (side, up) = (r.mm(0.05, 0.6), r.mm(0.05, 0.6));
    let (y, z) = (side * r.mm(-0.9, 0.9), up * r.mm(-0.9, 0.9));
    let hole = [
        y - wide - side,
        y + wide + side,
        z - high - up,
        z + high + up,
    ];
    let wall = |r: &mut Random| r.mm(2.0, 9.0);
    let out = [
        hole[0] - wall(r),
        hole[1] + wall(r),
        hole[2] - wall(r),
        hole[3] + wall(r),
    ];
    Drawn {
        kind: "bore",
        guide: vec![slab((-wide, wide), (-high, high))],
        carriage: vec![
            slab((out[0], out[1]), (out[2], hole[2])),
            slab((out[0], out[1]), (hole[3], out[3])),
            slab((out[0], hole[0]), (out[2], out[3])),
            slab((hole[1], out[1]), (out[2], out[3])),
        ],
        stop: Vec::new(),
        middle: [0.0, 0.0],
        play: 2.0 * side.max(up),
        round: None,
        thick: r.one_in(2).then(|| 2.0 * high.min(wide)),
        glued: 0,
        wider: None,
    }
}

/// A flat carriage between two walls, under two narrow keepers.
fn flat(r: &mut Random) -> Drawn {
    let (wide, high) = (r.mm(20.0, 60.0), r.mm(2.5, 8.0));
    let (side, up) = (r.mm(0.05, 0.4), r.mm(0.05, 0.3));
    let (lap, keeper) = (r.mm(2.0, 7.0), r.mm(2.0, 5.0));
    let (low, top, out) = (3.0 + up * r.mm(0.1, 0.9), 3.0 + high, wide + 8.0);
    let inner = wide - lap;
    let deck = inner - r.mm(0.3, 1.5);
    let tall = top + keeper + r.mm(1.0, 12.0);
    let head = low + high - up;
    let mut carriage = vec![slab((-deck, deck), (head - 1.5, tall))];
    if r.one_in(2) {
        // (Two runners, tied over the keepers only.)
        let rib = deck - r.mm(2.0, 8.0);
        carriage = vec![
            slab((-deck, deck), (tall - 0.8, tall)),
            slab((rib, deck), (low, tall)),
            slab((-deck, -rib), (low, tall)),
            slab((rib, wide - side), (low, head)),
            slab((side - wide, -rib), (low, head)),
        ];
    } else {
        carriage.push(slab((side - wide, wide - side), (low, head)));
    }
    Drawn {
        kind: "flat",
        guide: vec![
            slab((-out, out), (0.0, 3.0)),
            slab((wide, out), (2.0, top)),
            slab((-out, -wide), (2.0, top)),
            slab((inner, out), (top, top + keeper)),
            slab((-out, -inner), (top, top + keeper)),
        ],
        carriage,
        stop: Vec::new(),
        middle: [0.0, 0.5 * (low + head)],
        play: side.max(up),
        round: None,
        thick: None,
        glued: if r.one_in(2) { 2 } else { 0 },
        wider: None,
    }
}

/// A round tenon with a neck, in a round channel that is open as wide as the neck.
fn keyhole(r: &mut Random) -> Drawn {
    let (wide, play) = (r.mm(2.0, 6.0), r.mm(0.05, 0.5));
    let thin = wide - play;
    let slot = thin * r.mm(0.35, 0.85);
    let neck = (slot - r.mm(0.05, 0.9)).max(0.3);
    let (at, out) = (5.0 + wide, wide + 6.0);
    let top = at + wide + r.mm(1.0, 6.0);
    let tall = top + r.mm(4.0, 15.0);
    let rim = |a: f64| [wide * a.cos(), at + wide * a.sin()];
    let mut guide = vec![slab((-out, out), (0.0, 5.0))];
    // (From under the channel up to its lips, piece by piece.)
    let (from, to) = (-0.5 * std::f64::consts::PI, (slot / wide).acos());
    for k in 0..20 {
        let [p, q] = [k, k + 1].map(|k| rim(from + (to - from) * f64::from(k) / 20.0));
        guide.push(vec![p, [out, p[1]], [out, q[1]], q]);
        guide.push(vec![
            [-out, p[1]],
            [-p[0], p[1]],
            [-q[0], q[1]],
            [-out, q[1]],
        ]);
    }
    let lip = rim(to)[1];
    guide.push(slab((slot, out), (lip, top)));
    guide.push(slab((-out, -slot), (lip, top)));
    let half = r.mm(neck, out);
    Drawn {
        kind: "keyhole",
        guide,
        carriage: vec![
            (0..48)
                .map(|k| (f64::from(k) * std::f64::consts::TAU / 48.0).sin_cos())
                .map(|(s, c)| [thin * c, at + thin * s])
                .collect(),
            slab((-neck, neck), (at, tall)),
            slab((-half, half), (top + r.mm(0.05, 1.5), tall)),
        ],
        stop: Vec::new(),
        middle: [0.0, at],
        play,
        round: Some([wide, thin]),
        thick: None,
        glued: 0,
        wider: None,
    }
}

/// The machine `d` with a stop drawn into it, twice: with the guide and with the carriage named first in
/// its `rail`, and the locators somewhere else.
fn machines(d: &mut Drawn, r: &mut Random) -> [String; 2] {
    let ends = |of: &[Piece], i: usize| {
        let all = of.iter().flatten().map(|p| p[i]);
        all.fold((f64::INFINITY, f64::NEG_INFINITY), |e, v| {
            (e.0.min(v), e.1.max(v))
        })
    };
    let (ys, zs) = (ends(&d.carriage, 0), ends(&d.carriage, 1));
    // From one side it reaches over the carriage by little more or less than the play, at any height.
    let (side, upright) = (r.one_in(2), r.one_in(3));
    let (across, along) = if upright { (ys, zs) } else { (zs, ys) };
    let long = r.mm(1.5, 0.8 * (across.1 - across.0));
    let from = across.0 + (across.1 - across.0 - long) * r.mm(0.0, 1.0);
    let band = (from, from + long);
    let (i, j) = if upright { (0, 1) } else { (1, 0) };
    let rim: Vec<Piece> = (d.carriage.iter())
        .filter(|p| p.iter().any(|q| q[i] > band.0) && p.iter().any(|q| q[i] < band.1))
        .cloned()
        .collect();
    let rim = ends(&rim, j);
    let over = match r.next() % 4 {
        0 => 0.8 * (along.1 - along.0),
        1 => r.mm(0.0, 6.0 * d.play + 1.0),
        _ => r.mm(0.0, 3.0 * d.play),
    };
    let reach = if side {
        (rim.1 - over, along.1 + 12.0)
    } else {
        (along.0 - 12.0, rim.0 + over)
    };
    d.stop = if upright {
        slab(band, reach)
    } else {
        slab(reach, band)
    };
    let (len, back) = (r.mm(12.0, 40.0), r.mm(1.0, 9.0));
    let (gap, thick) = (r.mm(0.3, 25.0), r.mm(1.0, 6.0));
    let prism = |p: &Piece, x: (f64, f64)| {
        let corners: Vec<String> = p
            .iter()
            .map(|q| format!("({:.6}mm, {:.6}mm)", q[0], q[1]))
            .collect();
        format!(
            "move(rotate(extrude(polygon_profile([{}]), {:.6}mm, datum_z()), 1, 1, 1, 120deg), {:.6}mm, 0mm, 0mm)",
            corners.join(", "),
            x.1 - x.0,
            x.0
        )
    };
    let turn = if r.one_in(2) { 0.0 } else { r.mm(0.0, 360.0) };
    let turned = |s: String| format!("rotate({s}, 1, 0, 0, {turn:.2}deg)");
    let all = |of: &[Piece], x: (f64, f64)| of.iter().map(|p| prism(p, x)).collect::<Vec<_>>();
    let rod = |radius: f64, x: (f64, f64)| {
        format!(
            "alongx({:.6}mm, {:.6}mm, {:.6}mm, 0mm, {:.6}mm)",
            2.0 * radius,
            x.1 - x.0,
            x.0,
            d.middle[1]
        )
    };
    let from = -len - back;
    let own = d.guide.len() - d.glued;
    // The guide is wider from here on: where the carriage is out of the narrow part at the stop, that
    // is what is left to hold it.
    let narrow = d.wider.as_ref().map(|_| r.mm(0.0, 0.6 * len + gap));
    let mut base = all(&d.guide[..own], (from - 1.0, narrow.unwrap_or(90.0)));
    if let Some((wider, at)) = d.wider.as_ref().zip(narrow) {
        base.extend(all(wider, (at, 90.0)));
    }
    if let Some([channel, _]) = d.round {
        let lip = &d.guide[d.guide.len() - 2];
        let (slot, out, top) = (lip[0][0], lip[1][0], lip[2][1]);
        let way = (from - 2.0, 91.0);
        base = vec![format!(
            "cut({}, fuse({}, {}))",
            prism(&slab((-out, out), (0.0, top)), (from - 1.0, 90.0)),
            rod(channel, way),
            prism(&slab((-slot, slot), (d.middle[1], top + 1.0)), way)
        )];
    }
    let (gy, gz) = (ends(&d.guide, 0), ends(&d.guide, 1));
    let wall = slab(
        (gy.0.min(ys.0) - 5.0, gy.1.max(ys.1) + 5.0),
        (gz.0.min(zs.0) - 5.0, gz.1.max(zs.1) + 5.0),
    );
    base.push(prism(&wall, (from - 5.0, from)));
    let stop = prism(&d.stop, (gap, gap + thick));
    let mut body = String::new();
    let mut members = ["base, car", "car, base"][usize::from(r.one_in(4))].to_string();
    let glue = r.one_in(2);
    if glue {
        body += &format!("    let stop = {};\n", turned(stop));
        members += ", stop";
        body += &format!(
            "    let base = {};\n",
            turned(format!("fuse({})", base.join(", ")))
        );
    } else {
        let guide = format!("fuse({})", base.join(", "));
        body += &format!(
            "    let base = {};\n",
            turned(format!("move(union({guide}, {stop}), 0mm, 0mm, 0mm)"))
        );
    }
    let mut car = all(&d.carriage, (-len, 0.0));
    if let Some([_, tenon]) = d.round {
        car[0] = rod(tenon, (-len, 0.0));
    }
    body += &format!(
        "    let car = {};\n",
        turned(format!("fuse({})", car.join(", ")))
    );
    let mut fixed = String::new();
    for (k, piece) in d.guide[own..].iter().enumerate() {
        let keeper = format!("keep{k}");
        body += &format!(
            "    let {keeper} = {};\n",
            turned(prism(piece, (from, 90.0)))
        );
        fixed += &glued("base", &keeper, k, "1mm, 2mm, 3mm");
        members += &format!(", {keeper}");
    }
    if r.one_in(4) {
        // A room round the machine, fixed to its frame.
        let room = r.mm(0.0, 40.0);
        let (floor, roof) = (wall[0][1] - 60.0 - room, wall[2][1] + 30.0 + room);
        body += &format!(
            "    let room = reference({});\n",
            turned(format!("union(slab(-150mm, 150mm, -90mm, 90mm, {floor:.3}mm, {:.3}mm), slab(-150mm, 150mm, -90mm, 90mm, {roof:.3}mm, {:.3}mm))", floor + 5.0, roof + 5.0))
        );
        fixed += "    attach(provide(base.q, Fit { d: 2mm }, mark(4mm, 5mm, 6mm)), provide(room.q, Fit { d: 2mm }, mark(4mm, 5mm, 6mm)));\n";
        members += ", room";
    }
    if glue {
        fixed += &glued("base", "stop", 9, "0mm, 0mm, 5mm");
    }
    if let Some((wider, at)) = d.wider.take().zip(narrow) {
        if gap - len >= at {
            d.guide = wider;
        }
    }
    // The locators lie anywhere, are as long as they like and turned as they like, not the same in both.
    [0, 1].map(|way| {
        let (mut y, mut z) = (r.mm(-10.0, 10.0), d.middle[1] + r.mm(-8.0, 8.0));
        let (x, said, about) = (r.mm(-60.0, 30.0), r.mm(1.0, 60.0), r.mm(0.0, 360.0));
        let mut thick = r.mm(1.0, 12.0);
        if let Some(own) = d.thick {
            (y, z, thick) = (0.0, d.middle[1], own);
        }
        let side = |of: &str, d: f64| {
            let rod = format!("rotate(cylinder({d:.2}mm, {said:.2}mm, datum_z()), 0, 1, 0, 90deg)");
            let rod =
                format!("move(rotate({rod}, 1, 0, 0, {about}deg), {x}mm, {y:.2}mm, {z:.2}mm)");
            format!("provide({of}, Fit {{ d: {d:.2}mm }}, {})", turned(rod))
        };
        let (guide, carriage) = (side("base.way", thick), side("car.body", thick + 0.2));
        let rail = [
            format!("    rail({guide}, {carriage}, 0mm, 0.2mm);\n"),
            format!("    rail({carriage}, {guide}, -0.2mm, 0mm);\n"),
        ];
        machine(&format!("{body}{}{fixed}", rail[way]), &members)
    })
}

/// The machine of `seed`: what is wrong with its verdict, if anything is.
fn wrong(seed: u64) -> Option<String> {
    const KINDS: [fn(&mut Random) -> Drawn; 6] = [tenon, dovetail, grip, bore, flat, keyhole];
    let r = &mut Random(seed * 104_729 + 3);
    let mut d = KINDS[(seed % 6) as usize](r);
    let widens = d.wider.is_some();
    let sources = machines(&mut d, r);
    let least = d.least();
    let said = sources.each_ref().map(|src| {
        // (With the carriage on the ground it is the base that moves, the other way.)
        let [on, back] = slides_off_of(1, src, 0);
        if src.contains("assembly(base") {
            on
        } else {
            back
        }
    });
    println!(
        "{} {seed}: caught by {:.3} as drawn, {least:.3} at least: {:?} / {:?}: {}{}",
        d.kind,
        d.caught([0.0; 3]),
        said[0].0,
        said[1].0,
        if widens { "(widens) " } else { "" },
        said[0].1
    );
    // (The pieces of a round section lie that near to it.)
    let near = if d.round.is_some() { 0.01 } else { 0.0 };
    let right = |s: &(Status, String)| match s.0 {
        Pass => least > -near,
        Fail => least <= near,
        Indeterminate => least <= SURE_MM || widens,
    };
    let same = said[0].0 == said[1].0 && said.iter().all(right);
    (!same).then(|| format!("{} {seed}: {least:.3}: {said:?}\n{}", d.kind, sources[0]))
}

/// A stop that catches a carriage by more than this (mm) wherever that can be holds it.
const SURE_MM: f64 = 0.15;

// Value: protects=a stop holds a carriage where, and only where, it is in the way at every place and
// turn across the way that the play in its guide leaves it, and neither the side of the `rail` that is
// named first nor the place of the locators changes that: tenons (also where the groove gets wider on
// the way), dovetails, round tenons, grips round a T-bar, closed bores round a flat bar and flat
// carriages under two keepers (glued on or not), stops of any height and reach, against a search over
// those places; fails_when=a stop is counted that the carriage passes moved or turned in its play (issue
// #470), or a machine is held with one side named first and not with the other (issue #489);
// why_new=the play in a groove was not looked at; seam=none; no_claim=that a stop is decided which
// catches the carriage by up to 0.15 mm more than its play, or after its groove got wider; a carriage
// that tilts along its way (issue #409)
#[test]
fn a_stop_holds_a_carriage_exactly_beyond_its_play() {
    let first = std::env::var("DATUM_SLIDE_OFF_SEED").ok();
    let first = first.and_then(|n| n.parse::<u64>().ok()).unwrap_or(0);
    let wrong: Vec<String> = (first..first + cases()).filter_map(wrong).collect();
    assert!(
        wrong.is_empty(),
        "{} wrong\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// Whether the carriage `car` on the ground part `base` is held, `+x` and `-x`, with either of the two
/// `ways` named first in its `rail`.
fn either_way(body: &str, ways: [&str; 2], members: &str) -> [[(Status, String); 2]; 2] {
    let of = |a: &str, b: &str| {
        let rail = format!("    rail({a}, {b}, -0.1mm, 0.1mm);\n");
        slides_off(&machine(&format!("{body}{rail}"), members), 0)
    };
    [of(ways[0], ways[1]), of(ways[1], ways[0])]
}

// Value: protects=the machine of issue #470: a stop that begins 0.1 mm beside the edge of a carriage
// that has 0.2 mm of play in its groove does not hold it, and the line says why; one that begins 1 mm
// farther in does; fails_when=a stop counts because the carriage meets it as it is drawn; why_new=the
// play in a groove was not looked at; seam=none; no_claim=none
#[test]
fn a_stop_within_the_play_of_a_groove_holds_nothing() {
    for (edge, held) in [(5.9, false), (4.9, true)] {
        let body = format!(
            "    let body = cut(slab(-70mm, 70mm, -20mm, 20mm, 0mm, 18mm), fuse(slab(-71mm, 71mm, -10.2mm, 10.2mm, 5mm, 12.2mm), slab(-71mm, 71mm, -6.2mm, 6.2mm, 12mm, 19mm)));
    let base = fuse(body, slab(-70mm, -60mm, -20mm, 20mm, 4mm, 18mm), slab(50mm, 60mm, {edge}mm, 20mm, 17mm, 30mm));
    let car = fuse(slab(-15mm, 15mm, -10mm, 10mm, 5.2mm, 12mm), slab(-15mm, 15mm, -6mm, 6mm, 6mm, 30mm));
"
        );
        let ways = [
            "provide(base.way, Fit { d: 6mm }, alongx(6mm, 30mm, -15mm, 0mm, 8mm))",
            "provide(car.body, Fit { d: 6.2mm }, alongx(6.2mm, 30mm, -15mm, 0mm, 8mm))",
        ];
        for [on, back] in either_way(&body, ways, "base, car") {
            assert_eq!(back.0, Pass, "{}", back.1);
            assert_eq!(
                on.0,
                if held { Pass } else { Indeterminate },
                "{edge}: {}",
                on.1
            );
            let why = "moved to the side it may pass that stop";
            assert_eq!(on.1.contains(why), !held, "{edge}: {}", on.1);
        }
    }
}

// Value: protects=the machines of issue #489: a sled that grips a T-bar, one with a closed bore round a
// flat bar and a ring on a round rod are held whichever side the `rail` names first, and not by a stop
// that they meet only after they have left the bar; fails_when=only a carriage that lies in its guide is
// found to be held, not one that goes round it, or a stop counts past the end of the bar; why_new=the
// capture was read one way round; seam=none; no_claim=none
#[test]
fn a_carriage_round_its_guide_is_held_whichever_side_is_named_first() {
    let grip = |to: f64| {
        format!("fuse(slab(0mm, 100mm, -20mm, 20mm, 0mm, 5mm), slab(0mm, {to}mm, -4mm, 4mm, 4mm, 10mm), slab(0mm, {to}mm, -8mm, 8mm, 10mm, 14mm), slab(0mm, 5mm, -20mm, 20mm, 4mm, 24mm), slab(100mm, 105mm, -20mm, 20mm, 0mm, 24mm))")
    };
    let flat = |to: f64| {
        format!("move(union(fuse(slab(-5mm, 0mm, -30mm, 30mm, -18mm, 42mm), slab(-1mm, {to}mm, -20mm, 20mm, 6mm, 18mm)), slab(105mm, 110mm, -30mm, 30mm, -18mm, 42mm)), 0mm, 0mm, 0mm)")
    };
    let round = |to: f64| {
        format!("move(union(fuse(slab(-5mm, 0mm, -30mm, 30mm, -18mm, 42mm), alongx(8mm, {to}mm, 0mm, 0mm, 12mm)), slab(105mm, 110mm, -30mm, 30mm, -18mm, 42mm)), 0mm, 0mm, 0mm)")
    };
    let sled = "cut(slab(10mm, 30mm, -14mm, 14mm, 6mm, 20mm), fuse(slab(5mm, 35mm, -4.6mm, 4.6mm, 5mm, 10mm), slab(5mm, 35mm, -8.6mm, 8.6mm, 9.4mm, 14.6mm)))";
    let bored = "cut(slab(10mm, 30mm, -25mm, 25mm, 1mm, 23mm), slab(5mm, 35mm, -20.3mm, 20.3mm, 5.7mm, 18.3mm))";
    let ring = "cut(alongx(20mm, 20mm, 10mm, 0mm, 12mm), alongx(8.4mm, 30mm, 5mm, 0mm, 12mm))";
    let guides: [(&dyn Fn(f64) -> String, &str); 3] =
        [(&grip, sled), (&flat, bored), (&round, ring)];
    for (guide, car) in guides {
        for (to, held) in [(98.0, true), (60.0, false)] {
            let body = format!("    let base = {};\n    let car = {car};\n", guide(to));
            let ways = [
                "provide(base.way, Fit { d: 8mm }, alongx(8mm, 1mm, 10mm, 0mm, 12mm))",
                "provide(car.body, Fit { d: 8.4mm }, alongx(8.4mm, 1mm, 10mm, 0mm, 12mm))",
            ];
            for [on, back] in either_way(&body, ways, "base, car") {
                assert_eq!(back.0, Pass, "{car}: {}", back.1);
                assert_eq!(on.0 == Pass, held, "{car} to {to}: {}", on.1);
            }
        }
    }
}

// Value: protects=a plate in one of two flat slots that are one room behind it is not held by the end of
// its own slot: it goes back, up, and out through the other one; it is held where that one ends too, and
// where the room behind does not reach it; fails_when=each way is asked by itself, from where the plate is
// drawn, though it comes back from the other one beside it (a false pass); why_new=the room that holds it
// was looked for one way at a time; seam=none; no_claim=none
#[test]
fn a_carriage_that_comes_back_beside_its_own_way_is_not_held_by_a_stop_in_it() {
    for (other, room, held) in [(61.0, 2.6, false), (30.0, 2.6, true), (61.0, 0.6, true)] {
        let slot = "-11.2mm, 11.2mm";
        let body = format!(
            "    let base = cut(slab(-64mm, 60mm, -15.2mm, 15.2mm, -4.6mm, 6.6mm), fuse(slab(-24.5mm, 30mm, {slot}, -0.6mm, 0.6mm), slab(-24.5mm, {other}mm, {slot}, 1.4mm, 2.6mm), slab(-60mm, -24mm, {slot}, -0.6mm, {room}mm)));
    let car = slab(-20mm, 0mm, -10mm, 10mm, -0.4mm, 0.4mm);
"
        );
        let ways = [
            "provide(base.way, Fit { d: 8mm }, alongx(8mm, 20mm, -20mm, 0mm, 0mm))",
            "provide(car.body, Fit { d: 8.4mm }, alongx(8.4mm, 20mm, -20mm, 0mm, 0mm))",
        ];
        for [on, back] in either_way(&body, ways, "base, car") {
            let both = on.0 == Pass && back.0 == Pass;
            assert_eq!(both, held, "{other} {room}: {} / {}", on.1, back.1);
        }
    }
}

// Value: protects=a sleeve on a square bar that has a hollow waist can turn by up to 10 degrees there, and
// a stop that its nose passes so holds nothing; on the straight bar the same stop holds it;
// fails_when=a guide that stops the turn is taken for one that leaves it free, because that is shown
// sooner, and the stop is asked as it is drawn (a false pass); why_new=the word of a `rail` was taken where
// its guide could have been read; seam=none; no_claim=a guide that lets a carriage turn by more than 32
// degrees
#[test]
fn a_guide_that_stops_the_turn_is_not_taken_for_one_that_leaves_it_free() {
    let hollow = [1.0, -1.0].map(|s: f64| {
        let at = 34.0 * s;
        format!("move(rotate(cylinder(60mm, 60mm, datum_z()), 1, 0, 0, 90deg), 21.5mm, 30mm, {at}mm), move(cylinder(60mm, 60mm, datum_z()), 21.5mm, {at}mm, -30mm)")
    });
    let bar = "slab(-40mm, 80mm, -5mm, 5mm, -5mm, 5mm)";
    let waist = format!("cut({bar}, union({}))", hollow.join(", "));
    for (bar, held) in [(bar, true), (&waist, false)] {
        let body = format!(
            "    let base = fuse({bar}, slab(-44mm, -38mm, -20mm, 24mm, -20mm, 20mm), slab(-44mm, 34mm, 20mm, 24mm, 9mm, 11.5mm), slab(32mm, 34mm, -0.2mm, 22mm, 9mm, 11.5mm));
    let sleeve = cut(slab(-10mm, -2mm, -8mm, 8mm, -8mm, 8mm), slab(-20mm, 5mm, -5.2mm, 5.2mm, -5.2mm, 5.2mm));
    let car = fuse(sleeve, slab(-10mm, -2mm, -8mm, -3mm, 7mm, 14mm), slab(-10mm, -2mm, -8mm, 1mm, 12.5mm, 14mm), slab(-10mm, 6mm, -1mm, 1mm, 12.5mm, 14mm), slab(5mm, 6mm, -1mm, 1mm, 9mm, 14mm));
"
        );
        let ways = [
            "provide(base.way, Fit { d: 8mm }, alongx(8mm, 20mm, -20mm, 0mm, 0mm))",
            "provide(car.body, Fit { d: 8.4mm }, alongx(8.4mm, 20mm, -20mm, 0mm, 0mm))",
        ];
        for [on, back] in either_way(&body, ways, "base, car") {
            assert_eq!(back.0, Pass, "{}", back.1);
            assert_eq!(on.0 == Pass, held, "{}", on.1);
        }
    }
}

// Value: protects=the flat carriages of issues #518 and #519 under the two lips of a room are held, with
// a keep-out 10 mm beside the frame and without, and one that the lips do not cover is not;
// fails_when=what is far from the guide, or how flat the carriage is, decides whether its guide is seen;
// why_new=the capture was looked for from a few points of the carriage; seam=none; no_claim=none
#[test]
fn a_flat_carriage_under_two_lips_is_held_beside_a_keep_out_too() {
    let keep_out = "    let room = reference(union(slab(-50mm, 150mm, 65mm, 70mm, 0mm, 60mm), slab(-50mm, 150mm, -70mm, -65mm, 0mm, 60mm)));
    attach(provide(base.q, Fit { d: 1mm }, mark(50mm, 0mm, 1mm)), provide(room.q, Fit { d: 1mm }, mark(50mm, 0mm, 1mm)));
";
    let machines: [(f64, f64, f64, bool); 4] = [
        (45.0, 4.0, 35.0, true),
        (45.0, 4.0, 45.3, false),
        (55.0, 3.0, 45.0, true),
        (55.0, 3.0, 55.3, false),
    ];
    for (wide, high, slot, held) in machines {
        let (out, room, neck) = (wide + 10.0, wide + 0.3, slot.min(wide - 10.0) - 0.5);
        let top = 5.6 + high;
        let end = "slab(95mm, 115mm, -150mm, 150mm, -1mm, 59mm)";
        let body = format!(
            "    let whole = cut(slab(0mm, 100mm, -{out}mm, {out}mm, 0mm, {}mm), union(slab(5mm, 95mm, -{room}mm, {room}mm, 5mm, {top}mm), slab(5mm, 95mm, -{slot}mm, {slot}mm, 5mm, 25mm)));
    let base = cut(whole, {end});
    let end = intersect(whole, {end});
    let car = fuse(slab(6mm, 26mm, -{wide}mm, {wide}mm, 5.3mm, {}mm), slab(6mm, 26mm, -{neck}mm, {neck}mm, 5.3mm, 20.3mm));
{}",
            top + 4.0,
            5.3 + high,
            glued("base", "end", 0, "95mm, 0mm, 2mm"),
        );
        let ways = [
            "provide(base.way, Fit { d: 90mm }, alongx(1mm, 1mm, 6mm, 30mm, 21mm))",
            "provide(car.body, Fit { d: 91mm }, alongx(1mm, 1mm, 6mm, 30mm, 21mm))",
        ];
        for (more, members) in [("", "base, car, end"), (keep_out, "base, car, end, room")] {
            let [first, second] = either_way(&format!("{body}{more}"), ways, members);
            for (verdict, why) in first.into_iter().chain(second) {
                assert_eq!(verdict == Pass, held, "{wide} x {high}, slot {slot}: {why}");
            }
        }
    }
}
