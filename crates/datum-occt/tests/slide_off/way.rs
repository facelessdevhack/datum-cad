//! What a carriage gets past on its way by going back, or by turning where its guide is thinner.

use super::play::{either_way, SURE_MM};
use super::*;

const WAYS: [&str; 2] = [
    "provide(base.way, Fit { d: 8mm }, alongx(8mm, 20mm, -20mm, 0mm, 0mm))",
    "provide(car.body, Fit { d: 8.4mm }, alongx(8.4mm, 20mm, -20mm, 0mm, 0mm))",
];

/// The verdicts of the machine `body` for `+x` and `-x`; they are the same whichever side of its `rail`
/// is named first.
fn verdicts(body: &str) -> [(Status, String); 2] {
    let [first, second] = either_way(body, WAYS, "base, car");
    let of = |v: &[(Status, String); 2]| [v[0].0, v[1].0];
    assert_eq!(of(&first), of(&second), "{first:?} / {second:?}\n{body}");
    first
}

/// A plate in the lower of two flat slots that end in one room behind it. Whether it can go back, up and
/// out through the other one, and the machine.
fn two_slots(r: &mut Random) -> (bool, String) {
    let (long, thick, wide) = (r.mm(8.0, 25.0), r.mm(0.3, 1.5), r.mm(3.0, 12.0));
    let (up, side, web) = (r.mm(0.05, 0.3), r.mm(0.05, 2.0), r.mm(0.3, 1.5));
    let (low, y) = (0.5 * thick + up, wide + side);
    let over = low + web;
    let top = over + thick + 2.0 * up;
    let room = -long - r.mm(0.5, 6.0);
    let rear = room - long - r.mm(0.5, 8.0);
    let front = r.mm(3.0, 30.0);
    let end = front + r.mm(2.0, 10.0);
    // (Its other slot ends as its own does, or the room behind does not reach it.)
    let (shut, apart) = (r.one_in(5), r.one_in(5));
    let far = if shut { front } else { end + 1.0 };
    let high = if apart { low } else { top };
    let half = 0.5 * thick;
    let body = format!(
        "    let base = cut(slab({:.3}mm, {end:.3}mm, -{out:.3}mm, {out:.3}mm, -{:.3}mm, {:.3}mm), fuse(slab({:.3}mm, {front:.3}mm, -{y:.3}mm, {y:.3}mm, -{low:.3}mm, {low:.3}mm), slab({:.3}mm, {far:.3}mm, -{y:.3}mm, {y:.3}mm, {over:.3}mm, {top:.3}mm), slab({rear:.3}mm, {room:.3}mm, -{y:.3}mm, {y:.3}mm, -{low:.3}mm, {high:.3}mm)));
    let car = slab(-{long:.3}mm, 0mm, -{wide:.3}mm, {wide:.3}mm, -{half:.3}mm, {half:.3}mm);
",
        rear - 3.0,
        low + 3.0,
        top + 3.0,
        room - 0.2,
        room - 0.2,
        out = y + 3.0,
    );
    (!shut && !apart, body)
}

/// A sleeve on a bar that has a round hollow in each side, and a stop that its short nose comes to there.
struct Hollow {
    /// The bar: half as wide and half as high.
    bar: [f64; 2],
    /// The hollow: how deep, its radius, and where its middle lies on the way.
    deep: f64,
    radius: f64,
    at: f64,
    /// The sleeve: how much larger its hole is to each side, and how long it is.
    play: f64,
    long: f64,
    /// How far the stop reaches over the nose, how thick it is, and how thick the nose.
    over: f64,
    stop: f64,
    nose: f64,
}

/// Where the nose begins its way and the stop, and how thick the sleeve is.
const NOSE: f64 = 6.0;
const STOP: f64 = 32.0;
const WALL: f64 = 3.0;

impl Hollow {
    fn random(r: &mut Random) -> Hollow {
        let wide = r.mm(3.0, 7.0);
        let high = if r.one_in(2) { wide } else { r.mm(3.0, 7.0) };
        let deep = r.mm(0.2, 0.5 * wide.min(high));
        let mut hollow = Hollow {
            bar: [wide, high],
            deep: if r.one_in(4) { 0.0 } else { deep },
            radius: r.mm(12.0, 60.0),
            at: r.mm(16.0, 27.0),
            play: r.mm(0.05, 0.4),
            long: r.mm(4.0, 11.0),
            over: r.mm(0.2, 1.95),
            stop: r.mm(1.0, 3.0),
            nose: r.mm(0.5, 1.5),
        };
        // (Nowhere may it turn by 20 degrees: farther than that is not always seen to end.)
        while hollow
            .room(hollow.at, 20.0_f64.to_radians())
            .iter()
            .all(|r| *r > 0.0)
        {
            hollow.deep *= 0.9;
        }
        hollow
    }

    /// The bar, half as wide and half as high, where it is thickest under the sleeve with its middle at
    /// `middle`.
    fn under(&self, middle: f64) -> [f64; 2] {
        let off = ((middle - self.at).abs() + 0.5 * self.long).min(self.radius);
        let rise = self.radius - (self.radius.powi(2) - off.powi(2)).sqrt();
        self.bar.map(|b| b - (self.deep - rise).max(0.0))
    }

    /// How far (mm) the sleeve turned by `turn` can move to the side and up there, negative where it does
    /// not go on the bar.
    fn room(&self, middle: f64, turn: f64) -> [f64; 2] {
        let (bar, (s, c)) = (self.under(middle), turn.sin_cos());
        [0, 1].map(|i| self.bar[i] + self.play - bar[i] * c - bar[1 - i] * s)
    }

    /// The top of the sleeve.
    fn top(&self) -> f64 {
        self.bar[1] + self.play + WALL
    }

    /// Whether the nose can pass a stop that reaches over it by `over`: at some turn and place that the
    /// thickest piece of bar under the sleeve leaves it all the while, and on the way there.
    fn passes(&self, over: f64) -> bool {
        // (Where the middle of the sleeve is when the nose comes to the stop, and when it is past.)
        let (from, to) = (STOP - 2.0 * NOSE, STOP + self.stop + self.nose - 2.0 * NOSE);
        let far = |s: &f64| (s - self.at).abs();
        let thick = if far(&from) > far(&to) { from } else { to };
        let bar = self.under(thick);
        let hole = self.bar.map(|b| b + self.play);
        // (The side of the nose that is nearest to the stop.)
        let nose = [1.0, 6.0].map(|up| [1.0, self.top() + up]);
        let stop = [1.0 - over, self.top() + 1.0, self.top() + 3.5];
        let free = |turn: f64, y: f64, z: f64| {
            let (s, c) = turn.sin_cos();
            // (The bar seen from the sleeve.)
            let within = [[1.0, 1.0], [-1.0, 1.0], [1.0, -1.0], [-1.0, -1.0]]
                .iter()
                .all(|k| {
                    let p = [k[0] * bar[0] - y, k[1] * bar[1] - z];
                    (p[0] * c + p[1] * s).abs() <= hole[0] && (p[1] * c - p[0] * s).abs() <= hole[1]
                });
            // (What of the right side of the nose is as high as the stop.)
            let at = |p: [f64; 2]| [y + p[0] * c - p[1] * s, z + p[0] * s + p[1] * c];
            let [a, b] = nose.map(at);
            let level =
                |h: f64| a[0] + (b[0] - a[0]) * ((h - a[1]) / (b[1] - a[1])).clamp(0.0, 1.0);
            (within, level(stop[1]).max(level(stop[2])) <= stop[0])
        };
        (0..=160).any(|k| {
            let turn = f64::from(k) * 0.25_f64.to_radians();
            let room = self.room(thick, turn);
            [-1.0, 0.0, 1.0].iter().any(|up| {
                let place = [
                    turn,
                    -0.999 * room[0].max(0.0),
                    0.999 * up * room[1].max(0.0),
                ];
                let there = |t: f64| free(place[0] * t, place[1] * t, place[2] * t);
                there(1.0).1 && (0..=40).all(|t| there(f64::from(t) / 40.0).0)
            })
        })
    }

    fn body(&self) -> String {
        let [wide, high] = self.bar;
        let mut bar =
            format!("slab(-40mm, 80mm, -{wide:.3}mm, {wide:.3}mm, -{high:.3}mm, {high:.3}mm)");
        if self.deep > 0.0 {
            let (d, x) = (2.0 * self.radius, self.at);
            let hollow = [1.0, -1.0].map(|side| {
                let [y, z] = self.bar.map(|b| side * (b + self.radius - self.deep));
                format!("move(rotate(cylinder({d:.3}mm, 60mm, datum_z()), 1, 0, 0, 90deg), {x:.3}mm, 30mm, {z:.3}mm), move(cylinder({d:.3}mm, 60mm, datum_z()), {x:.3}mm, {y:.3}mm, -30mm)")
            });
            bar = format!("cut({bar}, union({}))", hollow.join(", "));
        }
        let [y, z] = self.bar.map(|b| b + self.play);
        let (out, top) = (y + WALL, self.top());
        let (a, b) = (-NOSE - 0.5 * self.long, -NOSE + 0.5 * self.long);
        let (low, high) = (top + 1.0, top + 3.5);
        let end = STOP + self.stop;
        format!(
            "    let base = fuse({bar}, slab(-44mm, -38mm, -30mm, 34mm, -30mm, 30mm), slab(-44mm, {end:.3}mm, 30mm, 34mm, {low:.3}mm, {high:.3}mm), slab({STOP}mm, {end:.3}mm, {:.3}mm, 32mm, {low:.3}mm, {high:.3}mm));
    let sleeve = cut(slab({a:.3}mm, {b:.3}mm, -{out:.3}mm, {out:.3}mm, -{top:.3}mm, {top:.3}mm), slab(-20mm, 5mm, -{y:.3}mm, {y:.3}mm, -{z:.3}mm, {z:.3}mm));
    let car = fuse(sleeve, slab({a:.3}mm, {b:.3}mm, -{out:.3}mm, -3mm, {:.3}mm, {beam:.3}mm), slab({a:.3}mm, {b:.3}mm, -{out:.3}mm, 1mm, {under:.3}mm, {beam:.3}mm), slab({a:.3}mm, {NOSE}mm, -1mm, 1mm, {under:.3}mm, {beam:.3}mm), slab({:.3}mm, {NOSE}mm, -1mm, 1mm, {low:.3}mm, {beam:.3}mm));
",
            1.0 - self.over,
            top - 1.0,
            NOSE - self.nose,
            under = top + 4.5,
            beam = top + 6.0,
        )
    }
}

// Value: protects=a plate that can go back to where two slots are one room and come out through the other
// one is not held by both ends, and a sleeve whose nose passes the stop turned and moved in the thin place
// of its bar is not held there, for random slots, bars and stops; one on a straight bar is held by a stop
// that it cannot pass, and which side of the `rail` is named first changes nothing; fails_when=each way is
// asked by itself from where the carriage is drawn, or a guide that stops the turn is taken for one that
// leaves it free (false passes); why_new=the random carriages had a guide that is one all along; seam=none;
// no_claim=that a carriage is decided which can go back to a wider place, or whose bar has a hollow; a bar
// that lets its sleeve turn by more than 20 degrees
#[test]
fn a_carriage_that_goes_back_or_turns_in_a_thin_place_is_held_only_where_it_cannot_pass() {
    let first = std::env::var("DATUM_SLIDE_OFF_SEED").ok();
    let first = first.and_then(|n| n.parse::<u64>().ok()).unwrap_or(0);
    for seed in first..first + cases() {
        let r = &mut Random(seed * 7919 + 5);
        if seed % 2 == 0 {
            let (leaves, body) = two_slots(r);
            let said = verdicts(&body);
            let held = said.iter().all(|s| s.0 == Pass);
            println!(
                "slots {seed}: leaves {leaves}: {:?} {:?}",
                said[0].0, said[1].0
            );
            assert!(!(leaves && held), "{seed}: {said:?}\n{body}");
            assert!(
                leaves || said.iter().all(|s| s.0 != Fail),
                "{seed}: {said:?}\n{body}"
            );
            continue;
        }
        let h = Hollow::random(r);
        let (passes, body) = (h.passes(h.over), h.body());
        let [on, back] = verdicts(&body);
        println!(
            "hollow {seed}: {} deep, passes {passes}: {:?}",
            h.deep, on.0
        );
        assert_eq!(back.0, Pass, "{seed}: {}\n{body}", back.1);
        assert!(!(passes && on.0 == Pass), "{seed}: {}\n{body}", on.1);
        let sure = h.deep == 0.0 && !h.passes(h.over - SURE_MM);
        assert!(!sure || on.0 == Pass, "{seed}: {}\n{body}", on.1);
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
        for [on, back] in either_way(&body, WAYS, "base, car") {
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
        for [on, back] in either_way(&body, WAYS, "base, car") {
            assert_eq!(back.0, Pass, "{}", back.1);
            assert_eq!(on.0 == Pass, held, "{}", on.1);
        }
    }
}
