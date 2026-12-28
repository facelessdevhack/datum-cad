//! Machines at the edge of what the proof speaks of, and those a proof has taken for something
//! they are not: each has an answer that is known without it.

use super::*;

/// A joint between two members, its frame on each of them as given, bit by bit.
pub(super) struct Wire(
    pub(super) &'static str,
    pub(super) (usize, usize),
    pub(super) (Transform, Transform),
    pub(super) Option<(f64, f64)>,
);

/// A machine of `parts` members in the order given, `joints` between them.
pub(super) fn wired(parts: usize, joints: &[Wire]) -> Design {
    let names: Vec<String> = (0..parts).map(|k| format!("p{k}")).collect();
    let source: String = (joints.iter().enumerate())
        .map(|(k, Wire(kind, (a, b), _, range))| {
            let range = match (*kind, range) {
                ("pivot", None) => "",
                ("pivot", Some(_)) => ", -9deg, 9deg",
                _ => ", -9mm, 9mm",
            };
            format!(
                "    {kind}(provide(p{a}.a{k}, Seat {{ d: 1mm }}, o), \
                 provide(p{b}.b{k}, Seat {{ d: 1.2mm }}, o){range});\n"
            )
        })
        .collect();
    let mut d = design_of(&machine(
        &[("o", [0.0; 2], None)],
        &source,
        &names.join(", "),
    ));
    let ends: Vec<_> = (d.connectors.iter())
        .filter_map(|c| Some((c.kind.mech_joint()?, c.a, c.b)))
        .collect();
    for (j, a, b) in ends {
        let Wire(_, _, (fa, fb), range) = &joints[j];
        for (interface, f) in [(a, fa), (b, fb)] {
            let frame = d.interfaces[interface].frame.as_mut().expect("a frame");
            (frame.rot, frame.origin) = (f.rot, f.trans);
        }
        d.mech_joints[j].range = *range;
    }
    d
}

pub(super) fn turned(rot: [[f64; 3]; 3], trans: [f64; 3]) -> Transform {
    Transform { rot, trans }
}

/// Upright at a place in the plane, on both members.
fn up_at(x: f64, y: f64) -> (Transform, Transform) {
    let f = Transform::translation(x, y, 0.0);
    (f, f)
}

/// Z along X or along Y.
const TO_X: [[f64; 3]; 3] = [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
const TO_Y: [[f64; 3]; 3] = [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]];

fn along(rot: [[f64; 3]; 3], x: f64, y: f64) -> (Transform, Transform) {
    let f = turned(rot, [x, y, 0.0]);
    (f, f)
}

const FAR: Option<(f64, f64)> = Some((-9999.0, 9999.0));

/// A Scotch yoke: the yoke (1) on a rail along X, in it a shoe (2) on a rail along Y, held by the
/// pin of a crank (3) of `r` mm drawn at the angle `a`. The yoke stands at `r·cos`, the shoe at
/// `r·sin`.
fn yoke(r: f64, a: f64, shoe: Option<(f64, f64)>, crank: Option<(f64, f64)>) -> Design {
    let (x, y) = (r * a.cos(), r * a.sin());
    let joints = [
        Wire("rail", (0, 1), along(TO_X, x, 0.0), Some((-1e5, 1e5))),
        Wire(
            "rail",
            (1, 2),
            along(TO_Y, x, y),
            shoe.or(Some((-1e5, 1e5))),
        ),
        Wire("pivot", (0, 3), up_at(0.0, 0.0), crank),
        Wire("pivot", (2, 3), up_at(x, y), None),
    ];
    wired(4, &joints)
}

fn any(_: &Extent) -> bool {
    true
}

fn way_of<'a>(
    d: &'a Design,
    drive: (usize, (f64, f64)),
    held: &[(usize, f64)],
    work: usize,
) -> Result<Way<'a>, Stop> {
    Way::prove(d, &build_graph(d), drive, held, work)
}

// Value: protects=where a range stops the drive is told no nearer than it is, also where the drive hardly moves there; fails_when=how far it could still go is taken from its rate at the start; why_new=a crank of 8 km at its dead centre went on past a shown stop; seam=none; no_claim=none
#[test]
fn a_shown_stop_is_not_passed() {
    for (r, limit) in [(1e5, 1e-4), (100.0, 1e-3), (100.0, 0.3), (1.0, 0.02)] {
        let d = yoke(r, 0.0, None, Some((0.0, limit)));
        let way = way_of(&d, (0, (-r, 0.0)), &[], 4000).expect("closed as drawn");
        let (stop, end) = (way.low.expect("an end"), r * (limit.cos() - 1.0));
        assert!(
            stop.shown && stop.why == Why::PastRange(2),
            "{r} {limit}: {stop:?}"
        );
        // A joint is past its range from 1e-7 on.
        let last = r * ((limit + 1e-7).cos() - 1.0);
        let held = stop.after >= last - 1e-9 && stop.before <= end;
        assert!(
            held && stop.after - stop.before < 1e-4,
            "{r} {limit}: {stop:?}, true {end}"
        );
    }
}

// Value: protects=the same for a crank of 8 km, which is out of size: nothing is shown; fails_when=as above; why_new=as above; seam=none; no_claim=none
#[test]
fn a_stop_of_a_crank_out_of_size_is_not_shown() {
    let d = yoke(8_388_608.0, 0.0, None, Some((-6.5e-7, 6.5e-7)));
    let far = way_of(&d, (0, (-1e-5, 0.0)), &[], 4000).map(|w| w.low);
    assert!(
        !matches!(far, Ok(Some(s)) if s.shown && s.before > -1.51e-6),
        "{far:?}"
    );
}

// Value: protects=a machine drawn close beside a turning point is not said to go two ways; fails_when=a side that first has to go back counts as a way on and that is called shown; why_new=a way that needs the drive to fall back 5e-9 mm counted; seam=none; no_claim=it may stay undecided
#[test]
fn a_side_that_first_goes_back_is_no_second_way() {
    let d = yoke(100.0, 1e-5, None, None);
    let way = way_of(&d, (0, (-1.6e-5, 0.0)), &[], 4000).expect("closed as drawn");
    assert!(!way.low.is_some_and(|s| s.shown), "{:?}", way.low);
}

// Value: protects=two pins 9e-11 mm apart are two pins: what a bearing between them moves stays inside of the travel and of the distance; fails_when=one of them is taken away and nothing is said of what that moves; why_new=a parallelogram that small and a pin whose two axes do not quite meet were off by 5e-13 to 9e-12 mm; seam=none; no_claim=nothing below 1e-5 mm
#[test]
fn axes_that_nearly_meet_are_two_axes() {
    let e = 9e-11;
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("pivot", (0, 3), up_at(e, 0.0), None),
        Wire("pivot", (1, 2), up_at(1.0, 0.0), None),
        Wire("pivot", (3, 2), up_at(1.0 + e, 0.0), None),
    ];
    let d = wired(4, &joints);
    let mut way = way_of(&d, (0, (0.0, 0.1)), &[], 4000).expect("closed as drawn");
    let travel = way
        .travel(
            &at(0, 0.0, 0.0),
            &at(3, 1.0 + e, 0.0),
            [0.0, 1.0, 0.0],
            (0.0, 0.1),
            |_| true,
        )
        .expect("a travel");
    let want = 0.1_f64.sin();
    assert!(
        travel.whole.0 <= want && want <= travel.whole.1,
        "{travel:?} {want}"
    );
    // The driven crank turns about the place that is measured.
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("pivot", (0, 2), up_at(5e-11, 0.0), None),
        Wire("pivot", (1, 2), up_at(0.0, 0.0), None),
    ];
    let d = wired(3, &joints);
    let mut way = way_of(&d, (2, (0.0, 0.01)), &[], 4000).expect("closed as drawn");
    let o = [at(1, 0.0, 0.0), at(2, 0.0, 0.0)];
    let end = way
        .distance(&o[0], &o[1], (0.01, 0.01), any)
        .expect("a distance");
    assert_eq!(end.least.bound, 0.0, "{end:?}");
}

// Value: protects=a direction is a unit vector, and lengths whose squares are nothing are lengths; fails_when=a length is made of squares that fall to zero and the bound is below the value; why_new=1 mm was told as 0.5 mm and as 0.75 mm; seam=none; no_claim=none
#[test]
fn very_small_numbers_are_not_nothing() {
    let d = wired(2, &[Wire("rail", (0, 1), up_at(0.0, 0.0), FAR)]);
    let mut way = way_of(&d, (0, (0.0, 1.0)), &[], 4000).expect("a way");
    let tiny = way.distance(&at(1, 0.0, 0.0), &at(1, 1e-170, 0.0), (0.0, 1.0), any);
    assert!(tiny.expect("a distance").greatest.bound >= 1e-170);
    let o = at(0, 0.0, 0.0);
    for line in [
        [0.0, 0.0, 3.0 * 2f64.powi(-539)],
        [2f64.powi(-537), 2f64.powi(-538), 0.0],
        [0.0, 0.0, 1.0 + 1e-8],
        [0.0, 0.0, f64::NAN],
    ] {
        let told = way.travel(&o, &at(1, 0.0, 0.0), line, (0.0, 1.0), |_| true);
        assert!(told.is_err(), "{line:?}: {told:?}");
    }
    let told = way.travel(
        &o,
        &at(1, 0.0, 0.0),
        [0.0, 0.0, 1.0 + 1e-10],
        (0.0, 1.0),
        |_| true,
    );
    let whole = told.expect("a travel").whole;
    assert!(
        whole.0 <= 1.0 && whole.1 >= 1.0 && whole.1 < 1.0001,
        "{whole:?}"
    );
}

// Value: protects=a half turn is not less than pi; fails_when=the bound is cut at the number next to pi, which is below it; why_new=a limit of exactly that number passed; seam=none; no_claim=none
#[test]
fn a_half_turn_is_not_below_pi() {
    let d = wired(2, &[Wire("pivot", (0, 1), up_at(0.0, 0.0), None)]);
    let mut way = way_of(&d, (0, (3.0, 4.0)), &[], 4000).expect("a way");
    let turn = way.angle(&at(0, 0.0, 0.0), &at(1, 0.0, 0.0), (3.0, 4.0), any);
    let turn = turn.expect("an angle");
    assert!(
        turn.greatest.bound > PI && turn.least.bound <= TAU - 4.0,
        "{turn:?}"
    );
}

// Value: protects=a loop that locks the driven member ends its way, also when only that member is asked for; fails_when=loops the pair does not need are left out; why_new=a crank whose block leaves its guide by 2.4 mm and an arm on two bearings 10 mm apart were passed; seam=none; no_claim=none
#[test]
fn a_loop_that_holds_the_driven_member_counts() {
    let (x, y) = (30.0 * 0.4_f64.cos(), -30.0 * 0.4_f64.sin());
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("rail", (0, 2), along(TO_X, x, y), FAR),
        Wire("pivot", (2, 1), up_at(x, y), None),
    ];
    let guided = wired(3, &joints);
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("pivot", (0, 1), up_at(10.0, 0.0), None),
    ];
    let locked = wired(2, &joints);
    for (d, to) in [(&guided, 0.8), (&locked, PI / 2.0)] {
        let way = way_of(d, (0, (0.0, to)), &[], 4000).expect("closed as drawn");
        let stop = way.high.expect("an end");
        assert!(matches!(stop.why, Why::Open(_)) && stop.shown, "{stop:?}");
        assert!(stop.before < 2e-3, "{stop:?}");
    }
}

// Value: protects=a loop is closed where datum calls it closed: by the length of the gap, not by its parts; fails_when=each part is held against the limit alone; why_new=two parts of 0.8 um passed for 1.13 um; seam=none; no_claim=none
#[test]
fn a_gap_is_measured_by_its_length() {
    let s = 8e-5_f64;
    let c = (1.0 - 2.0 * s * s).sqrt();
    // Third column along (s, s, c).
    let n = (c * c + s * s).sqrt();
    let x = [c / n, 0.0, -s / n];
    let y = [-s * s / n, (s * s + c * c) / n, -s * c / n];
    let lean = turned(
        [[x[0], y[0], s], [x[1], y[1], s], [x[2], y[2], c]],
        [0.0; 3],
    );
    let joints = [
        Wire("rail", (0, 1), (lean, lean), FAR),
        Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
    ];
    let rails = wired(2, &joints);
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("rail", (0, 2), up_at(0.0, 0.0), FAR),
        Wire("pivot", (1, 2), up_at(1.0, -1.0), None),
    ];
    let crank = wired(3, &joints);
    let ends = [1e-3 / (2f64.sqrt() * s), 1e-3 / 2f64.sqrt()];
    for ((d, to), end) in [(&rails, 10.0), (&crank, 0.0008)].into_iter().zip(ends) {
        let way = way_of(d, (0, (0.0, to)), &[], 4000).expect("closed as drawn");
        let stop = way.high.expect("an end");
        assert!(matches!(stop.why, Why::Open(_)), "{stop:?}");
        assert!(
            stop.after <= end * 1.0001 && stop.before >= end * 0.9,
            "{stop:?} {end}"
        );
    }
}

// Value: protects=a rail whose two frames are half a turn apart is not closed; fails_when=only what a turn moves crosswise is looked at, which is nothing at 180 degrees; why_new=two such rails passed; seam=none; no_claim=none
#[test]
fn half_a_turn_apart_is_not_closed() {
    let still = Transform::IDENTITY;
    let half = [
        [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
        [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
    ];
    for rot in half {
        for driven in [0, 1] {
            let joints = [
                Wire("rail", (0, 1), (still, still), FAR),
                Wire("rail", (0, 1), (still, turned(rot, [0.0; 3])), FAR),
            ];
            let d = wired(2, &joints);
            let stop = way_of(&d, (driven, (0.0, 1.0)), &[], 4000).map(|_| ());
            let open = matches!(stop, Err(s) if matches!(s.why, Why::Open(_)) && s.shown);
            assert!(open, "{stop:?}");
        }
    }
}

// Value: protects=rounding alone shows no loop open, and beyond 100 m nothing is said; fails_when=the far end of an enclosure is taken for a proof; why_new=two exactly parallel rails were called open; seam=none; no_claim=none
#[test]
fn rounding_opens_no_loop() {
    for far in [2f64.powi(38), 2e11, 1e5, 12.0] {
        let joints = [
            Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
            Wire("rail", (0, 1), up_at(far, 0.0), FAR),
        ];
        let d = wired(2, &joints);
        match way_of(&d, (1, (0.0, 1.0)), &[], 4000) {
            Ok(way) => assert_eq!((way.low, way.high), (None, None), "{far}"),
            Err(stop) => assert!(far > 1e5 && !stop.shown, "{far}: {stop:?}"),
        }
    }
}

// Value: protects=where the gap is shared out among all equations the travel still holds the solved pose; fails_when=the travel is that of the equations solved for alone; why_new=6.4e-7 mm was told as 1e-6; seam=none; no_claim=none
#[test]
fn a_shared_gap_is_inside_of_the_travel() {
    let lean = turned(
        [[0.8, 0.0, 0.6], [0.0, 1.0, 0.0], [-0.6, 0.0, 0.8]],
        [0.0; 3],
    );
    let joints = [
        Wire("rail", (0, 1), (lean, lean), FAR),
        Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
    ];
    let d = wired(2, &joints);
    let to = 8e-7;
    let mut way = way_of(&d, (1, (0.0, to)), &[], 4000).expect("closed as drawn");
    let o = [at(0, 0.0, 0.0), at(1, 0.0, 0.0)];
    let travel = way.travel(&o[0], &o[1], [0.6, 0.0, 0.8], (0.0, to), |_| true);
    let whole = travel.expect("a travel").whole;
    assert!(whole.0 <= 0.8 * to && 0.8 * to <= whole.1, "{whole:?}");
}

// Value: protects=a stop between the drawing and the interval asked for ends the way there, for the drive and for a held one, and takes part in which way is gone; fails_when=ranges count in the interval alone; why_new=a shoe with 5 mm of room was led 20 mm out and back, and two elbows were seen where the range leaves one; seam=none; no_claim=none
#[test]
fn stops_on_the_way_to_the_interval_count() {
    let d = yoke(20.0, 0.0, Some((-5.0, 5.0)), None);
    let end = 0.25_f64.asin();
    let stop = way_of(&d, (2, (PI, PI + 0.02)), &[], 4000).map(|_| ());
    let stop = stop.expect_err("a stop");
    assert!(stop.why == Why::PastRange(1) && stop.shown, "{stop:?}");
    assert!(stop.after <= end && end <= stop.before && stop.before < end + 1e-4);
    let mut joints = vec![Wire("pivot", (0, 4), up_at(-50.0, 0.0), None)];
    let (r, shoe) = (20.0, Some((-5.0, 5.0)));
    joints.extend([
        Wire("rail", (0, 1), along(TO_X, r, 0.0), FAR),
        Wire("rail", (1, 2), along(TO_Y, r, 0.0), shoe),
        Wire("pivot", (0, 3), up_at(0.0, 0.0), None),
        Wire("pivot", (2, 3), up_at(r, 0.0), None),
    ]);
    let d = wired(5, &joints);
    let stop = way_of(&d, (0, (0.0, 1.0)), &[(3, PI)], 4000).map(|_| ());
    let stop = stop.expect_err("a stop");
    assert!(stop.why == Why::PastRange(2) && stop.shown, "{stop:?}");
    assert!(stop.after <= end / PI && end / PI <= stop.before);
    // Stretched out, driven by the slider: the crank's range leaves one elbow.
    let joints = [
        Wire("rail", (0, 3), along(TO_X, 70.0, 0.0), Some((-200.0, 9.0))),
        Wire("pivot", (0, 1), up_at(0.0, 0.0), Some((0.0, 30.0 * DEG))),
        Wire("pivot", (1, 2), up_at(20.0, 0.0), None),
        Wire("pivot", (3, 2), up_at(70.0, 0.0), None),
    ];
    let d = wired(4, &joints);
    let mut way = way_of(&d, (0, (-3.0, -1.0)), &[], 4000).expect("a way");
    assert_eq!(
        (way.low, way.high, way.covers()),
        (None, None, Some((-3.0, -1.0)))
    );
    let turn = way.angle(&at(0, 0.0, 0.0), &at(1, 0.0, 0.0), (-3.0, -3.0), any);
    // cos of the crank at 67 mm.
    let want = ((400.0 + 67.0 * 67.0 - 2500.0) / (2.0 * 20.0 * 67.0_f64)).acos();
    let turn = turn.expect("an angle");
    assert!(turn.least.bound <= want && want <= turn.greatest.bound && turn.greatest.bound < 0.53);
}

// Value: protects=a joint that stands past its range as drawn ends the way there; fails_when=it is let be on the way to the interval; why_new=ranges did not count there; seam=none; no_claim=none
#[test]
fn a_machine_drawn_past_a_stop_goes_nowhere() {
    let d = yoke(20.0, 0.0, Some((1.0, 5.0)), None);
    let stop = way_of(&d, (2, (0.1, 0.2)), &[], 4000).map(|_| ());
    let stop = stop.expect_err("a stop");
    assert_eq!(
        (stop.why, stop.after, stop.shown),
        (Why::PastRange(1), 0.0, true)
    );
}

// Value: protects=a bearing with room for a full turn is never past it and any other is read as datum reads it, a full turn on; fails_when=a turn that is counted on is held against a range that is not; why_new=a legal pose at 190 degrees was called past the range, shown; seam=none; no_claim=none
#[test]
fn a_full_turn_of_room_is_never_past() {
    let two = |room: f64| {
        let joints = [
            Wire("pivot", (0, 1), up_at(0.0, 0.0), Some((-room, room))),
            Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        ];
        wired(2, &joints)
    };
    let d = two(PI);
    for to in [190.0 * DEG, 4.0, 3.0 * TAU] {
        let way = way_of(&d, (1, (-to, to)), &[], 4000).expect("closed as drawn");
        assert_eq!((way.low, way.high), (None, None), "{to}");
    }
    let room = 170.0 * DEG;
    let d = two(room);
    let way = way_of(&d, (1, (0.0, TAU)), &[], 4000).expect("closed as drawn");
    let stop = way.high.expect("an end");
    assert!(stop.why == Why::PastRange(0) && stop.shown, "{stop:?}");
    assert!(stop.after <= room + 1e-6 && room <= stop.before && stop.before < room + 1e-4);
}

// Value: protects=what is shown stays shown when the work runs out behind it; fails_when=running out of work is told instead; why_new=a proven gap of 12 um was lost; seam=none; no_claim=none
#[test]
fn what_is_shown_outlives_the_work() {
    let (x, y) = (30.0 * 0.4_f64.cos(), -30.0 * 0.4_f64.sin());
    let joints = [
        Wire("pivot", (0, 1), up_at(0.0, 0.0), None),
        Wire("rail", (0, 2), along(TO_X, x, y), FAR),
        Wire("pivot", (2, 1), up_at(x, y), None),
    ];
    let d = wired(3, &joints);
    for work in [2, 3, 5] {
        let way = way_of(&d, (0, (0.0, 0.008)), &[], work).expect("closed as drawn");
        let stop = way.high.expect("an end");
        assert!(
            matches!(stop.why, Why::Open(_)) && stop.shown,
            "{work}: {stop:?}"
        );
        assert!(stop.before <= 0.001 + 1e-5, "{stop:?}");
    }
}

// Value: protects=a point a free pin can turn back a little is not told to go one way only by less than that; fails_when=what a free joint adds is left out of the travel; why_new=2e-10 mm went missing; seam=none; no_claim=nothing below 1e-5 mm
#[test]
fn a_free_pin_adds_to_the_travel() {
    let joints = [
        Wire("rail", (0, 1), along(TO_X, 0.0, 0.0), FAR),
        Wire("pivot", (1, 2), up_at(0.0, 0.0), None),
    ];
    let d = wired(3, &joints);
    let mut way = way_of(&d, (0, (0.0, 1e-11)), &[], 4000).expect("a way");
    let line = [1.0, 0.0, 0.0];
    let travel = way.travel(
        &at(0, 0.0, 0.0),
        &at(2, 1e-10, 0.0),
        line,
        (0.0, 1e-11),
        |_| true,
    );
    assert!(travel.expect("a travel").back.1 >= 1.9e-10);
}

// Value: protects=a knob that turns freely is not given a place, also not its distance from its own axis, which is always the same; fails_when=it is given one that is wrong; why_new=what may stay undecided is written down; seam=none; no_claim=that distance could be told
#[test]
fn a_free_knob_stays_undecided() {
    let joints = [
        Wire("rail", (0, 1), along(TO_X, 0.0, 0.0), FAR),
        Wire("pivot", (0, 2), up_at(0.0, 0.0), None),
    ];
    let d = wired(3, &joints);
    let mut way = way_of(&d, (0, (0.0, 1.0)), &[], 4000).expect("a way");
    let told = way.distance(&at(0, 0.0, 0.0), &at(2, 10.0, 0.0), (0.0, 1.0), any);
    assert_eq!(told, Err(Why::Loose(1)));
}

// Value: protects=no more positions are solved than allowed, the cuts of a window included, however often it is asked; fails_when=a solve is not counted or not asked for; why_new=four were solved where two were allowed; seam=none; no_claim=none
#[test]
fn the_work_is_kept_to() {
    let d = wired(2, &[Wire("rail", (0, 1), up_at(0.0, 0.0), FAR)]);
    for work in 0..6 {
        let mut way = match way_of(&d, (0, (0.0, 10.0)), &[], work) {
            Ok(way) => way,
            Err(stop) => {
                assert!(work == 0 && stop.why == Why::OutOfWork, "{stop:?}");
                continue;
            }
        };
        let o = [at(0, 0.0, 0.0), at(1, 0.0, 0.0)];
        for _ in 0..3 {
            let told = way.distance(&o[0], &o[1], (2.0, 8.0), |_| false);
            assert!(told.is_ok() || told == Err(Why::OutOfWork), "{told:?}");
            assert!(way.solved() <= work, "{} of {work}", way.solved());
        }
    }
}

// Value: protects=a measurement over a part of the way takes nothing from beside it, its ends included; fails_when=a piece that only touches the window counts; why_new=2 mm were told for 1; seam=none; no_claim=none
#[test]
fn a_window_takes_nothing_from_outside() {
    let d = wired(2, &[Wire("rail", (0, 1), up_at(0.0, 0.0), FAR)]);
    let mut way = way_of(&d, (0, (-1.0, 1.0)), &[], 4000).expect("a way");
    let o = [at(0, 0.0, 0.0), at(1, 0.0, 0.0)];
    for (lo, hi) in [
        (0.0, 1.0),
        (-1.0, 0.0),
        (-0.3, 0.0),
        (0.0, 0.25),
        (-0.5, 0.5),
        (0.0, 0.0),
        (0.4, 0.4),
    ] {
        let line = [0.0, 0.0, 1.0];
        let travel = way
            .travel(&o[0], &o[1], line, (lo, hi), |_| true)
            .expect("a travel");
        for (told, true_) in [
            (travel.whole, hi - lo),
            (travel.on, hi - lo),
            (travel.back, 0.0),
        ] {
            let close = told.0 <= true_ && true_ <= told.1 && told.1 - told.0 < 1e-4;
            assert!(close, "{lo} {hi}: {travel:?}");
        }
        let far = way
            .distance(&o[0], &o[1], (lo, hi), any)
            .expect("a distance");
        let most = lo.abs().max(hi.abs());
        assert!(
            (far.greatest.bound - most).abs() < 1e-4 && far.greatest.seen <= most,
            "{far:?}"
        );
    }
}

// Value: protects=a way too short to be cut is one step; fails_when=a step that does not move is taken again and again; why_new=it ate a billion positions; seam=none; no_claim=none
#[test]
fn a_step_that_does_not_move_ends_the_work() {
    let joints = [
        Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
        Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
    ];
    let d = wired(2, &joints);
    for to in [f64::from_bits(1), 1e-300, 1e-20, 1e-12] {
        let way = way_of(&d, (1, (0.0, to)), &[], 4000).expect("closed as drawn");
        assert_eq!((way.high, way.covers()), (None, Some((0.0, to))));
        assert!(way.solved() < 20, "{} for {to}", way.solved());
    }
}

// Value: protects=the proof speaks of machines up to 100 m and 100 turns and says so beyond; fails_when=its margins are used where they do not hold; why_new=they were argued without a size; seam=none; no_claim=none
#[test]
fn beyond_its_size_nothing_is_said() {
    let rails = |far: f64, range: f64| {
        let joints = [
            Wire("rail", (0, 1), up_at(0.0, 0.0), FAR),
            Wire("rail", (0, 1), up_at(far, 0.0), Some((-range, range))),
        ];
        wired(2, &joints)
    };
    let (small, long, wide) = (rails(1.0, 1e5), rails(1.1e5, 9.0), rails(1.0, 1.1e5));
    assert!(way_of(&small, (0, (0.0, 1e5)), &[], 4000).is_ok_and(|w| w.high.is_none()));
    for (d, to) in [(&long, 1.0), (&wide, 1.0), (&small, 1.1e5)] {
        let stop = way_of(d, (0, (0.0, to)), &[], 4000).map(|_| ());
        assert!(
            matches!(stop, Err(s) if s.why == Why::Beyond && !s.shown),
            "{stop:?}"
        );
    }
    let d = wired(2, &[Wire("pivot", (0, 1), up_at(0.0, 0.0), None)]);
    assert!(way_of(&d, (0, (0.0, 100.0 * TAU)), &[], 4000).is_ok());
    assert!(way_of(&d, (0, (0.0, 101.0 * TAU)), &[], 4000).is_err());
}

// Value: protects=a held rail that closes a loop is never called shown open where datum still takes
// it for closed: 0.0009 mm across it and along it each; fails_when=both are put together again.
#[test]
fn a_held_rail_that_closes_a_loop_is_not_shown_open() {
    let marks = [
        ("o", [0.0; 2], Some(0.0)),
        ("p", [10.0, 0.0], Some(PI / 4.0)),
    ];
    let joints = joint("rail", "base", "cart", "o", ", 0mm, 1mm")
        + &joint("rail", "base", "cart", "p", ", 0mm - 1mm, 1mm, 0mm");
    let design = design_of(&machine(&marks, &joints, "base, cart"));
    let graph = build_graph(&design);
    let way = Way::prove(&design, &graph, (0, (0.0, 0.00128)), &[(1, 0.0)], 4000);
    let way = way.unwrap_or_else(|s| panic!("{s:?}"));
    assert!(way.high.is_some_and(|s| !s.shown), "{:?}", way.high);
}
