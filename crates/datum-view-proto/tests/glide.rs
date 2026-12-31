use datum_view_proto::{Arrangement, GlideLink, Moved, Pose};

const Z: [f64; 3] = [0., 0., 1.];

fn moved(node: u32, pose: Pose) -> Moved {
    Moved { node, pose }
}

fn at(a: &Arrangement, node: u32, point: [f64; 3]) -> [f64; 3] {
    a.pose(node).copied().unwrap_or(Pose::STILL).point(point)
}

fn close(a: [f64; 3], b: [f64; 3]) {
    for (x, y) in a.into_iter().zip(b) {
        assert!((x - y).abs() < 1e-9, "{a:?} != {b:?}");
    }
}

#[test]
fn rack_glide_keeps_the_bore_on_the_post_573() {
    let origin = [260., 0., 5.];
    let home = Arrangement::default();
    let shift = [6., 0., 0.];
    let pinion = Pose::about(origin, Pose::turned([0., 0., 1.]).turn, shift);
    let goal = Arrangement {
        moved: vec![moved(2, Pose::shifted(shift)), moved(3, pinion)],
        ..Default::default()
    };
    let links = [GlideLink {
        parent: 2,
        node: 3,
        origin,
        axis: Z,
    }];
    let links = || links.iter().zip([1.0]);
    for i in 0..=10 {
        let t = i as f64 / 10.;
        let pose = home.toward_linked(&goal, t, links());
        close(at(&pose, 3, origin), [260. + 6. * t, 0., 5.]);
        close(at(&pose, 3, origin), at(&pose, 2, origin));
        close(
            at(&pose, 3, [266., 0., 5.]),
            [260. + 6. * t + 6. * t.cos(), 6. * t.sin(), 5.],
        );
    }
}

#[test]
fn nested_pivots_and_rigid_children_follow_an_interrupted_glide() {
    let origin = [110., -37., 4.];
    let stud = [123., -37., 4.];
    let carrier = Pose::about(origin, Pose::turned([0., 0., 1.2]).turn, [7., -3., 0.]);
    let planet = Pose::about(stud, Pose::turned([0., 0., -2.]).turn, [0.; 3]).then(&carrier);
    let goal = Arrangement {
        moved: vec![moved(1, planet), moved(2, planet), moved(3, carrier)],
        ..Default::default()
    };
    let links = [
        GlideLink {
            parent: 0,
            node: 3,
            origin,
            axis: Z,
        },
        GlideLink {
            parent: 3,
            node: 2,
            origin: stud,
            axis: Z,
        },
        GlideLink {
            parent: 2,
            node: 1,
            origin: [0.; 3],
            axis: Z,
        },
    ];
    // Nobody says how far they turn: the shorter way round.
    let links = || links.iter().zip([0.0; 3]);
    let home = Arrangement::default();
    let mid = home.toward_linked(&goal, 0.6, links());
    for pose in [mid.clone(), mid.toward_linked(&home, 0.5, links())] {
        close(at(&pose, 2, stud), at(&pose, 3, stud));
        close(at(&pose, 1, origin), at(&pose, 2, origin));
    }
}

/// A wheel of 6 mm pitch radius on a post at X = 260 mm that rolls on a rack: `s` mm on, it has turned `s / 6` rad.
fn rolled(s: f64) -> Arrangement {
    let turn = Pose::turned([0., 0., s / 6.]).turn;
    Arrangement {
        moved: vec![
            moved(2, Pose::shifted([s, 0., 0.])),
            moved(3, Pose::about([260., 0., 5.], turn, [s, 0., 0.])),
        ],
        ..Default::default()
    }
}

const ROLLS: GlideLink = GlideLink {
    parent: 2,
    node: 3,
    origin: [260., 0., 5.],
    axis: Z,
};

// Value: protects=between two answers a gear is drawn on the way it really turns, also over whole turns and backwards;
// fails_when=the shorter way round is taken, or whole turns are lost; why_new=#640; seam=the protocol crate
#[test]
fn a_wheel_that_turns_far_between_two_answers_turns_the_way_it_rolls_640() {
    // 22 mm is the machine of the issue: 210.1 degrees. 19 mm just passes half a turn; 37.7 mm is a whole one, where it
    // stands as before; 130 mm is 3.4 turns.
    for (a, b) in [
        (0., 22.),
        (0., 19.),
        (0., 37.7),
        (22., -5.),
        (4., 134.),
        (100., -60.),
    ] {
        for i in 0..=20 {
            let t = f64::from(i) / 20.;
            let by = [(&ROLLS, (b - a) / 6.)];
            let pose = rolled(a).toward_linked(&rolled(b), t, by.into_iter());
            let s = a + (b - a) * t;
            for node in [2, 3] {
                for point in [[260., 0., 5.], [266., 0., 5.], [260., 3., 0.]] {
                    close(at(&pose, node, point), at(&rolled(s), node, point));
                }
            }
        }
    }
}

// Value: protects=a drag that asks on before the glide has ended goes on from where the parts are drawn, the way they turn;
// fails_when=the turn left is counted from an answer and not from there; why_new=#640; seam=the protocol crate
#[test]
fn a_glide_that_is_interrupted_goes_on_the_way_it_turns_640() {
    let mid = rolled(0.).toward_linked(&rolled(50.), 0.3, [(&ROLLS, 50. / 6.)].into_iter());
    let next = mid.toward_linked(&rolled(80.), 0.5, [(&ROLLS, 65. / 6.)].into_iter());
    // From 15 mm half of the way to 80 mm.
    close(
        at(&next, 3, [266., 0., 5.]),
        at(&rolled(47.5), 3, [266., 0., 5.]),
    );
}

// Value: protects=a planet that turns backwards on a carrier that goes round is drawn so, on its pin and upside down as
// well; fails_when=the turn is taken as one in space, or about +Z always; why_new=#640; seam=the protocol crate
#[test]
fn a_planet_turns_backwards_on_its_carrier_while_that_goes_round_640() {
    // Ring 60, planet 18: 60 / 18 turns back for one of the carrier.
    let pin = [21., 0., 4.];
    let stands = |carrier: f64| {
        let round = Pose::turned([0., 0., carrier]);
        let own = Pose::about(
            pin,
            Pose::turned([0., 0., -carrier * 60. / 18.]).turn,
            [0.; 3],
        );
        Arrangement {
            moved: vec![moved(5, round), moved(7, own.then(&round))],
            ..Default::default()
        }
    };
    let links = [
        GlideLink {
            parent: 1,
            node: 5,
            origin: [0.; 3],
            axis: Z,
        },
        GlideLink {
            parent: 5,
            node: 7,
            origin: pin,
            axis: [0., 0., -1.],
        },
    ];
    let to = 100f64.to_radians();
    for i in 0..=10 {
        let t = f64::from(i) / 10.;
        // Seen along -Z it goes forwards.
        let by = links.iter().zip([to, to * 60. / 18.]);
        let pose = stands(0.).toward_linked(&stands(to), t, by);
        for point in [pin, [30., 0., 4.], [21., 9., 4.]] {
            close(at(&pose, 7, point), at(&stands(to * t), 7, point));
        }
    }
}

// Value: protects=the parts come to the pose that was answered without a jump, also when the number of turns does not
// fit it to the last digit; fails_when=the turn is drawn without looking where it ends; why_new=#640; seam=the protocol crate
#[test]
fn the_end_of_a_glide_is_the_answer_640() {
    let by = [(&ROLLS, 22. / 6. + 0.01)];
    let pose = rolled(0.).toward_linked(&rolled(22.), 1. - 1e-12, by.into_iter());
    close(
        at(&pose, 3, [266., 0., 5.]),
        at(&rolled(22.), 3, [266., 0., 5.]),
    );
}
