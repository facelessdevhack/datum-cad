use datum_view_proto::{Arrangement, GlideLink, Moved, Pose};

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
    }];
    for i in 0..=10 {
        let t = i as f64 / 10.;
        let pose = home.toward_linked(&goal, t, links.iter());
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
        },
        GlideLink {
            parent: 3,
            node: 2,
            origin: stud,
        },
        GlideLink {
            parent: 2,
            node: 1,
            origin: [0.; 3],
        },
    ];
    let home = Arrangement::default();
    let mid = home.toward_linked(&goal, 0.6, links.iter());
    for pose in [mid.clone(), mid.toward_linked(&home, 0.5, links.iter())] {
        close(at(&pose, 2, stud), at(&pose, 3, stud));
        close(at(&pose, 1, origin), at(&pose, 2, origin));
    }
}
