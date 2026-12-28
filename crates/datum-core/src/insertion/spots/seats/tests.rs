use super::*;

/// An M3x12 with its head on z = 5 (radius 2.75, 3 mm high).
fn bolt(at: [f64; 2]) -> Rod {
    let pieces = [
        [1.5, -7.0, 5.0],
        [2.75, 5.0, 5.0],
        [2.75, 5.0, 8.0],
        [0.0; 3],
    ];
    let play = 0.0;
    Rod { at, play, pieces }
}

fn group(count: usize, places: &[[f64; 2]]) -> Group {
    Group {
        count,
        rods: places.iter().map(|at| bolt(*at)).collect(),
    }
}

/// Every way to give each bolt one of its places, no two of them nearer to each other than a head is wide: which places
/// each group takes in any of them.
fn all_ways(groups: &[Group]) -> Vec<Vec<bool>> {
    let mut found: Vec<Vec<bool>> = groups.iter().map(|g| vec![false; g.rods.len()]).collect();
    let bolts: Vec<usize> = (groups.iter().enumerate())
        .flat_map(|(g, group)| std::iter::repeat_n(g, group.count))
        .collect();
    let mut ways: Vec<Vec<(usize, usize)>> = vec![Vec::new()];
    for g in bolts {
        let more = ways.iter().flat_map(|way| {
            let fits = move |place: &usize| {
                let at = groups[g].rods[*place].at;
                way.iter().all(|&(o, q)| {
                    let other = groups[o].rods[q].at;
                    (at[0] - other[0]).hypot(at[1] - other[1]) >= 5.5
                })
            };
            let next = move |place| way.iter().copied().chain([(g, place)]).collect();
            (0..groups[g].rods.len()).filter(fits).map(next)
        });
        ways = more.collect();
    }
    for (g, place) in ways.into_iter().flatten() {
        found[g][place] = true;
    }
    found
}

// Value: protects=whether several bolts find a place each, and which ones each may be in then, is what trying all ways
// says, of one kind of bolt or two, in places that are apart or crowd each other; fails_when=a way is missed (a right design
// is refused) or two heads share room (an impossible one goes in); why_new=found by reading; seam=places on a grid, the
// answer is worked out here; no_claim=bolts over each other
#[test]
fn bolts_find_places_as_trying_all_ways_says() {
    let mut seed = 0x327_u64;
    let mut below = |n: u64| {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) % n
    };
    let (mut fit, mut do_not) = (0, 0);
    for _ in 0..400 {
        let kinds = 1 + below(2);
        let groups: Vec<Group> = (0..kinds)
            .map(|_| {
                let count = 1 + below(3) as usize;
                let mut places: Vec<[f64; 2]> = Vec::new();
                for _ in 0..1 + below(4) {
                    let at = [below(5) as f64 * 4.0, below(2) as f64 * 4.0];
                    if !places.contains(&at) {
                        places.push(at);
                    }
                }
                group(count, &places)
            })
            .collect();
        let right = all_ways(&groups);
        let none = right.iter().any(|g| !g.contains(&true));
        match seats(&groups) {
            Seats::Each(found) => {
                assert_eq!(found, right);
                fit += 1;
            }
            Seats::TooFew { .. } => {
                assert!(none, "{right:?}");
                do_not += 1;
            }
            Seats::Unknown(_) => panic!("a few places are no work"),
        }
    }
    assert!(fit > 50 && do_not > 50, "{fit}, {do_not}");
}

// Value: protects=only the bolts that are too many for their places are named, with those places, and holes that are enough
// but too near to each other are told as that; fails_when=a bolt with a place of its own is blamed; why_new=found by
// reading; seam=the places are made here; no_claim=which bolts are told where several choices are right
#[test]
fn those_without_a_place_are_told() {
    let far = [[0.0, 0.0], [40.0, 0.0]];
    let groups = [group(1, &[[80.0, 0.0]]), group(3, &far)];
    let few = Seats::TooFew {
        groups: vec![1],
        places: vec![(1, 0), (1, 1)],
        beside: false,
    };
    assert_eq!(seats(&groups), few);
    // (Five holes in a ring, each 5 mm from the next: two bolts go in, and no two holes are one for all.)
    let ring = |k: usize| {
        let (sin, cos) = (std::f64::consts::TAU * k as f64 / 5.0).sin_cos();
        [4.25 * cos, 4.25 * sin]
    };
    let ring: Vec<[f64; 2]> = (0..5).map(ring).collect();
    assert!(matches!(seats(&[group(2, &ring)]), Seats::Each(_)));
    let three = seats(&[group(3, &ring)]);
    assert!(
        matches!(three, Seats::TooFew { beside: true, .. }),
        "{three:?}"
    );
}

// Value: protects=bolts that fit beside each other only when they are pushed aside in their holes are neither let in nor
// refused; fails_when=the middles of the holes, or the points that are known along a slot, are all there is (a right design
// is refused); why_new=found by reading; seam=the play is made here; no_claim=how much play a hole gives
#[test]
fn bolts_with_play_may_fit() {
    let two = |apart: f64, play: f64| {
        let mut both = group(2, &[[0.0, 0.0], [apart, 0.0]]);
        both.rods.iter_mut().for_each(|rod| rod.play = play);
        seats(&[both])
    };
    assert!(matches!(two(5.6, 0.2), Seats::Each(_)));
    assert!(matches!(two(5.2, 0.2), Seats::Unknown(_)));
    assert!(matches!(two(5.0, 0.2), Seats::TooFew { .. }));
    assert!(matches!(two(5.2, 0.0), Seats::TooFew { .. }));
}

// Value: protects=very many ways to try end as not known, or are never tried, and do not take for ever: 60 bolts in 60 holes,
// 61 in 60, 12 in slots with room for 12; fails_when=the ways are gone through one by one; why_new=there are more ways than
// can be counted; seam=the work is bounded, a time says nothing on a busy machine; no_claim=how long it takes
#[test]
fn many_bolts_end() {
    let holes: Vec<[f64; 2]> = (0..60).map(|k| [f64::from(k) * 10.0, 0.0]).collect();
    assert!(matches!(seats(&[group(60, &holes)]), Seats::Each(_)));
    assert!(matches!(seats(&[group(61, &holes)]), Seats::TooFew { .. }));
    let slots: Vec<[f64; 2]> = (0..4)
        .flat_map(|slot| (0..30).map(move |k| [f64::from(k) * 0.4, f64::from(slot) * 20.0]))
        .collect();
    assert!(matches!(seats(&[group(12, &slots)]), Seats::Each(_)));
    let found = seats(&[group(13, &slots)]);
    assert!(!matches!(found, Seats::Each(_)), "{found:?}");
}

// Value: protects=a bolt that stands over another one is in its way, and the lower one not in that of the upper one, and
// neither beside it; fails_when=the order of two bolts in one hole is not asked; why_new=found by reading; seam=the bolts
// are made here; no_claim=their tools beside each other
#[test]
fn a_bolt_over_another_one_is_in_its_way() {
    let low = bolt([0.0; 2]);
    let raised = |by: f64, at| {
        let mut high = bolt(at);
        for piece in &mut high.pieces {
            (piece[1], piece[2]) = (piece[1] + by, piece[2] + by);
        }
        high
    };
    // (The lower one ends at 8, and the tip of the other one is 7 mm under its zero.)
    let high = raised(16.0, [0.0; 2]);
    assert!(!low.meets(&high));
    assert!(high.is_over(&low) && !low.is_over(&high));
    assert!(raised(14.0, [0.0; 2]).meets(&low));
    let beside = raised(16.0, [5.6, 0.0]);
    assert!(!beside.is_over(&low));
}

// Value: protects=no loop of the search goes on once the work is used up; fails_when=the places are sorted or compared
// without looking at the limit; why_new=second reader; seam=the limit itself; no_claim=how long that takes
#[test]
fn the_work_has_an_end_in_every_loop() {
    let far: Vec<[f64; 2]> = (0..2500).map(|k| [10.0 * f64::from(k), 0.0]).collect();
    let groups = [group(2, &far)];
    let mut search = Search {
        groups: &groups,
        work: 0,
        for_sure: false,
    };
    let _ = search.one_for_all(&[0]);
    assert!(search.work <= MAX_WORK + 1, "{}", search.work);
}
