use super::*;

/// The turns of a train of plain pivots, joint 0 leading: `(joint, follows, by)`.
fn turns(rows: &[&[(usize, i128)]]) -> (Vec<(usize, Vec<(usize, f64)>)>, Vec<Fault>) {
    let design = Design::default();
    let order = Order {
        design: &design,
        set: &[],
    };
    let (couplings, faults) = settle(&order, rows, &[]);
    (
        couplings.into_iter().map(|c| (c.pivot, c.of)).collect(),
        faults,
    )
}

// Value: protects=turns of a train are those of the hand calculation; fails_when=a sign or a carrier is wrong
// in the elimination; why_new=new solver; seam=none
#[test]
fn trains_turn_as_worked_out_by_hand() {
    // 16 on 24 on 12 teeth: the idler turns back by 16/24, the last one forth by 16/12.
    let (got, faults) = turns(&[&[(0, 16), (1, 24)], &[(1, 24), (2, 12)]]);
    assert_eq!(got, [(1, vec![(0, -2.0 / 3.0)]), (2, vec![(0, 4.0 / 3.0)])]);
    assert_eq!(faults, []);
    // Two gears on one part (joint 1): 10 on 40, 12 on 36 of the same part: 1/4 · 1/3.
    let (got, _) = turns(&[&[(0, 10), (1, 40)], &[(1, 12), (2, 36)]]);
    assert_eq!(got[1], (2, vec![(0, 1.0 / 12.0)]));
    // A sun of 24 that stands on the frame, a planet of 12 (joint 1) on a carrier (joint 0): the sun turns by
    // -θ0 against the carrier, so the planet turns on it by +2.
    let (got, _) = turns(&[&[(0, -24), (1, 12)]]);
    assert_eq!(got, [(1, vec![(0, 2.0)])]);
}

#[test]
fn a_differential_of_two_planets_turns_its_carrier_by_the_mean() {
    // Joints: 0 and 1 the suns (18) on the frame, 2 the carrier on the frame, 3 and 4 the planets (12) on it.
    let sun = |s: usize, p: usize| [(s, 18), (2, -18), (p, 12)];
    let (got, faults) = turns(&[&sun(0, 3), &[(3, 12), (4, 12)], &sun(1, 4)]);
    assert_eq!(faults, []);
    // Willis: θ2 = (θ0 + θ1)/2; a planet against the carrier: -(18/12)(θ0 - θ2) = -0.75 θ0 + 0.75 θ1.
    let both = |a: f64, b: f64| vec![(0, a), (1, b)];
    assert_eq!(got[0], (2, both(0.5, 0.5)));
    assert_eq!(got[1], (3, both(-0.75, 0.75)));
    assert_eq!(got[2], (4, both(0.75, -0.75)));
}

#[test]
fn a_ring_of_three_locks_and_one_of_four_does_not() {
    let mesh = |a: usize, b: usize| [(a, 20), (b, 20)];
    let (_, faults) = turns(&[&mesh(0, 1), &mesh(1, 2), &mesh(2, 0)]);
    assert_eq!(faults.len(), 3);
    assert!(faults.iter().all(|f| matches!(f, Fault::Locked(_))));
    let (got, faults) = turns(&[&mesh(0, 1), &mesh(1, 2), &mesh(2, 3), &mesh(3, 0)]);
    assert_eq!((got.len(), faults), (3, vec![]));
    // Four in a ring with other teeth on the way: two gears on one part ask for two turns.
    let (_, faults) = turns(&[&mesh(0, 1), &mesh(1, 2), &[(2, 10), (3, 20)], &mesh(3, 0)]);
    assert!(!faults.is_empty());
}

#[test]
fn numbers_too_large_to_count_exactly_are_a_fault_not_a_rounding() {
    let primes = [
        4_294_967_291_i128,
        4_294_967_279,
        4_294_967_231,
        4_294_967_197,
        4_294_967_189,
    ];
    let rows: Vec<[(usize, i128); 2]> = (0..4)
        .map(|k| [(k, primes[k]), (k + 1, primes[k + 1] - 2)])
        .collect();
    let rows: Vec<&[(usize, i128)]> = rows.iter().map(|r| &r[..]).collect();
    assert_eq!(turns(&rows).1, [Fault::TooLarge]);
}
