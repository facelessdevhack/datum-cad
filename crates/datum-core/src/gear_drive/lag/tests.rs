use super::*;

/// A pinion of 10 teeth of module 1 at 20 degrees on a wheel of 200000 beside it, as good as a rack.
fn on_a_rack(off: f64) -> (Seen, f64) {
    let cos = 20f64.to_radians().cos();
    let base = [5.0 * cos, 100_000.0 * cos];
    let distance = 100_005.0 + off;
    let working = ((base[0] + base[1]) / distance).acos();
    let length = distance * working.sin();
    (Seen { base, length }, std::f64::consts::PI * cos)
}

// Value: protects=the flank below the base circle, where the tip of a wheel comes to in a pinion of few teeth, takes over
// from the involute without lag; fails_when=an edge holds on an involute only; why_new=new; seam=stretch
#[test]
fn a_tip_that_goes_below_the_base_circle_holds_on() {
    // The rack's tips, 1 mm over its pitch line, reach the line of contact before it leaves the base circle of the pinion.
    let (seen, pitch) = on_a_rack(0.15);
    let up = |r: f64| (r * r - seen.base[0] * seen.base[0]).sqrt();
    let own = [0.0, up(5.3)];
    let rack = |over: f64| {
        let r: f64 = 100_000.0 + over;
        seen.length - (r * r - seen.base[1] * seen.base[1]).sqrt()
    };
    let other = [rack(1.0), rack(-1.0)];
    assert!(other[0] < 0.0, "{other:?}");
    let on = |lag: f64, goes_on| stretch(seen, [own, other], lag, goes_on, pitch).unwrap();
    let flanks = on(0.0, [true; 2]);
    assert_eq!(flanks, [0.0, own[1]]);
    // `lag.py`: tips at 5.3 mm lag by nothing though the flanks touch over 0.83 of a pitch only.
    assert!((flanks[1] - flanks[0]) / pitch < 0.84);
    let [from, to] = on(1e-4, [true, false]);
    assert!(from < -0.17 * pitch && to == own[1], "{from} to {to}");
    assert_eq!(on(1e-4, [false; 2]), flanks);
}

// Value: protects=no edge pushes on where the next tooth of a gear that is farther behind would come on it end on; fails_when=
// the end of the mate's flank is not looked at; why_new=new; seam=stretch
#[test]
fn an_edge_that_would_be_met_by_the_end_of_a_tooth_does_not_count() {
    // The flanks touch over 0.05 mm only: both end there, and the edges of both leave each other's flanks soon.
    let (seen, pitch) = on_a_rack(0.0);
    let middle = 0.5 * seen.length.min(3.0);
    let own = [0.0, middle + 0.025];
    let other = [middle - 0.025, seen.length];
    let on = |lag: f64| stretch(seen, [own, other], lag, [true; 2], pitch).unwrap();
    let small = on(1e-6);
    assert!(small[1] > own[1] && small[0] < other[0], "{small:?}");
    assert_eq!(on(0.02), [other[0], own[1]]);
}

#[test]
fn the_least_lag_is_found_or_none() {
    for least in [0.0001, 0.007, 0.0199] {
        let got = least_lag(0.02, |lag| Some(lag >= least)).expect("one");
        assert!(got >= least && got < least + 1e-5, "{got}, {least}");
    }
    assert_eq!(least_lag(0.02, |_| Some(false)), None);
    assert_eq!(least_lag(0.02, |_| None), None);
}
