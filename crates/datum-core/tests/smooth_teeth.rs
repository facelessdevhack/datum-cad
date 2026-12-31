use datum_core::gear::{
    smooth::{self, Flank, Sample},
    GearTeeth,
};
use datum_core::text::Edge;
use std::f64::consts::PI;

#[path = "../src/gear/smooth/envelope.rs"]
mod envelope;

type Point = (f64, f64);

fn gear(teeth: u32, pressure: f64, backlash: f64) -> GearTeeth {
    GearTeeth {
        module: 1.0,
        teeth,
        pressure_angle: pressure.to_radians(),
        backlash,
        helix_angle: 0.0,
        width: 4.0,
        ring: false,
    }
}

fn dist(p: Point, q: Point) -> f64 {
    (p.0 - q.0).hypot(p.1 - q.1)
}

fn unit(p: Point, q: Point) -> Point {
    let len = dist(p, q);
    ((q.0 - p.0) / len, (q.1 - p.1) / len)
}

#[test]
fn exact_points_and_tangents() {
    for teeth in [8, 12, 17, 18, 60, 200] {
        let g = gear(teeth, 20.0, 0.0);
        let f = Flank::new(g).expect("flank");
        let p = f.involute(0.0).point;
        let q = f.root(1.0).point;
        let half = PI / f64::from(teeth);
        let pitch = f64::from(teeth) / 2.0;
        assert!((p.0.hypot(p.1) - pitch - 1.0).abs() < 1e-12);
        assert!(
            dist(
                q,
                ((pitch - 1.25) * half.cos(), (pitch - 1.25) * half.sin())
            ) < 1e-12
        );
        assert!(dist(f.involute(1.0).point, f.trochoid(0.0).point) < 1e-10);
        assert!(dist(f.trochoid(1.0).point, f.root(0.0).point) < 1e-10);
        assert!(dist(f.trochoid(1.0).tangent, f.root(0.0).tangent) < 1e-10);
        for at in [Flank::involute, Flank::trochoid, Flank::root] {
            for i in 1..100 {
                let t = f64::from(i) / 100.0;
                let tangent = unit(at(&f, t - 1e-5).point, at(&f, t + 1e-5).point);
                assert!(
                    dist(at(&f, t).tangent, tangent) < 1e-6,
                    "{g:?} {t} {:?}",
                    at(&f, t)
                );
            }
        }
    }
}

#[test]
fn undercut_begins_below_eighteen() {
    // At 20 degrees the straight cutter ends about one module down.
    // 2 / sin²(20°) = 17.097, and the missing involute grows from zero.
    let mut excess = Vec::new();
    for teeth in [18, 17, 12] {
        let g = gear(teeth, 20.0, 0.0);
        let f = Flank::new(g).expect("flank");
        assert_eq!(f.undercut(), teeth < 18);
        let difference = dist(f.involute(1.0).tangent, f.trochoid(0.0).tangent);
        let (x, y) = f.involute(1.0).point;
        if teeth == 18 {
            assert!(difference < 1e-9);
        } else {
            assert!(difference > 1e-6);
            excess.push(x.hypot(y) - f64::from(teeth) * 0.5 * 20f64.to_radians().cos());
        }
    }
    assert!(
        excess[0] > 0.0 && excess[0] < 1e-4 && excess[1] > 0.01,
        "{excess:?}"
    );
}

#[test]
fn twenty_thousand_rack_positions() {
    let mut worst = 0.0_f64;
    for teeth in [8, 10, 12, 17, 24, 60] {
        for pressure in [14.5, 20.0, 25.0] {
            for backlash in [0.0, 0.1] {
                let g = gear(teeth, pressure, backlash);
                let f = Flank::new(g).expect("flank");
                let rack = envelope::Rack::rolled(g);
                // The cutter's flat end passes each point of the land
                // when the pitch point is directly above that point.
                let r = f64::from(teeth) / 2.0 - 1.25;
                let start = rack.angle_at(r);
                for i in 0..=20 {
                    let u = f64::from(i) / 20.0;
                    let a = start + u * (PI / f64::from(teeth) - start);
                    let off = dist(f.root(u).point, (r * a.cos(), r * a.sin()));
                    worst = worst.max(off);
                    assert!(off < 0.0002, "{g:?} root at {u} off by {off}");
                }
                for at in [Flank::involute, Flank::trochoid] {
                    for i in 0..=80 {
                        let (x, y) = at(&f, f64::from(i) / 80.0).point;
                        let r = x.hypot(y);
                        let off = (rack.angle_at(r) - y.atan2(x)).abs() * r;
                        worst = worst.max(off);
                        assert!(off < 0.0002, "{g:?} ({x},{y}) off by {off}");
                    }
                }
            }
        }
    }
    eprintln!("largest rolling error {worst}");
}

#[test]
fn section_area_from_rolling() {
    for teeth in [8, 17, 60] {
        let g = gear(teeth, 20.0, 0.05);
        let expected = envelope::area(g);
        let got = smooth::section(g).expect("section").area();
        assert!(
            (got / expected - 1.0).abs() < 0.0005,
            "{teeth}: {got} vs {expected}"
        );
    }
}

fn cubic(poles: [Point; 4], t: f64) -> Point {
    let u = 1.0 - t;
    let weights = [u * u * u, 3.0 * t * u * u, 3.0 * t * t * u, t * t * t];
    poles
        .into_iter()
        .zip(weights)
        .fold((0.0, 0.0), |(x, y), ((a, b), w)| (x + a * w, y + b * w))
}

fn nearest(at: impl Fn(f64) -> Point, p: Point) -> (f64, f64) {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..55 {
        let a = (2.0 * lo + hi) / 3.0;
        let b = (lo + 2.0 * hi) / 3.0;
        if dist(at(a), p) < dist(at(b), p) {
            hi = b;
        } else {
            lo = a;
        }
    }
    let t = (lo + hi) / 2.0;
    (t, dist(at(t), p))
}

fn check_fit(f: &Flank, curves: &[[Point; 4]], at: fn(&Flank, f64) -> Sample) -> f64 {
    let mut worst = 0.0_f64;
    let mut from = 0.0;
    for poles in curves {
        let (to, error) = nearest(|t| at(f, t).point, poles[3]);
        assert!(error < 1e-7);
        assert!(dist(poles[0], at(f, from).point) < 1e-7);
        assert!(dist(unit(poles[0], poles[1]), at(f, from).tangent) < 1e-7);
        assert!(dist(unit(poles[2], poles[3]), at(f, to).tangent) < 1e-7);
        let exact = |u| at(f, from + (to - from) * u).point;
        let drawn = |u| cubic(*poles, u);
        for k in 0..=128 {
            let t = f64::from(k) / 128.0;
            worst = worst
                .max(nearest(exact, drawn(t)).1)
                .max(nearest(drawn, exact(t)).1);
        }
        from = to;
    }
    assert!(from > 1.0 - 1e-7);
    worst
}

#[test]
fn kernel_curves_follow_both_parts() {
    let mut worst = 0.0_f64;
    for teeth in [
        8, 9, 10, 11, 12, 14, 16, 17, 18, 19, 20, 24, 30, 32, 40, 60, 100, 200,
    ] {
        for angle in [14.5, 20.0, 25.0] {
            let g = gear(teeth, angle, 0.05);
            let f = Flank::new(g).expect("exact");
            let area = smooth::section(g).unwrap_or_else(|e| panic!("{g:?}: {e}"));
            let mut flank = Vec::new();
            let mut arcs = 0;
            for (p, e, q) in area
                .outer
                .edges()
                .take(area.outer.vertices.len() / teeth as usize)
            {
                match e {
                    Edge::Arc { through } => {
                        let r = if arcs == 0 {
                            g.radii().addendum
                        } else {
                            g.radii().dedendum
                        };
                        for a in [p, through, q] {
                            assert!((a.0.hypot(a.1) - r).abs() < 1e-9);
                        }
                        arcs += 1;
                    }
                    Edge::Cubic { first, second } => {
                        if arcs == 1 {
                            flank.push([p, first, second, q]);
                        }
                    }
                    _ => panic!("a flat on the tooth"),
                }
            }
            assert_eq!(arcs, 2);
            assert!((2..=3).contains(&flank.len()));
            let end = flank
                .iter()
                .position(|p| dist(p[3], f.involute(1.0).point) < 1e-9)
                .expect("join")
                + 1;
            let involute = check_fit(&f, &flank[..end], Flank::involute);
            let root = check_fit(&f, &flank[end..], Flank::trochoid);
            worst = worst.max(involute).max(root);
            assert!(worst < 0.0005, "{g:?}: involute {involute}, root {root}");
        }
    }
    eprintln!("largest curve error {worst}");
}

#[test]
fn ring_fillets_clear_every_position_of_the_mating_tip() {
    for (teeth, mate) in [(60, 18), (60, 40), (40, 24)] {
        let g = GearTeeth {
            ring: true,
            ..gear(teeth, 20.0, 0.0)
        };
        let area = smooth::section(g).expect("ring opening");
        // Triangle inequality for the centre distance and the entire pinion tip disc.
        let reach = f64::from(teeth - mate) / 2.0 + f64::from(mate) / 2.0 + 1.0;
        let mut fillets = 0;
        for (p, e, q) in area.outer.edges() {
            if let Edge::Arc { through: t } = e {
                if (dist(p, (0.0, 0.0)) - dist(q, (0.0, 0.0))).abs() < 1e-8 {
                    continue;
                }
                let (centre, radius, _, _) = datum_core::geom::arc_through(p, t, q).expect("arc");
                assert!((radius - 0.1).abs() < 1e-8);
                // Even the whole circle lies beyond that disc.
                assert!(centre.0.hypot(centre.1) - radius > reach);
                fillets += 1;
            }
        }
        assert_eq!(fillets, 2 * teeth);
    }
}

#[test]
fn rack_has_two_tangent_rounds_per_space() {
    let g = gear(12, 20.0, 0.1);
    let section = smooth::rack_section(g.module, g.pressure_angle, g.backlash, 1.0).expect("rack");
    let mut rounds = 0;
    for (p, e, q) in section.outer.edges() {
        if let Edge::Arc { through: t } = e {
            let (centre, radius, _, _) = datum_core::geom::arc_through(p, t, q).expect("arc");
            assert!((radius - 0.38).abs() < 1e-10);
            assert!((centre.1 + 1.25 - radius).abs() < 1e-10);
            assert!((p.1.min(q.1) + 1.25).abs() < 1e-9);
            let height = -1.25 + 0.38 * (1.0 - 20f64.to_radians().sin());
            assert!((p.1.max(q.1) - height).abs() < 1e-9);
            rounds += 1;
        }
    }
    assert_eq!(rounds, 2);
}

#[test]
fn ring_space_follows_the_involute_to_its_fillet() {
    for teeth in [18, 24, 40, 60, 200] {
        let g = GearTeeth {
            ring: true,
            ..gear(teeth, 20.0, 0.05)
        };
        let area = smooth::section(g).expect("ring opening");
        let pitch = f64::from(teeth) / 2.0;
        let base = pitch * g.pressure_angle.cos();
        let mut count = 0;
        for (p, e, q) in area
            .outer
            .edges()
            .take(area.outer.vertices.len() / teeth as usize)
        {
            if let Edge::Cubic { first, second } = e {
                for j in 0..=128 {
                    let (x, y) = cubic([p, first, second, q], f64::from(j) / 128.0);
                    let r = x.hypot(y);
                    let a = (base / r).min(1.0).acos();
                    let half = (PI / 4.0 + 0.025) / pitch + g.pressure_angle.tan()
                        - g.pressure_angle
                        - a.tan()
                        + a;
                    assert!(
                        (y.atan2(x).abs() - half).abs() * r < 0.0005,
                        "{teeth} at {r}"
                    );
                }
                count += 1;
            }
        }
        assert!((2..=4).contains(&count));
    }
}

#[test]
fn every_tooth_count_fits_in_three_curves() {
    let mut failures = Vec::new();
    for teeth in 8..=200 {
        for pressure in [14.5, 20.0, 25.0] {
            let g = gear(teeth, pressure, 0.0);
            match smooth::section(g) {
                Ok(a) => {
                    let count = a.outer.vertices.len() / teeth as usize;
                    // At 25 degrees the two rounded rack corners just meet.
                    let lands = if pressure == 25.0 { 1 } else { 2 };
                    assert!((4 + lands..=6 + lands).contains(&count), "{g:?} {count}");
                }
                Err(reason) => failures.push((teeth, pressure, reason)),
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures, first few {:?}",
        failures.len(),
        &failures[..failures.len().min(12)]
    );
}
