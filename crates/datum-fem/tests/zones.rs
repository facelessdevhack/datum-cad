mod common;

use common::*;
use datum_fem::*;

fn print(infill: f64, build_axis: Vec3) -> PrintModel {
    PrintModel {
        perimeters: 2,
        line_width: 0.45,
        infill,
        infill_exponent: DEFAULT_INFILL_STIFFNESS_EXPONENT,
        build_axis,
    }
}

fn run(geometry: &Geometry, case: &LoadCase, print: &PrintModel, h: f64) -> Analysis {
    let m = pla();
    let problem = Problem {
        geometry,
        case,
        material: &m,
        print,
    };
    engine()
        .analyze(&problem, &Settings::with_mesh_size(h))
        .unwrap()
}

#[test]
fn lower_infill_deflects_more() {
    let g = box_geo(100.0, 10.0, 10.0);
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(100.0),
        [0.0, 0.0, -10.0],
    );
    let m = pla();
    let solve = |p: &PrintModel| {
        engine()
            .solve(
                &Problem {
                    geometry: &g,
                    case: &case,
                    material: &m,
                    print: p,
                },
                2.5,
                FixtureExclusion::MeshSize,
                &Limits::default(),
            )
            .unwrap()
    };
    let full = solve(&print(1.0, [0.0, 0.0, 1.0]));
    let half = solve(&print(0.5, [0.0, 0.0, 1.0]));
    let sparse = solve(&print(0.2, [0.0, 0.0, 1.0]));
    eprintln!(
        "deflection 100 % {:.4} mm, 50 % {:.4} mm, 20 % {:.4} mm",
        full.max_deflection.value, half.max_deflection.value, sparse.max_deflection.value
    );
    // Same mesh, only the interior stiffness differs.
    assert_eq!(full.elements, sparse.elements);
    assert!(sparse.mixed_elements > 0 && sparse.infill_elements > 0);
    assert!(half.max_deflection.value > full.max_deflection.value * 1.02);
    assert!(sparse.max_deflection.value > half.max_deflection.value * 1.02);
    // The walls keep it far stiffer than the bare core: E·0.2² = E/25.
    assert!(sparse.max_deflection.value < full.max_deflection.value * 5.0);
}

#[test]
fn sparse_infill_box_beam_matches_thin_wall_theory() {
    // 5 % infill (core stiffness ratio 0.0025): the 1.5 mm walls carry the
    // bending. Thin-wall box: I = (a⁴ − (a − 2t)⁴)/12; tip δ = PL³/3EI plus
    // the shear deflection of the two side walls PL/(G·2·a·t). Tolerance
    // 8 %: the analytic model ignores the core, the end plates and the
    // clamp's local disturbance.
    let (l, a, t) = (50.0, 10.0, 1.5);
    let g = box_geo(l, a, a);
    let p = 10.0;
    let case = LoadCase::new("box beam").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(l),
        [0.0, 0.0, -p],
    );
    let pr = PrintModel {
        perimeters: 3,
        line_width: 0.5,
        infill: 0.05,
        infill_exponent: DEFAULT_INFILL_STIFFNESS_EXPONENT,
        build_axis: [0.0, 0.0, 1.0],
    };
    assert!((pr.shell_depth() - t).abs() < 1e-12);
    let m = pla();
    let an = engine()
        .analyze(
            &Problem {
                geometry: &g,
                case: &case,
                material: &m,
                print: &pr,
            },
            &Settings {
                // Stresses within one cross-section of the idealized clamp
                // are excluded (St-Venant): its rim is singular on thin walls.
                exclusion: FixtureExclusion::Distance(a),
                ..Settings::with_mesh_size(pr.resolving_mesh_size())
            },
        )
        .unwrap();
    eprintln!(
        "[timing] box beam total {:.3} s ({} + {} tets): {:?}",
        an.elapsed.as_secs_f64(),
        an.coarse.elements,
        an.refined.elements,
        an.convergence
    );
    let r = an
        .result()
        .expect("a smooth thin-wall beam is accepted (settled or upper bound)");
    let (c, f) = (&an.coarse, &an.refined);
    // The maximum over both meshes: at least the one outside the clamp-rim zone,
    // at most the whole part's (the zone counts unless its peak grew).
    let gated = |s: &Solution| s.max_von_mises.value;
    let whole = |s: &Solution| {
        s.edge_zones
            .iter()
            .map(|z| z.max_von_mises.value)
            .fold(gated(s), f64::max)
    };
    assert!(r.max_von_mises.value >= gated(c).max(gated(f)));
    assert!(r.max_von_mises.value <= whole(c).max(whole(f)));
    assert_eq!(
        r.max_deflection.value,
        c.max_deflection.value.max(f.max_deflection.value)
    );
    if c.max_von_mises.value > f.max_von_mises.value * 1.12 {
        assert!(an.is_upper_bound(), "{:?}", r.bound);
    }
    let i = (a.powi(4) - (a - 2.0 * t).powi(4)) / 12.0;
    let g_mod = m.youngs_modulus / (2.0 * (1.0 + m.poisson_ratio));
    let delta = p * l.powi(3) / (3.0 * m.youngs_modulus * i) + p * l / (g_mod * 2.0 * a * t);
    eprintln!(
        "box beam tip {:.4} mm reported (refined {:.4}) vs thin-wall {:.4} mm; bound {:?}",
        r.max_deflection.value, f.max_deflection.value, delta, r.bound
    );
    assert!((r.max_deflection.value - delta).abs() / delta < 0.08);
    assert!((f.max_deflection.value - delta).abs() / delta < 0.08);
    let sf = r.safety_factor;
    assert!(sf.strength == 50.0 || sf.strength == 30.0);
    assert!((sf.value - sf.strength / sf.stress).abs() < 1e-12);
    let s = f;
    assert!(s.mixed_elements > 0 && s.infill_elements > 0 && s.shell_elements > 0);
}

#[test]
fn load_along_build_axis_has_lower_safety_factor() {
    // A bar pulled along X. Printed lying down (build axis Z) the load is in
    // the layer plane; printed standing up (build axis X) the same load pulls
    // the layers apart and the weaker Z strength governs.
    let g = box_geo(100.0, 10.0, 10.0);
    let case = LoadCase::new("tension").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(100.0),
        [1000.0, 0.0, 0.0],
    );
    let lying = run(&g, &case, &print(1.0, [0.0, 0.0, 1.0]), 5.0);
    let standing = run(&g, &case, &print(1.0, [1.0, 0.0, 0.0]), 5.0);
    let (l, s) = (lying.result().unwrap(), standing.result().unwrap());
    // Away from the idealized clamp (outside its rim zone) the nominal
    // stresses decide: von Mises vs XY strength lying, layer-normal tension
    // vs Z strength standing.
    let nominal = |a: &Analysis| {
        let sol = &a.refined;
        let sf_vm = 50.0 / sol.max_von_mises.value;
        let sf_il = 30.0 / sol.max_interlayer.value;
        if sf_il < sf_vm {
            (sf_il, sol.max_interlayer.mode())
        } else {
            (sf_vm, StressDirection::InPlane)
        }
    };
    let (nl, dl) = nominal(&lying);
    let (ns, ds) = nominal(&standing);
    eprintln!(
        "nominal SF lying {nl:.3} ({dl:?}), standing {ns:.3} ({ds:?}); reported lying {:.3}, standing {:.3}",
        l.safety_factor.value, s.safety_factor.value
    );
    assert!(ns < nl);
    assert_eq!(ds, StressDirection::LayerNormal);
    assert_eq!(dl, StressDirection::InPlane);
    // Standing: σ_n ≈ F/A = 10 MPa against Z strength 30 MPa.
    assert!((ns - 3.0).abs() < 0.3, "{ns}");
    assert!((standing.refined.max_layer_normal.value - 10.0).abs() < 1.0);
    // Lying: in-plane von Mises ≈ 10 MPa against XY strength 50 MPa.
    assert!((nl - 5.0).abs() < 0.5, "{nl}");
    // The reported safety factors (away from the clamp rim, envelope of both
    // meshes) keep the order and are never above the refined mesh's nominal
    // ones; the clamp rim's own peak is a separate edge peak, never higher.
    assert!(s.safety_factor.value < l.safety_factor.value);
    assert!(l.safety_factor.value <= nl + 1e-12 && s.safety_factor.value <= ns + 1e-12);
    for r in [l, s] {
        for e in &r.edge_peaks {
            assert!(e.safety_factor.value < r.safety_factor.value);
        }
    }
    // Deflection does not depend on the build axis (isotropic stiffness).
    assert_eq!(l.max_deflection.value, s.max_deflection.value);
}

#[test]
fn thin_shell_only_part_equals_solid() {
    // 1.6 mm plate, shell depth 2 × 0.45 = 0.9 mm: every point is within
    // 0.8 mm of a face, so the infill setting cannot matter.
    let g = box_geo(40.0, 10.0, 1.6);
    let case = LoadCase::new("plate").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(40.0),
        [0.0, 0.0, -1.0],
    );
    let full = run(&g, &case, &print(1.0, [0.0, 0.0, 1.0]), 2.0);
    let sparse = run(&g, &case, &print(0.1, [0.0, 0.0, 1.0]), 2.0);
    for (a, b) in [
        (&full.coarse, &sparse.coarse),
        (&full.refined, &sparse.refined),
    ] {
        assert_eq!(b.shell_elements, b.elements, "a thin plate is all shell");
        assert_eq!(a.max_deflection, b.max_deflection);
        assert_eq!(a.max_von_mises, b.max_von_mises);
        assert_eq!(a.safety_factor, b.safety_factor);
    }
}

#[test]
fn the_mesh_holds_as_much_solid_wall_as_the_print() {
    // A 24 × 12 × 12 mm block with 2 mm walls: a core of 20 × 8 × 8 mm.
    let g = box_geo(24.0, 12.0, 12.0);
    let case = LoadCase::new("pull").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(24.0),
        [100.0, 0.0, 0.0],
    );
    let (m, walls) = (pla(), 24.0 * 12.0 * 12.0 - 20.0 * 8.0 * 8.0);
    // Walls of three lines instead of four, 1.5 mm.
    let one_line_less = 24.0 * 12.0 * 12.0 - 21.0 * 9.0 * 9.0;
    let p = PrintModel {
        perimeters: 4,
        line_width: 0.5,
        ..print(0.2, [0.0, 0.0, 1.0])
    };
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    for h in [5.0, 2.5] {
        let s = engine()
            .solve(&problem, h, FixtureExclusion::MeshSize, &Limits::default())
            .unwrap();
        let mesh = &s.field.mesh;
        let solid: f64 = mesh
            .elements
            .iter()
            .zip(&s.field.shell_level)
            .map(|(e, &level)| {
                let [a, b, c, d] = [0, 1, 2, 3].map(|i| mesh.nodes[e[i] as usize]);
                let [u, v, w] = [b, c, d].map(|q| [q[0] - a[0], q[1] - a[1], q[2] - a[2]]);
                let volume = u[0] * (v[1] * w[2] - v[2] * w[1])
                    + u[1] * (v[2] * w[0] - v[0] * w[2])
                    + u[2] * (v[0] * w[1] - v[1] * w[0]);
                f64::from(level) / 64.0 * volume.abs() / 6.0
            })
            .sum();
        eprintln!("h {h}: {solid} mm³ of {walls} mm³ of wall");
        assert!(
            (solid - walls).abs() < 0.1 * (walls - one_line_less),
            "at h = {h} mm the model has {solid} mm³ of solid wall, the print {walls} mm³: off by \
             more than a tenth of a line"
        );
    }
}

#[test]
fn the_default_infill_is_softer_and_more_stressed_than_a_stretch_dominated_one() {
    let g = box_geo(40.0, 10.0, 10.0);
    let case = LoadCase::new("cantilever").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(40.0),
        [0.0, 0.0, -20.0],
    );
    let m = pla();
    let solve = |p: PrintModel| {
        let problem = Problem {
            geometry: &g,
            case: &case,
            material: &m,
            print: &p,
        };
        let s = engine()
            .solve(
                &problem,
                2.5,
                FixtureExclusion::Distance(5.0),
                &Limits::default(),
            )
            .unwrap();
        (s.max_deflection.value, s.max_von_mises.value)
    };
    let default = solve(print(0.2, [0.0, 0.0, 1.0]));
    let stretch = solve(PrintModel {
        infill_exponent: 1.0,
        ..print(0.2, [0.0, 0.0, 1.0])
    });
    eprintln!("(mm, MPa): default {default:?}, k = 1 {stretch:?}");
    // One mesh, so nothing but roundoff blurs the order.
    assert!(
        default.0 > stretch.0 * (1.0 + 1e-6) && default.1 > stretch.1 * (1.0 + 1e-6),
        "with a grid infill (k ≈ 1) the part would bend by {} mm at {} MPa; datum promises {} mm \
         at {} MPa",
        stretch.0,
        stretch.1,
        default.0,
        default.1
    );
}

/// A 10×10×60 bar printed upright and twisted by a 5 N·m couple. In-plane von Mises alone gives SF
/// ≈ 1.12 (a false PASS); the shear on the layer plane, τ ≈ T / (0.208·a³) = 24.0 MPa, gives the
/// interlayer SF 30 / (√3·24) ≈ 0.72: the part fails between its layers.
#[test]
fn upright_bar_in_torsion_fails_in_layer_shear() {
    let (a, l, f) = (10.0, 60.0, 500.0);
    let g = box_geo(a, a, l);
    // A couple about +Z: +Y on the x = a face, −Y on the x = 0 face, top 10 mm.
    let strip = |x0: f64| {
        FacetSelector::in_box([x0 - 1e-6, -1.0, l - 10.0], [x0 + 1e-6, a + 1.0, l + 1e-6])
    };
    let case = LoadCase::new("torsion")
        .fix(
            "base",
            FacetSelector::in_box([-1.0, -1.0, -1e-6], [a + 1.0, a + 1.0, 1e-6]),
        )
        .force("couple +", strip(a), [0.0, f, 0.0])
        .force("couple -", strip(0.0), [0.0, -f, 0.0]);
    let pr = PrintModel::solid(); // build axis +Z = the bar axis (upright)
    let m = pla();
    let an = engine()
        .analyze(
            &Problem {
                geometry: &g,
                case: &case,
                material: &m,
                print: &pr,
            },
            &Settings::with_mesh_size(2.5),
        )
        .unwrap();
    eprintln!(
        "[timing] torsion bar total {:.3} s: {:?}",
        an.elapsed.as_secs_f64(),
        an.convergence
    );
    let r = an.result().expect("smooth torsion converges");
    let tau = f * a / (0.208 * a * a * a);
    // Layer-plane shear at mid-length matches torsion theory (5 %).
    let fld = &an.refined.field;
    let mid = fld
        .mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, q)| (q[2] - l / 2.0).abs() < 3.0)
        .map(|(i, _)| fld.layer_shear[i])
        .fold(0.0, f64::max);
    assert!((mid - tau).abs() / tau < 0.05, "mid τ {mid} vs {tau}");
    assert!(m.tensile_strength_xy / r.max_von_mises.value > 1.0);
    assert!(r.safety_factor.value < 1.0, "{:?}", r.safety_factor);
    assert_eq!(r.safety_factor.direction, StressDirection::LayerShear);
    assert_eq!(r.safety_factor.strength, m.tensile_strength_z);
    let analytic_sf = m.tensile_strength_z / (3f64.sqrt() * tau);
    assert!(
        r.safety_factor.value <= analytic_sf * 1.03,
        "SF {} vs analytic {analytic_sf}",
        r.safety_factor.value
    );
    assert!(r.max_layer_shear.value >= 0.97 * tau);
}

#[test]
fn infill_thinner_than_its_walls_is_not_left_out() {
    // Two walls of 1.8 mm and 0.4 mm of infill between them: an element that holds any of it has its
    // middle in a wall. See the test below for the stress.
    let sigma = 1800.0 / (30.0 * 30.0) / (0.2 * 0.2);
    let held = sigma * (1.0 - 2.0 * pla().poisson_ratio) / (1.0 - pla().poisson_ratio);
    let plane_z = |z: f64| FacetSelector::in_box([-1e9, -1e9, z - 1e-6], [1e9, 1e9, z + 1e-6]);
    let case = LoadCase::new("press").fix("below", plane_z(0.0)).force(
        "above",
        plane_z(4.0),
        [0.0, 0.0, -1800.0],
    );
    let walls = PrintModel {
        perimeters: 4,
        ..print(0.2, [0.0, 0.0, 1.0])
    };
    for h in [3.0, 8.0] {
        let a = run(&box_geo(30.0, 30.0, 4.0), &case, &walls, h);
        let told = a.result().ok().map(|r| r.max_von_mises.value);
        assert!(
            told.is_none_or(|stress| stress > 0.9 * held),
            "{told:?} MPa at h = {h} mm where the infill has {held}"
        );
    }
}

#[test]
fn a_pressed_pad_deflects_more_than_its_mesh_shows_and_a_bent_beam_does_not() {
    // 2 MPa through 1.8 mm of walls and 2.2 mm of infill, held sideways: 0.02 mm at E = 3500 MPa.
    let plane_z = |z: f64| FacetSelector::in_box([-1e9, -1e9, z - 1e-6], [1e9, 1e9, z + 1e-6]);
    let press = LoadCase::new("press").fix("below", plane_z(0.0)).force(
        "above",
        plane_z(4.0),
        [0.0, 0.0, -1800.0],
    );
    let nu = pla().poisson_ratio;
    let held = pla().youngs_modulus * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let real = 2.0 * (1.8 + 2.2 / 0.04) / held;
    let soft = print(0.2, [0.0, 0.0, 1.0]);
    let pad = run(&box_geo(30.0, 30.0, 4.0), &press, &soft, 3.0);
    let shown = pad.refined.max_deflection.value;
    assert!(shown < 0.5 * real, "{shown} mm of {real}");
    assert!(!pad.is_converged() && pad.deflects_more);
    let bend = LoadCase::new("bend").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(60.0),
        [0.0, 0.0, -10.0],
    );
    let beam = run(&box_geo(60.0, 10.0, 10.0), &bend, &soft, 3.0);
    assert!(!beam.deflects_more, "{:?}", beam.convergence);
}

#[test]
fn the_infill_of_a_pad_carries_the_load_that_is_pressed_through_it() {
    // Wall, infill and wall one after the other carry the same 2 MPa. The infill has 0.2² of the
    // stiffness; held sideways by the walls, its von Mises stress is σ (1 − 2ν) / (1 − ν) with
    // σ = 2 / 0.04 MPa, and σ itself where it is free to move sideways.
    let sigma = 1800.0 / (30.0 * 30.0) / (0.2 * 0.2);
    let held = sigma * (1.0 - 2.0 * pla().poisson_ratio) / (1.0 - pla().poisson_ratio);
    let plane_z = |z: f64| FacetSelector::in_box([-1e9, -1e9, z - 1e-6], [1e9, 1e9, z + 1e-6]);
    let case = LoadCase::new("press").fix("below", plane_z(0.0)).force(
        "above",
        plane_z(4.0),
        [0.0, 0.0, -1800.0],
    );
    let pad = box_geo(30.0, 30.0, 4.0);
    let a = run(&pad, &case, &print(0.2, [0.0, 0.0, 1.0]), 8.0);
    let stress = a.result().expect("the pad is refined").max_von_mises.value;
    assert!(
        held < stress && stress < sigma,
        "{stress} MPa in the infill, not {held} to {sigma}"
    );
}
