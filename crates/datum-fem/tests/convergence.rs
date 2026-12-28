mod common;

use common::*;
use datum_fem::*;

/// The L bracket, arm B's end fixed, arm A's end pulled sideways: the inner
/// corner at (10, 10, z) carries the bending moment through a sharp 270° edge.
fn l_bracket_case() -> LoadCase {
    LoadCase::new("L bracket")
        .fix("arm B end", plane_y(40.0))
        .force("arm A end", plane_x(40.0), [0.0, -50.0, 0.0])
}

#[test]
fn reentrant_corner_is_non_converged_at_the_corner_when_judged_everywhere() {
    let g = l_bracket_geo();
    let case = l_bracket_case();
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    let settings = Settings {
        exclusion: FixtureExclusion::Off,
        ..Settings::with_mesh_size(4.0)
    };
    let a = engine().analyze(&problem, &settings).unwrap();
    eprintln!(
        "[timing] L bracket total {:.3} s ({} + {} tets): {:?}",
        a.elapsed.as_secs_f64(),
        a.coarse.elements,
        a.refined.elements,
        a.convergence
    );
    assert!(!a.is_converged());
    let Err(Convergence::NonConverged(nc)) = a.result() else {
        panic!("{:?}", a.convergence);
    };
    assert_eq!(nc.quantity, Quantity::MaxVonMises);
    assert!(
        nc.refined > nc.coarse,
        "a singular peak grows under refinement"
    );
    assert!(nc.relative_change > DEFAULT_STRESS_TOLERANCE);
    // The location names the re-entrant edge (x = y = 10, any z).
    let d = ((nc.location[0] - 10.0).powi(2) + (nc.location[1] - 10.0).powi(2)).sqrt();
    assert!(d <= a.refined.mesh_size, "location {:?}", nc.location);
}

#[test]
fn reentrant_corner_peak_is_an_edge_peak_not_the_safety_factor() {
    let g = l_bracket_geo();
    let case = l_bracket_case();
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    let a = engine()
        .analyze(&problem, &Settings::with_mesh_size(4.0))
        .unwrap();
    // The inner corner's edge and the clamp's rim, a square.
    let edges = [
        ([10.0, 10.0, 0.0], [10.0, 10.0, 10.0]),
        ([0.0, 40.0, 0.0], [10.0, 40.0, 0.0]),
        ([10.0, 40.0, 0.0], [10.0, 40.0, 10.0]),
        ([10.0, 40.0, 10.0], [0.0, 40.0, 10.0]),
        ([0.0, 40.0, 10.0], [0.0, 40.0, 0.0]),
    ];
    for s in [&a.coarse, &a.refined] {
        assert_eq!(s.field.excluded.len(), s.field.mesh.nodes.len());
        assert_eq!(s.nodes, s.field.mesh.nodes.len());
        for (p, excluded) in s.field.mesh.nodes.iter().zip(&s.field.excluded) {
            // Axis-parallel edges: the distance to the box they span.
            let distance = |(a, b): &(Vec3, Vec3)| {
                let gap = |k: usize| p[k] - p[k].clamp(a[k].min(b[k]), a[k].max(b[k]));
                (gap(0).powi(2) + gap(1).powi(2) + gap(2).powi(2)).sqrt()
            };
            let r = edges.iter().map(distance).fold(f64::INFINITY, f64::min);
            assert!(
                (r - 4.0).abs() < 1e-6 || *excluded == (r < 4.0),
                "on the {} mm mesh the zones do not end 4 mm from the edges (a node at {r} mm): \
                 the two meshes compare different places",
                s.mesh_size
            );
        }
    }
    let corner = |s: &Solution| {
        s.edge_zones
            .iter()
            .find(|z| z.edge == SingularEdge::ReentrantCorner)
            .cloned()
            .expect("the sharp inner edge is detected")
    };
    let (zc, zr) = (corner(&a.coarse), corner(&a.refined));
    eprintln!(
        "L bracket: corner zone {} → {} MPa (hot spot {:?} → {:?}); {:?}",
        zc.max_von_mises.value,
        zr.max_von_mises.value,
        zc.hot_spot_von_mises.map(|e| e.value),
        zr.hot_spot_von_mises.map(|e| e.value),
        a.convergence
    );
    let r = a.result().expect("away from the corner the stress settles");
    // The corner's peak grows under refinement (a singularity): listed, with its
    // growth, at the corner, implying a LOWER safety factor than the governing one.
    let peak = r
        .edge_peaks
        .iter()
        .find(|e| e.edge == SingularEdge::ReentrantCorner)
        .expect("the corner's peak is listed");
    assert!(peak.growth > DEFAULT_STRESS_TOLERANCE, "{peak:?}");
    assert!(peak.safety_factor.value < r.safety_factor.value);
    let at = peak.safety_factor.location;
    let d = ((at[0] - 10.0).powi(2) + (at[1] - 10.0).powi(2)).sqrt();
    assert!(d <= a.coarse.mesh_size, "peak at {at:?}");
    // The governing stress is no singular peak: at most the corner zone's
    // hot-spot stress (the outside field extrapolated to the corner), and never
    // below the stress just outside the zone.
    let hot = zc
        .hot_spot_von_mises
        .into_iter()
        .chain(zr.hot_spot_von_mises)
        .map(|e| e.value)
        .fold(0.0, f64::max);
    let outside = a
        .coarse
        .max_von_mises
        .value
        .max(a.refined.max_von_mises.value);
    assert!(r.max_von_mises.value >= outside);
    assert!(r.max_von_mises.value <= hot.max(outside) + 1e-12);
    assert!(r.max_von_mises.value < zr.max_von_mises.value);
}

#[test]
fn filleted_corner_converges() {
    // The same bracket with a 5 mm inner fillet: no singularity.
    let g = Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {0, 0, 0, 40, 10, 10};\n\
         Box(2) = {0, 0, 0, 10, 40, 10};\n\
         Box(3) = {10, 10, 0, 5, 5, 10};\n\
         Cylinder(4) = {15, 15, -1, 0, 0, 12, 5};\n\
         BooleanDifference(5) = { Volume{3}; Delete; }{ Volume{4}; Delete; };\n\
         BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Volume{5}; Delete; }\n"
            .to_string(),
    );
    let case = LoadCase::new("L bracket filleted")
        .fix("arm B end", plane_y(40.0))
        .force("arm A end", plane_x(40.0), [0.0, -50.0, 0.0]);
    let (m, p) = (pla(), PrintModel::solid());
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &m,
        print: &p,
    };
    let a = engine()
        .analyze(&problem, &Settings::with_mesh_size(3.0))
        .unwrap();
    eprintln!(
        "[timing] filleted L total {:.3} s ({} + {} tets): {:?}",
        a.elapsed.as_secs_f64(),
        a.coarse.elements,
        a.refined.elements,
        a.convergence
    );
    let s = a.result().expect("a filleted corner converges");
    assert!(s.max_von_mises.value > 0.0);
}

#[test]
fn the_refined_level_is_finer_inside_a_local_size_box_too() {
    use datum_fem::assembly::{AssemblyProblem, Body, InterfaceModel};
    let case = LoadCase::new("bar").fix("root", plane_x(0.0)).force(
        "end",
        plane_x(10.0),
        [100.0, 0.0, 0.0],
    );
    let half = |x: f64| {
        Geometry::GeoScript(format!(
            "SetFactory(\"OpenCASCADE\");\nBox(1) = {{{x}, 0, 0, 5, 10, 10}};\n"
        ))
    };
    let (whole, left, right) = (box_geo(10.0, 10.0, 10.0), half(0.0), half(5.0));
    let (material, print) = (pla(), PrintModel::solid());
    // The box covers the whole part, so its size sets every element.
    let convergence = ConvergencePolicy {
        refinement: 0.45,
        ..ConvergencePolicy::default()
    };
    let settings = Settings {
        convergence,
        local_sizes: vec![LocalSize {
            min: [-1.0; 3],
            max: [11.0; 3],
            size: 2.0,
        }],
        exclusion: FixtureExclusion::Off,
        ..Settings::with_mesh_size(5.0)
    };
    let part = Problem {
        geometry: &whole,
        case: &case,
        material: &material,
        print: &print,
    };
    let body = |geometry| Body {
        name: "half",
        geometry,
        material: &material,
        print: &print,
        surface: common::surface(geometry),
    };
    let halves = AssemblyProblem {
        bodies: vec![body(&left), body(&right)],
        case: &case,
        interface: InterfaceModel::Tied,
        bonded: Vec::new(),
        joined: Vec::new(),
        fasteners: Vec::new(),
        contact_distance: 0.3,
    };
    let engine = engine();
    let a = engine.analyze(&part, &settings).unwrap();
    let b = engine
        .analyze_assembly_with(&halves, &settings, &mut NoClassifier)
        .unwrap();
    // The longest element edge (its mid-edge node halves it) along the edge z = 0 at `x`.
    let longest = |s: &Solution, x: f64| {
        let on_edge = |p: &&Vec3| (p[0] - x).abs() < 1e-9 && p[2].abs() < 1e-9;
        let nodes = &s.field.mesh.nodes;
        let mut y: Vec<f64> = nodes.iter().filter(on_edge).map(|p| p[1]).collect();
        y.sort_by(f64::total_cmp);
        assert_eq!((y.first(), y.last()), (Some(&0.0), Some(&10.0)));
        2.0 * y.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max)
    };
    for (what, base, refined, x) in [
        ("part", &a.coarse, &a.refined, 0.0),
        ("left half", &b.coarse.bodies[0], &b.refined.bodies[0], 0.0),
        (
            "right half",
            &b.coarse.bodies[1],
            &b.refined.bodies[1],
            10.0,
        ),
    ] {
        let (base, refined) = (longest(base, x), longest(refined, x));
        assert!(
            base > 1.4 && base <= 2.0 + 1e-9,
            "{what}: {base} mm elements in a 2 mm local size box"
        );
        assert!(
            refined <= 2.0 * 0.45 + 1e-9,
            "{what}: {base} mm elements in a local size box are {refined} mm on the refined \
             mesh instead of 0.45 times that"
        );
    }
}

/// A plate of 60 × 20 × 4 mm with a hole of 0.4 mm under 10 MPa, at a mesh size of 2 mm.
fn plate_with_a_small_hole(limits: Limits, local_sizes: Vec<LocalSize>) -> Analysis {
    let g = Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {0, 0, 0, 60, 20, 4};\n\
         Cylinder(2) = {30, 10, -1, 0, 0, 6, 0.2};\n\
         BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n"
            .to_string(),
    );
    let case = LoadCase::new("pull").fix("left", plane_x(0.0)).force(
        "right",
        plane_x(60.0),
        [10.0 * 20.0 * 4.0, 0.0, 0.0],
    );
    let mut settings = Settings::with_mesh_size(2.0);
    settings.limits = limits;
    settings.local_sizes = local_sizes;
    settings.inner_rounds = vec![InnerRound {
        body: 0,
        radius: 0.2,
        length: 4.0,
        points: vec![[30.0, 10.2, 0.0], [30.0, 10.2, 4.0]],
    }];
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &pla(),
        print: &PrintModel::solid(),
    };
    engine().analyze(&problem, &settings).unwrap()
}

fn cap(element_cap: u64) -> Limits {
    Limits {
        element_cap,
        ..Limits::default()
    }
}

/// Kirsch: three times the stress far away from the hole.
fn has_the_stress_of_a_hole(a: &Analysis) {
    let r = a.result().expect("the hole is resolved");
    let stress = r.max_von_mises.value;
    assert!((stress / 30.0 - 1.0).abs() < 0.1, "{stress} MPa");
}

#[test]
fn a_hole_far_below_the_mesh_size_has_the_stress_of_a_hole() {
    has_the_stress_of_a_hole(&plate_with_a_small_hole(Limits::default(), Vec::new()));
}

#[test]
fn a_hole_in_a_box_of_small_elements_has_the_stress_of_a_hole() {
    let there = LocalSize {
        min: [29.7, 9.7, -0.1],
        max: [30.3, 10.3, 4.1],
        size: 0.1,
    };
    has_the_stress_of_a_hole(&plate_with_a_small_hole(cap(65_000), vec![there]));
}

#[test]
fn a_hole_the_mesh_cannot_resolve_has_no_safety_factor() {
    let a = plate_with_a_small_hole(cap(30_000), Vec::new());
    let Convergence::TooCoarse(t) = &a.convergence else {
        panic!("{:?}", a.convergence);
    };
    assert_eq!(t.cause, CoarseCause::InnerRound { radius: 0.2 });
    let from_axis = (t.location[0] - 30.0).hypot(t.location[1] - 10.0);
    assert!(from_axis < 1.0, "{:?}", t.location);
    // With what it asks for, it has one.
    let Remedy::Tetrahedra(n) = t.remedy else {
        panic!("{:?}", t.remedy);
    };
    let limits = Limits {
        spend_cap: true,
        ..cap(n)
    };
    has_the_stress_of_a_hole(&plate_with_a_small_hole(limits, Vec::new()));
}

#[test]
fn a_web_between_a_clamp_and_a_step_has_the_bending_stress_of_a_beam() {
    // A block of 14 mm on a web of 2 mm × 12 mm × 2.6 mm: every place in the web is nearer to the
    // clamp or to the step than a mesh size.
    let (length, width, thickness, load) = (2.0, 12.0, 2.6, 20.0);
    let g = Geometry::GeoScript(format!(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {{0, 0, 0, {}, {width}, 14}};\n\
         Box(2) = {{-1, -1, {thickness}, {}, 14, 14}};\n\
         BooleanDifference{{ Volume{{1}}; Delete; }}{{ Volume{{2}}; Delete; }}\n",
        length + 14.0,
        length + 1.0,
    ));
    let case = LoadCase::new("press").fix("clamp", plane_x(0.0)).force(
        "end",
        plane_x(length + 14.0),
        [0.0, 0.0, -load],
    );
    let problem = Problem {
        geometry: &g,
        case: &case,
        material: &pla(),
        print: &PrintModel::solid(),
    };
    // Three elements across the narrow clamp, as `datum simulate` asks for.
    let size = thickness / 3.0;
    let settings = Settings {
        local_sizes: vec![LocalSize {
            min: [-size; 3],
            max: [size, width + size, thickness + size],
            size,
        }],
        ..Settings::with_mesh_size(3.0)
    };
    let a = engine().analyze(&problem, &settings).unwrap();
    let bending = 6.0 * load * (length + 14.0) / (width * thickness * thickness);
    let r = a.result().expect("the web gets a mesh of its own");
    let beam = pla().tensile_strength_xy / bending;
    assert!(
        r.safety_factor.value < 1.1 * beam,
        "safety factor {} where a beam has {beam}",
        r.safety_factor.value
    );
}
