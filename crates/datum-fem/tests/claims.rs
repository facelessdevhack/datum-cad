mod common;

use std::path::Path;
use std::time::Duration;

use common::{box_geo, engine, pla, plane_x, tools};
use datum_fem::assembly::{
    AssemblyAnalysis, AssemblyProblem, Body, Fastener, FastenerKind, InterfaceModel,
};
use datum_fem::*;

fn geo(script: &str) -> Geometry {
    Geometry::GeoScript(format!("SetFactory(\"OpenCASCADE\");\n{script}"))
}

fn mesh_in(dir: &Path, geometry: &Geometry, size: f64) -> Result<TetMesh, FemError> {
    level_in(dir, geometry, size, 1.0)
}

fn level_in(
    dir: &Path,
    geometry: &Geometry,
    size: f64,
    refinement: f64,
) -> Result<TetMesh, FemError> {
    let options = MeshOptions {
        size: size * refinement,
        refinement,
        finer_from: refinement,
        local: Vec::new(),
        curvature: None,
        element_cap: 100_000,
        timeout: Duration::from_secs(60),
    };
    mesh_geometry(&tools(), geometry, &options, dir)
}

#[test]
fn a_step_file_in_inches_is_analysed_in_millimetres() {
    let dir = tempfile::tempdir().unwrap();
    let export = geo(
        "Geometry.OCCTargetUnit = \"MM\";\nBox(1) = {0, 0, 0, 10, 10, 10};\nSave \"box.step\";\n",
    );
    mesh_in(dir.path(), &export, 10.0).unwrap();
    let millimetres = std::fs::read_to_string(dir.path().join("box.step")).unwrap();
    // The same file with its length unit replaced by the inch of ISO 10303-41.
    let unit = "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )";
    assert_eq!(millimetres.matches(unit).count(), 1, "{millimetres}");
    let inches = millimetres
        .replace(
            unit,
            "( CONVERSION_BASED_UNIT('INCH',#90001) LENGTH_UNIT() NAMED_UNIT(#90003) )",
        )
        .replacen(
            "DATA;",
            &format!(
                "DATA;\n#90001 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#90002);\n\
                 #90002 = {unit};\n#90003 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
            ),
            1,
        );
    for (what, step, length) in [("mm", millimetres, 10.0), ("inch", inches, 254.0)] {
        let mesh = mesh_in(dir.path(), &Geometry::Step(step.into_bytes()), length).unwrap();
        let x = mesh.nodes.iter().map(|p| p[0]).fold(0.0, f64::max);
        assert!(
            (x - length).abs() < 1e-6,
            "a box 10 {what} long is meshed {x} mm long, not {length}"
        );
    }
}

#[test]
fn gmsh_config_files_in_the_work_directory_are_not_read() {
    let dir = tempfile::tempdir().unwrap();
    let part = box_geo(10.0, 5.0, 5.0);
    let clean = mesh_in(dir.path(), &part, 2.5).unwrap();
    std::fs::write(dir.path().join(".gmshrc"), "Printf(\"CONFIG READ\");\n").unwrap();
    std::fs::write(
        dir.path().join(".gmsh-options"),
        "Printf(\"CONFIG READ\");\nMesh.RandomFactor = 0.01;\n",
    )
    .unwrap();
    let mesh = mesh_in(dir.path(), &part, 2.5).unwrap();
    let config_read = || {
        ["gmsh.stdout", "gmsh.stderr"].iter().any(|log| {
            let text = std::fs::read_to_string(dir.path().join(log)).unwrap();
            text.contains("CONFIG READ")
        })
    };
    assert!(!config_read(), "gmsh reads a configuration file it finds");
    assert!(mesh == clean, "a configuration file changes the mesh");
    let printing = geo("Printf(\"CONFIG READ\");\nBox(1) = {0, 0, 0, 10, 5, 5};\n");
    mesh_in(dir.path(), &printing, 2.5).unwrap();
    assert!(config_read(), "the log does not show what a script prints");
}

#[test]
fn an_option_gmsh_does_not_know_is_an_error() {
    let dir = tempfile::tempdir().unwrap();
    let script = "Mesh.OptionOfAnotherVersion = 1;\nBox(1) = {0, 0, 0, 10, 10, 10};\n";
    match mesh_in(dir.path(), &geo(script), 10.0) {
        Err(FemError::MeshFailed { detail }) => {
            assert!(detail.contains("OptionOfAnotherVersion"), "{detail}");
        }
        other => {
            panic!("another gmsh would drop an option silently and mesh differently: {other:?}")
        }
    }
}

/// The loads on a facet (nothing at its corners, a third at each mid-edge node) and the element
/// volumes are those of straight edges.
#[test]
fn a_round_part_has_straight_element_edges() {
    let dir = tempfile::tempdir().unwrap();
    let pin = geo("Cylinder(1) = {0, 0, 0, 0, 0, 10, 5};\n");
    let mesh = mesh_in(dir.path(), &pin, 3.0).unwrap();
    let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
    for el in &mesh.elements {
        for (k, (a, b)) in edges.into_iter().enumerate() {
            let [a, b, mid] = [a, b, 4 + k].map(|i| mesh.nodes[el[i] as usize]);
            for d in 0..3 {
                assert!(
                    (mid[d] - (a[d] + b[d]) / 2.0).abs() < 1e-9,
                    "a force on this facet is applied at the wrong place: {a:?} {mid:?} {b:?}"
                );
            }
        }
    }
}

#[test]
fn two_solids_that_touch_are_not_glued() {
    let (m, print) = (pla(), PrintModel::solid());
    let geometry = geo("Box(1) = {0, 0, 0, 10, 10, 10};\nBox(2) = {10, 0, 0, 10, 10, 10};\n");
    let case = LoadCase::new("pull").fix("first", plane_x(0.0)).force(
        "second",
        plane_x(20.0),
        [100.0, 0.0, 0.0],
    );
    let problem = Problem {
        geometry: &geometry,
        case: &case,
        material: &m,
        print: &print,
    };
    match engine().analyze(&problem, &Settings::with_mesh_size(10.0)) {
        Err(FemError::Unconstrained { location, .. }) => assert!(location[0] >= 10.0 - 1e-9),
        other => panic!("two loose solids carry a load like one part: {other:?}"),
    }
}

#[cfg(unix)]
#[test]
fn a_changed_packaging_suffix_is_another_gmsh_version() {
    let dir = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    for version in ["4.14.0-git1", "4.14.0-git2", "4.14.0+ds1"] {
        let gmsh = dir.path().join(version);
        // Written by another process: a program that a test running beside this one starts could
        // inherit the open file, and Linux then refuses to run it ("text file busy").
        let write = "printf '#!/bin/sh\\necho %s\\n' \"$1\" > \"$0\" && chmod +x \"$0\"";
        let mut shell = std::process::Command::new("sh");
        shell.args(["-c", write]).arg(&gmsh).arg(version);
        assert!(shell.status().unwrap().success());
        assert_eq!(
            Toolchain::from_gmsh(&gmsh).unwrap().gmsh.version,
            version,
            "after an update of the package the results of the old gmsh stay in use"
        );
    }
}

fn body<'a>(geometry: &'a Geometry, material: &'a Material, print: &'a PrintModel) -> Body<'a> {
    Body {
        name: "member",
        geometry,
        material,
        print,
        surface: common::surface(geometry),
    }
}

fn coarse(h: f64) -> Settings {
    Settings {
        curvature: CurvatureRefinement::OFF,
        exclusion: FixtureExclusion::Off,
        ..Settings::with_mesh_size(h)
    }
}

#[test]
fn every_members_share_of_a_region_is_reported() {
    let (m, print) = (pla(), PrintModel::solid());
    // 10 x 10 mm and 10 x 5 mm in section, 20 mm apart.
    let wide = box_geo(20.0, 10.0, 10.0);
    let narrow = geo("Box(1) = {0, 30, 0, 20, 10, 5};\n");
    let tip = FacetSelector::in_box([20.0 - 1e-6, 29.0, -1.0], [20.0 + 1e-6, 41.0, 6.0]);
    let case = LoadCase::new("bend")
        .fix("wall", plane_x(0.0))
        .force("tip", tip, [0.0, 0.0, -5.0]);
    let problem = AssemblyProblem {
        bodies: vec![body(&wide, &m, &print), body(&narrow, &m, &print)],
        case: &case,
        interface: InterfaceModel::Tied,
        bonded: Vec::new(),
        joined: Vec::new(),
        fasteners: Vec::new(),
        contact_distance: 0.3,
    };
    let engine = engine();
    let a = engine
        .analyze_assembly_with(&problem, &coarse(10.0), &mut NoClassifier)
        .unwrap();
    for level in [&a.coarse, &a.refined] {
        let areas = &level.region_areas;
        let kinds: Vec<_> = areas.iter().map(|region| region.kind).collect();
        assert_eq!(kinds, [RegionKind::Fixture, RegionKind::Force]);
        for (region, expected) in areas.iter().zip([[100.0, 50.0], [0.0, 50.0]]) {
            assert_eq!(region.per_body.len(), 2, "a member without an area");
            for (got, want) in region.per_body.iter().zip(expected) {
                assert!(
                    (got - want).abs() < 1e-6,
                    "`{}`: {:?} mm² per member instead of {expected:?}: a member without its \
                     support or load goes unnoticed",
                    region.name,
                    region.per_body
                );
            }
        }
    }
}

#[test]
fn every_result_names_the_gmsh_it_came_from() {
    let (m, print) = (pla(), PrintModel::solid());
    let mut tools = tools();
    tools.gmsh.version = "4.99.9-test".into();
    let engine = Engine::new(tools).with_work_root(common::work_root());
    let bar = box_geo(20.0, 10.0, 10.0);
    let case = LoadCase::new("pull").fix("wall", plane_x(0.0)).force(
        "end",
        plane_x(20.0),
        [100.0, 0.0, 0.0],
    );
    let part = Problem {
        geometry: &bar,
        case: &case,
        material: &m,
        print: &print,
    };
    let two = AssemblyProblem {
        bodies: vec![body(&bar, &m, &print); 2],
        case: &case,
        interface: InterfaceModel::Tied,
        bonded: Vec::new(),
        joined: Vec::new(),
        fasteners: Vec::new(),
        contact_distance: 0.3,
    };
    let part = engine.analyze(&part, &coarse(10.0)).unwrap();
    let two = engine.analyze_assembly_with(&two, &coarse(10.0), &mut NoClassifier);
    for version in [part.gmsh_version, two.unwrap().gmsh_version] {
        assert_eq!(
            version, "4.99.9-test",
            "a result cannot be traced to its mesher"
        );
    }
}

/// A bolt from a plate into a base 1 mm below it. With `clamped` its head and its thread bear on
/// clamped faces alone, so that no part of the structure carries its force.
fn bolted(clamped: bool) -> Result<AssemblyAnalysis, FemError> {
    let (m, print) = (pla(), PrintModel::solid());
    let hole = "BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n";
    let base = geo(&format!(
        "Box(1) = {{0, 0, 0, 20, 20, 10}};\nBox(2) = {{8, 8, 2, 4, 4, 8}};\n{hole}"
    ));
    let plate = geo(&format!(
        "Box(1) = {{0, 0, 11, 20, 20, 10}};\nBox(2) = {{7, 7, 11, 6, 6, 10}};\n{hole}"
    ));
    let held = FacetSelector::predicate(format!("held {clamped}"), move |f| {
        let c = f.centroid;
        let in_hole = (0..2).all(|d| (c[d] - 10.0).abs() < 2.1) && c[2] < 10.0;
        c[0] < 1e-6 || clamped && (in_hole || c[2] > 21.0 - 1e-6)
    });
    let case =
        LoadCase::new("push")
            .fix("held", held)
            .force("side", plane_x(20.0), [0.0, 0.0, -5.0]);
    let problem = AssemblyProblem {
        bodies: vec![body(&base, &m, &print), body(&plate, &m, &print)],
        case: &case,
        interface: InterfaceModel::Contact { friction: 0.3 },
        bonded: Vec::new(),
        joined: Vec::new(),
        fasteners: vec![Fastener {
            name: "bolt".into(),
            kind: FastenerKind::Bolt {
                head: 1,
                base: 0,
                stiffness: 200_000.0,
                head_radius: 7.0,
                hole_radius: 3.0,
                head_offset: 11.0,
            },
            origin: [10.0, 10.0, 10.0],
            axis: [0.0, 0.0, -1.0],
            engaged: 8.0,
            radius: 3.0,
            tie_tolerance: 0.3,
            preload: 100.0,
        }],
        contact_distance: 0.3,
    };
    engine().analyze_assembly_with(&problem, &coarse(10.0), &mut NoClassifier)
}

#[test]
fn a_joint_whose_preload_is_not_measured_gives_no_result() {
    let a = bolted(false).unwrap();
    assert!(a.refined.fasteners[0].preload.is_some());
    match bolted(true) {
        Err(FemError::PreloadNotApplied { name, .. }) => assert_eq!(name, "bolt"),
        other => panic!(
            "a joint analysed without its clamping is reported as measured: {:?}",
            other.map(|a| a.refined.fasteners)
        ),
    }
}

#[test]
fn a_part_is_refused_by_the_elements_it_has_not_by_their_estimate() {
    let dir = tempfile::tempdir().unwrap();
    for (name, geometry, size) in [
        ("cube", box_geo(20.0, 20.0, 20.0), 2.5),
        ("plate", box_geo(40.0, 40.0, 3.0), 3.0),
        ("ball", geo("Sphere(1) = {0, 0, 0, 10};\n"), 2.0),
    ] {
        let mesh = |element_cap| {
            let options = MeshOptions {
                size,
                refinement: 1.0,
                finer_from: 1.0,
                local: Vec::new(),
                curvature: None,
                element_cap,
                timeout: Duration::from_secs(60),
            };
            mesh_geometry(&tools(), &geometry, &options, dir.path())
        };
        let count = mesh(100_000).unwrap().elements.len() as u64;
        let at_the_cap = mesh(count).map(|m| m.elements.len() as u64);
        assert_eq!(
            at_the_cap,
            Ok(count),
            "a {name} of {count} elements is refused at a cap of {count}"
        );
        match mesh(count - 1) {
            Err(FemError::ElementCapExceeded {
                count: counted,
                estimated: false,
                ..
            }) => assert_eq!(counted, count),
            other => panic!(
                "a {name} of {count} elements at a cap of one less: {:?}",
                other.map(|m| m.elements.len())
            ),
        }
    }
}

/// Two plates joined by a printed screw with a flat head and by a bought bolt, pressed down.
fn screwed_and_bolted(preload: f64) -> AssemblyAnalysis {
    let (m, print) = (pla(), PrintModel::solid());
    let cut = "BooleanDifference{ Volume{1}; Delete; }{ Volume{2}; Volume{3}; Delete; }\n";
    let base = geo(&format!(
        "Box(1) = {{0, 0, 0, 40, 20, 10}};\nCylinder(2) = {{10, 10, 2, 0, 0, 8, 3}};\n\
         Box(3) = {{28, 8, 2, 4, 4, 8}};\n{cut}"
    ));
    let plate = geo(&format!(
        "Box(1) = {{0, 0, 10, 40, 20, 8}};\nCylinder(2) = {{10, 10, 10, 0, 0, 8, 3.3}};\n\
         Box(3) = {{27.25, 7.25, 10, 5.5, 5.5, 8}};\n{cut}"
    ));
    let screw = geo(
        "Cylinder(1) = {10, 10, 3, 0, 0, 15, 3};\nCylinder(2) = {10, 10, 18, 0, 0, 3, 5};\n\
         BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n",
    );
    let end = FacetSelector::in_box([40.0 - 1e-6, -1.0, 10.1], [40.0 + 1e-6, 21.0, 17.9]);
    let case =
        LoadCase::new("press")
            .fix("wall", plane_x(0.0))
            .force("end", end, [0.0, 0.0, -20.0]);
    let fastener = |name: &str, x: f64, radius, kind| Fastener {
        name: name.into(),
        kind,
        origin: [x, 10.0, 10.0],
        axis: [0.0, 0.0, -1.0],
        engaged: 7.0,
        radius,
        tie_tolerance: 0.6,
        preload,
    };
    let problem = AssemblyProblem {
        bodies: [&base, &plate, &screw]
            .map(|g| body(g, &m, &print))
            .to_vec(),
        case: &case,
        interface: InterfaceModel::Tied,
        bonded: Vec::new(),
        joined: Vec::new(),
        fasteners: vec![
            fastener(
                "screw",
                10.0,
                3.05,
                FastenerKind::PrintedScrew {
                    screw: 2,
                    receiver: 0,
                },
            ),
            fastener(
                "bolt",
                30.0,
                3.0,
                FastenerKind::Bolt {
                    head: 1,
                    base: 0,
                    stiffness: 200_000.0,
                    head_radius: 4.25,
                    hole_radius: 2.75,
                    head_offset: 8.0,
                },
            ),
        ],
        contact_distance: 0.45,
    };
    engine()
        .analyze_assembly_with(&problem, &coarse(10.0), &mut NoClassifier)
        .unwrap()
}

/// LANGUAGE.md 9.2: `tied()` applies no preload by design.
#[test]
fn a_tied_joint_is_not_preloaded_and_says_so() {
    let (loose, preloaded) = (screwed_and_bolted(0.0), screwed_and_bolted(65.0));
    for (without, with) in [
        (&loose.coarse, &preloaded.coarse),
        (&loose.refined, &preloaded.refined),
    ] {
        assert_eq!((without.bodies.len(), with.bodies.len()), (3, 3));
        for (a, b) in without.bodies.iter().zip(&with.bodies) {
            let (a, b) = (&a.field, &b.field);
            assert!(!a.stress.is_empty(), "a member without a stress field");
            assert!(a.mesh == b.mesh, "the preload changes the mesh");
            let answers = |v: &f64| *v > 0.0;
            assert!(a.von_mises.iter().any(answers), "no answer to the load");
            assert!(
                a.stress == b.stress && a.displacement == b.displacement,
                "a preload changes the stress of a tied joint"
            );
        }
        let names: Vec<&str> = with.fasteners.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["screw", "bolt"]);
        for f in &with.fasteners {
            let note = f.note.as_deref().unwrap_or_default();
            assert!(
                f.preload.is_none() && note.contains("no preload"),
                "`{}` is shown as preloaded, but nothing clamps the joint: {f:?}",
                f.name
            );
        }
    }
}

#[test]
fn the_refined_mesh_is_finer_whatever_the_size_of_the_base_one() {
    // Flat bodies have one layer of elements at a coarse size, so 1 / 0.6² as many are finer.
    let dir = tempfile::tempdir().unwrap();
    for (x, y, z) in [(30.0, 30.0, 4.0), (20.0, 10.0, 10.0), (40.0, 10.0, 10.0)] {
        for size in [30.0, 8.0, 5.0, 4.0] {
            let level = |refinement: f64| {
                let mesh = level_in(dir.path(), &box_geo(x, y, z), size, refinement);
                mesh.unwrap().elements.len() as f64
            };
            let (base, refined) = (level(1.0), level(0.6));
            assert!(
                refined > base / 0.6,
                "{x} x {y} x {z} mm at {size} mm: {base} and {refined} tetrahedra"
            );
        }
    }
}
