/// Consecutive samples of the gripper sweep. Test the train's own bound because
/// the fallback through the measured midpoint can cover a straight slide by itself.
fn check_jaw_bound(design: &datum_core::ir::Design, graph: &datum_core::assembly::AssemblyGraph) {
    let step = |d: &datum_core::ir::Design, g: &datum_core::assembly::AssemblyGraph| {
        let boxes = vec![
            Some(datum_core::geom::BBox {
                min: [-30.0; 3],
                max: [30.0; 3],
            });
            g.parts.len()
        ];
        datum_core::motion_check::test_travel_bound(d, g, &boxes, 0, [3, 0], [0.0, 1.0 / 64.0])
            .expect("jaw travel")
    };
    // 6 mm per radian × 1/64 rad.
    let direct = step(design, graph);
    assert!((direct - 0.09375).abs() < 1e-10, "{direct}");

    // Insert an axial stage. Input stroke 6/64 mm, output angle
    // (6/64) tan(15°)/6 rad, second jaw at a pitch radius of 6 mm.
    let axial = datum_core::compile(include_str!("axial_jaws.datum"));
    assert!(axial.accepted(), "{:?}", axial.diagnostics);
    let axial = axial.design.expect("axial gripper");
    let g = datum_core::assembly::build_graph(&axial);
    let by_helix = step(&axial, &g);
    let want = 0.09375 * 15f64.to_radians().tan();
    assert!((by_helix - want).abs() < 1e-10, "{by_helix} vs {want}");
}
