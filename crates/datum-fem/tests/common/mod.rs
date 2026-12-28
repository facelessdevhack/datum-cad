//! FEM tests FAIL (never skip) when Gmsh is missing, and the failure message carries the install
//! hint.
#![allow(dead_code)]

use std::path::PathBuf;

use datum_fem::{
    mesh_geometry, CurvatureSizing, Engine, FacetSelector, Geometry, Material, MeshOptions,
    Toolchain, Vec3,
};

pub fn tools() -> Toolchain {
    match Toolchain::discover() {
        Ok(t) => t,
        Err(e) => panic!("datum-fem tests need Gmsh (D10: fail, never skip): {e}"),
    }
}

pub fn work_root() -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("datum-fem-work")
}

pub fn engine() -> Engine {
    Engine::new(tools()).with_work_root(work_root())
}

/// The surface of `geometry` as triangles, at most 0.01 mm off a face of radius 3 mm.
pub fn surface(geometry: &Geometry) -> &'static [[Vec3; 3]] {
    let options = MeshOptions {
        size: 10.0,
        refinement: 1.0,
        finer_from: 1.0,
        local: Vec::new(),
        curvature: Some(CurvatureSizing {
            elements_per_turn: 40,
            min_size: 0.1,
        }),
        element_cap: 1_000_000,
        timeout: std::time::Duration::from_secs(600),
    };
    std::fs::create_dir_all(work_root()).expect("work root");
    let dir = tempfile::tempdir_in(work_root()).expect("scratch");
    let mesh = mesh_geometry(&tools(), geometry, &options, dir.path()).expect("a surface mesh");
    let corner = |n: u32| mesh.nodes[n as usize];
    let facets = mesh.boundary_facets();
    let triangles = facets.iter().map(|f| [0, 1, 2].map(|k| corner(f.nodes[k])));
    triangles.collect::<Vec<_>>().leak()
}

/// A box `[0,lx]×[0,ly]×[0,lz]` (mm) as a gmsh OpenCASCADE script.
pub fn box_geo(lx: f64, ly: f64, lz: f64) -> Geometry {
    Geometry::GeoScript(format!(
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {{0, 0, 0, {lx}, {ly}, {lz}}};\n"
    ))
}

/// An L-shaped bracket in the XY plane, 10 mm thick in Z: arm A along X
/// (`[0,40]×[0,10]`), arm B along Y (`[0,10]×[0,40]`); sharp 270° re-entrant
/// edge along Z at (10, 10).
pub fn l_bracket_geo() -> Geometry {
    Geometry::GeoScript(
        "SetFactory(\"OpenCASCADE\");\n\
         Box(1) = {0, 0, 0, 40, 10, 10};\n\
         Box(2) = {0, 0, 0, 10, 40, 10};\n\
         BooleanUnion{ Volume{1}; Delete; }{ Volume{2}; Delete; }\n"
            .to_string(),
    )
}

/// Isotropic PLA-like solid material [estimated datasheet-order values]:
/// E = 3500 MPa, ν = 0.35, XY strength 50 MPa, Z strength 30 MPa.
pub fn pla() -> Material {
    Material {
        name: "PLA".into(),
        youngs_modulus: 3500.0,
        poisson_ratio: 0.35,
        tensile_strength_xy: 50.0,
        tensile_strength_z: 30.0,
    }
}

/// Facets on the plane `x = x0` (centroid within 1e-6 mm).
pub fn plane_x(x0: f64) -> FacetSelector {
    FacetSelector::in_box([x0 - 1e-6, -1e9, -1e9], [x0 + 1e-6, 1e9, 1e9])
}

pub fn plane_y(y0: f64) -> FacetSelector {
    FacetSelector::in_box([-1e9, y0 - 1e-6, -1e9], [1e9, y0 + 1e-6, 1e9])
}
