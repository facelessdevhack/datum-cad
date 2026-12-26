//! The limit of work of a mesh is the same with any number of threads, and the triangles that the deflection asks for do
//! not count against it.

use occt_gp::{Ax2, Dir, Pnt};
use occt_mesh::{Error, IncrementalMesh, Parameters};
use occt_parallel::work::{limited, used};
use occt_prim::api::MakeOneAxis;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Face, Shape};
use occt_topo::Builder;

fn cylinders() -> Shape {
    let all = Builder.make_compound();
    for i in 0..6 {
        let at = Pnt::new(30.0 * i as f64, 0.0, 0.0);
        let ax = Ax2::from_pnt_dir(at, Dir::new(0.1 * i as f64, 0.2, 1.0).unwrap());
        let cyl = MakeOneAxis::cylinder_axes(ax, 3.0 + i as f64, 12.0).solid().unwrap().into_shape();
        Builder.add(all.as_shape(), &cyl).unwrap();
    }
    all.into_shape()
}

/// The triangles of the mesh.
fn mesh(shape: &Shape, deflection: f64) -> usize {
    // Else the mesh that is there would be kept.
    occt_topo::brep_tools::clean(shape, false).unwrap();
    let params = Parameters { deflection, angle: 0.5, control_surface_deflection: true, ..Parameters::default() };
    let made = IncrementalMesh::perform(shape, params).unwrap();
    let faces = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape);
    faces
        .map(|f| made.result().triangulation_for_face(&Face::from_shape_unchecked(f.clone())).unwrap().triangles.len())
        .sum()
}

/// One test, because the number of threads belongs to the whole program.
#[test]
fn the_work_of_a_mesh_is_the_same_with_any_number_of_threads() {
    occt_parallel::set_threads(1);
    let shape = cylinders();
    let run = || mesh(&shape, 0.0005);
    // The first mesh has none before it to clean away, which takes some steps less.
    run();
    let (triangles, work) = limited(u64::MAX, || (run(), used())).unwrap();
    assert!(triangles > 5_000, "{triangles}");
    // Far less than the nodes take: these are not counted.
    assert!(work < 1_000 * triangles as u64, "{work} steps, {triangles} triangles");
    let limits = [0, work / 4, work / 2, work * 3 / 4, work, 2 * work];
    let ends = || limits.map(|limit| limited(limit, || (run(), used())));
    let one = ends();
    assert!(one[0].is_err() && one[5] == Ok((triangles, work)), "{one:?}");
    for threads in [3, 24] {
        occt_parallel::set_threads(threads);
        assert_eq!(ends(), one, "{threads} threads");
    }
    // A mesh that would be too large is refused, whichever face comes first.
    let balls = Builder.make_compound();
    Builder.add(balls.as_shape(), &shape).unwrap();
    Builder.add(balls.as_shape(), MakeOneAxis::sphere(10.0).solid().unwrap().as_shape()).unwrap();
    for threads in [1, 3, 24] {
        occt_parallel::set_threads(threads);
        occt_topo::brep_tools::clean(balls.as_shape(), false).unwrap();
        let params = Parameters { deflection: 1e-7, angle: 0.5, ..Parameters::default() };
        let told = IncrementalMesh::perform(balls.as_shape(), params).err();
        assert!(matches!(told, Some(Error::TooFine)), "{told:?}, {threads} threads");
    }
    occt_parallel::set_threads(0);
}
