//! The limits of a mesh are the same with any number of threads, and the triangles that the deflection asks for do not count
//! against the limit of work.

use occt_gp::{Ax2, Dir, Pnt};
use occt_mesh::face_discret::discretize_faces;
use occt_mesh::mesh_algo::Nodes;
use occt_mesh::{Error, IncrementalMesh, MeshAlgo, MeshContext, ModelData, Parameters};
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

/// The triangles of the mesh, or None where it is refused.
fn mesh(shape: &Shape, deflection: f64) -> Option<usize> {
    // Else the mesh that is there would be kept.
    occt_topo::brep_tools::clean(shape, false).unwrap();
    let params = Parameters { deflection, angle: 0.5, control_surface_deflection: true, ..Parameters::default() };
    let made = match IncrementalMesh::perform(shape, params) {
        Err(Error::TooFine) => return None,
        made => made.unwrap(),
    };
    let faces = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape);
    let of = |f: Shape| made.result().triangulation_for_face(&Face::from_shape_unchecked(f)).unwrap().triangles.len();
    Some(faces.map(of).sum())
}

/// One test, because the number of threads belongs to the whole program.
#[test]
fn the_work_of_a_mesh_is_the_same_with_any_number_of_threads() {
    occt_parallel::set_threads(1);
    let shape = cylinders();
    let run = || mesh(&shape, 0.0005);
    // The first mesh has none before it to clean away, which takes some steps less.
    run();
    let (triangles, work) = limited(u64::MAX, || (run().unwrap(), used())).unwrap();
    assert!(triangles > 5_000, "{triangles}");
    // Far less than the nodes take: these are not counted.
    assert!(work < 1_000 * triangles as u64, "{work} steps, {triangles} triangles");
    let limits = [0, work / 64, work / 32, work / 16, work / 8, work / 4, work / 2, work, 2 * work];
    let ends = || limits.map(|limit| limited(limit, || (run(), used())));
    let one = ends();
    assert!(one[0].is_err() && one[8] == Ok((Some(triangles), work)), "{one:?}");
    // Too much work while the faces are meshed is told like too many nodes, and nothing may be done after it.
    assert!(limits.iter().any(|&limit| one.contains(&Ok((None, limit)))), "{one:?}");
    for threads in [3, 24] {
        occt_parallel::set_threads(threads);
        assert_eq!(ends(), one, "{threads} threads");
    }
    // Six balls, each of them allowed, but not all together.
    let balls = Builder.make_compound();
    for i in 0..6 {
        let ball = MakeOneAxis::sphere_center(Pnt::new(30.0 * i as f64, 0.0, 0.0), 10.0).solid().unwrap();
        Builder.add(balls.as_shape(), ball.as_shape()).unwrap();
    }
    let all = Nodes::default();
    assert!(discretize_faces(&mut faces_to_mesh(balls.as_shape()), &fine(), &all).unwrap());
    let one = all.made() / 6;
    assert!(one > 3_000, "{one}");
    for threads in [1, 3, 24] {
        occt_parallel::set_threads(threads);
        let mesh = |most| discretize_faces(&mut faces_to_mesh(balls.as_shape()), &fine(), &Nodes::up_to(most));
        let told = mesh(4 * one);
        assert!(matches!(told, Err(Error::TooFine)), "{told:?}, {threads} threads");
        assert!(mesh(6 * one).unwrap());
    }
    occt_parallel::set_threads(0);
}

fn fine() -> Parameters {
    let mut params = Parameters { deflection: 0.004, angle: 0.5, in_parallel: true, ..Parameters::default() };
    params.init();
    params
}

/// The model up to the points on the edges.
fn faces_to_mesh(shape: &Shape) -> ModelData {
    occt_topo::brep_tools::clean(shape, false).unwrap();
    let mut context = MeshContext::new(shape.clone(), fine());
    assert!(context.build_model().unwrap() && context.discretize_edges() && context.heal_model());
    assert!(context.pre_process_model().unwrap());
    context.model.unwrap()
}

/// (Each face knew of those before it only, so faces that were meshed at the same time held far more nodes than allowed.)
#[test]
fn a_face_stops_when_those_behind_it_have_all_the_nodes() {
    let balls = Builder.make_compound();
    for x in [0.0, 30.0] {
        let ball = MakeOneAxis::sphere_center(Pnt::new(x, 0.0, 0.0), 10.0).solid().unwrap();
        Builder.add(balls.as_shape(), ball.as_shape()).unwrap();
    }
    let ModelData { mut faces, edges, .. } = faces_to_mesh(balls.as_shape());
    let mut mesh = |i: usize, made: &Nodes| {
        let kind = faces[i].surface.as_ref().unwrap().get_type();
        MeshAlgo::get_algo(kind, &fine()).perform(&mut faces[i], i, &edges, &fine(), made).err()
    };
    let one = Nodes::default();
    assert!(mesh(0, &one).is_none());
    let made = Nodes::up_to(one.made() * 3 / 2);
    assert!(mesh(1, &made).is_none());
    let told = mesh(0, &made);
    assert!(matches!(told, Some(Error::TooFine)), "{told:?}");
    assert_eq!(made.made(), one.made() * 3 / 2 + 1);
}
