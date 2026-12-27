//! A fine deflection is honest work: the limit grows with the mesh. A deflection whose mesh would not fit into memory is
//! refused.

use datum_kernel::{new_ctx, set_work_limit, Digests};

/// One test, because the limit of work belongs to the whole program.
#[test]
fn the_limit_of_work_grows_with_the_mesh() {
    let mut c = new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    });
    let ball = c.pin_mut().sphere(60.0).unwrap();
    let (mut at, mut of) = (Vec::new(), Vec::new());
    // Some 70 000 triangles, which take 150 million steps: a third of that may be done, beside the steps for the nodes.
    set_work_limit(50_000_000, 0);
    c.pin_mut()
        .triangulate(ball, 0.005, &mut at, &mut of)
        .unwrap();
    assert!(of.len() > 3 * 50_000, "{}", of.len() / 3);
    set_work_limit(1_000_000_000, 1_000_000);
    let told = c
        .pin_mut()
        .triangulate(ball, 0.000_000_2, &mut at, &mut of)
        .unwrap_err();
    assert!(
        told.what().contains("needs more than 10 million triangles"),
        "{}",
        told.what()
    );
}
