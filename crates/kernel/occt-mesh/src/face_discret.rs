// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_FaceDiscret (ModelingAlgorithms/TKMesh/BRepMesh): meshes all faces of a model.

use crate::data::{EdgeData, FaceData, ModelData, Parameters, STATUS_FAILURE, STATUS_REUSED};
use crate::error::{Error, Result};
use crate::mesh_algo::{MeshAlgo, Nodes, MOST_NODES};
use occt_parallel::work;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};

/// The steps of work that the operation may do more for each node, for what follows the meshing of the faces: the faces
/// that cross in the mesh, the closing of the mesh. (That takes up to some 1100 steps for a node.)
const STEPS_AFTER_PER_NODE: u64 = 2_000;

/// BRepMesh_FaceDiscret::performInternal. A face reads the shared edges and what it gives is stored afterwards, in the order
/// of the faces, so the faces can be meshed at the same time with the same result.
///
/// Err where the faces would get too many nodes together.
pub fn discretize_faces(model: &mut ModelData, params: &Parameters) -> Result<bool> {
    let ModelData { faces, edges, .. } = model;
    let made = Nodes::new(faces.len());
    let shared: &[EdgeData] = edges;
    let mesh = |i: usize, face: &mut FaceData| {
        if face.is_set(STATUS_FAILURE | STATUS_REUSED) {
            return None;
        }
        let Some(surface) = face.surface.as_ref() else {
            face.set_status(STATUS_FAILURE);
            return None;
        };
        let meshed = MeshAlgo::get_algo(surface.get_type(), params).perform(face, i, shared, params, &made);
        // Like too much work: the faces after this one are not wanted any more, and the first to fail gives the answer.
        Some(meshed.unwrap_or_else(|e| resume_unwind(Box::new(e))))
    };
    let all = || occt_parallel::map_mut(params.in_parallel, true, faces, &mut (), || (), |_, i, face| mesh(i, face));
    let found = catch_unwind(AssertUnwindSafe(all)).or_else(|panic| match panic.downcast::<Error>() {
        Ok(e) => Err(*e),
        Err(other) => resume_unwind(other),
    })?;
    // (A face does not know of those before it that are not done yet.)
    if made.all() > MOST_NODES {
        return Err(Error::TooFine);
    }
    // What comes after looks at every triangle that is now made.
    work::allow(made.all() as u64 * STEPS_AFTER_PER_NODE);
    for (face, meshed) in faces.iter_mut().zip(found) {
        if let Some(meshed) = meshed {
            meshed.store(face, edges);
        }
    }
    Ok(true)
}
