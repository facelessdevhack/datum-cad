// Not part of Open CASCADE Technology: written for datum 2026-12-26, see NOTICE and DEPARTURES.md.
//! The ends of section lines that OCCT loses where a face passes an edge of the other one at a very flat angle.
//!
//! The edge begins in a vertex that lies on the face within the tolerance. Where the face goes through the edge a little
//! farther on, the edge is still within the tolerance of it. So the vertex/face and the edge/face steps find the vertex on
//! the face, or the whole piece of the edge, and no crossing. The section line of the two faces passes beside that vertex:
//! it leaves the face through the edge, and has no vertex there.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, as the port around it.

use occt_geom::{GeomAdaptorCurve, GeomCurve};
use occt_inttools::tools::Tools as IntTools;
use occt_topo::brep::tool as bt;
use occt_topo::nc_map::IntSet;
use occt_topo::{Builder, Face, ShapeEnum};

use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopalgo::pave_filler_3::edge_edge;
use crate::bopalgo::pave_filler_6_post::append_vertex;
use crate::bopds::{Curve, IndexedPbSet, Pave, PaveBlockHandle};
use crate::boptools::AlgoTools;
use crate::error::Result;

impl PaveFiller {
    /// New vertices where the section line crosses pieces of edges that have an end on both faces (`mv_common`), if the
    /// line does not pass that end and no piece of an edge that runs in both faces joins the end to a vertex of the line. A
    /// line without any vertex is left alone: there the faces are nearly in one place, and the line may lie anywhere.
    pub(crate) fn put_lost_ends_on_curve(
        &mut self,
        faces: [&Face; 2],
        nc: &Curve,
        mpb_on_in: &IndexedPbSet,
        mv_common: &IntSet,
    ) -> Result<Vec<i32>> {
        let mut made = Vec::new();
        let ic = nc.curve();
        let paves: Vec<i32> = nc.pave_block1().borrow().ext_paves().iter().map(|pave| pave.index()).collect();
        let (Some((t1, t2, _, _)), Some(c3d)) = (ic.bounds()?, ic.curve()) else { return Ok(made) };
        if paves.is_empty() || mv_common.iter().all(|nv| paves.contains(nv)) {
            return Ok(made);
        }
        let tol = nc.tolerance().max(nc.tangential_tolerance());
        // The ends that a piece of an edge already joins to a vertex of the line: the line only runs along that piece. (The
        // piece may lie far beside the line, where the faces cross at a flat angle, but never beside the faces.)
        let mut joined = IntSet::new();
        for pb in mpb_on_in.iter() {
            let (v1, v2) = pb.borrow().indices();
            let end = if paves.contains(&v2) { v1 } else { v2 };
            if paves.contains(&v1) != paves.contains(&v2) && mv_common.contains(&end) && self.runs_in(faces, pb, tol)? {
                joined.insert(end);
            }
        }
        let line = Builder.make_edge(Some(c3d.clone()), tol);
        for pb in mpb_on_in.iter() {
            let (ne, (v1, v2), range) = (pb.borrow().original_edge(), pb.borrow().indices(), pb.borrow().range());
            let is_common = |nv: i32| mv_common.contains(&nv);
            if ne < 0 || !(is_common(v1) || is_common(v2)) || paves.contains(&v1) || paves.contains(&v2) {
                continue;
            }
            if joined.contains(&v1) || joined.contains(&v2) {
                continue;
            }
            let boxes = [*nc.bnd_box(), *self.ds().shape_info(ne).bnd_box()];
            if boxes[0].is_out(&boxes[1]) || self.ds().shape_info(ne).has_flag() {
                continue;
            }
            let e = self.edge(ne)?;
            for common in edge_edge([&line, &e], [(t1, t2), range], &boxes, self.options.fuzzy_value(), false)? {
                if common.shape_type() != ShapeEnum::Vertex {
                    continue;
                }
                let (t, te) = IntTools::vertex_parameters(&common);
                let v = AlgoTools::make_new_vertex_ee(&line, t, &e, te)?;
                let reach = GeomAdaptorCurve::new(c3d)?.resolution(bt::tolerance_vertex(&v));
                if nc.pave_block1().borrow().contains_parameter(t, reach).is_some()
                    || !self.context.is_valid_point_for_faces(&bt::pnt(&v), faces[0], faces[1], tol)?
                {
                    continue;
                }
                AlgoTools::update_vertex_ct(ic, t, &v)?;
                let nv = append_vertex(self, v.as_shape())?;
                nc.pave_block1().borrow_mut().append_ext_pave(Pave::from(nv, t));
                made.push(nv);
            }
        }
        Ok(made)
    }

    /// Whether a piece of an edge lies on both faces all along, within the tolerance or that of the edge.
    fn runs_in(&mut self, faces: [&Face; 2], pb: &PaveBlockHandle, tol: f64) -> Result<bool> {
        let (ne, (t1, t2)) = (pb.borrow().original_edge(), pb.borrow().range());
        if ne < 0 {
            return Ok(false);
        }
        let e = self.edge(ne)?;
        let (Some(c), _, _) = bt::curve_transformed(&e)? else { return Ok(false) };
        let tol = tol.max(bt::tolerance_edge(&e));
        const PARTS: i32 = 10;
        for i in 1..PARTS {
            let p = c.d0(t1 + (t2 - t1) * f64::from(i) / f64::from(PARTS))?;
            if !self.context.is_valid_point_for_faces(&p, faces[0], faces[1], tol)? {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
