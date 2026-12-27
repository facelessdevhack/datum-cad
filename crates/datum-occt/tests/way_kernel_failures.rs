//! A path with turns past something the kernel cannot measure: the way is open in the answer, not
//! blocked.

use datum_core::assembly::{build_graph, solve};
use datum_core::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// The kernel without collision meshes; `deaf`: it fails at every distance it is asked for.
struct NoDistance {
    inner: OcctBackend,
    deaf: bool,
}

impl NoDistance {
    fn far(&mut self) -> GeometryResult<&mut OcctBackend> {
        match self.deaf {
            true => Err(GeometryError::new("scripted: no distance")),
            false => Ok(&mut self.inner),
        }
    }
}

impl GeometryBackend for NoDistance {
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.far()?.distance(a, b)
    }
    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.far()?.separation(a, b)
    }
    fn separation_exceeds(&mut self, a: Handle, b: Handle, d: f64) -> GeometryResult<bool> {
        self.far()?.separation_exceeds(a, b, d)
    }
    fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.inner.measure_bbox(h)
    }
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.common_volume(a, b)
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.inner.volume(h)
    }
    fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cylinder(d, h)
    }
    fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cone(base, top, h)
    }
    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.inner.box3(dx, dy, dz)
    }
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.cut(a, b)
    }
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.fuse(a, b)
    }
    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.inner.translate(h, dx, dy, dz)
    }
    fn rotate(&mut self, h: Handle, x: f64, y: f64, z: f64, by: f64) -> GeometryResult<Handle> {
        self.inner.rotate(h, x, y, z, by)
    }
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.compound(parts)
    }
    fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
        self.inner.bounding_extent(h, dx, dy, dz)
    }
    fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
        self.inner.write_step(h, p)
    }
    fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
        self.inner.write_stl(h, p, d)
    }
}

// Value: protects=a part no way was found for is INDETERMINATE while a distance on its paths could not be
// measured, with the two bodies named, and NO-ORDER when everything was; fails_when=a failed measurement
// counts as a collision, or as nothing.
#[test]
fn a_distance_that_could_not_be_measured_blocks_no_way() {
    let source = "
        struct Seat { d: Length }
        fn main() {
            let frame = cut(box(12mm, 12mm, 6mm), move(box(8mm, 8mm, 3mm), 2mm, 2mm, 1.5mm));
            let key = move(box(4mm, 3mm, 2mm), 4mm, 4mm, 2mm);
            let at = move(cylinder(1mm, 1mm, datum_z()), 6mm, 6mm, 2mm);
            glue(provide(frame.seat, Seat { d: 1mm }, at), provide(key.seat, Seat { d: 1mm }, at));
            emit assembly(frame, key);
        }";
    let order = |deaf: bool| {
        let design = compile(source).design.expect("the design compiles");
        let graph = build_graph(&design);
        let inner = OcctBackend::new();
        let mut kernel = NoDistance { inner, deaf };
        solve_order(&design, &graph, &solve(&design, &graph), &mut kernel)
    };
    let measured = order(false);
    assert_eq!(
        measured.outcome,
        OrderOutcome::Blocked,
        "{}",
        measured.detail
    );
    let failed = order(true);
    assert_eq!(
        failed.outcome,
        OrderOutcome::Indeterminate,
        "{}",
        failed.detail
    );
    assert!(
        failed
            .detail
            .contains("how far `key` (part #1) is from `frame` (part #0) could not be measured"),
        "{}",
        failed.detail
    );
}
