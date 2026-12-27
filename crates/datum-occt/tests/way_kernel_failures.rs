//! Ways in past something the kernel cannot measure, or has no mesh of: open in the answer, neither
//! blocked nor clear.

use datum_core::assembly::{build_graph, solve};
use datum_core::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use datum_core::insertion::{solve_order, InsertionOrder, OrderOutcome};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// What comes of a distance it is asked for.
#[derive(Clone, Copy, Debug)]
enum Distance {
    Measured,
    Fails,
    NoNumber,
}

/// The kernel without collision meshes.
struct NoMesh {
    inner: OcctBackend,
    distance: Distance,
}

impl GeometryBackend for NoMesh {
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.separation(a, b)
    }
    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        match self.distance {
            Distance::Measured => self.inner.separation(a, b),
            Distance::Fails => Err(GeometryError::new("scripted: no distance")),
            Distance::NoNumber => Ok(f64::NAN),
        }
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

fn order(source: &str, distance: Distance) -> InsertionOrder {
    let design = compile(source).design.expect("the design compiles");
    let graph = build_graph(&design);
    let inner = OcctBackend::new();
    let mut kernel = NoMesh { inner, distance };
    solve_order(&design, &graph, &solve(&design, &graph), &mut kernel)
}

fn is(order: &InsertionOrder, outcome: OrderOutcome, why: &str) {
    assert_eq!(order.outcome, outcome, "{}", order.detail);
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=a part no way was found for is INDETERMINATE while a distance on its paths could not be
// measured, or came out as no number, with the two bodies named, and NO-ORDER when everything was;
// fails_when=a failed measurement counts as a collision, or as nothing.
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
    is(
        &order(source, Distance::Measured),
        OrderOutcome::Blocked,
        "",
    );
    for distance in [Distance::Fails, Distance::NoNumber] {
        is(
            &order(source, distance),
            OrderOutcome::Indeterminate,
            "how far `key` (part #1) is from `frame` (part #0) could not be measured",
        );
    }
}

/// A sheet in a room under a roof 0.08 mm thick, `up` mm above it, which leaves a hole of `hole` mm; and
/// `more` in there with it.
fn under_a_roof(up: f64, hole: f64, more: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
        fn main() {{
            let room = move(box(12mm, 12mm, {up}mm), 4mm, 4mm, 1mm);
            let above = move(box(12mm, 12mm, 20mm), 4mm, 4mm, 1.08mm + {up}mm);
            let hole = move(box({hole}mm, {hole}mm, 5mm), 10mm - {hole}mm / 2, 10mm - {hole}mm / 2, 1mm);
            let frame = fuse(cut(box(20mm, 20mm, 8mm), fuse(room, above, hole)), {more});
            let sheet = move(box(10mm, 10mm, 0.08mm), 5mm, 5mm, 1mm);
            let at = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 1mm);
            glue(provide(frame.seat, Seat {{ d: 1mm }}, at), provide(sheet.seat, Seat {{ d: 1mm }}, at));
            emit assembly(frame, sheet);
        }}"
    )
}

// Value: protects=bodies without a mesh are neither ordered through a wall between two looks nor, where
// they slide along each other, called clear: such a part is INDETERMINATE, with the two bodies named;
// fails_when=samples alone make a pass, or a part that is clear by its distance is undecided.
#[test]
fn without_a_mesh_nothing_passes_on_samples_alone() {
    let block = "move(box(1mm, 1mm, 4mm), 3.5mm, 3.5mm, 0.5mm)";
    for up in [0.86, 0.96] {
        let shut = order(&under_a_roof(up, 2.0, block), Distance::Measured);
        is(&shut, OrderOutcome::Blocked, "");
    }
    let open = order(&under_a_roof(0.86, 11.0, block), Distance::Measured);
    is(&open, OrderOutcome::Ordered, "");
    // It touches a post beside it all the way out.
    let post = "move(box(1.5mm, 1.5mm, 6mm), 3.5mm, 9mm, 0.5mm)";
    let slides = order(&under_a_roof(0.86, 11.0, post), Distance::Measured);
    is(
        &slides,
        OrderOutcome::Indeterminate,
        "the way of `sheet` (part #1) past `frame` (part #0) could not be measured",
    );
}
