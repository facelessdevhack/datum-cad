//! The exact bytes of a shape (`OcctBackend::exact_brep_bytes`) name it in every cache. So the same source has to give the
//! same bytes in every process and on any number of threads, and they have to tell all of the shape.

use std::path::Path;
use std::process::Command;

use datum_core::geom::{fnv1a_hex, lower_with_placements_with_warnings, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// Shapes of every origin: primitives, booleans with round and slanted faces, moves on moves, a mirror image, a group with
/// a part that is there twice, an imported body.
fn shapes(b: &mut OcctBackend) -> Vec<(&'static str, Handle)> {
    let plate = b.box3(30.0, 20.0, 5.0).expect("box");
    let hole = b.cylinder(6.0, 20.0).expect("cylinder");
    let hole = b.translate(hole, 10.0, 10.0, -5.0).expect("move");
    let sunk = b.cone(12.0, 4.0, 8.0).expect("cone");
    let sunk = b.translate(sunk, 22.0, 9.0, -1.0).expect("move");
    let part = b.cut(plate, hole).expect("cut");
    let part = b.cut(part, sunk).expect("cut");
    let ball = b.sphere(9.0).expect("sphere");
    let ball = b.translate(ball, 5.0, 10.0, 4.0).expect("move");
    let part = b.fuse(part, ball).expect("fuse");
    let turned = b.rotate(part, 0.3, 0.5, 0.7, 0.65).expect("turn");
    let turned = b.translate(turned, 0.1, -0.2, 0.3).expect("move");
    let turned = b.rotate(turned, 0.0, 0.0, 1.0, 1.5).expect("turn");
    let pair = b.compound(&[part, turned, part]).expect("group");
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/periodic_bspline_cylinder.step");
    let (read, _) = b.import_step(&file).expect("import");
    let read = b.rotate(read, 1.0, 0.0, 0.0, 0.2).expect("turn");
    vec![
        ("part", part),
        ("turned", turned),
        ("pair", pair),
        ("read", read),
    ]
}

/// The bytes of the shapes, by name.
fn all_bytes() -> Vec<(&'static str, Vec<u8>)> {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let shapes = shapes(&mut b);
    let bytes = |(name, h)| (name, b.exact_brep_bytes(h).expect("bytes that read back"));
    shapes.into_iter().map(bytes).collect()
}

/// Says in a process of its own what the bytes are.
#[test]
#[ignore = "started by the_same_shape_has_the_same_bytes_in_every_process"]
fn say_the_bytes() {
    for (name, bytes) in all_bytes() {
        // (The harness may have begun the line.)
        println!("\nbytes {name} {} {}", bytes.len(), fnv1a_hex(&bytes));
    }
}

// Value: protects=the bytes that name a shape in the caches are the same whenever and wherever it is built: in this process again, in another one, on one thread and on many; fails_when=they hold an address, the order of a hash map or a counter, or a thread that comes first decides something; why_new=no test compared two processes; seam=none; no_claim=sweeps, lofts and fillets, whose files are compared in build_ways.
#[test]
fn the_same_shape_has_the_same_bytes_in_every_process() {
    let here = all_bytes();
    assert!(here == all_bytes(), "built twice in one process");
    let said: String = here
        .iter()
        .map(|(name, bytes)| format!("bytes {name} {} {}\n", bytes.len(), fnv1a_hex(bytes)))
        .collect();
    for threads in ["1", "3", "24"] {
        let test = std::env::current_exe().expect("this test");
        let child = Command::new(test)
            .args(["--ignored", "--exact", "--nocapture", "say_the_bytes"])
            .env("RAYON_NUM_THREADS", threads)
            .env("OCCT_THREADS", threads)
            .output()
            .expect("another process");
        let out = String::from_utf8_lossy(&child.stdout);
        let there: String = (out.lines())
            .filter(|line| line.starts_with("bytes "))
            .map(|line| format!("{line}\n"))
            .collect();
        assert_eq!(there, said, "{threads} threads: {child:?}");
    }
}

/// Eight parts that are the same but for their place, two rounded ones that are joined, and another part.
const EQUAL_PARTS: &str = "
fn plate() -> Solid {
    let body = cut(box(12mm, 6mm, 4mm), move(box(8mm, 2mm, 10mm), 2mm, 2mm, -1mm));
    return cut(fillet(body, 0.5mm), move(cylinder(1mm, 30mm, datum_z()), 1mm, 1mm, -5mm));
}
fn at(x: Length) -> Solid {
    return move(rotate(plate(), 1, 0, 0, 40deg), x, 0mm, 0mm);
}
fn pair(x: Length) -> Solid {
    return move(fuse(plate(), move(plate(), 5mm, 3mm, 1mm)), x, 30mm, 0mm);
}
fn main() {
    let other = move(cut(box(5mm, 5mm, 5mm), cylinder(2mm, 40mm, datum_z())), 0mm, 60mm, 0mm);
    emit union(at(0mm), at(20mm), at(40mm), at(60mm), at(80mm), at(100mm), at(120mm), at(140mm), pair(0mm), pair(40mm), other);
}
";

// Value: protects=which of several equal parts is built and which are taken from the memo leaves no trace in the exact bytes, so a design has the same ones with the memo and without, on one thread, and with as many workers as other lowerings leave free; fails_when=an instance of the memo is not to the last byte what was built (the kernel's own copy gives faces that share a surface one each); why_new=#133, the other comparisons look at volumes and files, which were equal; seam=GeometryBackend::memo_instance, rayon's thread count (the worker limit); no_claim=imported bodies, which the memo does not take.
#[test]
fn equal_parts_have_the_same_bytes_whoever_builds_them() {
    let compiled = compile(EQUAL_PARTS);
    assert!(compiled.accepted(), "{:#?}", compiled.diagnostics);
    let design = compiled.design.expect("a design");
    // The bytes of every placed shape, and how many parts workers have built.
    let lowered = |memo: bool, parallel: bool| {
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(None);
        b.set_lowering_memo(false);
        b.set_geom_memo(memo);
        b.set_parallel_lowering(parallel);
        let before = datum_core::geom::parallel::jobs_adopted();
        let placed = lower_with_placements_with_warnings(&design, &mut b)
            .expect("lowered")
            .placements;
        let bytes: Vec<Vec<u8>> = (placed.iter())
            .map(|&(_, h)| b.exact_brep_bytes(h).expect("bytes that read back"))
            .collect();
        (bytes, datum_core::geom::parallel::jobs_adopted() - before)
    };
    let (built, _) = lowered(false, false);
    assert!(lowered(true, false).0 == built, "with the memo");
    for workers in [1, 2, 3, 8] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(workers)
            .build()
            .expect("a pool");
        let (bytes, jobs) = pool.install(|| lowered(true, true));
        assert!(jobs > 0 && bytes == built, "{workers} workers, {jobs} jobs");
    }
}
