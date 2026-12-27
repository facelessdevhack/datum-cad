//! P4 — the persistent geometry cache (`src/geom_cache.rs`) against the real kernel. The
//! cache must be INVISIBLE in every result: the same lowering (volumes, boxes, centroids,
//! placements, warnings), the same obligation verdicts and byte-identical STEP / STL files
//! with the cache off, cold (every cacheable shape built and stored) and warm (read back) —
//! on EVERY example (`build_ways.rs`), and here on a threaded part (helical sweeps, moved and
//! turned cutters: the locations and analytic frames the exact round trip restores), and when
//! every entry on disk is damaged (a miss, never a wrong shape).

mod common;

use std::path::{Path, PathBuf};

use common::observe::{observe as observe_on, Observed};
use common::scratch;
use datum_core::ir::Design;
use datum_core::pipeline::compile;
use datum_occt::{GeomCacheStats, OcctBackend, GEOM_CACHE_ENTRY_DIR};

/// Build `design` on a fresh backend with the cache at `cache` (`None` = off), into `dir`.
fn observe(design: &Design, cache: Option<&Path>, dir: &Path) -> (Observed, GeomCacheStats) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    // Store EVERY cacheable shape, so the warm build reads every one back (whatever the
    // machine's speed): each read-back path is exercised, deterministically.
    b.set_geom_cache_min_build(std::time::Duration::ZERO);
    let seen = observe_on(design, &mut b, dir, true);
    (seen, b.geom_cache_stats())
}

/// A printed M6 thread: a helical ridge fused onto a core, cut into moved and turned cheeks
/// and composed in unions — locations, B-spline sweeps and analytic frames everywhere.
const THREADED: &str = r#"
fn ridge(rin: Length, rtip: Length, turns: Count) -> Solid {
    let p = 1mm;
    let w0 = (rtip - rin) * tan(30deg) + p / 16.0;
    let wt = p / 16.0;
    let prof = polygon_profile([(0mm, -w0), (rtip - rin, -wt), (rtip - rin, wt), (0mm, w0)]);
    return move(sweep(prof, helix_path(rin, p, turns)), rin, 0mm, 0mm);
}
fn nut() -> Solid {
    let core = move(cylinder(4.9mm, 6mm, datum_z()), 0mm, 0mm, 0mm);
    return rotate(fuse(core, ridge(2.3mm, 3.05mm, 6)), 1, 0, 0, -90deg);
}
fn cheek(x: Length, z: Length, n: Solid) -> Solid {
    let body = move(box(14mm, 5mm, 14mm), x - 7mm, 0mm, z - 7mm);
    return cut(body, move(n, x, -0.5mm, z));
}
fn main() {
    let n = nut();
    let a = cheek(0mm, 0mm, n);
    let b = cheek(20mm, 0mm, n);
    let c = rotate(cheek(0mm, 20mm, n), 0, 0, 1, 37deg);
    let pair = union(a, b);
    emit union(pair, move(c, 3mm, 4mm, 5mm));
}
"#;

#[test]
fn a_threaded_part_reads_back_exactly() {
    let design = compile(THREADED)
        .design
        .expect("the threaded fixture compiles");
    let base = scratch("threaded");
    let cache = base.join("cache");
    let (off, _) = observe(&design, None, &base.join("off"));
    let (cold, _) = observe(&design, Some(&cache), &base.join("cold"));
    let (warm, stats) = observe(&design, Some(&cache), &base.join("warm"));
    let _ = std::fs::remove_dir_all(&base);
    for (mode, seen) in [("cold", cold), ("warm", warm)] {
        let diffs = seen.differences_through_a_cache(&off, &design);
        assert!(diffs.is_empty(), "{mode}: {}", diffs.join("\n"));
    }
    assert!(
        stats.hits > 0,
        "the warm build read nothing back: {stats:?}"
    );
    assert_eq!(
        stats.stores, 0,
        "a warm build stores nothing new: {stats:?}"
    );
}

#[test]
fn damaged_entries_are_misses_never_wrong_shapes() {
    let design = compile(THREADED)
        .design
        .expect("the threaded fixture compiles");
    let base = scratch("damaged");
    let cache = base.join("cache");
    let (off, _) = observe(&design, None, &base.join("off"));
    let (_, cold) = observe(&design, Some(&cache), &base.join("cold"));
    assert!(cold.stores > 0, "the cold build stored nothing: {cold:?}");
    // Flip one byte in the middle of every entry, and truncate one entry entirely.
    let mut entries: Vec<PathBuf> = std::fs::read_dir(cache.join(GEOM_CACHE_ENTRY_DIR))
        .expect("cache dir")
        .map(|e| e.expect("entry").path())
        .collect();
    entries.sort();
    for (i, p) in entries.iter().enumerate() {
        let mut bytes = std::fs::read(p).expect("read entry");
        if i == 0 {
            bytes.truncate(bytes.len() / 3);
        } else {
            let mid = bytes.len() / 2;
            bytes[mid] ^= 0x5a;
        }
        std::fs::write(p, &bytes).expect("write entry");
    }
    let (damaged, stats) = observe(&design, Some(&cache), &base.join("damaged"));
    let _ = std::fs::remove_dir_all(&base);
    let diffs = damaged.differences_through_a_cache(&off, &design);
    assert!(
        diffs.is_empty(),
        "a damaged cache changed the result: {diffs:?}"
    );
    // Every damaged entry was looked up and missed (and rebuilt over: the run's second
    // lowering, for the obligations, may then read the fresh entries back).
    assert!(
        stats.misses >= entries.len() as u64,
        "a damaged entry was served: {stats:?} for {} entries",
        entries.len()
    );
}

/// A part whose bodies stand under several parents: seed `n`.
fn of_shared_bodies(n: u64) -> String {
    // (xorshift: the same parts on every machine)
    let mut state = n.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
    let mut pick = move |of: u64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state % of
    };
    let mut body = |pick: &mut dyn FnMut(u64) -> u64| {
        let size = |p: &mut dyn FnMut(u64) -> u64| 6 + p(12);
        let made = match pick(5) {
            0 => format!("box({}mm, {}mm, {}mm)", size(pick), size(pick), size(pick)),
            1 | 2 => format!("cylinder({}mm, {}mm, datum_z())", size(pick), size(pick)),
            3 => format!("sphere({}mm)", size(pick)),
            _ => format!(
                "cone({}mm, {}mm, {}mm)",
                size(pick),
                2 + pick(4),
                size(pick)
            ),
        };
        let turned = match pick(3) {
            0 => made,
            1 => format!("rotate({made}, 1, 0, 0, 90deg)"),
            _ => format!("rotate({made}, 0, 1, 0, {}deg)", 5 * pick(18)),
        };
        let at = |p: &mut dyn FnMut(u64) -> u64| p(9) as i64 - 4;
        format!(
            "move({turned}, {}mm, {}mm, {}mm)",
            at(pick),
            at(pick),
            at(pick)
        )
    };
    let mut lines = vec![
        format!("let s0 = {};", body(&mut pick)),
        format!("let s1 = {};", body(&mut pick)),
        format!("let s2 = {};", body(&mut pick)),
    ];
    for k in 3..8u64 {
        let (a, b) = (pick(k), pick(k));
        let made = match pick(5) {
            0 | 1 => format!("fuse(s{a}, s{b})"),
            2 => format!("cut(s{a}, s{b})"),
            3 => format!("move(union(s{a}, s{b}), 0mm, 0mm, 0mm)"),
            _ => format!("intersect(s{a}, s{b})"),
        };
        lines.push(format!("let s{k} = {made};"));
    }
    format!(
        "fn main() {{\n    {}\n    emit s7;\n}}\n",
        lines.join("\n    ")
    )
}

// Value: protects=a shape is the same whether it was built or read back, also where two shapes made of
// one body meet again, and whatever part of the design is kept; fails_when=shapes of a lowering share
// faces of the kernel (issue #94: read back they never do, and the kernel joins them in another way);
// why_new=every other design of the cache's tests uses a body once, or is kept whole; seam=
// Lowerer::copy_for_another_parent; no_claim=which of these parts the kernel can build
#[test]
fn a_body_under_several_parents_reads_back_like_the_one_built() {
    let base = scratch("shared");
    let mut built = 0;
    // (The last four are those of the first 3000 that differed.)
    for n in (0..24).chain([309, 328, 970, 2328]) {
        let src = of_shared_bodies(n);
        let Some(design) = compile(&src).design else {
            continue; // (a cone with two ends of one size)
        };
        let (off, _) = observe(&design, None, &base.join("off"));
        built += usize::from(off.step.is_some());
        // Nothing kept, everything, and only what one of its bodies is made of.
        for kept in [7, 7, 6, 5, 4, 3] {
            let cache = base.join(format!("{n}-{kept}"));
            if kept < 7 {
                let part = compile(&src.replace("emit s7", &format!("emit s{kept}"))).design;
                observe(
                    &part.expect("a part of it"),
                    Some(&cache),
                    &base.join("part"),
                );
            }
            let (seen, _) = observe(&design, Some(&cache), &base.join("seen"));
            assert_eq!(seen.lowering, off.lowering, "{n}, s{kept} kept: {src}");
            let files = seen.step == off.step && seen.stl == off.stl;
            assert!(files, "{n}, s{kept} kept: other files: {src}");
        }
    }
    let _ = std::fs::remove_dir_all(&base);
    assert!(built > 8, "{built} of these parts can be built");
}
