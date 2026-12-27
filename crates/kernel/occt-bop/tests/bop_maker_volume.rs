// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BOPAlgo_MakerVolume` against OCCT (`oracle/bop_maker_volume.cpp`). `CASE` picks one case; with `OCCT_DUMP` set to a
//! folder both texts of a result that differs are written there.

mod same_body;

use occt_bop::MakerVolume;
use occt_testkit::{f, golden};
use occt_topo::brep::tool;
use occt_topo::{brep_tools, top_exp, topods, Builder, IndexedMapOfShape, Shape, ShapeEnum, Vertex};
use serde_json::{json, Value};

fn all_shapes(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    m
}

fn run(c: &Shape, o: &Value) -> Value {
    let mut m = MakerVolume::new();
    m.builder.set_arguments(topods::Iterator::of(c).collect());
    m.set_intersect(o[0] == 1);
    m.set_avoid_internal_shapes(o[1] == 1);
    m.builder.set_fuzzy_value(f(&o[2]));
    m.perform();
    let b = &m.builder;
    let (e, w) = (i32::from(b.has_errors()), i32::from(b.has_warnings()));
    if e == 1 {
        return json!({ "e": e, "w": w });
    }
    let (from, to) = (all_shapes(c), all_shapes(b.shape()));
    let places = |l: &[Shape]| -> Vec<i64> {
        l.iter()
            .map(|s| match to.find_index(s) {
                0 => -2,
                i => 4 * i as i64 + s.orientation() as i64,
            })
            .collect()
    };
    json!({
        "e": e,
        "w": w,
        "s": brep_tools::write(b.shape()),
        "f": m.faces().len(),
        "h": from.iter().map(|x| places(b.modified(x))).collect::<Vec<_>>(),
        "g": from.iter().map(|x| places(b.generated(x))).collect::<Vec<_>>(),
        "d": from.iter().map(|x| i32::from(b.is_deleted(x))).collect::<Vec<_>>(),
    })
}

/// The arguments cross each other in a run that is told that they do not. A face that lies half in a solid counts as in it or
/// as outside by the one point of it that is asked, and OCCT asks another one.
fn have_no_right_answer(args: &Shape, o: &Value) -> bool {
    let faces = |crossed: i32| run(args, &json!([crossed, o[1], o[2]]))["f"].as_u64().unwrap_or(0);
    o[0] == 0 && faces(1) > faces(0)
}

/// All is the same but for the last digits of the shape.
fn is_same_body(ours: &Value, theirs: &Value) -> bool {
    let shape = |v: &Value| brep_tools::read(v["s"].as_str().unwrap_or("")).map(|r| r.shape);
    let is_same = |k: &str| ours[k] == theirs[k];
    let (Ok(a), Ok(b)) = (shape(theirs), shape(ours)) else { return false };
    ["e", "w", "f", "h", "g", "d"].into_iter().all(is_same) && same_body::other_body(&a, &b).is_none()
}

/// The corners of a shape.
fn corners(s: &Shape) -> Vec<[f64; 3]> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Vertex, &mut m);
    let at = |v: &Shape| tool::pnt(&Vertex::from_shape_unchecked(v.clone()));
    m.iter().map(at).map(|p| [p.x(), p.y(), p.z()]).collect()
}

/// The body without the edges that lie free in its solids, and these edges, each with the lowest and the highest corner of the
/// walls of its solid.
fn without_free_edges(body: &Shape) -> (Shape, Vec<(Shape, [[f64; 3]; 2])>) {
    let (rest, mut edges) = (Builder.make_compound().into_shape(), Vec::new());
    for solid in topods::Iterator::of(body) {
        let (free, shells): (Vec<Shape>, Vec<Shape>) =
            topods::Iterator::of(&solid).partition(|s| s.shape_type() == ShapeEnum::Edge);
        let bare = Builder.make_solid().into_shape();
        shells.iter().for_each(|s| Builder.add(&bare, s).unwrap());
        Builder.add(&rest, &bare).unwrap();
        let all = corners(&bare);
        let end = |far: fn(f64, f64) -> f64| [0, 1, 2].map(|i| all.iter().map(|p| p[i]).reduce(far).unwrap());
        let bounds = [end(f64::min), end(f64::max)];
        edges.extend(free.into_iter().map(|e| (e, bounds)));
    }
    (rest, edges)
}

/// Case 164: a box of 12 around the origin, which the plane z = -2 divides, a sheet in each half, and an edge from (-6, 3, -6)
/// to (2, -4, -1). The plane and a sheet divide the edge into three pieces. A box holds the straight line between two of its
/// points, so each piece lies in one half and belongs there. OCCT keeps one of them: for the others it asks a solid that has a
/// sheet by now, and takes the sheet for a wall. (The places in the history are others then, too: they count the parts.)
fn occt_loses_pieces_of_the_edge(ours: &Value, theirs: &Value) -> bool {
    let shape = |v: &Value| brep_tools::read(v["s"].as_str().unwrap()).unwrap().shape;
    let ((ours_bare, pieces), (theirs_bare, kept)) = (without_free_edges(&shape(ours)), without_free_edges(&shape(theirs)));
    let (from, to) = ([-6.0, 3.0, -6.0], [2.0, -4.0, -1.0]);
    // Where on the edge a piece begins and ends, from 0 to 1.
    let mut parts: Vec<[f64; 2]> = Vec::new();
    for (piece, [low, high]) in &pieces {
        let ends = corners(piece);
        let on_edge = |p: &[f64; 3]| {
            let t = (p[0] - from[0]) / (to[0] - from[0]);
            (0..3).all(|i| (from[i] + t * (to[i] - from[i]) - p[i]).abs() < 1e-6).then_some(t)
        };
        let in_solid = |p: &[f64; 3]| (0..3).all(|i| p[i] > low[i] - 1e-6 && p[i] < high[i] + 1e-6);
        let [Some(a), Some(b)] = [on_edge(&ends[0]), on_edge(&ends[1])] else { return false };
        if !ends.iter().all(in_solid) {
            return false;
        }
        parts.push([a.min(b), a.max(b)]);
    }
    parts.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let is_whole = parts.len() == 3
        && parts[0][0].abs() < 1e-6
        && parts.windows(2).all(|w| (w[0][1] - w[1][0]).abs() < 1e-6)
        && (parts[2][1] - 1.0).abs() < 1e-6;
    let is_same = |k: &str| ours[k] == theirs[k];
    is_whole
        && kept.len() == 1
        && ["e", "w", "f"].into_iter().all(is_same)
        && same_body::other_body(&theirs_bare, &ours_bare).is_none()
}

fn compare(golden_name: &str) {
    let one: Option<usize> = std::env::var("CASE").ok().and_then(|x| x.parse().ok());
    let (mut same, mut moved, mut right, mut other) = (0, 0, 0, Vec::new());
    for (n, c) in golden(golden_name).iter().enumerate() {
        if one.is_some_and(|o| o != n) {
            continue;
        }
        for r in c["runs"].as_array().unwrap() {
            if r["r"] == "crash" || r["r"] == "x" {
                continue;
            }
            // Each time from the text: a run changes the arguments.
            let args = brep_tools::read(c["in"].as_str().unwrap()).unwrap().shape;
            let port = run(&args, &r["o"]);
            // OCCT walks some maps in the order of addresses: what it gives with other addresses is right too.
            let all: Vec<&Value> = std::iter::once(&r["r"]).chain(r["other"].as_array().unwrap()).collect();
            match all.iter().position(|o| **o == port) {
                Some(0) => same += 1,
                Some(_) => moved += 1,
                None if have_no_right_answer(&args, &r["o"]) || is_same_body(&port, &r["r"]) => same += 1,
                None if (golden_name, n, &r["o"][0], &r["o"][1]) == ("bop_maker_volume", 164, &json!(1), &json!(0))
                    && occt_loses_pieces_of_the_edge(&port, &r["r"]) =>
                {
                    right += 1;
                }
                None => {
                    let keys: Vec<&str> =
                        ["e", "w", "s", "f", "h", "g", "d"].into_iter().filter(|k| port[*k] != r["r"][*k]).collect();
                    if let Some(d) = std::env::var_os("OCCT_DUMP") {
                        let d = std::path::PathBuf::from(d);
                        for (side, v) in [("port", &port), ("occt", &r["r"])] {
                            std::fs::write(d.join(format!("mv_{n}.{side}.brep")), v["s"].as_str().unwrap_or("")).unwrap();
                        }
                    }
                    other.push(format!("{n} {}: {keys:?}", r["o"]));
                }
            }
        }
    }
    println!("{same} equal, {moved} equal with other addresses, {right} where OCCT is wrong, {} differ", other.len());
    for o in other.iter().take(40) {
        println!("  {o}");
    }
    assert!(other.is_empty(), "{} differ", other.len());
    assert!(same > 0);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn volumes_as_occt() {
    compare("bop_maker_volume");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn some_volumes_as_occt() {
    compare("bop_maker_volume_small");
}
