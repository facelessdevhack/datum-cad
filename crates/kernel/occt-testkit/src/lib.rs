// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Differential testing against OCCT 8.0.2: load a golden written by an `oracle/` program and compare floats.
//!
//! A golden is `{"oracle": name, "occt": "8.0.2", "cases": [...]}`; doubles are printed with `%.17g`, so parsing
//! one gives back the exact bits OCCT computed. Non-finite values are the strings `"inf"`, `"-inf"`, `"nan"`.

use serde_json::Value;
use std::path::PathBuf;

/// The folder of the kernel's workspace.
pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..")
}

/// Where the numbers of a golden lie. The small ones are in the repository (`goldens/`); the folder named by
/// `OCCT_GOLDENS` holds all of them. A test that needs one of the others is `#[ignore]`d.
pub fn golden_path(name: &str) -> PathBuf {
    let own = root().join("goldens").join(format!("{name}.json"));
    match std::env::var_os("OCCT_GOLDENS") {
        Some(all) if !own.exists() => PathBuf::from(all).join(format!("{name}.json")),
        _ => own,
    }
}

/// The cases of `goldens/<name>.json`. Panics with how to make it when it is missing.
pub fn golden(name: &str) -> Vec<Value> {
    let p = golden_path(name);
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| {
        panic!("{}: {e}. Make it: oracle/make_goldens.py <folder of OCCT> <folder of the answers> {name}", p.display())
    });
    let mut v: Value = serde_json::from_str(&text).expect("golden JSON");
    drop(text);
    match v["cases"].take() {
        Value::Array(cases) => cases,
        _ => panic!("{}: no cases", p.display()),
    }
}

/// The highest degree at which splines are evaluated as OCCT does it (`occt_bspl::high_degree`).
const AS_OCCT: i64 = 14;

/// Whether a case of a golden has a spline of a higher degree: as text of `BRepTools::Write`, or as numbers (7, the degree,
/// two flags, the count of the knots; 8, the count of the poles, a flag). OCCT's answers are off there, and the port's are
/// held against formulas instead (`occt-geom/tests/high_degree.rs`).
pub fn has_high_degree(case: &Value) -> bool {
    match case {
        Value::Object(parts) => parts.values().any(has_high_degree),
        Value::String(text) => text.lines().any(|line| {
            let mut numbers = line.split_ascii_whitespace().map_while(|n| n.parse::<i64>().ok());
            let (at, count) = match numbers.next() {
                Some(6) => (1, 1),
                Some(7) => (2, 1),
                Some(8) => (2, 2),
                Some(9) => (4, 2),
                _ => return false,
            };
            let flags = numbers.by_ref().take(at).filter(|n| matches!(n, 0 | 1)).count();
            flags == at && numbers.take(count).any(|degree| degree > AS_OCCT)
        }),
        Value::Array(parts) if parts.iter().any(|x| !x.is_number()) => parts.iter().any(has_high_degree),
        Value::Array(numbers) => {
            let whole = |x: &Value| x.as_f64().filter(|x| x.fract() == 0.0).map(|x| x as i64);
            let flag = |x: &Value| matches!(whole(x), Some(0 | 1));
            numbers.windows(5).any(|w| match whole(&w[0]) {
                Some(7) => whole(&w[1]).is_some_and(|n| n > AS_OCCT && n <= 25) && flag(&w[2]) && flag(&w[3]) && whole(&w[4]) > Some(1),
                Some(8) => whole(&w[1]).is_some_and(|n| n > AS_OCCT + 1 && n <= 26) && flag(&w[2]) && whole(&w[3]).is_none(),
                _ => false,
            })
        }
        _ => false,
    }
}

/// A double from a golden value.
pub fn f(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap(),
        Value::String(s) if s == "inf" => f64::INFINITY,
        Value::String(s) if s == "-inf" => f64::NEG_INFINITY,
        Value::String(s) if s == "nan" => f64::NAN,
        _ => panic!("not a number: {v}"),
    }
}

/// A list of doubles.
pub fn fs(v: &Value) -> Vec<f64> {
    v.as_array().expect("array").iter().map(f).collect()
}

/// A fixed-size array of doubles.
pub fn fa<const N: usize>(v: &Value) -> [f64; N] {
    let x = fs(v);
    x.try_into().unwrap_or_else(|x: Vec<f64>| panic!("expected {N} numbers, got {}", x.len()))
}

/// Distance in units in the last place: 0 means bit-identical (+0 and -0 count as equal; NaN equals NaN).
pub fn ulps(a: f64, b: f64) -> u64 {
    if a == b || (a.is_nan() && b.is_nan()) {
        return 0;
    }
    if a.is_nan() || b.is_nan() || a.is_infinite() || b.is_infinite() {
        return u64::MAX;
    }
    let key = |x: f64| {
        let i = x.to_bits() as i64;
        if i < 0 { i64::MIN - i } else { i }
    };
    key(a).abs_diff(key(b))
}

/// Whether a shape written by `BRepTools::Write` has a face on a ring: a line that begins with 5 among its surfaces.
pub fn has_ring(brep: &str) -> bool {
    let surfaces = brep.split("\nSurfaces ").nth(1).and_then(|s| s.split("\nTriangulations").next());
    surfaces.is_some_and(|s| s.lines().any(|l| l.starts_with("5 ")))
}

/// The box of a patch of a ring: OCCT's may be too small (DEPARTURES.md). Where the port's reaches farther, it gets
/// OCCT's number, so that only the rest is compared. `sides` are the places of the least and the greatest x, y and z.
pub fn let_ring_box_reach_farther(port: &mut [f64], occt: &[f64], sides: [(usize, usize); 3]) {
    for (least, greatest) in sides {
        port[least] = port[least].max(occt[least]);
        port[greatest] = port[greatest].min(occt[greatest]);
    }
}

/// Tracks the worst disagreement over a run of comparisons, so a test can report it and assert a budget. With
/// `OCCT_DIFFS` set, every number that differs is printed.
#[derive(Default, Debug)]
pub struct Agreement {
    pub compared: u64,
    pub exact: u64,
    pub max_ulps: u64,
    pub max_abs: f64,
    pub worst: String,
}

impl Agreement {
    pub fn check(&mut self, what: impl Fn() -> String, rust: f64, occt: f64) {
        self.compared += 1;
        let u = ulps(rust, occt);
        if u == 0 {
            self.exact += 1;
        }
        let abs = (rust - occt).abs();
        if u > 0 && std::env::var_os("OCCT_DIFFS").is_some() {
            eprintln!("{}: rust {rust:?} occt {occt:?}", what());
        }
        if u > self.max_ulps {
            self.max_ulps = u;
            self.max_abs = abs;
            self.worst = format!("{}: rust {rust:e} occt {occt:e}", what());
        }
    }
    pub fn check_all(&mut self, what: &str, rust: &[f64], occt: &[f64]) {
        assert_eq!(rust.len(), occt.len(), "{what}: length");
        for (i, (r, o)) in rust.iter().zip(occt).enumerate() {
            self.check(|| format!("{what}[{i}]"), *r, *o);
        }
    }
    /// Prints the summary (visible with --nocapture) and fails when the worst case is over `max_ulps`.
    pub fn assert_within(&self, name: &str, max_ulps: u64) {
        eprintln!(
            "{name}: {} compared, {} bit-identical ({:.2}%), worst {} ulps ({:e} abs) {}",
            self.compared,
            self.exact,
            100.0 * self.exact as f64 / self.compared.max(1) as f64,
            self.max_ulps,
            self.max_abs,
            self.worst
        );
        assert!(self.compared > 0, "{name}: nothing compared");
        assert!(self.max_ulps <= max_ulps, "{name}: worst {} ulps > {max_ulps}: {}", self.max_ulps, self.worst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn a_case_tells_the_degree_of_its_splines() {
        for (case, high) in [
            (json!({"in": "Curves 1\n7 0 0  25 26 2  9.6 -7.5\n"}), true),
            (json!({"in": "Curves 1\n7 0 0  14 26 2  9.6 -7.5\n"}), false),
            (json!({"brep": "Surfaces 1\n6 0.5 0.3 0.7 \n6 1 20 -6.18 4.1 6.0\n"}), true),
            (json!({"brep": "Surfaces 1\n9 0 0 1 0 3 3 6 4 7 2 2.3\n"}), false),
            (json!({"brep": "Surfaces 1\n9 0 0 1 0 3 17 6 4 7 2 2.3\n"}), true),
            (json!({"recs": [{"a": [0.5, 7, 25, 0, 1, 7, 0.0, 1.65]}]}), true),
            (json!({"recs": [{"a": [0.5, 7, 9, 0, 1, 7, 0.0, 1.65]}]}), false),
            (json!({"c": [8, 25, 0, -7.5, 9.6]}), true),
            (json!({"c": [8, 15, 0, -7.5, 9.6]}), false),
            (json!({"i": [7, 25, 0, 1]}), false),
        ] {
            assert_eq!(has_high_degree(&case), high, "{case}");
        }
    }
    #[test]
    fn ulps_counts_representable_steps() {
        assert_eq!(ulps(1.0, 1.0), 0);
        assert_eq!(ulps(0.0, -0.0), 0);
        assert_eq!(ulps(1.0, f64::from_bits(1.0f64.to_bits() + 1)), 1);
        assert_eq!(ulps(-1e-300, 1e-300), 2 * 1e-300f64.to_bits());
    }
}
