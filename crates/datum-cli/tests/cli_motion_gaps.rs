//! The smallest gap of a moving pair that `datum assembly` prints, against machines whose
//! smallest gap is known from the drawing. Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::process::Command;

const HEAD: &str = "struct Way { d: Length }
fn along(d: Length) -> Solid { return rotate(cylinder(d, 10mm, datum_z()), 0, 1, 0, 90deg); }
fn up(d: Length) -> Solid { return cylinder(d, 6mm, datum_z()); }
fn block(x: Length, y: Length, z: Length, lx: Length, ly: Length, lz: Length) -> Solid {
    return move(box(lx, ly, lz), x, y, z);
}
";

fn assembly(source: &str, args: &[&str], meshes: bool) -> String {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("machine.datum");
    std::fs::write(&file, source).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .args(args)
        .arg(file.to_str().unwrap())
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" })
        .output()
        .unwrap();
    String::from_utf8(output.stdout).unwrap() + &String::from_utf8_lossy(&output.stderr)
}

/// The gap line on `car` and `other`.
fn line<'t>(text: &'t str, other: &str) -> Option<&'t str> {
    let named = |l: &&str| {
        l.trim_start().starts_with("gap: ")
            && l.contains("`car`")
            && l.contains(&format!("`{other}`"))
    };
    text.lines().find(named)
}

/// The number after `before`.
fn number(line: &str, before: &str) -> Option<f64> {
    let rest = &line[line.find(before)? + before.len()..];
    let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-'));
    rest[..end.unwrap_or(rest.len())].parse().ok()
}

/// What a line tells: the gap, the driver value there and how small it may be elsewhere.
fn told(line: &str) -> (f64, f64, Option<f64>) {
    (
        number(line, "smallest gap seen ").unwrap_or_else(|| panic!("{line}")),
        number(line, " at ").unwrap_or_else(|| panic!("{line}")),
        number(line, "it may be down to "),
    )
}

/// Fixes `part` to the base.
fn fixed(part: &str) -> String {
    format!(
        "glue(provide(base.{part}, Way {{ d: 2mm }}, up(2mm)), provide({part}.foot, Way {{ d: 2mm }}, up(2mm)));\n"
    )
}

/// A car (the solid `car`) on a rail in +X from 0 to `hi`, and beside it what `rest` makes.
fn slide(hi: f64, car: &str, rest: &str, members: &str) -> String {
    let fixed: String = members.split(", ").map(fixed).collect();
    format!(
        "{HEAD}fn main() {{
    process fdm;
    let base = block(-100mm, -100mm, -60mm, 200mm, 200mm, 2mm);
    let car = {car};
    rail(provide(base.x, Way {{ d: 2.4mm }}, along(2.4mm)), provide(car.x, Way {{ d: 2mm }}, along(2mm)), 0mm, {hi:.4}mm);
    {rest}
    {fixed}
    emit assembly(base, car, {members});
}}"
    )
}

/// The car of [`slide`] passes a post 20 mm on at 0.3 mm, from 5 mm on.
fn passing(rest: &str) -> String {
    let post = "let post = block(20mm, 6.3mm, -5mm, 4mm, 4mm, 30mm);";
    slide(
        30.0,
        "block(-15mm, -6mm, 0mm, 30mm, 12mm, 10mm)",
        &format!("{post}\n{rest}"),
        "post",
    )
}

// Value: protects=the smallest gap of a sweep is measured and told with its place, with meshes and without, also with --brief where no requirement names the pair; fails_when=the pair is dropped because its boxes stay apart, or a distance of boxes is told; why_new=no line told a gap; seam=nearest::gaps through the CLI; no_claim=the last digits of the place
#[test]
fn a_near_pair_is_told_with_its_gap_and_its_place() {
    let source = passing("");
    for meshes in [true, false] {
        let text = assembly(&source, &["--brief"], meshes);
        let line = line(&text, "post").unwrap_or_else(|| panic!("{text}"));
        let (gap, at, least) = told(line);
        assert!((gap - 0.3).abs() < 1e-9, "{line}");
        // The first sample at which the car is beside the post.
        assert!((5.0..5.3).contains(&at), "{line}");
        assert!(least.is_none_or(|l| l < 0.3), "{line}");
    }
}

// Value: protects=the short report keeps to the gap seen for a pair no requirement names; how small it may be elsewhere is told in the full report, and for a named pair in both; fails_when=--brief repeats the bound on every level stretch, or a requirement loses it; why_new=the other tests read the --brief line only; seam=gaps::print; no_claim=none
#[test]
fn the_bound_elsewhere_is_left_out_of_the_short_report_unless_asked() {
    let bound = |source: &str, args: &[&str]| {
        let text = assembly(source, args, true);
        let line = line(&text, "post").unwrap_or_else(|| panic!("{text}"));
        told(line).2
    };
    let unasked = passing("");
    assert!(bound(&unasked, &[]).is_some());
    assert_eq!(bound(&unasked, &["--brief"]), None);
    let asked = passing("obligation(clearance(car, post) >= 0.1mm, fdm);");
    assert!(bound(&asked, &[]).is_some());
    assert!(bound(&asked, &["--brief"]).is_some());
}

// Value: protects=a pair that stays beyond 2 mm is said to only where a requirement asks for it, and never with a number that was not measured; fails_when=the distance of boxes is printed, or a requirement gets no answer; why_new=as above; seam=as above; no_claim=none
#[test]
fn a_pair_beyond_two_millimetres_has_no_number() {
    let far = passing("obligation(clearance(car, post) >= 1mm, fdm);").replace("6.3mm", "9mm");
    let text = assembly(&far, &["--brief"], true);
    let asked = line(&text, "post").unwrap_or_else(|| panic!("{text}"));
    assert!(asked.ends_with("— at no sample nearer than 2mm"), "{asked}");
    let text = assembly(&far.replace("obligation(", "// "), &["--brief"], true);
    assert_eq!(line(&text, "post"), None, "{text}");
    let text = assembly(&far.replace("obligation(", "// "), &[], true);
    assert!(
        text.contains("gap: 2 other moving pair(s) at no sample nearer than 2mm"),
        "{text}"
    );
    // Through a round bore with 3.7 mm of room, which the meshes know to a few hundredths only.
    let bore = slide(
        30.0,
        "block(-15mm, -3mm, -3mm, 30mm, 6mm, 6mm)",
        "let post = move(rotate(cut(cylinder(24mm, 20mm, datum_z()), cylinder(16mm, 50mm, datum_z())), 0, 1, 0, 90deg), 10mm, 0mm, 0mm);
         obligation(clearance(car, post) >= 1mm, fdm);",
        "post",
    );
    let text = assembly(&bore, &["--brief"], true);
    let asked = line(&text, "post").unwrap_or_else(|| panic!("{text}"));
    assert!(asked.ends_with("— at no sample nearer than 2mm"), "{asked}");
}

// Value: protects=a gap that nobody measured is said to be so, also with --brief; fails_when=parts that bend are told a gap of their unbent bodies, or the line is counted as passed; why_new=as above; seam=the pairs of a flexure's sweep; no_claim=none
#[test]
fn a_pair_that_was_not_measured_is_said_to_be_so() {
    let hinge = include_str!("../../../examples/printed_living_hinge.datum");
    let text = assembly(hinge, &["--brief"], true);
    let gaps: Vec<&str> = text.lines().filter(|l| l.contains("  gap: ")).collect();
    assert!(!gaps.is_empty(), "{text}");
    assert!(
        gaps.iter().all(|l| l.ends_with("— gap not measured")),
        "{gaps:?}"
    );
}

// Value: protects=a dip narrower than the steps of the sweep is found: the samples tell 0.09 mm where two knife edges pass at 0.05 mm; fails_when=only the samples are looked at; why_new=as above; seam=Pair::nearest between the samples; no_claim=none
#[test]
fn a_dip_between_two_samples_is_found() {
    let edges = slide(
        20.0,
        "fuse(block(-3mm, -6mm, 0mm, 6mm, 6mm, 10mm), block(-0.01mm, 0mm, 0mm, 0.02mm, 2mm, 10mm))",
        "let post = fuse(block(4mm, 6mm, 0mm, 12mm, 4mm, 10mm), block(10.07mm, 2.05mm, 0mm, 0.02mm, 4mm, 10mm));",
        "post",
    );
    for meshes in [true, false] {
        let text = assembly(&edges, &["--brief"], meshes);
        let line = line(&text, "post").unwrap_or_else(|| panic!("{text}"));
        let (gap, at, _) = told(line);
        assert!((gap - 0.05).abs() < 2e-3, "{line}");
        assert!((at - 10.08).abs() < 0.03, "{line}");
    }
}

// Value: protects=what the proof of the way between two samples has measured counts for the smallest gap: a rib 0.05 mm under a shoe that takes 2 mm steps over a bed 0.6 mm under it; fails_when=the search between the samples gives up on the bed and tells 0.6 mm without a word; why_new=as above; seam=PairMotion::between; no_claim=none
#[test]
fn a_rib_the_proof_has_found_is_told() {
    let source = slide(
        512.0,
        "fuse(block(-0.1mm, -2mm, 0.6mm, 0.2mm, 4mm, 3mm), block(-0.1mm, -2mm, 3mm, 0.2mm, 4mm, 40mm))",
        "let bed = fuse(block(-5mm, -10mm, -5mm, 525mm, 20mm, 5mm), block(400.9mm, -10mm, -1mm, 0.2mm, 20mm, 1.55mm));",
        "bed",
    );
    // (Without meshes the box of the bed is 0.05 mm away all along, and the first of these poses
    // take all the measurements: the one that the proof has made there counts.)
    for meshes in [true, false] {
        let text = assembly(&source, &["--brief"], meshes);
        let line = line(&text, "bed").unwrap_or_else(|| panic!("{text}"));
        let (gap, at, _) = told(line);
        assert!(
            (gap - 0.05).abs() < 1e-3 && (at - 401.0).abs() < 0.3,
            "{line}"
        );
    }
}

// Value: protects="at no sample nearer than 2mm" is said only where that is known of every sample: the last of a long bed is 1.99 mm away; fails_when=a bound a little under 2 mm is taken for 2 mm; why_new=as above; seam=Pair::nearest at its limit; no_claim=none
#[test]
fn a_sample_just_under_two_millimetres_is_not_denied() {
    let source = slide(
        2048.0,
        "block(-2mm, -2mm, 2.2mm, 4mm, 4mm, 40mm)",
        "let bed = fuse(block(-10mm, -5mm, -5mm, 2080mm, 10mm, 5mm), block(2043mm, -5mm, -1mm, 27mm, 10mm, 1.21mm));
         obligation(clearance(car, bed) >= 0.1mm, fdm);",
        "bed",
    );
    for meshes in [true, false] {
        let text = assembly(&source, &["--brief"], meshes);
        let line = line(&text, "bed").unwrap_or_else(|| panic!("{text}"));
        let (gap, _, least) = told(line);
        assert!(
            (gap - 1.99).abs() < 1e-6 || least.is_some_and(|l| l <= 1.99),
            "{line}"
        );
    }
}

// Value: protects=where the measurements run out the line says how near the pair may come elsewhere, and never that it stays beyond 2 mm; fails_when=the smallest of the gaps measured so far decides; why_new=as above; seam=ALONE measurements of a long flat pair without meshes; no_claim=none
#[test]
fn measurements_that_run_out_claim_nothing() {
    let source = slide(
        640.0,
        "block(-2mm, -2mm, 2.2mm, 4mm, 4mm, 40mm)",
        "let ledge = fuse(block(-10mm, -5mm, -5mm, 670mm, 10mm, 5mm), block(630mm, -5mm, -1mm, 30mm, 10mm, 2.9mm));
         obligation(clearance(car, ledge) >= 0.1mm, fdm);",
        "ledge",
    );
    for meshes in [true, false] {
        let text = assembly(&source, &["--brief"], meshes);
        let line = line(&text, "ledge").unwrap_or_else(|| panic!("{text}"));
        let (gap, _, least) = told(line);
        assert!(
            (gap - 0.3).abs() < 1e-6 || least.is_some_and(|l| l <= 0.3),
            "{line}"
        );
    }
}

struct Random(u64);

impl Random {
    fn next(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((self.0 >> 33) as f64 / (1u64 << 31) as f64)
    }
}

/// The distance in the plane from a point to the rectangle `x` by `y`.
fn to_rectangle(p: [f64; 2], x: [f64; 2], y: [f64; 2]) -> f64 {
    let off = |v: f64, r: [f64; 2]| (r[0] - v).max(v - r[1]).max(0.0);
    off(p[0], x).hypot(off(p[1], y))
}

/// Holds the line on `car` and `post` against the drawing: `gap(q)` is the gap at the driver value
/// `q` from 0 to `hi`. Returns whether the line told a number.
fn agrees(text: &str, post: &str, hi: f64, gap: impl Fn(f64) -> f64, place: f64) -> bool {
    let steps = 40_000;
    let q = |k: f64| hi * (k / f64::from(steps)).clamp(0.0, 1.0);
    let k = (0..=steps)
        .min_by(|&a, &b| gap(q(a.into())).total_cmp(&gap(q(b.into()))))
        .unwrap();
    let least = (-100..=100)
        .map(|d| gap(q(f64::from(k) + f64::from(d) / 100.0)))
        .fold(f64::INFINITY, f64::min);
    let line = line(text, post).unwrap_or_else(|| panic!("{post}: {least}\n{text}"));
    if line.ends_with("at no sample nearer than 2mm") {
        assert!(least > 2.0 - 0.13, "{least}: {line}");
        return false;
    }
    let (seen, at, bound) = told(line);
    assert!(seen > least - 1e-3, "nearer than it is, {least}: {line}");
    assert!(
        seen < least + 0.012 || bound.is_some_and(|b| b < least + 2e-3),
        "not nearest, {least}: {line}"
    );
    assert!((gap(at) - seen).abs() < 1e-3 + place, "{least}: {line}");
    true
}

const ROUNDS: u64 = 3;

// Value: protects=over random posts beside a sliding car the gap told is the smallest of the whole travel, or the line says how small it may be; its place has that gap; fails_when=a wrong pose, a box or a mesh is told for the kernel's gap, or a smaller gap is passed over in silence; why_new=fixed designs do not try every place of the post; seam=nearest::gaps against the distance of a round post to the stretch the car sweeps; no_claim=none
#[test]
fn random_slides_agree_with_the_drawing() {
    let mut numbers = 0;
    for round in 0..ROUNDS {
        let mut r = Random(0x51de + round);
        let (hi, half) = (r.next(5.0, 60.0), [r.next(1.0, 9.0), r.next(1.0, 9.0)]);
        let posts: Vec<([f64; 2], f64)> = (0..5)
            .map(|_| {
                let radius = r.next(1.0, 6.0);
                let x = r.next(-half[0] - 8.0, hi + half[0] + 8.0);
                let off = radius + r.next(0.03, 2.4);
                (
                    if r.next(0.0, 1.0) < 0.7 {
                        [x, half[1] + off]
                    } else {
                        [hi + half[0] + off, r.next(-half[1], half[1])]
                    },
                    radius,
                )
            })
            .collect();
        let rest: String = posts
            .iter()
            .enumerate()
            .map(|(k, (p, radius))| {
                format!(
                    "let post{k} = move(cylinder({:.5}mm, 30mm, datum_z()), {:.5}mm, {:.5}mm, -5mm);
                     obligation(clearance(car, post{k}) >= 0.01mm, fdm);",
                    2.0 * radius, p[0], p[1]
                )
            })
            .collect();
        let car = format!(
            "block({:.5}mm, {:.5}mm, 0mm, {:.5}mm, {:.5}mm, 10mm)",
            -half[0],
            -half[1],
            2.0 * half[0],
            2.0 * half[1]
        );
        let names: Vec<String> = (0..posts.len()).map(|k| format!("post{k}")).collect();
        let source = slide(hi, &car, &rest, &names.join(", "));
        let text = assembly(&source, &["--brief"], round % 3 != 2);
        for (name, (p, radius)) in names.iter().zip(&posts) {
            let gap =
                |q: f64| to_rectangle(*p, [q - half[0], q + half[0]], [-half[1], half[1]]) - radius;
            numbers += usize::from(agrees(&text, name, hi, gap, 1e-3));
        }
    }
    assert!(numbers >= 2 * ROUNDS as usize, "{numbers}");
}

// Value: protects=as above for a lever that turns past round posts, where the dip lies between two samples and the way between them is an arc; fails_when=as above, or the chord bounds the arc; why_new=as above; seam=as above; no_claim=none
#[test]
fn random_levers_agree_with_the_drawing() {
    let mut numbers = 0;
    for round in 0..ROUNDS {
        let mut r = Random(0x1e4e + round);
        let turn = r.next(20.0, 170.0);
        let (back, length, half) = (r.next(1.0, 8.0), r.next(12.0, 60.0), r.next(1.0, 6.0));
        let posts: Vec<([f64; 2], f64)> = (0..5)
            .map(|_| {
                let (radius, at) = (r.next(1.0, 6.0), r.next(-8.0, turn + 8.0).to_radians());
                let out = length.hypot(half) + radius + r.next(0.03, 2.0);
                ([out * at.cos(), out * at.sin()], radius)
            })
            .collect();
        let rest: String = posts
            .iter()
            .enumerate()
            .map(|(k, (p, radius))| {
                format!(
                    "let post{k} = move(cylinder({:.5}mm, 30mm, datum_z()), {:.5}mm, {:.5}mm, -5mm);
                     obligation(clearance(car, post{k}) >= 0.01mm, fdm);",
                    2.0 * radius, p[0], p[1]
                )
            })
            .collect();
        let names: Vec<String> = (0..posts.len()).map(|k| format!("post{k}")).collect();
        let fixed: String = names.iter().map(|n| fixed(n)).collect();
        let source = format!(
            "{HEAD}fn main() {{
    process fdm;
    let base = block(-100mm, -100mm, -60mm, 200mm, 200mm, 2mm);
    let car = block({:.5}mm, {:.5}mm, 0mm, {:.5}mm, {:.5}mm, 10mm);
    pivot(provide(base.pin, Way {{ d: 2mm }}, up(2mm)), provide(car.bore, Way {{ d: 2.4mm }}, up(2.4mm)), 0deg, {turn:.5} * 1deg);
    {rest}
    {fixed}
    emit assembly(base, car, {});
}}",
            -back, -half, back + length, 2.0 * half, names.join(", ")
        );
        let text = assembly(&source, &["--brief"], round % 3 != 2);
        for (name, (p, radius)) in names.iter().zip(&posts) {
            let gap = |q: f64| {
                let (sin, cos) = q.to_radians().sin_cos();
                let turned = [p[0] * cos + p[1] * sin, p[1] * cos - p[0] * sin];
                to_rectangle(turned, [-back, length], [-half, half]) - radius
            };
            numbers += usize::from(agrees(
                &text,
                name,
                turn,
                gap,
                0.005_f64.to_radians() * 80.0,
            ));
        }
    }
    assert!(numbers >= 2 * ROUNDS as usize, "{numbers}");
}
