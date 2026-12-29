//! What cannot be read in a file is an error, or it does not matter. The bodies are known: a block and a drum, written by
//! this crate, in which one record after the other is made unreadable. Whatever is read then has the volume it had.

use occt_step::destep::Parameters;
use occt_step::for_datum::{import_step, write_step, StepTree};
use occt_step::step_control::WorkSession;
use occt_step::step_data::{StepModel, StepWriter};
use occt_step::step_file::step_file_read;
use occt_step::Result;
use occt_topo::{Builder, Shape};

fn as_it_is(s: &Shape, _: &WorkSession) -> Result<Shape> {
    Ok(s.clone())
}

/// A block and a drum beside it.
fn text() -> String {
    let block: Shape = occt_prim::api::MakeBox::new(10., 20., 5.).solid().unwrap().into();
    let mut at = occt_gp::Trsf::default();
    at.set_translation(&occt_gp::Vec3::new(40., 0., 0.));
    let drum = occt_prim::api::MakeOneAxis::cylinder(6., 7.).solid().unwrap().into_shape();
    let both: Shape = Builder.make_compound().into();
    Builder.add(&both, &block).unwrap();
    Builder.add(&both, &drum.moved(&occt_topo::Location::new(&at))).unwrap();
    String::from_utf8(write_step(&both, "main.stp").unwrap()).unwrap()
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties(s, false, false).unwrap().mass()
}

/// Reads a text in both ways. `None`: an error.
fn read(text: &str) -> [Option<f64>; 2] {
    let whole = import_step("main.stp", text.into(), &mut as_it_is).ok().map(|s| volume(&s));
    let tree = StepTree::new("main.stp", text.into(), None).and_then(|t| t.bodies(&mut as_it_is));
    [whole, tree.ok().map(|all| all.iter().map(|(s, _)| volume(s)).sum())]
}

const VOLUME: f64 = 1000. + std::f64::consts::PI * 36. * 7.;

fn check_volume(text: &str, expected: f64) {
    for v in read(text) {
        assert!(v.is_some_and(|v| (v - expected).abs() < 1e-6 * expected), "expected {expected}, got {v:?}");
    }
}

fn rewritten(text: &str) -> String {
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(text.into(), &mut model).unwrap();
    let mut writer = StepWriter::new(&model);
    writer.send_model().unwrap();
    String::from_utf8(writer.finish().0).unwrap()
}

#[test]
fn converted_degrees_can_have_derived_dimensions() {
    let text = text();
    let radian = "( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )";
    assert!(text.contains(radian));
    let degrees = text.replace(radian, "(CONVERSION_BASED_UNIT('DEGREE',#9002)NAMED_UNIT(*)PLANE_ANGLE_UNIT())");
    let degrees = degrees.replacen(
        "DATA;",
        &format!(
            "DATA;\n#9001 = {radian};\n\
             #9002 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.745329251994E-2),#9001);"
        ),
        1,
    );
    check_volume(&degrees, VOLUME);
    check_volume(&rewritten(&degrees), VOLUME);
    let explicit = degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT(#9003)")
        .replacen("DATA;", "DATA;\n#9003 = DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);", 1);
    check_volume(&explicit, VOLUME);
    assert!(rewritten(&explicit).contains("NAMED_UNIT(#"));
    assert_eq!(read(&degrees.replace("'DEGREE',#9002", "'DEGREE',$")), [None, None]);
    assert_eq!(read(&degrees.replace("'DEGREE',#9002", "'DEGREE',#9001")), [None, None]);
    assert_eq!(read(&degrees.replace("1.745329251994E-2", "0.")), [None, None]);
    assert_eq!(read(&degrees.replace(".RADIAN.", ".BAD.")), [None, None]);
    assert_eq!(read(&degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT($)")), [None, None]);
    assert_eq!(read(&degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT(#9001)")), [None, None]);
}

#[test]
fn the_solid_angle_can_precede_the_si_unit() {
    let text = text();
    let unit = "( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )";
    assert!(text.contains(unit));
    let reordered = text.replace(unit, "(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))");
    check_volume(&reordered, VOLUME);
    assert_eq!(read(&reordered.replace("$,.STERADIAN.", ".STERADIAN.")), [None, None]);
    assert_eq!(read(&reordered.replace(".STERADIAN.", ".BAD.")), [None, None]);
}

#[test]
fn a_bad_length_unit_must_not_change_the_scale() {
    let text = text();
    let mm = "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )";
    let inches = text.replace(mm, "(CONVERSION_BASED_UNIT('INCH',#9002)LENGTH_UNIT()NAMED_UNIT(#9003))");
    let inches = inches.replacen(
        "DATA;",
        &format!(
            "DATA;\n#9001 = {mm};\n\
             #9002 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001);\n\
             #9003 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
        ),
        1,
    );
    check_volume(&inches, VOLUME * 25.4_f64.powi(3));
    assert_eq!(read(&inches.replace("'INCH',#9002", "'INCH',#9001")), [None, None]);
    assert_eq!(read(&inches.replace(".MILLI.", ".BAD.")), [None, None]);
    assert_eq!(read(&text.replace(".MILLI.,.METRE.", ".METRE.")), [None, None]);
    assert_eq!(read(&text.replace(".MILLI.", ".BAD.")), [None, None]);
}

#[test]
fn what_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(11);
}

#[test]
#[ignore = "a minute in a release build"]
fn whatever_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(1);
}

/// Of all ways to damage a record, one in `n`.
fn damage_one_in(n: usize) {
    let text = text();
    check_volume(&text, VOLUME);
    let (head, data) = text.split_once("DATA;").unwrap();
    let records: Vec<&str> = data.split_inclusive(";\n").collect();
    let mut kinds = std::collections::BTreeMap::new();
    let (mut errors, mut harmless, mut wrong) = (0, 0, Vec::new());
    for (i, record) in records.iter().enumerate().filter(|(_, r)| r.trim_start().starts_with('#')) {
        let (number, rest) = record.split_once('=').unwrap();
        let first_of = |found: Option<usize>, with: &str| {
            let at = found?;
            let end = at + rest[at..].find([',', ')'])?;
            Some(format!("{number}={}{with}{}", &rest[..at], &rest[end..]))
        };
        let number_at = rest.find(|c: char| c.is_ascii_digit() && !rest.contains('#'));
        let reference = rest.find('#');
        let broken = [
            Some(String::new()),
            first_of(number_at, "INF"),
            first_of(number_at, "$"),
            first_of(number_at, "'a'"),
            first_of(reference, "#999999"),
            first_of(reference, "$"),
            Some(format!("{number}= NOBODY_KNOWS_THIS('');\n")),
            Some(record.replacen('(', "((", 1)),
        ];
        for (_, new) in broken.into_iter().flatten().enumerate().filter(|(k, _)| (i + k) % n == 0) {
            let body: String = records.iter().enumerate().map(|(k, r)| if k == i { &new } else { *r }).collect();
            for (way, v) in read(&format!("{head}DATA;{body}")).into_iter().enumerate() {
                match v {
                    None => errors += 1,
                    Some(v) if (v - VOLUME).abs() < 1e-6 * VOLUME => {
                        harmless += 1;
                        *kinds.entry(rest.split('(').next().unwrap().trim()).or_insert(0) += 1;
                    }
                    Some(v) => wrong.push(format!("{way} {v:.2}: {}  ->  {}", record.trim(), new.trim())),
                }
            }
        }
    }
    println!("without a consequence: {kinds:?}");
    println!("{errors} errors, {harmless} without a consequence, {} wrong", wrong.len());
    assert!(errors > 3000 / n && harmless > 50 / n);
    assert!(wrong.is_empty(), "{} are read wrong:\n{}", wrong.len(), wrong.join("\n"));
}
