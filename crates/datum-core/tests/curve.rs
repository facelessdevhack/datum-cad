use datum_core::curve::Curve;
use datum_core::diag::Diagnostic;
use datum_core::eval::DEFAULT_FUEL;
use datum_core::units::Dimension;

fn build(src: &str, fuel: &mut u64) -> Result<Curve, Diagnostic> {
    let lexed = datum_core::lexer::lex(src);
    assert!(lexed.errors.is_empty(), "{:?}", lexed.errors);
    let parsed = datum_core::parser::parse(lexed.tokens, src.len());
    assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
    let checked = datum_core::typeck::check_program(&parsed.program);
    assert!(!checked.has_errors(), "{:?}", checked.diagnostics);
    Curve::compile(&parsed.program, "f", fuel)
}

fn curve(src: &str) -> Curve {
    let mut fuel = DEFAULT_FUEL;
    build(src, &mut fuel).expect("curve")
}

#[test]
fn owned_dimensioned_expression() {
    let c = curve("fn f(a: Angle) -> Length { return 3mm + 2mm * (a / 1rad); }");
    let mut fuel = DEFAULT_FUEL;
    assert_eq!(c.input(), Dimension::Angle);
    assert_eq!(c.output(), Dimension::Length);
    assert_eq!(c, c.clone());
    assert!(format!("{c:?}").contains("Mul"));
    assert_eq!(c.value(0.125, &mut fuel).expect("point"), 3.25);
    let b = c.bounds(-1.0, 3.0, &mut fuel).expect("bounds");
    // f(-1) = 1, f(3) = 9 and f' = 2 mm/rad.
    assert!(b.value.lo <= 1.0 && b.value.hi >= 9.0);
    assert!(b.value.lo > 0.999999 && b.value.hi < 9.000001);
    assert!(b.slope.lo <= 2.0 && b.slope.hi >= 2.0);
    assert!(b.slope.hi - b.slope.lo < 1e-12);
}

#[test]
fn only_unary_number_functions() {
    for src in [
        "fn f() -> Count { return 1; }",
        "fn f(x: Count, y: Count) -> Count { return x+y; }",
        "fn f(x: Count) -> Bool { return x > 0; }",
        "fn f(x: Bool) -> Count { return 1; }",
    ] {
        let mut fuel = DEFAULT_FUEL;
        let err = build(src, &mut fuel).expect_err(src);
        assert!(err.message.contains("one number"), "{err:?}");
    }
}

#[test]
fn math_functions_keep_units_and_bound_slopes() {
    // At x=0, atan2(x,2) and asin(x/2) have slope 1/2, acos(x/2) has -1/2.
    let cases = [
        ("sin(x * 1rad)", 0.0, 1.0),
        ("cos(x * 1rad)", 1.0, 0.0),
        ("tan(x * 1rad)", 0.0, 1.0),
        ("asin(x / 2) / 1rad", 0.0, 0.5),
        ("acos(x / 2) / 1rad", std::f64::consts::FRAC_PI_2, -0.5),
        ("atan2(x * 1mm, 2mm) / 1rad", 0.0, 0.5),
        ("hypot(x + 3, 4)", 5.0, 0.6),
        ("sqrt(x + 4)", 2.0, 0.25),
        ("min(x + 2, 1)", 1.0, 0.0),
        ("max(x, -1)", 0.0, 1.0),
    ];
    let mut fuel = DEFAULT_FUEL;
    for (expr, value, slope) in cases {
        let c = curve(&format!("fn f(x: Count) -> Count {{ return {expr}; }}"));
        assert!((c.value(0.0, &mut fuel).expect(expr) - value).abs() < 1e-14);
        let b = c.bounds(-0.1, 0.1, &mut fuel).expect(expr);
        assert!(b.value.lo <= value && b.value.hi >= value, "{expr} {b:?}");
        assert!(b.slope.lo <= slope && b.slope.hi >= slope, "{expr} {b:?}");
    }
}

#[test]
fn default_argument_let_lists_and_loops() {
    let c = curve(
        "fn scale(y: Count, z: Count = y + 1) -> Count { return z * 2; }
        fn f(x: Count) -> Count {
            let ys = [scale(x + i) for i in 0..3];
            let zs = concat([x], [y - 1 for y in ys]);
            for i in 0..len(zs) { if i > 2 { return zs[i]; } }
            return 0;
        }",
    );
    let mut fuel = DEFAULT_FUEL;
    // zs[3] = 2(x+2+1)-1.
    assert_eq!(c.value(-1.0, &mut fuel).expect("loop"), 3.0);
    let b = c.bounds(1.0, 4.0, &mut fuel).expect("loop bounds");
    assert!(b.value.lo <= 7.0 && b.value.hi >= 13.0);
    assert!(b.slope.lo <= 2.0 && b.slope.hi >= 2.0);
}

#[test]
fn if_checks_joins_and_bounds_only_the_active_domains() {
    let c = curve(
        "fn f(x: Count) -> Count {
        if x < 0 { return -x; }
        if 2 <= x { return 2; }
        return x;
    }",
    );
    let mut fuel = DEFAULT_FUEL;
    let b = c.bounds(-1.0, 3.0, &mut fuel).expect("across cuts");
    assert!(b.value.lo >= -1e-12 && b.value.hi <= 2.0 + 1e-12, "{b:?}");
    assert!(b.slope.lo <= -1.0 && b.slope.hi >= 1.0);
    assert_eq!(c.value(3.0, &mut fuel).expect("right"), 2.0);
    let src = "fn f(x: Count) -> Count { if x < 2 { return x; } return 5; }";
    let err = build(src, &mut fuel).expect_err("jump at x=2");
    assert!(
        err.message.contains("jump") && err.message.contains('3'),
        "{err:?}"
    );
    assert_eq!(err.span.start, src.find("x <").expect("guard"));
}

#[test]
fn refuses_variable_structure_and_unsupported_work() {
    let mut fuel = DEFAULT_FUEL;
    for body in [
        "let ys = [i for i in 0..x]; return len(ys);",
        "for i in 0..x { return i; } return 0;",
        "let ys = [1,2]; return ys[x];",
        "require(x > 0); return x;",
    ] {
        let src = format!("fn f(x: Count) -> Count {{ {body} }}");
        let err = build(&src, &mut fuel).expect_err(body);
        assert!(err.message.contains("curve"), "{err:?}");
    }
}

const LIFT: &str = "fn f(a: Angle) -> Length { return 10mm * (1 - cos(a)); }";

#[test]
fn lift_square_and_singularities() {
    let mut fuel = DEFAULT_FUEL;
    let c = curve(LIFT);
    let b = c
        .bounds(0.0, std::f64::consts::TAU, &mut fuel)
        .expect("one turn");
    // 10(1-cos a) and 10 sin a, in mm and mm/rad.
    assert!(b.value.lo <= 0.0 && b.value.hi >= 20.0);
    assert!(b.value.lo > -1e-12 && b.value.hi < 20.0 + 1e-12, "{b:?}");
    assert!(b.slope.lo <= -10.0 && b.slope.hi >= 10.0);
    assert!(b.slope.lo > -10.0 - 1e-12 && b.slope.hi < 10.0 + 1e-12);
    let c = curve("fn f(x: Count) -> Count { return x * x; }");
    let b = c.bounds(-1.0, 2.0, &mut fuel).expect("square");
    assert_eq!(b.value.lo, 0.0);
    assert!((4.0..=4.0 + 1e-14).contains(&b.value.hi));
    assert!(b.slope.lo <= -2.0 && b.slope.hi >= 4.0);

    for (expr, lo, hi, reason) in [
        ("1 / (x - 1)", 0.0, 2.0, "zero"),
        ("sqrt(x)", 0.0, 1.0, "unbounded slope"),
        ("tan(x * 1rad)", 1.0, 2.0, "pole"),
        ("asin(x) / 1rad", -1.0, 0.5, "unbounded slope"),
        ("atan2(x * 1mm, -1mm) / 1rad", -1.0, 1.0, "jump"),
    ] {
        let c = curve(&format!("fn f(x: Count) -> Count {{ return {expr}; }}"));
        let err = c.bounds(lo, hi, &mut fuel).expect_err(expr);
        assert!(err.message.contains(reason), "{expr}: {err:?}");
    }
}

struct Random(u64);
impl Random {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
        (self.0 >> 32) as u32
    }
    fn unit(&mut self) -> f64 {
        f64::from(self.next()) / 4294967296.0
    }

    fn expression(&mut self, depth: u32) -> (String, Box<dyn Fn(f64) -> f64>) {
        if depth == 0 {
            return ("x".into(), Box::new(|x| x));
        }
        let (a, left) = self.expression(depth - 1);
        let other_depth = self.next() % depth;
        let (b, right) = self.expression(other_depth);
        match self.next() % 14 {
            0 => (format!("({a}+{b})"), Box::new(move |x| left(x) + right(x))),
            1 => (format!("({a}-{b})"), Box::new(move |x| left(x) - right(x))),
            2 => (format!("({a}*{b})"), Box::new(move |x| left(x) * right(x))),
            3 => (
                format!("({a}/hypot(1,{b}))"),
                Box::new(move |x| left(x) / 1f64.hypot(right(x))),
            ),
            4 => (
                format!("min({a},{b})"),
                Box::new(move |x| left(x).min(right(x))),
            ),
            5 => (
                format!("max({a},{b})"),
                Box::new(move |x| left(x).max(right(x))),
            ),
            6 => (format!("sin({a}*1rad)"), Box::new(move |x| left(x).sin())),
            7 => (format!("cos({a}*1rad)"), Box::new(move |x| left(x).cos())),
            8 => (
                format!("hypot({a},{b})"),
                Box::new(move |x| left(x).hypot(right(x))),
            ),
            9 => (
                format!("sqrt(hypot({a},1))"),
                Box::new(move |x| left(x).hypot(1.0).sqrt()),
            ),
            10 => (
                format!("(atan2({a}*1mm,2mm)/1rad)"),
                Box::new(move |x| left(x).atan2(2.0)),
            ),
            11 => (
                format!("(asin(0.5*sin({a}*1rad))/1rad)"),
                Box::new(move |x| (0.5 * left(x).sin()).asin()),
            ),
            12 => (
                format!("(acos(0.5*cos({a}*1rad))/1rad)"),
                Box::new(move |x| (0.5 * left(x).cos()).acos()),
            ),
            _ => (
                format!("tan(0.5rad*sin({a}*1rad))"),
                Box::new(move |x| (0.5 * left(x).sin()).tan()),
            ),
        }
    }
}

#[test]
fn seeded_random_expressions_enclose_values_and_secants() {
    let mut rng = Random(0x43f1_5b70);
    for depth in 1..=6 {
        for _ in 0..20 {
            let (expr, oracle) = rng.expression(depth);
            let mut fuel = DEFAULT_FUEL;
            let c = curve(&format!("fn f(x: Count) -> Count {{ return {expr}; }}"));
            let (a, b) = (-0.5 - rng.unit(), 0.5 + rng.unit());
            let bounds = c.bounds(a, b, &mut fuel).expect(&expr);
            for _ in 0..200 {
                let x = a + (b - a) * rng.unit();
                let y = oracle(x);
                let other = if x < a.midpoint(b) { b } else { a };
                let secant = (y - oracle(other)) / (x - other);
                assert!(
                    bounds.value.lo <= y && y <= bounds.value.hi,
                    "{expr}({x})={y} {bounds:?}"
                );
                assert!(
                    bounds.slope.lo <= secant && secant <= bounds.slope.hi,
                    "{expr} at {x},{other} slope {secant} {bounds:?}"
                );
                assert_eq!(c.value(x, &mut fuel).expect(&expr), y, "{expr} at {x}");
            }
        }
    }
}

#[test]
fn one_degree_lift_is_within_five_percent() {
    let c = curve(LIFT);
    let mut fuel = DEFAULT_FUEL;
    for start in -360..360 {
        // |10 sin a| has no interior maximum between consecutive integer degrees.
        let a = f64::from(start).to_radians();
        let b = f64::from(start + 1).to_radians();
        let exact = 10.0 * a.sin().abs().max(b.sin().abs());
        let s = c.bounds(a, b, &mut fuel).expect("one degree").slope;
        let bound = s.lo.abs().max(s.hi.abs());
        assert!(
            bound >= exact && bound <= 1.05 * exact,
            "{start}: {bound} vs {exact}"
        );
    }
}

#[test]
fn construction_and_queries_spend_fuel_at_the_operation() {
    let src = "fn f(x: Count) -> Count { return x * x; }";
    let mut fuel = 1;
    let err = build(src, &mut fuel).expect_err("compile must charge");
    assert_eq!(err.code.as_deref(), Some("E0300"));
    assert_eq!(fuel, 0);
    let c = curve(src);
    for err in [
        c.value(3.0, &mut 1).expect_err("charge point"),
        c.bounds(2.0, 3.0, &mut 1).expect_err("charge interval"),
    ] {
        assert_eq!(err.code.as_deref(), Some("E0300"));
        assert_eq!(&src[err.span.start..err.span.end], "x * x");
    }
}

#[test]
fn ten_thousand_nodes_including_the_parameter() {
    // One parameter, one constant and product per element, and a negation.
    let src =
        |n| format!("fn f(x: Count) -> Count {{ let ys = [i*x for i in 0..{n}]; return -ys[3]; }}");
    let c = curve(&src(4999));
    let mut fuel = 10_000;
    assert_eq!(c.value(3.0, &mut fuel).expect("at cap"), -9.0);
    assert_eq!(fuel, 0);
    let over = src(5000);
    let mut fuel = DEFAULT_FUEL;
    let err = build(&over, &mut fuel).expect_err("over cap");
    assert_eq!(err.code.as_deref(), Some("E0665"));
    assert!(err.message.contains("10000"));
    assert_eq!(&over[err.span.start..err.span.end], "i*x");
}

fn errors(src: &str) -> Vec<Diagnostic> {
    let lexed = datum_core::lexer::lex(src);
    let parsed = datum_core::parser::parse(lexed.tokens, src.len());
    assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
    datum_core::typeck::check_program(&parsed.program).diagnostics
}

#[test]
fn function_names_are_confined_to_builtin_arguments() {
    let src = format!("{LIFT} fn g() -> Count {{ return sin(f); }}");
    let ds = errors(&src);
    assert!(
        ds.iter().any(|d| d.message.contains("expects `Angle`")
            && d.message.contains("function")
            && &src[d.span.start..d.span.end] == "f"),
        "{ds:?}"
    );
    for invalid in [
        "fn g() { let a = f; }",
        "fn g() { let xs = [f]; }",
        "fn g() { let t = (1, f); }",
        "struct S { n: Count } fn g() { let s = S { n: f }; }",
        "fn g(a: Function) { }",
        "fn g() { let a = f; a(2rad); }",
        "fn g() { let a = 1; a(2rad); }",
        "fn g() { f(f); }",
    ] {
        let ds = errors(&format!("{LIFT} {invalid}"));
        assert!(
            ds.iter()
                .any(|d| d.severity == datum_core::diag::Severity::Error),
            "{invalid}"
        );
    }
    assert!(errors(&format!(
        "{LIFT} fn g(f: Angle) -> Count {{ return sin(f); }}"
    ))
    .is_empty());
}

#[test]
fn repeatable_curve_graph_and_results() {
    let source = "fn f(x: Count) -> Count {
        if x < 0 { return -x; }
        return max(x*x, x);
    }";
    let c = curve(source);
    let mut fuel = DEFAULT_FUEL;
    let values = c.bounds(-2.0, 3.0, &mut fuel).expect("range");
    // f(-2)=2 and f(3)=9. The one-sided slopes are -1, 1, and 2x on [1,3].
    assert!(values.value.lo <= 0.0 && values.value.hi >= 9.0);
    assert!(values.slope.lo <= -1.0 && values.slope.hi >= 6.0);
    for _ in 0..4 {
        let d = curve(source);
        assert_eq!(format!("{c:?}"), format!("{d:?}"));
        let mut again = DEFAULT_FUEL;
        assert_eq!(values, d.bounds(-2.0, 3.0, &mut again).expect("range"));
        assert_eq!(fuel, again);
        assert_eq!(
            d.value(-2.0, &mut again).expect("point").to_bits(),
            2.0f64.to_bits()
        );
    }
}

#[test]
fn couple_api_example() {
    let c = curve(LIFT);
    let mut fuel = DEFAULT_FUEL;
    assert_eq!(
        (c.input(), c.output()),
        (Dimension::Angle, Dimension::Length)
    );
    let pose = c
        .value(std::f64::consts::FRAC_PI_2, &mut fuel)
        .expect("pose");
    let range = c
        .bounds(0.0, std::f64::consts::PI, &mut fuel)
        .expect("sweep");
    // A quarter turn lifts 10 mm. This half turn is continuous and never falls.
    assert!((pose - 10.0).abs() < 1e-12);
    assert!(range.join_error > 0. && range.join_error < 1e-10);
    assert!(range.slope.lo > -1e-12);
    let err = c.bounds(2.0, 1.0, &mut fuel).expect_err("reversed travel");
    assert_eq!(err.code.as_deref(), Some("E0665"));
}

#[test]
fn evaluator_distinguishes_a_function_argument_from_a_binding() {
    use datum_core::types::Type;
    assert!(Type::from_builtin_name("Function").is_none());
    assert!(Type::Function.assignable_to(&Type::Function));
    assert!(!Type::Function.assignable_to(&Type::angle()));
    for (body, message) in [
        ("let y = sin(f);", "must be a number, found function"),
        ("let y = [f];", "unbound name"),
    ] {
        let src = format!("{LIFT} fn main() {{ {body} }}");
        let lexed = datum_core::lexer::lex(&src);
        let parsed = datum_core::parser::parse(lexed.tokens, src.len());
        assert!(parsed.errors.is_empty());
        let result = datum_core::eval::evaluate(&parsed.program);
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.message.contains(message)),
            "{:?}",
            result.diagnostics
        );
    }
}

#[test]
fn tiny_joins_equality_and_inactive_divisors() {
    let c = curve("fn f(x: Count) -> Count { if x <= 0 { return 0; } return 0.0000000005; }");
    let mut fuel = DEFAULT_FUEL;
    assert_eq!(c.value(0.0, &mut fuel).expect("closed left"), 0.0);
    let b = c.bounds(-1.0, 1.0, &mut fuel).expect("small residual");
    assert!(b.join_error >= 5e-10 && b.join_error <= 1e-9);
    assert_eq!(
        c.bounds(0.1, 0.5, &mut fuel).expect("one side").join_error,
        0.0
    );
    let c = curve(
        "fn f(x: Count) -> Count {
        if x == 0 { return 0; }
        return max(x, -x) - 0.000001;
    }",
    );
    // Count equality includes the interval [-1e-6,1e-6].
    assert_eq!(c.value(-0.0000008, &mut fuel).expect("inside"), 0.0);
    assert_eq!(c.value(0.000002, &mut fuel).expect("outside"), 1e-6);
    let c = curve(
        "fn f(x: Count) -> Count {
        if x < 0 { return 1 / (1 - x); }
        return 1 / (1 + x);
    }",
    );
    let b = c.bounds(-3.0, 3.0, &mut fuel).expect("inactive poles");
    assert!(b.value.lo <= 0.25 && b.value.hi >= 1.0);
    assert!(b.slope.lo <= -1.0 && b.slope.hi >= 1.0);
}

#[test]
fn intermediate_magnitudes_and_rounded_secants() {
    let mut fuel = DEFAULT_FUEL;
    let c = curve("fn f(x: Count) -> Count { return (9007199254740992 + x) - 9007199254740992; }");
    let e = c.bounds(1., 2., &mut fuel).expect_err("lost low bits");
    assert_eq!(e.code.as_deref(), Some("E0665"));
    assert!(e.message.contains("9007199254740992"), "{e:?}");
    let c = curve("fn f(x: Count) -> Count { return (2*x) - x; }");
    assert!(c.bounds(0., 600000000., &mut fuel).is_err());
    assert!(c.value(600000000., &mut fuel).is_err());
}

#[test]
fn rounding_counts_between_any_two_inputs() {
    let mut fuel = DEFAULT_FUEL;
    let c = curve("fn f(x: Count) -> Count { return ((500000000 + x) - 500000000) * 100; }");
    let b = c.bounds(0., 2., &mut fuel).expect("range");
    // At 5e8 the spacing is 2^-24. Straddle its half-way point by one input ulp.
    let a = 1. + 2f64.powi(-25);
    let z = a.next_up();
    let dy = c.value(z, &mut fuel).expect("upper") - c.value(a, &mut fuel).expect("lower");
    assert!(
        dy > 0. && dy <= b.slope.hi * (z - a) + b.join_error,
        "{dy} {b:?}"
    );
}

#[test]
fn cuts_are_checked_from_both_sides() {
    let mut fuel = DEFAULT_FUEL;
    let src = "fn f(x: Length) -> Angle { if x < 0mm { return atan2(x, -1mm); } return atan2(0mm, -1mm); }";
    let e = build(src, &mut fuel).expect_err("-pi to pi");
    assert_eq!(e.code.as_deref(), Some("E0666"), "{e:?}");
    let src = "fn f(x: Count) -> Count { if x <= 1 { return 0; } return (9007199254740992 + x) - 9007199254740992; }";
    assert_eq!(
        build(src, &mut fuel)
            .expect_err("too large")
            .code
            .as_deref(),
        Some("E0665")
    );
}

#[test]
fn scalar_inputs_use_the_bare_number_equality_band() {
    // A bare number passed to a Dimensionless parameter remains Count.
    let src = "fn f(x: Dimensionless) -> Count {
        if x == 1000000mm/1mm { return max(0,0.5 - hypot(x - 1000000,0)); }
        return 0;
    }";
    let mut fuel = DEFAULT_FUEL;
    // At the Count tolerance edge the step is about 0.5, so refuse the join.
    assert_eq!(
        build(src, &mut fuel).expect_err("jump").code.as_deref(),
        Some("E0666")
    );
}

#[test]
fn interned_operands_and_unused_let() {
    let mut fuel = DEFAULT_FUEL;
    let c = curve("fn f(x: Count) -> Count { return (x+1)*(x+1); }");
    assert_eq!(c.bounds(-2., 1., &mut fuel).expect("square").value.lo, 0.);
    let c = curve("fn f(x: Count) -> Count { let unused = sqrt(x); return x; }");
    assert_eq!(c.bounds(0., 1., &mut fuel).expect("identity").slope.lo, 1.);
}

#[test]
fn constant_sides_of_singularities() {
    let mut fuel = DEFAULT_FUEL;
    let c = curve("fn f(x: Length) -> Angle { return atan2(0mm,x); }");
    assert_eq!(c.bounds(-2., -1., &mut fuel).expect("pi").slope.hi, 0.);
    let c = curve("fn f(x: Count) -> Angle { return asin(x); }");
    assert_eq!(
        c.bounds(1.0000000000002, 1.0000000000008, &mut fuel)
            .expect("pi/2")
            .slope
            .hi,
        0.
    );
}

#[test]
fn exact_extrema_fit_closed_table_and_magnitude_limits() {
    // -1 ≤ cos(a) ≤ 1 and both endpoints of 10(1 - cos a) are exact integers.
    let mut fuel = DEFAULT_FUEL;
    let cam = curve(LIFT);
    let b = cam
        .bounds(0., std::f64::consts::TAU, &mut fuel)
        .expect("one turn");
    assert_eq!((b.value.lo, b.value.hi), (0., 20.));
    let c = curve("fn f(x: Count) -> Count { return 2*x; }");
    let b = c
        .bounds(0., 500000000., &mut fuel)
        .expect("at the magnitude limit");
    assert_eq!(b.value.hi, 1e9);
}
