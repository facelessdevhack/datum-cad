//! The mounting order of machines with helical gears: such a gear comes out of its mate only when it turns while it
//! slides.

use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order, InsertionOrder};
use datum_core::mounting::instructions;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// The turn (deg) of a gear of so many teeth of module 1 at 20 degrees of helix over 4 mm: `4 · tan 20° / r`.
fn turn_over_4mm(teeth: f64) -> f64 {
    (4.0 * 20f64.to_radians().tan() / (teeth / 2.0)).to_degrees()
}

/// The order of `source`, and its mounting instructions.
fn order_of(source: &str) -> (InsertionOrder, String) {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
    let steps = instructions(&design, &graph, &solved, &order).steps;
    let told: Vec<String> = steps.into_iter().map(|s| s.text).collect();
    println!(
        "{source}\n{}\n{:?}\n{}",
        order.detail,
        order.no_way,
        told.join("\n")
    );
    (order, told.join("\n"))
}

/// A right-handed gear of 24 teeth (`a`, on the pin at the origin) on a left-handed one of 18 (`b`, at +21.1 mm in x), 4 mm wide,
/// each on a collar that it rests on. The capitals are filled in by [`Pair::source`].
const PAIR: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let pin_a = cylinder(5mm, 4mm, z);
    let pin_b = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);
    let plate = fuse(move(box(120mm, 90mm, 3mm), -50mm, -45mm, -4mm),
                     move(cylinder(8mm, 1.1mm, z), 0mm, 0mm, -1.1mm), move(cylinder(5mm, 7mm, z), 0mm, 0mm, -1.1mm),
                     move(cylinder(8mm, 1.1mm, z), 21.1mm, 0mm, -1.1mm), move(cylinder(5mm, 7mm, z), 21.1mm, 0mm, -1.1mm) POSTS);
    let first = TEETH_A;
    let second = move(rotate(TEETH_B, 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);
    let a = cut(fuse(first, move(cylinder(10mm, 2mm, z), 0mm, 0mm, 3mm) FLAG_A), move(cylinder(5.6mm, 12mm, z), 0mm, 0mm, -1mm));
    let b = cut(fuse(second, move(cylinder(10mm, 2mm, z), 21.1mm, 0mm, 3mm) FLAG_B), move(cylinder(5.6mm, 12mm, z), 21.1mm, 0mm, -1mm));
    pivot(provide(plate.a, Seat { d: 5mm }, pin_a), provide(a.bore, Seat { d: 5.6mm }, pin_a), 0deg, 20deg);
    pivot(provide(plate.b, Seat { d: 5mm }, pin_b), provide(b.bore, Seat { d: 5.6mm }, pin_b));
    gear_drive(first, second);
    MORE
    emit assembly(plate, a, b PARTS);
}
"#;

const RIGHT: &str = "helical_gear(1mm, 24, 20deg, 4mm, 20deg)";
const LEFT: &str = "helical_gear(1mm, 18, 20deg, 4mm, -20deg)";

/// Which way a gear that is lifted by 4 mm comes past the post beside its flag. The flag is 0.6 mm wide, 1 mm high and reaches
/// 20 mm from the axis, the post 0.3 mm thick, 0.4 mm beside it and higher than all: a gear that turns past it by more than
/// 1.6 mm out there is clear of it again at the end.
#[derive(Clone, Copy, PartialEq)]
enum Post {
    None,
    /// On the side that the gear turns to when it is lifted (counterclockwise from above: `a`, clockwise: `b`).
    InTheWay,
    Behind,
}

/// [`PAIR`] with 16 teeth on 14 in the place of 24 on 18, 0.1 mm farther apart than their pitch circles, for the ways that are all
/// tried and none found. The second one is turned by half its pitch.
fn on_16_and_14(source: &str) -> String {
    let half_pitch = 180.0 / 14.0;
    source
        .replace("1mm, 24, 20deg", "1mm, 16, 20deg")
        .replace("1mm, 18, 20deg", "1mm, 14, 20deg")
        .replace("21.1mm", "15.1mm")
        .replace("24.1mm", "18.1mm")
        .replace("37.1mm", "31.1mm")
        .replace("10deg)", &format!("{half_pitch}deg)"))
}

struct Pair {
    posts: [Post; 2],
    more: [&'static str; 2],
}

const PLAIN: Pair = Pair {
    posts: [Post::None; 2],
    more: ["", ""],
};

impl Pair {
    fn source(&self) -> String {
        // `a` has its flag on its -X side, which goes to -Y when it turns counterclockwise; `b` on its +X side, which goes to
        // -Y when it turns clockwise.
        let flag = |k: usize| match self.posts[k] {
            Post::None => "",
            _ => [
                ", move(box(17mm, 0.6mm, 1mm), -20mm, -0.3mm, 4mm)",
                ", move(box(17mm, 0.6mm, 1mm), 24.1mm, -0.3mm, 4mm)",
            ][k],
        };
        let post = |k: usize| {
            let y = match self.posts[k] {
                Post::None => return String::new(),
                Post::InTheWay => -1.0,
                Post::Behind => 0.7,
            };
            let x = [-20.0, 37.1][k];
            format!(", move(box(4mm, 0.3mm, 40mm), {x}mm, {y}mm, -1.1mm)")
        };
        PAIR.replace("POSTS", &format!("{}{}", post(0), post(1)))
            .replace("TEETH_A", RIGHT)
            .replace("TEETH_B", LEFT)
            .replace("FLAG_A", flag(0))
            .replace("FLAG_B", flag(1))
            .replace("MORE", self.more[0])
            .replace("PARTS", self.more[1])
    }
}

/// That part `member` alone is turned out of its teeth, by `turn` (deg about +Z, seen on the way up) over the 4 mm that it shares with
/// its mates, evenly, and then goes straight on.
fn is_turned_out(order: &InsertionOrder, member: usize, turn: f64) {
    assert!(order.is_ordered(), "{}", order.detail);
    let who: Vec<_> = order.rigid_paths.keys().copied().collect();
    assert_eq!(who, [member], "{}", order.detail);
    let path = &order.rigid_paths[&member];
    assert_eq!(path.poses[0], Default::default());
    let mut before = 0.0;
    for pose in &path.poses {
        let up = pose.offset[2];
        assert!(
            up >= before && pose.offset[0].hypot(pose.offset[1]) < 1e-9,
            "{:?}",
            path.poses
        );
        before = up;
        let expected = turn * up.min(4.0) / 4.0;
        let [x, y, about] = pose.rotation.map(f64::to_degrees);
        assert!(x.abs() < 1e-9 && y.abs() < 1e-9, "{:?}", path.poses);
        assert!(
            (about - expected).abs() < 1e-6,
            "{up} mm: {about} for {expected}"
        );
    }
    // (Its pin ends 5.9 mm above the lower face of the gears.)
    assert!(before >= 5.9, "{:?}", path.poses);
}

// Value: protects=a machine with helical gears has a mounting order, and the instructions say how far and which way round the
// gear is turned; fails_when=the way along the teeth is not tried, or with the wrong sense; why_new=no way in was found for any
// of them; seam=none
#[test]
fn a_helical_gear_is_turned_out_of_its_mate() {
    let (order, told) = order_of(&PLAIN.source());
    is_turned_out(&order, 1, turn_over_4mm(24.0));
    // Right-handed teeth go in like a right-handed screw.
    // (Which tooth goes in matters to a gear that carries something: how it is held when the teeth begin to meet is told.)
    assert!(
        told.contains("turned back from its seat by 6.95° counterclockwise"),
        "{told}"
    );
    assert!(told.contains("Then turn it 6.95° clockwise"), "{told}");
    assert!(told.contains("seen the way it goes"), "{told}");
}

// Value: protects=no gear is said to go in where something is in its way while it turns; fails_when=only the ends of the way are
// looked at, or the teeth and not the rest of the part; why_new=the way is new; seam=none
#[test]
fn a_post_beside_the_way_out_blocks_the_gear_that_turns_past_it() {
    let (order, told) = order_of(
        &Pair {
            posts: [Post::InTheWay, Post::None],
            ..PLAIN
        }
        .source(),
    );
    is_turned_out(&order, 2, -turn_over_4mm(18.0));
    assert!(
        told.contains("turned back from its seat by 9.27° clockwise"),
        "{told}"
    );
    assert!(
        told.contains("Then turn it 9.27° counterclockwise"),
        "{told}"
    );
}

#[test]
fn a_post_behind_the_way_out_is_not_in_the_way() {
    let posts = [Post::Behind, Post::None];
    let (order, _) = order_of(&Pair { posts, ..PLAIN }.source());
    is_turned_out(&order, 1, turn_over_4mm(24.0));
}

#[test]
fn posts_in_the_way_of_both_gears_leave_no_order() {
    let posts = [Post::InTheWay, Post::InTheWay];
    let (order, _) = order_of(&on_16_and_14(&Pair { posts, ..PLAIN }.source()));
    assert!(!order.is_ordered(), "{}", order.detail);
    assert!(order.is_indeterminate(), "{}", order.detail);
}

// Value: protects=the sense of the turn where the gear is drawn on its head; fails_when=the turn is counted about the wrong end of the
// axis; why_new=the gear's own +Z is not the way it goes; seam=none
#[test]
fn a_gear_drawn_on_its_head_turns_the_same_way() {
    // Lying on its other face it has the outline at its lower face that its teeth end with: turned back by their way over 4 mm.
    let on = turn_over_4mm(24.0);
    let turned =
        format!("rotate(move(rotate({RIGHT}, 1, 0, 0, 180deg), 0mm, 0mm, 4mm), 0, 0, 1, {on}deg)");
    let (order, _) = order_of(&PLAIN.source().replace(RIGHT, &turned));
    is_turned_out(&order, 1, turn_over_4mm(24.0));
}

// Value: protects=herringbone gears in one piece have no way out of each other along their axis; fails_when=one half alone decides the
// turn; why_new=the way is new; seam=none
#[test]
fn herringbone_gears_do_not_come_apart() {
    // The upper halves go on from where the lower ones end: 2 mm turn the teeth by `2 · tan 20° / r`.
    let halves = |teeth: u32, hand: f64| {
        let on = hand * turn_over_4mm(f64::from(teeth)) / 2.0;
        let half =
            |hand: f64| format!("helical_gear(1mm, {teeth}, 20deg, 2mm, {}deg)", 20.0 * hand);
        [
            half(hand),
            format!(
                "move(rotate({}, 0, 0, 1, {on}deg), 0mm, 0mm, 2mm)",
                half(-hand)
            ),
        ]
    };
    // (The teeth of [`on_16_and_14`].)
    let ([a, over_a], [b, over_b]) = (halves(16, 1.0), halves(14, -1.0));
    let half_pitch = 180.0 / 14.0;
    let source = on_16_and_14(&PLAIN.source())
        .replace(&RIGHT.replace("24,", "16,"), &a)
        .replace(&LEFT.replace("18,", "14,"), &b)
        .replace("fuse(first,", "fuse(first, over_first,")
        .replace("fuse(second,", "fuse(second, over_second,")
        .replace(
            "    let a = ",
            &format!(
                "    let over_first = {over_a};\n    let over_second = move(rotate({over_b}, 0, 0, 1, {half_pitch}deg), 15.1mm, 0mm, 0mm);\n    let a = "
            ),
        )
        .replace("gear_drive(first, second);", "gear_drive(first, second); gear_drive(over_first, over_second);");
    let (order, _) = order_of(&source);
    assert!(!order.is_ordered(), "{}", order.detail);
    assert!(order.is_indeterminate(), "{}", order.detail);
}

// Value: protects=what is fixed to a gear and does not come off it in its place goes along, turning with it; fails_when=the gear is
// tried alone; why_new=the way is new; seam=none
#[test]
fn what_is_on_the_gear_goes_along() {
    // A pin across the hub of `a`, its ends 0.5 mm before two walls: it comes out neither way, and the gear does not go off it.
    let source = Pair {
        posts: [Post::None, Post::InTheWay],
        more: [
            "glue(provide(a.across, Seat { d: 2mm }, across), provide(pin.across, Seat { d: 2mm }, across));",
            ", pin",
        ],
    }
    .source()
    .replace(
        "    let plate = ",
        "    let across = move(rotate(cylinder(2mm, 26mm, z), 1, 0, 0, 90deg), 0mm, 13mm, 7.5mm);\n    \
         let pin = across; let hole = move(rotate(cylinder(2.3mm, 26mm, z), 1, 0, 0, 90deg), 0mm, 13mm, 7.5mm);\n    let plate = ",
    )
    .replace("move(cylinder(10mm, 2mm, z), 0mm, 0mm, 3mm)", "move(cylinder(10mm, 6mm, z), 0mm, 0mm, 3mm)")
    .replace("move(cylinder(5.6mm, 12mm, z), 0mm, 0mm, -1mm)", "fuse(move(cylinder(5.6mm, 12mm, z), 0mm, 0mm, -1mm), hole)");
    let source = source.replace(
        "move(cylinder(8mm, 1.1mm, z), 0mm, 0mm, -1.1mm),",
        "move(cylinder(8mm, 1.1mm, z), 0mm, 0mm, -1.1mm), move(box(10mm, 2mm, 30mm), -5mm, 13.5mm, -1.1mm), \
         move(box(10mm, 2mm, 30mm), -5mm, -15.5mm, -1.1mm),",
    );
    let (order, told) = order_of(&source);
    is_turned_out(&order, 1, turn_over_4mm(24.0));
    assert_eq!(order.subassemblies.len(), 1);
    assert_eq!(order.subassemblies[0].members, [1, 3]);
    assert!(told.contains("as one unit"), "{told}");
}

// Value: protects=no gear is said to go in through a face that it touches; fails_when=a face is cut off as one that the part leaves
// though the part goes into it; why_new=a collar thinner than the way is behind the gear at both ends; seam=none
#[test]
fn a_gear_does_not_go_through_the_collar_that_it_touches() {
    // `a` lies between two collars of its pin. Its mate is 8 mm high: turned out upward past that, `a` would stand clear above the
    // upper collar, which is 1 mm thick.
    let source = PLAIN
        .source()
        .replace(
            "move(cylinder(10mm, 2mm, z), 0mm, 0mm, 3mm)",
            "move(cylinder(10mm, 2mm, z), 0mm, 0mm, 1mm)",
        )
        .replace(LEFT, "helical_gear(1mm, 18, 20deg, 8mm, -20deg)")
        .replace(
            "let plate = fuse(",
            "let plate = fuse(move(cylinder(8mm, 1mm, z), 0mm, 0mm, 4mm), ",
        );
    let (order, _) = order_of(&source);
    assert!(!order.is_ordered(), "{}", order.detail);
}

/// A ring gear of 60 teeth fixed to the frame, a sun of 24 on a pin of the frame and one planet of 18 on a pin of the carrier,
/// all 4 mm wide at 20 degrees of helix.
const PLANETARY: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let ring = ring_gear(1mm, 60, 20deg, 4mm, 72mm, 20deg, 0.05mm);
    let wall = move(cut(cylinder(72mm, 3mm, z), cylinder(66mm, 3mm, z)), 0mm, 0mm, -3mm);
    let base = fuse(move(cylinder(76mm, 3mm, z), 0mm, 0mm, -6mm), move(cylinder(6mm, 18mm, z), 0mm, 0mm, -4mm), wall, ring);
    let sun = rotate(helical_gear(1mm, 24, 20deg, 4mm, -20deg, 0.05mm), 0, 0, 1, 7.5deg);
    let bore = cylinder(6.6mm, 4mm, z);
    let wheel = cut(sun, bore);
    pivot(provide(base.sun, Seat { d: 6mm }, bore), provide(wheel.bore, Seat { d: 6.6mm }, bore));
    let hub = move(cylinder(6.6mm, 3mm, z), 0mm, 0mm, 5mm);
    let carrier = cut(fuse(move(cylinder(56mm, 3mm, z), 0mm, 0mm, 5mm), move(cylinder(4mm, 6mm, z), 21mm, 0mm, -0.5mm)), hub);
    pivot(provide(base.pin, Seat { d: 6mm }, hub), provide(carrier.bore, Seat { d: 6.6mm }, hub), 0deg, 60deg);
    let teeth = move(helical_gear(1mm, 18, 20deg, 4mm, 20deg, 0.05mm), 21mm, 0mm, 0mm);
    let hole = move(cylinder(4.6mm, 4mm, z), 21mm, 0mm, 0mm);
    let planet = cut(teeth, hole);
    pivot(provide(carrier.pin, Seat { d: 4mm }, hole), provide(planet.bore, Seat { d: 4.6mm }, hole));
    gear_drive(sun, teeth);
    gear_drive(ring, teeth);
    emit assembly(base, planet, carrier, wheel);
}
"#;

// Value: protects=a planet comes out between the sun and the ring, which ask for the same turn; fails_when=two mates of one gear are
// taken for two ways; why_new=planetary gearboxes with helical gears had no order; seam=none
#[test]
fn a_planet_is_turned_out_between_sun_and_ring() {
    let (order, _) = order_of(PLANETARY);
    is_turned_out(&order, 1, turn_over_4mm(18.0));
}
