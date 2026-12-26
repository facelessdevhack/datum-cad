//! A box with three boxes that overlap each other, each an argument of its own: the volumes, counted in unit cubes.

use occt_bop::{BooleanOperation, Operation};
use occt_gp::{Trsf, Vec3};
use occt_prim::api::MakeBox;
use occt_topo::{Location, Shape};

/// The size of a box and its corner.
type Block = [i32; 6];

fn made([x, y, z, dx, dy, dz]: Block) -> Shape {
    let to = Trsf::translation(&Vec3::new(dx.into(), dy.into(), dz.into()));
    let solid = MakeBox::new(x.into(), y.into(), z.into()).solid().unwrap();
    solid.into_shape().moved(&Location::new(&to))
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

fn holds([x, y, z, dx, dy, dz]: Block, [i, j, k]: [i32; 3]) -> bool {
    (dx..dx + x).contains(&i) && (dy..dy + y).contains(&j) && (dz..dz + z).contains(&k)
}

/// What is wrong with the boolean of `one` and the boxes `others`.
fn wrong(kind: Operation, one: Block, others: &[Block], others_first: bool) -> Option<String> {
    let all = (0..1000).map(|n| [n % 10, n / 10 % 10, n / 100]);
    let right = all.filter(|&at| holds(one, at) && others.iter().any(|&b| holds(b, at)) == (kind == Operation::Common));
    let right = right.count() as f64;
    let (mut objects, mut tools) = (vec![made(one)], others.iter().map(|&b| made(b)).collect());
    if others_first {
        std::mem::swap(&mut objects, &mut tools);
    }
    let mut op = BooleanOperation::with_multi(objects, tools, kind);
    op.build();
    let errors: Vec<_> = op.report().errors().iter().map(|e| (e.kind, e.why.clone())).collect();
    let volume = if op.is_done() { volume(op.shape()) } else { -1.0 };
    let off = !errors.is_empty() || (volume - right).abs() > 1e-9;
    off.then(|| format!("{kind:?} {one:?} {others:?} {others_first}: {volume} instead of {right} {errors:?}"))
}

#[test]
fn boxes_that_overlap_on_one_side() {
    let mut n = 92_u64;
    let mut number = |low: i32, high: i32| {
        n = n.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        low + ((n >> 33) % (high - low + 1) as u64) as i32
    };
    let mut block = || [number(1, 5), number(1, 5), number(1, 5), number(0, 4), number(0, 4), number(0, 4)];
    let told: Vec<String> = (0..100)
        .filter_map(|k| {
            let kind = [Operation::Common, Operation::Cut][k % 2];
            wrong(kind, block(), &[block(), block(), block()], k % 4 == 0)
        })
        .collect();
    assert!(told.is_empty(), "{} of 100:\n{}", told.len(), told[..told.len().min(8)].join("\n"));
}
