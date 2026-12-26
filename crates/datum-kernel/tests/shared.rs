//! Operations that share a body, one after the other and beside each other.

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// Numbers that look random, the same ones each time.
struct Numbers(u64);

impl Numbers {
    fn between(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        low + (high - low) * ((self.0 >> 33) as f64 / (1_u64 << 31) as f64)
    }
    fn below(&mut self, n: usize) -> usize {
        self.between(0.0, n as f64) as usize
    }
}

/// Three bodies that run through each other, and what twelve booleans make of them and of one another.
fn bodies(seed: u64) -> (UniquePtr<OcctCtx>, Vec<usize>) {
    let mut n = Numbers(seed);
    let mut c = ctx();
    let mut all = Vec::new();
    for _ in 0..3 {
        let [a, b, h] = [(); 3].map(|()| n.between(2.0, 6.0));
        let body = match n.below(4) {
            0 => c.pin_mut().cylinder(a, h),
            1 => c.pin_mut().cone(a / 2.0, b / 3.0, h),
            2 => c.pin_mut().sphere(1.4 * a),
            _ => c.pin_mut().box3(a, b, h),
        };
        let [x, y, z] = [(); 3].map(|()| n.between(-2.0, 2.0));
        let mut body = body.unwrap();
        if n.below(2) == 1 {
            body = c
                .pin_mut()
                .rotate(body, x, y, z, n.between(0.0, 1.5))
                .unwrap();
        }
        all.push(c.pin_mut().translate(body, x, y, z).unwrap());
    }
    for _ in 0..12 {
        let (a, b) = (all[n.below(all.len())], all[n.below(all.len())]);
        let made = match n.below(3) {
            0 => c.pin_mut().fuse(a, b),
            1 => c.pin_mut().intersect(a, b),
            _ => c.pin_mut().cut(a, b),
        };
        all.extend(made.ok());
    }
    (c, all)
}

/// A context looks at its shapes when it is dropped (`written_into`), and panics where one was written into.
#[test]
fn nothing_writes_into_a_shared_body() {
    for seed in 1..40 {
        drop(bodies(seed));
    }
}

#[test]
fn threads_that_share_bodies_measure_what_one_measures() {
    let (c, all) = bodies(6);
    let pairs: Vec<(usize, usize)> = all
        .iter()
        .flat_map(|&a| all.iter().map(move |&b| (a, b)))
        .collect();
    let measured = |c: &OcctCtx, (a, b): (usize, usize)| match c.common_volume(a, b) {
        Ok(volume) => volume.to_bits(),
        Err(_) => u64::MAX,
    };
    let alone: Vec<u64> = pairs.iter().map(|&p| measured(&c, p)).collect();
    std::thread::scope(|scope| {
        for first in 0..8 {
            let (c, pairs, alone) = (&*c, &pairs, &alone);
            scope.spawn(move || {
                for k in (first..pairs.len()).chain(0..first) {
                    assert_eq!(measured(c, pairs[k]), alone[k], "{:?}", pairs[k]);
                }
            });
        }
    });
}
