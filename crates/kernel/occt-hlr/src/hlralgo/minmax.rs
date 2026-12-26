// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRAlgo.{hxx,cxx}` and `HLRAlgo_EdgesBlock::MinMaxIndices`.

use std::f64::consts::PI;
use std::sync::LazyLock;

/// `HLRAlgo_EdgesBlock::MinMaxIndices`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MinMaxIndices {
    pub min: [i32; 8],
    pub max: [i32; 8],
}

impl MinMaxIndices {
    pub fn minimize(&mut self, other: &MinMaxIndices) -> &mut Self {
        for i in 0..8 {
            if self.min[i] > other.min[i] {
                self.min[i] = other.min[i];
            }
            if self.max[i] > other.max[i] {
                self.max[i] = other.max[i];
            }
        }
        self
    }

    pub fn maximize(&mut self, other: &MinMaxIndices) -> &mut Self {
        for i in 0..8 {
            if self.min[i] < other.min[i] {
                self.min[i] = other.min[i];
            }
            if self.max[i] < other.max[i] {
                self.max[i] = other.max[i];
            }
        }
        self
    }
}

impl MinMaxIndices {
    /// Do the encoded boxes `self` and `o` overlap in every direction? The last of `max` is the depth: only what lies
    /// behind `o` is ruled out there, not what lies before it.
    pub fn meets(&self, o: &MinMaxIndices) -> bool {
        const SIGNS: i32 = 0x80008000_u32 as i32;
        (0..8).all(|i| self.max[i].wrapping_sub(o.min[i]) & SIGNS == 0)
            && (0..7).all(|i| o.max[i].wrapping_sub(self.min[i]) & SIGNS == 0)
    }
}

/// A [`MinMaxIndices`] with its numbers apart: the encoding holds two of 15 bits in each of its own.
#[derive(Clone, Copy, Debug, Default)]
pub struct ApartBox {
    min: [i16; 16],
    max: [i16; 16],
}

impl ApartBox {
    fn new(b: &MinMaxIndices) -> ApartBox {
        let apart = |two: &[i32; 8]| std::array::from_fn(|i| (two[i / 2] >> (16 * (1 - i % 2)) & 0x7fff) as i16);
        ApartBox { min: apart(&b.min), max: apart(&b.max) }
    }
    /// The box of a face that hides: what lies behind it meets it.
    pub fn of_face(b: &MinMaxIndices) -> ApartBox {
        let mut face = ApartBox::new(b);
        face.min[14..].fill(i16::MIN);
        face
    }
    /// [`MinMaxIndices::meets`], `self` being [`of_face`](Self::of_face).
    #[inline]
    fn meets(&self, edge: &ApartBox) -> bool {
        let mut apart = false;
        for i in 0..16 {
            apart |= (self.max[i] < edge.min[i]) | (edge.max[i] < self.min[i]);
        }
        !apart
    }
}

/// The boxes of many edges beside each other, and one around each few that follow each other: each face asks for the
/// edges near it, and most are far from it.
#[derive(Clone, Debug, Default)]
pub struct EdgeBoxes {
    each: Vec<ApartBox>,
    around: Vec<ApartBox>,
}

impl EdgeBoxes {
    /// So many edges have a box around them.
    const FEW: usize = 32;

    pub fn new<'a>(boxes: impl Iterator<Item = &'a MinMaxIndices>) -> EdgeBoxes {
        let each: Vec<ApartBox> = boxes.map(ApartBox::new).collect();
        let around = |few: &[ApartBox]| {
            let mut all = few[0];
            for b in few {
                for i in 0..16 {
                    all.min[i] = all.min[i].min(b.min[i]);
                    all.max[i] = all.max[i].max(b.max[i]);
                }
            }
            all
        };
        EdgeBoxes { around: each.chunks(Self::FEW).map(around).collect(), each }
    }

    /// The first edge from number `from` on whose box meets that of `face`, or how many there are.
    pub fn next_near(&self, face: &ApartBox, from: usize) -> usize {
        let mut i = from;
        while i < self.each.len() {
            if i % Self::FEW == 0 {
                occt_parallel::tick();
                if !face.meets(&self.around[i / Self::FEW]) {
                    i += Self::FEW;
                    continue;
                }
            }
            if face.meets(&self.each[i]) {
                return i;
            }
            i += 1;
        }
        self.each.len().max(from)
    }
}

/// The seven directions of the plane in which the boxes are measured: cos and sin of i * PI / 14.
static DIRECTIONS: LazyLock<[(f64, f64); 7]> = LazyLock::new(|| {
    std::array::from_fn(|i| {
        let a = i as f64 * PI / 14.0;
        (a.cos(), a.sin())
    })
});

/// `HLRAlgo::UpdateMinMax`.
pub fn update_min_max(x: f64, y: f64, z: f64, min: &mut [f64; 16], max: &mut [f64; 16]) {
    let mut d = [z; 16];
    for (d, (cosu, sinu)) in d.chunks_exact_mut(2).zip(DIRECTIONS.iter()) {
        d[0] = cosu * x + sinu * y;
        d[1] = sinu * x - cosu * y;
    }
    for i in 0..16 {
        if min[i] > d[i] {
            min[i] = d[i];
        }
        if max[i] < d[i] {
            max[i] = d[i];
        }
    }
}

/// `HLRAlgo::EnlargeMinMax`.
pub fn enlarge_min_max(tol: f64, min: &mut [f64; 16], max: &mut [f64; 16]) {
    for i in 0..16 {
        min[i] -= tol;
        max[i] += tol;
    }
}

/// `HLRAlgo::InitMinMax`.
pub fn init_min_max(big: f64, min: &mut [f64; 16], max: &mut [f64; 16]) {
    for i in 0..16 {
        min[i] = big;
        max[i] = -big;
    }
}

/// `HLRAlgo::EncodeMinMax`.
pub fn encode_min_max(min: &MinMaxIndices, max: &MinMaxIndices, mm: &mut MinMaxIndices) {
    mm.min[0] = (min.min[1] & 0x00007fff) + ((min.min[0] & 0x00007fff) << 16);
    mm.max[0] = (max.min[1] & 0x00007fff) + ((max.min[0] & 0x00007fff) << 16);
    mm.min[1] = (min.min[3] & 0x00007fff) + ((min.min[2] & 0x00007fff) << 16);
    mm.max[1] = (max.min[3] & 0x00007fff) + ((max.min[2] & 0x00007fff) << 16);
    mm.min[2] = (min.min[5] & 0x00007fff) + ((min.min[4] & 0x00007fff) << 16);
    mm.max[2] = (max.min[5] & 0x00007fff) + ((max.min[4] & 0x00007fff) << 16);
    mm.min[3] = (min.min[7] & 0x00007fff) + ((min.min[6] & 0x00007fff) << 16);
    mm.max[3] = (max.min[7] & 0x00007fff) + ((max.min[6] & 0x00007fff) << 16);
    mm.min[4] = (min.max[1] & 0x00007fff) + ((min.max[0] & 0x00007fff) << 16);
    mm.max[4] = (max.max[1] & 0x00007fff) + ((max.max[0] & 0x00007fff) << 16);
    mm.min[5] = (min.max[3] & 0x00007fff) + ((min.max[2] & 0x00007fff) << 16);
    mm.max[5] = (max.max[3] & 0x00007fff) + ((max.max[2] & 0x00007fff) << 16);
    mm.min[6] = (min.max[5] & 0x00007fff) + ((min.max[4] & 0x00007fff) << 16);
    mm.max[6] = (max.max[5] & 0x00007fff) + ((max.max[4] & 0x00007fff) << 16);
    mm.min[7] = (min.max[7] & 0x00007fff) + ((min.max[6] & 0x00007fff) << 16);
    mm.max[7] = (max.max[7] & 0x00007fff) + ((max.max[6] & 0x00007fff) << 16);
}

/// `HLRAlgo::SizeBox`.
pub fn size_box(min: &MinMaxIndices, max: &MinMaxIndices) -> f64 {
    let mut s = (max.min[0] - min.min[0]) as f64;
    for i in 1..8 {
        s *= (max.min[i] - min.min[i]) as f64;
    }
    for i in 0..6 {
        s *= (max.max[i] - min.max[i]) as f64;
    }
    s
}

/// `HLRAlgo::DecodeMinMax`.
pub fn decode_min_max(mm: &MinMaxIndices, min: &mut MinMaxIndices, max: &mut MinMaxIndices) {
    min.min[0] = (mm.min[0] & 0x7fff0000) >> 16;
    max.min[0] = (mm.max[0] & 0x7fff0000) >> 16;
    min.min[1] = mm.min[0] & 0x00007fff;
    max.min[1] = mm.max[0] & 0x00007fff;
    min.min[2] = (mm.min[1] & 0x7fff0000) >> 16;
    max.min[2] = (mm.max[1] & 0x7fff0000) >> 16;
    min.min[3] = mm.min[1] & 0x00007fff;
    max.min[3] = mm.max[1] & 0x00007fff;
    min.min[4] = (mm.min[2] & 0x7fff0000) >> 16;
    max.min[4] = (mm.max[2] & 0x7fff0000) >> 16;
    min.min[5] = mm.min[2] & 0x00007fff;
    max.min[5] = mm.max[2] & 0x00007fff;
    min.min[6] = (mm.min[3] & 0x7fff0000) >> 16;
    max.min[6] = (mm.max[3] & 0x7fff0000) >> 16;
    min.min[7] = mm.min[3] & 0x00007fff;
    max.min[7] = mm.max[3] & 0x00007fff;
    min.max[0] = (mm.min[4] & 0x7fff0000) >> 16;
    max.max[0] = (mm.max[4] & 0x7fff0000) >> 16;
    min.max[1] = mm.min[4] & 0x00007fff;
    max.max[1] = mm.max[4] & 0x00007fff;
    min.max[2] = (mm.min[5] & 0x7fff0000) >> 16;
    max.max[2] = (mm.max[5] & 0x7fff0000) >> 16;
    min.max[3] = mm.min[5] & 0x00007fff;
    max.max[3] = mm.max[5] & 0x00007fff;
    min.max[4] = (mm.min[6] & 0x7fff0000) >> 16;
    max.max[4] = (mm.max[6] & 0x7fff0000) >> 16;
    min.max[5] = mm.min[6] & 0x00007fff;
    max.max[5] = mm.max[6] & 0x00007fff;
    min.max[6] = (mm.min[7] & 0x7fff0000) >> 16;
    max.max[6] = (mm.max[7] & 0x7fff0000) >> 16;
    min.max[7] = mm.min[7] & 0x00007fff;
    max.max[7] = mm.max[7] & 0x00007fff;
}

/// `HLRAlgo::AddMinMax`.
pub fn add_min_max(
    imin: &MinMaxIndices,
    imax: &MinMaxIndices,
    omin: &mut MinMaxIndices,
    omax: &mut MinMaxIndices,
) {
    omin.minimize(imin);
    omax.maximize(imax);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Boxes from few numbers, so that many of them just touch.
    fn boxes(n: usize) -> Vec<MinMaxIndices> {
        let mut seed = 7_u64;
        let mut number = |below: u64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 33) % below) as i32
        };
        let mut both = || {
            // (Now and then as large as they get.)
            let low = if number(9) == 0 { 0x7ff0 } else { number(12) };
            (low, (low + number(9)).min(0x7fff))
        };
        (0..n)
            .map(|_| {
                let mut b = MinMaxIndices::default();
                for i in 0..8 {
                    let (high, low) = (both(), both());
                    b.min[i] = (high.0 << 16) + low.0;
                    b.max[i] = (high.1 << 16) + low.1;
                }
                b
            })
            .collect()
    }

    #[test]
    fn the_near_edges_are_those_whose_boxes_meet_that_of_the_face() {
        let edges = boxes(1_000);
        let all = EdgeBoxes::new(edges.iter());
        let mut near = 0;
        for face in boxes(300) {
            // (A face as large as most of the others: else hardly one meets another.)
            let face = MinMaxIndices { min: face.min.map(|m| m & 0x0003_0003), max: face.max };
            let one_by_one: Vec<usize> = (0..edges.len()).filter(|&e| face.meets(&edges[e])).collect();
            let mut found = Vec::new();
            let mut at = 0;
            loop {
                at = all.next_near(&ApartBox::of_face(&face), at);
                if at >= edges.len() {
                    break;
                }
                found.push(at);
                at += 1;
            }
            assert_eq!(found, one_by_one);
            near += found.len();
        }
        assert!((1_000..250_000).contains(&near), "{near} are near");
    }
}
