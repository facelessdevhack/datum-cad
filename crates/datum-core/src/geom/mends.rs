//! Places where a `swept_volume` is not the exact one, and what the user is told of them (`W0967`), at the
//! `swept_volume` in the source.
//!
//! Such a sweep takes minutes, so the geometry cache has to keep it, and everything that is made from it. But a shape
//! that is read back skips its whole subtree, and nobody would hear of the places. So an entry holds a [`MendTable`]
//! beside its shape: every mended sweep in the subtree with its places, by its content digest ([`memo::GeomDigest`]). A
//! hit says of each what a build says ([`Lowerer::tell_mends`]). The digest and not the shape's number, because an
//! entry serves every design with the same content, and there the sweep has another number and another place in the
//! source.
//!
//! That is all a hit can say again. A subtree with any other warning is not stored.

use std::collections::BTreeSet;

use super::{memo, GeometryBackend, Lowerer};
use crate::diag::Diagnostic;
use crate::ir::{Design, ShapeId};

/// A place where a swept volume is not the exact one ([`GeometryBackend::swept_mends`]). Lengths in mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweptMend {
    pub at: [f64; 3],
    pub width: f64,
    /// How far the result is outside of the exact volume there, at most.
    pub outside: f64,
    /// A flat post covers it: no face could be carried on over the others.
    pub is_flat: bool,
}

/// None if there are none.
fn said_of(mends: &[SweptMend]) -> Option<String> {
    let widest = mends.iter().max_by(|a, b| a.width.total_cmp(&b.width))?;
    let outside = mends.iter().map(|m| m.outside).fold(0.0, f64::max);
    let flat = mends.iter().filter(|m| m.is_flat).count();
    let [x, y, z] = widest.at;
    let posts = if flat > 0 {
        format!(" ({flat} of them are covered by a flat post)")
    } else {
        String::new()
    };
    Some(format!(
        "the borders of the faces do not come out at {} place(s) of the swept volume, and one face \
         was carried on over the others there{posts}: the volume is up to {outside:.4} mm too \
         large there, over {:.3} mm at most (the widest is near {x:.3}, {y:.3}, {z:.3})",
        mends.len(),
        widest.width
    ))
}

/// The mended sweeps in the subtree of one shape.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MendTable(Vec<(memo::GeomDigest, Vec<SweptMend>)>);

/// The bytes of one place in a table: five numbers and a flag.
const PLACE: usize = 5 * 8 + 1;

impl MendTable {
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Empty where nothing was mended.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for (digest, mends) in &self.0 {
            out.extend_from_slice(digest);
            out.extend_from_slice(&(mends.len() as u64).to_le_bytes());
            for m in mends {
                let [x, y, z] = m.at;
                for number in [x, y, z, m.width, m.outside] {
                    out.extend_from_slice(&number.to_bits().to_le_bytes());
                }
                out.push(u8::from(m.is_flat));
            }
        }
        out
    }

    /// `None` for anything that [`to_bytes`](Self::to_bytes) did not write.
    pub fn from_bytes(mut bytes: &[u8]) -> Option<MendTable> {
        let mut table = Vec::new();
        while !bytes.is_empty() {
            let (digest, rest) = bytes.split_first_chunk::<32>()?;
            let (count, rest) = rest.split_first_chunk::<8>()?;
            let count = usize::try_from(u64::from_le_bytes(*count)).ok()?;
            let (places, rest) = rest.split_at_checked(count.checked_mul(PLACE)?)?;
            let place = |place: &[u8]| {
                let (numbers, flag) = place.split_at_checked(PLACE - 1)?;
                let mut numbers = numbers.as_chunks::<8>().0.iter();
                let mut next = || Some(f64::from_bits(u64::from_le_bytes(*numbers.next()?)));
                Some(SweptMend {
                    at: [next()?, next()?, next()?],
                    width: next()?,
                    outside: next()?,
                    is_flat: match flag {
                        [0] => false,
                        [1] => true,
                        _ => return None,
                    },
                })
            };
            let mends: Option<Vec<SweptMend>> = places.chunks(PLACE).map(place).collect();
            table.push((*digest, mends.filter(|mends| !mends.is_empty())?));
            bytes = rest;
        }
        Some(MendTable(table))
    }
}

/// `root` and every shape that it is made from, each once and after its inputs.
fn made_from(design: &Design, root: ShapeId) -> Vec<ShapeId> {
    let mut order = Vec::new();
    let mut seen = BTreeSet::from([root]);
    // A shape on the way, and how many of its inputs were looked at.
    let mut way = vec![(root, 0)];
    while let Some((id, next)) = way.last_mut() {
        let inputs = design.shapes.get(id.0).map_or(&[][..], |s| &s.inputs);
        match inputs.get(*next) {
            Some(&input) => {
                *next += 1;
                if seen.insert(input) {
                    way.push((input, 0));
                }
            }
            None => {
                order.push(*id);
                way.pop();
            }
        }
    }
    order
}

impl<B: GeometryBackend> Lowerer<'_, B> {
    /// Once in a lowering, whether `id` was built or is in a shape that was read back.
    pub(super) fn tell_mends(&mut self, id: ShapeId, mends: Vec<SweptMend>) {
        if self.mended.iter().any(|(told, _)| *told == id) {
            return;
        }
        let Some(shape) = self.design.shapes.get(id.0) else {
            return;
        };
        if let Some(what) = said_of(&mends) {
            let warning = Diagnostic::warning(what, shape.span).with_code("W0967");
            self.warnings.push(warning);
            self.mended.push((id, mends));
        }
    }

    fn digest_of(&self, id: ShapeId) -> Option<memo::GeomDigest> {
        self.digests.as_ref()?.get(id.0).copied().flatten()
    }

    /// What an entry for `root` has to hold of the sweeps that this lowering mended, also of those that another shape
    /// needed before. `None` if a hit could not say all of it: one of them has no digest, or one that was told since
    /// there were `since` of them is none that `root` is made from.
    pub(super) fn mends_below(&self, root: ShapeId, since: usize) -> Option<MendTable> {
        let mut table = MendTable::default();
        if self.mended.is_empty() {
            return Some(table);
        }
        let below = made_from(self.design, root);
        let new = self.mended.get(since..).unwrap_or_default();
        if !new.iter().all(|(id, _)| below.contains(id)) {
            return None;
        }
        for id in below {
            if let Some((_, mends)) = self.mended.iter().find(|(told, _)| *told == id) {
                let digest = self.digest_of(id)?;
                if table.0.iter().all(|(known, _)| *known != digest) {
                    table.0.push((digest, mends.clone()));
                }
            }
        }
        Some(table)
    }

    /// The sweeps that `root`, read back with this table, is made from, each with its places. `None` if one of the
    /// table is not among them: the entry is not for this shape.
    pub(super) fn mended_in(
        &self,
        root: ShapeId,
        table: &MendTable,
    ) -> Option<Vec<(ShapeId, Vec<SweptMend>)>> {
        let mut found = Vec::new();
        if table.is_empty() {
            return Some(found);
        }
        let mut open: BTreeSet<memo::GeomDigest> = table.0.iter().map(|(d, _)| *d).collect();
        for id in made_from(self.design, root) {
            let digest = self.digest_of(id);
            if let Some((digest, mends)) = table.0.iter().find(|(d, _)| Some(*d) == digest) {
                open.remove(digest);
                found.push((id, mends.clone()));
            }
        }
        open.is_empty().then_some(found)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mend(x: f64, width: f64, is_flat: bool) -> SweptMend {
        SweptMend {
            at: [x, 2.0, 3.0],
            width,
            outside: 0.0012,
            is_flat,
        }
    }

    // Value: protects=a swept volume that is a hair too large at some places says so, with how far and where; fails_when=the
    // warning is silent, names no place, or counts the flat posts wrong; seam=none; no_claim=that the volume is right.
    #[test]
    fn a_mended_swept_volume_is_told() {
        assert_eq!(said_of(&[]), None);
        let said = said_of(&[mend(7.0, 0.008, false), mend(1.5, 0.02, false)]).unwrap();
        assert!(said.contains("at 2 place(s)"), "{said}");
        assert!(
            said.contains("up to 0.0012 mm too large there, over 0.020 mm"),
            "{said}"
        );
        assert!(said.contains("near 1.500, 2.000, 3.000"), "{said}");
        assert!(!said.contains("flat post"), "{said}");
        let said = said_of(&[mend(7.0, 0.008, true)]).unwrap();
        assert!(
            said.contains("1 of them are covered by a flat post"),
            "{said}"
        );
    }

    // Value: protects=the places come back from a cache entry bit for bit, and a table that is none is not taken for an empty
    // one; fails_when=a number is rounded, or damaged bytes read as "nothing was mended"; why_new=new part of an entry;
    // seam=none; no_claim=the entry's own checksum
    #[test]
    fn a_table_reads_back_exactly_or_not_at_all() {
        assert_eq!(MendTable::default().to_bytes(), b"");
        assert_eq!(MendTable::from_bytes(b""), Some(MendTable::default()));
        let table = MendTable(vec![
            ([7; 32], vec![mend(0.1 + 0.2, 1e-3 / 3.0, false)]),
            (
                [9; 32],
                vec![mend(-0.0, 0.02, true), mend(5.0, 0.01, false)],
            ),
        ]);
        let bytes = table.to_bytes();
        let back = MendTable::from_bytes(&bytes).expect("a table");
        assert_eq!(back, table);
        assert_eq!(back.to_bytes(), bytes);
        for cut in 1..bytes.len() {
            let whole = cut == 32 + 8 + PLACE;
            assert_eq!(MendTable::from_bytes(&bytes[..cut]).is_some(), whole);
        }
        let mut flag = bytes.clone();
        *flag.last_mut().unwrap() = 2;
        assert_eq!(MendTable::from_bytes(&flag), None);
        let mut count = bytes;
        count[32..40].fill(0xff);
        assert_eq!(MendTable::from_bytes(&count), None);
    }
}
