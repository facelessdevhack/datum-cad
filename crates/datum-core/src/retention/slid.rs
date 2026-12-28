//! What the proof of a claim measured on the way of the part, as numbers.

/// The way of one claim ([`super::ClaimResult`]): in mm from where the part stands, a `rail_along`'s
/// along its path from the end of its range. `None`: not measured.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Slid {
    /// The members met, each after so much at most, whether or not they hold the part.
    pub met: Vec<(usize, f64)>,
    /// Its pin / guide is proven to hold it over so much at least.
    pub held: Option<f64>,
    /// It is off its pin / guide, or clear of everything beside it, after so much.
    pub off: Option<f64>,
    /// So much of the way was looked at and is decided: up to what it meets, or clear.
    pub tested: Option<f64>,
    /// How far a spin claim turned it to either side (radians).
    pub turned: Option<f64>,
}

impl Slid {
    /// After how much, at most, it meets `member`.
    pub fn meets(&self, member: usize) -> Option<f64> {
        let met = self.met.iter().find(|m| m.0 == member);
        met.map(|m| m.1)
    }

    /// It runs into `member` after `at`.
    pub(super) fn into(member: usize, at: f64, held: Option<f64>) -> Slid {
        Slid {
            met: vec![(member, at)],
            held,
            tested: Some(at),
            ..Slid::default()
        }
    }
}
