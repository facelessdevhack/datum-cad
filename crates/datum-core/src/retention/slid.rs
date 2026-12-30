//! What the proof of a claim measured on the way of the part, as numbers.

/// Where a part gets past what is in its way, or may.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Passes {
    /// With its joint turned so far (rad, the second side against the first) from where it stands.
    Turned(f64),
    /// Moved to the side in the play of its pin / guide.
    Aside,
}

/// The way of one claim ([`super::ClaimResult`]): in mm from where the part stands, a `rail_along`'s
/// along its path from the end of its range. `None`: not measured.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Slid {
    /// The members met where the part stands, each after so much at most, whether or not they hold it.
    pub met: Vec<(usize, f64)>,
    /// Its pin / guide is proven to hold it over so much at least.
    pub held: Option<f64>,
    /// It is off its pin / guide, or clear of everything beside it, after so much, where it stands or
    /// turned as [`Self::passes`] says.
    pub off: Option<f64>,
    /// So much of the way was looked at and is decided: up to what it meets, or clear.
    pub tested: Option<f64>,
    /// How far a spin claim turned it to either side (radians).
    pub turned: Option<f64>,
    pub passes: Option<Passes>,
    /// The way that is free is not the claim's own one, but this one, to the side.
    pub aside: Option<[f64; 3]>,
    /// It is proven to stay in this room on its way to what holds it.
    pub room: Option<Room>,
    /// Moved to the side in this direction (a unit vector of the world), where it stands, nothing of its guide is
    /// seen in its way.
    pub open: Option<[f64; 3]>,
}

/// The room a guide leaves a part, whatever it does but tilt: how far (mm) at most it gets to the side of where it
/// is drawn, and how far (rad) it turns either way, if the guide is shown to stop that.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Room {
    pub play: f64,
    pub turn: Option<f64>,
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

    /// `by` holds it, met after so much at most.
    pub(super) fn and(mut self, by: (usize, f64)) -> Slid {
        if self.meets(by.0).is_none() {
            self.met.push(by);
            self.tested = Some(by.1);
        }
        self
    }
}
