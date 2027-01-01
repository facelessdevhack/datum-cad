//! How sure a result is, and what a machine that passes still rests on.

/// What a result rests on, the surest first.
#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    serde::Serialize,
    serde::Deserialize,
)]
#[serde(rename_all = "lowercase")]
pub enum Basis {
    /// Shown for every position and every way out that counts.
    #[default]
    Proven,
    /// Tried at positions, and it held at each of them.
    Tested,
    /// Said by the author, with a reason.
    Assumed,
}

impl Basis {
    pub fn name(self) -> &'static str {
        match self {
            Self::Proven => "proven",
            Self::Tested => "tested",
            Self::Assumed => "assumed",
        }
    }

    pub fn tag(self) -> &'static str {
        match self {
            Self::Proven => "PROVEN",
            Self::Tested => "TESTED",
            Self::Assumed => "ASSUMED",
        }
    }

    /// The basis of what rests on both: the weaker one.
    pub fn and(self, other: Basis) -> Basis {
        self.max(other)
    }
}

/// What kind of thing a machine that passes still rests on.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
pub enum OpenKind {
    Tested,
    Assumed,
    NotChecked,
}

impl OpenKind {
    /// The word in front of its line in every report.
    pub fn tag(self) -> &'static str {
        match self {
            OpenKind::Tested => "TESTED",
            OpenKind::Assumed => "ASSUMED",
            OpenKind::NotChecked => "NOT CHECKED",
        }
    }
}

/// One thing that is not proven and does not stop the machine: listed at the end of every report,
/// refused where everything has to be proven.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub struct OpenPoint {
    pub kind: OpenKind,
    /// What it is about: "mounting order", "`slot` / `pin` across the slot".
    pub what: String,
    /// The author's reason, or what was tried.
    pub why: Option<String>,
}

impl OpenPoint {
    pub fn line(&self) -> String {
        match &self.why {
            Some(why) => format!("{}: {} ({why})", self.kind.tag(), self.what),
            None => format!("{}: {}", self.kind.tag(), self.what),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a result is no surer than the weakest thing it rests on; fails_when=an assumption is lost beside a proof; why_new=new type; seam=none; no_claim=none
    #[test]
    fn a_result_is_as_sure_as_the_weakest_of_what_it_rests_on() {
        assert_eq!(Basis::Proven.and(Basis::Assumed), Basis::Assumed);
        assert_eq!(Basis::Assumed.and(Basis::Tested), Basis::Assumed);
        assert_eq!(Basis::Tested.and(Basis::Proven), Basis::Tested);
        assert_eq!(Basis::default(), Basis::Proven);
    }

    // Value: protects=the reason stands in the line; fails_when=it is dropped; why_new=new type; seam=none; no_claim=none
    #[test]
    fn the_line_of_an_open_point_has_its_reason() {
        let point = OpenPoint {
            kind: OpenKind::Assumed,
            what: "`lid` on `box`".into(),
            why: Some("a magnet holds it".into()),
        };
        assert_eq!(point.line(), "ASSUMED: `lid` on `box` (a magnet holds it)");
    }
}
