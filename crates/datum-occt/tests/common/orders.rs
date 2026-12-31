//! What a test expects of a mounting order, and by which proof there is none.

use datum_core::insertion::{InsertionOrder, OrderOutcome};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Says {
    Ordered,
    /// There is none: [`datum_core::insertion::Proof::reason`].
    Never(&'static str),
    /// No way was found for something, and nothing shows that there is none.
    NotFound,
    /// Something could not be measured.
    NotMeasured,
}

/// The bolts do not fit the parts they hold themselves.
pub const BOLTS: Says = Says::Never("bolt-does-not-fit");
/// The own parts of a bolt stand where its tool comes in.
pub const TOOL: Says = Says::Never("tool-blocked");
/// A joint does not go together past its own two parts.
pub const JOINT: Says = Says::Never("joint-blocked");
/// A chain does not go into its own track.
pub const CHAIN: Says = Says::Never("chain-blocked");
/// Two bodies stand in each other.
pub const COLLIDE: Says = Says::Never("parts-collide");
/// Two parts that no motion takes apart.
pub const APART: Says = Says::Never("never-apart");

pub fn says(order: &InsertionOrder) -> Says {
    match (&order.outcome, &order.no_way) {
        (OrderOutcome::Ordered, _) => Says::Ordered,
        (OrderOutcome::Blocked(proof), _) => Says::Never(proof.reason()),
        (OrderOutcome::Indeterminate, Some(_)) => Says::NotFound,
        (OrderOutcome::Indeterminate, None) => Says::NotMeasured,
        (OrderOutcome::StatedBlocked | OrderOutcome::NotChecked, _) => {
            unreachable!("these orders are searched, not stated")
        }
    }
}

/// Bolts that do not fit the parts they hold. That is proven where all that they are measured on is `made` for the
/// machine: nobody knows of an imported part whether it is one rigid body.
pub fn unfit(made: bool) -> Says {
    match made {
        true => BOLTS,
        false => Says::NotFound,
    }
}
