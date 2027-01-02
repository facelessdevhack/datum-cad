//! What a design has to pass before a file of it is written, for every command and for Python: the names of
//! its parts are registered, its joints hold and can be put together, the parts go in in some order, what
//! moves does not collide, springs, forces and circulations are as they have to be, and every part is where
//! it is required to be ([`gate`], [`export`]).
//!
//! What is found is said through [`report`]: a command prints it, a call from Python hears it
//! ([`report::hear`]).

use std::process::ExitCode;

pub mod circulation;
pub mod evidence;
pub mod export;
pub mod fields;
pub mod gaps;
pub mod gate;
pub mod gate_cache;
pub mod joints;
pub mod kernel;
pub mod laser;
pub mod memory;
pub mod motion;
pub mod mounting_pose;
pub mod phases;
mod proven;
pub mod records;
pub mod report;
pub mod requirements;
pub mod sources;
pub mod spring_report;
pub mod sweeps;
pub mod told;
pub mod undecided;
pub mod verdict_cache;

use joints::uncertified_joints;
use kernel::{insertion_order_with, kernel_version, loose_report, motion_report};
#[cfg(feature = "occt")]
use kernel::{release_check_backend, with_check_backend};
use requirements::print_obligation_results;
use sweeps::{print_motion, print_teeth};
pub use undecided::Undecided;

/// Exit code `3` — INDETERMINATE: an obligation could not be MEASURED (the
/// geometry build failed, or the kernel-free path cannot measure), so the design
/// was never verified. Distinct from `1` (a measured hard FAIL / rejected) so CI
/// can tell an unmeasured design apart from a violated one and never green-light
/// either. Used by `datum verify` / `datum build`.
pub const EXIT_INDETERMINATE: u8 = 3;

/// The stack reserved for the compile thread (virtual memory — pages are committed only
/// as they are touched).
pub const COMPILE_STACK_BYTES: usize = 256 * 1024 * 1024;

/// The exit code of a motion verdict (`0` / `1` / `3`).
pub fn status_exit(status: datum_core::discharge::Status) -> ExitCode {
    match status {
        datum_core::discharge::Status::Pass => ExitCode::SUCCESS,
        datum_core::discharge::Status::Fail => ExitCode::FAILURE,
        datum_core::discharge::Status::Indeterminate => ExitCode::from(EXIT_INDETERMINATE),
    }
}

/// The worse of two exit codes: `2` (usage) and `1` (failure) beat `3` (indeterminate),
/// which beats `0`.
pub fn combine_exit(a: ExitCode, b: ExitCode) -> ExitCode {
    let rank = |c: &ExitCode| {
        if *c == ExitCode::SUCCESS {
            0
        } else if *c == ExitCode::from(EXIT_INDETERMINATE) {
            1
        } else if *c == ExitCode::FAILURE {
            2
        } else {
            3
        }
    };
    if rank(&b) > rank(&a) {
        b
    } else {
        a
    }
}

/// Which `emit` of the program made it, from 1, as the requirements about places name it.
pub fn emit_number(
    design: &datum_core::ir::Design,
    root: Option<datum_core::ir::ShapeId>,
) -> usize {
    let of = root.and_then(|r| design.emit_numbers.get(&r));
    of.copied().unwrap_or(1)
}
