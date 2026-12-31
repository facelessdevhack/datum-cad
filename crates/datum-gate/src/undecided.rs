//! What is written although it could not be proven.

use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::{report, status_exit, EXIT_INDETERMINATE};
use datum_core::discharge::Status;

/// Whether a file may be written although a proof could not be decided (`--allow-indeterminate`), and
/// which kinds of proof that has let through: the file exists then, and the design was not verified.
#[derive(Debug, Default)]
pub struct Undecided {
    allowed: AtomicBool,
    joint: AtomicBool,
    circulation: AtomicBool,
    spring: AtomicBool,
}

impl Undecided {
    pub const fn new(allowed: bool) -> Self {
        Undecided {
            allowed: AtomicBool::new(allowed),
            joint: AtomicBool::new(false),
            circulation: AtomicBool::new(false),
            spring: AtomicBool::new(false),
        }
    }

    pub fn allow(&self) {
        self.allowed.store(true, Ordering::Relaxed);
    }

    fn lets(&self, kind: &AtomicBool) -> bool {
        let allowed = self.allowed.load(Ordering::Relaxed);
        kind.fetch_or(allowed, Ordering::Relaxed);
        allowed
    }

    pub(crate) fn lets_joint(&self) -> bool {
        self.lets(&self.joint)
    }

    pub(crate) fn lets_circulation(&self) -> bool {
        self.lets(&self.circulation)
    }

    pub(crate) fn lets_spring(&self) -> bool {
        self.lets(&self.spring)
    }

    /// Whether anything was let through.
    pub fn written(&self) -> bool {
        [&self.joint, &self.circulation, &self.spring]
            .into_iter()
            .any(|kind| kind.load(Ordering::Relaxed))
    }

    /// A would-be success becomes exit 3 after writing with an indeterminate proof.
    pub fn exit(&self, code: ExitCode) -> ExitCode {
        if code != ExitCode::SUCCESS {
            return code;
        }
        if self.joint.load(Ordering::Relaxed) {
            report::error(format_args!(
                "written with --allow-indeterminate, but a retained joint's proof is \
                 INDETERMINATE — not verified, exit {EXIT_INDETERMINATE}"
            ));
            return ExitCode::from(EXIT_INDETERMINATE);
        }
        if self.circulation.load(Ordering::Relaxed) {
            return ExitCode::from(EXIT_INDETERMINATE);
        }
        self.spring_exit(code)
    }

    /// [`Self::exit`] of a command that has told the joints already.
    pub fn spring_exit(&self, code: ExitCode) -> ExitCode {
        if code == ExitCode::SUCCESS && self.spring.load(Ordering::Relaxed) {
            report::error(
                "written with --allow-indeterminate, but a spring check is INDETERMINATE",
            );
            status_exit(Status::Indeterminate)
        } else {
            code
        }
    }
}
