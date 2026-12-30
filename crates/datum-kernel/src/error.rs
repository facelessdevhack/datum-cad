//! Errors of the bridge, and the one place where the kernel is caught.

use std::any::Any;
use std::cell::Cell;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::{Once, OnceLock};

use occt_parallel::work;

/// A failed call. [`Exception::what`] is its message, as with `cxx::Exception`.
#[derive(Clone, Debug)]
pub struct Exception(String);

impl Exception {
    pub fn what(&self) -> &str {
        &self.0
    }
}

/// What a function of the bridge returns.
pub type Result<T> = std::result::Result<T, Exception>;

/// What the inside of a function of the bridge returns. `?` works on the errors of the kernel.
pub(crate) type Answer<T> = std::result::Result<T, Failure>;

/// Why a call failed.
#[derive(Debug)]
pub(crate) enum Failure {
    /// In datum's words, without the name of the operation. Made by [`fail!`](crate::error::fail).
    Said(String),
    /// The same with the code datum shows for it (`E0483`).
    Coded(&'static str, String),
    /// All of the message, with its code if it has one, without the operation: what a file or a shape holds is
    /// the same for whoever asks. Made by `fail!(whole ...)`.
    Whole(String),
    /// In the kernel's words: an error it returned, or its panic.
    Kernel(String),
    /// A volume (mm³) that nobody can tell, but that lies between these two for certain; and why it cannot be told.
    Between(f64, f64, Box<Failure>),
}

/// Every error of the kernel. (`Failure` is no `std::error::Error` itself, or this would clash with
/// `impl From<T> for T`.)
impl<E: std::error::Error> From<E> for Failure {
    fn from(e: E) -> Failure {
        Failure::Kernel(e.to_string())
    }
}

impl Failure {
    /// The same without its code. E0417 is for a solid that somebody wanted: who only asks how much two solids share gets
    /// no answer, which is no fault of a solid.
    pub(crate) fn without_code(self) -> Failure {
        match self {
            Failure::Coded(_, what) => Failure::Said(what),
            Failure::Between(low, high, why) => {
                Failure::Between(low, high, Box::new(why.without_code()))
            }
            other => other,
        }
    }

    /// The same for a volume of which it is known that it lies between these two (mm³), whatever was known before of a
    /// part of it. (Nothing is known where no number is the upper one.)
    pub(crate) fn between(self, low: f64, high: f64) -> Failure {
        let why = match self {
            Failure::Between(_, _, why) => why,
            why => Box::new(why),
        };
        match high.is_finite() {
            true => Failure::Between(low, high, why),
            false => *why,
        }
    }

    /// The message of a failure of `op`. The code comes first: `datum-occt` looks for it there.
    pub(crate) fn told(self, op: &str) -> String {
        match self {
            Failure::Said(what) => format!("{op}: {what}"),
            Failure::Coded(code, what) => format!("{code}: {op}: {what}"),
            Failure::Whole(what) => what,
            // (A map of the kernel without the piece it looked for. The name of the map tells nobody anything.)
            Failure::Kernel(what) if what.contains("NoSuchObject: ") => {
                format!("{op}: the kernel lost a piece of this shape and has no result")
            }
            Failure::Kernel(what) => format!("the kernel, {op}: {what}"),
            // (`message_err` of datum-occt reads it.)
            Failure::Between(low, high, why) => format!("BETWEEN:{low}:{high}:{}", why.told(op)),
        }
    }
}

/// Returns a [`Failure::Said`]: `fail!("the radius must be positive")`, or a [`Failure::Coded`]:
/// `fail!(code "E0483", "no edge lies in the region")`, or a [`Failure::Whole`]:
/// `fail!(whole "E0511: an edge has no 3D curve")`.
macro_rules! fail {
    (whole $($what:tt)+) => {
        return Err($crate::error::Failure::Whole(format!($($what)+)))
    };
    (code $code:literal, $($what:tt)+) => {
        return Err($crate::error::Failure::Coded($code, format!($($what)+)))
    };
    ($($what:tt)+) => {
        return Err($crate::error::Failure::Said(format!($($what)+)))
    };
}
pub(crate) use fail;

/// Runs the function `op` of the bridge. Every call into the kernel goes through here, so a panic of
/// the kernel ends as an error of the operation that ran into it.
///
/// The work may have changed the context before it panicked. So whoever writes to the context does it
/// last, when the kernel is done.
pub(crate) fn called<T>(op: &str, work: impl FnOnce() -> Answer<T>) -> Result<T> {
    message(op, work).map_err(Exception)
}

/// [`called`] for a batch, which gives back messages.
pub(crate) fn message<T>(
    op: &str,
    work: impl FnOnce() -> Answer<T>,
) -> std::result::Result<T, String> {
    within(op, LIMIT.load(Relaxed), work).map_err(|failure| failure.told(op))
}

/// For a part of an operation that may do `steps` of work, with the failure as it is: a stop has a code, E0519. What it does
/// counts for the operation around it as well. If that has no steps left, that one is stopped, and not only this part of it.
pub(crate) fn within<T>(op: &str, steps: u64, work: impl FnOnce() -> Answer<T>) -> Answer<T> {
    let (mut used, mut limit) = (0, 0);
    let limited = || {
        work::limited(steps, || {
            let done = work();
            (used, limit) = (work::used(), work::used() + work::left());
            done
        })
    };
    let done = quietly(|| catch_unwind(AssertUnwindSafe(limited)));
    if is_logged() {
        eprintln!("work {op} {used} of {limit}");
    }
    match done {
        Ok(Ok(done)) => done,
        Ok(Err(stopped)) => Err(too_much(stopped)),
        Err(panic) if panic.is::<work::TooMuchWork>() => resume_unwind(panic),
        Err(panic) => Err(Failure::Kernel(said_by(panic.as_ref()))),
    }
}

/// Runs a part of an operation whose failure is one of the answers: in words, also where the kernel panics.
pub(crate) fn in_words<T>(
    op: &str,
    part: impl FnOnce() -> Answer<T>,
) -> std::result::Result<T, String> {
    let done = catch_unwind(AssertUnwindSafe(part)).unwrap_or_else(|panic| {
        if panic.is::<work::TooMuchWork>() {
            // The end of the whole operation.
            resume_unwind(panic);
        }
        Err(Failure::Kernel(said_by(panic.as_ref())))
    });
    done.map_err(|failure| failure.told(op))
}

/// The steps of work (`occt_parallel::work`) that every operation may do. A step takes 30 to 130 ns, so this is one to
/// two minutes. The largest one of the examples and of the tests needs a twentieth of what it may do with [`allow_for`].
const STEPS: u64 = 1_000_000_000;
/// And what it may do more for each face and each edge of a shape it takes.
const STEPS_PER_PIECE: u64 = 1_000_000;
/// But no more than so many times what an operation on nothing may do, however large its shapes are: 3 to 10 minutes. (A STEP
/// file of 160 MB is written with a tenth of it. A fuse of two bodies of 100,000 triangles takes a fourteenth where they
/// cross and a fifth where they lie in nearly the same place.)
const MOST_TIMES: u64 = 5;
static LIMIT: AtomicU64 = AtomicU64::new(STEPS);
static PER_PIECE: AtomicU64 = AtomicU64::new(STEPS_PER_PIECE);

/// For the tests: every operation of the process may do `steps` of work, and `per_piece` more for each face and edge.
pub(crate) fn set_limit(steps: u64, per_piece: u64) {
    LIMIT.store(steps, Relaxed);
    PER_PIECE.store(per_piece, Relaxed);
}

/// The most that an operation may do.
fn most() -> u64 {
    LIMIT.load(Relaxed).saturating_mul(MOST_TIMES)
}

/// The operation may do so many steps more, as long as that is no more than [`most`].
fn allow(more: u64) {
    let limit = work::used().saturating_add(work::left());
    work::allow(more.min(most().saturating_sub(limit)));
}

/// The operation takes a shape of so many faces and edges, so it may work longer.
pub(crate) fn allow_for(pieces: usize) {
    allow((pieces as u64).saturating_mul(PER_PIECE.load(Relaxed)));
}

/// The work that is kept for what an operation still tells when a part of it was stopped: 3 to 13 seconds. A volume and the
/// points deep in a solid are made once for each solid, and a few rays and distances from there take some thousand steps.
const RESERVE: u64 = 100_000_000;

/// The operation has parts that [`at_most`] may stop. What it tells then has work of its own, whatever they used up.
pub(crate) fn keep_a_reserve() {
    work::allow(RESERVE);
}

/// Runs a part of an operation that may do no more than `steps` of work, nor than is left for the operation without its
/// reserve ([`keep_a_reserve`]), and is refused beyond them as the operation is.
pub(crate) fn at_most<T>(steps: u64, part: impl FnOnce() -> Answer<T>) -> Answer<T> {
    let left = work::left().saturating_sub(RESERVE);
    // (Where the operation ends it, all that this one may do is what it had not finished after.)
    let limit = match steps < left {
        true => steps,
        false => (work::used() + work::left()).saturating_sub(RESERVE),
    };
    work::limited(steps.min(left), part)
        .unwrap_or_else(|_| Err(too_much(work::TooMuchWork { limit })))
}

/// For an operation that shares out its steps itself.
pub(crate) fn steps_for(pieces: usize) -> u64 {
    let more = (pieces as u64).saturating_mul(PER_PIECE.load(Relaxed));
    LIMIT.load(Relaxed).saturating_add(more)
}

/// What one of several tries of an operation on so many pieces may do: a quarter of all.
pub(crate) fn a_try(pieces: usize) -> u64 {
    let more = (pieces as u64).saturating_mul(PER_PIECE.load(Relaxed));
    LIMIT.load(Relaxed).saturating_add(more).min(most()) / 4
}

/// The operation reads a file of so many bytes. (An edge takes some 500 bytes in a STEP file.)
pub(crate) fn allow_for_bytes(bytes: usize) {
    allow((bytes as u64).saturating_mul(PER_PIECE.load(Relaxed) / 500));
}

pub(crate) fn too_much(stopped: work::TooMuchWork) -> Failure {
    let steps = (stopped.limit + 500_000) / 1_000_000;
    Failure::Coded(
        "E0519",
        format!(
            "the geometry kernel was stopped: it had not finished after {steps} million steps of work, many times what \
             a shape of this size takes. Surfaces that nearly touch, nearly coincide or meet in a very flat angle can do \
             this: move or turn one body a little (0.01 mm), change the radius a little, or split the shape"
        ),
    )
}

/// With `OCCT_WORK` in the environment every operation writes its steps of work to stderr, and `swept_volume` what its
/// attempts come to.
pub(crate) fn is_logged() -> bool {
    static LOGGED: OnceLock<bool> = OnceLock::new();
    *LOGGED.get_or_init(|| std::env::var_os("OCCT_WORK").is_some())
}

thread_local! {
    /// Set while the thread works for a function of the bridge.
    static INSIDE: Cell<bool> = const { Cell::new(false) };
}

/// Runs `work`, whose panics are caught, without Rust's own message about them on stderr.
///
/// Whatever hook the process has for panics stays in place behind this one, and gets every other panic as before: those
/// of other threads, and those of this thread outside of the kernel.
fn quietly<T>(work: impl FnOnce() -> T) -> T {
    static HOOK: Once = Once::new();
    // (Nobody may change the hook while the thread is panicking.)
    if !std::thread::panicking() {
        HOOK.call_once(|| {
            let others = std::panic::take_hook();
            std::panic::set_hook(Box::new(move |panic| {
                // (Gone when the thread is about to end: then nothing of the kernel runs in it.)
                let inside = INSIDE.try_with(Cell::get).unwrap_or(false);
                if !inside && !occt_parallel::is_running_items() {
                    others(panic);
                }
            }));
        });
    }
    struct Back(bool);
    impl Drop for Back {
        fn drop(&mut self) {
            INSIDE.set(self.0);
        }
    }
    let _back = Back(INSIDE.replace(true));
    work()
}

fn said_by(panic: &(dyn Any + Send)) -> String {
    let what = (panic.downcast_ref::<&str>().copied())
        .or_else(|| panic.downcast_ref::<String>().map(String::as_str));
    match what {
        Some(what) => format!("a panic: {what}"),
        None => "a panic".to_string(),
    }
}

/// The body of a function that is declared but not written.
pub(crate) fn not_yet<T>(op: &str) -> Result<T> {
    called(op, || fail!("not yet written for the Rust kernel"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_failure_names_its_operation_and_a_code_comes_first() {
        let what = |work: fn() -> Answer<()>| called("cut", work).unwrap_err().what().to_string();
        assert_eq!(what(|| fail!("no {}", "tool")), "cut: no tool");
        assert_eq!(what(|| fail!(code "E0417", "wrong")), "E0417: cut: wrong");
        assert_eq!(what(|| fail!(whole "E0511: no curve")), "E0511: no curve");
        let kernel = what(|| Err(std::io::Error::other("lost").into()));
        assert_eq!(kernel, "the kernel, cut: lost");
        let lost = || {
            Err(Failure::Kernel(
                "NoSuchObject: NCollection_DataMap::Find".into(),
            ))
        };
        assert_eq!(
            what(lost),
            "cut: the kernel lost a piece of this shape and has no result"
        );
    }

    #[test]
    fn a_panic_is_an_error() {
        let e = called::<()>("cut", || panic!("index {}", 7)).unwrap_err();
        assert_eq!(e.what(), "the kernel, cut: a panic: index 7");
    }

    /// Panics inside a call of the bridge, on this thread and on those of the kernel, and outside of one.
    #[test]
    #[ignore = "started by nobody_hears_of_a_caught_panic, which reads what it writes to stderr"]
    fn panics_here_and_there() {
        let in_a_loop = || {
            let one = |_: &mut (), i: usize, _: &mut u8| {
                std::thread::sleep(std::time::Duration::from_millis(5));
                assert!(i != 60, "inside, in a loop");
            };
            occt_parallel::map_mut(true, true, &mut [0u8; 64], &mut (), || (), one);
            Ok(())
        };
        let what = |e: Exception| e.what().to_string();
        assert!(called("cut", in_a_loop)
            .map_err(what)
            .unwrap_err()
            .contains("in a loop"));
        assert!(called::<()>("cut", || panic!("inside, alone")).is_err());
        // A call within a call does not end the silence of the outer one.
        let nested = called::<()>("cut", || {
            called::<()>("fuse", || panic!("inside, twice")).unwrap_err();
            panic!("inside, afterwards")
        });
        assert!(nested.is_err());
        assert!(catch_unwind(|| panic!("outside, here")).is_err());
        let there = std::thread::spawn(|| panic!("outside, there")).join();
        assert!(there.is_err());
    }

    #[test]
    fn nobody_hears_of_a_caught_panic() {
        let test = std::env::current_exe().expect("this test");
        let name = "error::tests::panics_here_and_there";
        let child = std::process::Command::new(test)
            .args(["--ignored", "--exact", name, "--nocapture"])
            .output()
            .expect("another process");
        let said = String::from_utf8_lossy(&child.stderr);
        assert!(child.status.success(), "{said}");
        assert!(!said.contains("inside"), "{said}");
        for heard in ["outside, here", "outside, there"] {
            assert_eq!(said.matches(heard).count(), 1, "{said}");
        }
    }

    /// A part of an operation that uses up what the operation has left is no failure of its own, and no panic of the kernel:
    /// the operation is what was stopped.
    #[test]
    fn the_limit_of_the_operation_ends_the_operation() {
        let part = |steps: u64, does: usize| {
            let work = || {
                work::ticks(does);
                Ok(())
            };
            within("a part", steps, work).map_err(|why| why.told("it"))
        };
        let whole = |steps: u64, does: usize| {
            let mut after = None;
            let ran = work::limited(1000, || after = Some(part(steps, does)));
            (ran.is_ok(), after)
        };
        assert_eq!(whole(500, 400), (true, Some(Ok(()))));
        let (ran, after) = whole(500, 600);
        let said = after.expect("it goes on").expect_err("the part is stopped");
        assert!(ran && said.starts_with("E0519: it: "), "{said}");
        assert_eq!(whole(5000, 2000), (false, None));
    }
}
