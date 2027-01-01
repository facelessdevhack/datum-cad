//! Many searches for a smallest gap side by side.
//!
//! A search asks for one measurement after the other, each where the last one left it, and the kernel answers a batch at
//! once. So every search runs on a thread of its own and hands in what it wants to know ([`Desk`]); when all that still run
//! wait for the kernel, it answers them together. Every answer is what it is whenever it is asked for, so every search
//! goes the same way as alone.

use super::nearest::kernel_gaps;
use super::{KernelSide, PairTask};
use crate::assembly::Transform;
use crate::geom::{GeometryBackend, Handle};
use std::sync::mpsc::{channel, Receiver, Sender};

/// The placements of all members at a driver value.
type Placed = Option<Vec<Option<Transform>>>;
type PoseAt<'a> = dyn FnMut(f64) -> Placed + 'a;
/// What the kernel measures instead of a large still body, and how far that stands for it ([`KernelSide::near`]).
type Near = Option<(Option<Handle>, f64)>;

/// Where a search gets its measurements and poses from.
pub(super) trait Desk {
    /// The gap between `moving`, placed at `rel`, and `still`.
    fn gap(&mut self, moving: Handle, still: Handle, rel: &Transform) -> Option<f64>;
    /// [`KernelSide::near`].
    fn near(&mut self, kernel: &mut KernelSide, task: &PairTask, rel: &Transform) -> Near;
    /// [`KernelSide::cut`].
    fn cut(&mut self, kernel: &mut KernelSide, task: &PairTask) -> bool;
    fn pose(&mut self, q: f64) -> Placed;
}

/// One search alone.
pub(super) struct Alone<'a, 'p, B> {
    pub backend: &'a mut B,
    pub pose_at: &'a mut PoseAt<'p>,
}

impl<B: GeometryBackend> Desk for Alone<'_, '_, B> {
    fn gap(&mut self, moving: Handle, still: Handle, rel: &Transform) -> Option<f64> {
        kernel_gaps(self.backend, &[(moving, still, *rel)]).pop()?
    }

    fn near(&mut self, kernel: &mut KernelSide, task: &PairTask, rel: &Transform) -> Near {
        kernel.near(self.backend, task, rel)
    }

    fn cut(&mut self, kernel: &mut KernelSide, task: &PairTask) -> bool {
        kernel.cut(self.backend, task)
    }

    fn pose(&mut self, q: f64) -> Placed {
        (self.pose_at)(q)
    }
}

enum Ask {
    Gap(Handle, Handle, Transform),
    Near(KernelSide, PairTask, Transform),
    Cut(KernelSide, PairTask),
    Pose(f64),
    /// The search has ended.
    Nothing,
}

enum Answer {
    Gap(Option<f64>),
    Near(KernelSide, Near),
    Cut(KernelSide, bool),
    Pose(Placed),
}

/// One search of several.
struct Among {
    me: usize,
    to: Sender<(usize, Ask)>,
    from: Receiver<Answer>,
}

impl Among {
    /// `None`: nobody answers any more.
    fn ask(&self, what: Ask) -> Option<Answer> {
        self.to.send((self.me, what)).ok()?;
        self.from.recv().ok()
    }
}

impl Drop for Among {
    fn drop(&mut self) {
        // (Nobody there any more: nobody waits for it.)
        let _ = self.to.send((self.me, Ask::Nothing));
    }
}

impl Desk for Among {
    fn gap(&mut self, moving: Handle, still: Handle, rel: &Transform) -> Option<f64> {
        match self.ask(Ask::Gap(moving, still, *rel))? {
            Answer::Gap(gap) => gap,
            _ => None,
        }
    }

    fn near(&mut self, kernel: &mut KernelSide, task: &PairTask, rel: &Transform) -> Near {
        match self.ask(Ask::Near(kernel.clone(), task.clone(), *rel))? {
            Answer::Near(cut, near) => {
                *kernel = cut;
                near
            }
            _ => None,
        }
    }

    fn cut(&mut self, kernel: &mut KernelSide, task: &PairTask) -> bool {
        match self.ask(Ask::Cut(kernel.clone(), task.clone())) {
            Some(Answer::Cut(cut, done)) => {
                *kernel = cut;
                done
            }
            _ => false,
        }
    }

    fn pose(&mut self, q: f64) -> Placed {
        match self.ask(Ask::Pose(q))? {
            Answer::Pose(placed) => placed,
            _ => None,
        }
    }
}

/// What `search` finds for each of `all`, in their order.
pub(super) fn side_by_side<T: Send, R: Send>(
    backend: &mut impl GeometryBackend,
    pose_at: &mut PoseAt<'_>,
    all: &mut [T],
    search: &(impl Fn(&mut T, &mut dyn Desk) -> R + Sync),
) -> Vec<R> {
    if let [one] = all {
        return vec![search(one, &mut Alone { backend, pose_at })];
    }
    let found: Vec<Option<R>> = std::thread::scope(|scope| {
        let (to, asked) = channel();
        let mut answers = Vec::new();
        let mut running = Vec::new();
        for (me, one) in all.iter_mut().enumerate() {
            let (answer, from) = channel();
            let to = to.clone();
            let work = move || search(one, &mut Among { me, to, from });
            running.push(std::thread::Builder::new().spawn_scoped(scope, work).ok());
            answers.push(answer);
        }
        drop(to);
        let mut left = running.iter().flatten().count();
        let mut waiting: Vec<(usize, Ask)> = Vec::new();
        // (It ends when every search has: each of them says so, or its end of the channel is gone.)
        while let Ok((who, what)) = asked.recv() {
            let tell = |who: usize, answer: Answer| {
                // (Nobody there any more: nothing to tell.)
                let _ = answers[who].send(answer);
            };
            match what {
                Ask::Nothing => left -= 1,
                Ask::Pose(q) => tell(who, Answer::Pose(pose_at(q))),
                what => waiting.push((who, what)),
            }
            if waiting.len() < left || waiting.is_empty() {
                continue;
            }
            waiting.sort_by_key(|w| w.0);
            let mut gaps = Vec::new();
            for (who, what) in waiting.drain(..) {
                match what {
                    Ask::Gap(moving, still, rel) => gaps.push((who, (moving, still, rel))),
                    Ask::Near(mut kernel, task, rel) => {
                        let near = kernel.near(backend, &task, &rel);
                        tell(who, Answer::Near(kernel, near));
                    }
                    Ask::Cut(mut kernel, task) => {
                        let done = kernel.cut(backend, &task);
                        tell(who, Answer::Cut(kernel, done));
                    }
                    Ask::Pose(_) | Ask::Nothing => {}
                }
            }
            let (who, gaps): (Vec<_>, Vec<_>) = gaps.into_iter().unzip();
            for (who, gap) in who.into_iter().zip(kernel_gaps(backend, &gaps)) {
                tell(who, Answer::Gap(gap));
            }
        }
        let ended = running.into_iter().map(|thread| {
            let ended = thread?.join();
            Some(ended.unwrap_or_else(|why| std::panic::resume_unwind(why)))
        });
        ended.collect()
    });
    // (One that got no thread has not begun.)
    let one_by_one = found.into_iter().zip(all);
    let one_by_one = one_by_one
        .map(|(found, one)| found.unwrap_or_else(|| search(one, &mut Alone { backend, pose_at })));
    one_by_one.collect()
}
