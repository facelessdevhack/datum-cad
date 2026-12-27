//! The questions about one scene, each kind at a desk of its own ([`Work`]): a child that is
//! started by the first question and again after it died.

use std::collections::VecDeque;
use std::future::Future;
use std::io;
use std::path::PathBuf;
use std::process::Stdio;
use std::sync::Arc;
use std::time::{Duration, Instant};

use datum_view_proto::{Answer, Query, QueryError};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::process::{ChildStdin, ChildStdout};
use tokio::sync::{mpsc, oneshot};
use tokio::task::JoinHandle;

use super::child::{self, Child, Spawner};
use super::drags::Drags;
use super::handle::Answered;
use super::workdir::GenDir;
use crate::display::protocol::{Ask, Missing, Reply, REMARK};

type Asker = oneshot::Sender<Result<Answered, QueryError>>;

pub(super) struct Question {
    /// The tab it is from.
    pub tab: Option<u64>,
    pub query: Query,
    pub reply: Asker,
}

/// The search for the mounting order may take so many times as long as a build. It keeps nobody
/// waiting who does not want its answer, and one that is stopped has to begin again from nothing.
pub(crate) const SEARCH_TIMES: u32 = 6;

/// A child that moves parts and died is started again so many times.
const RESTARTS: u32 = 2;

/// What the child of a desk does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Work {
    /// It has the exact shapes loaded and stays for the next question.
    Measure,
    /// The same for volumes. What solids share can take minutes to measure: nobody who measures
    /// something else waits for that, and what was measured once the child remembers.
    Volume,
    /// It looks for the mounting order, which can take minutes: nobody who measures waits for
    /// that. There is one answer about a scene, so it is kept and the child goes.
    Mounting,
    /// It moves parts by hand ([`datum_view_proto::moving`]). Compiling the design is most of its
    /// work and a question takes no time, so it stays also when nobody wants the answer any more.
    Motion,
}

impl Work {
    pub fn on(query: &Query) -> Self {
        match query {
            Query::Mounting => Work::Mounting,
            Query::Volume { .. } => Work::Volume,
            Query::Movable
            | Query::Pull(_)
            | Query::OtherWay(_)
            | Query::Move(_)
            | Query::Settle(_) => Work::Motion,
            Query::Measure { .. }
            | Query::Lookup { .. }
            | Query::Section { .. }
            | Query::Point(_) => Work::Measure,
        }
    }

    fn command(self) -> &'static str {
        match self {
            Work::Measure | Work::Volume => "__display-query",
            Work::Mounting => "__display-mounting",
            Work::Motion => "__display-motion",
        }
    }

    /// The child, in a sentence for people.
    fn child(self) -> &'static str {
        match self {
            Work::Measure => "the query process",
            Work::Volume => "the measuring of volumes",
            Work::Mounting => "the search for the mounting order",
            Work::Motion => "the process that moves the parts",
        }
    }

    fn log(self, dir: &GenDir) -> PathBuf {
        match self {
            Work::Measure => dir.query_log(),
            Work::Volume => dir.volume_log(),
            Work::Mounting => dir.mounting_log(),
            Work::Motion => dir.motion_log(),
        }
    }

    /// How long an answer may take where a build may take `build`.
    pub fn limit(self, build: Duration) -> Duration {
        match self {
            Work::Measure | Work::Volume | Work::Motion => build,
            Work::Mounting => build.saturating_mul(SEARCH_TIMES),
        }
    }

    fn too_long(self, limit: Duration) -> QueryError {
        let seconds = limit.as_secs_f64();
        match self {
            Work::Measure => QueryError::Kernel {
                why: format!("no answer within {seconds} s, {} was stopped", self.child()),
            },
            Work::Volume | Work::Mounting | Work::Motion => QueryError::TimeLimit { seconds },
        }
    }
}

pub(super) struct Setup {
    pub work: Work,
    pub exe: PathBuf,
    pub generation: u64,
    pub dir: Arc<GenDir>,
    /// A question that takes longer kills the child: nothing else ends a hang in the kernel.
    pub timeout: Duration,
    /// The same for a step of a drag: the page waits for it with the button held down.
    pub step: Duration,
}

impl Setup {
    fn limit(&self, query: &Query) -> Duration {
        match query {
            Query::Pull(_) | Query::OtherWay(_) | Query::Move(_) => self.step,
            _ => self.timeout,
        }
    }
}

/// Answers the questions about one generation, one after another. Who asks what is being worked on
/// already gets that answer too.
pub(super) struct Desk {
    questions: mpsc::UnboundedSender<Question>,
    retire: oneshot::Sender<QueryError>,
    task: JoinHandle<()>,
}

impl Desk {
    pub fn open(spawner: Spawner, setup: Setup) -> Self {
        let (questions, queue) = mpsc::unbounded_channel();
        let (retire, retired) = oneshot::channel();
        let task = tokio::spawn(serve(spawner, setup, queue, retired));
        Desk {
            questions,
            retire,
            task,
        }
    }

    pub fn ask(&self, question: Question) {
        if let Err(mpsc::error::SendError(q)) = self.questions.send(question) {
            let _ = q.reply.send(Err(QueryError::Kernel {
                why: "the query process is not watched any more".into(),
            }));
        }
    }

    /// Stop for good: the question being worked on and all waiting ones are answered `why`.
    /// The returned task ends once the child is reaped.
    pub fn retire(self, why: QueryError) -> JoinHandle<()> {
        let _ = self.retire.send(why);
        self.task
    }
}

async fn serve(
    spawner: Spawner,
    setup: Setup,
    mut queue: mpsc::UnboundedReceiver<Question>,
    mut retired: oneshot::Receiver<QueryError>,
) {
    let mut line: Option<Line> = None;
    let mut deaths = 0;
    let mut drags = Drags::new(setup.generation);
    let moves = setup.work == Work::Motion;
    // What came while another question was worked on.
    let mut waiting: VecDeque<Question> = VecDeque::new();
    let mut kept: Option<Answered> = None;
    let why = loop {
        let question = tokio::select! {
            biased;
            why = &mut retired => break why,
            question = async {
                match waiting.pop_front() {
                    Some(question) => Some(question),
                    None => queue.recv().await,
                }
            } => question,
        };
        let Some(Question { tab, query, reply }) = question else {
            // The session is gone without retiring this: nobody is left to answer.
            return;
        };
        // Whoever asked has given up while it waited (a cancelled call).
        if reply.is_closed() {
            continue;
        }
        if let Some(known) = kept.as_ref().filter(|_| !moves || query == Query::Movable) {
            let _ = reply.send(Ok(known.clone()));
            continue;
        }
        let mut asking = vec![reply];
        let began = Instant::now();
        let work = work_on(
            &query,
            answer(&spawner, &setup, &mut line, &mut deaths, query.clone()),
            !moves,
            &mut asking,
            &mut queue,
            &mut waiting,
        );
        let result = tokio::select! {
            biased;
            why = &mut retired => {
                if let Ok(why) = &why {
                    tell(asking, &Err(why.clone()));
                }
                break why;
            }
            result = work => result,
        };
        if result.is_none() || setup.work == Work::Mounting {
            // Nothing interrupts the kernel, and the next question must not wait for this one:
            // it gets a new child.
            if let Some(mut line) = line.take() {
                let _ = line.child.kill().await;
            }
        }
        let Some(result) = result else {
            tracing::info!(
                generation = setup.generation,
                work = ?setup.work,
                "query given up by whoever asked"
            );
            continue;
        };
        if !moves || result.is_err() {
            tracing::info!(generation = setup.generation, work = ?setup.work, ok = result.is_ok(),
                error = ?result.as_ref().err(), "query");
        }
        let result = result.map(|(mut answer, missing)| {
            // The child does not know which build it answers for.
            if let Answer::Lookup(found) = &mut answer {
                found.pick.generation = setup.generation;
            }
            Answered {
                generation: setup.generation,
                answer,
                missing,
            }
        });
        if moves {
            let took = began.elapsed();
            let answer = result.as_ref().map(|a| &a.answer);
            if let Ok(Answer::Movable(movable)) = answer {
                drags.ready(movable, took);
            }
            drags.heard(tab, &query, answer, took);
        }
        if setup.work == Work::Mounting || query == Query::Movable {
            kept = result.as_ref().ok().cloned();
        }
        tell(asking, &result);
        // Without a row nothing moves, and nothing further is asked than what is kept.
        let still = |a: &Answered| match &a.answer {
            Answer::Movable(m) => m.machines.iter().all(|m| m.rows.is_empty()),
            _ => false,
        };
        if kept.as_ref().is_some_and(still) {
            if let Some(mut line) = line.take() {
                let _ = line.child.kill().await;
            }
        }
    };
    drags.end_all();
    if let Some(mut line) = line {
        let _ = line.child.kill().await;
    }
    queue.close();
    if let Ok(why) = why {
        while let Ok(question) = queue.try_recv() {
            waiting.push_back(question);
        }
        tell(waiting.into_iter().map(|q| q.reply), &Err(why));
    }
}

fn tell<T: Clone>(asking: impl IntoIterator<Item = oneshot::Sender<T>>, result: &T) {
    for reply in asking.into_iter().filter(|r| !r.is_closed()) {
        let _ = reply.send(result.clone());
    }
}

/// Wait for `answer` as long as anybody does, `None` when nobody is left; if it cannot be given up
/// to its end. Who asks the same meanwhile joins `asking`.
async fn work_on<T>(
    query: &Query,
    answer: impl Future<Output = T>,
    given_up: bool,
    asking: &mut Vec<Asker>,
    queue: &mut mpsc::UnboundedReceiver<Question>,
    waiting: &mut VecDeque<Question>,
) -> Option<T> {
    let mut answer = std::pin::pin!(answer);
    loop {
        let another = tokio::select! {
            biased;
            // First: who gave up and asks again wants it done anew.
            () = async {
                for reply in asking.iter_mut() {
                    reply.closed().await;
                }
            }, if given_up => return None,
            Some(another) = queue.recv() => another,
            result = &mut answer => return Some(result),
        };
        match another.query == *query {
            true => asking.push(another.reply),
            false => waiting.push_back(another),
        }
        // A page may ask and cancel again and again meanwhile.
        asking.retain(|reply| !reply.is_closed());
        waiting.retain(|q| !q.reply.is_closed());
    }
}

/// The running child and its two pipes.
struct Line {
    child: Child,
    to: ChildStdin,
    from: BufReader<ChildStdout>,
    asked: u64,
}

async fn answer(
    spawner: &Spawner,
    setup: &Setup,
    slot: &mut Option<Line>,
    deaths: &mut u32,
    query: Query,
) -> Result<(Answer, Vec<Missing>), QueryError> {
    // One that died while idle is not this question's fault: replace it first.
    if let Some(status) = slot.as_mut().and_then(|line| line.child.ended()) {
        tracing::warn!(
            generation = setup.generation,
            status = child::describe(status),
            "the idle query process died"
        );
        *slot = None;
        *deaths += 1;
    }
    let moves = setup.work == Work::Motion;
    if moves && *deaths > RESTARTS {
        let said = last_words(setup);
        return Err(QueryError::Kernel {
            why: format!(
                "{} died {deaths} times and is not started again; it said: {said}",
                setup.work.child()
            ),
        });
    }
    let begins = slot.is_none();
    let line = match slot {
        Some(line) => line,
        None => slot.insert(
            start(spawner, setup)
                .await
                .map_err(|e| QueryError::Kernel {
                    why: format!("{} could not be started: {e}", setup.work.child()),
                })?,
        ),
    };
    let limit = setup.limit(&query);
    let exchanged = async {
        // It compiles the design first, and that is no part of a step.
        if moves && begins && query != Query::Movable {
            let compiled = exchange(line, Query::Movable);
            match tokio::time::timeout(setup.timeout, compiled).await {
                Ok(Ok(Ok(_))) => {}
                Ok(refused_or_dead) => return Ok(refused_or_dead),
                Err(_) => return Err(setup.timeout),
            }
        }
        let answered = tokio::time::timeout(limit, exchange(line, query)).await;
        answered.map_err(|_| limit)
    };
    let why = match exchanged.await {
        Ok(Ok(result)) => return result,
        Ok(Err(e)) => {
            *deaths += 1;
            let status = line.child.kill().await;
            let status = status.map_or_else(|e| e.to_string(), child::describe);
            let said = last_words(setup);
            QueryError::Kernel {
                why: format!(
                    "{} died ({e}; {status}); it said: {said}",
                    setup.work.child()
                ),
            }
        }
        Err(limit) => {
            let _ = line.child.kill().await;
            setup.work.too_long(limit)
        }
    };
    *slot = None;
    Err(why)
}

async fn start(spawner: &Spawner, setup: &Setup) -> io::Result<Line> {
    let mut command = child::datum(&setup.exe, setup.work.command());
    command
        .arg(setup.dir.out())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(std::fs::File::create(setup.work.log(&setup.dir))?);
    let mut child = spawner.spawn(command).await?;
    let (to, from) = child
        .take_pipes()
        .ok_or_else(|| io::Error::other("it has no pipes"))?;
    Ok(Line {
        child,
        to,
        from: BufReader::new(from),
        asked: 0,
    })
}

/// One question, one answer, with what it is without. `Err`: the child is no longer usable.
async fn exchange(
    line: &mut Line,
    query: Query,
) -> io::Result<Result<(Answer, Vec<Missing>), QueryError>> {
    line.asked += 1;
    let ask = Ask {
        request: line.asked,
        query,
    };
    let mut text = serde_json::to_vec(&ask)?;
    text.push(b'\n');
    line.to.write_all(&text).await?;
    line.to.flush().await?;
    let mut text = Vec::new();
    if line.from.read_until(b'\n', &mut text).await? == 0 {
        return Err(io::Error::other("it answered nothing"));
    }
    let reply: Reply = serde_json::from_slice(&text)?;
    if reply.request != ask.request {
        return Err(io::Error::other("it answered another question"));
    }
    Ok(reply.result.map(|answer| (answer, reply.missing)))
}

/// What a child that is gone said last, but for its remarks.
fn last_words(setup: &Setup) -> String {
    let said = child::stderr_tail(&setup.work.log(&setup.dir));
    let last = said.lines().rev().find(|l| !l.starts_with(REMARK));
    last.unwrap_or("nothing").to_string()
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;

    use super::*;

    /// A page can ask and cancel again and again while somebody else waits for a long answer.
    #[tokio::test]
    async fn who_gave_up_is_not_kept_until_the_answer() {
        let (stays, _somebody_else) = oneshot::channel();
        let mut asking = vec![stays];
        let mut waiting = VecDeque::new();
        let (questions, mut queue) = mpsc::unbounded_channel();
        for _ in 0..10 {
            for query in [Query::Mounting, Query::Lookup { point: [0.0; 3] }] {
                let (reply, _) = oneshot::channel();
                let question = Question {
                    tab: None,
                    query,
                    reply,
                };
                questions.send(question).ok().unwrap();
            }
        }
        // (What was asked comes before the answer.)
        let found = std::future::ready(());
        let mounting = Query::Mounting;
        let work = work_on(
            &mounting,
            found,
            true,
            &mut asking,
            &mut queue,
            &mut waiting,
        );
        assert!(work.await.is_some());
        assert_eq!((asking.len(), waiting.len()), (1, 0));
    }

    /// The answer about a large assembly has megabytes.
    #[test]
    fn who_gave_up_costs_no_copy_of_the_answer() {
        struct Large<'a>(&'a Cell<u32>);
        impl Clone for Large<'_> {
            fn clone(&self) -> Self {
                self.0.set(self.0.get() + 1);
                Large(self.0)
            }
        }
        let copies = Cell::new(0);
        let (stays, mut somebody) = oneshot::channel();
        let (gone, _) = oneshot::channel();
        tell([gone, stays], &Large(&copies));
        assert!(somebody.try_recv().is_ok());
        assert_eq!(copies.get(), 1);
    }
}
