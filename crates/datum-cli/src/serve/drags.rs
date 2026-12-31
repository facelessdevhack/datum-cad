//! What the server's log says of parts that are moved by hand: a line when it can begin, and one
//! for every drag, which has to answer weeks later why a part stopped where it did. None for a
//! single step.

use std::collections::BTreeMap;
use std::time::Duration;

use datum_view_proto::{Answer, Movable, Query, QueryError, Settled, Stand, StandEnd};

/// The steps of a drag whose times are kept: the last ones.
const TIMES: usize = 1000;
/// Drags that are open at once. One that was given up never ends, nor does any of a tab that is gone.
const OPEN: usize = 16;

/// The tab, and the number the drag has in it.
type Key = (Option<u64>, u64);

/// The drags of one build. A tab can have several at once: one in the hand, others that are still on
/// their way.
pub(super) struct Drags {
    generation: u64,
    open: BTreeMap<Key, Drag>,
    /// How many questions there were.
    heard: u64,
}

struct Drag {
    what: String,
    /// The last question of it.
    heard: u64,
    steps: usize,
    /// Of the last [`TIMES`] steps, in no order.
    times: Vec<Duration>,
    slowest: Duration,
    /// What stopped it last.
    stopped: String,
    failed: Option<String>,
}

impl Drags {
    pub fn new(generation: u64) -> Self {
        Drags {
            generation,
            open: BTreeMap::new(),
            heard: 0,
        }
    }

    pub fn ready(&self, movable: &Movable, took: Duration) {
        let rows = || movable.machines.iter().flat_map(|m| &m.rows);
        let drawn: Vec<_> = rows().filter(|r| r.drawn).map(|r| &r.of).collect();
        tracing::info!(
            generation = self.generation,
            ms = took.as_millis(),
            joints = movable.machines.iter().map(|m| m.joints.len()).sum::<usize>(),
            rows = rows().count(),
            range_as_drawn = ?drawn,
            "parts can be moved"
        );
    }

    /// `result`: the answer to `query`, which came after `took`.
    pub fn heard(
        &mut self,
        tab: Option<u64>,
        query: &Query,
        result: Result<&Answer, &QueryError>,
        took: Duration,
    ) {
        let (number, what) = match query {
            Query::Pull(pull) | Query::OtherWay(pull) => (pull.drag, format!("node {}", pull.node)),
            Query::Move(to) => (to.drag, format!("row {} of node {}", to.row, to.assembly)),
            Query::Settle(settle) => (settle.drag, format!("node {}", settle.assembly)),
            _ => return,
        };
        let key = (tab, number);
        if self.open.len() >= OPEN && !self.open.contains_key(&key) {
            // No tab says that it has given one up.
            let oldest = self.open.iter().min_by_key(|(_, drag)| drag.heard);
            if let Some(oldest) = oldest.map(|(key, _)| *key) {
                self.end(oldest, "given up");
            }
        }
        self.heard += 1;
        let drag = self.open.entry(key).or_insert_with(|| Drag {
            what,
            heard: 0,
            steps: 0,
            times: Vec::new(),
            slowest: Duration::ZERO,
            stopped: String::new(),
            failed: None,
        });
        drag.heard = self.heard;
        if !matches!(query, Query::Settle(_)) {
            drag.step(took);
        }
        match result {
            Ok(Answer::Stand(stand)) => drag.stood(stand),
            Ok(Answer::OtherWay { way }) => way.iter().for_each(|stand| drag.stood(stand)),
            Err(why) => drag.failed = Some(why.to_string()),
            _ => {}
        }
        if let (Query::Settle(_), Ok(Answer::Settled(settled))) = (query, result) {
            let ms = took.as_millis();
            let generation = self.generation;
            match settled {
                Settled::Unchanged => {}
                Settled::Numbers {
                    pins,
                    joints,
                    other_side,
                    ..
                } => tracing::info!(
                    generation,
                    ?tab,
                    drag = number,
                    ms,
                    ?pins,
                    ?joints,
                    other_side,
                    "numbers of the pose"
                ),
                Settled::Refused { diagnostics } => {
                    let why: Vec<_> = diagnostics.iter().map(|d| &d.message).collect();
                    tracing::info!(generation, ?tab, drag = number, ms, ?why, "no numbers");
                }
            }
            self.end(key, "let go");
        }
    }

    fn end(&mut self, key: Key, how: &str) {
        let Some(mut drag) = self.open.remove(&key) else {
            return;
        };
        drag.times.sort_unstable();
        let i = (drag.times.len() as f64 * 0.95).ceil() as usize;
        let p95 = (drag.times.get(i.saturating_sub(1))).map_or(0, |took| took.as_millis());
        tracing::info!(
            generation = self.generation,
            tab = ?key.0,
            drag = key.1,
            what = drag.what,
            steps = drag.steps,
            p95_ms = p95,
            slowest_ms = drag.slowest.as_millis(),
            stopped = drag.stopped,
            failed = drag.failed,
            how,
            "drag"
        );
    }

    pub fn end_all(&mut self) {
        for key in self.open.keys().copied().collect::<Vec<_>>() {
            self.end(key, "given up");
        }
    }
}

impl Drag {
    fn step(&mut self, took: Duration) {
        match self.times.get_mut(self.steps % TIMES) {
            Some(old) => *old = took,
            None => self.times.push(took),
        }
        self.steps += 1;
        self.slowest = self.slowest.max(took);
    }

    fn stood(&mut self, stand: &Stand) {
        self.stopped = match &stand.end {
            StandEnd::Stopped { by } if by.is_empty() => format!("out of reach by {}", stand.left),
            StandEnd::Stopped { by } => {
                let one = by.iter().map(|limit| {
                    let line = limit.source.as_ref();
                    let line = line.map(|s| format!(" ({}:{})", s.file, s.line));
                    let line = line.unwrap_or_default();
                    format!("{} at {} {}{line}", limit.name, limit.value, limit.unit)
                });
                one.collect::<Vec<_>>().join(", ")
            }
            StandEnd::Reached | StandEnd::Underway => String::new(),
        };
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::io::Write;
    use std::sync::Once;

    use datum_view_proto::{Limit, MoveRow, Settle, SourceRef};

    use super::*;

    thread_local! {
        /// What this thread has logged since it called [`logged`].
        static LOG: RefCell<Option<Vec<u8>>> = const { RefCell::new(None) };
    }

    struct Log;

    impl Write for Log {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            LOG.with_borrow_mut(|log| {
                if let Some(log) = log {
                    log.extend_from_slice(bytes);
                }
            });
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    /// The lines `run` logs on this thread.
    ///
    /// The subscriber is the one of the whole test program, not one for this thread: `tracing`
    /// asks once for each line of code whether anybody wants it and keeps the answer. While there
    /// is a single subscriber of one thread, it asks the thread that comes there first, and a
    /// test beside this one has none: then the line is off here too (#401).
    fn logged(run: impl FnOnce()) -> String {
        static SUBSCRIBER: Once = Once::new();
        SUBSCRIBER.call_once(|| {
            tracing_subscriber::fmt()
                .with_ansi(false)
                .with_writer(|| Log)
                .init();
            // For a line that was asked for while the subscriber was being set.
            tracing::callsite::rebuild_interest_cache();
        });
        LOG.set(Some(Vec::new()));
        run();
        String::from_utf8(LOG.take().unwrap_or_default()).unwrap()
    }

    fn step(drag: u64) -> Query {
        Query::Move(MoveRow {
            drag,
            assembly: 4,
            row: 0,
            value: 20.0,
            from: Vec::new(),
        })
    }

    fn stopped() -> Answer {
        Answer::Stand(Stand {
            at: Vec::new(),
            moved: Vec::new(),
            squeezed: Vec::new(),
            pale: Vec::new(),
            turns: Vec::new(),
            values: Vec::new(),
            left: 10.0,
            end: StandEnd::Stopped {
                by: vec![Limit {
                    row: Some(0),
                    name: "hub".into(),
                    value: 9.0,
                    unit: "mm".into(),
                    source: Some(SourceRef {
                        file: "m.datum".into(),
                        line: 7,
                        ..SourceRef::default()
                    }),
                }],
            },
        })
    }

    // Value: protects=drags that never end and tabs that never come back cost a bounded amount of
    // memory; fails_when=a time is kept for every step, or a drag for every tab there ever was.
    #[test]
    fn drags_without_an_end_are_bounded() {
        let mut drags = Drags::new(3);
        let gone = QueryError::NoScene;
        for tab in 0..100 {
            drags.heard(Some(tab), &step(1), Err(&gone), Duration::ZERO);
        }
        for _ in 0..5 * TIMES {
            drags.heard(Some(99), &step(1), Err(&gone), Duration::from_millis(1));
        }
        assert_eq!(drags.open.len(), OPEN);
        let last = &drags.open[&(Some(99), 1)];
        assert_eq!((last.steps, last.times.len()), (5 * TIMES + 1, TIMES));
    }

    // Value: protects=every drag leaves a line that says how many steps it took, what stopped it,
    // how it ended and which numbers came of it; fails_when=one of them is missing from the log,
    // or each step writes a line.
    #[test]
    fn the_log_has_one_line_for_a_drag_and_one_for_its_numbers() {
        let log = logged(|| {
            let mut drags = Drags::new(3);
            let took = Duration::from_millis(2);
            drags.heard(Some(1), &step(1), Ok(&stopped()), took);
            drags.heard(Some(1), &step(1), Ok(&stopped()), took);
            let settle = Query::Settle(Settle {
                drag: 1,
                assembly: 4,
                from: Vec::new(),
                at: Vec::new(),
                typed: Vec::new(),
            });
            let numbers = Answer::Settled(Settled::Refused {
                diagnostics: Vec::new(),
            });
            drags.heard(Some(1), &settle, Ok(&numbers), took);
            // The next one is never let go.
            let gone = QueryError::NoScene;
            drags.heard(Some(1), &step(2), Err(&gone), took);
            drags.end_all();
        });
        let lines: Vec<&str> = log.lines().collect();
        assert_eq!(lines.len(), 3, "{log}");
        assert!(lines[0].contains("no numbers"), "{log}");
        for part in [
            "drag=1",
            "steps=2",
            "stopped=\"hub at 9 mm (m.datum:7)\"",
            "how=\"let go\"",
        ] {
            assert!(lines[1].contains(part), "{part}: {log}");
        }
        for part in ["drag=2", "how=\"given up\"", "failed="] {
            assert!(lines[2].contains(part), "{part}: {log}");
        }
    }
    // Value: protects=two machines that one tab moves at the same time leave a line each, with all
    // their steps, also beside drags that nobody lets go; fails_when=a question of the other one
    // counts as the end of a drag.
    #[test]
    fn two_drags_of_one_tab_at_once_have_a_line_each() {
        let log = logged(|| {
            let mut drags = Drags::new(3);
            let mut heard = |query: &Query, answer: &Answer| {
                drags.heard(Some(1), query, Ok(answer), Duration::from_millis(2));
            };
            for abandoned in 3..23 {
                heard(&step(1), &stopped());
                heard(&step(abandoned), &stopped());
                heard(&step(2), &stopped());
            }
            for drag in [1, 2] {
                let settle = Query::Settle(Settle {
                    drag,
                    assembly: 4,
                    from: Vec::new(),
                    at: Vec::new(),
                    typed: Vec::new(),
                });
                heard(&settle, &Answer::Settled(Settled::Unchanged));
            }
        });
        for drag in ["drag=1 ", "drag=2 "] {
            let lines: Vec<&str> = log.lines().filter(|l| l.contains(drag)).collect();
            assert_eq!(lines.len(), 1, "{log}");
            assert!(lines[0].contains("steps=20 "), "{log}");
            assert!(lines[0].contains("how=\"let go\""), "{log}");
        }
    }
}
