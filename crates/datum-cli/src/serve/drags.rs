//! What the server's log says of parts that are moved by hand: a line when it can begin, and one
//! for every drag, which has to answer weeks later why a part stopped where it did. None for a
//! single step.

use std::collections::BTreeMap;
use std::time::Duration;

use datum_view_proto::{Answer, Movable, Query, QueryError, Settled, Stand, StandEnd};

/// The drags of one build, one for each tab.
pub(super) struct Drags {
    generation: u64,
    open: BTreeMap<Option<u64>, Drag>,
}

struct Drag {
    number: u64,
    what: String,
    steps: Vec<Duration>,
    /// What stopped it last.
    stopped: String,
    failed: Option<String>,
}

impl Drags {
    pub fn new(generation: u64) -> Self {
        Drags {
            generation,
            open: BTreeMap::new(),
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
        if self
            .open
            .get(&tab)
            .is_some_and(|drag| drag.number != number)
        {
            self.end(tab, "given up");
        }
        let drag = self.open.entry(tab).or_insert_with(|| Drag {
            number,
            what,
            steps: Vec::new(),
            stopped: String::new(),
            failed: None,
        });
        if !matches!(query, Query::Settle(_)) {
            drag.steps.push(took);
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
            self.end(tab, "let go");
        }
    }

    fn end(&mut self, tab: Option<u64>, how: &str) {
        let Some(mut drag) = self.open.remove(&tab) else {
            return;
        };
        drag.steps.sort_unstable();
        let at = |part: f64| {
            let i = (drag.steps.len() as f64 * part).ceil() as usize;
            (drag.steps.get(i.saturating_sub(1))).map_or(0, |took| took.as_millis())
        };
        tracing::info!(
            generation = self.generation,
            ?tab,
            drag = drag.number,
            what = drag.what,
            steps = drag.steps.len(),
            p95_ms = at(0.95),
            slowest_ms = at(1.0),
            stopped = drag.stopped,
            failed = drag.failed,
            how,
            "drag"
        );
    }

    pub fn end_all(&mut self) {
        for tab in self.open.keys().copied().collect::<Vec<_>>() {
            self.end(tab, "given up");
        }
    }
}

impl Drag {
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
    use std::io::Write;
    use std::sync::{Arc, Mutex};

    use datum_view_proto::{Limit, MoveRow, Settle, SourceRef};

    use super::*;

    #[derive(Clone, Default)]
    struct Log(Arc<Mutex<Vec<u8>>>);

    impl Write for Log {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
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

    // Value: protects=every drag leaves a line that says how many steps it took, what stopped it,
    // how it ended and which numbers came of it; fails_when=one of them is missing from the log,
    // or each step writes a line.
    #[test]
    fn the_log_has_one_line_for_a_drag_and_one_for_its_numbers() {
        let log = Log::default();
        let writer = log.clone();
        let subscriber = tracing_subscriber::fmt()
            .with_ansi(false)
            .with_writer(move || writer.clone())
            .finish();
        tracing::subscriber::with_default(subscriber, || {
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
        let log = String::from_utf8(log.0.lock().unwrap().clone()).unwrap();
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
}
