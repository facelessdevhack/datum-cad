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
