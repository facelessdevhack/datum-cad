//! That no way in was found for something, and nothing shows that there is none: what that is, how far it comes and what
//! it meets there, what was tried, and whether a limit of work ended that.
//!
//! The searches take a machine apart, so everything here is told as a way out: a part goes in the other way round.

use super::aside::nearest;
use super::dismantle::called;
use super::{
    sample_count, sweep_pair, InsertionOrder, LocatedGeom, OrderOutcome, Shares, StuckHardware,
    WORLD,
};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph};
use crate::assembly_collision::{member_box, CoaxialPairs};
use crate::diag::{Diagnostic, Severity};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::Design;
use crate::mounting::{and_list, direction_words, fmt};

/// So many of the parts that have no way are measured and told of.
pub(super) const SAID: usize = 3;

/// A part that comes this far (mm) out of its place moves; anything less is play.
const LEAST_MM: f64 = 0.1;

/// See the head of the file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NoWay {
    /// What no way was found for: the first [`SAID`].
    pub stuck: Vec<Stuck>,
    /// So many more.
    pub more: usize,
    /// Where ways were looked for, in words.
    pub tried: String,
    /// Whether a search ended at its limit of work, so that not even all of that was looked at.
    pub limited: bool,
    /// What else there is to say.
    pub notes: Vec<String>,
}

/// Something that no way was found for.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stuck {
    /// In words.
    pub part: String,
    /// How far (mm) it comes out of its place on the straight way that leads farthest, and along which unit direction.
    pub farthest: Option<(f64, [f64; 3])>,
    /// What it meets there, in words.
    pub in_the_way: Vec<String>,
}

impl Stuck {
    /// How far `it` comes, when that is known.
    fn said(&self, it: &str) -> Option<String> {
        let by = and_list(&self.in_the_way);
        let is = match self.in_the_way.len() {
            0 => return None,
            1 => "is",
            _ => "are",
        };
        Some(match self.farthest {
            Some((mm, axis)) if mm >= LEAST_MM => format!(
                "taken out of its place, {it} comes {} mm {}, and there {by} {is} in its way",
                fmt((mm * 10.0).floor() / 10.0),
                direction_words(axis)
            ),
            _ => format!("{it} does not come out of its place: {by} {is} in its way"),
        })
    }
}

impl NoWay {
    /// The parts `stuck` in the state `present` of a search that takes the machine apart.
    pub(super) fn of(
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        stuck: &[usize],
        present: &[bool],
        tried: &str,
    ) -> NoWay {
        let names = member_display_names(geom.design, geom.graph);
        let word = |x: usize| called(geom, &names, x).1;
        let told = stuck.iter().take(SAID).map(|&m| {
            let (farthest, by) = geom.farthest(backend, m, present);
            Stuck {
                part: word(m),
                farthest,
                in_the_way: by.into_iter().map(word).collect(),
            }
        });
        NoWay {
            stuck: told.collect(),
            more: stuck.len().saturating_sub(SAID),
            tried: tried.into(),
            ..NoWay::default()
        }
    }

    fn said(&self) -> String {
        let mut parts: Vec<String> = self.stuck.iter().map(|s| s.part.clone()).collect();
        if self.more > 0 {
            parts.push(format!("{} more", self.more));
        }
        let who = match parts.is_empty() {
            true => "the parts of the machine".to_string(),
            false => and_list(&parts),
        };
        let mut said = format!("no way found for {who}");
        if parts.len() == 1 {
            let how = self.stuck.iter().find_map(|s| s.said("it"));
            said.extend(how.map(|how| format!(": {how}")));
        }
        let mut add = |more: &str| {
            said.push_str("; ");
            said.push_str(more);
        };
        if parts.len() > 1 {
            let each = self.stuck.iter().filter_map(|s| s.said(&s.part));
            each.for_each(|s| add(&s));
        }
        if !self.tried.is_empty() {
            add(&match self.limited {
                true => format!(
                    "tried: {}, and that ended at its limit of work, so there are ways it has not looked at",
                    self.tried
                ),
                false => format!("tried: {}", self.tried),
            });
        }
        self.notes.iter().for_each(|note| add(note));
        said
    }
}

impl InsertionOrder {
    /// Whether a search found no way for something: there is a proof that there is none, or there is no proof.
    pub(super) fn is_stuck(&self) -> bool {
        self.has_no_order() || self.no_way.is_some()
    }

    /// More to say of an order that was not found.
    pub(super) fn note(&mut self, note: String) {
        self.detail.push_str(&format!("; {note}"));
        self.no_way
            .iter_mut()
            .for_each(|n| n.notes.push(note.clone()));
    }

    /// The same where it is proven that there is no order.
    pub(super) fn proven(self, proof: super::Proof) -> InsertionOrder {
        // (What is only not shown of a spring is no reason beside a proof.)
        let errors = |d: &Diagnostic| d.severity == Severity::Error;
        let chain_diagnostics = match self.chain_diagnostics.iter().any(errors) {
            true => self.chain_diagnostics,
            false => Vec::new(),
        };
        let stuck = self.no_way.iter().flat_map(|n| &n.stuck);
        let moves = stuck.filter(|s| s.farthest.is_some_and(|(mm, _)| mm >= LEAST_MM));
        let mut detail = self.detail;
        for how in moves.filter_map(|s| s.said(&s.part)) {
            detail.push_str(&format!("; {how}"));
        }
        InsertionOrder {
            detail: format!("{detail}; proven: {}", proof.said()),
            outcome: OrderOutcome::Blocked(proof),
            chain_diagnostics,
            ..self
        }
    }

    /// The same for a machine that has other poses, in one of which it may still go together.
    pub fn not_in_every_pose(self) -> InsertionOrder {
        if !self.has_no_order() {
            return self;
        }
        let diagnostics = self.chain_diagnostics.into_iter();
        InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            detail: format!(
                "no way found to put the machine together in another pose either, and nothing shows that there \
                 is none; in the pose that is emitted: {}",
                self.detail
            ),
            no_way: Some(self.no_way.unwrap_or_default()),
            chain_diagnostics: diagnostics.map(only_not_found).collect(),
            ..self
        }
    }

    /// The last word on an order that is not there: what no way was found for has its name, and where nothing shows
    /// that there is none, that is told.
    pub(super) fn told(mut self, design: &Design, graph: &AssemblyGraph) -> InsertionOrder {
        let names = member_display_names(design, graph);
        let word = |m: usize| member_in_words(&names, m);
        let mut no_way = self.no_way.take().unwrap_or_default();
        if no_way.stuck.is_empty() {
            no_way.stuck = of_hardware(design, graph, &self.stuck_hardware, word);
            if no_way.stuck.is_empty() {
                let blocked = self.blocked.iter().filter(|&&m| m > 0);
                let part = |&m: &usize| Stuck {
                    part: word(m),
                    ..Stuck::default()
                };
                no_way.stuck = blocked.map(part).collect();
            }
            no_way.more = no_way.stuck.len().saturating_sub(SAID);
            no_way.stuck.truncate(SAID);
        }
        if !self.has_no_order() {
            self.detail = no_way.said();
            let diagnostics = std::mem::take(&mut self.chain_diagnostics).into_iter();
            self.chain_diagnostics = diagnostics.map(only_not_found).collect();
        }
        self.no_way = Some(no_way);
        self
    }
}

fn of_hardware(
    design: &Design,
    graph: &AssemblyGraph,
    stuck: &[StuckHardware],
    word: impl Fn(usize) -> String,
) -> Vec<Stuck> {
    let all = crate::fitted::bodies(design, graph, &[]);
    let named = stuck.iter().filter_map(|s| {
        let own = all.iter().find(|f| f.connector == s.connector)?;
        Some(Stuck {
            part: format!("`{}`", own.name),
            farthest: None,
            in_the_way: s.blocker.into_iter().map(&word).collect(),
        })
    });
    named.collect()
}

/// An error that says that something does not go in, where that was only not found.
fn only_not_found(d: Diagnostic) -> Diagnostic {
    let code = match d.code.as_deref() {
        Some("E0840") => "W0832",
        Some("E0763" | "E0764" | "E0765" | "E0766" | "E0767") => "W0750",
        _ => return d,
    };
    Diagnostic {
        severity: Severity::Warning,
        ..d
    }
    .with_code(code)
}

/// The machine of a search in which every part comes straight down, to tell how far a part gets up again.
pub(super) struct FromAbove {
    pub names: Vec<String>,
    /// The members in their places.
    pub handles: Vec<Option<Handle>>,
    pub coax: CoaxialPairs,
    /// From how far up (mm) they come.
    pub far: f64,
}

impl FromAbove {
    /// The parts `stuck` over those that are `placed`.
    pub(super) fn no_way(
        &self,
        backend: &mut impl GeometryBackend,
        stuck: &[usize],
        placed: &[bool],
    ) -> NoWay {
        let word = |m: usize| member_in_words(&self.names, m);
        let told = stuck.iter().take(SAID).map(|&m| {
            let (mut far, mut by) = (self.far, None);
            for o in (0..placed.len()).filter(|&o| placed[o]) {
                let mut clear = |mm: f64| self.is_clear(backend, (m, o), mm);
                if !clear(far) {
                    far = nearest([0.0, far], clear)[0];
                    by = Some(o);
                }
            }
            Stuck {
                part: word(m),
                farthest: by.map(|_| (far, WORLD[0])),
                in_the_way: by.into_iter().map(word).collect(),
            }
        });
        NoWay {
            stuck: told.collect(),
            more: stuck.len().saturating_sub(SAID),
            tried: super::FROM_ABOVE.into(),
            ..NoWay::default()
        }
    }

    fn is_clear(
        &self,
        backend: &mut impl GeometryBackend,
        (m, o): (usize, usize),
        mm: f64,
    ) -> bool {
        let (Some(moving), Some(still)) = (self.handles[m], self.handles[o]) else {
            return false;
        };
        let boxes = [moving, still].map(|h| member_box(backend, h));
        let shares = Shares::of_parts(self.coax.contains(m, o));
        let grid = (WORLD[0], mm, sample_count(mm));
        let st = sweep_pair(
            backend,
            moving,
            boxes[0].as_ref(),
            grid.0,
            grid.1,
            grid.2,
            still,
            boxes[1].as_ref(),
            shares,
        );
        st == Status::Pass
    }
}
