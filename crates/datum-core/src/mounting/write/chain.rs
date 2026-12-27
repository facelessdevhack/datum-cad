//! The lines of the rides' chains.

use super::super::motions::ChainMoves;
use super::super::moves::{Come, Item, Place, Step};
use super::super::{and_list, direction_words, fmt};
use super::{Line, LineKind, Writer};
use crate::ride_assembly::ChainInto;

impl Writer<'_> {
    /// The rides' chains: each snapped together on its own, taken into its track as it was
    /// proven to go, and closed.
    pub(super) fn chain_lines(&mut self) {
        if self.links.is_empty() {
            return;
        }
        let setups = crate::ride::setups(self.design, self.graph);
        for way in &self.order.chain_ways {
            let Some(Ok(setup)) = setups.get(way.ride) else {
                continue;
            };
            let of_chain = |l: &&Vec<usize>| l.first().is_some_and(|l| setup.links.contains(l));
            let members = self.links.iter().filter(of_chain).flatten().copied();
            let mut members: Vec<(usize, usize)> =
                members.filter_map(|m| Some((self.place(m)?, m))).collect();
            members.sort_unstable();
            let Some(&(last, _)) = members.last() else {
                continue;
            };
            let with_its_link = members.iter().filter(|(_, m)| !self.put_on_a_link(*m));
            let with_its_link: Vec<usize> = with_its_link.map(|&(_, m)| m).collect();
            // (A link is there before what it carries.)
            let brings = |of: &dyn Fn(usize) -> bool| -> Vec<Come> {
                let come = with_its_link
                    .iter()
                    .filter(|&&m| self.link(m).is_some_and(of));
                let come = come.map(|&m| {
                    let onto = self.link(m).filter(|&l| l != m);
                    Come::onto(Item::Member(m), onto.or(Some(setup.track_member)))
                });
                let mut come: Vec<Come> = come.collect();
                come.sort_by_key(|c| c.onto != Some(Item::Member(setup.track_member)));
                come
            };
            // The links that get what they carry first.
            let mut taken = Vec::new();
            for &link in &way.loaded {
                let Some(at) = self.place(link) else { continue };
                let text = format!(
                    "Take `{}` on its own: it goes into the chain with what is put on it before.",
                    self.name(link)
                );
                taken.push(Line {
                    at,
                    kind: LineKind::Part,
                    step: Step {
                        place: Place::Bench,
                        brings: brings(&|l| l == link),
                        ..Step::said(text)
                    },
                });
            }
            let links = brings(&|l| !way.loaded.contains(&l));
            // The chain is together before what goes on then.
            let before = members.iter().filter(|&&(_, m)| {
                let has_its_step = self.put_on_a_link(m) || self.group(m).is_some();
                !(has_its_step && self.loaded_later(m))
            });
            let snapped = before.map(|&(at, _)| at).max().unwrap_or(last);
            let ends = [setup.links.last(), setup.links.first()];
            let ends: Vec<usize> = ends.into_iter().flatten().copied().collect();
            let end_names: Vec<String> = ends
                .iter()
                .map(|&m| format!("`{}`", self.name(m)))
                .collect();
            let locks = !self.design.joints.is_empty()
                && setup.joints.iter().any(|j| {
                    let spec = self.design.joints.get(j.joint);
                    spec.is_some_and(|s| s.lock().is_some())
                });
            let mut text = format!(
                "Snap the {} links of the chain together one after the other, in a straight line \
                 beside the machine, from `{}` to `{}`.",
                setup.links.len(),
                self.name(ends.last().copied().unwrap_or_default()),
                self.name(ends.first().copied().unwrap_or_default()),
            );
            if locks {
                text.push_str(
                    " Slide each joint's lock collar into its lock before the next link.",
                );
            }
            text.push_str(" Leave the last joint open.");
            self.lines.extend(taken);
            self.lines.push(Line {
                at: snapped,
                kind: LineKind::Snapped,
                step: Step {
                    place: Place::Bench,
                    brings: links,
                    ..Step::said(text)
                },
            });
            let how = match &way.into {
                ChainInto::Lowered(links) => {
                    let mut ways: Vec<String> = links
                        .iter()
                        .map(|l| direction_words(l.out.map(|x| -x)))
                        .collect();
                    ways.dedup();
                    match ways.as_slice() {
                        [one] => format!("Lay the open chain into its track, moving {one}."),
                        _ => "Lay the open chain into its track, every link straight in from \
                              where the track is open."
                            .to_string(),
                    }
                }
                ChainInto::Threaded { entry, travel, .. } => format!(
                    "Put the open chain into its track at s = {} mm, link after link, and pull it \
                     on along the track until its head is back there. Hold the tensioner at {} mm.",
                    fmt(*entry),
                    fmt(*travel)
                ),
            };
            let ChainMoves { into, on } = self.motions.chain(way);
            self.lines.push(Line {
                at: last,
                kind: LineKind::Chain,
                step: Step {
                    stages: into,
                    ..Step::said(how)
                },
            });
            let mut text = format!(
                "Snap {} together with the tensioner slack: that closes the chain.",
                and_list(&end_names)
            );
            if locks {
                text.push_str(" Slide the last lock collar into its lock.");
            }
            let items = ends.iter().map(|&m| Item::Member(m)).collect();
            self.lines.push(Line {
                at: last,
                kind: LineKind::Closing,
                step: Step::about(text, items),
            });
            if let Some((far, stages)) = on {
                let text = format!(
                    "Release the tensioner and pull the closed chain {} mm on along its track.",
                    fmt(far)
                );
                self.lines.push(Line {
                    at: last,
                    kind: LineKind::Running,
                    step: Step {
                        stages,
                        ..Step::said(text)
                    },
                });
            }
        }
    }
}
