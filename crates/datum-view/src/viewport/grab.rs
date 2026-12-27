//! Taking hold of a part that can be moved.
//!
//! The one new thing the left button does: pressed on such a part with no key and then moved
//! further than a click may. Everything else, a click on the part among it, is as it was. A finger
//! never takes hold of a part.

use datum_view_proto::Sight;
use egui::{CursorIcon, Key, Modifiers, PointerButton, Pos2, Rect};

use super::{Look, Viewport};

/// What the user does to a part they have hold of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grab {
    /// The node that was pressed on, one of [`Look::movable`].
    pub node: u32,
    /// Where it is held, as the scene has the part.
    pub point: [f64; 3],
    /// Where the pointer is now.
    pub sight: Sight,
    pub step: GrabStep,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrabStep {
    /// The pointer has moved far enough: this is a drag now.
    Start,
    Held,
    LetGo,
    /// It has moved far enough and is up again, both since the last frame.
    Flick,
    /// Esc: back to where it was taken.
    Back,
}

#[derive(Clone, Copy)]
pub(super) struct Grip {
    node: u32,
    point: [f64; 3],
    /// How long a point of the screen is where the part is held, mm.
    pixel: f64,
    press: Pos2,
    last: Pos2,
    moved: bool,
    /// Given up with Esc; the button is still down.
    over: bool,
}

impl Viewport {
    /// Whether the pointer is busy with a part, so nothing else may react to it.
    pub(super) fn gripping(&self) -> bool {
        self.grip.is_some_and(|g| g.moved)
    }

    /// `busy`: the press is for something else (the arrow of the cut).
    pub(super) fn grab_part(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        rect: Rect,
        look: &Look,
        busy: bool,
    ) -> Option<Grab> {
        let size = [f64::from(rect.width()), f64::from(rect.height())];
        let at = |p: Pos2| [f64::from(p.x - rect.min.x), f64::from(p.y - rect.min.y)];
        let (pos, origin, down, escape) = ui.input(|i| {
            (
                i.pointer.interact_pos(),
                i.pointer.press_origin(),
                i.pointer.primary_down(),
                i.key_pressed(Key::Escape),
            )
        });
        if self.grip.is_none() {
            if busy || look.movable.is_empty() || !down {
                return None;
            }
            // Without any key, and by a mouse: Ctrl, also the right button of a Mac, is a key.
            let pressed = ui.input(|i| {
                let other = i.pointer.secondary_down() || i.pointer.middle_down();
                let finger = i.any_touches()
                    || i.events
                        .iter()
                        .any(|e| matches!(e, egui::Event::Touch { .. }));
                !other
                    && !finger
                    && i.raw.events.iter().any(|e| {
                        matches!(e, egui::Event::PointerButton {
                            button: PointerButton::Primary,
                            pressed: true,
                            modifiers,
                            ..
                        } if *modifiers == Modifiers::NONE)
                    })
            });
            if !pressed || !response.is_pointer_button_down_on() || self.drag.is_some() {
                return None;
            }
            let press = origin?;
            if self.early_at(at(press), size).is_some() {
                return None;
            }
            let hit = self.pick(at(press), size)?;
            if !look.movable.contains(&hit.node) {
                return None;
            }
            let seen = self.standing(hit.node, hit.point);
            self.grip = Some(Grip {
                node: hit.node,
                point: hit.point,
                pixel: self.camera.mm_per_point(seen, size),
                press,
                last: press,
                moved: false,
                over: false,
            });
        }
        let mut grip = self.grip?;
        if grip.over {
            self.grip = down.then_some(grip);
            return None;
        }
        grip.last = pos.unwrap_or(grip.last);
        // What is still a click selects, as it did before parts could be moved.
        let still = ui.ctx().options(|o| o.input_options.max_click_dist);
        let started = !grip.moved && (grip.last - grip.press).length() > still;
        if started {
            grip.moved = true;
            // A camera that glides stops; what was fitted stays fitted.
            let fitted = self.fitted && self.motion.is_none();
            self.stop();
            self.fitted = fitted;
        }
        let step = if !grip.moved {
            None
        } else if escape {
            grip.over = true;
            Some(GrabStep::Back)
        } else if started && down {
            Some(GrabStep::Start)
        } else if started {
            Some(GrabStep::Flick)
        } else if down {
            Some(GrabStep::Held)
        } else {
            Some(GrabStep::LetGo)
        };
        self.grip = down.then_some(grip);
        let ray = self.camera.ray(at(grip.last), size);
        step.map(|step| Grab {
            node: grip.node,
            point: grip.point,
            sight: Sight {
                from: ray.origin,
                direction: ray.dir,
                pixel: grip.pixel,
            },
            step,
        })
    }

    /// The open hand over a part that can be moved, the closed one while it is.
    pub(super) fn hand(&self, ui: &egui::Ui, look: &Look, over: Option<u32>) {
        let may = ui.input(|i| i.modifiers.is_none() && !i.any_touches());
        if self.gripping() && self.grip.is_some_and(|g| !g.over) {
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        } else if may && over.is_some_and(|n| look.movable.contains(&n)) {
            ui.ctx().set_cursor_icon(CursorIcon::Grab);
        }
    }

    /// [`Look::held_note`] beside the pointer that holds the part, over the bars and the cube that
    /// it may be under.
    pub(super) fn paint_note(&self, ui: &egui::Ui, rect: Rect, look: &Look, dark: bool) {
        let grip = self.grip.filter(|g| g.moved && !g.over);
        let Some((grip, note)) = grip.zip(look.held_note.clone()) else {
            return;
        };
        let layer = egui::LayerId::new(egui::Order::Tooltip, egui::Id::unique("held note"));
        let painter = &ui.ctx().layer_painter(layer);
        let text = super::overlay::Label::new(painter, note, dark);
        let size = text.size();
        let free = rect.shrink(4.0);
        let place = Rect::from_min_size(grip.last + egui::vec2(16.0, -16.0 - size.y), size);
        text.paint(painter, super::overlay::within(place, free), None);
    }
}
