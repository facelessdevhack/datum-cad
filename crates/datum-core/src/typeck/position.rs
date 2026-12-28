//! The words that say where a part is: `point_distance(a, b, at...)`, `frame_angle(a, b, at...)`
//! and `backtrack(from, to, point)`.

use super::*;

/// The result of a word, `None` for any other name.
pub(super) fn word(name: &str) -> Option<Type> {
    match name {
        "point_distance" | "backtrack" => Some(Type::length()),
        "frame_angle" => Some(Type::angle()),
        _ => None,
    }
}

/// Behind "unknown function": the word that is meant.
pub(super) fn meant(name: &str) -> Option<&'static str> {
    Some(match name {
        "distance" | "offset" => {
            ": between two places of a machine it is `point_distance(a, b)`, between the surfaces \
             of two parts `clearance(a, b)`"
        }
        "angle" | "rotation" | "turn" => {
            ": between two places of a machine it is `frame_angle(a, b)`"
        }
        "monotonic" => ": that a place never goes back is `backtrack(from, to, point) <= 0mm`",
        _ => return None,
    })
}

impl Checker {
    pub(super) fn check_position_word(
        &mut self,
        name: &str,
        ty: Type,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let places = if name == "backtrack" { 3 } else { 2 };
        if args.iter().any(Arg::is_named) {
            self.error(format!("`{name}` does not take named arguments"), span);
        }
        if args.len() < places || (places == 3 && args.len() > 3) {
            let wants = match places {
                3 => "3 places `(from, to, point)`",
                _ => "2 places and any number of drive positions `(side, side, value)`",
            };
            let found = args.len();
            self.error(
                format!("`{name}` takes {wants}, found {found} arguments"),
                span,
            );
        }
        for (i, a) in args.iter().enumerate() {
            let (found, at) = (self.infer_expr(&a.value, scope), a.value.span());
            let (k, shown) = (i + 1, found.display());
            if i < places {
                if !found.assignable_to(&Type::Face) {
                    let mut message =
                        format!("argument {k} of `{name}` expects `Face`, found `{shown}`");
                    if found == Type::Solid {
                        message.push_str(
                            ": give it a place, `provide(part.centre, Seat { d: 1mm }, marker)`",
                        );
                    }
                    self.error(message, at);
                }
                continue;
            }
            let fits = match &found {
                Type::Error => true,
                Type::Tuple(of) => match of.as_slice() {
                    [a, b, v] => {
                        // (A `rail_along` is given its track as a solid.)
                        (a.assignable_to(&Type::Face) || a.assignable_to(&Type::Solid))
                            && b.assignable_to(&Type::Face)
                            && (v.assignable_to(&Type::length()) || v.assignable_to(&Type::angle()))
                    }
                    _ => false,
                },
                _ => false,
            };
            if !fits {
                self.error(
                    format!(
                        "argument {k} of `{name}` expects a drive position `(side, side, value)`: \
                         the two faces of the joint that is driven, in the order of its own line, \
                         and where it stands (a Length, of a pivot an Angle); found `{shown}`"
                    ),
                    at,
                );
            }
        }
        ty
    }
}
