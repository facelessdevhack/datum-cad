//! Where a result is wrong: the places that keep the kernel from taking it for a solid.

use std::sync::Arc;

use occt_bnd::{brep_bnd_lib, BndBox, BndBox2d};
use occt_bndbase::geom_bnd_lib2d::add_curve2d_range;
use occt_check::Analyzer;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomCurve, GeomSurface, HSurface};
use occt_gp::{Pnt, Pnt2d};
use occt_int2d::InterCurveCurve;
use occt_topo::brep::tool;
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use super::settle::surface_of;
use super::{wrong, Step, Stop};

/// mm. So far may a border leave a corner from where the one before it ended, or twice as far as the corner is loose.
const JUMP: f64 = 1e-4;
/// mm. Two borders that cross closer to their common corner are one tangle with it.
const TANGLED: f64 = 3e-2;
/// mm between the places told where two borders lie on each other over a longer way, and how many of them at most.
const ALONG: f64 = 5e-3;
const MOST: f64 = 40.0;

#[derive(Clone, Copy, Debug)]
pub(super) struct Spot {
    pub at: Pnt,
    pub why: &'static str,
}

/// A border of a face, the way its wire goes along it.
struct Border {
    edge: Edge,
    c: HCurve2d,
    /// Its ends: parameters and corners.
    t: [f64; 2],
    v: [Vertex; 2],
    /// It has no length in space.
    is_point: bool,
}

/// The places that are wrong on the faces of `s` that the kernel does not take, or that have an edge looser than `loose`
/// (mm). Once there are more than `most` the other faces are not looked at.
pub(super) fn spots(s: &Shape, loose: f64, most: usize) -> Step<Vec<Spot>> {
    let check = Analyzer::new(s, true)?;
    let mut all = Vec::new();
    for f in Explorer::find(s, ShapeEnum::Face) {
        occt_parallel::tick();
        let face = topods::face(&f)?;
        let is_loose = |e: &Shape| topods::edge(e).is_ok_and(|e| tool::tolerance_edge(&e) > loose);
        if check.is_valid(&f)? && !Explorer::find(&f, ShapeEnum::Edge).any(|e| is_loose(&e)) {
            continue;
        }
        all.extend(spots_of(&face, loose)?);
        if all.len() > most {
            break;
        }
    }
    Ok(all)
}

/// The edges and faces of `s` that have no extent for the kernel: it finds no box for them, or none that ends. It takes a
/// solid with such a face for valid all the same, but nothing can be cut with it, and no line be held against it, for both
/// begin with the box of every edge and face.
pub(super) fn without_extent(s: &Shape) -> Step<Vec<Spot>> {
    let mut all = Vec::new();
    for (kind, why) in [
        (ShapeEnum::Edge, "an edge without extent"),
        (ShapeEnum::Face, "a face without extent"),
    ] {
        let mut found = IndexedMapOfShape::new();
        top_exp::map_shapes(s, kind, &mut found);
        for i in 1..=found.extent() {
            occt_parallel::tick();
            let x = found.find_key(i);
            if kind == ShapeEnum::Edge && tool::degenerated(&topods::edge(x)?) {
                continue;
            }
            let mut room = BndBox::new();
            let is_known = brep_bnd_lib::add(x, &mut room, false).is_ok();
            let ends = |(a, b, c, d, e, f)| [a, b, c, d, e, f].iter().all(|x: &f64| x.is_finite());
            if is_known && !room.is_open() && room.get().is_ok_and(ends) {
                continue;
            }
            let Some(corner) = Iterator::next(&mut Explorer::find(x, ShapeEnum::Vertex)) else {
                wrong!("{why}, and without a corner");
            };
            let at = tool::pnt(&topods::vertex(&corner)?);
            all.push(Spot { at, why });
        }
    }
    Ok(all)
}

fn spots_of(face: &Face, loose: f64) -> Step<Vec<Spot>> {
    let on = surface_of(face)?;
    let mut wires = Vec::new();
    for w in Explorer::find(face, ShapeEnum::Wire) {
        wires.push(borders_of(face, &w)?);
    }
    let mut found = Vec::new();
    let all: Vec<&Border> = wires.iter().flatten().collect();
    crossed(&all, &on, &mut found)?;
    for wire in &wires {
        open(wire, &on, &mut found)?;
    }
    for b in &all {
        if tool::tolerance_edge(&b.edge) > loose {
            found.push(Spot {
                at: middle(b, &on)?,
                why: "a loose edge",
            });
        }
    }
    if found.is_empty() {
        // Nothing to be seen: its loosest corner, or else its shortest border.
        let corners = all.iter().flat_map(|b| &b.v);
        let worst =
            corners.max_by(|a, b| tool::tolerance_vertex(a).total_cmp(&tool::tolerance_vertex(b)));
        if let Some(v) = worst.filter(|v| tool::tolerance_vertex(v) > JUMP) {
            found.push(Spot {
                at: tool::pnt(v),
                why: "a loose corner",
            });
        } else if let Some(b) = shortest(&all) {
            found.push(Spot {
                at: middle(b, &on)?,
                why: "a short border",
            });
        }
    }
    Ok(found)
}

fn borders_of(face: &Face, wire: &Shape) -> Step<Vec<Border>> {
    let mut r = Vec::new();
    for e in topods::Iterator::of(wire) {
        let edge = topods::edge(&e)?;
        let (c, a, b, _) = tool::curve_on_surface(&edge, face);
        let Some(c) = c.filter(|_| b > a) else {
            continue;
        };
        let (from, to) = top_exp::vertices(&edge, true);
        if from.is_null() || to.is_null() {
            continue;
        }
        let back = edge.orientation() == Orientation::Reversed;
        r.push(Border {
            c: Arc::new(Curve2d::from(TrimmedCurve2d::with_defaults(c, a, b)?)),
            t: if back { [b, a] } else { [a, b] },
            v: [from, to],
            is_point: tool::degenerated(&edge),
            edge,
        });
    }
    // The edges of a wire that is turned round are, too, but they are still listed the way they were.
    if wire.orientation() == Orientation::Reversed {
        r.reverse();
    }
    Ok(r)
}

fn on_surface(on: &HSurface, b: &Border, t: f64) -> Step<Pnt> {
    let q = b.c.d0(t)?;
    Ok(on.d0(q.x(), q.y())?)
}

fn middle(b: &Border, on: &HSurface) -> Step<Pnt> {
    on_surface(on, b, (b.t[0] + b.t[1]) / 2.0)
}

fn shortest<'a>(all: &[&'a Border]) -> Option<&'a Border> {
    let long = |b: &Border| {
        let (Some(c), from, to) = tool::curve_transformed(&b.edge).ok()? else {
            return None;
        };
        Some(c.d0(from).ok()?.distance(&c.d0(to).ok()?))
    };
    (all.iter().filter(|b| !b.is_point))
        .filter_map(|b| Some((long(b)?, *b)))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|x| x.1)
}

/// Where a border crosses itself, or two of them cross or lie on each other, that is no corner of both. The kernel looks for
/// the same.
fn crossed(all: &[&Border], on: &HSurface, found: &mut Vec<Spot>) -> Step {
    let mut boxes = Vec::with_capacity(all.len());
    for b in all {
        let mut room = BndBox2d::default();
        let c = Geom2dAdaptorCurve::new(&b.c)?;
        let (from, to) = (b.c.first_parameter(), b.c.last_parameter());
        add_curve2d_range(&c, from, to, 1e-7, &mut room)?;
        boxes.push(room);
    }
    let in_space = |q: Pnt2d| on.d0(q.x(), q.y());
    for (i, a) in all.iter().enumerate().filter(|(_, a)| !a.is_point) {
        let own = InterCurveCurve::new_self(&a.c, 1e-10)?;
        for k in 1..=own.nb_points() {
            let at = in_space(own.point(k)?)?;
            let is_end = |v: &Vertex| tool::pnt(v).distance(&at) <= tool::tolerance_vertex(v);
            if !a.v.iter().any(is_end) {
                let why = "a border crosses itself";
                found.push(Spot { at, why });
            }
        }
        for (j, b) in all.iter().enumerate().skip(i + 1) {
            occt_parallel::tick();
            if b.is_point || a.edge.is_same(&b.edge) || boxes[i].is_out(&boxes[j]) {
                continue;
            }
            let cross = InterCurveCurve::new(&a.c, &b.c, 1e-10)?;
            let shared = (a.v.iter())
                .filter(|v| b.v.iter().any(|w| w.is_same(v)))
                .map(|v| (tool::pnt(v), tool::tolerance_vertex(v)));
            for k in 1..=cross.nb_points() {
                let p = in_space(cross.point(k)?)?;
                if shared.clone().any(|(at, far)| at.distance(&p) <= far) {
                    continue;
                }
                found.push(Spot {
                    at: p,
                    why: "two borders cross",
                });
                // All between there and the corner they come from is tangled.
                if let Some((at, _)) = shared.clone().find(|(at, _)| at.distance(&p) < TANGLED) {
                    found.push(Spot {
                        at,
                        why: "two borders cross near their corner",
                    });
                }
            }
            for k in 1..=cross.nb_segments() {
                let (from, to, ..) = cross.segment_parameters(k)?;
                let place = |w: f64| Ok::<_, Stop>(in_space(a.c.d0(from + (to - from) * w)?)?);
                let long = place(0.0)?.distance(&place(1.0)?);
                let loose = shared.clone().map(|(_, far)| far).fold(0.0, f64::max);
                if long <= JUMP.max(2.0 * loose) {
                    continue;
                }
                let steps = (long / ALONG).ceil().min(MOST) as i32;
                for i in 0..=steps {
                    found.push(Spot {
                        at: place(f64::from(i) / f64::from(steps))?,
                        why: "two borders lie on each other",
                    });
                }
            }
        }
    }
    Ok(())
}

/// Where a wire does not go on: on the surface the next border begins somewhere else, though it is the same corner.
fn open(wire: &[Border], on: &HSurface, found: &mut Vec<Spot>) -> Step {
    for (i, b) in wire.iter().enumerate() {
        let next = &wire[(i + 1) % wire.len()];
        let v = tool::pnt(&b.v[1]);
        if b.is_point {
            // At a real pole every place of the border is the same point.
            if b.v[0].is_same(&b.v[1]) && (middle(b, on)?.distance(&v) > 1e-7) {
                found.push(Spot {
                    at: v,
                    why: "a corner is several places of its face",
                });
            }
            continue;
        }
        let (p, q) = (b.c.d0(b.t[1])?, next.c.d0(next.t[0])?);
        let mut gap = 0.0;
        let mut last = on.d0(p.x(), p.y())?;
        for k in 1..=8 {
            let w = f64::from(k) / 8.0;
            let to = on.d0(p.x() + (q.x() - p.x()) * w, p.y() + (q.y() - p.y()) * w)?;
            gap += last.distance(&to);
            last = to;
        }
        let loose = tool::tolerance_vertex(&b.v[1]);
        if !b.v[1].is_same(&next.v[0]) || gap > JUMP.max(2.0 * loose) {
            found.push(Spot {
                at: v,
                why: "a border does not go on",
            });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use occt_geom::geom2d::Line2d;
    use occt_geom::{BSplineCurve, BSplineSurface, Line};
    use occt_gp::{Dir, Dir2d};
    use occt_topo::{Builder, Location};

    use super::super::mend::polyhedron;
    use super::*;
    use crate::swept::faces::tests::swept_cylinder;

    #[test]
    fn a_solid_that_is_right_has_no_spots() {
        assert!(spots(&swept_cylinder(0.0), 5e-3, 10).unwrap().is_empty());
    }

    /// A patch over the unit square, and on it a face with two borders, there and back on the line `x = at`.
    fn there_and_back(at: f64) -> Shape {
        const LONG: f64 = 3e-6;
        let poles = [[0.0, 0.0], [0.0, 1.0], [1.0, 0.0], [1.0, 1.0]];
        let poles = poles.map(|p| Pnt::new(p[0], p[1], 0.0));
        let (knots, mults) = ([0.0, 1.0], [2, 2]);
        let patch = BSplineSurface::new(
            &poles, 2, &knots, &knots, &mults, &mults, 1, 1, false, false,
        );
        let on: HSurface = Arc::new(patch.unwrap().into());
        let face = Builder.make_face(Some(on.clone()), 1e-7);
        let points = [0.5, 0.5 + LONG].map(|y| Pnt::new(at, y, 0.0));
        let corners = points.map(|p| Builder.make_vertex(&p, 1e-7));
        let wire = Builder.make_wire();
        for (from, to, way) in [(0, 1, 1.0), (1, 0, -1.0)] {
            let line = Line::from_pnt_dir(points[from], Dir::new(0.0, way, 0.0).unwrap());
            let start = Pnt2d::new(at, points[from].y());
            let flat = Line2d::from_pnt_dir(start, Dir2d::new(0.0, way).unwrap());
            let edge = Builder.make_edge(Some(Arc::new(line.into())), 1e-7);
            for (v, end) in [(from, Orientation::Forward), (to, Orientation::Reversed)] {
                Builder.add(&edge, &corners[v].oriented(end)).unwrap();
            }
            Builder.range(&edge, 0.0, LONG, false).unwrap();
            let (flat, here) = (Some(Arc::new(flat.into())), Location::default());
            (Builder.update_edge_pcurve(&edge, flat, Some(&on), &here, 1e-7)).unwrap();
            Builder.add(&wire, &edge).unwrap();
        }
        wire.set_closed(true);
        Builder.add(&face, &wire).unwrap();
        face.into()
    }

    #[test]
    fn a_face_on_the_end_of_its_surface_has_no_extent() {
        // The end of the patch is at 0. A hair beyond it none of its poles belongs to the face.
        let face = there_and_back(-1e-14);
        let check = Analyzer::new(&face, true).unwrap();
        assert!(check.is_valid_shape().unwrap());
        let found = without_extent(&face).unwrap();
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].why, "a face without extent");
        assert!(found[0].at.distance(&Pnt::new(0.0, 0.5, 0.0)) < 1e-5);
        assert!(without_extent(&there_and_back(0.5)).unwrap().is_empty());
        assert!(without_extent(&swept_cylinder(0.0)).unwrap().is_empty());
    }

    #[test]
    fn a_wrong_edge_is_found_where_it_is() {
        // Its round edge runs 0.005 mm beside the cylinder.
        let found = spots(&swept_cylinder(5e-3), 5e-3, 10).unwrap();
        assert!(!found.is_empty());
        assert!(
            found
                .iter()
                .all(|s| (s.at.x().hypot(s.at.y()) - 2.0).abs() < 0.01),
            "{found:?}"
        );
    }

    /// A flat face at height 0 with these corners.
    fn flat(corners: &[[f64; 2]]) -> Shape {
        let points: Vec<Pnt> = (corners.iter())
            .map(|p| Pnt::new(p[0], p[1], 0.0))
            .collect();
        polyhedron(&points, &[(0..points.len()).collect()]).unwrap()
    }

    #[test]
    fn a_border_that_comes_back_on_the_one_before_is_found_all_along() {
        // From (3, 2) to (0.5, 2) and back to (0.55, 2).
        let found = spots(
            &flat(&[[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.5, 2.0], [0.55, 2.0]]),
            5e-3,
            10,
        )
        .unwrap();
        for s in &found {
            assert!(
                (s.at.y() - 2.0).abs() < 1e-9 && s.at.x() > 0.5 - 1e-9 && s.at.x() < 0.55 + 1e-9
            );
        }
        assert!(found
            .iter()
            .any(|s| s.why == "two borders lie on each other"));
        let mut x: Vec<f64> = found.iter().map(|s| s.at.x()).collect();
        x.sort_by(f64::total_cmp);
        assert!(x.windows(2).all(|w| w[1] - w[0] < 1e-2), "{x:?}");
        assert!(x[x.len() - 1] - x[0] > 0.049);
    }

    #[test]
    fn a_border_that_crosses_itself_is_found_where_it_does() {
        // One side of a square goes through a loop round (1, 0.1).
        let corners = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        let face = flat(&corners);
        let poles = [[0.0, 0.0], [2.5, 0.4], [-0.5, 0.4], [2.0, 0.0]];
        let poles: Vec<Pnt> = poles.map(|p| Pnt::new(p[0], p[1], 0.0)).to_vec();
        let c = BSplineCurve::new(poles, vec![0.0, 2.0], vec![4, 4], 3, false).unwrap();
        for e in Explorer::find(&face, ShapeEnum::Edge) {
            let e = topods::edge(&e).unwrap();
            let (from, to) = top_exp::vertices(&e, false);
            if tool::pnt(&from).y() + tool::pnt(&to).y() == 0.0 {
                let c = Some(Arc::new(c.clone().into()));
                Builder
                    .update_edge_curve(&e, c, &Location::default(), 1e-7)
                    .unwrap();
            }
        }
        let found = spots(&face, 5e-3, 10).unwrap();
        assert!(!found.is_empty());
        for s in &found {
            assert_eq!(s.why, "a border crosses itself");
            assert!((s.at.x() - 1.0).abs() < 1e-6, "{s:?}");
        }
    }

    #[test]
    fn a_border_goes_on_from_the_other_side_as_well() {
        let face = flat(&[[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0]]);
        for shape in [face.clone(), face.reversed()] {
            // As if its edges were too loose: then every face is looked at.
            for s in spots(&shape, 1e-9, 10).unwrap() {
                assert_eq!(s.why, "a loose edge");
            }
        }
    }
}
