//! Pictures an agent can read: every part (or construction step) in ONE flat colour with a
//! plain name, and a legend that says what each colour is.
//!
//! The renderer draws a colour per FACE, so every pixel says which face it shows. The
//! palette is put on afterwards: the biggest things on the picture get the colours that are
//! told apart best, faces stay separated by thin black lines, and pixel counts are exact
//! even where a colour had to be used twice.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use datum_core::draw_png::font_glyph;
use datum_core::geom::{GeometryError, GeometryResult};
use datum_render::math::Aabb;
use datum_render::model::{Cut, Model};
use datum_render::palette::node_colors;
use datum_render::pictures::{IdColored, Painter, RenderView};
use datum_view_proto::{upright, BBox, ColorBy, NamedView, NodeRole, Scene, SectionPlane};

use super::math::{cross, dot, norm};
use super::paint::{hex, Canvas, Rgb, BACKGROUND, LINE, NOTHING, PALETTE};
use super::protocol::{Aim, Legend, LegendEntry, LegendView, Missing, RenderSpec};
use super::query::{Exact, Solid};

/// How many different colours a picture has.
pub(crate) fn colors() -> usize {
    PALETTE.len()
}

/// Everything, when nothing is told apart by colour.
const NEUTRAL: Rgb = [200, 200, 200];
/// A finished picture.
pub(crate) struct Picture {
    pub canvas: Canvas,
    pub legend: Legend,
}

/// Draw the scene as `spec` asks.
pub(crate) fn render(exact: &mut Exact, spec: &RenderSpec) -> GeometryResult<Picture> {
    let (width, height) = (spec.width, spec.height);
    if width == 0 || height == 0 || width > 8192 || height > 8192 {
        return Err(GeometryError::new(
            "a picture is 1 to 8192 pixels wide and high",
        ));
    }
    let started = datum_core::profile::Stamp::now();
    let hidden: BTreeSet<u32> = spec.hidden.iter().copied().collect();
    let model = (spec.as_viewer || spec.section.is_some())
        .then(|| Model::new(Arc::new(exact.scene.clone())));
    let drawn = Drawn::new(exact, &hidden, spec.section, model.as_ref())?;
    let tiles = tiles(spec);
    let mut views = Vec::with_capacity(tiles.len());
    for t in &tiles {
        views.push(camera(&exact.scene, &t.camera, &drawn, t, spec)?);
    }
    let mut canvas = Canvas::new(width, height);
    let (ranked, color_of, pixels) = match &model {
        Some(model) if spec.as_viewer => {
            let seen = like_the_viewer(model, &hidden, &tiles, &views, &mut canvas)?;
            let pixels: BTreeMap<u32, u64> = seen.iter().copied().collect();
            (seen, BTreeMap::new(), pixels)
        }
        _ => by_colour(exact, spec, &drawn, &tiles, &views, &mut canvas)?,
    };
    for t in &tiles {
        label(&mut canvas, t);
    }
    datum_core::ride_assembly::note("display: draw every view", started);

    // A camera, a frame or a cut can leave nothing to see.
    let aimed = spec.section.is_some()
        || (tiles.iter()).any(|t| match &t.camera {
            Aim::Exact { .. } => true,
            Aim::Side { fit, .. } => !fit.is_empty(),
        });
    if aimed && ranked.is_empty() {
        return Err(GeometryError::new(
            "nothing of the design is in this picture: check the camera, `frame` and the \
             section",
        ));
    }
    let legend = legend(exact, spec, &tiles, &ranked, &color_of, &pixels);
    Ok(Picture { canvas, legend })
}

/// What can be seen, biggest first, with its pixels; the colour of each; and the pixels that
/// have exactly that colour.
type Painted = (Vec<(u32, u64)>, BTreeMap<u32, usize>, BTreeMap<u32, u64>);

fn ranked(seen: impl Iterator<Item = u32>) -> Vec<(u32, u64)> {
    let mut counts: BTreeMap<u32, u64> = BTreeMap::new();
    for node in seen {
        *counts.entry(node).or_default() += 1;
    }
    let mut ranked: Vec<(u32, u64)> = counts.into_iter().collect();
    ranked.sort_by_key(|(node, pixels)| (std::cmp::Reverse(*pixels), *node));
    ranked
}

/// The pictures told apart by colour: one flat colour per part or construction step.
fn by_colour(
    exact: &mut Exact,
    spec: &RenderSpec,
    drawn: &Drawn,
    tiles: &[Tile],
    views: &[(RenderView, bool)],
    canvas: &mut Canvas,
) -> GeometryResult<Painted> {
    let width = canvas.width as usize;
    // Which face each pixel of the whole picture shows; numbers past the faces are the cut
    // surfaces of `drawn.items`.
    let mut shown = vec![NOTHING; width * canvas.height as usize];
    if !drawn.items.is_empty() {
        let mut painter = Painter::new()?;
        for (t, (view, _)) in tiles.iter().zip(views) {
            let pixels = drawn.faces_seen(&mut painter, exact, view, t.width, t.height)?;
            for (row, line) in pixels.chunks(t.width as usize).enumerate() {
                let start = (t.y as usize + row) * width + t.x as usize;
                shown[start..start + line.len()].copy_from_slice(line);
            }
        }
    }

    let owner = owners(&exact.scene, drawn, spec.color_by);
    let ranked =
        ranked((shown.iter().filter(|f| **f != NOTHING)).map(|face| owner[*face as usize]));
    let color_of: BTreeMap<u32, usize> = (ranked.iter().enumerate())
        .map(|(i, (node, _))| (*node, i % PALETTE.len()))
        .collect();

    let mut pixels: BTreeMap<u32, u64> = BTreeMap::new();
    for t in tiles {
        let owner_of = |face: u32| owner.get(face as usize).copied();
        let color = |node: u32| match spec.color_by {
            ColorBy::Plain => NEUTRAL,
            _ => PALETTE[color_of[&node]].1,
        };
        let area = [t.x, t.y, t.width, t.height].map(|v| v as usize);
        for (node, n) in canvas.faces(area, &shown, owner_of, color, |_| false) {
            *pixels.entry(node).or_default() += n;
        }
    }
    Ok((ranked, color_of, pixels))
}

/// The viewer's own drawing of the scene, and the parts that it shows with their pixels.
fn like_the_viewer(
    model: &Model,
    hidden: &BTreeSet<u32>,
    tiles: &[Tile],
    views: &[(RenderView, bool)],
    canvas: &mut Canvas,
) -> GeometryResult<Vec<(u32, u64)>> {
    let scene = &model.scene;
    let colors = node_colors(scene, ColorBy::Part);
    // Drawn flat, a colour that is the number of its part tells which parts are seen.
    let ids: Vec<[u8; 3]> = (0..scene.nodes.len() as u32)
        .map(|n| {
            let [_, r, g, b] = (scene.part_of(n).unwrap_or(n) + 1).to_be_bytes();
            [r, g, b]
        })
        .collect();
    let mut painter = Painter::new()?;
    let mut seen = Vec::new();
    for (t, (view, perspective)) in tiles.iter().zip(views) {
        let (w, h) = (t.width, t.height);
        let flat = RenderView {
            flat: true,
            ..*view
        };
        let whose = painter.scene_picture(model, hidden, &ids, &flat, *perspective, w, h)?;
        seen.extend(whose.as_chunks::<3>().0.iter().filter_map(|[r, g, b]| {
            let n = u32::from_be_bytes([0, *r, *g, *b]);
            (1..=scene.nodes.len() as u32).contains(&n).then(|| n - 1)
        }));
        let lit = RenderView {
            flat: false,
            ..*view
        };
        let rgb = painter.scene_picture(model, hidden, &colors, &lit, *perspective, w, h)?;
        for (i, p) in rgb.as_chunks::<3>().0.iter().enumerate() {
            let (x, y) = (i % w as usize, i / w as usize);
            canvas.put(t.x as usize + x, t.y as usize + y, *p);
        }
    }
    Ok(ranked(seen.into_iter()))
}

/// The solids to draw: the renderer takes whole shapes, so a solid is left out when every
/// face of it is hidden.
struct Drawn {
    items: Vec<Solid>,
    /// The box of what is left of every face that is drawn, under the node it belongs to.
    left: Vec<(u32, BBox)>,
}

impl Drawn {
    fn new(
        exact: &mut Exact,
        hidden: &BTreeSet<u32>,
        section: Option<SectionPlane>,
        model: Option<&Model>,
    ) -> GeometryResult<Self> {
        let mut items = Vec::new();
        for i in 0..exact.body_count() {
            items.extend(exact.solids_of(i)?);
        }
        let scene = &exact.scene;
        let gone: Vec<bool> = (0..scene.nodes.len() as u32)
            .map(|n| scene.path(n).iter().any(|p| hidden.contains(p)))
            .collect();
        let is_gone = |f: u32| gone[scene.faces[f as usize].node as usize];
        items.retain(|s| !s.faces.clone().all(is_gone));
        let cut = model
            .zip(section)
            .and_then(|(m, s)| Some((m, Cut::new(&s, m.size())?)));
        let left = (items.iter())
            .flat_map(|s| s.faces.clone())
            .filter(|f| !is_gone(*f))
            .filter_map(|f| {
                let face = &scene.faces[f as usize];
                let Some((model, cut)) = &cut else {
                    return Some((face.node, face.bbox));
                };
                // The triangles say whether anything of the face is left; how far it reaches is
                // read off its exact box.
                let BBox { min, max } = face.bbox;
                let whole = Aabb {
                    min: min.map(|x| x as f32),
                    max: max.map(|x| x as f32),
                };
                let there = !model.kept_box(f as usize, whole, Some(cut)).is_empty();
                there.then(|| (face.node, section.map_or(face.bbox, |p| kept(face.bbox, p))))
            })
            .collect();
        Ok(Drawn { items, left })
    }

    /// The box of what is drawn of the nodes `fit` and below them; empty `fit`: of all.
    fn extent(&self, scene: &Scene, fit: &[u32]) -> Option<BBox> {
        (self.left.iter())
            .filter(|(node, _)| fit.is_empty() || scene.path(*node).iter().any(|p| fit.contains(p)))
            .map(|(_, b)| *b)
            .reduce(BBox::joined)
    }

    /// The face every pixel of one view shows.
    fn faces_seen(
        &self,
        painter: &mut Painter,
        exact: &mut Exact,
        view: &RenderView,
        w: u32,
        h: u32,
    ) -> GeometryResult<Vec<u32>> {
        let faces = exact.scene.faces.len() as u32;
        let known = faces + self.items.len() as u32;
        // Colour `n` stands for number `n - 1`; the background is white, far above any of them.
        if known >= 0x00ff_ffff {
            return Err(GeometryError::new("too many faces for one picture"));
        }
        let color = |n: u32| [(n >> 16) as u8, (n >> 8) as u8, n as u8];
        let number = |p: &[u8; 3]| {
            let n = u32::from(p[0]) << 16 | u32::from(p[1]) << 8 | u32::from(p[2]);
            if (1..=known).contains(&n) {
                n - 1
            } else {
                NOTHING
            }
        };
        let items: Vec<IdColored> = (self.items.iter())
            .map(|s| IdColored {
                shape: s.handle,
                colors: s.faces.clone().map(|f| color(f + 1)).collect(),
            })
            .collect();
        let rgb = painter.render_ids(&mut exact.backend, &items, view, w, h)?;
        let mut seen: Vec<u32> = rgb.as_chunks().0.iter().map(number).collect();
        if view.clip.is_some() {
            // Where the plane cuts through material no face is seen. Drawn with one colour
            // per solid, the cut surface tells whose material it is.
            let items: Vec<IdColored> = (self.items.iter().zip(faces + 1..))
                .map(|(s, n)| IdColored {
                    shape: s.handle,
                    colors: vec![color(n)],
                })
                .collect();
            let whose = painter.render_ids(&mut exact.backend, &items, view, w, h)?;
            for (face, p) in seen.iter_mut().zip(whose.as_chunks().0) {
                if *face == NOTHING {
                    *face = number(p);
                }
            }
        }
        Ok(seen)
    }
}

/// The node each face is coloured as, and after the faces each cut surface: that of the
/// whole part, because no single step made it.
fn owners(scene: &Scene, drawn: &Drawn, by: ColorBy) -> Vec<u32> {
    let parts: Vec<u32> = (0..scene.nodes.len() as u32)
        .map(|n| scene.part_of(n).unwrap_or(n))
        .collect();
    let part = |f: &datum_view_proto::Face| parts[f.node as usize];
    let faces = scene.faces.iter().map(|f| match by {
        ColorBy::Feature => f.node,
        ColorBy::Part | ColorBy::Plain => part(f),
    });
    let cuts = drawn
        .items
        .iter()
        .map(|s| scene.faces.get(s.faces.start as usize).map_or(0, part));
    faces.chain(cuts).collect()
}

fn legend(
    exact: &Exact,
    spec: &RenderSpec,
    tiles: &[Tile],
    ranked: &[(u32, u64)],
    color_of: &BTreeMap<u32, usize>,
    pixels: &BTreeMap<u32, u64>,
) -> Legend {
    let scene = &exact.scene;
    let path = |node: u32| -> Vec<String> {
        (scene.path(node).iter())
            .map(|i| scene.nodes[*i as usize].name.clone())
            .collect()
    };
    // From the part down: a big machine repeats these names by the hundred.
    let short = |node: u32| {
        let above = scene.part_of(node).map_or(0, |p| scene.path(p).len() - 1);
        path(node)[above..].join(" > ")
    };
    let plain = spec.color_by == ColorBy::Plain;
    let entries: Vec<LegendEntry> = (ranked.iter().filter(|_| !plain))
        .map(|(node, _)| {
            let n = &scene.nodes[*node as usize];
            let color = color_of.get(node).copied();
            LegendEntry {
                color: color.map_or_else(String::new, |c| PALETTE[c].0.to_string()),
                hex: color.map_or_else(String::new, |c| hex(PALETTE[c].1)),
                name: n.name.clone(),
                part: scene
                    .part_of(*node)
                    .map(|p| scene.nodes[p as usize].name.clone()),
                node: *node,
                path: path(*node),
                source: n.source.clone(),
                chain: n.chain.clone(),
                pixels: pixels.get(node).copied().unwrap_or(0),
                same_color_as: (ranked.iter())
                    .filter(|(other, _)| {
                        color.is_some() && other != node && color_of.get(other).copied() == color
                    })
                    .map(|(other, _)| short(*other))
                    .collect(),
            }
        })
        .collect();
    let seen: BTreeSet<u32> = (ranked.iter())
        .map(|(n, _)| scene.part_of(*n).unwrap_or(*n))
        .collect();
    Legend {
        color_by: spec.color_by,
        as_viewer: spec.as_viewer,
        background: match spec.as_viewer {
            true => String::new(),
            false => hex(BACKGROUND),
        },
        views: tiles
            .iter()
            .map(|t| LegendView {
                name: t.name.to_string(),
                x: t.x,
                y: t.y,
                width: t.width,
                height: t.height,
            })
            .collect(),
        ambiguous: entries.iter().any(|e| !e.same_color_as.is_empty()),
        not_visible: (scene.nodes.iter().zip(0u32..))
            .filter(|(n, i)| {
                let there = n.bbox.is_some() || exact.missing.contains(&Missing::Part(*i));
                n.role == NodeRole::Part && there && !seen.contains(i)
            })
            .map(|(n, _)| n.name.clone())
            .collect(),
        entries,
    }
}

/// One view's place in the picture.
struct Tile {
    name: &'static str,
    camera: Aim,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
}

fn tiles(spec: &RenderSpec) -> Vec<Tile> {
    let cameras = if spec.cameras.is_empty() {
        Aim::from_side(None, Vec::new())
    } else {
        spec.cameras.clone()
    };
    let columns = (1..).find(|c| c * c >= cameras.len()).unwrap_or(1);
    let rows = cameras.len().div_ceil(columns);
    let (width, height) = (
        (spec.width / columns as u32).max(1),
        (spec.height / rows as u32).max(1),
    );
    cameras
        .into_iter()
        .enumerate()
        .map(|(i, camera)| Tile {
            name: match &camera {
                Aim::Side { side, .. } => NamedView::ALL
                    .into_iter()
                    .find(|v| v.side() == *side)
                    .map_or("given", NamedView::name),
                Aim::Exact { .. } => "given",
            },
            camera,
            x: (i % columns) as u32 * width,
            y: (i / columns) as u32 * height,
            width,
            height,
        })
        .collect()
}

/// The view for one tile, and whether it is in perspective: only an exact camera can ask for
/// that. The coloured pictures are parallel projections, so lengths can be compared in them.
fn camera(
    scene: &Scene,
    spec: &Aim,
    drawn: &Drawn,
    tile: &Tile,
    render: &RenderSpec,
) -> GeometryResult<(RenderView, bool)> {
    let aspect = f64::from(tile.width) / f64::from(tile.height);
    let mut perspective = false;
    let (direction, up, frame) = match spec {
        Aim::Exact { camera } => {
            perspective = camera.perspective;
            let direction = std::array::from_fn(|i| camera.target[i] - camera.eye[i]);
            (direction, camera.up, Some((camera.target, camera.height)))
        }
        Aim::Side { side, fit } => {
            // (Not `-x`: the named views look along +0, not -0.)
            let (direction, up) = (side.map(|x| 0.0 - x), upright(*side));
            if let Some(node) = fit.iter().find(|n| **n as usize >= scene.nodes.len()) {
                return Err(GeometryError::new(format!(
                    "the scene has no node {node} to frame"
                )));
            }
            let wanted = drawn.extent(scene, fit);
            if wanted.is_none() && !fit.is_empty() {
                return Err(GeometryError::new(if render.section.is_some() {
                    "the section takes away everything that `frame` names"
                } else {
                    "nothing that `frame` names is drawn"
                }));
            }
            let frame = wanted.map(|b| frame(b, direction, up, aspect));
            (direction, up, frame)
        }
    };
    let view = RenderView {
        direction,
        up,
        frame,
        clip: render.section.map(|s| (s.normal, s.offset)),
        flat: true,
    };
    Ok((view, perspective))
}

/// The box of what is left of `b` after the cut, so the rest fills the picture. All of `b`
/// where the plane misses it.
fn kept(b: BBox, plane: SectionPlane) -> BBox {
    let corner = |i: usize| -> [f64; 3] {
        std::array::from_fn(|k| if i >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    };
    let side = |p: [f64; 3]| dot(plane.normal, p) - plane.offset;
    let mut left: Vec<[f64; 3]> = (0..8).map(corner).filter(|p| side(*p) <= 0.0).collect();
    for i in 0..8 {
        for k in (0..3).filter(|k| i >> k & 1 == 0) {
            let (p, q) = (corner(i), corner(i | 1 << k));
            let (s, t) = (side(p), side(q));
            if s * t < 0.0 {
                left.push(std::array::from_fn(|n| p[n] + (q[n] - p[n]) * s / (s - t)));
            }
        }
    }
    (left.into_iter())
        .map(|p| BBox { min: p, max: p })
        .reduce(BBox::joined)
        .unwrap_or(b)
}

/// The centre of `b` and the height of a picture that shows all of it with a margin.
fn frame(b: BBox, direction: [f64; 3], up: [f64; 3], aspect: f64) -> ([f64; 3], f64) {
    let unit = |v: [f64; 3]| {
        let n = norm(v);
        v.map(|c| c / n)
    };
    let right = unit(cross(direction, up));
    let page_up = unit(cross(right, direction));
    let size: [f64; 3] = std::array::from_fn(|i| b.max[i] - b.min[i]);
    let extent = |axis: [f64; 3]| dot(size, axis.map(f64::abs));
    let height = extent(page_up).max(extent(right) / aspect).max(1e-3);
    let center = std::array::from_fn(|i| 0.5 * (b.min[i] + b.max[i]));
    (center, 1.1 * height)
}

/// Writes the view's name into its corner.
fn label(canvas: &mut Canvas, t: &Tile) {
    const SCALE: usize = 2;
    let (left, top) = (t.x as usize + 6, t.y as usize + 6);
    for (i, ch) in t.name.to_uppercase().chars().enumerate() {
        for (column, bits) in font_glyph(ch).iter().enumerate() {
            for row in (0..7).filter(|r| bits >> r & 1 == 1) {
                for d in 0..SCALE * SCALE {
                    let x = left + (i * 6 + column) * SCALE + d % SCALE;
                    let y = top + row * SCALE + d / SCALE;
                    if x < (t.x + t.width) as usize && y < (t.y + t.height) as usize {
                        canvas.put(x, y, LINE);
                    }
                }
            }
        }
    }
}
