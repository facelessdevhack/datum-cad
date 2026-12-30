//! Deterministic PNG rendering for `Design` and `Body` targets, reusing datum's
//! offscreen renderer (`datum-render`) and pure-CPU engineering drawing pipeline
//! (`datum-core::draw` + `datum-core::draw_png`).

use std::collections::BTreeSet;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use datum_core::draw::{project_drawing, project_sections, SectionAxis, SectionSpec, SheetFormat};
use datum_core::draw_png::font_glyph;
use datum_core::geom::{GeometryBackend, Handle};
use datum_core::ir::format_value;
use datum_render::pictures::{solid_color, IdColored, Painter, RenderView};
use datum_view_proto::{upright, NamedView};
use pyo3::exceptions::{PyKeyError, PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyBytes, PyList, PyString, PyTuple};

use crate::design::PyDesign;
use crate::session::{
    extract_length_mm, extract_scalar, extract_vec3_scalar, lock_session, DesignShared,
    LoweredSession, PyBody, SharedSession,
};

/// Maximum image dimension supported by `datum-render` (`offscreen::LARGEST`).
pub(crate) const MAX_IMAGE_DIM: u32 = 8192;
/// Maximum number of view tiles in a single composited grid.
pub(crate) const MAX_VIEWS: usize = 9;

const BACKGROUND_RGB: [u8; 3] = [255, 255, 255];
const DIVIDER_RGB: [u8; 3] = [210, 210, 210];
const LABEL_RGB: [u8; 3] = [32, 32, 32];
const PLAIN_GREY_RGB: [u8; 3] = [200, 200, 200];

static TMP_WRITE_SEQ: AtomicU64 = AtomicU64::new(0);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ColorMode {
    Body,
    Flat,
    Plain,
    Wireframe,
}

impl ColorMode {
    pub(crate) fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "body" => Ok(Self::Body),
            "flat" => Ok(Self::Flat),
            "plain" => Ok(Self::Plain),
            "wireframe" => Ok(Self::Wireframe),
            other => Err(format!(
                "unknown color_by {other:?}; expected one of 'body', 'flat', 'plain', 'wireframe'"
            )),
        }
    }
}

/// One camera view to render into a tile.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ViewSpec {
    /// Label drawn in the tile's top-left corner.
    pub(crate) label: String,
    /// Direction the camera looks ALONG (from eye toward target), matching `RenderView.direction`.
    pub(crate) direction: [f64; 3],
    /// Page-up direction.
    pub(crate) up: [f64; 3],
}

/// Parsed clipping plane for section rendering.
///
/// Material on the positive side `dot(normal, p) > offset` is cut away (`normal` is unit length,
/// `offset` is in mm).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SectionCut {
    pub(crate) normal: [f64; 3],
    pub(crate) offset: f64,
    pub(crate) label: String,
    /// Equivalent axis-aligned `SectionSpec` when `normal` aligns with ±X, ±Y, or ±Z.
    pub(crate) axis_spec: Option<SectionSpec>,
}

/// Fully validated, GIL-free rendering options.
#[derive(Clone, Debug)]
pub(crate) struct RenderOptions {
    pub(crate) path: Option<PathBuf>,
    pub(crate) views: Vec<ViewSpec>,
    pub(crate) section: Option<SectionCut>,
    pub(crate) color_by: ColorMode,
    pub(crate) include_hardware: bool,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) exclude: Vec<String>,
    pub(crate) frame: Vec<String>,
    pub(crate) zoom: f64,
}

pub(crate) enum RenderError {
    Key(String),
    Value(String),
    Runtime(String),
}

impl RenderError {
    fn into_py_err(self) -> PyErr {
        match self {
            RenderError::Key(msg) => PyKeyError::new_err(msg),
            RenderError::Value(msg) => PyValueError::new_err(msg),
            RenderError::Runtime(msg) => PyRuntimeError::new_err(msg),
        }
    }
}

// ---------------------------------------------------------------------------
// Parsing & validation helpers
// ---------------------------------------------------------------------------

pub(crate) fn validate_dim(value: i64, name: &str) -> PyResult<u32> {
    if value < 1 || value > i64::from(MAX_IMAGE_DIM) {
        return Err(PyValueError::new_err(format!(
            "{name} must be between 1 and {MAX_IMAGE_DIM}, got {value}"
        )));
    }
    Ok(value as u32)
}

pub(crate) fn named_view(name: &str) -> Result<ViewSpec, String> {
    let from_proto = |nv: NamedView, label: &str| {
        let side = nv.side();
        ViewSpec {
            label: label.to_string(),
            direction: side.map(|x| 0.0 - x),
            up: upright(side),
        }
    };
    match name.trim().to_ascii_lowercase().as_str() {
        "front" => Ok(from_proto(NamedView::Front, "FRONT")),
        "back" => Ok(from_proto(NamedView::Back, "BACK")),
        "left" => Ok(from_proto(NamedView::Left, "LEFT")),
        "right" => Ok(from_proto(NamedView::Right, "RIGHT")),
        "top" => Ok(from_proto(NamedView::Top, "TOP")),
        "bottom" => Ok(from_proto(NamedView::Bottom, "BOTTOM")),
        "iso" => Ok(from_proto(NamedView::Iso, "ISO")),
        "iso_back" | "iso-back" => {
            let side = [-1.0, 1.0, 1.0];
            Ok(ViewSpec {
                label: "ISO BACK".to_string(),
                direction: side.map(|x| 0.0 - x),
                up: upright(side),
            })
        }
        other => Err(format!(
            "unknown view {other:?}; expected one of 'front', 'back', 'left', 'right', \
             'top', 'bottom', 'iso', 'iso_back' (or a custom (dx, dy, dz) 3-vector)"
        )),
    }
}

/// Build a custom camera view looking FROM `eye = (dx, dy, dz)` toward the origin,
/// reusing `datum_view_proto::upright` so Python renders share the exact camera upright
/// convention of `datum draw` and the viewer.
pub(crate) fn custom_view(eye: [f64; 3]) -> Result<ViewSpec, String> {
    if !eye.iter().all(|v| v.is_finite()) {
        return Err("custom view direction components must be finite".to_string());
    }
    let len = (eye[0] * eye[0] + eye[1] * eye[1] + eye[2] * eye[2]).sqrt();
    if len < 1e-12 {
        return Err("custom view direction must be non-zero".to_string());
    }
    let dir = [-eye[0] / len, -eye[1] / len, -eye[2] / len];
    let up = upright(eye);
    let label = format!(
        "({},{},{})",
        format_value(eye[0]),
        format_value(eye[1]),
        format_value(eye[2])
    );
    Ok(ViewSpec {
        label,
        direction: dir,
        up,
    })
}

pub(crate) fn default_views() -> Vec<ViewSpec> {
    ["front", "right", "top", "iso"]
        .into_iter()
        .filter_map(|name| named_view(name).ok())
        .collect()
}

fn is_scalar_candidate(obj: &Bound<'_, PyAny>) -> bool {
    if obj.is_instance_of::<PyBool>()
        || obj.is_instance_of::<PyString>()
        || obj.is_instance_of::<PyBytes>()
        || obj.is_instance_of::<PyTuple>()
        || obj.is_instance_of::<PyList>()
    {
        return false;
    }
    extract_scalar(obj, "view coordinate").is_ok()
}

fn parse_one_view(obj: &Bound<'_, PyAny>) -> PyResult<ViewSpec> {
    if let Ok(s) = obj.cast::<PyString>() {
        return named_view(s.to_str()?).map_err(PyValueError::new_err);
    }
    if obj.is_instance_of::<PyTuple>() || obj.is_instance_of::<PyList>() {
        let vec = extract_vec3_scalar(obj, "view direction")?;
        return custom_view(vec).map_err(PyValueError::new_err);
    }
    Err(PyValueError::new_err(format!(
        "each view must be a view name str or a (dx, dy, dz) 3-vector, got {}",
        obj.get_type().name()?
    )))
}

fn parse_views(views: Option<&Bound<'_, PyAny>>) -> PyResult<Vec<ViewSpec>> {
    let Some(obj) = views else {
        return Ok(default_views());
    };
    if let Ok(s) = obj.cast::<PyString>() {
        return Ok(vec![named_view(s.to_str()?).map_err(PyValueError::new_err)?]);
    }
    if obj.is_instance_of::<PyBytes>() {
        return Err(PyValueError::new_err(
            "views must be a view name str, a (dx, dy, dz) 3-vector, or a sequence of views",
        ));
    }

    let items: Vec<Bound<'_, PyAny>> = if let Ok(tup) = obj.cast::<PyTuple>() {
        tup.iter().collect()
    } else if let Ok(list) = obj.cast::<PyList>() {
        list.iter().collect()
    } else {
        let iter = obj.try_iter().map_err(|_| {
            PyValueError::new_err(
                "views must be a view name str, a (dx, dy, dz) 3-vector, or a sequence of views",
            )
        })?;
        let mut collected = Vec::new();
        for item in iter {
            collected.push(item?);
        }
        collected
    };

    if items.is_empty() {
        return Err(PyValueError::new_err(
            "views must contain at least 1 view",
        ));
    }

    // Distinguish a single 3-vector `(dx, dy, dz)` from a list of 3 views `["front", "top", "iso"]`.
    if items.len() == 3 && is_scalar_candidate(&items[0]) {
        let v = [
            extract_scalar(&items[0], "view direction x")?,
            extract_scalar(&items[1], "view direction y")?,
            extract_scalar(&items[2], "view direction z")?,
        ];
        return Ok(vec![custom_view(v).map_err(PyValueError::new_err)?]);
    }

    if items.len() > MAX_VIEWS {
        return Err(PyValueError::new_err(format!(
            "views supports at most {MAX_VIEWS} views, got {}",
            items.len()
        )));
    }

    let mut out = Vec::with_capacity(items.len());
    for item in &items {
        out.push(parse_one_view(item)?);
    }
    Ok(out)
}

fn axis_aligned_spec(unit_normal: [f64; 3], offset_mm: f64) -> Option<SectionSpec> {
    const EPS: f64 = 1e-9;
    if unit_normal[0].abs() > 1.0 - EPS {
        Some(SectionSpec {
            axis: SectionAxis::X,
            offset: unit_normal[0].signum() * offset_mm,
        })
    } else if unit_normal[1].abs() > 1.0 - EPS {
        Some(SectionSpec {
            axis: SectionAxis::Y,
            offset: unit_normal[1].signum() * offset_mm,
        })
    } else if unit_normal[2].abs() > 1.0 - EPS {
        Some(SectionSpec {
            axis: SectionAxis::Z,
            offset: unit_normal[2].signum() * offset_mm,
        })
    } else {
        None
    }
}

fn parse_signed_axis(raw: &str) -> Result<(SectionAxis, bool), String> {
    let trimmed = raw.trim();
    let (neg, rest) = if let Some(r) = trimmed.strip_prefix('-') {
        (true, r.trim())
    } else if let Some(r) = trimmed.strip_prefix('+') {
        (false, r.trim())
    } else {
        (false, trimmed)
    };
    let axis = match rest.to_ascii_lowercase().as_str() {
        "x" => SectionAxis::X,
        "y" => SectionAxis::Y,
        "z" => SectionAxis::Z,
        _ => {
            return Err(format!(
                "invalid section axis {raw:?}; expected 'x', 'y', 'z', '-x', '-y', or '-z'"
            ));
        }
    };
    Ok((axis, neg))
}

fn section_from_axis(axis: SectionAxis, neg: bool, coord_mm: f64) -> Result<SectionCut, String> {
    if !coord_mm.is_finite() {
        return Err("section offset must be finite".to_string());
    }
    let sign = if neg { -1.0 } else { 1.0 };
    let normal = match axis {
        SectionAxis::X => [sign, 0.0, 0.0],
        SectionAxis::Y => [0.0, sign, 0.0],
        SectionAxis::Z => [0.0, 0.0, sign],
    };
    // Plane equation is `dot(normal, p) = offset` -> when normal is flipped to `-axis`,
    // negate `offset` so the cut stays at `p[axis] = coord_mm` and removes the opposite side.
    let offset = sign * coord_mm;
    let label = format!(
        "{}{}={}",
        if neg { "-" } else { "" },
        axis.letter(),
        format_value(coord_mm)
    );
    Ok(SectionCut {
        normal,
        offset,
        label,
        axis_spec: Some(SectionSpec {
            axis,
            offset: coord_mm,
        }),
    })
}

/// Parse a string section spec such as `"x=0"`, `"y=5"`, `"z=10mm"`, `"-z=10"`, `"z=1cm"`.
pub(crate) fn parse_section_str(spec: &str) -> Result<SectionCut, String> {
    let usage = || {
        format!(
            "invalid section {spec:?}; expected '<axis>=<offset>' (e.g. 'x=0', 'z=10mm', '-z=10')"
        )
    };
    let (lhs, rhs) = spec.split_once('=').ok_or_else(usage)?;
    let (axis, neg) = parse_signed_axis(lhs).map_err(|_| usage())?;

    let rhs_trim = rhs.trim();
    let lower = rhs_trim.to_ascii_lowercase();
    let (num_str, scale_mm) = if lower.ends_with("inch") {
        (&rhs_trim[..rhs_trim.len() - 4], 25.4)
    } else if lower.ends_with("mm") {
        (&rhs_trim[..rhs_trim.len() - 2], 1.0)
    } else if lower.ends_with("cm") {
        (&rhs_trim[..rhs_trim.len() - 2], 10.0)
    } else if lower.ends_with("in") {
        (&rhs_trim[..rhs_trim.len() - 2], 25.4)
    } else if lower.ends_with('m') {
        (&rhs_trim[..rhs_trim.len() - 1], 1000.0)
    } else {
        (rhs_trim, 1.0)
    };

    let num_str = num_str.trim();
    if num_str.is_empty()
        || !num_str
            .chars()
            .all(|c| c.is_ascii_digit() || matches!(c, '.' | '+' | '-' | 'e' | 'E'))
    {
        return Err(usage());
    }
    let val: f64 = num_str.parse().map_err(|_| usage())?;
    if !val.is_finite() {
        return Err(usage());
    }
    section_from_axis(axis, neg, val * scale_mm)
}

fn parse_section(section: Option<&Bound<'_, PyAny>>) -> PyResult<Option<SectionCut>> {
    let Some(obj) = section else {
        return Ok(None);
    };
    if let Ok(s) = obj.cast::<PyString>() {
        return parse_section_str(s.to_str()?)
            .map(Some)
            .map_err(PyValueError::new_err);
    }

    let pair: [Bound<'_, PyAny>; 2] = if let Ok(tup) = obj.cast::<PyTuple>() {
        if tup.len() != 2 {
            return Err(PyValueError::new_err(format!(
                "section tuple must have 2 elements (axis_or_normal, offset), got {}",
                tup.len()
            )));
        }
        [tup.get_item(0)?, tup.get_item(1)?]
    } else if let Ok(list) = obj.cast::<PyList>() {
        if list.len() != 2 {
            return Err(PyValueError::new_err(format!(
                "section list must have 2 elements (axis_or_normal, offset), got {}",
                list.len()
            )));
        }
        [list.get_item(0)?, list.get_item(1)?]
    } else {
        return Err(PyValueError::new_err(
            "section must be a string (e.g. 'z=10', '-z=10mm') or a 2-tuple \
             ((axis_or_normal), offset)",
        ));
    };

    let offset_mm = extract_length_mm(&pair[1], "section offset")?;
    if !offset_mm.is_finite() {
        return Err(PyValueError::new_err("section offset must be finite"));
    }

    if let Ok(axis_str) = pair[0].cast::<PyString>() {
        let (axis, neg) = parse_signed_axis(axis_str.to_str()?).map_err(PyValueError::new_err)?;
        return section_from_axis(axis, neg, offset_mm)
            .map(Some)
            .map_err(PyValueError::new_err);
    }

    let normal = extract_vec3_scalar(&pair[0], "section normal")?;
    if !normal.iter().all(|v| v.is_finite()) {
        return Err(PyValueError::new_err(
            "section normal components must be finite",
        ));
    }
    let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if len < 1e-12 {
        return Err(PyValueError::new_err("section normal must be non-zero"));
    }
    let unit = [normal[0] / len, normal[1] / len, normal[2] / len];
    let label = format!("CUT={}", format_value(offset_mm));
    Ok(Some(SectionCut {
        normal: unit,
        offset: offset_mm,
        label,
        axis_spec: axis_aligned_spec(unit, offset_mm),
    }))
}

fn extract_output_path(path: Option<&Bound<'_, PyAny>>) -> PyResult<Option<PathBuf>> {
    let Some(obj) = path else {
        return Ok(None);
    };
    let pb: PathBuf = obj.extract().map_err(|_| {
        PyTypeError::new_err(
            "path must be a str, os.PathLike, or None",
        )
    })?;
    if pb.as_os_str().is_empty() {
        return Err(PyValueError::new_err("path must not be empty"));
    }
    Ok(Some(pb))
}

fn parse_frame_names(frame: Option<&Bound<'_, PyAny>>) -> PyResult<Vec<String>> {
    let Some(obj) = frame else {
        return Ok(Vec::new());
    };
    if let Ok(s) = obj.cast::<PyString>() {
        return Ok(vec![s.to_str()?.to_string()]);
    }
    if obj.is_instance_of::<PyBytes>() {
        return Err(PyTypeError::new_err(
            "frame must be a body name str, a sequence of body names, or None",
        ));
    }
    let iter = obj.try_iter().map_err(|_| {
        PyTypeError::new_err("frame must be a body name str, a sequence of body names, or None")
    })?;
    let mut out = Vec::new();
    for item in iter {
        let item = item?;
        let s = item.cast::<PyString>().map_err(|_| {
            PyTypeError::new_err("frame entries must be body name str values")
        })?;
        out.push(s.to_str()?.to_string());
    }
    if out.is_empty() {
        return Err(PyValueError::new_err(
            "frame must contain at least one body name when provided",
        ));
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_render_options(
    path: Option<&Bound<'_, PyAny>>,
    views: Option<&Bound<'_, PyAny>>,
    section: Option<&Bound<'_, PyAny>>,
    color_by: &str,
    include_hardware: bool,
    width: i64,
    height: i64,
    exclude: Option<Vec<String>>,
    frame: Option<&Bound<'_, PyAny>>,
    zoom: f64,
) -> PyResult<RenderOptions> {
    let path = extract_output_path(path)?;
    let views = parse_views(views)?;
    let section = parse_section(section)?;
    let color_by = ColorMode::parse(color_by).map_err(PyValueError::new_err)?;
    let width = validate_dim(width, "width")?;
    let height = validate_dim(height, "height")?;
    let frame = parse_frame_names(frame)?;
    if !zoom.is_finite() || zoom <= 0.0 {
        return Err(PyValueError::new_err(format!(
            "zoom must be finite and positive, got {zoom}"
        )));
    }
    let (cols, rows) = grid_dims(views.len());
    if width < cols as u32 || height < rows as u32 {
        return Err(PyValueError::new_err(format!(
            "image size {width}x{height} is too small for a {cols}x{rows} view grid"
        )));
    }
    Ok(RenderOptions {
        path,
        views,
        section,
        color_by,
        include_hardware,
        width,
        height,
        exclude: exclude.unwrap_or_default(),
        frame,
        zoom,
    })
}

// ---------------------------------------------------------------------------
// Grid compositing, bitmap labels & deterministic PNG encoding
// ---------------------------------------------------------------------------

pub(crate) fn grid_dims(count: usize) -> (usize, usize) {
    let cols = (1usize..).find(|c| c * c >= count).unwrap_or(1);
    let rows = count.div_ceil(cols);
    (cols, rows)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct TileRect {
    x: u32,
    y: u32,
    w: u32,
    h: u32,
}

fn tile_rects(width: u32, height: u32, count: usize) -> (usize, usize, Vec<TileRect>) {
    let (cols, rows) = grid_dims(count);
    let mut rects = Vec::with_capacity(count);
    for i in 0..count {
        let col = i % cols;
        let row = i / cols;
        let x0 = ((col as u64 * u64::from(width)) / cols as u64) as u32;
        let x1 = (((col + 1) as u64 * u64::from(width)) / cols as u64) as u32;
        let y0 = ((row as u64 * u64::from(height)) / rows as u64) as u32;
        let y1 = (((row + 1) as u64 * u64::from(height)) / rows as u64) as u32;
        rects.push(TileRect {
            x: x0,
            y: y0,
            w: x1 - x0,
            h: y1 - y0,
        });
    }
    (cols, rows, rects)
}

struct RgbCanvas {
    width: u32,
    height: u32,
    rgb: Vec<u8>,
}

impl RgbCanvas {
    fn new(width: u32, height: u32) -> Self {
        let len = (width as usize) * (height as usize) * 3;
        let mut rgb = Vec::with_capacity(len);
        rgb.resize(len, BACKGROUND_RGB[0]);
        Self { width, height, rgb }
    }

    fn put(&mut self, x: u32, y: u32, color: [u8; 3]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 3;
        if let Some(px) = self.rgb.get_mut(idx..idx + 3) {
            px.copy_from_slice(&color);
        }
    }

    fn blit_tile(&mut self, rect: TileRect, tile_rgb: &[u8]) {
        let row_bytes = (rect.w as usize) * 3;
        for row in 0..rect.h as usize {
            let src_start = row * row_bytes;
            let src_end = src_start + row_bytes;
            let dst_y = rect.y as usize + row;
            let dst_start = (dst_y * self.width as usize + rect.x as usize) * 3;
            let dst_end = dst_start + row_bytes;
            if let (Some(src), Some(dst)) = (
                tile_rgb.get(src_start..src_end),
                self.rgb.get_mut(dst_start..dst_end),
            ) {
                dst.copy_from_slice(src);
            }
        }
    }

    fn draw_dividers(&mut self, cols: usize, rows: usize) {
        for col in 1..cols {
            let x = ((col as u64 * u64::from(self.width)) / cols as u64) as u32;
            for y in 0..self.height {
                self.put(x, y, DIVIDER_RGB);
            }
        }
        for row in 1..rows {
            let y = ((row as u64 * u64::from(self.height)) / rows as u64) as u32;
            for x in 0..self.width {
                self.put(x, y, DIVIDER_RGB);
            }
        }
    }

    fn draw_label(&mut self, rect: TileRect, text: &str) {
        if rect.w < 32 || rect.h < 16 {
            return;
        }
        let scale: u32 = if rect.w >= 200 && rect.h >= 120 { 2 } else { 1 };
        let pad: u32 = if scale == 2 { 8 } else { 4 };
        let left = rect.x + pad;
        let top = rect.y + pad;
        let max_x = rect.x + rect.w;
        let max_y = rect.y + rect.h;

        for (i, ch) in text.to_uppercase().chars().enumerate() {
            let glyph = font_glyph(ch);
            for (col, bits) in glyph.iter().enumerate() {
                for row in 0..7u32 {
                    if (bits >> row) & 1 == 1 {
                        for dy in 0..scale {
                            for dx in 0..scale {
                                let x = left + ((i as u32) * 6 + col as u32) * scale + dx;
                                let y = top + row * scale + dy;
                                if x < max_x && y < max_y {
                                    self.put(x, y, LABEL_RGB);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Deterministically encode an 8-bit RGB buffer (`width * height * 3`, row-major top-down)
/// as a compressed PNG byte stream (matching `datum-cli`'s `Canvas::png`).
pub(crate) fn encode_png_rgb(width: u32, height: u32, rgb: &[u8]) -> Result<Vec<u8>, String> {
    let expected = (width as usize) * (height as usize) * 3;
    if rgb.len() != expected {
        return Err(format!(
            "RGB buffer size mismatch: expected {expected} bytes for {width}x{height}, got {}",
            rgb.len()
        ));
    }

    fn write_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        let body = out.len();
        out.extend_from_slice(kind);
        out.extend_from_slice(data);
        let mut crc = flate2::Crc::new();
        crc.update(&out[body..]);
        out.extend_from_slice(&crc.sum().to_be_bytes());
    }

    let mut encoder = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    let row_bytes = (width as usize) * 3;
    for row in rgb.chunks_exact(row_bytes) {
        encoder
            .write_all(&[0])
            .and_then(|()| encoder.write_all(row))
            .map_err(|e| format!("failed to compress PNG scanlines: {e}"))?;
    }
    let idat = encoder
        .finish()
        .map_err(|e| format!("failed to finalize PNG stream: {e}"))?;

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB, deflate, adaptive filter 0, non-interlaced

    let mut out = Vec::with_capacity(8 + 25 + 12 + idat.len() + 12);
    out.extend_from_slice(b"\x89PNG\r\n\x1a\n");
    write_chunk(&mut out, b"IHDR", &ihdr);
    write_chunk(&mut out, b"IDAT", &idat);
    write_chunk(&mut out, b"IEND", &[]);
    Ok(out)
}

fn write_png_atomic(path: &Path, bytes: &[u8]) -> Result<String, String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| {
                format!(
                    "could not create parent directory {}: {e}",
                    parent.display()
                )
            })?;
        }
    }
    let seq = TMP_WRITE_SEQ.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("render.png");
    let tmp_name = format!(".{file_name}.datum_tmp_{pid}_{seq}");
    let tmp_path = match path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(tmp_name),
        _ => PathBuf::from(tmp_name),
    };

    if let Err(e) = fs::write(&tmp_path, bytes) {
        let _ = fs::remove_file(&tmp_path);
        return Err(format!("could not write {}: {e}", path.display()));
    }
    if let Err(e) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(format!("could not finalize {}: {e}", path.display()));
    }
    let resolved = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    Ok(resolved.display().to_string())
}

// ---------------------------------------------------------------------------
// Core rendering execution (GIL-free)
// ---------------------------------------------------------------------------

type BBox3 = ([f64; 3], [f64; 3]);

/// Clip axis-aligned bounding box `(bmin, bmax)` against the section plane
/// `dot(normal, p) <= offset`, returning the kept portion's bounding box (matching
/// `datum-cli`'s post-section camera framing).
fn kept_bbox(
    bmin: [f64; 3],
    bmax: [f64; 3],
    normal: [f64; 3],
    offset: f64,
) -> Option<BBox3> {
    let corner = |i: usize| -> [f64; 3] {
        std::array::from_fn(|k| if (i >> k) & 1 == 0 { bmin[k] } else { bmax[k] })
    };
    let side = |p: [f64; 3]| normal[0] * p[0] + normal[1] * p[1] + normal[2] * p[2] - offset;
    let mut kept: Vec<[f64; 3]> = (0..8).map(corner).filter(|p| side(*p) <= 0.0).collect();
    for i in 0..8 {
        for k in (0..3).filter(|k| (i >> k) & 1 == 0) {
            let (p, q) = (corner(i), corner(i | (1 << k)));
            let (s, t) = (side(p), side(q));
            if s * t < 0.0 {
                kept.push(std::array::from_fn(|n| p[n] + (q[n] - p[n]) * s / (s - t)));
            }
        }
    }
    let first = *kept.first()?;
    let mut out_min = first;
    let mut out_max = first;
    for p in kept.into_iter().skip(1) {
        for k in 0..3 {
            out_min[k] = out_min[k].min(p[k]);
            out_max[k] = out_max[k].max(p[k]);
        }
    }
    Some((out_min, out_max))
}

/// Compute camera `(center, height_mm)` framing `(bmin, bmax)` from `direction`/`up` at
/// `aspect = width / height`, scaled by `zoom` (larger `zoom` = closer).
fn compute_frame(
    bmin: [f64; 3],
    bmax: [f64; 3],
    direction: [f64; 3],
    up: [f64; 3],
    aspect: f64,
    zoom: f64,
) -> ([f64; 3], f64) {
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let unit = |v: [f64; 3]| {
        let n = norm(v).max(1e-12);
        [v[0] / n, v[1] / n, v[2] / n]
    };
    let dir = unit(direction);
    let right = unit(cross(dir, up));
    let page_up = unit(cross(right, dir));
    let size = [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]];
    let extent = |axis: [f64; 3]| {
        size[0] * axis[0].abs() + size[1] * axis[1].abs() + size[2] * axis[2].abs()
    };
    let height = extent(page_up)
        .max(extent(right) / aspect.max(1e-6))
        .max(1e-3);
    let center = [
        0.5 * (bmin[0] + bmax[0]),
        0.5 * (bmin[1] + bmax[1]),
        0.5 * (bmin[2] + bmax[2]),
    ];
    (center, (1.1 * height) / zoom)
}

fn union_bboxes(
    sess: &mut LoweredSession,
    handles: &[Handle],
) -> Result<Option<BBox3>, RenderError> {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for &h in handles {
        let (mn, mx) = sess.bbox_for(h).map_err(RenderError::Runtime)?;
        for k in 0..3 {
            bmin[k] = bmin[k].min(mn[k]);
            bmax[k] = bmax[k].max(mx[k]);
        }
    }
    if bmin[0].is_finite() {
        Ok(Some((bmin, bmax)))
    } else {
        Ok(None)
    }
}

fn render_handles_to_png(
    sess: &mut LoweredSession,
    title: &str,
    handles: &[Handle],
    frame_handles: Option<&[Handle]>,
    opts: &RenderOptions,
) -> Result<Vec<u8>, RenderError> {
    if handles.is_empty() {
        return Err(RenderError::Value("no bodies remaining to render".to_string()));
    }

    if opts.color_by == ColorMode::Wireframe {
        let root_handle = match handles {
            [single] => *single,
            many => sess
                .backend
                .compound(many)
                .map_err(|e| RenderError::Runtime(e.message))?,
        };
        let version = env!("CARGO_PKG_VERSION").to_string();
        let (mut drawing, _warnings) =
            project_drawing(&mut *sess.backend, root_handle, title.to_string(), version)
                .map_err(|e| RenderError::Runtime(e.message))?;
        if let Some(ref sec) = opts.section {
            let Some(spec) = sec.axis_spec else {
                return Err(RenderError::Value(
                    "color_by='wireframe' only supports axis-aligned section planes (x, y, or z); \
                     use color_by='body', 'flat', or 'plain' for oblique sections"
                        .to_string(),
                ));
            };
            drawing.sections = project_sections(&mut *sess.backend, root_handle, &[spec])
                .map_err(|e| RenderError::Runtime(e.message))?;
        }
        return Ok(SheetFormat::Png.render(&drawing.layout()));
    }

    let needs_explicit_frame =
        frame_handles.is_some() || (opts.zoom - 1.0).abs() > 1e-12 || opts.section.is_some();
    let frame_bbox = if needs_explicit_frame {
        let target_handles = frame_handles.unwrap_or(handles);
        let raw = union_bboxes(sess, target_handles)?;
        match (raw, &opts.section) {
            (Some((mn, mx)), Some(sec)) => match kept_bbox(mn, mx, sec.normal, sec.offset) {
                Some(clipped) => Some(clipped),
                None if frame_handles.is_some() => {
                    return Err(RenderError::Value(
                        "the section plane removes everything named in `frame`".to_string(),
                    ));
                }
                None => Some((mn, mx)),
            },
            (raw, _) => raw,
        }
    } else {
        None
    };

    let items: Vec<IdColored> = handles
        .iter()
        .enumerate()
        .map(|(i, &shape)| {
            let color = match opts.color_by {
                ColorMode::Body | ColorMode::Flat => solid_color(i),
                ColorMode::Plain => PLAIN_GREY_RGB,
                ColorMode::Wireframe => unreachable!(),
            };
            IdColored {
                shape,
                colors: vec![color],
            }
        })
        .collect();

    if sess.painter.is_none() {
        let p = Painter::new().map_err(|e| {
            RenderError::Runtime(format!(
                "{} (tip: color_by='wireframe' renders on CPU without a graphics device)",
                e.message
            ))
        })?;
        sess.painter = Some(p);
    }

    let LoweredSession {
        backend, painter, ..
    } = sess;
    let painter = painter
        .as_mut()
        .ok_or_else(|| RenderError::Runtime("offscreen renderer unavailable".to_string()))?;

    let (cols, rows, rects) = tile_rects(opts.width, opts.height, opts.views.len());
    let mut canvas = RgbCanvas::new(opts.width, opts.height);
    let clip = opts.section.as_ref().map(|s| (s.normal, s.offset));
    let flat = opts.color_by == ColorMode::Flat;

    for (view, rect) in opts.views.iter().zip(rects.iter()) {
        let aspect = f64::from(rect.w) / f64::from(rect.h.max(1));
        let frame = frame_bbox
            .map(|(mn, mx)| compute_frame(mn, mx, view.direction, view.up, aspect, opts.zoom));
        let rv = RenderView {
            direction: view.direction,
            up: view.up,
            frame,
            clip,
            flat,
        };
        let tile_rgb = painter
            .render_ids(&mut **backend, &items, &rv, rect.w, rect.h)
            .map_err(|e| RenderError::Runtime(e.message))?;
        canvas.blit_tile(*rect, &tile_rgb);
    }

    if opts.views.len() > 1 {
        canvas.draw_dividers(cols, rows);
    }
    for (view, rect) in opts.views.iter().zip(rects.iter()) {
        let tile_label = match &opts.section {
            Some(sec) => format!("{} ({})", view.label, sec.label),
            None => view.label.clone(),
        };
        canvas.draw_label(*rect, &tile_label);
    }

    encode_png_rgb(canvas.width, canvas.height, &canvas.rgb).map_err(RenderError::Runtime)
}

fn finish_render_result(
    py: Python<'_>,
    path: Option<PathBuf>,
    png_bytes: Vec<u8>,
) -> PyResult<Py<PyAny>> {
    match path {
        Some(out_path) => {
            let written = py
                .detach(move || write_png_atomic(&out_path, &png_bytes))
                .map_err(PyRuntimeError::new_err)?;
            Ok(PyString::new(py, &written).into_any().unbind())
        }
        None => Ok(PyBytes::new(py, &png_bytes).into_any().unbind()),
    }
}

/// Render a `Design` (reusing its cached `LoweredSession`).
pub(crate) fn render_design_png(
    py: Python<'_>,
    design: &PyDesign,
    opts: RenderOptions,
) -> PyResult<Py<PyAny>> {
    let out_path = opts.path.clone();
    let png_bytes = py
        .detach(move || -> Result<Vec<u8>, RenderError> {
            let (shared, session): (Arc<DesignShared>, SharedSession) = design
                .get_or_init_session()
                .map_err(RenderError::Runtime)?;
            let mut sess = lock_session(&session).map_err(RenderError::Runtime)?;

            let all_names: BTreeSet<&str> =
                sess.bodies.iter().map(|b| b.name.as_str()).collect();
            if !opts.exclude.is_empty() {
                for name in &opts.exclude {
                    if !all_names.contains(name.as_str()) {
                        let avail: Vec<String> =
                            all_names.iter().map(|n| format!("{n:?}")).collect();
                        return Err(RenderError::Key(format!(
                            "unknown body {name:?} in exclude; available: [{}]",
                            avail.join(", ")
                        )));
                    }
                }
            }
            if !opts.frame.is_empty() {
                for name in &opts.frame {
                    if !all_names.contains(name.as_str()) {
                        let avail: Vec<String> =
                            all_names.iter().map(|n| format!("{n:?}")).collect();
                        return Err(RenderError::Key(format!(
                            "unknown body {name:?} in frame; available: [{}]",
                            avail.join(", ")
                        )));
                    }
                }
            }

            let excluded: BTreeSet<&str> = opts.exclude.iter().map(String::as_str).collect();
            let frame_set: BTreeSet<&str> = opts.frame.iter().map(String::as_str).collect();
            let selected = sess.selected_bodies(opts.include_hardware, true);
            let handles: Vec<Handle> = selected
                .iter()
                .filter(|b| !excluded.contains(b.name.as_str()))
                .map(|b| b.handle)
                .collect();
            let frame_handles: Option<Vec<Handle>> = if frame_set.is_empty() {
                None
            } else {
                let fh: Vec<Handle> = selected
                    .iter()
                    .filter(|b| {
                        !excluded.contains(b.name.as_str()) && frame_set.contains(b.name.as_str())
                    })
                    .map(|b| b.handle)
                    .collect();
                if fh.is_empty() {
                    return Err(RenderError::Value(
                        "none of the bodies named in `frame` are visible in this render"
                            .to_string(),
                    ));
                }
                Some(fh)
            };

            let title = shared.effective_name();
            render_handles_to_png(&mut sess, &title, &handles, frame_handles.as_deref(), &opts)
        })
        .map_err(RenderError::into_py_err)?;

    finish_render_result(py, out_path, png_bytes)
}

/// Render a single `Body` (including `Body.moved(...)` / `Body.rotated(...)` handles).
pub(crate) fn render_body_png(
    py: Python<'_>,
    body: &PyBody,
    opts: RenderOptions,
) -> PyResult<Py<PyAny>> {
    let out_path = opts.path.clone();
    let session = Arc::clone(&body.session);
    let handle = body.handle;
    let title = body.name.clone();
    let png_bytes = py
        .detach(move || -> Result<Vec<u8>, RenderError> {
            let mut sess = lock_session(&session).map_err(RenderError::Runtime)?;
            render_handles_to_png(&mut sess, &title, &[handle], None, &opts)
        })
        .map_err(RenderError::into_py_err)?;

    finish_render_result(py, out_path, png_bytes)
}

/// Top-level `datum.render_png(target, ...)` dispatching on `Design` or `Body`.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
#[pyo3(signature = (target, path=None, views=None, section=None, color_by="body", include_hardware=true, width=1200, height=900, exclude=None, frame=None, zoom=1.0))]
pub fn render_png(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    path: Option<&Bound<'_, PyAny>>,
    views: Option<&Bound<'_, PyAny>>,
    section: Option<&Bound<'_, PyAny>>,
    color_by: &str,
    include_hardware: bool,
    width: i64,
    height: i64,
    exclude: Option<Vec<String>>,
    frame: Option<&Bound<'_, PyAny>>,
    zoom: f64,
) -> PyResult<Py<PyAny>> {
    if let Ok(design) = target.cast::<PyDesign>() {
        let opts = parse_render_options(
            path,
            views,
            section,
            color_by,
            include_hardware,
            width,
            height,
            exclude,
            frame,
            zoom,
        )?;
        return render_design_png(py, &design.borrow(), opts);
    }
    if let Ok(body) = target.cast::<PyBody>() {
        if exclude.as_ref().is_some_and(|e| !e.is_empty()) {
            return Err(PyValueError::new_err(
                "exclude is only supported when rendering a Design, not a single Body",
            ));
        }
        if frame.is_some() {
            return Err(PyValueError::new_err(
                "frame is only supported when rendering a Design, not a single Body",
            ));
        }
        let opts = parse_render_options(
            path,
            views,
            section,
            color_by,
            true,
            width,
            height,
            None,
            None,
            zoom,
        )?;
        return render_body_png(py, &body.borrow(), opts);
    }
    Err(PyTypeError::new_err(format!(
        "render_png() target must be a Design or Body, got {}",
        target.get_type().name()?
    )))
}

// ---------------------------------------------------------------------------
// Rust unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::pipeline::compile;

    fn png_ihdr_dims(bytes: &[u8]) -> (u32, u32) {
        assert!(bytes.len() >= 33, "PNG too short: {} bytes", bytes.len());
        assert_eq!(&bytes[0..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(&bytes[12..16], b"IHDR");
        let w = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
        let h = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
        (w, h)
    }

    fn compile_shared(src: &str) -> Arc<DesignShared> {
        let res = compile(src);
        assert!(res.accepted(), "compile failed: {:?}", res.diagnostics);
        let root = res
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("emitted shape");
        let source_map = res.source_map("<test>");
        let name = res.part_name().unwrap_or("test").to_string();
        Arc::new(DesignShared {
            name,
            design: res.design.expect("design"),
            root,
            source_map,
        })
    }

    #[test]
    fn parses_section_strings_and_flip_signs() {
        let z = parse_section_str("z=10").unwrap();
        assert_eq!(z.normal, [0.0, 0.0, 1.0]);
        assert!((z.offset - 10.0).abs() < 1e-12);
        assert_eq!(
            z.axis_spec,
            Some(SectionSpec {
                axis: SectionAxis::Z,
                offset: 10.0
            })
        );

        let nz = parse_section_str("-Z=10mm").unwrap();
        assert_eq!(nz.normal, [0.0, 0.0, -1.0]);
        assert!((nz.offset - (-10.0)).abs() < 1e-12);
        assert_eq!(
            nz.axis_spec,
            Some(SectionSpec {
                axis: SectionAxis::Z,
                offset: 10.0
            })
        );

        let cm = parse_section_str("x=2.5cm").unwrap();
        assert_eq!(cm.normal, [1.0, 0.0, 0.0]);
        assert!((cm.offset - 25.0).abs() < 1e-12);

        let inch = parse_section_str("y=1in").unwrap();
        assert_eq!(inch.normal, [0.0, 1.0, 0.0]);
        assert!((inch.offset - 25.4).abs() < 1e-12);

        assert!(parse_section_str("w=5").is_err());
        assert!(parse_section_str("z=nan").is_err());
        assert!(parse_section_str("z=inf").is_err());
        assert!(parse_section_str("z=10ft").is_err());
        assert!(parse_section_str("z10").is_err());
    }

    #[test]
    fn custom_view_handles_z_aligned_up_without_degeneracy() {
        let top = custom_view([0.0, 0.0, 5.0]).unwrap();
        assert_eq!(top.direction, [0.0, 0.0, -1.0]);
        assert_eq!(top.up, [0.0, 1.0, 0.0]);

        let bot = custom_view([0.0, 0.0, -5.0]).unwrap();
        assert_eq!(bot.direction, [0.0, 0.0, 1.0]);
        assert_eq!(bot.up, [0.0, -1.0, 0.0]);

        let iso = custom_view([1.0, -1.0, 1.0]).unwrap();
        assert_eq!(iso.up, [0.0, 0.0, 1.0]);
        assert!(iso.direction[0] < 0.0 && iso.direction[1] > 0.0 && iso.direction[2] < 0.0);

        assert!(custom_view([0.0, 0.0, 0.0]).is_err());
        assert!(custom_view([f64::NAN, 0.0, 1.0]).is_err());
    }

    #[test]
    fn grid_layout_covers_canvas_exactly() {
        for n in 1..=9 {
            let (cols, rows, rects) = tile_rects(1201, 901, n);
            assert_eq!(rects.len(), n);
            assert!(cols * rows >= n);
            for r in &rects {
                assert!(r.w >= 1 && r.h >= 1);
                assert!(r.x + r.w <= 1201);
                assert!(r.y + r.h <= 901);
            }
        }
        assert_eq!(grid_dims(1), (1, 1));
        assert_eq!(grid_dims(2), (2, 1));
        assert_eq!(grid_dims(4), (2, 2));
        assert_eq!(grid_dims(6), (3, 2));
        assert_eq!(grid_dims(9), (3, 3));
    }

    #[test]
    fn renders_part_in_all_color_modes_and_with_section() {
        let shared = compile_shared(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 12mm, 6mm);
                let bore = move(cylinder(5mm, 10mm, datum_z()), 10mm, 6mm, -2mm);
                let part = cut(block, bore);
                part.material = pla;
                emit part;
            }
            "#,
        );
        let mut sess = LoweredSession::build(&shared).expect("build session");
        let handles = vec![sess.bodies[0].handle];

        for mode in [ColorMode::Body, ColorMode::Flat, ColorMode::Plain] {
            let opts = RenderOptions {
                path: None,
                views: default_views(),
                section: None,
                color_by: mode,
                include_hardware: true,
                width: 400,
                height: 300,
                exclude: Vec::new(),
                frame: Vec::new(),
                zoom: 1.0,
            };
            let png = render_handles_to_png(&mut sess, "part", &handles, None, &opts)
                .unwrap_or_else(|e| panic!("render failed for {mode:?}: {}", e.into_py_err()));
            assert_eq!(png_ihdr_dims(&png), (400, 300));
            // Deterministic: rendering a second time yields identical PNG bytes.
            let png2 = render_handles_to_png(&mut sess, "part", &handles, None, &opts)
                .unwrap_or_else(|e| panic!("second render failed: {}", e.into_py_err()));
            assert_eq!(png, png2);
        }

        // Sectioned render differs from uncut render and keeps exact dimensions.
        let opts_uncut = RenderOptions {
            path: None,
            views: vec![named_view("iso").unwrap()],
            section: None,
            color_by: ColorMode::Body,
            include_hardware: true,
            width: 320,
            height: 240,
            exclude: Vec::new(),
            frame: Vec::new(),
            zoom: 1.0,
        };
        let opts_cut = RenderOptions {
            section: Some(parse_section_str("z=3").unwrap()),
            ..opts_uncut.clone()
        };
        let png_uncut = render_handles_to_png(&mut sess, "part", &handles, None, &opts_uncut)
            .ok()
            .unwrap();
        let png_cut = render_handles_to_png(&mut sess, "part", &handles, None, &opts_cut)
            .ok()
            .unwrap();
        assert_eq!(png_ihdr_dims(&png_cut), (320, 240));
        assert_ne!(png_uncut, png_cut);

        // Pure-CPU wireframe mode with axis-aligned section succeeds without GPU.
        let opts_wire = RenderOptions {
            path: None,
            views: default_views(),
            section: Some(parse_section_str("z=3").unwrap()),
            color_by: ColorMode::Wireframe,
            include_hardware: true,
            width: 400,
            height: 300,
            exclude: Vec::new(),
            frame: Vec::new(),
            zoom: 1.0,
        };
        let png_wire = render_handles_to_png(&mut sess, "part", &handles, None, &opts_wire)
            .ok()
            .unwrap();
        let (ww, wh) = png_ihdr_dims(&png_wire);
        assert!(ww > 0 && wh > 0);
    }
}
