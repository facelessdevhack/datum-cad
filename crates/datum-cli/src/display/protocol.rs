//! How the viewer server and its child processes talk.
//!
//! ```text
//! datum __display-build <design> --out <dir> [--early] [--deflection <mm>]
//!                       [--wrapper <file>] [--fn <part>] [--set <name>=<value>]…
//!                       [--joints <file>]
//!   --joints positions of joints, datum_core::joints::JointValues as JSON. Those of joints the
//!            design does not have are left out, and a good build names them in summary.json
//!   first    <dir>/sources.json, as soon as the source is read: it is there however the
//!            build ends
//!   --early  as soon as a body is finished, its chunk in <dir>/<name of the chunk>.chunk and
//!            then a line on stdout: an Early as JSON. In any order. It promises nothing about
//!            how the build ends
//!   exit 0   <dir>/scene.bin, <dir>/summary.json, the shapes the query child reads, and what
//!            the mounting and the motion child read
//!   exit 1   <dir>/diagnostics.json: the source was rejected. A part function that is gone or
//!            cannot be tuned any more is the source's fault too
//!   exit 2   a file cannot be read / written (stderr says which)
//!   else     it crashed (so does exit 1 without diagnostics.json)
//!
//! datum __display-query <dir>
//!   one Ask per stdin line, one Reply per stdout line, in order; ends with stdin. The viewer has
//!   two of them: one works on volumes, which can take minutes
//!
//! datum __display-mounting <dir>
//!   the same, for the one question how the scene is mounted
//!
//! datum __display-motion <dir>
//!   the same, for the questions of a drag. It keeps nothing of one: every question brings the pose
//!   it starts from
//!
//! datum __display-render <dir> --out <png> --legend <json>
//!   a RenderSpec as JSON on stdin; writes the picture and its Legend
//!   exit 0   both files are written
//!   exit 2   the spec or a file cannot be read / written (stderr says which)
//!   exit 3   the kernel could not draw it (stderr says why)
//! ```
//!
//! None of them writes anything else to stdout. All log to stderr.

use datum_core::draw::{SectionAxis, SectionSpec};
use datum_core::joints::JointName;
use datum_view_proto::{
    Answer, Camera, ChainStep, ChunkId, ColorBy, Diagnostic, NamedView, Query, QueryError, Scene,
    SectionPlane, SourceRef,
};
use serde::{Deserialize, Serialize};

/// The scene as [`datum_view_proto::encode_scene`] wrote it, with generation 0.
pub const SCENE_FILE: &str = "scene.bin";
/// The file of a body that is finished before the scene.
pub fn chunk_file(chunk: ChunkId) -> String {
    format!("{chunk}.chunk")
}
/// What the build was made from, each file as it was when it was read ([`crate::serve::Sources`]):
/// the design with everything it imports, the project file and its name registry, STEP and STL
/// files, the printer calibration, and datum itself.
pub const SOURCES_FILE: &str = "sources.json";
/// A [`Summary`].
pub const SUMMARY_FILE: &str = "summary.json";
/// A list of [`Diagnostic`]s.
pub const DIAGNOSTICS_FILE: &str = "diagnostics.json";
/// A list of [`SavedBody`]s.
pub const BODIES_FILE: &str = "bodies.json";
/// A list of what is [`Missing`].
pub const MISSING_FILE: &str = "missing.json";

/// Begins what a child writes to its log for whoever reads that. When it dies, its last words are
/// the last line without this.
pub const REMARK: &str = "note: ";

/// What was built and how, to compile it once more ([`super::mounting`]).
pub const DESIGN_FILE: &str = "design.json";
/// Which node of the scene every part, bolt, nut and spring of the assemblies is.
pub const MEMBERS_FILE: &str = "members.json";

/// What a good build reports besides its scene.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Summary {
    pub triangles: u64,
    pub faces: u64,
    /// Faces whose origin the kernel's history names exactly.
    pub faces_exact: u64,
    /// The design compiles but emits nothing.
    pub empty: bool,
    pub warnings: Vec<Diagnostic>,
    /// The joints that were given a position and are not there (any more).
    #[serde(default)]
    pub gone: Vec<JointName>,
    /// What the source gives each joint of the design, when the build was asked about joints.
    #[serde(default)]
    pub joints: Option<Vec<JointOwn>>,
}

/// One joint as the source alone has it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointOwn {
    pub name: JointName,
    pub angular: bool,
    /// Its position as [`datum_core::joints::JointValue::Position`] counts it; `None`: the source
    /// gives it none.
    pub position: Option<f64>,
    /// The position in the source, else the joint.
    pub source: Option<datum_view_proto::SourceRef>,
}

/// One exact shape beside the scene.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SavedBody {
    /// Its file in the same folder.
    pub file: String,
    /// The scene node it is.
    pub node: u32,
    /// The first node of the body it is a piece of: what the pieces of one body share is there once.
    pub piece_of: u32,
    /// Its faces are the scene's `faces[0] .. faces[1]`, in the kernel's order.
    pub faces: [u32; 2],
    /// Likewise its edges.
    pub edges: [u32; 2],
}

/// Something the design has and the scene has not; the build's warnings say why. A group's
/// faces are then not the whole group.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Missing {
    /// The part at this node was built, but could not be meshed.
    Part(u32),
    /// The bolts, nuts and springs of the assembly at this node could not be placed.
    Hardware(u32),
}

impl Missing {
    /// What it is and why it is missing, for a sentence about an answer without it.
    pub fn said(self, scene: &Scene) -> String {
        let name = |node: u32| scene.nodes.get(node as usize).map_or("?", |n| &n.name);
        match self {
            Missing::Part(part) => {
                format!("`{}`, which was built but could not be meshed", name(part))
            }
            Missing::Hardware(group) => format!(
                "the bolts, nuts and springs of `{}`, which could not be placed",
                name(group)
            ),
        }
    }
}

/// A question to a child that answers some.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ask {
    pub request: u64,
    pub query: Query,
}

/// Its answer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Reply {
    pub request: u64,
    pub result: Result<Answer, QueryError>,
    /// What the whole design has and no answer knows of.
    pub missing: Vec<Missing>,
}

/// Where one view of a picture looks from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "aim", rename_all = "snake_case")]
pub enum Aim {
    /// From `side`, seen from the model, upright ([`upright`]), framed on the nodes `fit`
    /// (empty: on everything drawn).
    Side {
        side: [f64; 3],
        fit: Vec<u32>,
    },
    Exact {
        camera: Camera,
    },
}

impl Aim {
    /// One view from `side`; without one the four views of `datum draw`, laid out as it does:
    /// the front view with the top view above it and the right view beside it.
    pub fn from_side(side: Option<[f64; 3]>, fit: Vec<u32>) -> Vec<Aim> {
        use NamedView::{Front, Iso, Right, Top};
        let sides = side.map_or_else(
            || [Top, Iso, Front, Right].map(NamedView::side).to_vec(),
            |side| vec![side],
        );
        let aim = |side| {
            let fit = fit.clone();
            Aim::Side { side, fit }
        };
        sides.into_iter().map(aim).collect()
    }
}

/// `v` as a direction that lengths and cross products can be taken of: as it is where its
/// size allows that, else scaled. `None` for zero and for numbers that are not finite.
pub fn usable(v: [f64; 3]) -> Option<[f64; 3]> {
    let most = v.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
    if !v.iter().all(|x| x.is_finite()) || most == 0.0 {
        None
    } else if (1e-3..=1e6).contains(&most) {
        Some(v)
    } else {
        Some(v.map(|x| x / most))
    }
}

/// A direction somebody typed to look from.
pub fn side_given(side: [f64; 3]) -> Result<[f64; 3], &'static str> {
    usable(side).ok_or("three finite numbers, not all zero")
}

/// The section plane at `spec` whose cut is seen from `side`: its normal points to that side. Seen
/// along the plane, neither is better: as from `iso`.
pub fn cut_towards(spec: SectionSpec, side: [f64; 3]) -> SectionPlane {
    let i = match spec.axis {
        SectionAxis::X => 0,
        SectionAxis::Y => 1,
        SectionAxis::Z => 2,
    };
    let side = usable(side).unwrap_or(side);
    let length = side.iter().map(|x| x * x).sum::<f64>().sqrt();
    let along = side[i].abs() <= 1e-6 * length;
    let sign = if along {
        NamedView::Iso.side()[i]
    } else {
        side[i].signum()
    };
    let mut normal = [0.0; 3];
    normal[i] = sign;
    SectionPlane {
        normal,
        offset: sign * spec.offset,
    }
}

/// A picture to draw.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RenderSpec {
    /// Of the whole picture, pixels.
    pub width: u32,
    pub height: u32,
    /// One view each, side by side in a grid; empty: top, iso, front and right.
    #[serde(default)]
    pub cameras: Vec<Aim>,
    #[serde(default)]
    pub color_by: ColorBy,
    /// The picture as the user sees it at the viewer instead of one that is told apart by
    /// colour: shaded, the viewer's muted colour for each part, `color_by` then has no say.
    #[serde(default)]
    pub as_viewer: bool,
    /// Material on the positive side of the plane is cut away.
    #[serde(default)]
    pub section: Option<SectionPlane>,
    /// Scene nodes to leave out, with everything below them. A construction step cannot be
    /// taken out of the solid it shaped: only whole bodies disappear.
    #[serde(default)]
    pub hidden: Vec<u32>,
}

/// What the colours of a picture mean.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Legend {
    pub color_by: ColorBy,
    /// Drawn as the viewer draws: the entries have no colours.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub as_viewer: bool,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub background: String,
    /// Where each view is in the picture, pixels from the top left.
    pub views: Vec<LegendView>,
    /// There are more things than colours: some entries have `same_color_as`.
    pub ambiguous: bool,
    /// Everything that can be seen, biggest first.
    pub entries: Vec<LegendEntry>,
    /// Parts that are hidden, behind others in every view, or [`Missing`].
    pub not_visible: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegendView {
    /// `top`, `iso`, …, or `given` for an exact camera.
    pub name: String,
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegendEntry {
    /// In plain words (`orange`); empty for a picture as the viewer draws it, `hex` too.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub color: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub hex: String,
    pub name: String,
    /// The part it belongs to; itself for a part.
    pub part: Option<String>,
    /// Its scene node.
    pub node: u32,
    /// Names from the root down to it.
    pub path: Vec<String>,
    pub source: Option<SourceRef>,
    pub chain: Vec<ChainStep>,
    /// Pixels of exactly this colour that show it, over all views.
    pub pixels: u64,
    /// Other entries drawn in the same colour, each from its part down: tell them apart by
    /// place.
    pub same_color_as: Vec<String>,
}
