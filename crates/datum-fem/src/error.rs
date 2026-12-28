//! The integrating layer (datum-core / datum-cli) maps each variant of [`FemError`] to a localized
//! E-code.
//!
//! Mapping guidance for the integrator:
//!
//! | variant | meaning for an obligation |
//! |---|---|
//! | [`FemError::ToolNotFound`], [`FemError::ToolUnusable`], [`FemError::Timeout`], [`FemError::ElementCapExceeded`], [`FemError::MeshFailed`], [`FemError::SolverFailed`], [`FemError::Io`], [`FemError::Parse`], [`FemError::Cache`], [`FemError::Export`], [`FemError::SelectorFailed`] | INDETERMINATE (exit 3): the check could not be measured; not a source bug |
//! | [`FemError::InvalidInput`], [`FemError::EmptySelection`], [`FemError::NoFixture`], [`FemError::NoLoad`], [`FemError::LoadAbsorbedByFixture`], [`FemError::Unconstrained`], [`FemError::ExclusionCoversModel`] | a defect of the load case / settings the source supplied: a source-level error |

use std::fmt;
use std::path::PathBuf;
use std::time::Duration;

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum ToolKind {
    /// The Gmsh mesher, overridable with `DATUM_GMSH_LIBRARY` or `DATUM_GMSH`.
    Gmsh,
}

impl ToolKind {
    pub fn program(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "gmsh",
        }
    }

    pub fn env_var(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "DATUM_GMSH",
        }
    }

    pub fn apt_package(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "libgmsh-dev",
        }
    }
}

impl fmt::Display for ToolKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.program())
    }
}

pub const INSTALL_HINT: &str = "install the Gmsh shared library: `apt install libgmsh-dev` \
(or use the datum-tight-fem docker image), or set DATUM_GMSH_LIBRARY to its file path";

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Stage {
    VersionProbe,
    Mesh,
    Solve,
}

impl fmt::Display for Stage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Stage::VersionProbe => "version probe",
            Stage::Mesh => "gmsh meshing",
            Stage::Solve => "structural solve",
        })
    }
}

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum RegionKind {
    Fixture,
    Force,
}

impl fmt::Display for RegionKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            RegionKind::Fixture => "fixture",
            RegionKind::Force => "force",
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum FemError {
    /// `searched` identifies the shared-library search or explicit override. See [`INSTALL_HINT`].
    ToolNotFound {
        tool: ToolKind,
        searched: String,
        hint: &'static str,
    },
    ToolUnusable {
        tool: ToolKind,
        path: PathBuf,
        detail: String,
    },
    /// A subprocess exceeded its wall-clock limit and was killed (A4).
    Timeout {
        stage: Stage,
        limit: Duration,
    },
    /// The mesh has (or, before meshing, is estimated to have) more
    /// tetrahedra than the configured cap (A4).
    ElementCapExceeded {
        count: u64,
        cap: u64,
        /// `true` when `count` is the pre-mesh estimate from the solid volume
        /// (gmsh never ran the 3D mesher), `false` when it was counted.
        estimated: bool,
    },
    /// gmsh failed or produced no usable second-order tetrahedra.
    MeshFailed {
        detail: String,
    },
    /// structural solver failed (input error, singular system, non-positive Jacobian…).
    SolverFailed {
        detail: String,
    },
    Parse {
        file: String,
        detail: String,
    },
    Io {
        context: String,
        detail: String,
    },
    /// An input value is out of range (non-finite force, mesh size ≤ 0,
    /// infill outside 0..=1, a non-unit build axis, …).
    InvalidInput {
        what: String,
    },
    /// A [`crate::FacetSelector::External`] selector could not be answered:
    /// the [`crate::FacetClassifier`] failed (or none was supplied, or it
    /// returned the wrong number of flags).
    SelectorFailed {
        kind: RegionKind,
        name: String,
        detail: String,
    },
    /// A fixture or force selector selected zero boundary facets.
    EmptySelection {
        kind: RegionKind,
        name: String,
    },
    NoFixture,
    /// The load case has no force with a nonzero vector (the result would be a
    /// trivially zero stress field).
    NoLoad,
    /// More than [`crate::case::MAX_FIXTURE_SHARE`] (5 %) of a force
    /// region's load sits on fixed nodes, where the structure never feels it.
    LoadAbsorbedByFixture {
        name: String,
        /// Fraction of the requested force that reached free nodes (0..=1).
        applied_fraction: f64,
    },
    /// A connected piece of the mesh has no fixture: a rigid-body mode, the
    /// solve would be singular.
    Unconstrained {
        /// Index of the unconstrained connected component (ordered by lowest node index).
        component: usize,
        elements: usize,
        /// A point inside it (its first node), mm.
        location: [f64; 3],
    },
    /// The fixture exclusion zone (stresses next to an idealized clamp are not
    /// evaluated) covers every node, so no stress could be evaluated.
    ExclusionCoversModel {
        /// The exclusion distance used, mm.
        distance: f64,
    },
    Cache {
        detail: String,
    },
    /// An assembly's fastener cannot be modelled on the mesh: no thread surface in its
    /// thread zone, a printed screw that touches no other member at or before its hole
    /// entry (it floats), no head-bearing or thread-engagement face for a bolt. A defect
    /// of the supplied case (the fastener's geometry), not a measurement failure.
    Fastener {
        name: String,
        detail: String,
    },
    /// An assembly's CONTACT solve did not converge (structural solver cut the increment back
    /// until it gave up). INDETERMINATE.
    ContactNotConverged {
        detail: String,
    },
    /// A fastener's preload (a contact case, a nonzero target) could not be applied or
    /// its force not measured on a mesh level (INDETERMINATE).
    PreloadNotApplied {
        name: String,
        detail: String,
        /// The mesh size of the level that could not apply it, mm.
        mesh_size: f64,
    },
    /// A mesh does not have a joint of the assembly as large as the geometry has it.
    JointUnderResolved {
        /// Which joint, for a message.
        joint: String,
        /// Its area in the geometry, mm²; `None` for a fastener.
        exact_area: Option<f64>,
        /// Its area on the mesh, mm².
        found_area: f64,
        /// Its centre, mm.
        location: [f64; 3],
        /// The element size there, mm.
        mesh_size: f64,
        /// The element size it needs, mm.
        needed: f64,
        /// Where to mesh finer, for this and every other such joint. Empty: the elements for a
        /// joint this long are left to the caller's mesh size.
        refine: Vec<crate::mesh::LocalSize>,
    },
    /// A connector joins two bodies that face each other nowhere within the contact distance.
    JointOutOfReach {
        /// The names of the two bodies.
        bodies: [String; 2],
        /// The connector.
        by: String,
        /// The contact distance, mm.
        contact_distance: f64,
    },
    Export {
        detail: String,
    },
}

impl FemError {
    /// `true` for the variants that mean "could not measure" (map to
    /// INDETERMINATE / exit 3), `false` for defects of the supplied case.
    pub fn is_indeterminate(&self) -> bool {
        matches!(
            self,
            FemError::ToolNotFound { .. }
                | FemError::ToolUnusable { .. }
                | FemError::Timeout { .. }
                | FemError::ElementCapExceeded { .. }
                | FemError::MeshFailed { .. }
                | FemError::SolverFailed { .. }
                | FemError::Parse { .. }
                | FemError::Io { .. }
                | FemError::Cache { .. }
                | FemError::Export { .. }
                | FemError::SelectorFailed { .. }
                | FemError::ContactNotConverged { .. }
                | FemError::PreloadNotApplied { .. }
                | FemError::JointUnderResolved { .. }
                | FemError::JointOutOfReach { .. }
        )
    }

    pub(crate) fn io(context: impl Into<String>, err: impl fmt::Display) -> FemError {
        FemError::Io {
            context: context.into(),
            detail: err.to_string(),
        }
    }

    pub(crate) fn parse(file: impl Into<String>, detail: impl Into<String>) -> FemError {
        FemError::Parse {
            file: file.into(),
            detail: detail.into(),
        }
    }

    pub(crate) fn invalid(what: impl Into<String>) -> FemError {
        FemError::InvalidInput { what: what.into() }
    }
}

fn fmt_point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3}) mm", p[0], p[1], p[2])
}

impl fmt::Display for FemError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FemError::ToolNotFound {
                tool,
                searched,
                hint,
            } => write!(
                f,
                "FEM tool `{tool}` not found (looked in {searched}); {hint}"
            ),
            FemError::ToolUnusable { tool, path, detail } => write!(
                f,
                "FEM tool `{tool}` at {} is not usable: {detail}; {INSTALL_HINT}",
                path.display()
            ),
            FemError::Timeout { stage, limit } => write!(
                f,
                "{stage} exceeded its wall-clock limit of {:.1} s and was killed \
                 (coarsen the mesh or raise the limit)",
                limit.as_secs_f64()
            ),
            FemError::ElementCapExceeded {
                count,
                cap,
                estimated,
            } => {
                if *estimated {
                    write!(
                        f,
                        "mesh would have about {count} tetrahedra (estimated from the solid volume), \
                         over the cap of {cap}; use a larger mesh size"
                    )
                } else {
                    write!(
                        f,
                        "mesh has {count} tetrahedra, over the cap of {cap}; use a larger mesh size"
                    )
                }
            }
            FemError::MeshFailed { detail } => write!(f, "gmsh meshing failed: {detail}"),
            FemError::SolverFailed { detail } => write!(f, "structural solve failed: {detail}"),
            FemError::Parse { file, detail } => write!(f, "could not parse {file}: {detail}"),
            FemError::Io { context, detail } => write!(f, "{context}: {detail}"),
            FemError::InvalidInput { what } => write!(f, "invalid FEM input: {what}"),
            FemError::SelectorFailed { kind, name, detail } => write!(
                f,
                "{kind} region `{name}`: facet selection failed: {detail}"
            ),
            FemError::EmptySelection { kind, name } => write!(
                f,
                "{kind} region `{name}` selects no boundary facet of the meshed part \
                 (a load case on nothing would report a false ~0 MPa)"
            ),
            FemError::NoFixture => f.write_str(
                "load case has no fixture: an unsupported part has rigid-body motion and no stress answer",
            ),
            FemError::NoLoad => f.write_str(
                "load case has no nonzero force: the stress would be trivially zero (a false PASS)",
            ),
            FemError::LoadAbsorbedByFixture {
                name,
                applied_fraction,
            } => write!(
                f,
                "force region `{name}` overlaps a fixture: {:.1} % of its load would sit on fixed nodes \
                 (at most 5 % is redistributed); move the load off the support",
                (1.0 - applied_fraction) * 100.0
            ),
            FemError::Unconstrained {
                component,
                elements,
                location,
            } => write!(
                f,
                "mesh piece #{component} ({elements} tetrahedra, near {}) has no fixture: \
                 it can move as a rigid body",
                fmt_point(location)
            ),
            FemError::ExclusionCoversModel { distance } => write!(
                f,
                "the fixture exclusion zone ({distance:.3} mm) covers the whole part, so no stress \
                 could be evaluated; use a smaller mesh size"
            ),
            FemError::Cache { detail } => write!(f, "FEM result cache: {detail}"),
            FemError::Export { detail } => write!(f, "VTU export failed: {detail}"),
            FemError::Fastener { name, detail } => {
                write!(f, "fastener `{name}` cannot be modelled: {detail}")
            }
            FemError::ContactNotConverged { detail } => write!(
                f,
                "the assembly's contact solve did not converge ({detail}): a member held only \
                 by contact can slide or lift off; hold it by a screw / bolt, or analyse the \
                 tied upper bound (`tied()`)"
            ),
            FemError::PreloadNotApplied {
                name,
                detail,
                mesh_size,
            } => write!(
                f,
                "fastener `{name}`: its preload could not be applied at h = {mesh_size:.3} mm: \
                 {detail}"
            ),
            FemError::JointUnderResolved {
                joint,
                exact_area,
                found_area,
                location,
                mesh_size,
                ..
            } => {
                write!(f, "{joint} near {}: the mesh has {found_area:.3} mm²", fmt_point(location))?;
                if let Some(exact) = exact_area {
                    write!(f, " of its {exact:.3} mm²")?;
                }
                write!(f, " at elements of {mesh_size:.3} mm")
            }
            FemError::JointOutOfReach {
                bodies: [a, b],
                by,
                contact_distance,
            } => write!(
                f,
                "the design joins `{a}` and `{b}` ({by}), but no faces of them face each other \
                 within {contact_distance:.3} mm"
            ),
        }
    }
}

impl std::error::Error for FemError {}
