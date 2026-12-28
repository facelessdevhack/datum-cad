//! Load cases: fixtures and forces on boundary facets picked by selectors.

use std::fmt;
use std::sync::Arc;

use crate::error::{FemError, RegionKind};
use crate::geom::{norm, Vec3};
use crate::mesh::{BoundaryFacet, TetMesh};

/// Largest fraction of a force region's load that may sit on fixed nodes (5 %).
pub const MAX_FIXTURE_SHARE: f64 = 0.05;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FacetGeometry {
    /// Corner positions, counter-clockwise seen from outside, mm.
    pub corners: [Vec3; 3],
    /// Centroid, mm.
    pub centroid: Vec3,
    /// Outward unit normal.
    pub normal: Vec3,
    /// Area, mm².
    pub area: f64,
}

pub type FacetPredicate = Arc<dyn Fn(&FacetGeometry) -> bool + Send + Sync>;

/// Selects the facets of [`FacetSelector::External`] regions.
///
/// Pass it to [`crate::Engine::analyze_with`] / [`crate::Engine::solve_with`].
pub trait FacetClassifier {
    /// For every boundary facet in `facets` (in order), whether the region
    /// named by `key` selects it: exactly `facets.len()` flags. Called once per selector and
    /// mesh level, not at all on a cache hit. Must be deterministic. An `Err` carries a one-line
    /// reason and becomes [`FemError::SelectorFailed`] (the analysis could not be measured).
    fn classify(&mut self, key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String>;
}

/// The classifier used when none is supplied ([`crate::Engine::analyze`]):
/// every [`FacetSelector::External`] selector fails with
/// [`FemError::SelectorFailed`].
#[derive(Debug, Clone, Copy, Default)]
pub struct NoClassifier;

impl FacetClassifier for NoClassifier {
    fn classify(&mut self, key: &str, _facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        Err(format!(
            "no facet classifier was supplied for the external selector `{key}` \
             (use Engine::analyze_with)"
        ))
    }
}

#[derive(Clone)]
pub enum FacetSelector {
    /// Facets whose centroid lies in the axis-aligned box `[min, max]`
    /// (inclusive on every side), mm.
    Box {
        /// Lower corner, mm.
        min: Vec3,
        /// Upper corner, mm.
        max: Vec3,
    },
    Predicate {
        /// Stable identity of the predicate for the result cache (e.g. a hash
        /// of the region solid's STEP bytes). It must change whenever the
        /// predicate's answers could change, or a cached result goes stale.
        /// Also used in messages.
        key: String,
        test: FacetPredicate,
    },
    /// Facets the analysis's [`FacetClassifier`] selects for `key`.
    External {
        /// Stable identity of the region AND of the classification rule, for
        /// the result cache (e.g. a hash of the region solid's STEP bytes plus
        /// the tolerance): it must change whenever the classifier's answers
        /// could change, or a cached result goes stale. Also what the
        /// classifier is asked about, and used in messages.
        key: String,
    },
}

impl FacetSelector {
    pub fn in_box(min: Vec3, max: Vec3) -> FacetSelector {
        FacetSelector::Box { min, max }
    }

    pub fn predicate(
        key: impl Into<String>,
        test: impl Fn(&FacetGeometry) -> bool + Send + Sync + 'static,
    ) -> FacetSelector {
        FacetSelector::Predicate {
            key: key.into(),
            test: Arc::new(test),
        }
    }

    pub fn external(key: impl Into<String>) -> FacetSelector {
        FacetSelector::External { key: key.into() }
    }

    /// Indices of the facets this selector picks (ascending).
    fn select(
        &self,
        geo: &[FacetGeometry],
        classifier: &mut dyn FacetClassifier,
        name: &str,
        kind: RegionKind,
    ) -> Result<Vec<usize>, FemError> {
        let in_box = |f: &FacetGeometry, min: &Vec3, max: &Vec3| {
            (0..3).all(|k| f.centroid[k] >= min[k] && f.centroid[k] <= max[k])
        };
        match self {
            FacetSelector::Box { min, max } => Ok((0..geo.len())
                .filter(|&i| in_box(&geo[i], min, max))
                .collect()),
            FacetSelector::Predicate { test, .. } => {
                Ok((0..geo.len()).filter(|&i| test(&geo[i])).collect())
            }
            FacetSelector::External { key } => {
                let failed = |detail: String| FemError::SelectorFailed {
                    kind,
                    name: name.to_string(),
                    detail,
                };
                let mask = classifier.classify(key, geo).map_err(failed)?;
                if mask.len() != geo.len() {
                    return Err(failed(format!(
                        "the classifier returned {} flags for {} facets",
                        mask.len(),
                        geo.len()
                    )));
                }
                Ok(mask
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &m)| m.then_some(i))
                    .collect())
            }
        }
    }

    pub(crate) fn key_material(&self) -> SelectorKey {
        match self {
            FacetSelector::Box { min, max } => SelectorKey::Box {
                min: min.map(f64::to_bits),
                max: max.map(f64::to_bits),
            },
            FacetSelector::Predicate { key, .. } => SelectorKey::Predicate(key.clone()),
            FacetSelector::External { key } => SelectorKey::External(key.clone()),
        }
    }
}

impl fmt::Debug for FacetSelector {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FacetSelector::Box { min, max } => f
                .debug_struct("Box")
                .field("min", min)
                .field("max", max)
                .finish(),
            FacetSelector::Predicate { key, .. } => f
                .debug_struct("Predicate")
                .field("key", key)
                .finish_non_exhaustive(),
            FacetSelector::External { key } => {
                f.debug_struct("External").field("key", key).finish()
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum SelectorKey {
    Box { min: [u64; 3], max: [u64; 3] },
    Predicate(String),
    External(String),
}

/// All degrees of freedom of the selected facets' nodes are fixed.
#[derive(Debug, Clone)]
pub struct Fixture {
    pub name: String,
    pub selector: FacetSelector,
}

#[derive(Debug, Clone)]
pub struct ForceLoad {
    pub name: String,
    pub selector: FacetSelector,
    /// Total force vector, N (part frame), spread over the selected facets by area.
    pub force: Vec3,
}

#[derive(Debug, Clone, Default)]
pub struct LoadCase {
    pub name: String,
    /// At least one, else [`FemError::NoFixture`].
    pub fixtures: Vec<Fixture>,
    /// At least one with a nonzero vector, else [`FemError::NoLoad`].
    pub forces: Vec<ForceLoad>,
}

impl LoadCase {
    pub fn new(name: impl Into<String>) -> LoadCase {
        LoadCase {
            name: name.into(),
            fixtures: Vec::new(),
            forces: Vec::new(),
        }
    }

    pub fn fix(mut self, name: impl Into<String>, selector: FacetSelector) -> LoadCase {
        self.fixtures.push(Fixture {
            name: name.into(),
            selector,
        });
        self
    }

    /// Add a force (total vector in N).
    pub fn force(
        mut self,
        name: impl Into<String>,
        selector: FacetSelector,
        force: Vec3,
    ) -> LoadCase {
        self.forces.push(ForceLoad {
            name: name.into(),
            selector,
            force,
        });
        self
    }
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FixtureReport {
    pub name: String,
    pub facets: usize,
    /// Fixed nodes (corner + mid-edge).
    pub nodes: usize,
    /// Selected area, mm².
    pub area: f64,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ForceReport {
    pub name: String,
    pub facets: usize,
    /// Selected area, mm².
    pub area: f64,
    /// The requested total force, N.
    pub requested: Vec3,
    /// The force applied to the structure, N.
    pub applied: Vec3,
    /// Fraction of the region's consistent load that sat on fixed nodes and
    /// was redistributed to the free ones (`≤ MAX_FIXTURE_SHARE`).
    pub fixture_share: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct ResolvedCase {
    /// Per node: fixed in all DOF.
    pub fixed: Vec<bool>,
    /// Indices (into the boundary-facet list) of fixture facets.
    pub fixture_facets: Vec<usize>,
    /// Nonzero nodal loads on free nodes, ascending node index, N.
    pub nodal_forces: Vec<(u32, Vec3)>,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
    /// Per region (the fixtures in case order, then the forces): its selected facets (indices into
    /// the boundary-facet list).
    pub selections: Vec<Vec<usize>>,
}

pub(crate) fn facet_geometry(mesh: &TetMesh, f: &BoundaryFacet) -> FacetGeometry {
    let p = |i: u32| mesh.nodes[i as usize];
    FacetGeometry {
        corners: [p(f.nodes[0]), p(f.nodes[1]), p(f.nodes[2])],
        centroid: f.centroid,
        normal: f.normal,
        area: f.area,
    }
}

fn check_vec(name: &str, v: Vec3) -> Result<(), FemError> {
    if v.iter().all(|c| c.is_finite()) {
        Ok(())
    } else {
        Err(FemError::invalid(format!(
            "force `{name}` has a non-finite component {v:?}"
        )))
    }
}

pub(crate) fn precheck(case: &LoadCase) -> Result<(), FemError> {
    if case.fixtures.is_empty() {
        return Err(FemError::NoFixture);
    }
    for f in &case.forces {
        check_vec(&f.name, f.force)?;
    }
    if !case.forces.iter().any(|f| norm(f.force) > 0.0) {
        return Err(FemError::NoLoad);
    }
    if let Some(f) = case
        .fixtures
        .iter()
        .find(|f| matches!(&f.selector, FacetSelector::Box { min, max } if !box_ok(min, max)))
    {
        return Err(FemError::invalid(format!(
            "fixture `{}` has a malformed box",
            f.name
        )));
    }
    if let Some(f) = case
        .forces
        .iter()
        .find(|f| matches!(&f.selector, FacetSelector::Box { min, max } if !box_ok(min, max)))
    {
        return Err(FemError::invalid(format!(
            "force `{}` has a malformed box",
            f.name
        )));
    }
    Ok(())
}

fn box_ok(min: &Vec3, max: &Vec3) -> bool {
    (0..3).all(|k| min[k].is_finite() && max[k].is_finite() && min[k] <= max[k])
}

pub(crate) fn resolve(
    case: &LoadCase,
    mesh: &TetMesh,
    facets: &[BoundaryFacet],
    classifier: &mut dyn FacetClassifier,
) -> Result<ResolvedCase, FemError> {
    resolve_with(case, mesh, facets, classifier, true)
}

/// `piece_fixtures`: every connected mesh piece needs a fixture.
pub(crate) fn resolve_with(
    case: &LoadCase,
    mesh: &TetMesh,
    facets: &[BoundaryFacet],
    classifier: &mut dyn FacetClassifier,
    piece_fixtures: bool,
) -> Result<ResolvedCase, FemError> {
    precheck(case)?;
    let geo: Vec<FacetGeometry> = facets.iter().map(|f| facet_geometry(mesh, f)).collect();

    let mut fixed = vec![false; mesh.nodes.len()];
    let mut fixture_facets = Vec::new();
    let mut fixtures = Vec::new();
    let mut selections = Vec::with_capacity(case.fixtures.len() + case.forces.len());
    for fx in &case.fixtures {
        let sel = fx
            .selector
            .select(&geo, classifier, &fx.name, RegionKind::Fixture)?;
        if sel.is_empty() {
            return Err(FemError::EmptySelection {
                kind: RegionKind::Fixture,
                name: fx.name.clone(),
            });
        }
        let mut nodes: Vec<u32> = sel.iter().flat_map(|&i| facets[i].nodes).collect();
        nodes.sort_unstable();
        nodes.dedup();
        for &n in &nodes {
            fixed[n as usize] = true;
        }
        fixtures.push(FixtureReport {
            name: fx.name.clone(),
            facets: sel.len(),
            nodes: nodes.len(),
            area: sel.iter().map(|&i| facets[i].area).sum(),
        });
        fixture_facets.extend(sel.iter().copied());
        selections.push(sel);
    }
    fixture_facets.sort_unstable();
    fixture_facets.dedup();

    let (labels, n_comp) = if piece_fixtures {
        mesh.node_components()
    } else {
        (Vec::new(), 0)
    };
    let mut comp_fixed = vec![false; n_comp];
    for (n, &is_fixed) in fixed.iter().enumerate() {
        if is_fixed && labels.get(n).is_some_and(|&l| l != usize::MAX) {
            comp_fixed[labels[n]] = true;
        }
    }
    if let Some(c) = comp_fixed.iter().position(|&f| !f) {
        let first = labels.iter().position(|&l| l == c).unwrap_or(0);
        let elements = mesh
            .elements
            .iter()
            .filter(|el| labels[el[0] as usize] == c)
            .count();
        return Err(FemError::Unconstrained {
            component: c,
            elements,
            location: mesh.nodes[first],
        });
    }

    let mut loads = vec![[0.0f64; 3]; mesh.nodes.len()];
    let mut forces = Vec::new();
    for fl in &case.forces {
        let sel = fl
            .selector
            .select(&geo, classifier, &fl.name, RegionKind::Force)?;
        if sel.is_empty() {
            return Err(FemError::EmptySelection {
                kind: RegionKind::Force,
                name: fl.name.clone(),
            });
        }
        let area: f64 = sel.iter().map(|&i| facets[i].area).sum();
        if area.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return Err(FemError::invalid(format!(
                "force region `{}` has zero area",
                fl.name
            )));
        }
        let free_weight: f64 = sel
            .iter()
            .map(|&i| {
                let f = &facets[i];
                f.nodes[3..6]
                    .iter()
                    .filter(|&&n| !fixed[n as usize])
                    .count() as f64
                    * f.area
                    / 3.0
            })
            .sum();
        let free_fraction = free_weight / area;
        if norm(fl.force) > 0.0 && free_fraction < 1.0 - MAX_FIXTURE_SHARE {
            return Err(FemError::LoadAbsorbedByFixture {
                name: fl.name.clone(),
                applied_fraction: free_fraction,
            });
        }
        let t = [
            fl.force[0] / free_weight,
            fl.force[1] / free_weight,
            fl.force[2] / free_weight,
        ];
        let mut applied = [0.0; 3];
        for &i in &sel {
            let f = &facets[i];
            let share = f.area / 3.0;
            for &n in &f.nodes[3..6] {
                if !fixed[n as usize] {
                    for k in 0..3 {
                        loads[n as usize][k] += t[k] * share;
                        applied[k] += t[k] * share;
                    }
                }
            }
        }
        forces.push(ForceReport {
            name: fl.name.clone(),
            facets: sel.len(),
            area,
            requested: fl.force,
            applied,
            fixture_share: 1.0 - free_fraction,
        });
        selections.push(sel);
    }
    let nodal_forces = loads
        .into_iter()
        .enumerate()
        .filter(|(_, f)| f.iter().any(|c| *c != 0.0))
        .map(|(n, f)| (n as u32, f))
        .collect();
    Ok(ResolvedCase {
        fixed,
        fixture_facets,
        nodal_forces,
        fixtures,
        forces,
        selections,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{cross, scale, sub};

    /// The nodal loads do the work of a uniform traction F / area on every quadratic
    /// displacement; `dA` integrals over a triangle in closed form.
    #[test]
    fn a_force_on_a_region_loads_it_like_a_uniform_traction() {
        let tet = |at: Vec3| {
            let c: [Vec3; 4] = [[0.0; 3], [4.0, 0.0, 0.0], [1.0, 3.0, 0.0], [0.5, 1.0, 5.0]]
                .map(|p| [p[0] + at[0], p[1] + at[1], p[2] + at[2]]);
            let mid = |(i, j): (usize, usize)| [0, 1, 2].map(|d| (c[i][d] + c[j][d]) / 2.0);
            let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)].map(mid);
            c.into_iter().chain(edges)
        };
        // The first piece is loaded on two of its faces, the second one is clamped.
        let mesh = TetMesh {
            nodes: tet([0.0; 3]).chain(tet([20.0, 0.0, 0.0])).collect(),
            elements: vec![
                std::array::from_fn(|i| i as u32),
                std::array::from_fn(|i| i as u32 + 10),
            ],
        };
        let force = [30.0, -7.0, 11.0];
        let loaded = |f: &FacetGeometry| f.centroid[0] < 10.0 && f.normal[1] < 0.1;
        let case = LoadCase::new("press")
            .fix(
                "clamp",
                FacetSelector::predicate("second", |f| f.centroid[0] > 10.0),
            )
            .force("press", FacetSelector::predicate("faces", loaded), force);
        let facets = mesh.boundary_facets();
        let faces: Vec<[Vec3; 3]> = facets
            .iter()
            .map(|f| facet_geometry(&mesh, f))
            .filter(loaded)
            .map(|f| f.corners)
            .collect();
        let area = |[a, b, c]: [Vec3; 3]| norm(cross(sub(b, a), sub(c, a))) / 2.0;
        let total: f64 = faces.iter().map(|&t| area(t)).sum();
        assert_eq!(faces.len(), 2);
        assert!((area(faces[0]) - area(faces[1])).abs() > 1.0);
        let resolved = resolve_with(&case, &mesh, &facets, &mut NoClassifier, false).unwrap();
        let traction = scale(force, 1.0 / total);
        // Displacements 1, x_i and x_i x_j, along each axis `d`.
        let along = |p: Vec3, i: usize| if i == 3 { 1.0 } else { p[i] };
        for d in 0..3 {
            for i in 0..4 {
                for j in i..4 {
                    let nodal: f64 = resolved
                        .nodal_forces
                        .iter()
                        .map(|&(n, f)| {
                            let p = mesh.nodes[n as usize];
                            f[d] * along(p, i) * along(p, j)
                        })
                        .sum();
                    let exact: f64 = faces
                        .iter()
                        .map(|&t| {
                            let sum = |k| t.iter().map(|&p| along(p, k)).sum::<f64>();
                            let both: f64 = t.iter().map(|&p| along(p, i) * along(p, j)).sum();
                            area(t) / 12.0 * (sum(i) * sum(j) + both) * traction[d]
                        })
                        .sum();
                    assert!(
                        (nodal - exact).abs() < 1e-9 * exact.abs().max(1.0),
                        "a force of {force:?} N acts with the wrong size or at the wrong place: \
                     {nodal} instead of {exact} for displacement {i}{j} along axis {d}"
                    );
                }
            }
        }
    }
}
