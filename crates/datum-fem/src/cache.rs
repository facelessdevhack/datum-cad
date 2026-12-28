//! Content-addressed result cache. Values are the [`Analysis`] encoded with postcard
//! (floats stored bit-exact, so a cached rerun returns identical numbers).

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use sha2::{Digest, Sha256};

use crate::analysis::{Analysis, Settings};
use crate::error::FemError;
use crate::solve::Problem;
use crate::tools::Toolchain;

/// Bump when the stored format changes.
pub const CACHE_FORMAT_VERSION: u32 = 8;

/// Default size cap of a cache directory: 256 MiB.
pub const DEFAULT_CACHE_MAX_BYTES: u64 = 256 * 1024 * 1024;

/// Computed by the build script.
pub const SOURCE_HASH: &str = env!("DATUM_FEM_SOURCE_HASH");

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResultCache {
    dir: PathBuf,
    max_bytes: u64,
}

/// An opaque cache key (hex SHA-256 plus the encoded key material).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CacheKey {
    /// Lower-case hex SHA-256 of `material`; the entry's file stem.
    pub hex: String,
    material: Vec<u8>,
}

#[derive(serde::Serialize)]
struct KeyMaterial<'a> {
    format: u32,
    crate_version: &'static str,
    source_hash: &'static str,
    geometry_kind: u8,
    geometry_sha256: [u8; 32],
    case_name: &'a str,
    fixtures: Vec<(&'a str, crate::case::SelectorKey)>,
    forces: Vec<(&'a str, crate::case::SelectorKey, [u64; 3])>,
    material: &'a crate::material::Material,
    print: &'a crate::material::PrintModel,
    mesh_size: u64,
    local_sizes: Vec<([u64; 3], [u64; 3], u64)>,
    curvature: (u32, u64),
    inner_rounds: &'a [crate::mesh::InnerRound],
    element_cap: u64,
    spend_cap: bool,
    convergence: &'a crate::analysis::ConvergencePolicy,
    exclusion: &'a crate::solve::FixtureExclusion,
    reentrant_turn: u64,
    gmsh_version: &'a str,
    solver_version: &'a str,
}

#[derive(serde::Serialize)]
struct AssemblyKeyMaterial<'a> {
    format: u32,
    kind: &'static str,
    crate_version: &'static str,
    source_hash: &'static str,
    bodies: Vec<(
        &'a str,
        [u8; 32],
        &'a crate::material::Material,
        &'a crate::material::PrintModel,
    )>,
    case_name: &'a str,
    fixtures: Vec<(&'a str, crate::case::SelectorKey)>,
    forces: Vec<(&'a str, crate::case::SelectorKey, [u64; 3])>,
    interface: &'a crate::assembly::InterfaceModel,
    bonded: &'a [(usize, usize)],
    joined: &'a [(usize, usize, String)],
    fasteners: &'a [crate::assembly::Fastener],
    contact_distance: u64,
    mesh_size: u64,
    local_sizes: Vec<([u64; 3], [u64; 3], u64)>,
    curvature: (u32, u64),
    inner_rounds: &'a [crate::mesh::InnerRound],
    element_cap: u64,
    spend_cap: bool,
    convergence: &'a crate::analysis::ConvergencePolicy,
    exclusion: &'a crate::solve::FixtureExclusion,
    reentrant_turn: u64,
    gmsh_version: &'a str,
    solver_version: &'a str,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct AssemblyEntry {
    format: u32,
    key: Vec<u8>,
    analysis: crate::assembly::AssemblyAnalysis,
}

/// SHA-256 of a body's geometry and of the triangles of its surface.
fn body_digest(body: &crate::assembly::Body<'_>) -> [u8; 32] {
    let mut hash = Sha256::new();
    hash.update(body.geometry.content_bytes());
    hash.update((body.surface.len() as u64).to_le_bytes());
    for x in body.surface.iter().flatten().flatten() {
        hash.update(x.to_bits().to_le_bytes());
    }
    hash.finalize().into()
}

pub fn assembly_cache_key(
    problem: &crate::assembly::AssemblyProblem<'_>,
    settings: &Settings,
    tools: &Toolchain,
) -> CacheKey {
    let km = AssemblyKeyMaterial {
        format: CACHE_FORMAT_VERSION,
        kind: "assembly",
        crate_version: env!("CARGO_PKG_VERSION"),
        source_hash: SOURCE_HASH,
        bodies: problem
            .bodies
            .iter()
            .map(|b| (b.name, body_digest(b), b.material, b.print))
            .collect(),
        case_name: &problem.case.name,
        fixtures: problem
            .case
            .fixtures
            .iter()
            .map(|f| (f.name.as_str(), f.selector.key_material()))
            .collect(),
        forces: problem
            .case
            .forces
            .iter()
            .map(|f| {
                (
                    f.name.as_str(),
                    f.selector.key_material(),
                    f.force.map(f64::to_bits),
                )
            })
            .collect(),
        interface: &problem.interface,
        bonded: &problem.bonded,
        joined: &problem.joined,
        fasteners: &problem.fasteners,
        contact_distance: problem.contact_distance.to_bits(),
        mesh_size: settings.mesh_size.to_bits(),
        local_sizes: settings
            .local_sizes
            .iter()
            .map(|l| {
                (
                    l.min.map(f64::to_bits),
                    l.max.map(f64::to_bits),
                    l.size.to_bits(),
                )
            })
            .collect(),
        curvature: (
            settings.curvature.elements_per_turn,
            settings.curvature.min_size_fraction.to_bits(),
        ),
        inner_rounds: &settings.inner_rounds,
        element_cap: settings.limits.element_cap,
        spend_cap: settings.limits.spend_cap,
        convergence: &settings.convergence,
        exclusion: &settings.exclusion,
        reentrant_turn: crate::solve::REENTRANT_TURN_DEG.to_bits(),
        gmsh_version: &tools.gmsh.version,
        solver_version: &tools.solver_version,
    };
    let material = postcard::to_stdvec(&km).unwrap_or_default();
    let digest = Sha256::digest(&material);
    let hex = digest.iter().map(|b| format!("{b:02x}")).collect();
    CacheKey { hex, material }
}

#[derive(serde::Serialize, serde::Deserialize)]
struct Entry {
    format: u32,
    key: Vec<u8>,
    analysis: Analysis,
}

fn compact(a: &Analysis, keep_refined_fields: bool) -> Analysis {
    Analysis {
        case: a.case.clone(),
        convergence: a.convergence.clone(),
        coarse: a.coarse.without_field(),
        refined: if keep_refined_fields {
            a.refined.clone()
        } else {
            a.refined.without_field()
        },
        finer: a.finer,
        deflects_more: a.deflects_more,
        gmsh_version: a.gmsh_version.clone(),
        solver_version: a.solver_version.clone(),
        solver_work: a.solver_work.clone(),
        elapsed: a.elapsed,
        from_cache: false,
        cache_warning: None,
    }
}

pub fn cache_key(problem: &Problem<'_>, settings: &Settings, tools: &Toolchain) -> CacheKey {
    let geometry_sha256: [u8; 32] = Sha256::digest(problem.geometry.content_bytes()).into();
    let km = KeyMaterial {
        format: CACHE_FORMAT_VERSION,
        crate_version: env!("CARGO_PKG_VERSION"),
        source_hash: SOURCE_HASH,
        geometry_kind: match problem.geometry {
            crate::mesh::Geometry::Step(_) => 0,
            #[cfg(feature = "geo-script")]
            crate::mesh::Geometry::GeoScript(_) => 1,
        },
        geometry_sha256,
        case_name: &problem.case.name,
        fixtures: problem
            .case
            .fixtures
            .iter()
            .map(|f| (f.name.as_str(), f.selector.key_material()))
            .collect(),
        forces: problem
            .case
            .forces
            .iter()
            .map(|f| {
                (
                    f.name.as_str(),
                    f.selector.key_material(),
                    f.force.map(f64::to_bits),
                )
            })
            .collect(),
        material: problem.material,
        print: problem.print,
        mesh_size: settings.mesh_size.to_bits(),
        local_sizes: settings
            .local_sizes
            .iter()
            .map(|l| {
                (
                    l.min.map(f64::to_bits),
                    l.max.map(f64::to_bits),
                    l.size.to_bits(),
                )
            })
            .collect(),
        curvature: (
            settings.curvature.elements_per_turn,
            settings.curvature.min_size_fraction.to_bits(),
        ),
        inner_rounds: &settings.inner_rounds,
        element_cap: settings.limits.element_cap,
        spend_cap: settings.limits.spend_cap,
        convergence: &settings.convergence,
        exclusion: &settings.exclusion,
        reentrant_turn: crate::solve::REENTRANT_TURN_DEG.to_bits(),
        gmsh_version: &tools.gmsh.version,
        solver_version: &tools.solver_version,
    };
    // Encoding plain data into a Vec cannot fail (an empty material would be the same key for
    // every request).
    let material = postcard::to_stdvec(&km).unwrap_or_default();
    let digest = Sha256::digest(&material);
    let hex = digest.iter().map(|b| format!("{b:02x}")).collect();
    CacheKey { hex, material }
}

impl ResultCache {
    pub fn new(dir: impl Into<PathBuf>) -> ResultCache {
        ResultCache {
            dir: dir.into(),
            max_bytes: DEFAULT_CACHE_MAX_BYTES,
        }
    }

    pub fn with_max_bytes(mut self, max_bytes: u64) -> ResultCache {
        self.max_bytes = max_bytes;
        self
    }

    /// The size cap, bytes.
    pub fn max_bytes(&self) -> u64 {
        self.max_bytes
    }

    /// `$XDG_CACHE_HOME/datum/fem`, else `$HOME/.cache/datum/fem`; `None`
    /// when neither variable is set.
    pub fn default_dir() -> Option<PathBuf> {
        if let Some(x) = std::env::var_os("XDG_CACHE_HOME").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(x).join("datum").join("fem"));
        }
        std::env::var_os("HOME")
            .filter(|v| !v.is_empty())
            .map(|h| PathBuf::from(h).join(".cache").join("datum").join("fem"))
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn path(&self, key: &CacheKey) -> PathBuf {
        self.dir.join(format!("{}.bin", key.hex))
    }

    /// Load the analysis stored under `key` (with `from_cache = true`), or `None` on a miss /
    /// unreadable / foreign entry. The fields are empty unless the entry was stored with them
    /// ([`crate::Solution::has_field`]).
    pub fn load(&self, key: &CacheKey) -> Option<Analysis> {
        let path = self.path(key);
        let bytes = std::fs::read(&path).ok()?;
        let entry: Entry = postcard::from_bytes(&bytes).ok()?;
        if entry.format != CACHE_FORMAT_VERSION || entry.key != key.material {
            return None;
        }
        if let Ok(f) = std::fs::File::options().write(true).open(&path) {
            let _ = f.set_modified(SystemTime::now());
        }
        let mut analysis = entry.analysis;
        analysis.from_cache = true;
        analysis.cache_warning = None;
        Some(analysis)
    }

    pub fn store(
        &self,
        key: &CacheKey,
        analysis: &Analysis,
        keep_refined_fields: bool,
    ) -> Result<(), FemError> {
        let entry = Entry {
            format: CACHE_FORMAT_VERSION,
            key: key.material.clone(),
            analysis: compact(analysis, keep_refined_fields),
        };
        let bytes = postcard::to_stdvec(&entry).map_err(|e| FemError::Cache {
            detail: format!("encode entry: {e}"),
        })?;
        self.store_bytes(key, &bytes)
    }

    pub fn load_assembly(&self, key: &CacheKey) -> Option<crate::assembly::AssemblyAnalysis> {
        let path = self.path(key);
        let bytes = std::fs::read(&path).ok()?;
        let entry: AssemblyEntry = postcard::from_bytes(&bytes).ok()?;
        if entry.format != CACHE_FORMAT_VERSION || entry.key != key.material {
            return None;
        }
        if let Ok(f) = std::fs::File::options().write(true).open(&path) {
            let _ = f.set_modified(SystemTime::now());
        }
        let mut analysis = entry.analysis;
        analysis.from_cache = true;
        analysis.cache_warning = None;
        Some(analysis)
    }

    /// Store an assembly analysis (already compacted by the caller).
    pub fn store_assembly(
        &self,
        key: &CacheKey,
        analysis: &crate::assembly::AssemblyAnalysis,
    ) -> Result<(), FemError> {
        let entry = AssemblyEntry {
            format: CACHE_FORMAT_VERSION,
            key: key.material.clone(),
            analysis: analysis.clone(),
        };
        let bytes = postcard::to_stdvec(&entry).map_err(|e| FemError::Cache {
            detail: format!("encode entry: {e}"),
        })?;
        self.store_bytes(key, &bytes)
    }

    fn store_bytes(&self, key: &CacheKey, bytes: &[u8]) -> Result<(), FemError> {
        let err = |what: String, e: &dyn std::fmt::Display| FemError::Cache {
            detail: format!("{what}: {e}"),
        };
        if bytes.len() as u64 > self.max_bytes {
            return Err(FemError::Cache {
                detail: format!(
                    "the entry ({} bytes) is larger than the cache cap ({} bytes); not stored",
                    bytes.len(),
                    self.max_bytes
                ),
            });
        }
        std::fs::create_dir_all(&self.dir)
            .map_err(|e| err(format!("create {}", self.dir.display()), &e))?;
        let mut tmp = tempfile::Builder::new()
            .prefix(".tmp-")
            .suffix(".part")
            .tempfile_in(&self.dir)
            .map_err(|e| {
                err(
                    format!("create a temporary file in {}", self.dir.display()),
                    &e,
                )
            })?;
        tmp.write_all(bytes)
            .and_then(|()| tmp.flush())
            .map_err(|e| err(format!("write {}", tmp.path().display()), &e))?;
        let dst = self.path(key);
        tmp.persist(&dst)
            .map_err(|e| err(format!("rename into {}", dst.display()), &e.error))?;
        self.evict(&dst)
            .map_err(|e| err(format!("evict in {}", self.dir.display()), &e))
    }

    /// Total size (bytes) of the entries (`*.bin`) in the directory.
    pub fn total_bytes(&self) -> u64 {
        self.entries().iter().map(|e| e.2).sum()
    }

    /// `(modified, file name, size, path)` of every entry, sorted oldest first
    /// (ties by name).
    fn entries(&self) -> Vec<(SystemTime, String, u64, PathBuf)> {
        let Ok(rd) = std::fs::read_dir(&self.dir) else {
            return Vec::new();
        };
        let mut out: Vec<(SystemTime, String, u64, PathBuf)> = rd
            .filter_map(Result::ok)
            .filter_map(|d| {
                let path = d.path();
                let name = path.file_name()?.to_str()?.to_string();
                if !name.ends_with(".bin") {
                    return None;
                }
                let meta = d.metadata().ok()?;
                if !meta.is_file() {
                    return None;
                }
                let modified = meta.modified().unwrap_or(SystemTime::UNIX_EPOCH);
                Some((modified, name, meta.len(), path))
            })
            .collect();
        out.sort();
        out
    }

    fn evict(&self, keep: &Path) -> std::io::Result<()> {
        let entries = self.entries();
        let mut total: u64 = entries.iter().map(|e| e.2).sum();
        for (_, _, size, path) in &entries {
            if total <= self.max_bytes {
                break;
            }
            if path == keep {
                continue;
            }
            match std::fs::remove_file(path) {
                Ok(()) => total = total.saturating_sub(*size),
                // A concurrent evictor got there first.
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    total = total.saturating_sub(*size)
                }
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_hash_is_a_sha256_and_part_of_every_key() {
        use crate::assembly::{AssemblyProblem, Body, InterfaceModel};
        use crate::tools::Tool;
        assert_eq!(SOURCE_HASH.len(), 64);
        assert!(SOURCE_HASH.chars().all(|c| c.is_ascii_hexdigit()));
        let geometry = crate::Geometry::Step(Vec::new());
        let case = crate::LoadCase::new("c");
        let (material, print) = (
            crate::analysis::tests::material(),
            crate::PrintModel::solid(),
        );
        let tools = Toolchain {
            gmsh: Tool {
                kind: crate::ToolKind::Gmsh,
                path: PathBuf::new(),
                version: "g".into(),
                shared_library: true,
            },
            solver_version: "s".into(),
        };
        let settings = Settings::with_mesh_size(1.0);
        let part = Problem {
            geometry: &geometry,
            case: &case,
            material: &material,
            print: &print,
        };
        let body = Body {
            name: "b",
            geometry: &geometry,
            material: &material,
            print: &print,
            surface: &[],
        };
        let assembly = AssemblyProblem {
            bodies: vec![body, body],
            case: &case,
            interface: InterfaceModel::Tied,
            bonded: Vec::new(),
            joined: Vec::new(),
            fasteners: Vec::new(),
            contact_distance: 0.3,
        };
        for (what, key) in [
            ("a part", cache_key(&part, &settings, &tools)),
            (
                "an assembly",
                assembly_cache_key(&assembly, &settings, &tools),
            ),
        ] {
            assert!(
                key.material
                    .windows(SOURCE_HASH.len())
                    .any(|w| w == SOURCE_HASH.as_bytes()),
                "after a change of the solver, {what} would get the strength the old code computed"
            );
        }
    }

    /// The build script's digest over the files found from the manifests: of each crate its
    /// manifest, its build script and all in its folders.
    #[test]
    fn source_hash_covers_every_workspace_crate_the_solver_uses() {
        let own = Path::new(env!("CARGO_MANIFEST_DIR"))
            .canonicalize()
            .unwrap();
        let root = own.ancestors().nth(2).unwrap().to_path_buf();
        let mut crates = vec![own];
        let mut files = vec![root.join("Cargo.lock")];
        let mut next = 0;
        while let Some(dir) = crates.get(next).cloned() {
            next += 1;
            let manifest = std::fs::read_to_string(dir.join("Cargo.toml")).unwrap();
            let used = manifest.split("[dev-dependencies]").next().unwrap();
            for path in used.split("path = \"").skip(1) {
                let linked = dir.join(path.split('"').next().unwrap());
                let linked = linked.canonicalize().unwrap();
                if !crates.contains(&linked) {
                    crates.push(linked);
                }
            }
            let mut folders = vec![dir.clone()];
            while let Some(folder) = folders.pop() {
                for entry in std::fs::read_dir(folder).unwrap() {
                    let path = entry.unwrap().path();
                    if !path.is_dir() {
                        // Not an editor's copy beside the manifest.
                        let input = ["Cargo.toml", "build.rs"].map(|f| dir.join(f));
                        if path.parent() != Some(&dir) || input.contains(&path) {
                            files.push(path);
                        }
                    } else if !["tests", "benches", "examples"]
                        .map(|d| dir.join(d))
                        .contains(&path)
                    {
                        folders.push(path);
                    }
                }
            }
        }
        let mut named: Vec<(String, PathBuf)> = files
            .into_iter()
            .map(|f| {
                let name = f.strip_prefix(&root).unwrap().to_str().unwrap();
                (name.replace('\\', "/"), f)
            })
            .collect();
        named.sort();
        let mut hasher = Sha256::new();
        for (name, path) in &named {
            let bytes = std::fs::read(path).unwrap();
            for part in [name.as_bytes(), &bytes] {
                hasher.update((part.len() as u64).to_le_bytes());
                hasher.update(part);
            }
        }
        let hex: String = hasher
            .finalize()
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect();
        let names: Vec<&String> = named.iter().map(|(name, _)| name).collect();
        assert_eq!(
            hex, SOURCE_HASH,
            "a change in one of these files would leave old strength results in the cache: {names:?}"
        );
    }

    #[derive(Clone)]
    struct Request {
        geometry: crate::Geometry,
        case: crate::LoadCase,
        material: crate::Material,
        print: crate::PrintModel,
        settings: Settings,
        tools: Toolchain,
        name: &'static str,
        interface: crate::assembly::InterfaceModel,
        bonded: Vec<(usize, usize)>,
        surface: Vec<[crate::Vec3; 3]>,
        joined: Vec<(usize, usize, String)>,
        fastener: crate::assembly::Fastener,
        contact_distance: f64,
    }

    impl Request {
        fn part(&self) -> CacheKey {
            let problem = Problem {
                geometry: &self.geometry,
                case: &self.case,
                material: &self.material,
                print: &self.print,
            };
            cache_key(&problem, &self.settings, &self.tools)
        }

        fn assembly_first(&self) -> CacheKey {
            self.assembly([self, &request()])
        }

        fn assembly_second(&self) -> CacheKey {
            self.assembly([&request(), self])
        }

        fn assembly(&self, members: [&Request; 2]) -> CacheKey {
            let bodies = members.map(|r| crate::assembly::Body {
                name: r.name,
                geometry: &r.geometry,
                material: &r.material,
                print: &r.print,
                surface: &r.surface,
            });
            let problem = crate::assembly::AssemblyProblem {
                bodies: bodies.to_vec(),
                case: &self.case,
                interface: self.interface,
                bonded: self.bonded.clone(),
                joined: self.joined.clone(),
                fasteners: vec![self.fastener.clone()],
                contact_distance: self.contact_distance,
            };
            assembly_cache_key(&problem, &self.settings, &self.tools)
        }
    }

    fn request() -> Request {
        use crate::assembly::{Fastener, FastenerKind, InterfaceModel};
        let held = crate::FacetSelector::in_box([0.0; 3], [1.0; 3]);
        let pushed = crate::FacetSelector::external("top");
        Request {
            geometry: crate::Geometry::Step(vec![1, 2]),
            case: crate::LoadCase::new("case").fix("held", held).force(
                "pushed",
                pushed,
                [0.0, 0.0, -10.0],
            ),
            material: crate::analysis::tests::material(),
            print: crate::PrintModel::solid(),
            settings: Settings {
                local_sizes: vec![crate::LocalSize {
                    min: [0.0; 3],
                    max: [1.0; 3],
                    size: 0.5,
                }],
                inner_rounds: vec![crate::InnerRound {
                    body: 0,
                    radius: 0.2,
                    length: 1.0,
                    points: vec![[0.0; 3]],
                }],
                ..Settings::with_mesh_size(1.0)
            },
            tools: Toolchain {
                gmsh: crate::tools::Tool {
                    kind: crate::ToolKind::Gmsh,
                    path: PathBuf::new(),
                    version: "4.14.0".into(),
                    shared_library: true,
                },
                solver_version: "solver".into(),
            },
            name: "member",
            interface: InterfaceModel::Contact { friction: 0.3 },
            bonded: Vec::new(),
            surface: vec![[[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]],
            joined: Vec::new(),
            fastener: Fastener {
                name: "bolt".into(),
                kind: FastenerKind::Bolt {
                    head: 0,
                    base: 1,
                    stiffness: 5.0,
                    head_radius: 4.0,
                    hole_radius: 2.0,
                    head_offset: 3.0,
                },
                origin: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                engaged: 5.0,
                radius: 2.0,
                tie_tolerance: 0.3,
                preload: 100.0,
            },
            contact_distance: 0.3,
        }
    }

    type Change = (&'static str, fn(&mut Request));

    const PART_CHANGES: &[Change] = &[
        ("the geometry", |r| {
            r.geometry = crate::Geometry::Step(vec![1, 3])
        }),
        ("the case's name", |r| r.case.name.push('2')),
        ("a fixture's name", |r| r.case.fixtures[0].name.push('2')),
        ("a fixture's place", |r| {
            r.case.fixtures[0].selector =
                crate::FacetSelector::in_box([0.0; 3], [1.0, 1.0, 1.0 + f64::EPSILON]);
        }),
        ("a second fixture", |r| {
            let first = r.case.fixtures[0].clone();
            r.case.fixtures.push(first);
        }),
        ("a force's name", |r| r.case.forces[0].name.push('2')),
        ("a force's region", |r| {
            r.case.forces[0].selector = crate::FacetSelector::external("top 2");
        }),
        ("a predicate under the region's name", |r| {
            r.case.forces[0].selector = crate::FacetSelector::predicate("top", |_| true);
        }),
        ("a force's size", |r| {
            r.case.forces[0].force[2] = -10.000000000000002
        }),
        ("a force's direction", |r| r.case.forces[0].force[2] = 10.0),
        ("the material's name", |r| r.material.name.push('2')),
        ("Young's modulus", |r| r.material.youngs_modulus += 1.0),
        ("Poisson's ratio", |r| r.material.poisson_ratio += 0.01),
        ("the XY strength", |r| r.material.tensile_strength_xy += 1.0),
        ("the Z strength", |r| r.material.tensile_strength_z += 1.0),
        ("the perimeters", |r| r.print.perimeters += 1),
        ("the line width", |r| r.print.line_width += 0.1),
        ("the infill", |r| r.print.infill = 0.2),
        ("the infill exponent", |r| r.print.infill_exponent += 0.1),
        ("the build axis", |r| r.print.build_axis = [1.0, 0.0, 0.0]),
        ("the mesh size", |r| r.settings.mesh_size = 1.5),
        ("a local box", |r| r.settings.local_sizes[0].min[0] = 0.1),
        ("a local box's end", |r| {
            r.settings.local_sizes[0].max[0] = 0.9
        }),
        ("a local size", |r| r.settings.local_sizes[0].size = 0.4),
        ("the curvature elements", |r| {
            r.settings.curvature.elements_per_turn += 1;
        }),
        ("the curvature floor", |r| {
            r.settings.curvature.min_size_fraction = 0.3;
        }),
        ("the radius of a hole", |r| {
            r.settings.inner_rounds[0].radius = 0.3
        }),
        ("the place of a hole", |r| {
            r.settings.inner_rounds[0].points[0][0] = 0.1
        }),
        ("the element cap", |r| r.settings.limits.element_cap += 1),
        ("the leave to spend it", |r| {
            r.settings.limits.spend_cap = true
        }),
        ("the refinement", |r| {
            r.settings.convergence.refinement = 0.5
        }),
        ("the stress tolerance", |r| {
            r.settings.convergence.stress_tolerance = 0.2;
        }),
        ("the deflection tolerance", |r| {
            r.settings.convergence.deflection_tolerance = 0.2;
        }),
        ("the exclusion", |r| {
            r.settings.exclusion = crate::FixtureExclusion::Off;
        }),
        ("the gmsh version", |r| {
            r.tools.gmsh.version.push_str("-git")
        }),
        ("the solver", |r| r.tools.solver_version.push_str(" (CUDA)")),
    ];

    fn bolt(r: &mut Request, change: fn([&mut f64; 4])) {
        if let crate::assembly::FastenerKind::Bolt {
            stiffness,
            head_radius,
            hole_radius,
            head_offset,
            ..
        } = &mut r.fastener.kind
        {
            change([stiffness, head_radius, hole_radius, head_offset]);
        }
    }

    const ASSEMBLY_CHANGES: &[Change] = &[
        ("a member's name", |r| r.name = "member 2"),
        ("tied instead of contact", |r| {
            r.interface = crate::assembly::InterfaceModel::Tied;
        }),
        ("the friction", |r| {
            r.interface = crate::assembly::InterfaceModel::Contact { friction: 0.2 };
        }),
        ("a glued pair", |r| r.bonded.push((0, 1))),
        ("the surface", |r| r.surface[0][2][1] = 1.1),
        ("a joined pair", |r| r.joined.push((0, 1, "rest".into()))),
        ("the contact distance", |r| r.contact_distance = 0.4),
        ("the fastener's name", |r| r.fastener.name.push('2')),
        ("a screw instead of a bolt", |r| {
            r.fastener.kind = crate::assembly::FastenerKind::PrintedScrew {
                screw: 0,
                receiver: 1,
            };
        }),
        ("the bolt's stiffness", |r| {
            bolt(r, |[k, _, _, _]| *k += 1.0)
        }),
        ("the head's radius", |r| {
            bolt(r, |[_, head, _, _]| *head += 1.0)
        }),
        ("the hole's radius", |r| {
            bolt(r, |[_, _, hole, _]| *hole += 1.0)
        }),
        ("the head's place", |r| bolt(r, |[_, _, _, at]| *at += 1.0)),
        ("the fastener's place", |r| r.fastener.origin[0] = 1.0),
        ("the fastener's axis", |r| r.fastener.axis[2] = -1.0),
        ("the engaged length", |r| r.fastener.engaged += 1.0),
        ("the thread's radius", |r| r.fastener.radius += 1.0),
        ("the thread's tolerance", |r| {
            r.fastener.tie_tolerance += 0.1
        }),
        ("the preload", |r| r.fastener.preload += 1.0),
    ];

    #[test]
    fn a_change_of_any_input_is_a_new_request() {
        // A new field of these does not compile here: put it into the lists above, too.
        let Settings {
            mesh_size: _,
            local_sizes: _,
            curvature: _,
            inner_rounds: _,
            limits:
                crate::Limits {
                    element_cap: _,
                    spend_cap: _,
                    timeout: _,
                },
            convergence: _,
            exclusion: _,
        } = request().settings;
        let crate::Material {
            name: _,
            youngs_modulus: _,
            poisson_ratio: _,
            tensile_strength_xy: _,
            tensile_strength_z: _,
        } = request().material;
        let crate::PrintModel {
            perimeters: _,
            line_width: _,
            infill: _,
            infill_exponent: _,
            build_axis: _,
        } = request().print;
        let stale = |key: fn(&Request) -> CacheKey, changes: &[Change]| -> Vec<&str> {
            let unchanged = key(&request());
            assert_eq!(unchanged, key(&request()), "the same request misses");
            let same = |(_, change): &&Change| {
                let mut r = request();
                change(&mut r);
                key(&r) == unchanged
            };
            changes.iter().filter(same).map(|c| c.0).collect()
        };
        let none: [&str; 0] = [];
        assert_eq!(
            stale(Request::part, PART_CHANGES),
            none,
            "after such a change a part still gets the strength computed before it"
        );
        for (member, key) in [
            ("first", Request::assembly_first as fn(&Request) -> CacheKey),
            ("second", Request::assembly_second),
        ] {
            assert_eq!(
                stale(key, &[PART_CHANGES, ASSEMBLY_CHANGES].concat()),
                none,
                "after such a change of the {member} member an assembly still gets the strength \
                 computed before it"
            );
        }
        // More time gives no other result.
        let more_time: Change = ("", |r| r.settings.limits.timeout *= 2);
        assert_eq!(stale(Request::part, &[more_time]), [""]);
        assert_eq!(stale(Request::assembly_second, &[more_time]), [""]);
    }

    fn result(von_mises: f64) -> Analysis {
        use crate::analysis::{convergence, tests, ConvergencePolicy};
        let sol = tests::sol(von_mises, 1.0, 1.0, 0.0);
        let policy = ConvergencePolicy::default();
        Analysis {
            case: "case".into(),
            convergence: convergence(&sol, &sol, &policy, &tests::material()),
            coarse: sol.clone(),
            refined: sol,
            finer: None,
            deflects_more: false,
            gmsh_version: "4.14.0".into(),
            solver_version: "solver".into(),
            solver_work: String::new(),
            elapsed: std::time::Duration::ZERO,
            from_cache: false,
            cache_warning: None,
        }
    }

    #[test]
    fn only_a_whole_entry_of_the_same_request_is_a_hit() {
        let dir = tempfile::tempdir().unwrap();
        let cache = ResultCache::new(dir.path());
        let mut other = request();
        other.material.tensile_strength_z += 1.0;
        let (key, other) = (request().part(), other.part());
        cache.store(&key, &result(10.0), false).unwrap();
        assert!(cache.load(&key).is_some());
        let entry = std::fs::read(cache.path(&key)).unwrap();
        for part in 0..entry.len() {
            std::fs::write(cache.path(&key), &entry[..part]).unwrap();
            assert!(
                cache.load(&key).is_none(),
                "{part} of {} bytes are read as a strength result",
                entry.len()
            );
        }
        std::fs::write(cache.path(&other), &entry).unwrap();
        assert!(
            cache.load(&other).is_none(),
            "a part gets the strength of another one"
        );
        let mut old_format = entry;
        assert_eq!(u32::from(old_format[0]), CACHE_FORMAT_VERSION);
        old_format[0] -= 1;
        std::fs::write(cache.path(&key), &old_format).unwrap();
        assert!(
            cache.load(&key).is_none(),
            "an entry in the old format is read"
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_reader_that_has_an_entry_open_keeps_the_whole_old_one() {
        let dir = tempfile::tempdir().unwrap();
        let cache = ResultCache::new(dir.path());
        let key = request().part();
        cache.store(&key, &result(10.0), false).unwrap();
        // What a reader that has the entry open keeps on seeing.
        let open = dir.path().join("open");
        std::fs::hard_link(cache.path(&key), &open).unwrap();
        let before = std::fs::read(&open).unwrap();
        cache.store(&key, &result(20.0), false).unwrap();
        assert_ne!(std::fs::read(cache.path(&key)).unwrap(), before);
        assert!(
            std::fs::read(&open).unwrap() == before,
            "a run that reads the entry during the write gets half a result"
        );
    }
}
