//! Content-addressed result cache.
//!
//! Key = SHA-256 over a canonical binary encoding (postcard) of: the cache
//! format version, this crate's version, a build-time SHA-256 of this
//! crate's source ([`SOURCE_HASH`]), the geometry bytes' SHA-256, the
//! load case (names, selector boxes as exact float bits, predicate / external
//! keys, force vectors as exact bits), the material, the print model, the
//! analysis settings except the timeout (local refinement boxes included), and
//! the Gmsh version and numerical backend identity. Values are the [`Analysis`] encoded with postcard
//! (floats stored bit-exact, so a cached rerun returns identical numbers).
//!
//! ## Compact entries, bounded size
//!
//! An entry stores every reported number but NOT the per-node fields (a full
//! entry of both meshes is megabytes to hundreds of megabytes): the fields are
//! dropped from both levels unless the caller asks for them
//! ([`crate::Engine::cache_fields`], e.g. for a VTU export), and then only the
//! refined level's are kept. The directory is capped at
//! [`ResultCache::max_bytes`] ([`DEFAULT_CACHE_MAX_BYTES`]): after each store
//! the least recently used entries (file modification time, refreshed on
//! every hit; ties by file name — deterministic) are deleted until the total
//! fits. An entry larger than the cap is not stored.
//!
//! ## Failure handling
//!
//! A missing, unreadable or foreign entry is a cache miss (recompute). A
//! failed write is [`FemError::Cache`], which [`crate::Engine::analyze`]
//! reports as [`crate::Analysis::cache_warning`] — storing is best effort and
//! never discards a finished result. Entries are written to a uniquely named
//! temporary file in the cache directory and atomically renamed into place
//! (`tempfile::NamedTempFile::persist`), so readers never see a partial entry
//! and concurrent writers (threads or processes) never share a temp file; the
//! temporary file is deleted on every error path.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use sha2::{Digest, Sha256};

use crate::analysis::{Analysis, Settings};
use crate::error::FemError;
use crate::solve::Problem;
use crate::tools::Toolchain;

/// Bump when the stored format changes.
pub const CACHE_FORMAT_VERSION: u32 = 6;

/// Default size cap of a cache directory: 256 MiB.
pub const DEFAULT_CACHE_MAX_BYTES: u64 = 256 * 1024 * 1024;

/// SHA-256 of datum-fem, the GPU adapter and the embedded solver sources,
/// computed by the build script. Part of every cache key, so any change to
/// the code that produces results invalidates cached results.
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
    element_cap: u64,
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
    fasteners: &'a [crate::assembly::Fastener],
    contact_distance: u64,
    mesh_size: u64,
    local_sizes: Vec<([u64; 3], [u64; 3], u64)>,
    curvature: (u32, u64),
    element_cap: u64,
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

/// The cache key of an assembly analysis request (see the module docs; every body's
/// geometry, material and print model, the interface model, bonds, fasteners and the
/// contact distance on top of the single-part key's case and settings).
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
            .map(|b| {
                (
                    b.name,
                    Sha256::digest(b.geometry.content_bytes()).into(),
                    b.material,
                    b.print,
                )
            })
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
        element_cap: settings.limits.element_cap,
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

/// `a` as stored: both levels without fields, unless `keep_refined_fields`
/// (then the refined level keeps its fields).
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
        element_cap: settings.limits.element_cap,
        convergence: &settings.convergence,
        exclusion: &settings.exclusion,
        reentrant_turn: crate::solve::REENTRANT_TURN_DEG.to_bits(),
        gmsh_version: &tools.gmsh.version,
        solver_version: &tools.solver_version,
    };
    // Encoding plain data into a Vec cannot fail; fall back to an empty
    // material (a guaranteed-unique-miss key) rather than panicking.
    let material = postcard::to_stdvec(&km).unwrap_or_default();
    let digest = Sha256::digest(&material);
    let hex = digest.iter().map(|b| format!("{b:02x}")).collect();
    CacheKey { hex, material }
}

impl ResultCache {
    /// A cache rooted at `dir` (created on first store), capped at
    /// [`DEFAULT_CACHE_MAX_BYTES`].
    pub fn new(dir: impl Into<PathBuf>) -> ResultCache {
        ResultCache {
            dir: dir.into(),
            max_bytes: DEFAULT_CACHE_MAX_BYTES,
        }
    }

    /// Cap the directory's total entry size at `max_bytes` (LRU eviction).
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

    /// Load the analysis stored under `key` (with `from_cache = true`), or
    /// `None` on a miss / unreadable / foreign entry. A hit refreshes the
    /// entry's modification time (LRU order for eviction; best effort). The
    /// fields are empty unless the entry was stored with them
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

    /// Store `analysis` under `key` — compact (no fields) unless
    /// `keep_refined_fields` — then evict least recently used entries down to
    /// the cap. Atomic: a uniquely named temporary file in the cache directory,
    /// persisted (renamed) into place; it is deleted on every error.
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
        // Dropped (= deleted) on every early return below.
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

    /// Delete the least recently used entries (never `keep`) until the total
    /// fits the cap.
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
        };
        let assembly = AssemblyProblem {
            bodies: vec![body, body],
            case: &case,
            interface: InterfaceModel::Tied,
            bonded: Vec::new(),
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

    /// The build script's digest over the files found from the manifests.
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
                        files.push(path);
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
}
