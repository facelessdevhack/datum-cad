//! Build script: hash the compiler sources that COMPUTE a pre-write gate verdict into
//! `DATUM_GATE_SOURCE_HASH`, part of every gate-verdict cache key (`src/gate_cache.rs`), so
//! a cached verdict is never reused across a change to the code that produced it — the
//! FEM cache's `DATUM_FEM_SOURCE_HASH` trust model (the workspace version is `0.0.0`).
//!
//! Hashed: every file of `datum-core/std` and `datum-core/src` (the joint / insertion / ride / retention /
//! assembly / route / motion proofs AND the lowering, frames and IR they read — strict),
//! `datum-occt/src` (the kernel shim) + its `build.rs`, this crate's `src` (the gate itself)
//! and `datum-cli/src` (the checks of `datum assembly`, whose reports are cached too), plus the
//! workspace `Cargo.lock` and the manifests of these crates (the dependency versions: the
//! verdict cache stores reports RENDERED by them). Deterministic: files in sorted relative-path
//! order, each as (path length, path, content length, content), `/` separators.

use std::path::PathBuf;

use sha2::{Digest, Sha256};

mod build_files;
use build_files::collect;

fn main() {
    let here =
        PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let crates = here
        .parent()
        .expect("datum-gate lives in crates/")
        .to_path_buf();
    let mut files = vec![crates.join("datum-occt/build.rs")];
    for dir in [
        "datum-core/src",
        "datum-core/std",
        "datum-occt/src",
        "datum-gate/src",
        "datum-cli/src",
    ] {
        collect(&crates.join(dir), &mut files);
        println!("cargo:rerun-if-changed={}", crates.join(dir).display());
    }
    let mut rel: Vec<(String, PathBuf)> = files
        .into_iter()
        .map(|p| {
            let r = p
                .strip_prefix(&crates)
                .unwrap_or(&p)
                .components()
                .map(|c| c.as_os_str().to_string_lossy().into_owned())
                .collect::<Vec<_>>()
                .join("/");
            (r, p)
        })
        .collect();
    // The dependency versions and features too: the verdict cache (`src/verdict_cache.rs`)
    // stores RENDERED reports (ariadne draws the diagnostics), so a dependency update must
    // miss as a source change does. A file that is absent (a packaged build without the
    // workspace lock) hashes as absent.
    let workspace = crates
        .parent()
        .expect("crates/ lives in the workspace")
        .to_path_buf();
    for (name, path) in [
        ("workspace/Cargo.lock", workspace.join("Cargo.lock")),
        ("workspace/Cargo.toml", workspace.join("Cargo.toml")),
        (
            "datum-core/Cargo.toml",
            crates.join("datum-core/Cargo.toml"),
        ),
        (
            "datum-occt/Cargo.toml",
            crates.join("datum-occt/Cargo.toml"),
        ),
        (
            "datum-gate/Cargo.toml",
            crates.join("datum-gate/Cargo.toml"),
        ),
        ("datum-cli/Cargo.toml", crates.join("datum-cli/Cargo.toml")),
    ] {
        println!("cargo:rerun-if-changed={}", path.display());
        rel.push((name.to_string(), path));
    }
    rel.sort();
    let mut hasher = Sha256::new();
    for (name, path) in &rel {
        let bytes = if name.starts_with("workspace/") && !path.exists() {
            b"absent".to_vec()
        } else {
            std::fs::read(path)
                .unwrap_or_else(|e| panic!("datum-gate build: read {}: {e}", path.display()))
        };
        hasher.update((name.len() as u64).to_le_bytes());
        hasher.update(name.as_bytes());
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let hex: String = hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    println!("cargo:rustc-env=DATUM_GATE_SOURCE_HASH={hex}");
}
