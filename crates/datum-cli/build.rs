//! Build script: the browser viewer that `src/web_assets.rs` embeds (`build_viewer.rs`).

use std::path::PathBuf;

#[path = "../datum-gate/build_files.rs"]
mod build_files;
mod build_once;
mod build_viewer;

fn main() {
    let here =
        PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let crates = here
        .parent()
        .expect("datum-cli lives in crates/")
        .to_path_buf();
    if let Err(message) = build_viewer::build(&crates) {
        println!("cargo::error={message}");
        // Cargo would stop on that line alone, but a compiler cache then takes the run for a
        // good one and repeats the message after the cause is gone (seen with kache).
        std::process::exit(1);
    }
}
