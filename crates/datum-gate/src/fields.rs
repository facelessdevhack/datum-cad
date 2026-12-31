//! The fields of a simulation, as files.

use std::path::{Path, PathBuf};

use datum_core::writes;

use crate::report;

/// Where `-o` puts the fields. The solver writes each into a folder of its own; from there it is
/// written like every other file of a command ([`writes::write`]).
pub struct Fields {
    out: PathBuf,
    staging: tempfile::TempDir,
    inputs: writes::Inputs,
}

/// Why a field is not in the folder of `-o`.
pub enum NotPlaced {
    /// The E0510 message.
    Source(String),
    /// The file and why.
    Failed(PathBuf, String),
}

impl Fields {
    pub fn new(out: &Path, inputs: writes::Inputs) -> std::io::Result<Self> {
        Ok(Fields {
            out: out.to_path_buf(),
            staging: tempfile::tempdir()?,
            inputs,
        })
    }

    pub fn staging(&self) -> PathBuf {
        self.staging.path().to_path_buf()
    }

    /// `message` of the solver, with `-o`'s folder for the one it wrote into.
    pub fn shown(&self, message: &str) -> String {
        let staging = self.staging.path().display().to_string();
        message.replace(&staging, &self.out.display().to_string())
    }

    /// The field that the solver has written at `staged`: in `-o`'s folder, under its name.
    pub fn place_path(&self, staged: PathBuf) -> Result<PathBuf, NotPlaced> {
        let path = self.out.join(staged.file_name().unwrap_or_default());
        let failed = |why: String| NotPlaced::Failed(path.clone(), why);
        std::fs::create_dir_all(&self.out)
            .map_err(|e| failed(format!("cannot create {}: {e}", self.out.display())))?;
        let bytes = std::fs::read(&staged).map_err(|e| failed(e.to_string()))?;
        writes::write(&self.inputs, &[(path.clone(), &bytes)], "folder").map_err(|e| match e {
            writes::NotWritten::Source(why) => {
                NotPlaced::Source(format!("{why} — it was not written"))
            }
            writes::NotWritten::Failed(_, e) => failed(e.to_string()),
        })?;
        Ok(path)
    }
}

impl NotPlaced {
    pub fn print(&self) {
        match self {
            NotPlaced::Source(why) => report::refused("E0510", why),
            NotPlaced::Failed(path, why) => report::refused(
                "E0811",
                format_args!("VTU not written to {}: {why}", path.display()),
            ),
        }
    }
}
