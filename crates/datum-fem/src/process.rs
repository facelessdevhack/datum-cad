use std::fs::File;
use std::io;
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use fieldcraft_model::progress;
use wait_timeout::ChildExt;

use crate::error::{FemError, Stage};

#[derive(Debug, Clone)]
pub(crate) struct RunOutput {
    /// Exit code (`None` when killed by a signal).
    pub code: Option<i32>,
    /// Captured stdout (lossy UTF-8).
    pub stdout: String,
    /// Captured stderr (lossy UTF-8).
    pub stderr: String,
}

pub(crate) const SINGLE_THREAD_ENV: [(&str, &str); 3] = [
    ("OMP_NUM_THREADS", "1"),
    ("OPENBLAS_NUM_THREADS", "1"),
    ("MKL_NUM_THREADS", "1"),
];

pub(crate) enum RunError {
    Spawn {
        program: String,
        stage: Stage,
        source: io::Error,
    },
    Other(FemError),
}

impl From<FemError> for RunError {
    fn from(error: FemError) -> Self {
        Self::Other(error)
    }
}

impl From<RunError> for FemError {
    fn from(error: RunError) -> Self {
        match error {
            RunError::Spawn {
                program,
                stage,
                source,
            } => FemError::io(format!("start `{program}` for the {stage}"), source),
            RunError::Other(error) => error,
        }
    }
}

const CANCEL_POLL: Duration = Duration::from_millis(20);

/// `log_stem` names the `<stem>.stdout` / `<stem>.stderr` capture files inside `dir`.
pub(crate) fn run_bounded(
    mut cmd: Command,
    dir: &Path,
    log_stem: &str,
    stage: Stage,
    limit: Duration,
) -> Result<RunOutput, RunError> {
    let out_path = dir.join(format!("{log_stem}.stdout"));
    let err_path = dir.join(format!("{log_stem}.stderr"));
    let out_file = File::create(&out_path)
        .map_err(|e| FemError::io(format!("create {}", out_path.display()), e))?;
    let err_file = File::create(&err_path)
        .map_err(|e| FemError::io(format!("create {}", err_path.display()), e))?;
    cmd.current_dir(dir)
        .stdin(Stdio::null())
        .stdout(Stdio::from(out_file))
        .stderr(Stdio::from(err_file));
    for (k, v) in SINGLE_THREAD_ENV {
        cmd.env(k, v);
    }
    let program = cmd.get_program().to_string_lossy().into_owned();
    let mut child = cmd.spawn().map_err(|source| RunError::Spawn {
        program: program.clone(),
        stage,
        source,
    })?;
    let start = Instant::now();
    let token = progress::current();
    let status = loop {
        let left = limit.saturating_sub(start.elapsed());
        let wait = match &token {
            Some(_) => left.min(CANCEL_POLL),
            None => left,
        };
        if let Some(status) = child
            .wait_timeout(wait)
            .map_err(|e| FemError::io(format!("wait for `{program}`"), e))?
        {
            break status;
        }
        let error = if token.as_ref().is_some_and(|t| t.is_cancelled()) {
            let cancelled = io::Error::from(io::ErrorKind::Interrupted);
            FemError::io(format!("run `{program}`"), cancelled)
        } else if start.elapsed() >= limit {
            FemError::Timeout { stage, limit }
        } else {
            continue;
        };
        let _ = child.kill();
        let _ = child.wait();
        return Err(error.into());
    };
    let stdout = read_lossy(&out_path)?;
    let stderr = read_lossy(&err_path)?;
    Ok(RunOutput {
        code: status.code(),
        stdout,
        stderr,
    })
}

fn read_lossy(path: &Path) -> Result<String, FemError> {
    let bytes =
        std::fs::read(path).map_err(|e| FemError::io(format!("read {}", path.display()), e))?;
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    #[test]
    fn a_program_that_prints_megabytes_does_not_hang() {
        let dir = tempfile::tempdir().unwrap();
        let mut chatty = Command::new("sh");
        chatty.args([
            "-c",
            "head -c 2000000 /dev/zero; head -c 2000000 /dev/zero >&2; echo done",
        ]);
        let limit = Duration::from_secs(20);
        let run = run_bounded(chatty, dir.path(), "chatty", Stage::Mesh, limit);
        match run.map_err(FemError::from) {
            Ok(out) => {
                assert_eq!((out.code, out.stderr.len()), (Some(0), 2_000_000));
                assert_eq!(out.stdout.len(), 2_000_005);
                assert!(out.stdout.ends_with("done\n"));
            }
            Err(e) => panic!("gmsh with a long log would never finish: {e}"),
        }
    }
}
