//! The viewer server: one SESSION shows one design in the browser and carries the user's
//! messages to the agent and back.
//!
//! ```text
//!  agent tools (mcp/) ─┐                         ┌─ build child   (one slot, one per generation)
//!  `datum configure`  ─┼─► SessionHandle ─► ACTOR┤
//!  browser tabs (/ws) ─┘    (commands)           └─ query children (one that measures and one that
//!                                                    mounts per generation, on demand)
//! ```
//!
//! All state lives in one actor task (`session.rs`) and changes only there, so the two
//! promises of the session hold by construction: a message's picks are what the user saw when
//! they clicked, and every message reaches the agent at most once, pushed or pulled. Everyone
//! else holds a [`SessionHandle`] and sends commands.
//!
//! The geometry kernel never runs in this process: builds and exact queries are children
//! (`crate::display::protocol`), so a crash or a hang in it is one failed build.
//!
//! The session writes nothing to stdout: for `datum mcp` that is the protocol's channel. The
//! log goes to a file ([`log_to_file`]).

mod build;
mod child;
mod drags;
mod handle;
mod host;
mod http;
mod joints;
#[cfg(test)]
pub(crate) use joints::Tried;
mod layout;
mod log;
mod messages;
mod numbers;
mod origin;
mod outbox;
mod panel;
mod parcel;
mod query;
mod render;
mod session;
#[cfg(all(test, unix))]
mod tests;
mod workdir;

use std::net::{Ipv4Addr, SocketAddr};
use std::path::PathBuf;
use std::time::Duration;

pub use handle::{
    Answered, ApartRequest, CameraRequest, LayoutRequest, NotTaken, Open, Panel, SessionError,
    SessionHandle,
};
pub use session::Claim;

pub(crate) use crate::sources;
pub use host::asked_to_end;
#[cfg_attr(not(feature = "occt"), allow(unused_imports))]
pub use host::host_configure;
/// What a name in a layout means, for every other place that takes such names.
pub(crate) use joints::spelled;
pub(crate) use layout::{assembly_in, select, Id, IdKind};
pub use log::log_to_file;
#[cfg_attr(not(feature = "occt"), allow(unused_imports))]
pub(crate) use query::SEARCH_TIMES;
pub use sources::Sources;

/// How long a display build (or one exact query) may take before it is killed. The search for the
/// mounting order may take [`SEARCH_TIMES`] as long.
pub const DEFAULT_BUILD_TIMEOUT: Duration = Duration::from_secs(300);

/// How long one step of a drag may take before the process that works on it is replaced. On a
/// machine of 228 parts it takes some milliseconds.
pub const DEFAULT_STEP_TIMEOUT: Duration = Duration::from_secs(2);

/// Where the viewer is served, and to whom. Options of the commands that serve it.
#[derive(clap::Args, Clone, Copy, Debug)]
pub struct Access {
    /// Where the viewer is served. Port 0 takes a free one. `0.0.0.0:8123` lets other
    /// machines watch; there is no password, so who can reach it is up to you.
    #[arg(long, value_name = "ADDR:PORT", default_value = "127.0.0.1:0")]
    pub bind: SocketAddr,

    /// Answer every website and every host name, not only the viewer's own page at an IP
    /// address, `localhost`, or a computer name that has no dot or ends in `.local`. Any
    /// website you visit can then see the design and write to the agent. The environment
    /// variable `DATUM_VIEWER_ANY_ORIGIN=1` does the same.
    #[arg(long, default_value_t = any_origin_by_environment())]
    pub any_origin: bool,
}

fn any_origin_by_environment() -> bool {
    std::env::var("DATUM_VIEWER_ANY_ORIGIN").is_ok_and(|v| v == "1")
}

/// What a session needs to start.
#[derive(Clone, Debug)]
pub struct SessionConfig {
    /// The `datum` binary whose hidden commands build and measure; normally this one.
    pub datum_exe: PathBuf,
    pub access: Access,
    pub build_timeout: Duration,
    pub step_timeout: Duration,
    /// Whether an agent belongs to the session. Without one, messages are refused.
    pub agent: bool,
    /// How far the shown mesh may lie off the exact surface, mm; `None`: the build's default.
    pub deflection: Option<f64>,
}

impl SessionConfig {
    /// This binary, a free port on this machine, the default limits.
    pub fn new() -> std::io::Result<Self> {
        Ok(SessionConfig {
            datum_exe: std::env::current_exe()?,
            access: Access {
                bind: SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
                any_origin: false,
            },
            build_timeout: DEFAULT_BUILD_TIMEOUT,
            step_timeout: DEFAULT_STEP_TIMEOUT,
            agent: true,
            deflection: None,
        })
    }
}

/// Why a session did not start. `Display` says what went wrong, not what to do about it.
#[derive(Debug)]
pub enum StartError {
    Listen {
        at: SocketAddr,
        why: std::io::Error,
    },
    /// No temporary folder for what the builds write.
    Files(std::io::Error),
    Other(std::io::Error),
}

impl std::fmt::Display for StartError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            StartError::Listen { at, why } => write!(f, "cannot listen on {at}: {why}"),
            StartError::Files(why) => write!(
                f,
                "cannot make a folder for the builds' files in {}: {why}",
                std::env::temp_dir().display()
            ),
            StartError::Other(why) => write!(f, "{why}"),
        }
    }
}

/// Start a session: bind the address, serve the page. No design is open yet. Needs a tokio
/// runtime, which must outlive the session; end it with [`SessionHandle::shutdown`].
pub async fn start(cfg: SessionConfig) -> Result<SessionHandle, StartError> {
    let Access { bind, any_origin } = cfg.access;
    let listen = |why| StartError::Listen { at: bind, why };
    let listener = tokio::net::TcpListener::bind(bind).await.map_err(listen)?;
    let address = listener.local_addr().map_err(listen)?;
    let (cmds, queue) = tokio::sync::mpsc::unbounded_channel();
    let session = session::Session::new(cfg, cmds.clone())?;
    let handle = SessionHandle::new(address, cmds, session.unread(), session.compiler());
    let http = http::HttpServer::start(listener, handle.clone(), any_origin);
    tokio::spawn(session.run(queue, http));
    tracing::info!(url = handle.url(), "serving");
    Ok(handle)
}
