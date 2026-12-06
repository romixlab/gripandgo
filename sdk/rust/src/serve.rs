//! The ways to serve a solver: each function runs one server until its shutdown future completes.

use crate::backend::{SolverBackend, link};
use crate::settings::{self, RunState};
use crate::solver::SharedSolver;
use std::future::Future;
use std::path::Path;
use wire_weaver_client::in_process::TokioClock;
use wire_weaver_server::byte_stream::{PreambleFraming, listen};
use wire_weaver_server::in_process::InProcessListener;
use wire_weaver_server::local_socket::LocalSocketIncoming;
use wire_weaver_server::{Connection, Server};

/// The longest message between the simulator and a solver, in bytes.
pub const MESSAGE_LEN_MAX: usize = 4 * 1024;

/// What a byte-stream client reads in the preamble.
const VERSION: &str = concat!("micromouse-sdk ", env!("CARGO_PKG_VERSION"));

/// What can go wrong while serving a solver.
#[derive(Debug)]
pub enum ServeError {
    /// The local socket could not be bound.
    Listen(std::io::Error),
    /// Accepting a connection on the local socket failed.
    Accept(std::io::Error),
}

impl std::fmt::Display for ServeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Listen(_) => f.write_str("binding the solver's local socket failed"),
            Self::Accept(_) => {
                f.write_str("accepting a connection on the solver's local socket failed")
            }
        }
    }
}

impl std::error::Error for ServeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Listen(e) | Self::Accept(e) => Some(e),
        }
    }
}

/// Makes each connection's backend around the one shared solver.
///
/// # Panics
///
/// The solver's settings model does not decode as an API bundle: a broken build of the solver.
fn make(solver: SharedSolver) -> impl Fn(&Connection) -> SolverBackend {
    let run = RunState::default();
    move |connection: &Connection| {
        let settings = settings::slot(&solver)
            .expect("a generated settings server's model decodes as an API bundle");
        SolverBackend::new(solver.clone(), run.clone(), settings, connection)
    }
}

/// Serves `solver` in this process at the in-process `path` until `shutdown` completes.
///
/// `path` is listened on when this returns, before the future runs: a client in the same process may connect with
/// `in_process_path(path)` at once.
pub fn serve_in_process<S: Future<Output = ()>>(
    solver: SharedSolver,
    path: &str,
    shutdown: S,
) -> impl Future<Output = ()> + use<S> {
    let listener = InProcessListener::new(path, MESSAGE_LEN_MAX);
    async move {
        match Server::new(TokioClock::new())
            .serve(link(), listener, make(solver), shutdown)
            .await
        {
            Ok(()) => {}
            Err(never) => match never {},
        }
    }
}

/// Serves `solver` to programs of this user on the local socket at `path` until `shutdown` completes.
///
/// # Errors
///
/// The socket could not be bound, or accepting a connection failed.
pub async fn serve_local_socket(
    solver: SharedSolver,
    path: &Path,
    shutdown: impl Future<Output = ()>,
) -> Result<(), ServeError> {
    let clock = TokioClock::new();
    let socket = ww_local_socket::listen(path, false).map_err(ServeError::Listen)?;
    let framing = PreambleFraming::new(VERSION, MESSAGE_LEN_MAX);
    let listener = listen(LocalSocketIncoming::new(socket), framing, clock);
    Server::new(clock)
        .serve(link(), listener, make(solver), shutdown)
        .await
        .map_err(ServeError::Accept)
}
