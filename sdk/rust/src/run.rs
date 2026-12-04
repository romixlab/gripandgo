//! The `main` of a solver program the simulator starts.

use crate::serve::{serve_local_socket, ServeError};
use crate::solver::{MicromouseSolver, SharedSolver};
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// The flag the simulator passes the socket path with.
pub const SOCKET_FLAG: &str = "--socket";

/// What can go wrong in [run].
#[derive(Debug)]
pub enum RunError {
    /// The program was not started as `PROGRAM --socket PATH`.
    Usage,
    /// The async runtime could not start.
    Runtime(std::io::Error),
    /// Serving failed.
    Serve(ServeError),
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Usage => write!(
                f,
                "a solver is started by the simulator, as `PROGRAM {SOCKET_FLAG} PATH`"
            ),
            Self::Runtime(_) => f.write_str("the solver's async runtime could not start"),
            Self::Serve(_) => f.write_str("serving the solver failed"),
        }
    }
}

impl std::error::Error for RunError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Usage => None,
            Self::Runtime(e) => Some(e),
            Self::Serve(e) => Some(e),
        }
    }
}

/// Serves `solver` on the local socket the simulator names, until the simulator closes this program's stdin.
///
/// The whole `main` of a solver program: `fn main() -> Result<(), RunError> { run(MySolver::default()) }`. The
/// simulator starts it as `PROGRAM --socket PATH` with a pipe on stdin; the pipe closes when the simulator ends the
/// run or exits for any reason, and the solver ends with it.
///
/// # Errors
///
/// The arguments are not `--socket PATH`, the runtime does not start, or serving fails.
pub fn run(solver: impl MicromouseSolver + 'static) -> Result<(), RunError> {
    run_at(solver, &socket_path(std::env::args_os().skip(1))?)
}

/// Serves `solver` on the local socket at `socket`, until this program's stdin closes.
///
/// # Errors
///
/// The runtime does not start, or serving fails.
pub fn run_at(solver: impl MicromouseSolver + 'static, socket: &Path) -> Result<(), RunError> {
    let solver: SharedSolver = Arc::new(Mutex::new(solver));
    tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(RunError::Runtime)?
        .block_on(serve_local_socket(solver, socket, stdin_closed()))
        .map_err(RunError::Serve)
}

/// The socket path of `--socket PATH`, the only arguments a solver takes.
fn socket_path(mut args: impl Iterator<Item = OsString>) -> Result<PathBuf, RunError> {
    match (args.next(), args.next(), args.next()) {
        (Some(flag), Some(path), None) if flag == SOCKET_FLAG => Ok(PathBuf::from(path)),
        _ => Err(RunError::Usage),
    }
}

/// Completes when stdin reaches its end or fails: the simulator is gone or done with this solver.
async fn stdin_closed() {
    use tokio::io::AsyncReadExt;
    let mut stdin = tokio::io::stdin();
    let mut buf = [0u8; 64];
    while matches!(stdin.read(&mut buf).await, Ok(n) if n > 0) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(list: &[&str]) -> impl Iterator<Item = OsString> + use<> {
        list.iter()
            .map(OsString::from)
            .collect::<Vec<_>>()
            .into_iter()
    }

    #[test]
    fn takes_only_socket_flag_and_path() {
        assert_eq!(
            socket_path(args(&["--socket", "/run/s.sock"])).unwrap(),
            PathBuf::from("/run/s.sock")
        );
        assert!(matches!(socket_path(args(&[])), Err(RunError::Usage)));
        assert!(matches!(
            socket_path(args(&["--socket"])),
            Err(RunError::Usage)
        ));
        assert!(matches!(
            socket_path(args(&["--sock", "x"])),
            Err(RunError::Usage)
        ));
        assert!(matches!(
            socket_path(args(&["--socket", "x", "y"])),
            Err(RunError::Usage)
        ));
    }
}
