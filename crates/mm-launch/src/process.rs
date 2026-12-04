//! A solver's process: started with a pipe on stdin, served on a local socket, killed with its socket on drop.

use crate::{Built, Host};
use mm_solver_host::Invocation;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// The longest a solver's process may take from start to serving its socket, in milliseconds.
pub const START_TIME_MS_MAX: u64 = 10_000;

/// How often the socket is looked for while a solver starts.
const START_POLL: Duration = Duration::from_millis(5);

/// Numbers the sockets of this process's solvers.
static SOCKET_SERIAL: AtomicU64 = AtomicU64::new(0);

/// Why a solver's process did not serve.
#[derive(Debug)]
pub enum StartError {
    /// No directory for the socket.
    RuntimeDir(std::io::Error),
    /// The program could not be started.
    Spawn(std::io::Error),
    /// The process ended before serving.
    Exited(ExitStatus),
    /// The socket did not appear within [`START_TIME_MS_MAX`].
    Timeout,
}

impl std::fmt::Display for StartError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::RuntimeDir(_) => f.write_str("no runtime directory for the solver's socket"),
            Self::Spawn(_) => f.write_str("the solver's program could not be started"),
            Self::Exited(status) => {
                write!(f, "the solver's process ended before serving ({status})")
            }
            Self::Timeout => {
                write!(f, "the solver did not serve within {START_TIME_MS_MAX} ms")
            }
        }
    }
}

impl std::error::Error for StartError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::RuntimeDir(e) | Self::Spawn(e) => Some(e),
            Self::Exited(_) | Self::Timeout => None,
        }
    }
}

/// A running solver process and its socket.
pub struct SolverProcess {
    child: Child,
    /// Closing it tells the solver to end.
    stdin: Option<ChildStdin>,
    socket: PathBuf,
}

impl SolverProcess {
    /// Starts `built` serving on a new socket, and waits until the socket is there.
    ///
    /// # Errors
    ///
    /// The program doesn't start, ends early or doesn't serve in time.
    pub fn start(built: &Built, host: &Host) -> Result<Self, StartError> {
        let dir = ww_local_socket::runtime_dir().map_err(StartError::RuntimeDir)?;
        let socket = dir.join(format!(
            "mmsim-{}-{}.sock",
            std::process::id(),
            SOCKET_SERIAL.fetch_add(1, Ordering::Relaxed)
        ));
        let mut command = match built {
            Built::Library(library) => {
                let mut c = Command::new(&host.program);
                c.args(
                    Invocation {
                        library: library.clone(),
                        socket: socket.clone(),
                    }
                    .args(),
                );
                c
            }
            Built::Program(program) => {
                let mut c = Command::new(program);
                c.arg(mm_solver_host::socket_flag()).arg(&socket);
                c
            }
        };
        let mut child = command
            .stdin(Stdio::piped())
            .spawn()
            .map_err(StartError::Spawn)?;
        let stdin = child.stdin.take();
        let mut process = Self {
            child,
            stdin,
            socket,
        };
        process.wait_serving()?;
        Ok(process)
    }

    /// Waits for the socket file; the process ending first or the time running out is an error.
    fn wait_serving(&mut self) -> Result<(), StartError> {
        let started = Instant::now();
        while !self.socket.exists() {
            if let Ok(Some(status)) = self.child.try_wait() {
                return Err(StartError::Exited(status));
            }
            if started.elapsed() > Duration::from_millis(START_TIME_MS_MAX) {
                return Err(StartError::Timeout);
            }
            std::thread::sleep(START_POLL);
        }
        Ok(())
    }

    /// The socket the solver serves on.
    pub fn socket(&self) -> &Path {
        &self.socket
    }
}

impl Drop for SolverProcess {
    /// Closes the solver's stdin, then kills it if it is still there, and removes its socket.
    fn drop(&mut self) {
        drop(self.stdin.take());
        // a process that already ended is no error here: kill and wait only make sure it is gone
        if self.child.kill().is_ok() {
            self.child.wait().ok();
        }
        if self.socket.exists() {
            std::fs::remove_file(&self.socket).ok();
        }
    }
}
