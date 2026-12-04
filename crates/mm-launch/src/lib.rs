//! Builds a micromouse solver from source, starts it in a process of its own and connects the simulator to it.
//!
//! [launch] is the whole path from a source file to a [`SolverLink`]: [build] compiles C and C++ into a shared library
//! and Rust into a program; a library runs in the solver host ([`mm_solver_host`]), a subcommand of the simulator's own
//! executable, and a program runs as itself. Both serve the solver on a local socket the simulator connects to.

mod compile;
mod process;

pub use compile::{build, BuildError, Built};
pub use process::{SolverProcess, START_TIME_MS_MAX};

use mm_core::solver::{SolverError, SolverLink};
use std::path::{Path, PathBuf};

/// Why a solver could not be launched.
#[derive(Debug)]
pub enum LaunchError {
    /// Building it from source failed.
    Build(BuildError),
    /// Its process did not start or did not serve.
    Start(process::StartError),
    /// Connecting to it failed.
    Connect(SolverError),
}

impl std::fmt::Display for LaunchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Build(e) => write!(f, "building the solver failed: {e}"),
            Self::Start(e) => write!(f, "starting the solver failed: {e}"),
            Self::Connect(e) => write!(f, "connecting to the solver failed: {e}"),
        }
    }
}

impl std::error::Error for LaunchError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Build(e) => Some(e),
            Self::Start(e) => Some(e),
            Self::Connect(e) => Some(e),
        }
    }
}

/// The executable that runs the solver host: one whose `main` runs [`mm_solver_host::Invocation`].
#[derive(Debug, Clone)]
pub struct Host {
    pub program: PathBuf,
}

impl Host {
    /// This executable, which must run the solver host subcommand.
    ///
    /// # Errors
    ///
    /// The OS doesn't tell the executable's path.
    pub fn this_program() -> std::io::Result<Self> {
        Ok(Self {
            program: std::env::current_exe()?,
        })
    }
}

/// Builds the solver at `path` if it is source, starts it and connects to it; the link owns the process.
///
/// `sdk_root` is the SDK directory (`sdk/`) with the C headers.
///
/// # Errors
///
/// Building, starting or connecting failed.
pub fn launch(path: &Path, sdk_root: &Path, host: &Host) -> Result<SolverLink, LaunchError> {
    start(&build(path, sdk_root).map_err(LaunchError::Build)?, host)
}

/// Starts a built solver and connects to it; the link owns the process.
///
/// # Errors
///
/// Starting or connecting failed.
pub fn start(built: &Built, host: &Host) -> Result<SolverLink, LaunchError> {
    let process = SolverProcess::start(built, host).map_err(LaunchError::Start)?;
    let link = SolverLink::local_socket(process.socket()).map_err(LaunchError::Connect)?;
    Ok(link.keeping(process))
}

#[cfg(test)]
mod tests;
