//! Runs a C or C++ micromouse solver library in a process of its own and serves it over `wire_weaver`.
//!
//! The library follows the C contract of `sdk/c/micromouse_api.h` ([abi]). [`CSolver`] loads it and adapts it to
//! [`MicromouseSolver`](micromouse_sdk::MicromouseSolver); [`Invocation::run`] serves it on the simulator's local socket
//! until the simulator closes stdin. The simulator starts this as a subcommand of its own executable:
//! `PROGRAM solver-host LIBRARY --socket PATH`.

pub mod abi;
#[expect(
    unsafe_code,
    reason = "loads the solver library and calls it through its C ABI"
)]
mod library;
#[doc(hidden)]
pub mod settings;

pub use library::{CSolver, LoadError};

use std::ffi::OsString;
use std::path::PathBuf;

/// The subcommand that runs a solver host.
pub const SUBCOMMAND: &str = "solver-host";

/// The flag a solver program and the solver host take their socket path with.
pub fn socket_flag() -> &'static str {
    micromouse_sdk::SOCKET_FLAG
}

/// A solver host to run: the library and the socket to serve it on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Invocation {
    pub library: PathBuf,
    pub socket: PathBuf,
}

/// Why the solver host stopped.
#[derive(Debug)]
pub enum HostError {
    /// The arguments after the subcommand are not `LIBRARY --socket PATH`.
    Usage,
    /// The library could not be loaded.
    Load(LoadError),
    /// Serving the solver failed.
    Run(micromouse_sdk::RunError),
}

impl std::fmt::Display for HostError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Usage => write!(f, "usage: PROGRAM {SUBCOMMAND} LIBRARY --socket PATH"),
            Self::Load(_) => f.write_str("loading the solver library failed"),
            Self::Run(_) => f.write_str("serving the solver failed"),
        }
    }
}

impl std::error::Error for HostError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Usage => None,
            Self::Load(e) => Some(e),
            Self::Run(e) => Some(e),
        }
    }
}

impl Invocation {
    /// The arguments that start a host for `self` after the program: `solver-host LIBRARY --socket PATH`.
    pub fn args(&self) -> [OsString; 4] {
        [
            SUBCOMMAND.into(),
            self.library.clone().into(),
            micromouse_sdk::SOCKET_FLAG.into(),
            self.socket.clone().into(),
        ]
    }

    /// The invocation in a program's arguments (the program's name first), if they start with [SUBCOMMAND].
    ///
    /// # Errors
    ///
    /// [`HostError::Usage`] when the subcommand is there but its arguments are wrong.
    pub fn from_args(args: impl IntoIterator<Item = OsString>) -> Option<Result<Self, HostError>> {
        let mut args = args.into_iter().skip(1);
        if args.next()? != SUBCOMMAND {
            return None;
        }
        Some(match (args.next(), args.next(), args.next(), args.next()) {
            (Some(library), Some(flag), Some(socket), None)
                if flag == micromouse_sdk::SOCKET_FLAG =>
            {
                Ok(Self {
                    library: library.into(),
                    socket: socket.into(),
                })
            }
            _ => Err(HostError::Usage),
        })
    }

    /// Loads the library and serves it until the simulator closes stdin.
    ///
    /// # Errors
    ///
    /// The library does not load, or serving fails.
    pub fn run(&self) -> Result<(), HostError> {
        let solver = CSolver::load(&self.library).map_err(HostError::Load)?;
        micromouse_sdk::run_at(solver, &self.socket).map_err(HostError::Run)
    }
}

#[cfg(test)]
mod tests;
