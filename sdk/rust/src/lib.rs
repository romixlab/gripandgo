//! Write a micromouse solver in Rust and serve it to the simulator over `wire_weaver`.
//!
//! A solver implements [`MicromouseSolver`] on the types of the contract crate [`mm_api`]. The simulator is the client:
//! it calls `init` once and `step` once per sensor tick, and waits for each answer. [`serve_in_process`] serves a
//! solver inside the simulator's own process, [`serve_local_socket`] on a local socket, and [run] is the whole `main`
//! of a solver program the simulator starts.

mod backend;
mod run;
mod serve;
mod solver;

pub use mm_api;
pub use run::{run, run_at, RunError, SOCKET_FLAG};
pub use serve::{serve_in_process, serve_local_socket, ServeError, MESSAGE_LEN_MAX};
pub use solver::{MicromouseSolver, SharedSolver};
