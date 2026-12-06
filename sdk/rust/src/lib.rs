//! Write a micromouse solver in Rust and serve it to the simulator over `wire_weaver`.
//!
//! A solver implements [`MicromouseSolver`] on the types of the contract crate [`mm_api`]. The simulator is the client:
//! it calls `init` once and `step` once per sensor tick, and waits for each answer. [`serve_in_process`] serves a
//! solver inside the simulator's own process, [`serve_local_socket`] on a local socket, and [run] is the whole `main`
//! of a solver program the simulator starts.

mod backend;
mod run;
mod serve;
pub mod settings;
mod solver;

pub use mm_api;
pub use run::{RunError, SOCKET_FLAG, run, run_at};
pub use serve::{MESSAGE_LEN_MAX, ServeError, serve_in_process, serve_local_socket};
pub use solver::{MicromouseSolver, SharedSolver};
