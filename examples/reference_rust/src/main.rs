//! The reference solver as a program: `mmsim` and `mmsim-gui` build it, start it and talk to it on a local socket.

use micromouse_sdk::{RunError, run};
use rust_reference_solver::Solver;

fn main() -> Result<(), RunError> {
    run(Solver::new())
}
