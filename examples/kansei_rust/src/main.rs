//! The kansei solver as a program: `mmsim` and `mmsim-gui` build it, start it and talk to it on a local socket.

use micromouse_sdk::{RunError, run};

fn main() -> Result<(), RunError> {
    run(rust_kansei_solver::solver())
}
