//! Starting a session with the chosen solver, and the built-in demo when it fails.

use crate::app::NamedEntry;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use mm_launch::{Host, launch};
use std::path::Path;

/// A session with the solver of preset `idx`, or with the built-in demo and the reason when that solver fails.
pub(crate) fn start_session(
    presets: &[NamedEntry],
    idx: usize,
    sdk_dir: &Path,
    (maze, robot, cad): (&Maze, &RobotProfile, &CadModel),
    settings: &SimSettings,
) -> (SimulationSession, Option<String>) {
    let session = |solver: SolverLink| {
        SimulationSession::new(
            maze.clone(),
            robot.clone(),
            cad.clone(),
            settings.clone(),
            solver,
        )
    };
    let chosen = presets.get(idx).and_then(|entry| entry.path.as_ref());
    let err = match chosen {
        None => None,
        Some(path) => {
            let started = Host::this_program()
                .map_err(|e| format!("cannot find this executable to host the solver: {e}"))
                .and_then(|host| launch(path, sdk_dir, &host).map_err(|e| error_chain(&e)))
                .and_then(|solver| session(solver).map_err(|e| error_chain(&e)));
            match started {
                Ok(session) => return (session, None),
                Err(e) => Some(format!("{e} (running the built-in demo instead)")),
            }
        }
    };
    let demo = SolverLink::builtin_demo()
        .and_then(session)
        .expect("the built-in demo runs in this process on any maze the loader accepts");
    (demo, err)
}

/// An error and its causes, one after the other.
pub(crate) fn error_chain(err: &dyn std::error::Error) -> String {
    let mut text = err.to_string();
    let mut cause = err.source();
    while let Some(e) = cause {
        text.push_str(": ");
        text.push_str(&e.to_string());
        cause = e.source();
    }
    text
}
