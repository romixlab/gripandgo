//! Starting a session with the chosen solver, and the built-in demo when it fails; the newest start waited for.

use crate::presets::SolverSource;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use mm_launch::{Host, launch};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, SyncSender, TryRecvError, sync_channel};

/// A session started, and why its solver is the built-in demo instead of the one chosen, when it is.
pub(crate) type Started = (SimulationSession, Option<String>);

/// What a session starts with; it moves to the worker that starts it.
pub(crate) struct Setup {
    /// The solver: built in, or a source or library to build and start.
    pub(crate) solver: SolverSource,
    /// The SDK directory with the C headers.
    pub(crate) sdk_dir: PathBuf,
    pub(crate) maze: Maze,
    pub(crate) robot: RobotProfile,
    pub(crate) cad: CadModel,
    pub(crate) settings: SimSettings,
    /// The solver's settings the person picked, name and value as text: set before the run's `init`.
    pub(crate) solver_settings: Vec<(String, String)>,
}

impl Setup {
    /// A session with the chosen solver, served in this process or built and started first, or with the built-in demo
    /// and the reason when that solver fails.
    pub(crate) fn start(&self) -> Started {
        let session = |mut solver: SolverLink| {
            for (name, value) in &self.solver_settings {
                solver.set(name, value)?;
            }
            SimulationSession::new(
                self.maze.clone(),
                self.robot.clone(),
                self.cad.clone(),
                self.settings.clone(),
                solver,
            )
        };
        let started = match &self.solver {
            SolverSource::Builtin(builtin) => builtin
                .link()
                .and_then(session)
                .map_err(|e| error_chain(&e)),
            SolverSource::File(path) => Host::this_program()
                .map_err(|e| format!("cannot find this executable to host the solver: {e}"))
                .and_then(|host| launch(path, &self.sdk_dir, &host).map_err(|e| error_chain(&e)))
                .and_then(|solver| session(solver).map_err(|e| error_chain(&e))),
        };
        let err = match started {
            Ok(session) => return (session, None),
            Err(e) => format!("{e} (running the built-in demo instead)"),
        };
        let demo = mm_builtin::DEMO
            .link()
            .and_then(session)
            .expect("the built-in demo runs in this process on any maze the loader accepts");
        (demo, Some(err))
    }
}

/// The start waited for: only the newest one requested, so two starts never race to be installed.
pub(crate) struct Starter<T> {
    pending: Option<Pending<T>>,
}

/// A start requested and not settled yet.
struct Pending<T> {
    /// The solver's name, shown while it starts.
    solver: String,
    /// Play the run once it is there.
    play: bool,
    ready: Receiver<T>,
}

/// What became of the start waited for.
pub(crate) enum Settled<T> {
    /// It is there; play it when `play`.
    Ready { started: T, play: bool },
    /// Its worker ended without it.
    Lost { solver: String },
}

impl<T> Starter<T> {
    /// No start waited for.
    pub(crate) fn new() -> Self {
        Self { pending: None }
    }

    /// Waits for a start of `solver` from now on, and gives the sender its worker hands the result to. A start
    /// requested before is superseded: its sender fails, and its result is dropped on its own worker.
    pub(crate) fn request(&mut self, solver: String, play: bool) -> SyncSender<T> {
        // one result per start
        let (sender, ready) = sync_channel(1);
        self.pending = Some(Pending {
            solver,
            play,
            ready,
        });
        sender
    }

    /// Stops waiting for the start requested last.
    pub(crate) fn cancel(&mut self) {
        self.pending = None;
    }

    /// The solver being started, while one is.
    pub(crate) fn starting(&self) -> Option<&str> {
        self.pending.as_ref().map(|p| p.solver.as_str())
    }

    /// The start waited for, once it settled; none while it runs or when none is waited for.
    pub(crate) fn poll(&mut self) -> Option<Settled<T>> {
        let pending = self.pending.take()?;
        match pending.ready.try_recv() {
            Ok(started) => Some(Settled::Ready {
                started,
                play: pending.play,
            }),
            Err(TryRecvError::Disconnected) => Some(Settled::Lost {
                solver: pending.solver,
            }),
            Err(TryRecvError::Empty) => {
                self.pending = Some(pending);
                None
            }
        }
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_newest_start_is_the_one_installed() {
        let mut starter = Starter::<u32>::new();
        assert!(starter.poll().is_none(), "nothing waited for");

        let first = starter.request("C".to_owned(), true);
        assert_eq!(starter.starting(), Some("C"));
        assert!(starter.poll().is_none(), "the start still runs");
        let second = starter.request("C++".to_owned(), false);
        assert!(first.send(1).is_err(), "the superseded start is dropped");
        assert_eq!(starter.starting(), Some("C++"));
        second.send(2).unwrap();
        assert!(
            matches!(
                starter.poll(),
                Some(Settled::Ready {
                    started: 2,
                    play: false
                })
            ),
            "the newest start, played as it asked"
        );
        assert_eq!(starter.starting(), None, "settled");

        let third = starter.request("Rust".to_owned(), true);
        drop(third);
        assert!(
            matches!(starter.poll(), Some(Settled::Lost { solver }) if solver == "Rust"),
            "a worker that ended without a session"
        );
        assert!(starter.poll().is_none(), "nothing waited for");

        drop(starter.request("C".to_owned(), true));
        starter.cancel();
        assert!(
            starter.poll().is_none(),
            "a cancelled start is not waited for"
        );
    }
}
