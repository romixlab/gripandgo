//! The trait a solver implements.

use mm_api::{Cell, ConfigOwned, Phase, ReplyOwned, SensorFrame, SolverFault};
use std::sync::{Arc, Mutex};

/// A maze solver: the simulator gives it the maze and the robot once, then the sensors every tick.
pub trait MicromouseSolver: Send {
    /// The solver's name, shown in the simulator.
    fn name(&self) -> &str;

    /// Starts a run: the maze, the robot and the tick period. Called before the first [step](Self::step) and again
    /// for every new run.
    ///
    /// # Errors
    ///
    /// [`SolverFault::Unsupported`] for a maze or robot the solver can't run.
    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault>;

    /// One control tick: the sensors as they read now in, the drive command until the next tick out.
    ///
    /// # Errors
    ///
    /// A fault ends the run; the simulator shows it.
    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault>;

    /// What the solver does now.
    fn phase(&self) -> Phase {
        Phase::Idle
    }

    /// The cell the solver heads for at this tick.
    fn target(&self) -> Cell {
        Cell { col: 0, row: 0 }
    }

    /// The solver's settings, served at the contract's `settings` slot: a generated server of the solver's settings
    /// API wrapped in [`Linked`](crate::settings::Linked), see [`settings`](crate::settings). `None`, the default,
    /// for a solver without settings. The same model for as long as the solver lives; the solver reads the values
    /// in [init](Self::init).
    fn settings(&mut self) -> Option<&mut dyn crate::settings::Module> {
        None
    }
}

/// One solver shared by every connection of a server.
pub type SharedSolver = Arc<Mutex<dyn MicromouseSolver>>;
