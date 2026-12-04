//! A reference micromouse solver: it searches the maze for the goal, drives back to the start and makes a fast run.
//!
//! The solver keeps a map of the walls its rangefinders have seen (`maze.rs`). It measures every cell's distance to
//! the goal by flood fill: a breadth-first search out from the goal cells through every wall not seen to be closed.
//! The robot always drives to the neighbouring cell nearest the goal, so it heads for the goal through the unknown
//! and turns away where a wall it finds blocks the way. A run has three parts:
//!
//! 1. Search: from the start to the goal, the flood fill taking unseen walls as open.
//! 2. Return: from the goal back to the start the same way. Where a way through cells not yet seen looks as short as
//!    the known one, the robot takes it, and so explores cells that may lie on a shorter path at little cost.
//! 3. Fast run: the shortest path over walls seen to be open, driven fast: a straight of many cells is one long run.
//!
//! The robot commits only to a cell whose walls it has all seen, so it never drives into a wall it has yet to find.
//! `sense.rs` reads the walls from the rangefinders, and `drive.rs` drives the route. `main.rs` serves the solver to
//! the simulator as a program of its own. `mmsim` and `mmsim-gui` link this library and serve the solver inside their
//! own process (`mm-builtin`), as the tests do (`tests/solves_mazes.rs`).

mod drive;
mod geometry;
mod maze;
mod sense;
mod units;

use drive::{Doing, Driving, FAST, Route, SEARCH};
use geometry::{Geometry, Pose};
use maze::{Dir, Unseen, Wall, WallMap};
use micromouse_sdk::MicromouseSolver;
use micromouse_sdk::mm_api::{
    Cell, Command, ConfigOwned, Period, Phase, ReplyOwned, SensorFrame, SolverFault,
};

/// The solver's name, as it reports it.
pub const NAME: &str = "Rust Reference Solver (flood fill)";

/// The route holds at most this many cells ahead of the robot's: enough to drive on without slowing, few enough to
/// take each decision with what the robot has just seen.
const PLAN_AHEAD_CELLS: usize = 3;

/// The reference solver, between runs or in one.
#[derive(Debug, Default)]
pub struct Solver {
    run: Option<Run>,
}

impl Solver {
    /// A solver before its first run.
    pub fn new() -> Self {
        Self::default()
    }
}

/// One run: the maze as the solver knows it and what the robot is doing.
#[derive(Debug)]
struct Run {
    geometry: Geometry,
    tick_period: Period,
    start: Cell,
    goals: Vec<Cell>,
    map: WallMap,
    phase: Phase,
    route: Route,
    driving: Driving,
    /// The cell the robot was in at the last tick.
    cell: Cell,
}

impl MicromouseSolver for Solver {
    fn name(&self) -> &'static str {
        NAME
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        let map = WallMap::new(config.maze_width, config.maze_height);
        let fits = |cell: Cell| map.contains(cell);
        if config.goals.is_empty() || !config.goals.iter().copied().all(fits) || !fits(config.start)
        {
            return Err(SolverFault::Unsupported);
        }
        let geometry = Geometry::of(config);
        if geometry.wall_m < 0.0 || geometry.cell_m <= geometry.wall_m {
            return Err(SolverFault::Unsupported);
        }
        self.run = Some(Run {
            geometry,
            tick_period: config.step_period,
            start: config.start,
            goals: config.goals.clone(),
            map,
            phase: Phase::Exploring,
            route: Route::at(config.start),
            driving: SEARCH.within_grip(&geometry),
            cell: config.start,
        });
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        let run = self.run.as_mut().ok_or(SolverFault::Unsupported)?;
        let (command, status) = run.step(frame)?;
        Ok(ReplyOwned { command, status })
    }

    fn phase(&self) -> Phase {
        self.run.as_ref().map_or(Phase::Idle, |run| run.phase)
    }

    fn target(&self) -> Cell {
        self.run
            .as_ref()
            .map_or(Cell { col: 0, row: 0 }, |run| run.route.next())
    }
}

impl Run {
    /// One tick: map what the sensors see, plan, and drive.
    fn step(&mut self, frame: &SensorFrame) -> Result<(Command, String), SolverFault> {
        let pose = Pose::of(frame);
        self.note_cell(&pose);
        sense::observe(&mut self.map, &self.geometry, &pose, &frame.ranges);

        match self.phase {
            Phase::Idle | Phase::Exploring => {
                let goals = self.goals.clone();
                self.extend_route(&goals, &pose);
                if goals.contains(&self.route.last()) {
                    self.phase = Phase::Returning;
                }
            }
            Phase::Returning => {
                self.extend_route(&[self.start], &pose);
                if self.route.is_finished() && self.route.last() == self.start {
                    self.plan_fast_run(&pose)?;
                }
            }
            Phase::SpeedRun => {
                if self.route.is_finished() {
                    self.phase = Phase::Done;
                }
            }
            Phase::Done | Phase::Unknown(_) => {}
        }
        // standing at the end of the route in a cell not yet seen whole: look at what is missing
        let end = self.route.last();
        if self.route.is_finished()
            && let Some(unseen) = Dir::ALL
                .into_iter()
                .find(|&dir| self.map.wall(end, dir) == Wall::Unknown)
        {
            self.route.face(unseen);
        }
        if self.phase == Phase::Done {
            return Ok((Command::Stop, "Done: fast run over".to_owned()));
        }

        let (command, doing) = self.route.drive(
            &self.geometry,
            &pose,
            frame.odometry.forward_speed,
            &self.driving,
            self.tick_period,
        )?;
        Ok((command, self.status(doing)))
    }

    /// Records the wall the robot crossed when it moved to another cell as open: it drove through it.
    fn note_cell(&mut self, pose: &Pose) {
        let Some(cell) = self.geometry.cell_at(pose.x_m, pose.y_m) else {
            return;
        };
        if let Some(dir) = Dir::between(self.cell, cell) {
            self.map.set(self.cell, dir, Wall::Open);
        }
        self.cell = cell;
    }

    /// Adds cells to the route toward the nearest of `targets` while its last cell's walls are all seen.
    ///
    /// Each cell added is the neighbour of the last nearest the targets by flood fill, with unseen walls taken as
    /// open, through a wall seen to be open. A route that has reached a target stays there.
    fn extend_route(&mut self, targets: &[Cell], pose: &Pose) {
        while self.route.cells_ahead() < PLAN_AHEAD_CELLS {
            let end = self.route.last();
            if targets.contains(&end) || !self.map.is_known(end) {
                return;
            }
            let heading = self
                .route
                .end_heading()
                .unwrap_or_else(|| pose.nearest_dir().0);
            let distances = self.map.flood(targets, Unseen::Open);
            let Some(next) = self.map.next_cell(end, heading, &distances) else {
                return;
            };
            self.route.push(next);
        }
    }

    /// Sets out on the fast run from the start: the shortest path to the goal over walls seen to be open.
    fn plan_fast_run(&mut self, pose: &Pose) -> Result<(), SolverFault> {
        let path = self
            .map
            .known_path(self.start, pose.nearest_dir().0, &self.goals)
            .ok_or(SolverFault::Unsupported)?;
        self.route = Route::through(path).ok_or(SolverFault::Unsupported)?;
        self.driving = FAST.within_grip(&self.geometry);
        self.phase = Phase::SpeedRun;
        Ok(())
    }

    /// The status line: the phase, what the robot does and how far it has to go.
    fn status(&self, doing: Doing) -> String {
        let (phase, targets): (&str, &[Cell]) = match self.phase {
            Phase::Returning => ("Returning", std::slice::from_ref(&self.start)),
            Phase::SpeedRun => ("Fast run", &self.goals),
            _ => ("Searching", &self.goals),
        };
        let doing = match doing {
            Doing::Holding => "waiting",
            Doing::Turning => "turning",
            Doing::Driving => "driving",
        };
        let cells = self.map.flood(targets, Unseen::Open).get(self.cell);
        format!("{phase}: {doing}, {cells} cells to go")
    }
}
