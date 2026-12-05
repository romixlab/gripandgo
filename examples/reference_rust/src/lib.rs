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
//! 3. Fast run: the quickest line over walls seen to be open, driven fast (`plan.rs`). It runs diagonally through
//!    zig-zags and turns wide where the walls leave room. With [`Options::kansei`] it drifts through its corners,
//!    the tyres sliding (`kansei.rs`).
//!
//! The robot commits only to a cell whose walls it has all seen, so it never drives into a wall it has yet to find.
//! `sense.rs` reads the walls from the rangefinders, and `drive.rs` drives the route. `main.rs` serves the solver to
//! the simulator as a program of its own. `mmsim` and `mmsim-gui` link this library and serve the solver inside their
//! own process (`mm-builtin`), as the tests do (`tests/it/solves_mazes.rs`).

mod drive;
mod geometry;
mod kansei;
mod maze;
mod plan;
mod sense;
mod units;

use drive::{Doing, Driving, FAST, Motion, Route, SEARCH};
use geometry::{Geometry, Pose};
use kansei::Kansei;
use maze::{Dir, Wall, WallMap};
use micromouse_sdk::MicromouseSolver;
use micromouse_sdk::mm_api::{
    Cell, Command, ConfigOwned, Period, Phase, ReplyOwned, SensorFrame, SolverFault,
};
use units::mps;

/// The solver's name, as it reports it.
pub const NAME: &str = "Rust Reference Solver (flood fill)";
/// The solver's name with [`Options::kansei`], as it reports it.
pub const KANSEI_NAME: &str = "Rust Reference Solver (kansei drift)";

/// The route holds at most this many cells ahead of the robot's: enough to drive on without slowing, few enough to
/// take each decision with what the robot has just seen.
const PLAN_AHEAD_CELLS: usize = 3;

/// How the solver drives.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Options {
    /// The fast run drifts through its corners, the body turned into each turn and the tyres sliding, where the
    /// walls leave room (`kansei.rs`). The drift is for the show: the fast run takes about as long.
    pub kansei: bool,
}

/// The reference solver, between runs or in one.
#[derive(Debug, Default)]
pub struct Solver {
    options: Options,
    run: Option<Run>,
}

impl Solver {
    /// A solver before its first run, with the default options: no drift.
    pub fn new() -> Self {
        Self::default()
    }

    /// A solver before its first run, driving with `options`.
    pub fn with(options: Options) -> Self {
        Self { options, run: None }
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
    /// The fast run's plan: how many moves it has and how long it should take, in seconds.
    fast_run: Option<(usize, f32)>,
    /// How the solver drives.
    options: Options,
}

impl MicromouseSolver for Solver {
    fn name(&self) -> &'static str {
        if self.options.kansei {
            KANSEI_NAME
        } else {
            NAME
        }
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        let map = WallMap::new(config.maze_width, config.maze_height)
            .without_posts(&config.absent_posts)
            .ok_or(SolverFault::Unsupported)?;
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
            fast_run: None,
            options: self.options,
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

        let motion = Motion {
            forward: frame.odometry.forward_speed,
            lateral_mps: mps(frame.odometry.lateral_speed),
            slipping: frame.slipping,
        };
        let (command, doing) = self.route.drive(
            &self.geometry,
            &pose,
            &motion,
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
            let distances = self.map.flood(targets);
            let Some(next) = self.map.next_cell(end, heading, &distances) else {
                return;
            };
            self.route.push(next);
        }
    }

    /// Sets out on the fast run from the start: the quickest line to the goal over walls seen to be open.
    fn plan_fast_run(&mut self, pose: &Pose) -> Result<(), SolverFault> {
        let driving = FAST.within_grip(&self.geometry);
        let kansei = self
            .options
            .kansei
            .then(|| Kansei::of(&self.geometry))
            .flatten();
        let limits = plan::Limits::of(&driving, &self.geometry).drifting(kansei);
        let plan = plan::fast_run(
            &self.map,
            &self.geometry,
            limits,
            (self.start, pose.yaw_rad),
            &self.goals,
        )
        .ok_or(SolverFault::Unsupported)?;
        self.fast_run = Some((plan.moves.len(), plan.estimate_s));
        self.route =
            Route::planned(&self.geometry, plan.line, kansei).ok_or(SolverFault::Unsupported)?;
        self.driving = driving;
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
        let cells = self.map.flood(targets).get(self.cell);
        match self.fast_run {
            Some((moves, estimate_s)) if self.phase == Phase::SpeedRun => {
                format!("{phase}, {moves} moves in {estimate_s:.1} s: {doing}, {cells} cells to go")
            }
            _ => format!("{phase}: {doing}, {cells} cells to go"),
        }
    }
}
