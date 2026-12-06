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
//!    zig-zags and turns wide where the walls leave room.
//!
//! The robot commits only to a cell whose walls it has all seen, so it never drives into a wall it has yet to find.
//! It slows into a cell not seen whole, in case it has to turn there; with [`Options::per_cell_braking`] off, only
//! where it might turn there, still able to stop at the cell's centre.
//! `sense.rs` reads the walls from the rangefinders, and `drive.rs` drives the route. `main.rs` serves the solver to
//! the simulator as a program of its own. `mmsim` and `mmsim-gui` link this library and serve the solver inside their
//! own process (`mm-builtin`), as the tests do (`tests/it/solves_mazes.rs`).
//!
//! Another solver can drive the fast run its own way on this library: a [`FastRun`] reshapes the planned line and
//! may answer a tick of the fast run with a command of its own. The reference solver drives the line as planned
//! ([`Grip`]); the kansei solver (`examples/kansei_rust`) drifts through the corners.

mod drive;
mod geometry;
mod maze;
mod plan;
mod sense;
pub mod settings;
pub mod units;

pub use drive::{LineTick, Motion, SAMPLE_M, Sample, YAW_RATE_MAX};
pub use geometry::{Geometry, wrap};
pub use plan::{Clearance, Kind, Plan};

use drive::{Arrival, Doing, Driving, FAST, Route, SEARCH};
use geometry::Pose;
use maze::{Dir, Wall, WallMap};
use micromouse_sdk::MicromouseSolver;
use micromouse_sdk::mm_api::{
    Cell, Command, ConfigOwned, Period, Phase, ReplyOwned, SensorFrame, SolverFault,
};
use micromouse_sdk::settings::{Linked, Module};
use std::fmt::Debug;
use units::mps;

/// The solver's name, as it reports it.
pub const NAME: &str = "Rust Reference Solver (flood fill)";

/// The route holds at most this many cells ahead of the robot's: enough to drive on without slowing, few enough to
/// take each decision with what the robot has just seen.
const PLAN_AHEAD_CELLS: usize = 3;

/// How a solver on this library drives its fast run: the search and the way back stay the reference solver's.
///
/// The solver plans the fast run's line, hands it to [`FastRun::prepare`] and drives it. At each tick of the fast
/// run it works out how it would follow the line and asks [`FastRun::drive`] first. A fresh clone of the solver's
/// `FastRun` drives each run.
pub trait FastRun: Clone + Debug + Send {
    /// The solver's name, as it reports it.
    fn name(&self) -> &'static str;

    /// Prepares to drive `plan`, the fast run's line, with the robot of `geometry`; it may reshape the line.
    /// `clearance` says where the robot's footprint clears the walls the solver has seen.
    fn prepare(&mut self, plan: &mut Plan, geometry: &Geometry, clearance: &Clearance<'_>);

    /// The command for a tick of the fast run, or `None` to follow the line as planned.
    ///
    /// # Errors
    ///
    /// [`SolverFault::BadAnswer`] when the command does not fit the contract.
    fn drive(&mut self, tick: &LineTick<'_>) -> Result<Option<Command>, SolverFault>;
}

/// The reference solver's fast run: the line as planned, the tyres gripping.
#[derive(Debug, Clone, Copy, Default)]
pub struct Grip;

impl FastRun for Grip {
    fn name(&self) -> &'static str {
        NAME
    }

    fn prepare(&mut self, _plan: &mut Plan, _geometry: &Geometry, _clearance: &Clearance<'_>) {}

    fn drive(&mut self, _tick: &LineTick<'_>) -> Result<Option<Command>, SolverFault> {
        Ok(None)
    }
}

/// How the solver searches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// Brake toward the end of each cell during the search and replan there, as the robot always did. On by default.
    ///
    /// Off: keep the speed through the cells the robot is sure to drive straight through, and brake only for a turn
    /// or for a cell whose walls are not all seen yet. The robot sees a cell's side walls only once it is in the
    /// cell, so it drives into such a cell at full speed only where it would go straight on even if every wall not
    /// seen were open. It can still stop at the cell's centre there; where the walls it then sees call for a turn
    /// after all, it stops and turns on the spot.
    pub per_cell_braking: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            per_cell_braking: true,
        }
    }
}

/// The reference solver, between runs or in one, driving its fast run as `F` says.
pub struct Solver<F: FastRun = Grip> {
    fast_run: F,
    options: Options,
    /// The settings the simulator sees, starting at `options`; `init` takes them into `options`.
    settings: Linked<settings::SettingsServer>,
    run: Option<Run<F>>,
}

impl<F: FastRun> Debug for Solver<F> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Solver")
            .field("fast_run", &self.fast_run)
            .field("options", &self.options)
            .field("run", &self.run)
            .finish_non_exhaustive()
    }
}

impl<F: FastRun + Default> Default for Solver<F> {
    fn default() -> Self {
        Self::with(F::default())
    }
}

impl Solver {
    /// The reference solver before its first run, braking toward the end of each cell.
    pub fn new() -> Self {
        Self::default()
    }
}

impl<F: FastRun> Solver<F> {
    /// A solver before its first run, driving its fast run as `fast_run` says, with the default options.
    pub fn with(fast_run: F) -> Self {
        Self::with_options(fast_run, Options::default())
    }

    /// A solver before its first run, driving its fast run as `fast_run` says and searching with `options`; its
    /// settings start at them.
    pub fn with_options(fast_run: F, options: Options) -> Self {
        let values = settings::Values {
            per_cell_braking: options.per_cell_braking,
        };
        Self {
            fast_run,
            options,
            settings: settings::served(values),
            run: None,
        }
    }
}

/// One run: the maze as the solver knows it and what the robot is doing.
#[derive(Debug)]
struct Run<F: FastRun> {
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
    /// The robot came too fast for the turn its route takes next and stops in the route's last cell, to turn on the
    /// spot there.
    stopping_to_turn: bool,
    /// How the solver searches.
    options: Options,
    /// The fast run's plan: how many moves it has and how long it should take, in seconds.
    planned: Option<(usize, f32)>,
    /// How the fast run is driven.
    fast_run: F,
}

impl<F: FastRun> MicromouseSolver for Solver<F> {
    fn name(&self) -> &str {
        self.fast_run.name()
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        self.options.per_cell_braking = settings::values(&self.settings).per_cell_braking;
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
            stopping_to_turn: false,
            options: self.options,
            planned: None,
            fast_run: self.fast_run.clone(),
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

    fn settings(&mut self) -> Option<&mut dyn Module> {
        Some(settings::module(&mut self.settings))
    }
}

impl<F: FastRun> Run<F> {
    /// One tick: map what the sensors see, plan, and drive.
    fn step(&mut self, frame: &SensorFrame) -> Result<(Command, String), SolverFault> {
        let pose = Pose::of(frame);
        self.note_cell(&pose);
        sense::observe(&mut self.map, &self.geometry, &pose, &frame.ranges);
        let motion = Motion {
            forward: frame.odometry.forward_speed,
            lateral_mps: mps(frame.odometry.lateral_speed),
            slipping: frame.slipping,
        };

        match self.phase {
            Phase::Idle | Phase::Exploring => {
                let goals = self.goals.clone();
                self.extend_route(&goals, &pose, &motion);
                if goals.contains(&self.route.last()) {
                    self.phase = Phase::Returning;
                }
            }
            Phase::Returning => {
                self.extend_route(&[self.start], &pose, &motion);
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
        if !self.options.per_cell_braking {
            let arrival = self.arrival();
            self.route.arrive(arrival);
        }

        let fast_run = &mut self.fast_run;
        let (command, doing) = self.route.drive(
            &self.geometry,
            (&pose, &motion),
            &self.driving,
            self.tick_period,
            |tick| fast_run.drive(tick),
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
    /// open, through a wall seen to be open. A route that has reached a target stays there. Without
    /// [`Options::per_cell_braking`], the robot may come too fast for a turn it did not expect; the route then waits
    /// until the robot stands in its last cell, from where it turns on the spot.
    fn extend_route(&mut self, targets: &[Cell], pose: &Pose, motion: &Motion) {
        if self.stopping_to_turn {
            if !self.route.is_finished() {
                return;
            }
            self.stopping_to_turn = false;
        }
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
            let speed_mps = mps(motion.forward);
            if !self.options.per_cell_braking
                && !self
                    .route
                    .can_drive_on_to(next, &self.geometry, pose, speed_mps, &self.driving)
            {
                self.stopping_to_turn = true;
                return;
            }
            self.route.push(next);
        }
    }

    /// How the robot drives up to the end of its route while it searches or returns without
    /// [`Options::per_cell_braking`].
    ///
    /// It slows for a corner in the last cell only where it may turn there: where the cell is not seen whole, and
    /// the flood fill would turn there if every wall of the cell not seen were open. In a cell seen whole it either
    /// drives on, the route going on, or stops at the centre first.
    fn arrival(&self) -> Arrival {
        let targets: &[Cell] = match self.phase {
            Phase::Returning => std::slice::from_ref(&self.start),
            _ => &self.goals,
        };
        let end = self.route.last();
        if targets.contains(&end) || self.map.is_known(end) {
            return Arrival::NoTurn;
        }
        let Some(heading) = self.route.end_heading() else {
            return Arrival::MayTurn;
        };
        let distances = self.map.flood(targets);
        match self.map.hopeful_next_cell(end, heading, &distances) {
            Some(next) if Dir::between(end, next) == Some(heading) => Arrival::NoTurn,
            _ => Arrival::MayTurn,
        }
    }

    /// Sets out on the fast run from the start: the quickest line to the goal over walls seen to be open.
    fn plan_fast_run(&mut self, pose: &Pose) -> Result<(), SolverFault> {
        let driving = FAST.within_grip(&self.geometry);
        let limits = plan::Limits::of(&driving, &self.geometry);
        let mut plan = plan::fast_run(
            &self.map,
            &self.geometry,
            limits,
            (self.start, pose.yaw_rad),
            &self.goals,
        )
        .ok_or(SolverFault::Unsupported)?;
        let clearance = Clearance::new(&self.map, &self.geometry);
        self.fast_run.prepare(&mut plan, &self.geometry, &clearance);
        self.planned = Some((plan.moves.len(), plan.estimate_s));
        self.route = Route::planned(&self.geometry, plan.line).ok_or(SolverFault::Unsupported)?;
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
        match self.planned {
            Some((moves, estimate_s)) if self.phase == Phase::SpeedRun => {
                format!("{phase}, {moves} moves in {estimate_s:.1} s: {doing}, {cells} cells to go")
            }
            _ => format!("{phase}: {doing}, {cells} cells to go"),
        }
    }
}
