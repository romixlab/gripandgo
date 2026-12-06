//! The reference solver in the simulator, headless: it reaches the goal, drives back to the start, and its fast run
//! reaches the goal sooner than the search did, all without touching a wall or sliding.

use micromouse_sdk::mm_api::Phase;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use rust_reference_solver::{Grip, Options, Solver};
use std::path::PathBuf;

/// When the fast run started and when it reached the goal, in physics steps, and how long its tyres slid.
struct FastRun {
    maze: Maze,
    phase: Phase,
    started: Option<u64>,
    arrived: Option<u64>,
    /// The physics steps of the fast run in which the tyres slid.
    sliding_steps: u64,
}

impl SessionObserver for FastRun {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        if tick.phase == Phase::SpeedRun && self.phase != Phase::SpeedRun {
            self.started = Some(tick.step);
        }
        self.phase = tick.phase;
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        if self.started.is_none() || self.arrived.is_some() {
            return;
        }
        if step.state.is_slipping {
            self.sliding_steps += 1;
        }
        let (col, row) = step.cell;
        if !self.maze.is_goal(col, row) {
            return;
        }
        // arrived as the simulator counts the first arrival: near the goal cell's centre
        let (x, y) = self.maze.cell_center_m(col, row);
        let off_m = (step.state.x.raw() - x).hypot(step.state.y.raw() - y);
        if off_m < 0.42 * self.maze.cell_size_m {
            self.arrived = Some(step.step);
        }
    }
}

/// Runs the solver on `maze`, searching with `options`, and checks its search, return and fast run; the times are in
/// the messages.
fn solves(maze: Maze, options: Options) {
    let name = maze.name.clone();
    let settings = SimSettings {
        max_time_s: 400.0,
        ..SimSettings::default()
    };
    let step_s = 1.0 / settings.physics_rate_hz();
    let mut session = SimulationSession::new(
        maze.clone(),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        settings,
        SolverLink::in_process(Solver::with_options(Grip, options))
            .expect("the solver serves in this process"),
    )
    .expect("the solver takes the maze");
    let mut fast_run = FastRun {
        maze,
        phase: Phase::Idle,
        started: None,
        arrived: None,
        sliding_steps: 0,
    };
    let summary = session
        .run_observed(false, &mut fast_run)
        .unwrap_or_else(|e| panic!("{name}: the run failed: {e}"));

    let first_arrival_s = summary
        .first_goal_time_s
        .unwrap_or_else(|| panic!("{name}: the search did not reach the goal"));
    let started = fast_run.started.unwrap_or_else(|| {
        panic!("{name}: no fast run, the search reached the goal at {first_arrival_s:.1} s")
    });
    let arrived = fast_run
        .arrived
        .unwrap_or_else(|| panic!("{name}: the fast run did not reach the goal"));
    let fast_run_s = (arrived - started) as f32 * step_s;
    let sliding_s = fast_run.sliding_steps as f32 * step_s;
    let report = format!(
        "{name}, per-cell braking {}: first arrival {first_arrival_s:.2} s, fast run {fast_run_s:.2} s, run over at \
         {:.1} s, {} collisions; the tyres slid {sliding_s:.2} s",
        options.per_cell_braking, summary.total_sim_time_s, summary.collision_count,
    );
    #[expect(
        clippy::print_stdout,
        reason = "the run's times, shown with --nocapture"
    )]
    {
        println!("{report}");
    }
    assert!(
        summary.solver_completed,
        "{report}: the solver did not stop in the goal"
    );
    assert!(
        fast_run_s < first_arrival_s,
        "{report}: the fast run is no faster"
    );
    assert_eq!(summary.collision_count, 0, "{report}: the robot hit a wall");
    assert!(sliding_s == 0.0, "{report}: the fast run slid");
}

/// The APEC Classic 16x16 maze.
fn apec() -> Maze {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/mazes/apec_classic_16x16.maze");
    Maze::load_from_path(&path).expect("the bundled maze loads")
}

#[test]
fn it_solves_the_apec_classic_maze() {
    solves(apec(), Options::default());
}

#[test]
fn it_solves_a_random_maze() {
    solves(Maze::generate_solvable(16, 16, 2026), Options::default());
}

/// Six cells up from the start, a right turn, and six cells along to the goal: one corner.
pub(crate) const L_MAZE: &str = "\
+---+---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+---+---+---+---+---+---+---+---+
|                         G |   |
+   +---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+   +---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+   +---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+   +---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+   +---+---+---+---+---+---+---+
|   |   |   |   |   |   |   |   |
+   +---+---+---+---+---+---+---+
| S |   |   |   |   |   |   |   |
+---+---+---+---+---+---+---+---+
";

#[test]
fn it_solves_the_mazes_without_per_cell_braking() {
    let options = Options {
        per_cell_braking: false,
    };
    solves(apec(), options);
    solves(Maze::generate_solvable(16, 16, 2026), options);
    solves(
        Maze::from_ascii(L_MAZE, "L").expect("the L maze parses"),
        options,
    );
}
