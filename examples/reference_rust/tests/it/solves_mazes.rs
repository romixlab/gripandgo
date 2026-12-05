//! The reference solver in the simulator, headless: it reaches the goal, drives back to the start, and its fast run
//! reaches the goal sooner than the search did, all without touching a wall. With kansei drift, the fast run slides
//! through its corners and grips again after each.

use micromouse_sdk::mm_api::Phase;
use micromouse_sdk::mm_api::ww_si::exact_units::niche::RawValue;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use rust_reference_solver::{Options, Solver};
use std::path::PathBuf;

/// When the fast run started and when it reached the goal, in physics steps, and how its tyres slid.
struct FastRun {
    maze: Maze,
    phase: Phase,
    started: Option<u64>,
    arrived: Option<u64>,
    /// The physics steps of the fast run in which the tyres slid.
    sliding_steps: u64,
    /// The largest angle between the robot's heading and its motion while the tyres slid, in degrees.
    slip_deg_max: f32,
    /// The last physics step of the fast run in which the tyres slid.
    slid_last: Option<u64>,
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
            self.slip_deg_max = self.slip_deg_max.max(step.state.slip_angle.raw().abs());
            self.slid_last = Some(step.step);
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

/// A run's numbers, in seconds and degrees.
#[derive(Debug)]
struct Solved {
    /// The fast run's time from its start to the goal.
    fast_run_s: f32,
    /// How long the tyres slid in the fast run.
    sliding_s: f32,
    /// The largest slip angle in the fast run.
    slip_deg_max: f32,
    /// How long before the fast run reached the goal the tyres last slid; `None` when they never slid.
    gripping_s: Option<f32>,
    /// The run's numbers in words.
    report: String,
}

/// Runs the solver with `options` on `maze` and checks its search, return and fast run; the times are in the
/// messages.
fn solves(maze: Maze, options: Options) -> Solved {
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
        SolverLink::in_process(Solver::with(options)).expect("the solver serves in this process"),
    )
    .expect("the solver takes the maze");
    let mut fast_run = FastRun {
        maze,
        phase: Phase::Idle,
        started: None,
        arrived: None,
        sliding_steps: 0,
        slip_deg_max: 0.0,
        slid_last: None,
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
        "{name}, kansei {}: first arrival {first_arrival_s:.2} s, fast run {fast_run_s:.2} s, run over at {:.1} s, \
         {} collisions; the tyres slid {sliding_s:.2} s, at up to {:.1} degrees",
        options.kansei, summary.total_sim_time_s, summary.collision_count, fast_run.slip_deg_max,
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
    Solved {
        fast_run_s,
        sliding_s,
        slip_deg_max: fast_run.slip_deg_max,
        gripping_s: fast_run
            .slid_last
            .map(|last| (arrived - last) as f32 * step_s),
        report,
    }
}

/// The APEC Classic 16x16 maze.
fn apec() -> Maze {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/mazes/apec_classic_16x16.maze");
    Maze::load_from_path(&path).expect("the bundled maze loads")
}

/// Checks the solver on `maze` gripping, then with kansei drift: the drifted fast run slid through its corners and
/// is about as quick as the gripping one, which never slid.
fn drifts(maze: &Maze) {
    let gripping = solves(maze.clone(), Options::default());
    assert!(
        gripping.sliding_s == 0.0,
        "{}: the gripping fast run slid",
        gripping.report
    );
    let drifted = solves(maze.clone(), Options { kansei: true });
    assert!(
        drifted.slip_deg_max > 10.0,
        "{}: the drift slid at less than 10 degrees",
        drifted.report
    );
    assert!(
        drifted.fast_run_s < 1.1 * gripping.fast_run_s,
        "{}: the drift took much longer than {:.2} s",
        drifted.report,
        gripping.fast_run_s
    );
}

#[test]
fn it_solves_the_apec_classic_maze_gripping_and_drifting() {
    drifts(&apec());
}

#[test]
fn it_solves_a_random_maze_gripping_and_drifting() {
    drifts(&Maze::generate_solvable(16, 16, 2026));
}

/// Six cells up from the start, a right turn, and six cells along to the goal: one corner.
const L_MAZE: &str = "\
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
fn a_drifted_corner_slides_and_grips_again_after_it() {
    let maze = Maze::from_ascii(L_MAZE, "L").expect("the L maze parses");
    let drifted = solves(maze, Options { kansei: true });
    assert!(
        drifted.slip_deg_max > 10.0,
        "{}: the corner slid at less than 10 degrees",
        drifted.report
    );
    let gripping_s = drifted
        .gripping_s
        .unwrap_or_else(|| panic!("{}: the tyres never slid", drifted.report));
    // the straight after the corner is five cells long
    assert!(
        gripping_s > 0.3,
        "{}: the tyres slid until {gripping_s:.2} s before the goal",
        drifted.report
    );
}
