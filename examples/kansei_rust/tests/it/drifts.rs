//! The kansei solver's program in the simulator, headless, on the bundled mazes and on generated mazes, with the
//! classic mouse and the heavy prototype: it solves the maze without touching a wall, and its fast run slides sideways
//! through its corners.
//!
//! The runs go end to end: `mm-launch` starts the solver's program, as `mmsim` does for a solver given by its path,
//! and the simulator talks to it on a local socket.

use micromouse_sdk::mm_api::Phase;
use micromouse_sdk::mm_api::ww_si::exact_units::niche::RawValue;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use mm_launch::{Built, Host, start};
use std::path::PathBuf;

/// A slide counts as a drift from this slip angle on, in degrees.
const DRIFT_DEG_MIN: f32 = 10.0;

/// The fast run's slides, each from when the tyres break to when they grip again.
#[derive(Default)]
struct Slides {
    phase: Option<Phase>,
    started: Option<u64>,
    over: bool,
    /// The largest slip angle of each slide, in degrees, and how many physics steps it lasted.
    slides: Vec<(f32, u64)>,
    sliding: bool,
}

impl SessionObserver for Slides {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        if tick.phase == Phase::SpeedRun && self.phase != Some(Phase::SpeedRun) {
            self.started = Some(tick.step);
        }
        if tick.phase == Phase::Done {
            self.over = true;
        }
        self.phase = Some(tick.phase);
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        if self.started.is_none() || self.over {
            return;
        }
        let state = step.state;
        if !state.is_slipping {
            self.sliding = false;
            return;
        }
        let slip_deg = state.slip_angle.raw().abs();
        match self.slides.last_mut() {
            Some((peak, steps)) if self.sliding => {
                *peak = peak.max(slip_deg);
                *steps += 1;
            }
            _ => self.slides.push((slip_deg, 1)),
        }
        self.sliding = true;
    }
}

/// What a run gave: its numbers and its fast run's slides.
struct Ran {
    /// The run's numbers in words, for the messages.
    report: String,
    /// The fast run's drifts: the largest slip angle of each slide past [`DRIFT_DEG_MIN`], in degrees.
    drifts_deg: Vec<f32>,
}

fn assets() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets")
}

/// Runs the kansei solver's program on `maze` with the bundled robot `robot` and checks that it solves the maze
/// without touching a wall.
fn run(maze: Maze, robot: &str) -> Ran {
    let (profile, cad) = RobotProfile::load_toml(&assets().join(format!("models/{robot}.toml")))
        .expect("the bundled robot loads");
    let settings = SimSettings {
        max_time_s: 400.0,
        ..SimSettings::default()
    };
    let name = maze.name.clone();
    let program = Built::Program(PathBuf::from(env!("CARGO_BIN_EXE_rust-kansei-solver")));
    let host = Host::this_program().expect("this test's executable");
    let link: SolverLink = start(&program, &host).expect("the program starts and serves");
    let mut session = SimulationSession::new(maze, profile, cad, settings, link)
        .expect("the solver takes the maze");
    let mut slides = Slides::default();
    let summary = session
        .run_observed(false, &mut slides)
        .unwrap_or_else(|e| panic!("{name} with {robot}: the run failed: {e}"));
    let drifts_deg: Vec<f32> = slides
        .slides
        .iter()
        .map(|&(peak, _)| peak)
        .filter(|&peak| peak >= DRIFT_DEG_MIN)
        .collect();
    let report = format!(
        "{name} with {robot}: first arrival {:?} s, over at {:.1} s, {} collisions; drifts at {:.0?} degrees",
        summary.first_goal_time_s, summary.total_sim_time_s, summary.collision_count, drifts_deg
    );
    #[expect(
        clippy::print_stdout,
        reason = "the run's drifts, shown with --nocapture"
    )]
    {
        println!("{report}");
    }
    assert!(
        summary.solver_completed,
        "{report}: the solver did not stop in the goal"
    );
    assert_eq!(summary.collision_count, 0, "{report}: the robot hit a wall");
    Ran { report, drifts_deg }
}

fn bundled(file: &str) -> Maze {
    Maze::load_from_path(&assets().join(format!("mazes/{file}.maze")))
        .expect("the bundled maze loads")
}

/// Checks that the fast run drifted at least `count` times, the largest at `deg_min` degrees or more.
fn drifts(ran: &Ran, count: usize, deg_min: f32) {
    let largest = ran.drifts_deg.iter().copied().fold(0.0, f32::max);
    assert!(
        ran.drifts_deg.len() >= count,
        "{}: fewer than {count} drifts",
        ran.report
    );
    assert!(
        largest >= deg_min,
        "{}: no drift reached {deg_min} degrees",
        ran.report
    );
}

/// Runs the bundled robot `robot` on the bundled maze `file` and checks that its fast run drifts at least twice, the
/// largest drift past 15 degrees.
fn drifts_through(file: &str, robot: &str) {
    let ran = run(bundled(file), robot);
    drifts(&ran, 2, 15.0);
}

#[test]
fn the_classic_mouse_drifts_through_the_apec_maze() {
    drifts_through("apec_classic_16x16", "classic_mouse");
}

#[test]
fn the_classic_mouse_drifts_through_the_cornering_benchmark() {
    drifts_through("cornering_benchmark_12x12", "classic_mouse");
}

#[test]
fn the_classic_mouse_drifts_through_the_japan_slalom() {
    drifts_through("japan_slalom_16x16", "classic_mouse");
}

#[test]
fn the_classic_mouse_drifts_through_the_quick_sprint() {
    drifts_through("quick_sprint_8x8", "classic_mouse");
}

#[test]
fn the_heavy_prototype_drifts_through_the_apec_maze() {
    drifts_through("apec_classic_16x16", "heavy_proto");
}

#[test]
fn the_heavy_prototype_drifts_through_the_quick_sprint() {
    drifts_through("quick_sprint_8x8", "heavy_proto");
}

#[test]
fn the_classic_mouse_drifts_through_generated_mazes() {
    for seed in [1, 2, 3] {
        let ran = run(Maze::generate_solvable(16, 16, seed), "classic_mouse");
        drifts(&ran, 1, 15.0);
    }
}
