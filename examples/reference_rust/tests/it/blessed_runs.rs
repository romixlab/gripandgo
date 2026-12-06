//! The reference solver's runs stay bit for bit as blessed: every tick's answer and every physics step's pose, on the
//! bundled mazes with the bundled robots. `MM_BLESS=1` writes the blessed digests anew, for a change meant to alter
//! the runs.

use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use rust_reference_solver::Solver;
use std::fs;
use std::path::PathBuf;

/// The bundled robots, each run on every bundled maze.
const ROBOTS: [&str; 3] = ["classic_mouse", "featherweight_racer", "heavy_proto"];

/// FNV-1a over every tick's answer and every step's pose bits: one number for a whole run.
struct Digest(u64);

impl Digest {
    fn add(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
}

impl SessionObserver for Digest {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        let reply = tick.reply;
        let line = format!("{:?} {:?} {}", tick.phase, reply.command, reply.status);
        self.add(line.as_bytes());
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        let state = step.state;
        for value in [state.x.raw(), state.y.raw(), state.yaw.get()] {
            self.add(&value.to_bits().to_le_bytes());
        }
    }
}

fn assets() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets")
}

/// Runs the reference solver on `maze` with the bundled robot `robot` and checks the run against its blessed digest.
fn matches_blessed(maze: Maze, robot: &str) {
    let (profile, cad) = RobotProfile::load_toml(&assets().join(format!("models/{robot}.toml")))
        .expect("the bundled robot loads");
    let settings = SimSettings {
        max_time_s: 400.0,
        ..SimSettings::default()
    };
    let name = maze.name.clone();
    let mut session = SimulationSession::new(
        maze,
        profile,
        cad,
        settings,
        SolverLink::in_process(Solver::new()).expect("served in this process"),
    )
    .expect("the solver takes the maze");
    let mut digest = Digest(0xcbf2_9ce4_8422_2325);
    let summary = session
        .run_observed(false, &mut digest)
        .expect("the run completes");
    let run = format!(
        "{name} with {robot}: digest {:016x}, first arrival {:?} s, over at {} s, {} collisions\n",
        digest.0, summary.first_goal_time_s, summary.total_sim_time_s, summary.collision_count
    );
    let slug: String = name
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join(format!("tests/it/blessed/{slug}-{robot}.txt"));
    if std::env::var_os("MM_BLESS").is_some() {
        fs::write(&path, &run).expect("the blessed digest is written");
        return;
    }
    let blessed = fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e}; MM_BLESS=1 writes it", path.display()));
    assert_eq!(run, blessed, "the run differs from the blessed one");
}

fn bundled(file: &str) -> Maze {
    Maze::load_from_path(&assets().join(format!("mazes/{file}.maze")))
        .expect("the bundled maze loads")
}

#[test]
fn the_apec_runs_are_as_blessed() {
    for robot in ROBOTS {
        matches_blessed(bundled("apec_classic_16x16"), robot);
    }
}

#[test]
fn the_cornering_benchmark_runs_are_as_blessed() {
    for robot in ROBOTS {
        matches_blessed(bundled("cornering_benchmark_12x12"), robot);
    }
}

#[test]
fn the_japan_slalom_runs_are_as_blessed() {
    for robot in ROBOTS {
        matches_blessed(bundled("japan_slalom_16x16"), robot);
    }
}

#[test]
fn the_quick_sprint_runs_are_as_blessed() {
    for robot in ROBOTS {
        matches_blessed(bundled("quick_sprint_8x8"), robot);
    }
}

#[test]
fn the_generated_maze_runs_are_as_blessed() {
    for seed in [1, 2, 3, 2026] {
        matches_blessed(Maze::generate_solvable(16, 16, seed), "classic_mouse");
    }
}
