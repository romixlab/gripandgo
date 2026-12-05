//! The reference solver gives the same run in the simulator's process as in a process of its own: `mmsim` and
//! `mmsim-gui` serve it in process, and its program serves it on a local socket.

use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use mm_launch::{Built, Host, start};
use rust_reference_solver::Solver;
use std::path::PathBuf;

/// Every solver tick's answer and every physics step's pose, as the run gave them.
#[derive(Default)]
struct Trace {
    /// The phase, command and status of each tick.
    ticks: Vec<String>,
    /// The bits of x, y and the heading after each step.
    poses: Vec<[u32; 3]>,
}

impl SessionObserver for Trace {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        let reply = tick.reply;
        let line = format!("{:?} {:?} {}", tick.phase, reply.command, reply.status);
        self.ticks.push(line);
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        let state = step.state;
        let pose = [state.x.raw(), state.y.raw(), state.yaw.get()].map(f32::to_bits);
        self.poses.push(pose);
    }
}

/// The whole run of the solver `link` serves on a generated maze: its trace and its summary.
fn run(link: SolverLink) -> (Trace, String) {
    let settings = SimSettings {
        max_time_s: 400.0,
        ..SimSettings::default()
    };
    let mut session = SimulationSession::new(
        Maze::generate_solvable(16, 16, 2026),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        settings,
        link,
    )
    .expect("the solver takes the maze");
    let mut trace = Trace::default();
    let summary = session
        .run_observed(false, &mut trace)
        .expect("the run completes");
    assert!(summary.solver_completed, "the fast run ends in the goal");
    (trace, format!("{summary:?}"))
}

#[test]
fn the_run_in_process_is_the_run_of_the_program() {
    let in_process = run(SolverLink::in_process(Solver::new()).expect("served in this process"));

    let program = Built::Program(PathBuf::from(env!("CARGO_BIN_EXE_rust-reference-solver")));
    let host = Host::this_program().expect("this test's executable");
    let process = run(start(&program, &host).expect("the program starts and serves"));

    assert_eq!(in_process.1, process.1, "the same summary");
    assert_eq!(
        in_process.0.ticks.len(),
        process.0.ticks.len(),
        "as many ticks"
    );
    assert!(
        in_process.0.ticks == process.0.ticks,
        "the same answers at every tick"
    );
    assert!(
        in_process.0.poses == process.0.poses,
        "the same pose at every physics step"
    );
}
