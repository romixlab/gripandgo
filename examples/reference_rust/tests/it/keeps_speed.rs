//! The search up a long straight: with [`Options::per_cell_braking`], the robot slows at each cell it has yet to see
//! whole; without it, the robot keeps its speed through the cells it drives straight through.

use crate::solves_mazes::L_MAZE;
use micromouse_sdk::mm_api::{Command, Phase};
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use rust_reference_solver::{Grip, Options, Solver};

/// The L maze's cells, in metres.
const CELL_M: f32 = 0.18;
/// The search's first leg runs up column 0 from the start to row 6, where it turns; the window measured ends at the
/// centre of row 5, before the robot slows for that turn.
const WINDOW_END_M: f32 = 5.5 * CELL_M;

/// The commanded forward speed at each solver tick of the search while the robot drives up column 0.
#[derive(Default)]
struct FirstLeg {
    /// How far north the robot is, in metres, and the speed it was commanded, in m/s.
    speeds: Vec<(f32, f32)>,
    /// The robot has left column 0.
    left: bool,
}

impl SessionObserver for FirstLeg {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        if self.left || tick.phase != Phase::Exploring {
            return;
        }
        let odometry = &tick.frame.odometry;
        if odometry.cell.col != 0 {
            self.left = true;
            return;
        }
        if let Command::Twist { speed, .. } = tick.reply.command {
            let north_m = odometry.y.get().get() as f32 * 1e-6;
            self.speeds.push((north_m, speed.get() as f32 * 1e-6));
        }
    }

    fn physics_step(&mut self, _step: &PhysicsStep<'_>) {}
}

/// The speeds along the first leg, from the tick the robot first reached 98% of its top speed there up to
/// [`WINDOW_END_M`], with that top speed, in m/s.
fn cruising(options: Options) -> (Vec<f32>, f32) {
    let maze = Maze::from_ascii(L_MAZE, "L").expect("the L maze parses");
    let mut session = SimulationSession::new(
        maze,
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        SimSettings {
            max_time_s: 60.0,
            ..SimSettings::default()
        },
        SolverLink::in_process(Solver::with_options(Grip, options))
            .expect("the solver serves in this process"),
    )
    .expect("the solver takes the maze");
    let mut leg = FirstLeg::default();
    session
        .run_observed(false, &mut leg)
        .expect("the run goes through");
    let mut window: Vec<f32> = leg
        .speeds
        .iter()
        .filter(|&&(north_m, _)| north_m < WINDOW_END_M)
        .map(|&(_, speed_mps)| speed_mps)
        .collect();
    let peak_mps = window.iter().copied().fold(0.0, f32::max);
    let cruise_from = window
        .iter()
        .position(|&speed_mps| speed_mps >= 0.98 * peak_mps)
        .expect("the peak is in the window");
    (window.split_off(cruise_from), peak_mps)
}

#[test]
fn without_per_cell_braking_the_speed_holds_up_the_straight() {
    let (speeds, peak_mps) = cruising(Options {
        per_cell_braking: false,
    });
    let low_mps = speeds.iter().copied().fold(f32::INFINITY, f32::min);
    assert!(
        speeds.len() > 20,
        "{} ticks at cruising speed: the window is too short",
        speeds.len()
    );
    assert!(
        low_mps >= 0.98 * peak_mps,
        "the speed fell to {low_mps:.3} m/s from {peak_mps:.3} m/s up the straight"
    );
}

#[test]
fn with_per_cell_braking_the_speed_dips_at_each_cell() {
    let (speeds, peak_mps) = cruising(Options::default());
    // each time the speed falls below 90% of the peak from above 95% of it
    let mut dips = 0;
    let mut cruising = true;
    for &speed_mps in &speeds {
        if cruising && speed_mps < 0.9 * peak_mps {
            dips += 1;
            cruising = false;
        } else if speed_mps > 0.95 * peak_mps {
            cruising = true;
        }
    }
    // the cells' borders from row 1 to row 5: four once the robot cruises
    assert!(
        dips >= 3,
        "{dips} dips of more than 10% below {peak_mps:.3} m/s up the straight"
    );
}
