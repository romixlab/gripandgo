//! Rust starter template for a micromouse solver.
//!
//! A solver program: `main` hands the solver to `micromouse_sdk::run`, which serves it to the simulator. It drives
//! the wheels on their own, cruising down open corridors and pivoting toward the more open side when blocked:
//! replace `step` with your own maze solving.

use micromouse_sdk::mm_api::ww_si::prefix::{Micro, One};
use micromouse_sdk::mm_api::ww_si::{Fixed, Rounding, units};
use micromouse_sdk::mm_api::{
    Acceleration, Command, ConfigOwned, Phase, ReplyOwned, SensorFrame, SolverFault, Speed,
};
use micromouse_sdk::{MicromouseSolver, RunError, run};

/// Open corridor ahead: more free range than 85 mm, in micrometres.
const FRONT_FREE_UM: i32 = 85_000;
const CRUISE_MPS: f32 = 0.70;

struct StarterRustTemplate {
    /// Half the wheel track, in metres.
    half_track_m: f32,
    phase: Phase,
}

/// A speed in m/s as the contract's integer micrometres per second.
fn speed(mps: f32) -> Result<Speed, SolverFault> {
    Fixed::<units::Speed, One, f32>::try_new(mps)
        .ok()
        .and_then(|v| v.to_rounded::<Micro, i32>(Rounding::NearestEven))
        .ok_or(SolverFault::BadAnswer)
}

/// Metres from the contract's micrometres.
fn metres(um: i32) -> f32 {
    Fixed::<units::Meter, Micro, i32>::bounded(um)
        .to_rounded::<One, f32>(Rounding::NearestEven)
        .map_or(0.0, Fixed::get)
}

impl StarterRustTemplate {
    fn wheels(
        &self,
        forward_mps: f32,
        yaw_rate_rps: f32,
        accel_mm_per_s2: i32,
        status: &str,
    ) -> Result<ReplyOwned, SolverFault> {
        let diff_mps = self.half_track_m * yaw_rate_rps;
        Ok(ReplyOwned {
            command: Command::Wheels {
                left: speed(forward_mps - diff_mps)?,
                right: speed(forward_mps + diff_mps)?,
                accel: Acceleration::bounded(accel_mm_per_s2),
            },
            status: status.to_owned(),
        })
    }
}

impl MicromouseSolver for StarterRustTemplate {
    fn name(&self) -> &'static str {
        "Rust SDK Starter Template"
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        self.half_track_m = 0.5 * metres(config.robot.wheel_track.get()).max(0.04);
        self.phase = Phase::Exploring;
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        let r = &frame.ranges;
        if frame.in_goal {
            self.phase = Phase::Done;
            return Ok(ReplyOwned {
                command: Command::Stop,
                status: "Goal Reached!".to_owned(),
            });
        }
        if !frame.walls.front && r.front.get() > FRONT_FREE_UM {
            let yaw_rate_rps = if frame.walls.left && frame.walls.right {
                ((metres(r.left.get()) - metres(r.right.get())) * 5.0).clamp(-3.0, 3.0)
            } else {
                0.0
            };
            return self.wheels(CRUISE_MPS, yaw_rate_rps, 4_500, "Rust Template: Forward");
        }
        let turn_rps = if r.left.get() >= r.right.get() {
            3.8
        } else {
            -3.8
        };
        self.wheels(0.0, turn_rps, 5_500, "Rust Template: Turn")
    }

    fn phase(&self) -> Phase {
        self.phase
    }

    // Settings, such as a top speed the simulator shows, sets between runs and records: declare them as a
    // wire_weaver API in a crate of their own and return its server from `settings`. The reference solver does,
    // with `examples/reference_settings` and `examples/reference_rust/src/settings.rs`.
}

fn main() -> Result<(), RunError> {
    run(StarterRustTemplate {
        half_track_m: 0.0325,
        phase: Phase::Idle,
    })
}
