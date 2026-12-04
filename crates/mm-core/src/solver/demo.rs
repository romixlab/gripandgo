//! The built-in demo solver: lets the simulator run with no solver of the user's.

use micromouse_sdk::MicromouseSolver;
use mm_api::{
    Acceleration, Angle, Command, ConfigOwned, Distance, Length, Phase, ReplyOwned, SensorFrame,
    SolverFault, Speed, YawRate,
};

/// Open corridor ahead: more free range than this.
const FRONT_FREE: Length<Distance> = Length::bounded(85_000);
/// Cruising speed, 0.65 m/s.
const CRUISE: Speed = Speed::bounded(650_000);
const CRUISE_ACCEL: Acceleration = Acceleration::bounded(4_500);
/// Steering per micrometre of offset between the side walls: 70 degrees per metre, in microradians.
const CENTRE_GAIN_URAD_PER_UM_X10K: i64 = 12_217;
/// Steering limit, 18 degrees.
const STEER_MAX_URAD: i64 = 314_159;
/// Turning on the spot, 210 degrees per second.
const TURN_RATE_URAD_PER_S: i32 = 3_665_191;
const TURN_ACCEL: Acceleration = Acceleration::bounded(5_500);

/// A non-solving demo controller.
///
/// It cruises down open corridors and turns toward the more open side when blocked. It doesn't map the maze or plan
/// a path.
#[derive(Debug)]
pub struct BuiltinDemoSolver {
    phase: Phase,
}

impl BuiltinDemoSolver {
    /// The demo, before its first run.
    pub fn new() -> Self {
        Self { phase: Phase::Idle }
    }
}

impl Default for BuiltinDemoSolver {
    fn default() -> Self {
        Self::new()
    }
}

impl MicromouseSolver for BuiltinDemoSolver {
    fn name(&self) -> &str {
        super::BUILTIN_DEMO_NAME
    }

    fn init(&mut self, _config: &ConfigOwned) -> Result<(), SolverFault> {
        self.phase = Phase::Exploring;
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        let ranges = &frame.ranges;
        let (command, status) = if frame.in_goal {
            self.phase = Phase::Done;
            (Command::Stop, "Demo: Goal Reached!")
        } else if !frame.walls.front && ranges.front.get() > FRONT_FREE.get() {
            let steer_urad = if frame.walls.left && frame.walls.right {
                let offset_um = i64::from(ranges.left.get()) - i64::from(ranges.right.get());
                (offset_um * CENTRE_GAIN_URAD_PER_UM_X10K / 10_000)
                    .clamp(-STEER_MAX_URAD, STEER_MAX_URAD)
            } else {
                0
            };
            let steer = Angle::bounded(i32::try_from(steer_urad).expect("clamped to ±18 degrees"));
            (
                Command::Vector {
                    steer,
                    speed: CRUISE,
                    accel: CRUISE_ACCEL,
                },
                "Demo: Cruising",
            )
        } else {
            let rate = if ranges.left.get() >= ranges.right.get() {
                TURN_RATE_URAD_PER_S
            } else {
                -TURN_RATE_URAD_PER_S
            };
            (
                Command::Twist {
                    speed: Speed::bounded(0),
                    yaw_rate: YawRate::bounded(rate),
                    accel: TURN_ACCEL,
                },
                "Demo: Turning",
            )
        };
        Ok(ReplyOwned {
            command,
            status: status.to_owned(),
        })
    }

    fn phase(&self) -> Phase {
        self.phase
    }
}
