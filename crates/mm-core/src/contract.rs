//! The edge between the simulator's floats and the solver contract's fixed-point quantities (`mm_api`).
//!
//! Every float is rounded to the nearest step of its contract type, a tie to the even step. A value the contract's
//! storage can't hold is a [`ConvertError`], never clamped.

use crate::cad::CadModel;
use crate::maze::Maze;
use crate::physics::{Drive, RobotProfile};
use crate::quantity::{BodyLength, Distance, Length, MaybeNan, Thickness, Width};
use crate::sensor::SensorReading;
use crate::sim::SimSettings;
use mm_api::ww_si::prefix::One;
use mm_api::ww_si::units::Second;
use mm_api::ww_si::{Bounds, Fixed, FixedScale, Rounding, Storage, Unit};
use mm_api::{
    Cell, Command, ConfigOwned, GOALS_MAX, Imu, Odometry, Position, Ranges, Robot, SensorFrame,
    Walls,
};

/// How a float becomes a whole number of a contract type's steps.
const ROUNDING: Rounding = Rounding::NearestEven;

/// A simulator value the solver contract can't carry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConvertError {
    /// What the value is, as the contract names it.
    pub field: &'static str,
    /// The value, in the simulator's unit for it.
    pub value: f64,
}

impl std::fmt::Display for ConvertError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} = {} does not fit the solver contract",
            self.field, self.value
        )
    }
}

impl std::error::Error for ConvertError {}

/// `value` as a contract quantity of its unit `U`, in steps of `P` stored in `T`.
fn quantize<U: Unit, S: FixedScale, B: Bounds<f32>, P: FixedScale, T: Storage>(
    field: &'static str,
    value: Fixed<U, S, f32, B>,
) -> Result<Fixed<U, P, T>, ConvertError> {
    // NaN and the infinities are no number of any contract type, as are values past its storage
    value
        .not_nan()
        .and_then(|x| x.to_rounded::<P, T>(ROUNDING))
        .ok_or(ConvertError {
            field,
            value: value.get().into(),
        })
}

/// A position of the simulator as the contract's.
fn position(
    field: &'static str,
    p: crate::quantity::Position<MaybeNan>,
) -> Result<Position, ConvertError> {
    quantize(field, p.get()).map(Position::new)
}

/// A length of the simulator's maze or chassis, a plain number of metres, as the quantity `Q`.
fn metres<Q>(value: f32) -> Length<Q, MaybeNan> {
    Fixed::of(value)
}

/// A contract quantity as a float in the base unit of `U`.
///
/// # Panics
///
/// Never for the contract's types: each is an integer of at most 64 bits in steps of 1e-9 or more, within `f32`'s
/// range.
pub fn real<U: Unit, P: FixedScale, T: Storage>(x: Fixed<U, P, T>) -> Fixed<U, One, f32> {
    x.to_rounded::<One, f32>(ROUNDING)
        .expect("every contract quantity is an integer of at most 64 bits in steps of at least 1e-9, within f32's range")
}

/// An integer of the simulator as a contract integer.
fn narrow<T: TryFrom<u64>>(field: &'static str, value: impl Into<u64>) -> Result<T, ConvertError> {
    let value = value.into();
    // the field and the value say all the integer conversion's error would
    T::try_from(value).ok().ok_or(ConvertError {
        field,
        #[expect(
            clippy::cast_precision_loss,
            reason = "the value is only shown in the error"
        )]
        value: value as f64,
    })
}

fn cell(
    col_field: &'static str,
    row_field: &'static str,
    (col, row): (u32, u32),
) -> Result<Cell, ConvertError> {
    Ok(Cell {
        col: narrow(col_field, col)?,
        row: narrow(row_field, row)?,
    })
}

/// A flag for each post of `maze`, `true` where it lacks the post, in the contract's order (`mm_api::post_index`):
/// row by row from the south, west to east within a row.
pub fn absent_posts(maze: &Maze) -> Vec<bool> {
    (0..=maze.height)
        .flat_map(|row| (0..=maze.width).map(move |col| !maze.post_exists(col, row)))
        .collect()
}

/// The robot's build as the contract's: the profile `robot` on the chassis `cad`.
fn robot_build(robot: &RobotProfile, cad: &CadModel) -> Result<Robot, ConvertError> {
    // the grip the physics applies, at the robot's load, not the profile's raw coefficients
    let (mu_static, mu_kinetic) = robot.effective_grip();
    Ok(Robot {
        length: quantize("robot length", metres::<BodyLength>(cad.length_m))?,
        width: quantize("robot width", metres::<Width>(cad.width_m))?,
        wheel_track: quantize("wheel_track", robot.wheel_track(cad))?,
        wheelbase: quantize("wheelbase", robot.wheelbase(cad))?,
        mass: quantize("mass", robot.mass)?,
        mu_static: quantize("mu_static", mu_static)?,
        mu_kinetic: quantize("mu_kinetic", mu_kinetic)?,
        motor_force_max: quantize("motor_force_max", robot.motor_force())?,
        yaw_inertia: quantize("yaw_inertia", robot.yaw_inertia(cad))?,
        downforce: quantize("downforce", robot.applied_downforce())?,
    })
}

/// The run's setup as the solver gets it in `init`.
///
/// # Errors
///
/// A maze side, cell or goal count, or a robot measure the contract can't carry.
pub fn config(
    maze: &Maze,
    robot: &RobotProfile,
    cad: &CadModel,
    settings: &SimSettings,
) -> Result<ConfigOwned, ConvertError> {
    if maze.goals.len() > GOALS_MAX {
        #[expect(clippy::cast_precision_loss, reason = "a goal count is small")]
        return Err(ConvertError {
            field: "goals",
            value: maze.goals.len() as f64,
        });
    }
    let goals = maze
        .goals
        .iter()
        .map(|&goal| cell("goal col", "goal row", goal))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(ConfigOwned {
        maze_width: narrow("maze_width", maze.width)?,
        maze_height: narrow("maze_height", maze.height)?,
        cell_size: quantize("cell_size", metres::<Distance>(maze.cell_size_m))?,
        wall_thickness: quantize("wall_thickness", metres::<Thickness>(maze.wall_thickness_m))?,
        step_period: quantize(
            "step_period",
            Fixed::<Second, One, f32, MaybeNan>::of(settings.sensor_period_s()),
        )?,
        start: cell("start col", "start row", maze.start)?,
        goals,
        robot: robot_build(robot, cad)?,
        absent_posts: absent_posts(maze),
    })
}

/// One tick's sensors as the solver gets them in `step`.
///
/// # Errors
///
/// A tick count, time, distance or angle the contract can't carry: a run of more than 2^32 ticks, a heading
/// wound up past ±2147 rad.
pub fn frame(r: &SensorReading) -> Result<SensorFrame, ConvertError> {
    let [front, front_left, front_right, left, right] = r.ranges;
    Ok(SensorFrame {
        tick: narrow("tick", r.tick)?,
        time: quantize("time", r.time)?,
        ranges: Ranges {
            front: quantize("range front", front)?,
            front_left: quantize("range front_left", front_left)?,
            front_right: quantize("range front_right", front_right)?,
            left: quantize("range left", left)?,
            right: quantize("range right", right)?,
        },
        walls: Walls {
            front: r.wall_front,
            left: r.wall_left,
            right: r.wall_right,
            front_left: r.wall_front_left,
            front_right: r.wall_front_right,
        },
        imu: Imu {
            yaw: quantize("yaw", r.yaw)?,
            yaw_rate: quantize("yaw_rate", r.yaw_rate)?,
            accel_long: quantize("accel_long", r.accel_long)?,
            accel_lat: quantize("accel_lat", r.accel_lat)?,
        },
        odometry: Odometry {
            left: quantize("odometry left", r.encoder_left)?,
            right: quantize("odometry right", r.encoder_right)?,
            forward_speed: quantize("forward_speed", r.forward_speed)?,
            lateral_speed: quantize("lateral_speed", r.lateral_speed)?,
            x: position("x", r.x)?,
            y: position("y", r.y)?,
            cell: cell("cell col", "cell row", (r.col, r.row))?,
        },
        slipping: r.slipping,
        wall_contact: r.wall_contact,
        in_goal: r.in_goal,
    })
}

/// The solver's command as the physics takes it; `None` for a command of a newer contract.
pub fn drive(command: &Command) -> Option<Drive> {
    Some(match *command {
        Command::Vector {
            steer,
            speed,
            accel,
        } => Drive::Vector {
            steer: real(steer),
            speed: real(speed),
            accel: real(accel),
        },
        Command::Twist {
            speed,
            yaw_rate,
            accel,
        } => Drive::Twist {
            speed: real(speed),
            yaw_rate: real(yaw_rate),
            accel: real(accel),
        },
        Command::Wheels { left, right, accel } => Drive::Wheels {
            left: real(left),
            right: real(right),
            accel: real(accel),
        },
        Command::Stop => Drive::Stop,
        Command::Unknown(_) => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quantity;
    use mm_api::ww_si::Unbounded;
    use mm_api::ww_si::prefix::Micro;

    #[test]
    fn rounds_to_the_nearest_micrometre() {
        let x: mm_api::Length<Distance> = quantize("x", metres::<Distance>(0.123_456_7)).unwrap();
        assert_eq!(x.get(), 123_457);
        let v: mm_api::Speed = quantize("v", quantity::Speed::<Unbounded>::bounded(-0.65)).unwrap();
        assert_eq!(v.get(), -650_000);
        assert!((real(v).get() + 0.65).abs() < 1e-7);
    }

    #[test]
    fn the_config_carries_the_motor_force_and_yaw_inertia_the_physics_uses() {
        let robot = RobotProfile::default();
        let cad = CadModel::default_classic_chassis();
        let maze = Maze::empty_enclosed(4, 4);
        let c = config(&maze, &robot, &cad, &SimSettings::default()).unwrap();
        assert_eq!(c.robot.motor_force_max.get(), 1_350, "1.35 N in mN");
        let izz = robot.yaw_inertia(&cad).get();
        let sent = real(c.robot.yaw_inertia).get();
        assert!(
            (sent - izz).abs() <= 0.5e-9,
            "{sent} kg·m² sent, the physics turns {izz} kg·m²"
        );
        let weak = RobotProfile {
            motor_force_max: crate::quantity::Force::bounded(0.1),
            ..robot
        };
        let c = config(&maze, &weak, &cad, &SimSettings::default()).unwrap();
        assert_eq!(
            c.robot.motor_force_max.get(),
            250,
            "the 0.25 N the physics drives at least"
        );
    }

    #[test]
    fn the_config_carries_the_grip_and_downforce_the_physics_applies() {
        let cad = CadModel::default_classic_chassis();
        let maze = Maze::empty_enclosed(4, 4);
        // a heavy robot's tyres grip less than its profile says, and a fan presses it down
        let heavy = RobotProfile {
            mass: crate::quantity::Mass::bounded(0.168),
            mu_static: crate::quantity::Ratio::bounded(0.52),
            mu_kinetic: crate::quantity::Ratio::bounded(0.35),
            downforce: crate::quantity::Force::bounded(0.15),
            ..RobotProfile::default()
        };
        let c = config(&maze, &heavy, &cad, &SimSettings::default()).unwrap();
        let (ms, mk) = heavy.effective_grip();
        for (name, sent, applied) in [
            ("mu_static", c.robot.mu_static, ms),
            ("mu_kinetic", c.robot.mu_kinetic, mk),
        ] {
            let sent = real(sent).get();
            assert!(
                (sent - applied.get()).abs() <= 0.5e-3,
                "{name}: {sent} sent, the physics applies {}",
                applied.get()
            );
        }
        assert!(
            c.robot.mu_static.get() < 520,
            "below the profile's 0.52 at 168 g"
        );
        assert_eq!(c.robot.downforce.get(), 150, "0.15 N in mN");
        let pulled = RobotProfile {
            downforce: crate::quantity::Force::bounded(-0.2),
            ..heavy
        };
        let c = config(&maze, &pulled, &cad, &SimSettings::default()).unwrap();
        assert_eq!(
            c.robot.downforce.get(),
            0,
            "a negative downforce the physics ignores"
        );
    }

    #[test]
    fn refuses_what_does_not_fit() {
        assert_eq!(
            quantize::<_, _, _, Micro, i32>("x", metres::<Width>(3000.0)),
            Err(ConvertError {
                field: "x",
                value: 3000.0
            })
        );
        assert!(quantize::<_, _, _, Micro, i32>("x", metres::<Width>(f32::NAN)).is_err());
        assert_eq!(
            narrow::<u8>("maze_width", 300u32),
            Err(ConvertError {
                field: "maze_width",
                value: 300.0
            })
        );
    }
}
