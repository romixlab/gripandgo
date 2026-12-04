//! The edge between the simulator's floats and the solver contract's fixed-point quantities (`mm_api`).
//!
//! Every float is rounded to the nearest step of its contract type, a tie to the even step. A value the contract's
//! storage can't hold is a [`ConvertError`], never clamped.

use crate::cad::CadModel;
use crate::maze::Maze;
use crate::physics::{Drive, RobotProfile};
use crate::sensor::SensorReading;
use crate::sim::SimSettings;
use mm_api::ww_si::prefix::{Kilo, One};
use mm_api::ww_si::{Fixed, FixedScale, Rounding, Storage, Unit, units};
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

/// `value` in the base unit of `U` as a contract quantity in steps of `P` stored in `T`.
fn quantize<U: Unit, P: FixedScale, T: Storage>(
    field: &'static str,
    value: f32,
) -> Result<Fixed<U, P, T>, ConvertError> {
    // NaN and the infinities are no number of any contract type, as are values past its storage
    Fixed::<U, One, f32>::try_new(value)
        .ok()
        .and_then(|x| x.to_rounded::<P, T>(ROUNDING))
        .ok_or(ConvertError {
            field,
            value: value.into(),
        })
}

/// A contract quantity as a float in the base unit of `U`.
///
/// # Panics
///
/// Never for the contract's types: each is an integer of at most 64 bits in steps of 1e-6 or more, within `f32`'s
/// range.
pub fn real<U: Unit, P: FixedScale, T: Storage>(x: Fixed<U, P, T>) -> f32 {
    x.to_rounded::<One, f32>(ROUNDING)
        .expect("every contract quantity is an integer of at most 64 bits in steps of at least 1e-6, within f32's range")
        .get()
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
        cell_size: quantize("cell_size", maze.cell_size_m)?,
        wall_thickness: quantize("wall_thickness", maze.wall_thickness_m)?,
        step_period: quantize("step_period", settings.sensor_period_s())?,
        start: cell("start col", "start row", maze.start)?,
        goals,
        robot: Robot {
            length: quantize("robot length", cad.length_m)?,
            width: quantize("robot width", cad.width_m)?,
            wheel_track: quantize("wheel_track", robot.wheel_track_m(cad))?,
            wheelbase: quantize("wheelbase", robot.wheelbase_m(cad))?,
            mass: Fixed::<units::Gram, Kilo, f32>::try_new(robot.mass_kg)
                .ok()
                .and_then(|kg| kg.to_rounded(ROUNDING))
                .ok_or(ConvertError {
                    field: "mass",
                    value: robot.mass_kg.into(),
                })?,
            mu_static: quantize("mu_static", robot.mu_static)?,
            mu_kinetic: quantize("mu_kinetic", robot.mu_kinetic)?,
        },
    })
}

/// One tick's sensors as the solver gets them in `step`.
///
/// # Errors
///
/// A tick count, time, distance or angle the contract can't carry: a run of more than 2^32 ticks, a heading
/// wound up past ±2147 rad.
pub fn frame(r: &SensorReading) -> Result<SensorFrame, ConvertError> {
    let [front, front_left, front_right, left, right] = r.ranges_m;
    Ok(SensorFrame {
        tick: narrow("tick", r.tick)?,
        time: quantize("time", r.time_s)?,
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
            yaw: quantize("yaw", r.yaw_rad)?,
            yaw_rate: quantize("yaw_rate", r.yaw_rate_rps)?,
            accel_long: quantize("accel_long", r.accel_long_mps2)?,
            accel_lat: quantize("accel_lat", r.accel_lat_mps2)?,
        },
        odometry: Odometry {
            left: quantize("odometry left", r.encoder_left_m)?,
            right: quantize("odometry right", r.encoder_right_m)?,
            forward_speed: quantize("forward_speed", r.forward_speed_mps)?,
            lateral_speed: quantize("lateral_speed", r.lateral_speed_mps)?,
            x: Position::new(quantize("x", r.x_m)?),
            y: Position::new(quantize("y", r.y_m)?),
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
            steer_rad: real(steer),
            speed_mps: real(speed),
            accel_mps2: real(accel),
        },
        Command::Twist {
            speed,
            yaw_rate,
            accel,
        } => Drive::Twist {
            speed_mps: real(speed),
            yaw_rate_rps: real(yaw_rate),
            accel_mps2: real(accel),
        },
        Command::Wheels { left, right, accel } => Drive::Wheels {
            left_mps: real(left),
            right_mps: real(right),
            accel_mps2: real(accel),
        },
        Command::Stop => Drive::Stop,
        Command::Unknown(_) => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mm_api::{Distance, Length, Speed};

    #[test]
    fn rounds_to_the_nearest_micrometre() {
        let x: Length<Distance> = quantize("x", 0.123_456_7).unwrap();
        assert_eq!(x.get(), 123_457);
        let v: Speed = quantize("v", -0.65).unwrap();
        assert_eq!(v.get(), -650_000);
        assert!((real(v) + 0.65).abs() < 1e-7);
    }

    #[test]
    fn refuses_what_does_not_fit() {
        assert_eq!(
            quantize::<units::Meter, mm_api::ww_si::prefix::Micro, i32>("x", 3000.0),
            Err(ConvertError {
                field: "x",
                value: 3000.0
            })
        );
        assert!(
            quantize::<units::Meter, mm_api::ww_si::prefix::Micro, i32>("x", f32::NAN).is_err()
        );
        assert_eq!(
            narrow::<u8>("maze_width", 300u32),
            Err(ConvertError {
                field: "maze_width",
                value: 300.0
            })
        );
    }
}
