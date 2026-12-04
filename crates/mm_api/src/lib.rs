//! The micromouse's `wire_weaver` API: what a solver serves, and what the simulator, or the loop on a real robot, calls.
//!
//! The solver is the device. Each control tick the host calls [`Micromouse::step`] with a [`SensorFrame`] and drives the
//! wheels by the [Command] it returns, so a run is the same every time. Before the first tick it calls
//! [`Micromouse::init`] with the run's [Config]. A host observes the solver's own state through [Solver].
//!
//! Every number carries its unit, step and storage in its type ([`exact_units`](ww_si::exact_units) through `ww_si`):
//! lengths in µm, speeds in µm/s, angles in µrad. On the wire each is exactly its integer.
#![cfg_attr(not(feature = "std"), no_std)]

use ww_api::prelude::*;
use ww_si::prefix::{Micro, Milli};
use ww_si::units;
use ww_si::Fixed;

pub use ww_si;

/// A length or a position along an axis: ±2 147 m in steps of 1 µm.
pub type Length = Fixed<units::Meter, Micro, i32>;
/// A speed: ±2 147 m/s in steps of 1 µm/s.
pub type Speed = Fixed<units::Speed, Micro, i32>;
/// An acceleration: ±2 147 km/s² in steps of 1 mm/s².
pub type Acceleration = Fixed<units::Acceleration, Milli, i32>;
/// An angle: ±2 147 rad in steps of 1 µrad; a heading is not wrapped.
pub type Angle = Fixed<units::Radian, Micro, i32>;
/// A yaw rate: ±2 147 rad/s in steps of 1 µrad/s.
pub type YawRate = Fixed<units::AngularVelocity, Micro, i32>;
/// A time since the start of a run: 584 000 years in steps of 1 µs.
pub type Time = Fixed<units::Second, Micro, u64>;
/// A period: up to 71 minutes in steps of 1 µs.
pub type Period = Fixed<units::Second, Micro, u32>;
/// A mass: up to 4 294 kg in steps of 1 mg.
pub type Mass = Fixed<units::Gram, Milli, u32>;
/// A friction coefficient: 0 to 65.535 in steps of 0.001.
pub type Friction = Fixed<units::Ratio, Milli, u16>;

/// A micromouse, as its solver serves it.
#[ww_api_root]
pub trait Micromouse {
    /// Sets the solver up for a run: the maze's size and goals, the robot's build. Called once before the first
    /// [step](Micromouse::step), and again to start over.
    #[effect(actuate)]
    fn init(config: Config<'i>) -> Result<(), SolverFault>;
    /// One control tick: the sensors as they read now in, the drive command for the next tick out.
    #[effect(actuate)]
    fn step(frame: SensorFrame) -> Result<Reply<'i>, SolverFault>;
    /// The solver's own state.
    ww_impl!(solver: Solver);
}

/// What the solver thinks and does, for a host to observe.
#[ww_trait]
pub trait Solver {
    /// The solver's name and version, as people read it.
    property!(ro name: &'i str);
    /// What the solver is doing.
    property!(ro+observe phase: Phase);
    /// The cell the solver drives to next.
    property!(ro+observe target: Cell);
}

/// One cell of the maze: column from the west, row from the south, both from 0.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Eq, Clone, Copy, Hash)
)]
pub struct Cell {
    pub col: u8,
    pub row: u8,
}

/// The most goal cells a [Config] has.
pub const GOALS_MAX: usize = 4;

/// The run's setup: the maze as the solver may know it, and the robot's build. Walls are not in it: the solver finds
/// them with its sensors.
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Clone))]
pub struct Config<'i> {
    /// Cells from west to east.
    pub maze_width: u8,
    /// Cells from south to north.
    pub maze_height: u8,
    /// From one post's centre to the next.
    pub cell_size: Length,
    pub wall_thickness: Length,
    /// Time between two [steps](Micromouse::step).
    pub step_period: Period,
    pub start: Cell,
    /// The goal cells, any of which ends the search; 1 to [GOALS_MAX] of them.
    pub goals: RefVec<'i, Cell>,
    pub robot: Robot,
}

/// The robot's build.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct Robot {
    /// Chassis length, nose to tail.
    pub length: Length,
    /// Chassis width.
    pub width: Length,
    /// Between the wheels' contact patches, across.
    pub wheel_track: Length,
    /// Between the axles, along.
    pub wheelbase: Length,
    pub mass: Mass,
    /// The tyres' static friction coefficient.
    pub mu_static: Friction,
    /// The tyres' sliding friction coefficient.
    pub mu_kinetic: Friction,
}

/// What the robot's sensors read at one tick.
///
/// Positions use the maze's frame: origin at the south-west corner of cell (0, 0), x east, y north, heading 0 east
/// and counter-clockwise positive.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct SensorFrame {
    /// Ticks since [init](Micromouse::init), from 0.
    pub tick: u32,
    /// Time since [init](Micromouse::init).
    pub time: Time,
    pub ranges: Ranges,
    pub walls: Walls,
    pub imu: Imu,
    pub odometry: Odometry,
    /// The robot's tyres slide.
    pub slipping: bool,
    /// The chassis touches a wall or a post.
    pub wall_contact: bool,
    /// The robot is in a goal cell.
    pub in_goal: bool,
}

/// The five rangefinders, from each sensor to the wall it sees, up to the sensor's range.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct Ranges {
    /// Straight ahead.
    pub front: Length,
    /// 45° to the left.
    pub front_left: Length,
    /// 45° to the right.
    pub front_right: Length,
    /// 90° to the left.
    pub left: Length,
    /// 90° to the right.
    pub right: Length,
}

/// Walls of the current cell the rangefinders see.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Eq, Clone, Copy)
)]
pub struct Walls {
    pub front: bool,
    pub left: bool,
    pub right: bool,
    pub front_left: bool,
    pub front_right: bool,
}

/// The gyroscope and accelerometer.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct Imu {
    /// Heading, integrated from the gyroscope.
    pub yaw: Angle,
    pub yaw_rate: YawRate,
    /// Along the chassis, forward positive.
    pub accel_long: Acceleration,
    /// Across the chassis, left positive.
    pub accel_lat: Acceleration,
}

/// Wheel encoders and the pose estimated from them.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct Odometry {
    /// Distance the left wheel rolled since [init](Micromouse::init).
    pub left: Length,
    /// Distance the right wheel rolled.
    pub right: Length,
    /// Along the chassis, forward positive.
    pub forward_speed: Speed,
    /// Across the chassis, left positive.
    pub lateral_speed: Speed,
    pub x: Length,
    pub y: Length,
    /// The cell the pose is in.
    pub cell: Cell,
}

/// The longest [`Reply::status`], in bytes.
pub const STATUS_LEN_MAX: usize = 63;

/// The solver's answer to one [step](Micromouse::step).
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Clone))]
pub struct Reply<'i> {
    pub command: Command,
    /// A line for people about what the solver does now, at most [STATUS_LEN_MAX] bytes.
    pub status: &'i str,
}

/// What the wheels do until the next tick.
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Clone, Copy), ww_repr = u4)]
pub enum Command {
    /// Turn toward `steer` from the heading now and run at `speed`, accelerating at most `accel`.
    Vector {
        /// Left positive.
        steer: Angle,
        speed: Speed,
        accel: Acceleration,
    },
    /// Run at `speed` while turning at `yaw_rate`, accelerating at most `accel`.
    Twist {
        speed: Speed,
        /// Counter-clockwise positive.
        yaw_rate: YawRate,
        accel: Acceleration,
    },
    /// Each wheel at its own speed, accelerating at most `accel`.
    Wheels {
        left: Speed,
        right: Speed,
        accel: Acceleration,
    },
    /// Brake to a stop: the run is over.
    Stop,
}

/// Why a solver refused a call.
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = u4)]
pub enum SolverFault {
    /// The solver can't run this maze or robot: a maze larger or with more goals than it holds.
    Unsupported,
    /// The solver's answer broke the contract: a drive mode that doesn't exist, a status that isn't UTF-8 or is
    /// longer than [STATUS_LEN_MAX].
    BadAnswer,
}

ww_api::api_error!(SolverFault);

impl core::fmt::Display for SolverFault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unsupported => f.write_str("the solver can't run this maze or robot"),
            Self::BadAnswer => f.write_str("the solver's answer broke the contract"),
            Self::Unknown(n) => write!(f, "unknown solver fault {n}"),
        }
    }
}

impl core::error::Error for SolverFault {}

/// What the solver is doing.
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = u4)]
pub enum Phase {
    /// Before the first tick.
    Idle,
    /// Searching the maze for the goal.
    Exploring,
    /// Driving back to the start.
    Returning,
    /// Driving the best path found, fast.
    SpeedRun,
    /// The run is over.
    Done,
}
