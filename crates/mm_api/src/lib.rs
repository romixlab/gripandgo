//! The micromouse's `wire_weaver` API: what a solver serves, and what the simulator, or the loop on a real robot, calls.
//!
//! The solver is the device. Each control tick the host calls [`Micromouse::step`] with a [`SensorFrame`] and drives the
//! wheels by the [Command] it returns, so a run is the same every time. Before the first tick it calls
//! [`Micromouse::init`] with the run's [Config]. A host observes the solver's own state through [Solver].
//!
//! Every number carries its unit, step and storage in its type ([`exact_units`](ww_si::exact_units) through `ww_si`):
//! lengths in µm, speeds in µm/s, angles in µrad. A length also names its quantity ([Length]), and a position in the
//! maze its origin ([Position]). On the wire each is exactly its integer.
#![cfg_attr(not(feature = "std"), no_std)]

use ww_api::prelude::*;
use ww_si::prefix::{Micro, Milli, Nano};
use ww_si::units::{self, Meter, Of};
use ww_si::{Fixed, Offset, Point, quantities};

pub use ww_si;
pub use ww_si::quantities::{Distance, PathLength, Width};

// SOURCE_BUNDLE and SOURCE_API_HASH: this crate's API bundle made from its source, every definition in-line, which a
// recorded run carries so a reader decodes the contract's values without this crate; SOURCE_WIRE: the wire version
// `[package.metadata.wire_weaver]` declares, which each recorded track of the contract's types states
#[cfg(feature = "std")]
ww_api::source_bundle!();

/// A length that measures the quantity `Q`: ±2 147 m in steps of 1 µm.
///
/// The quantity says what the length is. A [Width] is a length across, a [Distance] one between two points, a
/// [`PathLength`] one along a path, a [`BodyLength`] one from nose to tail. All are micrometres on the wire, yet one
/// is not taken for another:
///
/// ```compile_fail
/// use mm_api::{BodyLength, Length, Width};
///
/// let width: Length<Width> = Length::bounded(76_000);
/// let _: Length<BodyLength> = width;
/// ```
pub type Length<Q> = Fixed<Of<Q, Meter>, Micro, i32>;
/// A position along an axis of the maze, from its south-west corner: ±2 147 m in steps of 1 µm.
pub type Position = Point<MazeCorner, Fixed<Meter, Micro, i32>>;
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
/// A force: up to 4 294 kN in steps of 1 mN.
pub type Force = Fixed<units::Newton, Milli, u32>;
/// A moment of inertia: up to 4.29 kg·m² in steps of 10⁻⁹ kg·m², one gram square millimetre.
pub type MomentOfInertia = Fixed<units::MomentOfInertia, Nano, u32>;

ww_si::quantity! {
    /// A body's length along its direction of travel, nose to tail: not its width.
    pub struct BodyLength: quantities::Length;
    /// A wall's or a plate's extent through it, from face to face.
    pub struct Thickness: quantities::Length;
}

/// The maze's south-west corner: the zero of [`MazeCorner`], which only a run knows where it lies.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct MazeCornerZero;

impl ww_si::Reference for MazeCornerZero {
    const ID: ww_si::MarkerId<'static> = ww_si::MarkerId {
        crate_name: "mm_api",
        name: "MazeCornerZero",
    };
    const NAME: &'static str = "the maze's south-west corner";
    const HOW: ww_si::ReferenceHow = ww_si::ReferenceHow::RunTime;
}

ww_si::origin! {
    /// The origin of [Position]: the maze's south-west corner, in metres.
    pub struct MazeCorner { unit: Meter, symbol: "m from the maze corner", offset: Offset::ZERO, reference: MazeCornerZero }
}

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
    /// Ends the run [init](Micromouse::init) started: the host steps no more. The solver's settings may change again
    /// until the next `init`. Calling it outside a run does nothing.
    #[since = "w1.2"]
    #[effect(actuate)]
    fn end();
    /// The solver's settings: an API of its own, mounted here when the solver has settings. Its `presence` names the
    /// settings API's crate, version, hash and wire version. A host reads and writes them between runs, after
    /// connecting and before [init](Micromouse::init); a write between `init` and the run's end is refused with
    /// `Busy`.
    #[since = "w1.2"]
    mount!(settings);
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

/// The most posts a maze has: one at each corner of its cells, 256 by 256 for the largest maze a [Config] carries,
/// 255 cells a side.
pub const POSTS_MAX: usize = 256 * 256;

/// The place of the post at `col`, `row` in [`Config::absent_posts`].
///
/// The posts of a maze `maze_width` cells wide run row by row from the south, west to east within a row, both
/// counted from 0 at the maze's south-west corner.
#[must_use]
pub fn post_index(maze_width: u8, col: u8, row: u8) -> usize {
    usize::from(row) * (usize::from(maze_width) + 1) + usize::from(col)
}

/// The run's setup: the maze as the solver may know it, and the robot's build. Walls are not in it: the solver finds
/// them with its sensors.
#[derive_shrink_wrap(borrowed, owned(feature = "std"), derive(Debug, PartialEq, Clone))]
pub struct Config<'i> {
    /// Cells from west to east.
    pub maze_width: u8,
    /// Cells from south to north.
    pub maze_height: u8,
    /// From one post's centre to the next.
    pub cell_size: Length<Distance>,
    /// A wall's thickness, from one face to the other.
    pub wall_thickness: Length<Thickness>,
    /// Time between two [steps](Micromouse::step).
    pub step_period: Period,
    pub start: Cell,
    /// The goal cells, any of which ends the search; 1 to [GOALS_MAX] of them.
    pub goals: RefVec<'i, Cell>,
    pub robot: Robot,
    /// One flag for each post of the maze, `true` where the maze lacks it, in the order of [`post_index`]:
    /// `(maze_width + 1) * (maze_height + 1)` flags, one bit each on the wire. Empty from a host that does not say:
    /// then every post stands. No wall meets an absent post.
    #[since = "w1.1"]
    #[default = Default::default()]
    pub absent_posts: RefVec<'i, bool>,
}

/// The robot's build.
#[derive_shrink_wrap(
    borrowed,
    owned(feature = "std"),
    derive(Debug, PartialEq, Clone, Copy)
)]
pub struct Robot {
    /// Chassis length, nose to tail.
    pub length: Length<BodyLength>,
    /// Chassis width.
    pub width: Length<Width>,
    /// Between the wheels' contact patches, across.
    pub wheel_track: Length<Width>,
    /// Between the axles, along.
    pub wheelbase: Length<Distance>,
    pub mass: Mass,
    /// The tyres' static friction coefficient at the robot's load: the grip limit is this times the weight and the
    /// [downforce](Robot::downforce).
    pub mu_static: Friction,
    /// The tyres' sliding friction coefficient at the robot's load, once they slide.
    pub mu_kinetic: Friction,
    /// The most force the motors give together, half at each wheel; 0 from a host that does not say.
    #[since = "w1.1"]
    #[default = Force::bounded(0)]
    pub motor_force_max: Force,
    /// The body's moment of inertia about its vertical axis through its centre of mass; 0 from a host that does not
    /// say.
    #[since = "w1.1"]
    #[default = MomentOfInertia::bounded(0)]
    pub yaw_inertia: MomentOfInertia,
    /// What presses the robot onto the floor besides its weight: a suction fan's pull. 0 for a robot without one,
    /// and from a host that does not say.
    #[since = "w1.2"]
    #[default = Force::bounded(0)]
    pub downforce: Force,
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
    pub front: Length<Distance>,
    /// 45° to the left.
    pub front_left: Length<Distance>,
    /// 45° to the right.
    pub front_right: Length<Distance>,
    /// 90° to the left.
    pub left: Length<Distance>,
    /// 90° to the right.
    pub right: Length<Distance>,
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
    pub left: Length<PathLength>,
    /// Distance the right wheel rolled.
    pub right: Length<PathLength>,
    /// Along the chassis, forward positive.
    pub forward_speed: Speed,
    /// Across the chassis, left positive.
    pub lateral_speed: Speed,
    /// East of the maze's south-west corner.
    pub x: Position,
    /// North of the maze's south-west corner.
    pub y: Position,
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

#[cfg(test)]
mod tests {
    use super::*;

    /// [Odometry] as plain integers: the layout its fields had before they named their quantities.
    #[derive_shrink_wrap(borrowed, derive(Debug, PartialEq))]
    struct PlainOdometry {
        left: i32,
        right: i32,
        forward_speed: i32,
        lateral_speed: i32,
        x: i32,
        y: i32,
        cell: Cell,
    }

    /// [Robot] as a host of contract w1.1 sends it: without the downforce.
    #[derive_shrink_wrap(borrowed, derive(Debug, PartialEq))]
    struct OlderRobot {
        length: Length<BodyLength>,
        width: Length<Width>,
        wheel_track: Length<Width>,
        wheelbase: Length<Distance>,
        mass: Mass,
        mu_static: Friction,
        mu_kinetic: Friction,
        motor_force_max: Force,
        yaw_inertia: MomentOfInertia,
    }

    #[test]
    fn a_robot_from_a_w1_1_host_has_no_downforce_and_a_w1_1_solver_reads_the_rest() {
        let old = OlderRobot {
            length: Length::bounded(96_000),
            width: Length::bounded(76_000),
            wheel_track: Length::bounded(65_000),
            wheelbase: Length::bounded(52_000),
            mass: Mass::bounded(58_000),
            mu_static: Friction::bounded(880),
            mu_kinetic: Friction::bounded(620),
            motor_force_max: Force::bounded(1_350),
            yaw_inertia: MomentOfInertia::bounded(40_000),
        };
        let mut buf = [0u8; 128];
        let robot = Robot::from_ww_bytes(old.to_ww_bytes(&mut buf).unwrap()).unwrap();
        assert_eq!(robot.downforce.get(), 0, "a w1.1 host says no downforce");
        assert_eq!(
            robot.mu_static.get(),
            880,
            "the fields before it read as sent"
        );
        assert_eq!(
            robot.yaw_inertia.get(),
            40_000,
            "the fields before it read as sent"
        );
        let new = Robot {
            downforce: Force::bounded(150),
            ..robot
        };
        let mut buf = [0u8; 128];
        let read = OlderRobot::from_ww_bytes(new.to_ww_bytes(&mut buf).unwrap()).unwrap();
        assert_eq!(read, old, "a w1.1 solver skips the downforce");
    }

    #[test]
    fn quantities_and_points_are_their_integers_on_the_wire() {
        let typed = Odometry {
            left: Length::bounded(1_250_000),
            right: Length::bounded(-3),
            forward_speed: Speed::bounded(700_000),
            lateral_speed: Speed::bounded(-12),
            x: Position::from_raw(90_000),
            y: Position::from_raw(2_790_000),
            cell: Cell { col: 0, row: 15 },
        };
        let plain = PlainOdometry {
            left: 1_250_000,
            right: -3,
            forward_speed: 700_000,
            lateral_speed: -12,
            x: 90_000,
            y: 2_790_000,
            cell: Cell { col: 0, row: 15 },
        };
        let (mut a, mut b) = ([0u8; 64], [0u8; 64]);
        let typed_bytes = typed.to_ww_bytes(&mut a).unwrap();
        assert_eq!(typed_bytes, plain.to_ww_bytes(&mut b).unwrap());
        assert_eq!(Odometry::from_ww_bytes(typed_bytes).unwrap(), typed);
    }
}
