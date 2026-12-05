//! The simulator's quantities: `f32` numbers in SI base units, with the unit in the type (`exact_units`).
//!
//! A value the physics or the sensors integrate or compute without a check is a [`MaybeNan`]: the plain IEEE 754
//! result, which the type says may be NaN. A value read from a robot profile or a solver command is NaN-free, as is
//! every constant. The contract's edge ([`crate::contract`]) refuses a NaN.
//!
//! Lengths name their quantity as the contract's do ([`mm_api::Length`]): a [Width] is no [`BodyLength`], and a
//! [Position] is a point from the maze's corner, not a length.

use exact_units::prefix::{Kilo, One};
use exact_units::units::{self, Meter, Of};
use exact_units::{Fixed, Point, Unbounded};

pub use exact_units::MaybeNan;
pub use mm_api::{BodyLength, Distance, MazeCorner, PathLength, Thickness, Width};

/// A length of the quantity `Q`, in metres.
pub type Length<Q, B = Unbounded> = Fixed<Of<Q, Meter>, One, f32, B>;
/// A position along an axis of the maze, in metres from its south-west corner.
pub type Position<B = Unbounded> = Point<MazeCorner, Fixed<Meter, One, f32, B>>;
/// A speed, in m/s.
pub type Speed<B = Unbounded> = Fixed<units::Speed, One, f32, B>;
/// An acceleration, in m/s².
pub type Acceleration<B = Unbounded> = Fixed<units::Acceleration, One, f32, B>;
/// An acceleration in standard gravities (`g_n`, 9.80665 m/s² exactly): a lateral acceleration as people read it.
pub type Gravities<B = Unbounded> = Fixed<units::StandardGravity, One, f32, B>;
/// An angle or a heading, in radians.
pub type Angle<B = Unbounded> = Fixed<units::Radian, One, f32, B>;
/// An angle in degrees, as people read it.
pub type Degrees<B = Unbounded> = Fixed<units::Degree, One, f32, B>;
/// A yaw rate, in rad/s.
pub type YawRate<B = Unbounded> = Fixed<units::AngularVelocity, One, f32, B>;
/// A yaw acceleration, in rad/s².
pub type YawAccel<B = Unbounded> = Fixed<units::AngularAcceleration, One, f32, B>;
/// A time or a time step, in seconds.
pub type Time<B = Unbounded> = Fixed<units::Second, One, f32, B>;
/// A mass, in kilograms.
pub type Mass = Fixed<units::Gram, Kilo, f32>;
/// A force, in newtons.
pub type Force = Fixed<units::Newton, One, f32>;
/// A moment of inertia, in kg·m².
pub type MomentOfInertia = Fixed<units::MomentOfInertia, One, f32>;
/// A ratio of two values of one kind: a friction coefficient, a share of the grip in use.
pub type Ratio<B = Unbounded> = Fixed<units::Ratio, One, f32, B>;

/// `value` as a NaN-free quantity, for a number that how it was made keeps from NaN: a `max` or `min` with a
/// number, a slider's value.
///
/// # Panics
///
/// Where `value` is NaN after all: a broken invariant of the caller.
pub fn of_number<U, P>(value: f32) -> Fixed<U, P, f32> {
    Fixed::try_new(value)
        .expect("of_number takes only values that are numbers by how they were made")
}
