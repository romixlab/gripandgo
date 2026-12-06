//! Between the contract's fixed-point quantities and the `f32` numbers the geometry works in.
//!
//! The contract carries every number as an integer of a known step: micrometres, micrometres per second,
//! microradians. The solver's geometry works in metres, m/s and radians as `f32`, whose names end in their unit. The
//! conversions here are `exact_units`' own, with the rounding the simulator uses at its edge.

use micromouse_sdk::mm_api::ww_si::prefix::{Micro, Milli, One};
use micromouse_sdk::mm_api::ww_si::{
    Fixed, FixedScale, QuantitySpec, Rounding, Storage, Unit, units,
};
use micromouse_sdk::mm_api::{
    Acceleration, Angle, Force, Friction, Length, Mass, MomentOfInertia, Period, Position,
    SolverFault, Speed, YawRate,
};

/// How a float becomes a whole number of steps: to the nearest, a tie to the even step, as the simulator rounds.
const ROUNDING: Rounding = Rounding::NearestEven;

/// A contract quantity as a float in its base unit: metres, m/s, radians.
///
/// # Panics
///
/// Never: every contract quantity is an integer of at most 64 bits in steps of 1e-9 or more, within `f32`'s range.
fn real<U: Unit, P: FixedScale, T: Storage>(value: Fixed<U, P, T>) -> f32 {
    value
        .to_rounded::<One, f32>(ROUNDING)
        .expect("every contract quantity is within f32's range")
        .get()
}

/// A contract length in metres.
pub(crate) fn metres<Q: QuantitySpec>(length: Length<Q>) -> f32 {
    real(length)
}

/// A contract position in metres from the maze's south-west corner.
pub(crate) fn position_m(position: Position) -> f32 {
    real(position.get())
}

/// A contract angle in radians.
pub(crate) fn radians(angle: Angle) -> f32 {
    real(angle)
}

/// A contract ratio, such as a friction coefficient, as a number.
pub(crate) fn ratio(value: Friction) -> f32 {
    real(value)
}

/// A contract force in newtons.
pub(crate) fn newtons(force: Force) -> f32 {
    real(force)
}

/// A contract mass in kilograms: the contract's base unit for a mass is the gram.
pub(crate) fn kilograms(mass: Mass) -> f32 {
    1e-3 * real(mass)
}

/// A contract moment of inertia in kg·m².
pub(crate) fn kg_m2(inertia: MomentOfInertia) -> f32 {
    real(inertia)
}

/// A contract speed in m/s.
pub fn mps(speed: Speed) -> f32 {
    real(speed)
}

/// A contract acceleration in m/s².
pub(crate) fn mps2(accel: Acceleration) -> f32 {
    real(accel)
}

/// A speed in m/s as the contract's micrometres per second.
///
/// # Errors
///
/// [`SolverFault::BadAnswer`] for a speed that is no number or past the contract's ±2 147 m/s.
pub fn speed(mps: f32) -> Result<Speed, SolverFault> {
    Fixed::<units::Speed, One, f32>::try_new(mps)
        .ok()
        .and_then(|v| v.to_rounded::<Micro, i32>(ROUNDING))
        .ok_or(SolverFault::BadAnswer)
}

/// An acceleration in m/s² as the contract's millimetres per second squared.
///
/// # Errors
///
/// [`SolverFault::BadAnswer`] for an acceleration that is no number or past the contract's ±2 147 km/s².
pub fn acceleration(mps2: f32) -> Result<Acceleration, SolverFault> {
    Fixed::<units::Acceleration, One, f32>::try_new(mps2)
        .ok()
        .and_then(|v| v.to_rounded::<Milli, i32>(ROUNDING))
        .ok_or(SolverFault::BadAnswer)
}

/// A yaw rate in rad/s as the contract's microradians per second.
///
/// # Errors
///
/// [`SolverFault::BadAnswer`] for a rate that is no number or past the contract's ±2 147 rad/s.
pub fn yaw_rate(rad_per_s: f32) -> Result<YawRate, SolverFault> {
    Fixed::<units::AngularVelocity, One, f32>::try_new(rad_per_s)
        .ok()
        .and_then(|v| v.to_rounded::<Micro, i32>(ROUNDING))
        .ok_or(SolverFault::BadAnswer)
}

/// A contract period in seconds.
pub(crate) fn seconds(period: Period) -> f32 {
    real(period)
}
