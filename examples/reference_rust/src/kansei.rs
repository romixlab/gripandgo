//! Kansei drift: the fast run slides through its corners with the body turned into the turn, for the show.
//!
//! A robot with two driven wheels has no steering: it turns its body with the difference of its wheels' speeds, and
//! while its tyres grip, its path follows its body. A drifted corner breaks that grip on purpose. Where the corner
//! starts, the robot flicks: it turns its body as fast as its motors allow, toward a yaw rate at which the tyres would
//! have to push it sideways with more than their static grip, and brakes a little. The tyres slide, and from then on
//! they push with their kinetic grip, across the body more than along it. The robot holds its body turned into the
//! turn, the drift, while the slide carries it round, and turns it back, the counter-yaw, over the corner's last
//! part. With the body back on the line, the tyres stop sliding and grip again.
//!
//! The slide follows the line only roughly, so a drifted corner is planned for it:
//!
//! - Its line is nearly an arc, with short clothoids at either end: a slide turns at a steady rate from its start.
//! - Its speed lets a share of the kinetic grip hold it on the arc, no more than a gripping corner plans with.
//! - The planner sweeps the body turned into the turn, with a wider margin than a gripping corner's. Where that
//!   touches a wall or a post, the robot takes the corner gripping.
//! - Corners slower than `grip / YAW_RATE_MAX` grip: there the tyres break only at a yaw rate above the robot's
//!   fastest turn.
//! - The flick needs the motors' yaw acceleration, which a host of contract w1.0 does not say: then every corner
//!   grips.
//!
//! The robot gives a drift up and catches the line when the flick turns the body far past the line before the tyres
//! slide, or when the slide carries the robot off the line. Its tyres then do not behave as the contract says, for
//! example with a fan pressing the robot down, and the robot grips through the rest of the run.
//!
//! A slide pushes the robot sideways with the tyres' kinetic grip, less than their static grip. A drifted corner plans
//! with as much sideways acceleration as a gripping one, and drops the clothoids' bound on the yaw acceleration: the
//! drifted fast run takes about as long, often a little less.

use crate::drive::{Motion, YAW_RATE_MAX};
use crate::geometry::Geometry;
use crate::units::acceleration;
use micromouse_sdk::mm_api::Acceleration;

/// How far the body turns from the line, in radians, through the middle of every drifted turn: 20 degrees.
const DRIFT_MAX_RAD: f32 = 0.35;
/// A drifted corner plans with this share of the tyres' kinetic grip sideways.
const SLIDE_GRIP_SHARE: f32 = 0.85;
/// The share of a drifted turn in each of its clothoids: short, as the flick starts the slide at once.
pub(crate) const CLOTHOID_SHARE: f32 = 0.15;
/// The drift rises over this share of a drifted turn's first clothoid...
const RISE_SHARE: f32 = 0.5;
/// ...and falls back to none over this share of the whole turn, at its end.
const RELEASE_SHARE: f32 = 0.4;
/// The footprint a drifted turn sweeps is the robot's, turned by the drift, this much larger on every side, in
/// metres: a slide strays farther from its line than a rolling tyre does.
pub(crate) const SWEEP_MARGIN_M: f32 = 0.012;
/// The flick asks for this many times the yaw rate at which the tyres' static grip would just hold the robot...
const FLICK_OVER_GRIP: f32 = 2.5;
/// ...up to this yaw rate, in rad/s; the slide turns no faster either.
const FLICK_RATE_MAX: f32 = 25.0;
/// The flick brakes to this share of the speed: the force along the robot adds to the force across it, and the tyres
/// break sooner.
const FLICK_SPEED_SHARE: f32 = 0.95;
/// The flick starts where the drift ahead begins this share of the way to where the robot's turn takes effect.
pub(crate) const FLICK_AHEAD_SHARE: f32 = 0.3;
/// A drift gives up when the flick turns the body this far past the line, in radians, before the tyres slide...
const LEAD_MAX_RAD: f32 = 0.15;
/// ...or when the slide carries the robot this far off the line, in metres.
const OFF_LINE_MAX_M: f32 = 0.008;

/// How the fast run drifts through its corners, for one robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Kansei {
    /// The sideways acceleration a drifted corner plans with, in m/s².
    pub(crate) lateral_mps2: f32,
    /// The slowest a corner drifts at, in m/s.
    pub(crate) speed_min_mps: f32,
    /// The most acceleration the tyres' static grip gives, in m/s².
    grip_mps2: f32,
    /// The command's acceleration through a drift: each wheel's rim may speed up as fast as the motors' yaw
    /// acceleration asks.
    pub(crate) accel: Acceleration,
}

impl Kansei {
    /// Drifting with the robot of `geometry`, or `None` where the contract does not say the motors' yaw
    /// acceleration, or a command cannot carry the rim acceleration it asks.
    pub(crate) fn of(geometry: &Geometry) -> Option<Self> {
        let accel = acceleration(0.5 * geometry.motor_yaw_accel? * geometry.track_m).ok()?;
        Some(Self {
            lateral_mps2: SLIDE_GRIP_SHARE * geometry.slide_mps2,
            speed_min_mps: geometry.grip_mps2 / YAW_RATE_MAX,
            grip_mps2: geometry.grip_mps2,
            accel,
        })
    }

    /// The drift at `at` along a drifted turn by `theta` radians at a radius of 1, for a left turn.
    pub(crate) fn drift_rad(theta: f32, at: f32) -> f32 {
        let length = (1.0 + CLOTHOID_SHARE) * theta;
        let rising = at / (RISE_SHARE * CLOTHOID_SHARE * theta);
        let falling = (length - at) / (RELEASE_SHARE * length);
        DRIFT_MAX_RAD * rising.min(falling).clamp(0.0, 1.0)
    }

    /// What the robot does at a tick in `corner`, moving as `motion` says at `speed_mps`; `drifting` holds how far
    /// the fast run got with its drifts.
    pub(crate) fn stage(
        &self,
        corner: &Corner,
        (motion, speed_mps): (&Motion, f32),
        drifting: &mut Drifting,
    ) -> Stage {
        let Corner {
            here_rad,
            ahead_rad,
            flick_rad,
            body_left_rad,
            off_left_m,
        } = *corner;
        if here_rad == 0.0 && ahead_rad == 0.0 {
            if *drifting == Drifting::GaveUp {
                *drifting = Drifting::Off;
            }
            return Stage::Grip;
        }
        let sign = if ahead_rad == 0.0 {
            here_rad.signum()
        } else {
            ahead_rad.signum()
        };
        let flicked_too_far = !motion.slipping && sign * body_left_rad > LEAD_MAX_RAD;
        let slid_off = motion.slipping && off_left_m.abs() > OFF_LINE_MAX_M;
        if *drifting == Drifting::On && (flicked_too_far || slid_off) {
            *drifting = Drifting::GaveUp;
        }
        match drifting {
            Drifting::On => {}
            Drifting::GaveUp => {
                return Stage::Catch {
                    rate_max: FLICK_RATE_MAX,
                };
            }
            Drifting::Off => return Stage::Grip,
        }
        let speed_mps = speed_mps.abs();
        // how far the body turns left of where the robot moves
        let drift_rad = -motion.lateral_mps.atan2(speed_mps.max(0.05));
        let rising = ahead_rad.abs() > here_rad.abs();
        let sliding_this_way = motion.slipping && sign * drift_rad > 0.0;
        if rising && flick_rad != 0.0 && !sliding_this_way {
            let rate = FLICK_OVER_GRIP * self.grip_mps2 / speed_mps.max(0.2);
            return Stage::Flick {
                rate: sign * rate.min(FLICK_RATE_MAX),
                speed_mps: FLICK_SPEED_SHARE * speed_mps,
            };
        }
        if motion.slipping {
            Stage::Slide {
                rate_max: FLICK_RATE_MAX,
            }
        } else {
            Stage::Grip
        }
    }
}

/// How far the fast run got with its drifts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Drifting {
    /// The robot drifts through the corners planned for it.
    #[default]
    On,
    /// The robot gave the drift of the corner it is in up, and catches the line.
    GaveUp,
    /// The robot gave a drift up: its tyres do not behave as the contract says, and it grips through the rest of
    /// the run.
    Off,
}

/// A drifted corner at one tick, as the driver sees it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Corner {
    /// The drift at the robot's place on the line, in radians.
    pub(crate) here_rad: f32,
    /// The drift a little ahead, where the robot's turn takes effect.
    pub(crate) ahead_rad: f32,
    /// The drift [`FLICK_AHEAD_SHARE`] of the way there, where the flick starts.
    pub(crate) flick_rad: f32,
    /// How far the body turns left of the line's heading, in radians.
    pub(crate) body_left_rad: f32,
    /// How far the robot is left of the line, in metres.
    pub(crate) off_left_m: f32,
}

/// What the robot does at a tick in a drifted corner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Stage {
    /// Follow the line, the tyres gripping: before and after a drift, and through the rest of the run once the
    /// robot gave a drift up.
    Grip,
    /// Follow the line back from a drift given up, turning no faster than `rate_max`, rad/s, with the acceleration
    /// of a drift.
    Catch { rate_max: f32 },
    /// Turn at `rate`, rad/s left, and brake to `speed_mps`, until the tyres slide.
    Flick { rate: f32, speed_mps: f32 },
    /// Hold the body turned from the line by the drift, turning no faster than `rate_max`, rad/s.
    Slide { rate_max: f32 },
}

#[cfg(test)]
mod tests {
    use super::*;
    use micromouse_sdk::mm_api::Speed;
    use std::f32::consts::FRAC_PI_2;

    #[test]
    fn a_drift_rises_at_the_turns_start_holds_and_is_gone_at_its_end() {
        let theta = FRAC_PI_2;
        let length = (1.0 + CLOTHOID_SHARE) * theta;
        assert!(
            Kansei::drift_rad(theta, 0.0).abs() < 1e-6,
            "none where the turn starts"
        );
        assert!(
            (Kansei::drift_rad(theta, 0.5 * length) - DRIFT_MAX_RAD).abs() < 1e-6,
            "held halfway"
        );
        assert!(
            Kansei::drift_rad(theta, length).abs() < 1e-6,
            "none where it ends"
        );
        let eighth = 0.5 * FRAC_PI_2;
        let small_length = (1.0 + CLOTHOID_SHARE) * eighth;
        let small = Kansei::drift_rad(eighth, 0.5 * small_length);
        assert!(
            (small - DRIFT_MAX_RAD).abs() < 1e-6,
            "a 45-degree turn drifts as far: {small}"
        );
    }

    #[test]
    fn the_robot_flicks_slides_and_after_a_slide_off_the_line_grips() {
        let kansei = Kansei::of(&Geometry::CLASSIC).expect("the classic mouse's motors are known");
        let motion = |slipping, lateral_mps| Motion {
            forward: Speed::bounded(800_000),
            lateral_mps,
            slipping,
        };
        let entry = Corner {
            here_rad: 0.0,
            ahead_rad: -0.3,
            flick_rad: -0.1,
            body_left_rad: 0.0,
            off_left_m: 0.0,
        };
        let mut drifting = Drifting::On;
        let flick = kansei.stage(&entry, (&motion(false, 0.0), 0.8), &mut drifting);
        let grip_rate = Geometry::CLASSIC.grip_mps2 / 0.8;
        assert!(
            matches!(flick, Stage::Flick { rate, .. } if rate < -2.0 * grip_rate),
            "a right turn flicks right, past what the grip holds: {flick:?}"
        );
        let held = Corner {
            here_rad: -0.35,
            ahead_rad: -0.35,
            ..entry
        };
        let slide = kansei.stage(&held, (&motion(true, 0.2), 0.8), &mut drifting);
        assert!(matches!(slide, Stage::Slide { .. }), "{slide:?}");
        let off = Corner {
            off_left_m: -0.01,
            ..held
        };
        assert_eq!(
            kansei.stage(&off, (&motion(true, 0.2), 0.8), &mut drifting),
            Stage::Catch {
                rate_max: FLICK_RATE_MAX
            },
            "a slide off the line gives up"
        );
        assert_eq!(
            kansei.stage(&held, (&motion(true, 0.2), 0.8), &mut drifting),
            Stage::Catch {
                rate_max: FLICK_RATE_MAX
            },
            "and catches the line through the rest of the corner"
        );
        let after = Corner {
            here_rad: 0.0,
            ahead_rad: 0.0,
            ..held
        };
        assert_eq!(
            kansei.stage(&after, (&motion(false, 0.0), 0.8), &mut drifting),
            Stage::Grip
        );
        assert_eq!(drifting, Drifting::Off, "the robot grips from then on");
        assert_eq!(
            kansei.stage(&entry, (&motion(false, 0.0), 0.8), &mut drifting),
            Stage::Grip,
            "through the next corner too"
        );
    }

    #[test]
    fn without_the_motors_yaw_bound_no_corner_drifts() {
        let unsaid = Geometry {
            motor_yaw_accel: None,
            ..Geometry::CLASSIC
        };
        assert_eq!(Kansei::of(&unsaid), None);
    }
}
