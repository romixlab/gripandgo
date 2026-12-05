//! What drives each source of sound at one physics step, from the robot's state there and at the step before.

use mm_core::cad::CadModel;
use mm_core::physics::{GRAVITY, RobotProfile};
use mm_tape::RobotAt;

/// Below this speed over the floor a robot rolls no more: no rolling resistance loads its motors.
const ROLLING_SPEED_MIN_MPS: f32 = 1e-3;
/// The share of a motor's duty its current takes; the rest follows its speed, the back-EMF.
const DUTY_CURRENT_SHARE: f32 = 0.2;
/// A wall contact this fast, or faster, knocks at full strength.
const KNOCK_FULL_MPS: f32 = 1.0;
/// The weakest knock: a touch at a standstill still sounds.
const KNOCK_MIN: f32 = 0.05;
/// The slip angle, in degrees, at which the tyres scrub at full strength.
const SCRUB_FULL_DEG: f32 = 15.0;
/// The sideways speed at which the tyres scrub at full strength.
const SCRUB_FULL_MPS: f32 = 0.5;
/// The strongest a source is driven: twice its full strength.
const DRIVE_MAX: f32 = 2.0;

/// One drive wheel's motor and gears at one step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Wheel {
    /// The frequency the gear teeth mesh at: the wheel's turns a second times the spur gear's teeth.
    pub mesh_hz: f32,
    /// The motor's current as a share of its current at the wheel's most force, 0 to [`DRIVE_MAX`].
    pub current: f32,
    /// The motor drive's PWM duty, 0 to 1.
    pub duty: f32,
}

/// What drives each source of sound at one step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Controls {
    /// Left, then right.
    pub wheels: [Wheel; 2],
    /// How hard the sliding tyres scrub, 0 while they grip.
    pub scrub: f32,
    /// The strength of the wall knock this step begins, 0 where none begins.
    pub knock: f32,
}

impl Controls {
    /// The controls `t` of the way from `self` to `next`; no knock, which sounds only at its own step.
    pub(crate) fn lerp(&self, next: &Self, t: f32) -> Self {
        let mix = |a: f32, b: f32| a + (b - a) * t;
        let wheel = |a: &Wheel, b: &Wheel| Wheel {
            mesh_hz: mix(a.mesh_hz, b.mesh_hz),
            current: mix(a.current, b.current),
            duty: mix(a.duty, b.duty),
        };
        Self {
            wheels: [
                wheel(&self.wheels[0], &next.wheels[0]),
                wheel(&self.wheels[1], &next.wheels[1]),
            ],
            scrub: mix(self.scrub, next.scrub),
            knock: 0.0,
        }
    }
}

/// The robot's drivetrain as its sound needs it: its sizes, mass and the motors' limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Drivetrain {
    /// Physics steps a second.
    physics_hz: f32,
    /// Between the wheels' contact patches.
    track_m: f32,
    mass_kg: f32,
    yaw_inertia_kgm2: f32,
    rolling_resistance: f32,
    /// The most force one wheel's motor gives.
    wheel_force_max_n: f32,
    wheel_speed_max_mps: f32,
    /// Gear-mesh hertz per metre a second of a wheel's rim speed.
    mesh_hz_per_mps: f32,
}

impl Drivetrain {
    /// The drivetrain of `robot` on chassis `cad`, stepped `physics_hz` times a second.
    pub(crate) fn new(robot: &RobotProfile, cad: &CadModel, physics_hz: u64) -> Self {
        let acoustics = &robot.acoustics;
        let radius_m = acoustics.wheel_radius.get().max(1e-3);
        Self {
            physics_hz: physics_hz as f32,
            track_m: robot.wheel_track(cad).get(),
            mass_kg: robot.mass.get().max(0.015),
            yaw_inertia_kgm2: robot.yaw_inertia(cad).get(),
            rolling_resistance: robot.rolling_resistance.get(),
            wheel_force_max_n: robot.motor_force().get() / 2.0,
            wheel_speed_max_mps: robot.wheel_speed_max.get().max(0.3),
            mesh_hz_per_mps: f32::from(acoustics.spur_teeth)
                / (2.0 * core::f32::consts::PI * radius_m),
        }
    }

    /// The controls at `now`, the robot one step after `before`.
    pub(crate) fn controls(&self, before: &RobotAt, now: &RobotAt) -> Controls {
        let number = |v: f32| if v.is_finite() { v } else { 0.0 };
        let (vx, omega) = (number(now.forward_mps), number(now.yaw_rate_rps));
        let ax = (vx - number(before.forward_mps)) * self.physics_hz;
        let alpha = (omega - number(before.yaw_rate_rps)) * self.physics_hz;
        let half_track = self.track_m / 2.0;
        let speeds = [vx - omega * half_track, vx + omega * half_track];
        // the wheels' forces together push the body; their difference across the track turns it
        let push = self.mass_kg * ax / 2.0;
        let turn = self.yaw_inertia_kgm2 * alpha / self.track_m;
        let rolling = self.rolling_resistance * self.mass_kg * GRAVITY.get() / 2.0;
        let forces = [push - turn, push + turn];
        let wheel = |speed: f32, force: f32| {
            let rolls = if speed.abs() > ROLLING_SPEED_MIN_MPS {
                rolling * speed.signum()
            } else {
                0.0
            };
            let current = ((force + rolls).abs() / self.wheel_force_max_n).min(DRIVE_MAX);
            let back_emf = (speed.abs() / self.wheel_speed_max_mps).min(1.0);
            Wheel {
                mesh_hz: speed.abs() * self.mesh_hz_per_mps,
                current,
                duty: (back_emf * (1.0 - DUTY_CURRENT_SHARE) + current * DUTY_CURRENT_SHARE)
                    .min(1.0),
            }
        };
        Controls {
            wheels: [wheel(speeds[0], forces[0]), wheel(speeds[1], forces[1])],
            scrub: if now.slipping {
                let angle = number(now.slip_angle_deg).abs() / SCRUB_FULL_DEG;
                let sideways = number(now.lateral_mps).abs() / SCRUB_FULL_MPS;
                (0.3 + angle + sideways).min(DRIVE_MAX)
            } else {
                0.0
            },
            knock: if now.wall_contact && !before.wall_contact {
                (number(before.speed_mps()) / KNOCK_FULL_MPS).clamp(KNOCK_MIN, DRIVE_MAX)
            } else {
                0.0
            },
        }
    }
}
