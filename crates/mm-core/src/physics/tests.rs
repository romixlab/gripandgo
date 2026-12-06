//! The tyre model: gripping runs as the physics has always given them, bit for bit, and slides along each patch's slip.

use super::{Drive, PhysicsState, RobotProfile, step_vehicle_physics};
use crate::cad::CadModel;
use crate::quantity::{Acceleration, Angle, Position, Ratio, Speed, Time, YawRate};
use std::path::PathBuf;

/// A bundled robot profile and its chassis, by file name in `assets/models`.
fn bundled(name: &str) -> (RobotProfile, CadModel) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/models")
        .join(format!("{name}.toml"));
    RobotProfile::load_toml(&path).expect("the bundled profile loads")
}

fn twist(speed_mps: f32, yaw_rate: f32, accel: f32) -> Drive {
    Drive::Twist {
        speed: Speed::bounded(speed_mps),
        yaw_rate: YawRate::bounded(yaw_rate),
        accel: Acceleration::bounded(accel),
    }
}

/// A drive that keeps every bundled robot's grip, each command with its number of 1 ms steps: speeding up,
/// turning both ways, each command form, a spin on the spot and a stop.
fn gripping_drive() -> Vec<(Drive, u32)> {
    vec![
        (twist(1.0, 0.0, 4.0), 400),
        (twist(1.0, 2.5, 4.0), 500),
        (twist(0.8, -3.0, 3.0), 400),
        (
            Drive::Wheels {
                left: Speed::bounded(0.9),
                right: Speed::bounded(0.6),
                accel: Acceleration::bounded(3.0),
            },
            400,
        ),
        (
            Drive::Vector {
                steer: Angle::bounded(0.2),
                speed: Speed::bounded(0.7),
                accel: Acceleration::bounded(3.0),
            },
            400,
        ),
        (twist(0.0, 0.0, 4.0), 400),
        (twist(0.0, 6.0, 4.0), 500),
        (Drive::Stop, 600),
    ]
}

/// The fingerprint of `robot` driven by [`gripping_drive`] in an open arena; panics where its tyres slide.
fn gripping_fingerprint(robot: &str) -> u64 {
    let (profile, cad) = bundled(robot);
    let maze = crate::tests::open_arena(16, 16);
    let centre = Position::bounded(1.44);
    let mut state = PhysicsState::new_at_pose(centre, centre, Angle::bounded(0.0));
    let mut hash = PhysicsState::FINGERPRINT_START;
    let dt = Time::bounded(0.001);
    for (cmd, steps) in gripping_drive() {
        for _ in 0..steps {
            step_vehicle_physics(&mut state, &profile, &cad, &maze, &cmd, dt);
            assert!(!state.is_slipping, "{robot}: the tyres slid on {cmd:?}");
            assert!(!state.wall_contact, "{robot}: the robot met a wall");
            state.fold_bits(&mut hash);
        }
    }
    hash
}

#[test]
fn a_gripping_drive_is_bit_for_bit_what_it_always_was() {
    for (robot, expected) in [
        ("classic_mouse", 0x5e8f_600b_be3c_bd92),
        ("featherweight_racer", 0x03a3_e9c1_1076_2976),
        ("heavy_proto", 0x411e_5443_313f_4ecc),
    ] {
        let fingerprint = gripping_fingerprint(robot);
        assert_eq!(
            fingerprint, expected,
            "{robot}: the gripping drive changed: {fingerprint:#018x}"
        );
    }
}

/// How a steady slide went: the slip angle and speed it held, in degrees and m/s, over its last 1.5 s.
#[derive(Debug, Clone, Copy)]
struct Slide {
    /// The slip angle at its lowest and highest.
    beta_deg: (f32, f32),
    /// The speed over the floor at its lowest and highest.
    speed_mps: (f32, f32),
    /// The rims' mean speed at the end.
    rims_mps: f32,
    /// Whether the tyres slid at every step and the robot met no wall.
    slid_throughout: bool,
}

impl Slide {
    /// Whether the slide held `beta_deg` within 3 degrees at `speed_mps` within 10 %.
    fn held(&self, beta_deg: f32, speed_mps: f32) -> bool {
        self.slid_throughout
            && (self.beta_deg.0 - beta_deg).abs() < 3.0
            && (self.beta_deg.1 - beta_deg).abs() < 3.0
            && (self.speed_mps.0 - speed_mps).abs() < 0.1 * speed_mps
            && (self.speed_mps.1 - speed_mps).abs() < 0.1 * speed_mps
    }
}

/// Drives `robot` round a left-hand slide at a slip angle of `beta_deg`, the nose into the turn, at `speed_mps`
/// over the floor, for 2.5 s, as a driver with the whole state at every step would.
///
/// It flicks, turning as fast as it may until the tyres slide. Then it asks for the yaw rate the path turns at plus
/// a share of the angle still missing and of its integral. It asks for the speed over the cosine of the slip angle,
/// the rims' speed of a steady slide, plus a share of the speed still missing and of its integral.
fn steady_slide(robot: &str, beta_deg: f32, speed_mps: f32) -> Slide {
    let (profile, cad) = bundled(robot);
    let maze = crate::tests::open_arena(16, 16);
    let centre = Position::bounded(1.44);
    let mut state = PhysicsState::new_at_pose(centre, centre, Angle::bounded(0.0));
    state.vx = exact_units::Fixed::of(speed_mps);
    let dt = 0.001;
    let beta_target = beta_deg.to_radians();
    let mut path_heading_prev = 0.0f32;
    let mut path_rate = 0.0f32;
    let mut speed_missing_integral = 0.0f32;
    let mut beta_missing_integral = 0.0f32;
    let mut flicking = true;
    let mut slide = Slide {
        beta_deg: (f32::INFINITY, f32::NEG_INFINITY),
        speed_mps: (f32::INFINITY, f32::NEG_INFINITY),
        rims_mps: 0.0,
        slid_throughout: true,
    };
    for step in 0..2500 {
        let (vx, vy) = (state.vx.get(), state.vy.get());
        let beta = -vy.atan2(vx);
        let speed = vx.hypot(vy);
        let path_heading = state.yaw.get() - beta;
        let mut turned = path_heading - path_heading_prev;
        if turned > std::f32::consts::PI {
            turned -= std::f32::consts::TAU;
        } else if turned < -std::f32::consts::PI {
            turned += std::f32::consts::TAU;
        }
        path_heading_prev = path_heading;
        if step > 0 {
            path_rate += 0.1 * (turned / dt - path_rate);
        }
        speed_missing_integral += (speed_mps - speed) * dt;
        let speed_cmd = speed_mps * speed / vx.max(0.2 * speed)
            + 2.0 * (speed_mps - speed)
            + 8.0 * speed_missing_integral;
        flicking &= !state.is_slipping && beta < beta_target;
        let yaw_rate = if flicking {
            28.0
        } else {
            beta_missing_integral += (beta_target - beta) * dt;
            path_rate + 12.0 * (beta_target - beta) + 40.0 * beta_missing_integral
        };
        let cmd = twist(speed_cmd, yaw_rate, 30.0);
        step_vehicle_physics(&mut state, &profile, &cad, &maze, &cmd, Time::bounded(dt));
        if step >= 1000 {
            let beta_now = (-state.vy.get().atan2(state.vx.get())).to_degrees();
            let speed_now = state.speed().get();
            slide.beta_deg = (
                slide.beta_deg.0.min(beta_now),
                slide.beta_deg.1.max(beta_now),
            );
            slide.speed_mps = (
                slide.speed_mps.0.min(speed_now),
                slide.speed_mps.1.max(speed_now),
            );
            slide.slid_throughout &= state.is_slipping && !state.wall_contact;
        }
    }
    slide.rims_mps = f32::midpoint(state.rim_left.get(), state.rim_right.get());
    slide
}

/// The largest slip angle, in steps of 5 degrees from 10 to 80, that `robot` holds steady at `speed_mps`.
fn largest_held_slide_deg(robot: &str, speed_mps: f32) -> Option<f32> {
    (2..=16)
        .rev()
        .map(|k| 5.0 * k as f32)
        .find(|&beta| steady_slide(robot, beta, speed_mps).held(beta, speed_mps))
}

#[test]
fn a_robot_holds_a_power_over_slide_with_its_rims_at_speed_over_cosine() {
    let slide = steady_slide("classic_mouse", 45.0, 0.8);
    assert!(slide.held(45.0, 0.8), "the slide did not hold: {slide:?}");
    // a steady slide pulls square to its motion: the rims turn at the speed over the cosine of the slip angle
    let rims_mps = 0.8 / 45f32.to_radians().cos();
    assert!(
        (slide.rims_mps - rims_mps).abs() < 0.01 * rims_mps,
        "the rims turn at {} m/s, not {rims_mps} m/s",
        slide.rims_mps
    );
}

#[test]
fn each_bundled_robot_holds_slides_of_50_degrees_or_more() {
    // the featherweight racer's grip and downforce keep it from sliding at 0.5 m/s
    for (robot, held_deg) in [
        ("classic_mouse", [Some(55.0), Some(55.0), Some(55.0)]),
        ("featherweight_racer", [None, Some(60.0), Some(55.0)]),
        ("heavy_proto", [Some(55.0), Some(50.0), Some(50.0)]),
    ] {
        for (speed_mps, expected) in [0.5, 0.8, 1.2].into_iter().zip(held_deg) {
            let held = largest_held_slide_deg(robot, speed_mps);
            assert_eq!(held, expected, "{robot} at {speed_mps} m/s");
        }
    }
}

/// `robot` at rest, its tyres sliding on the floor.
fn sliding(robot: &str) -> (RobotProfile, CadModel, PhysicsState) {
    let (profile, cad) = bundled(robot);
    let centre = Position::bounded(1.44);
    let mut state = PhysicsState::new_at_pose(centre, centre, Angle::bounded(0.0));
    state.is_slipping = true;
    state.patch_sliding = [true; 2];
    (profile, cad, state)
}

/// The kinetic grip of `profile` as an acceleration, in m/s^2.
fn kinetic_accel(profile: &RobotProfile) -> f32 {
    profile.effective_grip().1.get() * super::GRAVITY.get()
}

#[test]
fn wheels_spun_against_the_floor_pull_along_their_slip_with_kinetic_grip() {
    let (profile, cad, mut state) = sliding("classic_mouse");
    let maze = crate::tests::open_arena(16, 16);
    // the rims spin at 1 m/s while the body drifts sideways at 0.5 m/s: each patch slips back and to the left
    state.rim_left = exact_units::Fixed::of(1.0);
    state.rim_right = exact_units::Fixed::of(1.0);
    state.vy = exact_units::Fixed::of(0.5);
    // the motors hold the rims at their speed
    let cmd = twist(1.0, 0.0, 0.06);
    step_vehicle_physics(
        &mut state,
        &profile,
        &cad,
        &maze,
        &cmd,
        Time::bounded(0.001),
    );
    let (ax, ay) = (state.ax.get(), state.ay.get());
    let slip = (state.vx.get() - 1.0, state.vy.get());
    let cross = ax * slip.1 - ay * slip.0;
    assert!(
        ax * slip.0 + ay * slip.1 < 0.0 && cross.abs() < 1e-3 * ax.hypot(ay) * slip.0.hypot(slip.1),
        "the floor pulls ({ax}, {ay}) m/s^2 against a slip of {slip:?} m/s"
    );
    let grip = kinetic_accel(&profile);
    assert!(
        (ax.hypot(ay) - grip).abs() < 1e-3 * grip,
        "the floor pulls {} m/s^2, not the kinetic grip of {grip} m/s^2",
        ax.hypot(ay)
    );
    assert!(
        state.omega.get().abs() < 1e-9,
        "the pulls are even: the body does not turn"
    );
}

#[test]
fn full_power_on_a_slippery_floor_spins_the_wheels() {
    let (mut profile, cad) = bundled("classic_mouse");
    profile.mu_static = Ratio::bounded(0.3);
    profile.mu_kinetic = Ratio::bounded(0.2);
    let maze = crate::tests::open_arena(16, 16);
    let centre = Position::bounded(1.44);
    let mut state = PhysicsState::new_at_pose(centre, centre, Angle::bounded(0.0));
    let cmd = twist(2.0, 0.0, 30.0);
    let dt = Time::bounded(0.001);
    for _ in 0..100 {
        step_vehicle_physics(&mut state, &profile, &cad, &maze, &cmd, dt);
    }
    assert!(state.is_slipping, "the motors' push did not break the grip");
    let (vx, rim) = (state.vx.get(), state.rim_left.get());
    assert!(
        rim > vx + 0.2,
        "the rims turn at {rim} m/s, the body moves at {vx} m/s"
    );
    assert_eq!(
        state.rim_left.get(),
        state.rim_right.get(),
        "both wheels spin alike"
    );
    let grip = kinetic_accel(&profile);
    assert!(
        (state.ax.get() - grip).abs() < 1e-3 * grip,
        "the spinning wheels push with {} m/s^2, not the kinetic grip of {grip} m/s^2",
        state.ax.get()
    );
    // the encoders count the rims, not the floor
    assert!(
        state.encoder_left.get() > (vx * 0.1).mul_add(0.5, 0.01),
        "the encoders count the spin"
    );
}

#[test]
fn a_sideways_slide_loses_energy_and_stops_at_its_kinetic_grip() {
    let (profile, cad, mut state) = sliding("classic_mouse");
    let maze = crate::tests::open_arena(16, 16);
    state.vy = exact_units::Fixed::of(1.0);
    let mass = profile.body_mass_kg();
    let dt = 0.001;
    let grip = kinetic_accel(&profile);
    let mut energy = 0.5 * mass;
    let mut patch_changes = 0;
    let mut patches = state.patch_sliding;
    for step in 1..=300 {
        let (vx, vy) = (state.vx.get(), state.vy.get());
        step_vehicle_physics(
            &mut state,
            &profile,
            &cad,
            &maze,
            &Drive::Stop,
            Time::bounded(dt),
        );
        // the body moves straight: its momentum changes by the floor's impulse alone, but for the scrub of a robot
        // nearly at rest
        let impulse = (state.ax.get() * dt, state.ay.get() * dt);
        let momentum_change = (state.vx.get() - vx, state.vy.get() - vy);
        let scrubbed = state.speed().get() < 0.008;
        assert!(
            scrubbed
                || (momentum_change.0 - impulse.0).abs() < 1e-6
                    && (momentum_change.1 - impulse.1).abs() < 1e-6,
            "step {step}: the speed changed by {momentum_change:?}, the floor gave {impulse:?}"
        );
        let energy_now = 0.5 * mass * state.speed().get().powi(2);
        assert!(energy_now <= energy, "step {step}: the slide gained energy");
        energy = energy_now;
        assert!(state.vy.get() >= 0.0, "step {step}: the slide reversed");
        if state.vy.get() > 0.05 {
            let expected = 1.0 - grip * step as f32 * dt;
            assert!(
                (state.vy.get() - expected).abs() < 2e-3,
                "step {step}: the slide is at {} m/s, not {expected} m/s",
                state.vy.get()
            );
        }
        patch_changes += usize::from(state.patch_sliding != patches);
        patches = state.patch_sliding;
    }
    assert!(state.speed().get() < 1e-3, "the slide did not stop");
    assert!(!state.is_slipping, "the tyres did not grip again");
    assert!(state.omega.get().abs() < 1e-9, "the slide turned the body");
    assert!(
        patch_changes <= 1,
        "the patches stuck and slid {patch_changes} times"
    );
}
