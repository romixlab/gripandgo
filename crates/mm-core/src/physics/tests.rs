//! The tyre model: gripping runs as the physics has always given them, bit for bit.

use super::{Drive, PhysicsState, RobotProfile, step_vehicle_physics};
use crate::cad::CadModel;
use crate::quantity::{Acceleration, Angle, Position, Speed, Time, YawRate};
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
