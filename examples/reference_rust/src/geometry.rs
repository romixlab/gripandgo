//! Where things are: the maze's cells in metres, and the robot's pose in the maze.

use crate::maze::Dir;
use crate::units::{kg_m2, kilograms, metres, newtons, position_m, radians, ratio};
use micromouse_sdk::mm_api::{Cell, ConfigOwned, SensorFrame};
use std::f32::consts::{PI, TAU};

/// Standard gravity, in m/s².
const GRAVITY_MPS2: f32 = 9.806_65;

/// The measures of the maze and the robot that driving and sensing need, in metres.
#[derive(Debug, Clone, Copy)]
pub struct Geometry {
    /// From one post's centre to the next.
    pub cell_m: f32,
    /// A wall's thickness.
    pub wall_m: f32,
    /// From the robot's centre to its nose, where the front rangefinder sits.
    pub nose_m: f32,
    /// From the robot's centre to its side, where the side rangefinders sit.
    pub side_m: f32,
    /// Between the wheels' contact patches.
    pub track_m: f32,
    /// The most acceleration the tyres' static grip gives, in m/s²: the friction coefficient times gravity.
    pub grip_mps2: f32,
    /// The most acceleration the tyres give while they slide, in m/s²: the kinetic friction coefficient times gravity.
    pub slide_mps2: f32,
    /// The most yaw acceleration the motors give, in rad/s²; `None` where the contract does not say.
    pub motor_yaw_accel: Option<f32>,
    /// The most yaw acceleration the tyres give while they slide, in rad/s²: each wheel's kinetic grip on its share
    /// of the weight and the downforce, pulling the two ways half the track out. `None` where the contract does not
    /// say the body's moment of inertia.
    pub slide_yaw_accel: Option<f32>,
}

impl Geometry {
    /// The classic mouse in a classic maze, for tests.
    pub const CLASSIC: Self = Self {
        cell_m: 0.18,
        wall_m: 0.012,
        nose_m: 0.047,
        side_m: 0.037,
        track_m: 0.0636,
        grip_mps2: 0.85 * GRAVITY_MPS2,
        slide_mps2: 0.60 * GRAVITY_MPS2,
        motor_yaw_accel: Some(610.0),
        slide_yaw_accel: Some(251.0),
    };

    /// The measures in `config`.
    pub(crate) fn of(config: &ConfigOwned) -> Self {
        let robot = &config.robot;
        let track_m = metres(robot.wheel_track);
        // half the motor force at each wheel, pushing the wheels apart, makes a couple of force * track / 2
        let (force_n, inertia_kg_m2) = (newtons(robot.motor_force_max), kg_m2(robot.yaw_inertia));
        let motor_yaw_accel =
            (force_n > 0.0 && inertia_kg_m2 > 0.0).then(|| 0.5 * force_n * track_m / inertia_kg_m2);
        // the kinetic grip on the weight and the downforce, half at each wheel, makes a couple of force * track / 2
        let load_n = kilograms(robot.mass).mul_add(GRAVITY_MPS2, newtons(robot.downforce));
        let slide_yaw_accel = (inertia_kg_m2 > 0.0)
            .then(|| 0.5 * ratio(robot.mu_kinetic) * load_n * track_m / inertia_kg_m2);
        Self {
            cell_m: metres(config.cell_size),
            wall_m: metres(config.wall_thickness),
            nose_m: 0.5 * metres(robot.length),
            side_m: 0.5 * metres(robot.width),
            track_m,
            grip_mps2: ratio(robot.mu_static) * GRAVITY_MPS2,
            slide_mps2: ratio(robot.mu_kinetic) * GRAVITY_MPS2,
            motor_yaw_accel,
            slide_yaw_accel,
        }
    }

    /// The centre of `cell`: x east, y north of the maze's south-west corner.
    pub(crate) fn centre(&self, cell: Cell) -> (f32, f32) {
        (
            (f32::from(cell.col) + 0.5) * self.cell_m,
            (f32::from(cell.row) + 0.5) * self.cell_m,
        )
    }

    /// The cell `x`, `y` lies in, or `None` south or west of the maze or past what a cell's `u8` counts.
    pub(crate) fn cell_at(&self, x_m: f32, y_m: f32) -> Option<Cell> {
        let index = |m: f32| {
            let i = (m / self.cell_m).floor();
            (0.0..256.0).contains(&i).then_some(i as u8)
        };
        Some(Cell {
            col: index(x_m)?,
            row: index(y_m)?,
        })
    }
}

/// Where the robot is and where it points, from its odometry and gyroscope.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Pose {
    /// East of the maze's south-west corner.
    pub(crate) x_m: f32,
    /// North of the maze's south-west corner.
    pub(crate) y_m: f32,
    /// Heading: 0 east, counter-clockwise positive.
    pub(crate) yaw_rad: f32,
}

impl Pose {
    /// The pose in `frame`.
    pub(crate) fn of(frame: &SensorFrame) -> Self {
        Self {
            x_m: position_m(frame.odometry.x),
            y_m: position_m(frame.odometry.y),
            yaw_rad: radians(frame.imu.yaw),
        }
    }

    /// How far the robot is from the point `x`, `y`: ahead along `dir` and to the left of it.
    pub(crate) fn offset_from(&self, (x, y): (f32, f32), dir: Dir) -> (f32, f32) {
        let (dx, dy) = (self.x_m - x, self.y_m - y);
        let (ax, ay) = dir.unit();
        let (lx, ly) = dir.left().unit();
        (dx * ax + dy * ay, dx * lx + dy * ly)
    }

    /// The direction of the maze nearest the heading, and how far the heading turns left of it in radians.
    pub(crate) fn nearest_dir(&self) -> (Dir, f32) {
        Dir::ALL
            .into_iter()
            .map(|dir| (dir, wrap(self.yaw_rad - dir.heading_rad())))
            .min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .expect("there are four directions to choose from")
    }
}

/// `angle` turned by whole turns to within ±π.
pub fn wrap(angle: f32) -> f32 {
    (angle + PI).rem_euclid(TAU) - PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use micromouse_sdk::mm_api::{Force, Friction, Length, Mass, MomentOfInertia, Period, Robot};

    fn config(motor_force_max: Force, yaw_inertia: MomentOfInertia) -> ConfigOwned {
        ConfigOwned {
            maze_width: 16,
            maze_height: 16,
            cell_size: Length::bounded(180_000),
            wall_thickness: Length::bounded(12_000),
            step_period: Period::bounded(20_000),
            start: Cell { col: 0, row: 0 },
            goals: vec![Cell { col: 7, row: 7 }],
            robot: Robot {
                length: Length::bounded(96_000),
                width: Length::bounded(76_000),
                wheel_track: Length::bounded(65_000),
                wheelbase: Length::bounded(52_000),
                mass: Mass::bounded(95_000),
                mu_static: Friction::bounded(850),
                mu_kinetic: Friction::bounded(600),
                motor_force_max,
                yaw_inertia,
                downforce: Force::bounded(0),
            },
            absent_posts: Vec::new(),
        }
    }

    #[test]
    fn the_motors_yaw_bound_is_their_couple_over_the_yaw_inertia() {
        let geometry = Geometry::of(&config(
            Force::bounded(1_350),
            MomentOfInertia::bounded(72_000),
        ));
        let expected = 0.5 * 1.35 * 0.065 / 72e-6;
        let bound = geometry.motor_yaw_accel.expect("the contract gives both");
        assert!((bound - expected).abs() < 1e-3 * expected, "{bound} rad/s²");
        for (force, inertia) in [(0, 72_000), (1_350, 0)] {
            let geometry = Geometry::of(&config(
                Force::bounded(force),
                MomentOfInertia::bounded(inertia),
            ));
            assert_eq!(
                geometry.motor_yaw_accel, None,
                "a host of contract w1.0 says neither"
            );
        }
    }
}
