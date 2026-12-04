//! Where things are: the maze's cells in metres, and the robot's pose in the maze.

use crate::maze::Dir;
use crate::units::{metres, position_m, radians, ratio};
use micromouse_sdk::mm_api::{Cell, ConfigOwned, SensorFrame};
use std::f32::consts::{PI, TAU};

/// Standard gravity, in m/s².
const GRAVITY_MPS2: f32 = 9.806_65;

/// The measures of the maze and the robot that driving and sensing need, in metres.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Geometry {
    /// From one post's centre to the next.
    pub(crate) cell_m: f32,
    /// A wall's thickness.
    pub(crate) wall_m: f32,
    /// From the robot's centre to its nose, where the front rangefinder sits.
    pub(crate) nose_m: f32,
    /// From the robot's centre to its side, where the side rangefinders sit.
    pub(crate) side_m: f32,
    /// Between the wheels' contact patches.
    pub(crate) track_m: f32,
    /// The most acceleration the tyres' static grip gives, in m/s²: the friction coefficient times gravity.
    pub(crate) grip_mps2: f32,
}

impl Geometry {
    /// The classic mouse in a classic maze, for tests.
    #[cfg(test)]
    pub(crate) const CLASSIC: Self = Self {
        cell_m: 0.18,
        wall_m: 0.012,
        nose_m: 0.047,
        side_m: 0.037,
        track_m: 0.0636,
        grip_mps2: 0.85 * GRAVITY_MPS2,
    };

    /// The measures in `config`.
    pub(crate) fn of(config: &ConfigOwned) -> Self {
        Self {
            cell_m: metres(config.cell_size),
            wall_m: metres(config.wall_thickness),
            nose_m: 0.5 * metres(config.robot.length),
            side_m: 0.5 * metres(config.robot.width),
            track_m: metres(config.robot.wheel_track),
            grip_mps2: ratio(config.robot.mu_static) * GRAVITY_MPS2,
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
pub(crate) fn wrap(angle: f32) -> f32 {
    (angle + PI).rem_euclid(TAU) - PI
}
