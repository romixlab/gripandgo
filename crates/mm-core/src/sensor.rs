//! Laser/ToF rangefinder raycasting and sensor packet builder.

use crate::cad::CadModel;
use crate::maze::{Maze, ObstacleRect};
use crate::physics::PhysicsState;
use crate::quantity::{
    Acceleration, Angle, Distance, Length, MaybeNan, PathLength, Position, Speed, Time, YawRate,
};
use exact_units::Fixed;
use serde::{Deserialize, Serialize};

/// The farthest a rangefinder sees.
pub const SENSOR_RANGE_MAX: Length<Distance> = Length::bounded(1.50);

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SensorRay {
    pub origin: [f32; 2],
    pub hit: [f32; 2],
    /// From the sensor to the wall it sees, at most [`SENSOR_RANGE_MAX`].
    #[serde(rename = "distance_m")]
    pub distance: Length<Distance>,
}

/// What the sensors read at one tick, in the simulator's floats; [`crate::contract`] turns it into the solver's
/// `SensorFrame`.
#[derive(Debug, Clone, Copy)]
pub struct SensorReading {
    pub tick: u64,
    pub time: Time<MaybeNan>,
    /// Front, front-left, front-right, left, right, as the rays of [`SensorSuiteOutput`].
    pub ranges: [Length<Distance>; 5],
    pub wall_front: bool,
    pub wall_left: bool,
    pub wall_right: bool,
    pub wall_front_left: bool,
    pub wall_front_right: bool,
    pub slipping: bool,
    pub wall_contact: bool,
    pub in_goal: bool,
    pub yaw: Angle<MaybeNan>,
    pub yaw_rate: YawRate<MaybeNan>,
    pub accel_long: Acceleration<MaybeNan>,
    pub accel_lat: Acceleration<MaybeNan>,
    pub forward_speed: Speed<MaybeNan>,
    pub lateral_speed: Speed<MaybeNan>,
    pub encoder_left: Length<PathLength, MaybeNan>,
    pub encoder_right: Length<PathLength, MaybeNan>,
    pub x: Position<MaybeNan>,
    pub y: Position<MaybeNan>,
    pub col: u32,
    pub row: u32,
}

#[derive(Debug, Clone)]
pub struct SensorSuiteOutput {
    pub reading: SensorReading,
    pub rays: [SensorRay; 5],
}

/// Where the robot stands: its centre in metres from the maze's corner and its heading from +x towards +y.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub x_m: f32,
    pub y_m: f32,
    pub yaw_rad: f32,
}

/// Cast the 5 rangefinder rays of a robot at `pose`.
///
/// They are mounted near the outer contour of the 3D CAD chassis: index 0 front (0 deg), 1 front-left (+45 deg), 2 front-right (-45 deg), 3 left (+90 deg), 4 right (-90 deg).
///
/// # Panics
///
/// Never: a ray's distance starts at [`SENSOR_RANGE_MAX`] and only a nearer hit replaces it, which a NaN never is.
pub fn cast_rays(pose: Pose, cad: &CadModel, maze: &Maze) -> [SensorRay; 5] {
    let obstacles = maze.all_wall_rects();

    let hl = 0.42 * cad.length_m;
    let hw = 0.42 * cad.width_m;

    // Sensor mount offsets in robot body frame (+X forward, +Y left) and local ray angles
    let mounts: [([f32; 2], f32); 5] = [
        ([hl, 0.0], 0.0),                                        // Front
        ([hl * 0.75, hw * 0.72], std::f32::consts::FRAC_PI_4),   // Front-Left (+45 deg)
        ([hl * 0.75, -hw * 0.72], -std::f32::consts::FRAC_PI_4), // Front-Right (-45 deg)
        ([hl * 0.18, hw], std::f32::consts::FRAC_PI_2),          // Left (+90 deg)
        ([hl * 0.18, -hw], -std::f32::consts::FRAC_PI_2),        // Right (-90 deg)
    ];

    let Pose {
        x_m: x,
        y_m: y,
        yaw_rad: yaw,
    } = pose;
    let (sy, cy) = yaw.sin_cos();
    let mut rays = [SensorRay {
        origin: [0.0, 0.0],
        hit: [0.0, 0.0],
        distance: SENSOR_RANGE_MAX,
    }; 5];

    for (ray, &(local_pos, rel_angle)) in rays.iter_mut().zip(&mounts) {
        let ox = x + local_pos[0] * cy - local_pos[1] * sy;
        let oy = y + local_pos[0] * sy + local_pos[1] * cy;
        let ray_angle = yaw + rel_angle;
        let (dy, dx) = ray_angle.sin_cos();

        let dist = raycast_obstacles([ox, oy], [dx, dy], SENSOR_RANGE_MAX.get(), &obstacles);
        *ray = SensorRay {
            origin: [ox, oy],
            hit: [ox + dx * dist, oy + dy * dist],
            distance: Fixed::try_new(dist)
                .expect("a ray's distance is its range or a nearer hit, never NaN"),
        };
    }
    rays
}

/// The sensor packet of a robot in `state`: its 5 rangefinder rays ([`cast_rays`]), the walls they see, the IMU,
/// encoders and odometry.
pub fn sample_sensors(
    tick: u64,
    time: Time<MaybeNan>,
    state: &PhysicsState,
    cad: &CadModel,
    maze: &Maze,
    wall_contact_since_last_tick: bool,
) -> SensorSuiteOutput {
    let (x, y) = (state.x.raw(), state.y.raw());
    let pose = Pose {
        x_m: x,
        y_m: y,
        yaw_rad: state.yaw.get(),
    };
    let rays = cast_rays(pose, cad, maze);

    let (col, row) = maze.world_to_cell(x, y);
    let in_goal = maze.is_goal(col, row);

    // Thresholds calibrated to cell geometry relative to chassis sensor mounts:
    // At cell center, an adjacent wall is ~45-55mm away; an open cell's next wall is ~225mm away.
    let front_thresh = (maze.cell_size_m * 0.58).max(0.075);
    let side_thresh = (maze.cell_size_m * 0.58).max(0.075);
    let diag_thresh = (maze.cell_size_m * 0.82).max(0.10);
    let [front, front_left, front_right, left, right] = rays.map(|r| r.distance.get());

    let reading = SensorReading {
        tick,
        time,
        ranges: rays.map(|r| r.distance),
        wall_front: front < front_thresh,
        wall_left: left < side_thresh,
        wall_right: right < side_thresh,
        wall_front_left: front_left < diag_thresh,
        wall_front_right: front_right < diag_thresh,
        slipping: state.is_slipping,
        wall_contact: wall_contact_since_last_tick,
        in_goal,
        yaw: state.yaw,
        yaw_rate: state.omega,
        accel_long: state.ax,
        accel_lat: state.ay,
        forward_speed: state.vx,
        lateral_speed: state.vy,
        encoder_left: state.encoder_left,
        encoder_right: state.encoder_right,
        x: state.x,
        y: state.y,
        col,
        row,
    };

    SensorSuiteOutput { reading, rays }
}

fn raycast_obstacles(
    origin: [f32; 2],
    dir: [f32; 2],
    max_dist: f32,
    obstacles: &[ObstacleRect],
) -> f32 {
    let mut best = max_dist;
    let inv_x = if dir[0].abs() > 1e-8 {
        1.0 / dir[0]
    } else {
        f32::INFINITY * dir[0].signum()
    };
    let inv_y = if dir[1].abs() > 1e-8 {
        1.0 / dir[1]
    } else {
        f32::INFINITY * dir[1].signum()
    };

    for r in obstacles {
        let tx1 = (r.min_x - origin[0]) * inv_x;
        let tx2 = (r.max_x - origin[0]) * inv_x;
        let tmin_x = tx1.min(tx2);
        let tmax_x = tx1.max(tx2);

        let ty1 = (r.min_y - origin[1]) * inv_y;
        let ty2 = (r.max_y - origin[1]) * inv_y;
        let tmin_y = ty1.min(ty2);
        let tmax_y = ty1.max(ty2);

        let t_enter = tmin_x.max(tmin_y);
        let t_exit = tmax_x.min(tmax_y);

        if t_exit >= 0.0 && t_enter <= t_exit {
            let hit_t = if t_enter >= 0.0 { t_enter } else { 0.0 };
            if hit_t < best {
                best = hit_t;
            }
        }
    }
    best
}
