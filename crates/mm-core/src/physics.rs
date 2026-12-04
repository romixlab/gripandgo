//! Rigid-body Micromouse cornering physics, tire traction circle (static vs. kinetic
//! grip + tire load sensitivity), slip/drift dynamics, and 2D convex-hull wall collision.

use crate::cad::{CadModel, CadUnits};
use crate::maze::{saturating_i32, Maze, ObstacleRect};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};

pub const GRAVITY_MPS2: f32 = 9.80665;

/// Configurable physical parameters for a Micromouse robot.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotProfile {
    pub name: String,
    #[serde(default)]
    pub cad_file: Option<String>,
    #[serde(default)]
    pub cad_units: CadUnits,
    /// Total robot mass in kilograms (e.g. 0.095 = 95 grams).
    pub mass_kg: f32,
    /// Peak static tire-floor coefficient of friction before breakaway.
    pub mu_static: f32,
    /// Kinetic (sliding) coefficient of friction once traction is broken.
    pub mu_kinetic: f32,
    /// Rolling resistance coefficient.
    #[serde(default = "default_rolling_resistance")]
    pub rolling_resistance: f32,
    /// Optional vacuum/suction fan downforce in Newtons (0.0 for standard mice).
    #[serde(default)]
    pub downforce_n: f32,
    /// Maximum motor drive force capability in Newtons (bounds straight-line acceleration
    /// so heavier mice accelerate slower even on high-grip floors).
    #[serde(default = "default_max_motor_force_n")]
    pub max_motor_force_n: f32,
    /// Maximum wheel linear top speed in m/s.
    #[serde(default = "default_max_wheel_speed")]
    pub max_wheel_speed_mps: f32,
}

fn default_rolling_resistance() -> f32 {
    0.015
}
fn default_max_motor_force_n() -> f32 {
    1.35
}
fn default_max_wheel_speed() -> f32 {
    3.5
}

impl Default for RobotProfile {
    fn default() -> Self {
        Self {
            name: "Classic Micromouse (95g)".to_owned(),
            cad_file: None,
            cad_units: CadUnits::Auto,
            mass_kg: 0.095,
            mu_static: 0.85,
            mu_kinetic: 0.60,
            rolling_resistance: default_rolling_resistance(),
            downforce_n: 0.0,
            max_motor_force_n: default_max_motor_force_n(),
            max_wheel_speed_mps: default_max_wheel_speed(),
        }
    }
}

impl RobotProfile {
    pub fn load_toml(path: &Path) -> Result<(Self, CadModel), String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("Failed to read robot profile '{}': {}", path.display(), e))?;
        let profile: Self = toml::from_str(&text)
            .map_err(|e| format!("Invalid robot TOML '{}': {}", path.display(), e))?;
        let base_dir = path.parent().unwrap_or_else(|| Path::new("."));
        let cad = profile.resolve_cad(Some(base_dir))?;
        Ok((profile, cad))
    }

    pub fn resolve_cad(&self, base_dir: Option<&Path>) -> Result<CadModel, String> {
        if let Some(ref rel) = self.cad_file {
            let p = PathBuf::from(rel);
            let full = if p.is_absolute() {
                p
            } else if let Some(dir) = base_dir {
                dir.join(&p)
            } else {
                p
            };
            CadModel::load_from_path(&full, self.cad_units)
        } else {
            Ok(CadModel::default_classic_chassis())
        }
    }

    /// Effective tire grip coefficients accounting for miniature foam/silicone tire
    /// vertical load sensitivity: heavier vertical load per contact area slightly lowers
    /// peak friction coefficient unless compensated by tire width or suction.
    pub fn effective_grip(&self) -> (f32, f32) {
        let m = self.mass_kg.max(0.015);
        let load_factor = (0.090 / m).powf(0.10).clamp(0.78, 1.18);
        let ms = (self.mu_static * load_factor).max(0.05);
        let mk = (self.mu_kinetic * load_factor).min(ms * 0.95).max(0.03);
        (ms, mk)
    }

    pub fn wheel_track_m(&self, cad: &CadModel) -> f32 {
        (cad.width_m * 0.86).max(0.035)
    }

    pub fn wheelbase_m(&self, cad: &CadModel) -> f32 {
        (cad.length_m * 0.54).max(0.030)
    }
}

/// Instantaneous rigid-body dynamic state of the Micromouse.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PhysicsState {
    pub x_m: f32,
    pub y_m: f32,
    pub yaw_rad: f32,

    /// Body-frame forward velocity (+X nose) in m/s.
    pub vx_mps: f32,
    /// Body-frame lateral slip velocity (+Y left) in m/s.
    pub vy_mps: f32,
    /// Angular yaw rate (+CCW) in rad/s.
    pub omega_rps: f32,

    /// Body-frame longitudinal acceleration in m/s^2.
    pub ax_mps2: f32,
    /// Body-frame lateral acceleration (including centripetal `v_x` * omega) in m/s^2.
    pub ay_mps2: f32,

    pub encoder_left_m: f32,
    pub encoder_right_m: f32,

    /// Ratio of demanded horizontal tire force to maximum static friction limit.
    pub traction_utilization: f32,
    /// Lateral acceleration expressed in G's (|`a_lat`| / 9.81).
    pub lateral_g: f32,
    /// Chassis sideslip angle atan2(vy, |vx|) in degrees.
    pub slip_angle_deg: f32,
    /// True when tires have exceeded static grip and are sliding on kinetic friction.
    pub is_slipping: bool,
    /// True if chassis hull contacted a wall or post on this step.
    pub wall_contact: bool,
    pub collision_count: u32,
    prev_in_contact: bool,
}

impl PhysicsState {
    pub fn new_at_pose(x_m: f32, y_m: f32, yaw_rad: f32) -> Self {
        Self {
            x_m,
            y_m,
            yaw_rad,
            vx_mps: 0.0,
            vy_mps: 0.0,
            omega_rps: 0.0,
            ax_mps2: 0.0,
            ay_mps2: 0.0,
            encoder_left_m: 0.0,
            encoder_right_m: 0.0,
            traction_utilization: 0.0,
            lateral_g: 0.0,
            slip_angle_deg: 0.0,
            is_slipping: false,
            wall_contact: false,
            collision_count: 0,
            prev_in_contact: false,
        }
    }

    pub fn speed_mps(&self) -> f32 {
        self.vx_mps.hypot(self.vy_mps)
    }
}

/// Braking limit of [`Drive::Stop`].
const STOP_ACCEL_MPS2: f32 = 8.0;

/// What the wheels are told until the next solver tick, in the simulator's floats.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Drive {
    /// Turn toward `steer_rad` from the heading now (left positive) and run at `speed_mps`.
    Vector {
        steer_rad: f32,
        speed_mps: f32,
        accel_mps2: f32,
    },
    /// Run at `speed_mps` while turning at `yaw_rate_rps` (counter-clockwise positive).
    Twist {
        speed_mps: f32,
        yaw_rate_rps: f32,
        accel_mps2: f32,
    },
    /// Each wheel at its own speed.
    Wheels {
        left_mps: f32,
        right_mps: f32,
        accel_mps2: f32,
    },
    /// Brake to a stop: the run is over.
    Stop,
}

impl Drive {
    /// The acceleration limit the command asks for.
    pub fn accel_mps2(&self) -> f32 {
        match *self {
            Self::Vector { accel_mps2, .. }
            | Self::Twist { accel_mps2, .. }
            | Self::Wheels { accel_mps2, .. } => accel_mps2,
            Self::Stop => STOP_ACCEL_MPS2,
        }
    }
}

/// Advance vehicle cornering & collision physics by `dt` seconds (typically 0.001 s = 1 kHz).
pub fn step_vehicle_physics(
    state: &mut PhysicsState,
    profile: &RobotProfile,
    cad: &CadModel,
    maze: &Maze,
    cmd: &Drive,
    dt: f32,
) {
    let mass = profile.mass_kg.max(0.015);
    let izz = cad.yaw_inertia_kgm2(mass);
    let track = profile.wheel_track_m(cad);
    let wheelbase = profile.wheelbase_m(cad);
    let max_speed = profile.max_wheel_speed_mps.max(0.3);

    // 1. Decode high-level or wheel-level command into target (vx_cmd, omega_cmd)
    let cmd_accel_cap = if cmd.accel_mps2() > 0.05 {
        cmd.accel_mps2()
    } else {
        5.0
    };

    let (vx_cmd, omega_cmd) = command_targets(cmd, state.vx_mps, max_speed, wheelbase, track);

    // 2. Compute normal load and static/kinetic friction limits
    let normal_force_n = (mass * GRAVITY_MPS2 + profile.downforce_n.max(0.0)).max(0.05);
    let (mu_s, mu_k) = profile.effective_grip();
    let f_static_max = mu_s * normal_force_n;
    let f_kinetic_max = mu_k * normal_force_n;

    // 3. Longitudinal force demand (bounded by both commanded acceleration and motor force capability)
    let tau_v = 0.018f32; // Closed-loop velocity servo time constant (18 ms)
    let desired_dvx_dt = ((vx_cmd - state.vx_mps) / tau_v).clamp(-cmd_accel_cap, cmd_accel_cap);
    let f_roll = profile.rolling_resistance * normal_force_n * state.vx_mps.signum();
    let fx_unclamped = mass * (desired_dvx_dt - state.vy_mps * state.omega_rps)
        + if state.vx_mps.abs() > 0.01 {
            f_roll
        } else {
            0.0
        };
    // Braking can use both motor back-EMF and friction; forward drive is bounded by motor torque
    let motor_cap = profile.max_motor_force_n.max(0.25);
    let is_braking = fx_unclamped * state.vx_mps < 0.0;
    let fx_req = if is_braking {
        fx_unclamped.clamp(-motor_cap * 1.8, motor_cap * 1.8)
    } else {
        fx_unclamped.clamp(-motor_cap, motor_cap)
    };

    // 4. Lateral cornering force & yaw torque demand
    // Rigid body lateral equation: m * (dvy/dt + vx * omega) = Fy
    // To hold zero lateral drift (vy -> 0), tires must supply centripetal force m * vx * omega
    // plus lateral cornering stiffness restoration -k_lat * vy.
    let tau_lat = 0.014f32;
    let fy_req = mass * (state.vx_mps * state.omega_rps - state.vy_mps / tau_lat);

    let tau_omega = 0.025f32;
    let max_ang_accel = (cmd_accel_cap / (0.65 * track)).clamp(18.0, 58.0);
    let max_yaw_torque = (motor_cap * track).min(izz * max_ang_accel);
    let alpha_req =
        ((omega_cmd - state.omega_rps) / tau_omega).clamp(-max_ang_accel, max_ang_accel);
    let tz_req = (izz * alpha_req).clamp(-max_yaw_torque, max_yaw_torque);
    let f_yaw_equiv = tz_req.abs() / (0.5 * track);

    // 5. Combined Traction Circle (Longitudinal + Lateral + Differential Yaw Shear)
    let f_total_req = (fx_req * fx_req + fy_req * fy_req + 0.20 * f_yaw_equiv * f_yaw_equiv).sqrt();
    state.traction_utilization = f_total_req / f_static_max.max(1e-5);

    // Static <-> Kinetic slip hysteresis
    if !state.is_slipping {
        if f_total_req > f_static_max || state.vy_mps.abs() > 0.14 {
            state.is_slipping = true;
        }
    } else if f_total_req <= 0.90 * f_static_max && state.vy_mps.abs() < 0.035 {
        state.is_slipping = false;
    }

    let f_limit = if state.is_slipping {
        f_kinetic_max
    } else {
        f_static_max
    };

    let scale = if f_total_req > f_limit && f_total_req > 1e-6 {
        f_limit / f_total_req
    } else {
        1.0
    };

    let fx_actual = fx_req * scale;
    let fy_actual = fy_req * scale;
    // When tires break traction, yaw authority also saturates slightly with CoM offset effects
    let com_x = cad.com_offset_m[0];
    let tz_actual = tz_req * scale + com_x * fy_actual * 0.25;

    // 6. Integrate body-frame velocities & world pose (semi-implicit Euler at 1 kHz)
    let dvx_dt = (fx_actual / mass) + state.vy_mps * state.omega_rps;
    let dvy_dt = (fy_actual / mass) - state.vx_mps * state.omega_rps;
    let domega_dt = tz_actual / izz;

    state.vx_mps += dvx_dt * dt;
    state.vy_mps += dvy_dt * dt;
    state.omega_rps += domega_dt * dt;

    // Subtle viscous scrub when nearly stopped to prevent float jitter
    if vx_cmd.abs() < 1e-3 && omega_cmd.abs() < 1e-3 && state.speed_mps() < 0.008 {
        state.vx_mps *= 0.85;
        state.vy_mps *= 0.85;
        state.omega_rps *= 0.85;
    }

    // Perceived IMU accelerations (proper acceleration in body frame)
    state.ax_mps2 = fx_actual / mass;
    state.ay_mps2 = fy_actual / mass;
    state.lateral_g = (state.vx_mps * state.omega_rps)
        .abs()
        .max(state.ay_mps2.abs())
        / GRAVITY_MPS2;
    state.slip_angle_deg = if state.speed_mps() > 0.05 {
        state
            .vy_mps
            .atan2(state.vx_mps.abs().max(0.02))
            .to_degrees()
    } else {
        0.0
    };

    // Transform body velocity (vx, vy) into world frame (+X East, +Y North)
    let (s, c) = state.yaw_rad.sin_cos();
    let world_vx = state.vx_mps * c - state.vy_mps * s;
    let world_vy = state.vx_mps * s + state.vy_mps * c;

    state.x_m += world_vx * dt;
    state.y_m += world_vy * dt;
    state.yaw_rad = normalize_angle(state.yaw_rad + state.omega_rps * dt);

    // Update wheel encoders (includes realistic wheelspin component if longitudinally slipping)
    let v_left = state.vx_mps - 0.5 * track * state.omega_rps;
    let v_right = state.vx_mps + 0.5 * track * state.omega_rps;
    state.encoder_left_m += v_left * dt;
    state.encoder_right_m += v_right * dt;

    // 7. Resolve 2D Convex-Hull CAD footprint collisions with maze walls & corner posts
    let hit_any = resolve_wall_collisions(state, cad, maze);

    state.wall_contact = hit_any;
    if hit_any && !state.prev_in_contact {
        state.collision_count += 1;
    }
    state.prev_in_contact = hit_any;
}

/// Target forward speed (m/s) and yaw rate (rad/s) that `cmd` asks for.
fn command_targets(
    cmd: &Drive,
    vx_mps: f32,
    max_speed: f32,
    wheelbase: f32,
    track: f32,
) -> (f32, f32) {
    match *cmd {
        Drive::Vector {
            steer_rad,
            speed_mps,
            ..
        } => {
            let v_tgt = speed_mps.clamp(-max_speed, max_speed);
            // Bicycle/Ackermann curvature kappa = tan(delta) / wheelbase along current travel speed,
            // with gentle low-speed turn assist when large steering angles (>45 deg) are commanded from rest.
            let clamped_steer = steer_rad.clamp(-1.15, 1.15);
            let min_turn_v = if steer_rad.abs() > 0.78 { 0.18 } else { 0.03 };
            let ref_speed = vx_mps.abs().max(min_turn_v);
            let sign = if v_tgt < -0.01 { -1.0 } else { 1.0 };
            let omega = (sign * ref_speed * clamped_steer.tan() / wheelbase).clamp(-22.0, 22.0);
            (v_tgt, omega)
        }
        Drive::Twist {
            speed_mps,
            yaw_rate_rps,
            ..
        } => {
            let v_tgt = speed_mps.clamp(-max_speed, max_speed);
            let omega = yaw_rate_rps.clamp(-28.0, 28.0);
            (v_tgt, omega)
        }
        Drive::Wheels {
            left_mps,
            right_mps,
            ..
        } => {
            let vl = left_mps.clamp(-max_speed, max_speed);
            let vr = right_mps.clamp(-max_speed, max_speed);
            let v_tgt = f32::midpoint(vl, vr);
            let omega = ((vr - vl) / track).clamp(-28.0, 28.0);
            (v_tgt, omega)
        }
        Drive::Stop => (0.0, 0.0),
    }
}

/// Push the hull out of the deepest wall overlap, up to 3 times, bouncing the velocity off
/// the wall; returns whether any wall was hit.
fn resolve_wall_collisions(state: &mut PhysicsState, cad: &CadModel, maze: &Maze) -> bool {
    let (col, row) = maze.world_to_cell(state.x_m, state.y_m);
    let obstacles = maze.local_obstacles(saturating_i32(col), saturating_i32(row), 1);

    let mut hit_any = false;
    for _iter in 0..3 {
        let world_hull = transform_hull(&cad.footprint_hull, state.x_m, state.y_m, state.yaw_rad);
        let mut deepest_mtv: Option<[f32; 2]> = None;
        let mut deepest_depth = 0.0f32;

        for obs in &obstacles {
            if let Some((mtv, depth)) = convex_poly_vs_aabb_mtv(&world_hull, obs) {
                if depth > deepest_depth {
                    deepest_depth = depth;
                    deepest_mtv = Some(mtv);
                }
            }
        }

        if let Some(mtv) = deepest_mtv {
            hit_any = true;
            state.x_m += mtv[0];
            state.y_m += mtv[1];

            let n_len = mtv[0].hypot(mtv[1]);
            if n_len > 1e-7 {
                let nx = mtv[0] / n_len;
                let ny = mtv[1] / n_len;
                let (sy, cy) = state.yaw_rad.sin_cos();
                let mut wvx = state.vx_mps * cy - state.vy_mps * sy;
                let mut wvy = state.vx_mps * sy + state.vy_mps * cy;
                let vn = wvx * nx + wvy * ny;
                if vn < 0.0 {
                    // Inelastic wall bounce + wall sliding friction
                    let restitution = 0.06;
                    wvx -= (1.0 + restitution) * vn * nx;
                    wvy -= (1.0 + restitution) * vn * ny;
                    // Tangential wall scrub
                    let tx = -ny;
                    let ty = nx;
                    let vt = wvx * tx + wvy * ty;
                    wvx -= 0.22 * vt * tx;
                    wvy -= 0.22 * vt * ty;
                    state.omega_rps *= 0.65;

                    state.vx_mps = wvx * cy + wvy * sy;
                    state.vy_mps = -wvx * sy + wvy * cy;
                }
            }
        } else {
            break;
        }
    }
    hit_any
}

pub fn normalize_angle(mut rad: f32) -> f32 {
    while rad > std::f32::consts::PI {
        rad -= std::f32::consts::TAU;
    }
    while rad < -std::f32::consts::PI {
        rad += std::f32::consts::TAU;
    }
    rad
}

pub fn transform_hull(hull: &[[f32; 2]], x: f32, y: f32, yaw: f32) -> Vec<[f32; 2]> {
    let (s, c) = yaw.sin_cos();
    hull.iter()
        .map(|p| [x + p[0] * c - p[1] * s, y + p[0] * s + p[1] * c])
        .collect()
}

/// Separating Axis Theorem (SAT) minimum translation vector pushing `poly` out of `rect`.
fn convex_poly_vs_aabb_mtv(poly: &[[f32; 2]], rect: &ObstacleRect) -> Option<([f32; 2], f32)> {
    if poly.is_empty() {
        return None;
    }

    // Fast AABB broadphase
    let mut p_min_x = f32::INFINITY;
    let mut p_max_x = f32::NEG_INFINITY;
    let mut p_min_y = f32::INFINITY;
    let mut p_max_y = f32::NEG_INFINITY;
    let mut poly_cx = 0.0f32;
    let mut poly_cy = 0.0f32;

    for p in poly {
        p_min_x = p_min_x.min(p[0]);
        p_max_x = p_max_x.max(p[0]);
        p_min_y = p_min_y.min(p[1]);
        p_max_y = p_max_y.max(p[1]);
        poly_cx += p[0];
        poly_cy += p[1];
    }
    if p_max_x <= rect.min_x
        || p_min_x >= rect.max_x
        || p_max_y <= rect.min_y
        || p_min_y >= rect.max_y
    {
        return None;
    }

    poly_cx /= poly.len() as f32;
    poly_cy /= poly.len() as f32;
    let rect_cx = f32::midpoint(rect.min_x, rect.max_x);
    let rect_cy = f32::midpoint(rect.min_y, rect.max_y);

    let rect_pts = [
        [rect.min_x, rect.min_y],
        [rect.max_x, rect.min_y],
        [rect.max_x, rect.max_y],
        [rect.min_x, rect.max_y],
    ];

    let mut min_overlap = f32::INFINITY;
    let mut best_axis = [0.0f32, 0.0f32];

    let mut test_axis = |ax: f32, ay: f32| -> bool {
        let len = ax.hypot(ay);
        if len < 1e-7 {
            return true;
        }
        let ux = ax / len;
        let uy = ay / len;

        let mut min_a = f32::INFINITY;
        let mut max_a = f32::NEG_INFINITY;
        for p in poly {
            let proj = p[0] * ux + p[1] * uy;
            min_a = min_a.min(proj);
            max_a = max_a.max(proj);
        }

        let mut min_b = f32::INFINITY;
        let mut max_b = f32::NEG_INFINITY;
        for p in &rect_pts {
            let proj = p[0] * ux + p[1] * uy;
            min_b = min_b.min(proj);
            max_b = max_b.max(proj);
        }

        let overlap = max_a.min(max_b) - min_a.max(min_b);
        if overlap <= 0.0 {
            return false;
        }
        if overlap < min_overlap {
            min_overlap = overlap;
            let dir_sign = if (poly_cx - rect_cx) * ux + (poly_cy - rect_cy) * uy >= 0.0 {
                1.0
            } else {
                -1.0
            };
            best_axis = [ux * dir_sign, uy * dir_sign];
        }
        true
    };

    if !test_axis(1.0, 0.0) || !test_axis(0.0, 1.0) {
        return None;
    }

    for (pi, pj) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        let ex = pj[0] - pi[0];
        let ey = pj[1] - pi[1];
        if !test_axis(-ey, ex) {
            return None;
        }
    }

    if min_overlap.is_finite() && min_overlap > 1e-7 {
        Some((
            [best_axis[0] * min_overlap, best_axis[1] * min_overlap],
            min_overlap,
        ))
    } else {
        None
    }
}
