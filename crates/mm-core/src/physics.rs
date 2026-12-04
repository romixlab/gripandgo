//! Rigid-body Micromouse cornering physics, tire traction circle (static vs. kinetic
//! grip + tire load sensitivity), slip/drift dynamics, and 2D convex-hull wall collision.

use crate::cad::{CadModel, CadUnits};
use crate::maze::{Maze, ObstacleRect, saturating_i32};
use crate::quantity::{
    Acceleration, Angle, Degrees, Distance, Force, Length, Mass, MaybeNan, PathLength, Position,
    Ratio, Speed, Time, Width, YawAccel, YawRate, of_number,
};
use exact_units::Fixed;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};

/// Standard gravity.
pub const GRAVITY: Acceleration = Acceleration::bounded(9.80665);

/// Configurable physical parameters for a Micromouse robot.
///
/// A profile file names each number with its unit (`mass_kg`, `max_wheel_speed_mps`); the fields carry it in their
/// types.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RobotProfile {
    pub name: String,
    #[serde(default)]
    pub cad_file: Option<String>,
    #[serde(default)]
    pub cad_units: CadUnits,
    /// Total robot mass (e.g. 0.095 kg = 95 grams).
    #[serde(rename = "mass_kg")]
    pub mass: Mass,
    /// Peak static tire-floor coefficient of friction before breakaway.
    pub mu_static: Ratio,
    /// Kinetic (sliding) coefficient of friction once traction is broken.
    pub mu_kinetic: Ratio,
    /// Rolling resistance coefficient.
    #[serde(default = "default_rolling_resistance")]
    pub rolling_resistance: Ratio,
    /// Optional vacuum/suction fan downforce (0 N for standard mice).
    #[serde(default, rename = "downforce_n")]
    pub downforce: Force,
    /// Maximum motor drive force capability (bounds straight-line acceleration
    /// so heavier mice accelerate slower even on high-grip floors).
    #[serde(default = "default_motor_force_max", rename = "max_motor_force_n")]
    pub motor_force_max: Force,
    /// Maximum wheel linear top speed.
    #[serde(default = "default_wheel_speed_max", rename = "max_wheel_speed_mps")]
    pub wheel_speed_max: Speed,
}

fn default_rolling_resistance() -> Ratio {
    Ratio::bounded(0.015)
}
fn default_motor_force_max() -> Force {
    Force::bounded(1.35)
}
fn default_wheel_speed_max() -> Speed {
    Speed::bounded(3.5)
}

impl Default for RobotProfile {
    fn default() -> Self {
        Self {
            name: "Classic Micromouse (95g)".to_owned(),
            cad_file: None,
            cad_units: CadUnits::Auto,
            mass: Mass::bounded(0.095),
            mu_static: Ratio::bounded(0.85),
            mu_kinetic: Ratio::bounded(0.60),
            rolling_resistance: default_rolling_resistance(),
            downforce: Force::bounded(0.0),
            motor_force_max: default_motor_force_max(),
            wheel_speed_max: default_wheel_speed_max(),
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

    /// Effective tire grip coefficients, static and kinetic, accounting for miniature foam/silicone tire
    /// vertical load sensitivity: heavier vertical load per contact area slightly lowers
    /// peak friction coefficient unless compensated by tire width or suction.
    pub fn effective_grip(&self) -> (Ratio, Ratio) {
        let m = self.mass.get().max(0.015);
        let load_factor = (0.090 / m).powf(0.10).clamp(0.78, 1.18);
        let ms = (self.mu_static.get() * load_factor).max(0.05);
        let mk = (self.mu_kinetic.get() * load_factor)
            .min(ms * 0.95)
            .max(0.03);
        (of_number(ms), of_number(mk))
    }

    /// Between the wheels' contact patches, across the chassis.
    pub fn wheel_track(&self, cad: &CadModel) -> Length<Width> {
        of_number((cad.width_m * 0.86).max(0.035))
    }

    /// Between the axles, along the chassis.
    pub fn wheelbase(&self, cad: &CadModel) -> Length<Distance> {
        of_number((cad.length_m * 0.54).max(0.030))
    }
}

/// Instantaneous rigid-body dynamic state of the Micromouse.
///
/// The integrator's values are [`MaybeNan`]: IEEE 754 arithmetic, unchecked at each step.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PhysicsState {
    /// East of the maze's south-west corner.
    pub x: Position<MaybeNan>,
    /// North of the maze's south-west corner.
    pub y: Position<MaybeNan>,
    /// Heading: 0 east, counter-clockwise positive, within ±π.
    pub yaw: Angle<MaybeNan>,

    /// Body-frame forward velocity (+X nose).
    pub vx: Speed<MaybeNan>,
    /// Body-frame lateral slip velocity (+Y left).
    pub vy: Speed<MaybeNan>,
    /// Angular yaw rate (+CCW).
    pub omega: YawRate<MaybeNan>,

    /// Body-frame longitudinal acceleration.
    pub ax: Acceleration<MaybeNan>,
    /// Body-frame lateral acceleration (including centripetal `v_x` * omega).
    pub ay: Acceleration<MaybeNan>,

    /// How far the left wheel rolled.
    pub encoder_left: Length<PathLength, MaybeNan>,
    /// How far the right wheel rolled.
    pub encoder_right: Length<PathLength, MaybeNan>,

    /// Ratio of demanded horizontal tire force to maximum static friction limit.
    pub traction_utilization: Ratio<MaybeNan>,
    /// Lateral acceleration expressed in G's (|`a_lat`| / 9.81).
    pub lateral_g: Ratio<MaybeNan>,
    /// Chassis sideslip angle atan2(vy, |vx|).
    pub slip_angle: Degrees<MaybeNan>,
    /// True when tires have exceeded static grip and are sliding on kinetic friction.
    pub is_slipping: bool,
    /// True if chassis hull contacted a wall or post on this step.
    pub wall_contact: bool,
    pub collision_count: u32,
    prev_in_contact: bool,
}

impl PhysicsState {
    /// At rest at `x`, `y`, heading `yaw`.
    pub fn new_at_pose(x: Position, y: Position, yaw: Angle) -> Self {
        Self {
            x: Position::new(x.get().maybe_nan()),
            y: Position::new(y.get().maybe_nan()),
            yaw: yaw.maybe_nan(),
            vx: Fixed::of(0.0),
            vy: Fixed::of(0.0),
            omega: Fixed::of(0.0),
            ax: Fixed::of(0.0),
            ay: Fixed::of(0.0),
            encoder_left: Fixed::of(0.0),
            encoder_right: Fixed::of(0.0),
            traction_utilization: Fixed::of(0.0),
            lateral_g: Fixed::of(0.0),
            slip_angle: Fixed::of(0.0),
            is_slipping: false,
            wall_contact: false,
            collision_count: 0,
            prev_in_contact: false,
        }
    }

    /// Speed over the floor, forward and lateral together.
    pub fn speed(&self) -> Speed<MaybeNan> {
        Fixed::of(self.vx.get().hypot(self.vy.get()))
    }
}

/// The pose and velocities of [`PhysicsState`] as the numbers of their SI units, for the formulas of one step.
#[derive(Debug, Clone, Copy)]
struct Body {
    x: f32,
    y: f32,
    yaw: f32,
    vx: f32,
    vy: f32,
    omega: f32,
}

impl Body {
    fn of(state: &PhysicsState) -> Self {
        Self {
            x: state.x.raw(),
            y: state.y.raw(),
            yaw: state.yaw.get(),
            vx: state.vx.get(),
            vy: state.vy.get(),
            omega: state.omega.get(),
        }
    }

    fn store(self, state: &mut PhysicsState) {
        state.x = Position::from_raw(self.x);
        state.y = Position::from_raw(self.y);
        state.yaw = Fixed::of(self.yaw);
        state.vx = Fixed::of(self.vx);
        state.vy = Fixed::of(self.vy);
        state.omega = Fixed::of(self.omega);
    }
}

/// Braking limit of [`Drive::Stop`].
const STOP_ACCEL: Acceleration = Acceleration::bounded(8.0);

/// What the wheels are told until the next solver tick, in the simulator's floats.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Drive {
    /// Turn toward `steer` from the heading now (left positive) and run at `speed`.
    Vector {
        steer: Angle,
        speed: Speed,
        accel: Acceleration,
    },
    /// Run at `speed` while turning at `yaw_rate` (counter-clockwise positive).
    Twist {
        speed: Speed,
        yaw_rate: YawRate,
        accel: Acceleration,
    },
    /// Each wheel at its own speed.
    Wheels {
        left: Speed,
        right: Speed,
        accel: Acceleration,
    },
    /// Brake to a stop: the run is over.
    Stop,
}

impl Drive {
    /// The acceleration limit the command asks for.
    pub fn accel(&self) -> Acceleration {
        match *self {
            Self::Vector { accel, .. } | Self::Twist { accel, .. } | Self::Wheels { accel, .. } => {
                accel
            }
            Self::Stop => STOP_ACCEL,
        }
    }
}

/// Advance vehicle cornering & collision physics by `dt` (typically 0.001 s = 1 kHz).
///
/// The formulas run on the numbers of the SI units: `exact_units` counts the radian as a dimension of its own, so
/// a speed times a yaw rate is no acceleration without a named step, and its values have no trigonometry. The units
/// are checked where values come in and go out.
pub fn step_vehicle_physics(
    state: &mut PhysicsState,
    profile: &RobotProfile,
    cad: &CadModel,
    maze: &Maze,
    cmd: &Drive,
    dt: Time,
) {
    let dt = dt.get();
    let mut body = Body::of(state);
    let mass = profile.mass.get().max(0.015);
    let izz = cad.yaw_inertia_kgm2(mass);
    let wheel_track = profile.wheel_track(cad);
    let track = wheel_track.get();
    let speed_max = of_number(profile.wheel_speed_max.get().max(0.3));

    // 1. Decode high-level or wheel-level command into target (vx_cmd, omega_cmd)
    let cmd_accel_cap = if cmd.accel().get() > 0.05 {
        cmd.accel().get()
    } else {
        5.0
    };

    let (vx_cmd, omega_cmd) = command_targets(
        cmd,
        state.vx,
        speed_max,
        profile.wheelbase(cad),
        wheel_track,
    );
    let (vx_cmd, omega_cmd) = (vx_cmd.get(), omega_cmd.get());

    // 2. Compute normal load and static/kinetic friction limits
    let normal_force_n = (mass * GRAVITY.get() + profile.downforce.get().max(0.0)).max(0.05);
    let (mu_s, mu_k) = profile.effective_grip();
    let f_static_max = mu_s.get() * normal_force_n;
    let f_kinetic_max = mu_k.get() * normal_force_n;

    // 3. Longitudinal force demand (bounded by both commanded acceleration and motor force capability)
    let tau_v = 0.018f32; // Closed-loop velocity servo time constant (18 ms)
    let desired_dvx_dt = ((vx_cmd - body.vx) / tau_v).clamp(-cmd_accel_cap, cmd_accel_cap);
    let f_roll = profile.rolling_resistance.get() * normal_force_n * body.vx.signum();
    let fx_unclamped = mass * (desired_dvx_dt - body.vy * body.omega)
        + if body.vx.abs() > 0.01 { f_roll } else { 0.0 };
    // Braking can use both motor back-EMF and friction; forward drive is bounded by motor torque
    let motor_cap = profile.motor_force_max.get().max(0.25);
    let is_braking = fx_unclamped * body.vx < 0.0;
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
    let fy_req = mass * (body.vx * body.omega - body.vy / tau_lat);

    let tau_omega = 0.025f32;
    // The command's acceleration caps each wheel's rim acceleration: wheels at ±accel turn the body at 2 accel / track.
    let max_ang_accel = motor_yaw_accel_max(of_number(motor_cap), wheel_track, izz)
        .get()
        .min(2.0 * cmd_accel_cap / track);
    let alpha_req = ((omega_cmd - body.omega) / tau_omega).clamp(-max_ang_accel, max_ang_accel);
    let tz_req = izz * alpha_req;
    let f_yaw_equiv = tz_req.abs() / (0.5 * track);

    // 5. Combined Traction Circle (Longitudinal + Lateral + Differential Yaw Shear)
    let f_total_req = (fx_req * fx_req + fy_req * fy_req + 0.20 * f_yaw_equiv * f_yaw_equiv).sqrt();
    state.traction_utilization = Fixed::of(f_total_req / f_static_max.max(1e-5));

    // Static <-> Kinetic slip hysteresis
    if !state.is_slipping {
        if f_total_req > f_static_max || body.vy.abs() > 0.14 {
            state.is_slipping = true;
        }
    } else if f_total_req <= 0.90 * f_static_max && body.vy.abs() < 0.035 {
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
    let dvx_dt = (fx_actual / mass) + body.vy * body.omega;
    let dvy_dt = (fy_actual / mass) - body.vx * body.omega;
    let domega_dt = tz_actual / izz;

    body.vx += dvx_dt * dt;
    body.vy += dvy_dt * dt;
    body.omega += domega_dt * dt;

    // Subtle viscous scrub when nearly stopped to prevent float jitter
    if vx_cmd.abs() < 1e-3 && omega_cmd.abs() < 1e-3 && body.vx.hypot(body.vy) < 0.008 {
        body.vx *= 0.85;
        body.vy *= 0.85;
        body.omega *= 0.85;
    }

    // Perceived IMU accelerations (proper acceleration in body frame)
    let ay = fy_actual / mass;
    state.ax = Fixed::of(fx_actual / mass);
    state.ay = Fixed::of(ay);
    state.lateral_g = Fixed::of((body.vx * body.omega).abs().max(ay.abs()) / GRAVITY.get());
    state.slip_angle = Fixed::of(if body.vx.hypot(body.vy) > 0.05 {
        body.vy.atan2(body.vx.abs().max(0.02)).to_degrees()
    } else {
        0.0
    });

    // Transform body velocity (vx, vy) into world frame (+X East, +Y North)
    let (s, c) = body.yaw.sin_cos();
    let world_vx = body.vx * c - body.vy * s;
    let world_vy = body.vx * s + body.vy * c;

    body.x += world_vx * dt;
    body.y += world_vy * dt;
    body.yaw = normalize_angle(Fixed::of(body.yaw + body.omega * dt)).get();

    // Update wheel encoders (includes realistic wheelspin component if longitudinally slipping)
    let v_left = body.vx - 0.5 * track * body.omega;
    let v_right = body.vx + 0.5 * track * body.omega;
    state.encoder_left = Fixed::of(state.encoder_left.get() + v_left * dt);
    state.encoder_right = Fixed::of(state.encoder_right.get() + v_right * dt);

    // 7. Resolve 2D Convex-Hull CAD footprint collisions with maze walls & corner posts
    let hit_any = resolve_wall_collisions(&mut body, cad, maze);
    body.store(state);

    state.wall_contact = hit_any;
    if hit_any && !state.prev_in_contact {
        state.collision_count += 1;
    }
    state.prev_in_contact = hit_any;
}

/// The fastest the motors change the yaw rate of a body with yaw inertia `izz_kgm2`.
///
/// `motor_force` is the drive of both wheels, half at each. Pushing the wheels in opposite directions makes a
/// couple of `motor_force * track / 2`; the yaw acceleration is that torque over the inertia.
pub(crate) fn motor_yaw_accel_max(
    motor_force: Force,
    track: Length<Width>,
    izz_kgm2: f32,
) -> YawAccel {
    of_number(0.5 * motor_force.get() * track.get() / izz_kgm2.max(1e-6))
}

/// Target forward speed and yaw rate that `cmd` asks for.
fn command_targets(
    cmd: &Drive,
    vx: Speed<MaybeNan>,
    speed_max: Speed,
    wheelbase: Length<Distance>,
    track: Length<Width>,
) -> (Speed<MaybeNan>, YawRate<MaybeNan>) {
    let (vx, max_speed, wheelbase, track) =
        (vx.get(), speed_max.get(), wheelbase.get(), track.get());
    let (v_tgt, omega) = match *cmd {
        Drive::Vector { steer, speed, .. } => {
            let (steer, speed) = (steer.get(), speed.get());
            let v_tgt = speed.clamp(-max_speed, max_speed);
            // Bicycle/Ackermann curvature kappa = tan(delta) / wheelbase along current travel speed,
            // with gentle low-speed turn assist when large steering angles (>45 deg) are commanded from rest.
            let clamped_steer = steer.clamp(-1.15, 1.15);
            let min_turn_v = if steer.abs() > 0.78 { 0.18 } else { 0.03 };
            let ref_speed = vx.abs().max(min_turn_v);
            let sign = if v_tgt < -0.01 { -1.0 } else { 1.0 };
            let omega = (sign * ref_speed * clamped_steer.tan() / wheelbase).clamp(-22.0, 22.0);
            (v_tgt, omega)
        }
        Drive::Twist {
            speed, yaw_rate, ..
        } => {
            let v_tgt = speed.get().clamp(-max_speed, max_speed);
            let omega = yaw_rate.get().clamp(-28.0, 28.0);
            (v_tgt, omega)
        }
        Drive::Wheels { left, right, .. } => {
            let vl = left.get().clamp(-max_speed, max_speed);
            let vr = right.get().clamp(-max_speed, max_speed);
            let v_tgt = f32::midpoint(vl, vr);
            let omega = ((vr - vl) / track).clamp(-28.0, 28.0);
            (v_tgt, omega)
        }
        Drive::Stop => (0.0, 0.0),
    };
    (Fixed::of(v_tgt), Fixed::of(omega))
}

/// Push the hull out of the deepest wall overlap, up to 3 times, bouncing the velocity off
/// the wall; returns whether any wall was hit.
fn resolve_wall_collisions(body: &mut Body, cad: &CadModel, maze: &Maze) -> bool {
    let (col, row) = maze.world_to_cell(body.x, body.y);
    let obstacles = maze.local_obstacles(saturating_i32(col), saturating_i32(row), 1);

    let mut hit_any = false;
    for _iter in 0..3 {
        let world_hull = transform_hull(&cad.footprint_hull, body.x, body.y, body.yaw);
        let mut deepest_mtv: Option<[f32; 2]> = None;
        let mut deepest_depth = 0.0f32;

        for obs in &obstacles {
            if let Some((mtv, depth)) = convex_poly_vs_aabb_mtv(&world_hull, obs)
                && depth > deepest_depth
            {
                deepest_depth = depth;
                deepest_mtv = Some(mtv);
            }
        }

        if let Some(mtv) = deepest_mtv {
            hit_any = true;
            body.x += mtv[0];
            body.y += mtv[1];

            let n_len = mtv[0].hypot(mtv[1]);
            if n_len > 1e-7 {
                let nx = mtv[0] / n_len;
                let ny = mtv[1] / n_len;
                let (sy, cy) = body.yaw.sin_cos();
                let mut wvx = body.vx * cy - body.vy * sy;
                let mut wvy = body.vx * sy + body.vy * cy;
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
                    body.omega *= 0.65;

                    body.vx = wvx * cy + wvy * sy;
                    body.vy = -wvx * sy + wvy * cy;
                }
            }
        } else {
            break;
        }
    }
    hit_any
}

/// `yaw` within ±π.
fn normalize_angle(yaw: Angle<MaybeNan>) -> Angle<MaybeNan> {
    let mut rad = yaw.get();
    while rad > std::f32::consts::PI {
        rad -= std::f32::consts::TAU;
    }
    while rad < -std::f32::consts::PI {
        rad += std::f32::consts::TAU;
    }
    Fixed::of(rad)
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
