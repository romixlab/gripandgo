//! Deterministic Micromouse physics + sensor/algorithm simulation loop, trajectory
//! history recorder, and shared gradient color palette.

use crate::cad::CadModel;
use crate::contract::{self, ConvertError};
use crate::maze::Maze;
use crate::observe::{PhysicsStep, SessionObserver, SolverTick};
use crate::physics::{Drive, PhysicsState, RobotProfile, step_vehicle_physics};
use crate::quantity::{Acceleration, Angle, Position, Speed, Time, YawRate};
use crate::sensor::{SensorRay, sample_sensors};
use crate::solver::{SolverError, SolverLink};
use exact_units::Fixed;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TrailColorMode {
    /// Vivid chronological gradient from start of run (cyan) to latest position (magenta/gold).
    #[default]
    RunProgress,
    /// Cool blue (slow) -> emerald/yellow (fast) -> bright red-orange where tires slip!
    SpeedAndGrip,
}

/// Shared RGBA color helper `[r, g, b, a]` for the 2D trail in both GUI and CLI exports.
pub fn trail_gradient_rgba(
    progress: f32,
    speed_mps: f32,
    is_slipping: bool,
    mode: TrailColorMode,
) -> [u8; 4] {
    match mode {
        TrailColorMode::RunProgress => {
            // 5-stop vivid aurora gradient:
            // 0.00 Cyan (#22D3EE) -> 0.30 Emerald (#34D399) -> 0.60 Gold (#FBBF24)
            // -> 0.82 Coral (#FB7185) -> 1.00 Magenta (#E879F9)
            let stops: [(f32, [f32; 3]); 5] = [
                (0.00, [34.0, 211.0, 238.0]),
                (0.30, [52.0, 211.0, 153.0]),
                (0.60, [251.0, 191.0, 36.0]),
                (0.82, [251.0, 113.0, 133.0]),
                (1.00, [232.0, 121.0, 249.0]),
            ];
            let t = progress.clamp(0.0, 1.0);
            let mut rgb = stops[4].1;
            for &[(t0, c0), (t1, c1)] in stops.array_windows::<2>() {
                if t >= t0 && t <= t1 {
                    let u = ((t - t0) / (t1 - t0).max(1e-5)).clamp(0.0, 1.0);
                    rgb = [
                        c0[0] + (c1[0] - c0[0]) * u,
                        c0[1] + (c1[1] - c0[1]) * u,
                        c0[2] + (c1[2] - c0[2]) * u,
                    ];
                    break;
                }
            }
            [rgb[0] as u8, rgb[1] as u8, rgb[2] as u8, 235]
        }
        TrailColorMode::SpeedAndGrip => {
            if is_slipping {
                return [255, 68, 56, 250];
            }
            let u = (speed_mps / 1.8).clamp(0.0, 1.0);
            let (r, g, b) = if u < 0.5 {
                let k = u * 2.0;
                (
                    35.0 + (34.0 - 35.0) * k,
                    130.0 + (215.0 - 130.0) * k,
                    245.0 + (120.0 - 245.0) * k,
                )
            } else {
                let k = (u - 0.5) * 2.0;
                (
                    34.0 + (250.0 - 34.0) * k,
                    215.0 + (204.0 - 215.0) * k,
                    120.0 + (21.0 - 120.0) * k,
                )
            };
            [r as u8, g as u8, b as u8, 235]
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimSettings {
    pub physics_hz: f32,
    pub sensor_hz: f32,
    pub max_time_s: f32,
    pub trail_record_hz: f32,
}

impl SimSettings {
    /// The physics rate the session runs at: kept within 200 Hz to 5 kHz.
    pub fn physics_rate_hz(&self) -> f32 {
        self.physics_hz.clamp(200.0, 5000.0)
    }

    /// Physics steps from one solver tick to the next: the physics rate over the sensor rate, kept within 5 Hz to
    /// 1 kHz, rounded to the nearest whole step and at least 1.
    pub fn sensor_every_steps(&self) -> u32 {
        let steps = (self.physics_rate_hz() / self.sensor_hz.clamp(5.0, 1000.0)).round();
        // a NaN rate gives 0 here, refused as the NaN step period of `sensor_period_s`
        (steps as u32).max(1)
    }

    /// Time between two solver ticks: [`sensor_every_steps`](Self::sensor_every_steps) physics steps.
    pub fn sensor_period_s(&self) -> f32 {
        self.sensor_every_steps() as f32 / self.physics_rate_hz()
    }
}

impl Default for SimSettings {
    fn default() -> Self {
        Self {
            physics_hz: 1000.0,
            sensor_hz: 50.0,
            max_time_s: 120.0,
            trail_record_hz: 60.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrameSnapshot {
    pub time_s: f32,
    pub x_m: f32,
    pub y_m: f32,
    pub yaw_rad: f32,
    pub speed_mps: f32,
    pub vx_mps: f32,
    pub vy_mps: f32,
    pub omega_rps: f32,
    pub lateral_g: f32,
    pub traction_utilization: f32,
    pub slip_angle_deg: f32,
    pub is_slipping: bool,
    pub wall_contact: bool,
    pub collision_count: u32,
    pub rays: [SensorRay; 5],
    pub status_text: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunSummary {
    pub algorithm_name: String,
    pub robot_name: String,
    pub maze_name: String,
    pub mass_g: f32,
    pub mu_static: f32,
    pub mu_kinetic: f32,
    pub sensor_hz: f32,
    pub goal_reached: bool,
    pub first_goal_time_s: Option<f32>,
    pub solver_completed: bool,
    pub total_sim_time_s: f32,
    pub total_distance_m: f32,
    pub peak_speed_mps: f32,
    pub peak_lateral_g: f32,
    pub peak_slip_angle_deg: f32,
    pub slip_fraction: f32,
    pub collision_count: u32,
    pub sensor_ticks: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReplayRecording {
    pub summary: RunSummary,
    pub maze: Maze,
    pub robot: RobotProfile,
    pub cad: CadModel,
    pub frames: Vec<FrameSnapshot>,
}

/// What one physics step did, as [`SimulationSession::tally_step`] counts it.
struct Tally {
    /// Speed over the floor after the step, m/s.
    speed: f32,
    /// The cell the robot is in: column, row.
    cell: (u32, u32),
    /// The robot reached a goal's centre for the first time.
    goal_reached: bool,
}

/// `value` seconds as a NaN-free time; a NaN, which no time is, as the error the contract gives for it.
fn seconds(field: &'static str, value: f32) -> Result<Time, ConvertError> {
    // the field and the value say all the bound's error would
    Time::try_new(value).ok().ok_or(ConvertError {
        field,
        value: value.into(),
    })
}

/// Interactive & batch simulation session driving physics at `physics_hz` (1000 Hz)
/// and querying the C/C++/Rust maze solver at `sensor_hz` (e.g. 50 Hz).
pub struct SimulationSession {
    pub maze: Maze,
    pub robot: RobotProfile,
    pub cad: CadModel,
    pub settings: SimSettings,
    pub algorithm_name: String,

    solver: SolverLink,
    pub state: PhysicsState,
    /// The solver's last command, as the physics takes it.
    pub last_drive: Drive,
    /// The solver's last status line.
    pub last_status: String,
    pub last_rays: [SensorRay; 5],

    pub sim_time_s: f32,
    physics_step_count: u64,
    /// The physics step before which the solver ticks next.
    next_sensor_step: u64,
    next_trail_time_s: f32,
    pub sensor_ticks: u64,
    wall_contact_latch: bool,

    pub first_goal_time_s: Option<f32>,
    pub solver_completed: bool,
    pub total_distance_m: f32,
    pub peak_speed_mps: f32,
    pub peak_lateral_g: f32,
    pub peak_slip_angle_deg: f32,
    moving_steps: u64,
    slipping_steps: u64,

    pub frames: Vec<FrameSnapshot>,
}

impl SimulationSession {
    /// A session at the start of `maze`, with `solver` set up for the run.
    ///
    /// # Errors
    ///
    /// The run's setup doesn't fit the contract, or the solver refuses it.
    pub fn new(
        maze: Maze,
        robot: RobotProfile,
        cad: CadModel,
        settings: SimSettings,
        mut solver: SolverLink,
    ) -> Result<Self, SolverError> {
        let (sx, sy) = maze.cell_center_m(maze.start.0, maze.start.1);
        // Orient mouse toward an open exit from the start cell (prefer North, then East, etc.)
        let start_yaw =
            if !maze.has_wall(maze.start.0, maze.start.1, crate::maze::CardinalDir::North) {
                std::f32::consts::FRAC_PI_2
            } else if !maze.has_wall(maze.start.0, maze.start.1, crate::maze::CardinalDir::East) {
                0.0
            } else if !maze.has_wall(maze.start.0, maze.start.1, crate::maze::CardinalDir::South) {
                -std::f32::consts::FRAC_PI_2
            } else {
                std::f32::consts::PI
            };

        solver.init(contract::config(&maze, &robot, &cad, &settings)?)?;
        let algorithm_name = solver.name().to_owned();

        // a number: `config` above refused a cell size the contract can't carry, NaN among them
        let state = PhysicsState::new_at_pose(
            Position::bounded(sx),
            Position::bounded(sy),
            Angle::bounded(start_yaw),
        );
        let init_sensors = sample_sensors(0, Fixed::of(0.0), &state, &cad, &maze, false);

        let mut session = Self {
            maze,
            robot,
            cad,
            settings,
            algorithm_name,
            solver,
            state,
            last_drive: Drive::Twist {
                speed: Speed::bounded(0.0),
                yaw_rate: YawRate::bounded(0.0),
                accel: Acceleration::bounded(0.0),
            },
            last_status: "Ready".to_owned(),
            last_rays: init_sensors.rays,
            sim_time_s: 0.0,
            physics_step_count: 0,
            next_sensor_step: 0,
            next_trail_time_s: 0.0,
            sensor_ticks: 0,
            wall_contact_latch: false,
            first_goal_time_s: None,
            solver_completed: false,
            total_distance_m: 0.0,
            peak_speed_mps: 0.0,
            peak_lateral_g: 0.0,
            peak_slip_angle_deg: 0.0,
            moving_steps: 0,
            slipping_steps: 0,
            frames: Vec::with_capacity(4096),
        };
        session.record_snapshot();
        Ok(session)
    }

    /// The solver, to run it again in another session.
    pub fn into_solver(self) -> SolverLink {
        self.solver
    }

    /// Physics steps taken since the run's start.
    pub fn physics_steps(&self) -> u64 {
        self.physics_step_count
    }

    pub fn is_finished(&self) -> bool {
        self.solver_completed || self.sim_time_s >= self.settings.max_time_s
    }

    /// Sample the sensors, hand them to the solver and take its next command; tell `observer` of the tick, with the
    /// solver's phase after it.
    fn poll_solver(
        &mut self,
        observer: Option<&mut (dyn SessionObserver + '_)>,
    ) -> Result<(), SolverError> {
        let suite = sample_sensors(
            self.sensor_ticks,
            Fixed::of(self.sim_time_s),
            &self.state,
            &self.cad,
            &self.maze,
            self.wall_contact_latch,
        );
        self.wall_contact_latch = false;
        self.last_rays = suite.rays;
        let frame = contract::frame(&suite.reading)?;
        let reply = if let Some(observer) = observer {
            let (reply, phase) = self.solver.step_and_phase(frame)?;
            observer.solver_tick(&SolverTick {
                tick: self.sensor_ticks,
                step: self.physics_step_count,
                frame: &frame,
                reply: &reply,
                phase,
            });
            reply
        } else {
            self.solver.step(frame)?
        };
        self.last_drive = contract::drive(&reply.command).ok_or(SolverError::UnknownCommand)?;
        self.last_status = reply.status;
        self.sensor_ticks += 1;
        self.next_sensor_step += u64::from(self.settings.sensor_every_steps());

        if self.last_drive == Drive::Stop && self.state.speed().get() < 0.04 {
            self.solver_completed = true;
        }
        Ok(())
    }

    /// Advance simulation by `duration_s` simulated seconds.
    ///
    /// # Errors
    ///
    /// The solver failed; the session stays where it was at that tick.
    pub fn advance_by(&mut self, duration_s: f32) -> Result<(), SolverError> {
        self.advance(duration_s, None)
    }

    /// [`advance_by`](Self::advance_by), telling `observer` of every solver tick and physics step.
    ///
    /// # Errors
    ///
    /// As [`advance_by`](Self::advance_by).
    pub fn advance_observed(
        &mut self,
        duration_s: f32,
        observer: &mut dyn SessionObserver,
    ) -> Result<(), SolverError> {
        self.advance(duration_s, Some(observer))
    }

    fn advance(
        &mut self,
        duration_s: f32,
        mut observer: Option<&mut (dyn SessionObserver + '_)>,
    ) -> Result<(), SolverError> {
        if self.is_finished() || duration_s <= 0.0 {
            return Ok(());
        }
        let dt_phys = 1.0 / self.settings.physics_rate_hz();
        let dt = seconds("physics step", dt_phys)?;
        let trail_period = 1.0 / self.settings.trail_record_hz.clamp(10.0, 240.0);

        let steps = ((duration_s / dt_phys).round() as usize).max(1);
        for _ in 0..steps {
            if self.is_finished() {
                break;
            }

            // the solver ticks every `sensor_every_steps` physics steps, counted exactly
            if self.physics_step_count >= self.next_sensor_step {
                self.poll_solver(observer.as_deref_mut())?;
            }
            self.step_physics(dt, dt_phys, observer.as_deref_mut());

            if self.sim_time_s + 1e-6 >= self.next_trail_time_s || self.solver_completed {
                // Keep rays fresh at trail frame rate for crisp playback scrubbing
                let preview = sample_sensors(
                    self.sensor_ticks,
                    Fixed::of(self.sim_time_s),
                    &self.state,
                    &self.cad,
                    &self.maze,
                    self.state.wall_contact,
                );
                self.last_rays = preview.rays;
                self.record_snapshot();
                self.next_trail_time_s += trail_period;
            }
        }
        Ok(())
    }

    /// One physics step of `dt` (`dt_phys` seconds) under the last command, told to `observer`.
    fn step_physics(
        &mut self,
        dt: Time,
        dt_phys: f32,
        observer: Option<&mut (dyn SessionObserver + '_)>,
    ) {
        let prev_x = self.state.x.raw();
        let prev_y = self.state.y.raw();
        step_vehicle_physics(
            &mut self.state,
            &self.robot,
            &self.cad,
            &self.maze,
            &self.last_drive,
            dt,
        );
        self.physics_step_count += 1;
        self.sim_time_s = (self.physics_step_count as f32) * dt_phys;

        let tally = self.tally_step(prev_x, prev_y);
        if self.last_drive == Drive::Stop && tally.speed < 0.025 {
            self.solver_completed = true;
        }
        if let Some(observer) = observer {
            observer.physics_step(&PhysicsStep {
                step: self.physics_step_count,
                state: &self.state,
                cell: tally.cell,
                goal_reached: tally.goal_reached,
            });
        }
    }

    /// Adds the physics step just taken, from `prev_x`, `prev_y`, to the run's statistics.
    fn tally_step(&mut self, prev_x: f32, prev_y: f32) -> Tally {
        let (x, y) = (self.state.x.raw(), self.state.y.raw());
        let ds = (x - prev_x).hypot(y - prev_y);
        self.total_distance_m += ds;

        let spd = self.state.speed().get();
        if spd > self.peak_speed_mps {
            self.peak_speed_mps = spd;
        }
        let lateral_g = self.state.lateral_g.get();
        if lateral_g > self.peak_lateral_g {
            self.peak_lateral_g = lateral_g;
        }
        let slip_angle = self.state.slip_angle.get().abs();
        if slip_angle > self.peak_slip_angle_deg {
            self.peak_slip_angle_deg = slip_angle;
        }
        if spd > 0.05 {
            self.moving_steps += 1;
            if self.state.is_slipping {
                self.slipping_steps += 1;
            }
        }
        if self.state.wall_contact {
            self.wall_contact_latch = true;
        }

        let (col, row) = self.maze.world_to_cell(x, y);
        let mut goal_reached = false;
        if self.first_goal_time_s.is_none() && self.maze.is_goal(col, row) {
            let (gcx, gcy) = self.maze.cell_center_m(col, row);
            let dist_center = (x - gcx).hypot(y - gcy);
            if dist_center < self.maze.cell_size_m * 0.42 {
                self.first_goal_time_s = Some(self.sim_time_s);
                goal_reached = true;
            }
        }
        Tally {
            speed: spd,
            cell: (col, row),
            goal_reached,
        }
    }

    /// Advance exactly one sensor/controller cycle (e.g. 20 ms at 50 Hz).
    ///
    /// # Errors
    ///
    /// As [`advance_by`](Self::advance_by).
    pub fn step_one_sensor_tick(&mut self) -> Result<(), SolverError> {
        self.advance_by(self.settings.sensor_period_s())
    }

    /// Run until solver signals completion, or first goal arrival if `stop_on_first_goal` is set,
    /// or `max_time_s` elapses.
    ///
    /// # Errors
    ///
    /// As [`advance_by`](Self::advance_by).
    pub fn run_to_completion(
        &mut self,
        stop_on_first_goal: bool,
    ) -> Result<RunSummary, SolverError> {
        self.run(stop_on_first_goal, None)
    }

    /// [`run_to_completion`](Self::run_to_completion), telling `observer` of every solver tick and physics step.
    ///
    /// # Errors
    ///
    /// As [`advance_by`](Self::advance_by).
    pub fn run_observed(
        &mut self,
        stop_on_first_goal: bool,
        observer: &mut dyn SessionObserver,
    ) -> Result<RunSummary, SolverError> {
        self.run(stop_on_first_goal, Some(observer))
    }

    fn run(
        &mut self,
        stop_on_first_goal: bool,
        mut observer: Option<&mut (dyn SessionObserver + '_)>,
    ) -> Result<RunSummary, SolverError> {
        let chunk = 0.05f32;
        while !self.is_finished() {
            self.advance(chunk, observer.as_deref_mut())?;
            if stop_on_first_goal && self.first_goal_time_s.is_some() {
                break;
            }
        }
        Ok(self.summary())
    }

    fn record_snapshot(&mut self) {
        self.frames.push(FrameSnapshot {
            time_s: self.sim_time_s,
            x_m: self.state.x.raw(),
            y_m: self.state.y.raw(),
            yaw_rad: self.state.yaw.get(),
            speed_mps: self.state.speed().get(),
            vx_mps: self.state.vx.get(),
            vy_mps: self.state.vy.get(),
            omega_rps: self.state.omega.get(),
            lateral_g: self.state.lateral_g.get(),
            traction_utilization: self.state.traction_utilization.get(),
            slip_angle_deg: self.state.slip_angle.get(),
            is_slipping: self.state.is_slipping,
            wall_contact: self.state.wall_contact,
            collision_count: self.state.collision_count,
            rays: self.last_rays,
            status_text: self.last_status.clone(),
        });
    }

    pub fn summary(&self) -> RunSummary {
        let slip_fraction = if self.moving_steps > 0 {
            (self.slipping_steps as f32) / (self.moving_steps as f32)
        } else {
            0.0
        };
        RunSummary {
            algorithm_name: self.algorithm_name.clone(),
            robot_name: self.robot.name.clone(),
            maze_name: self.maze.name.clone(),
            mass_g: self.robot.mass.get() * 1000.0,
            mu_static: self.robot.mu_static.get(),
            mu_kinetic: self.robot.mu_kinetic.get(),
            sensor_hz: self.settings.sensor_hz,
            goal_reached: self.first_goal_time_s.is_some(),
            first_goal_time_s: self.first_goal_time_s,
            solver_completed: self.solver_completed,
            total_sim_time_s: self.sim_time_s,
            total_distance_m: self.total_distance_m,
            peak_speed_mps: self.peak_speed_mps,
            peak_lateral_g: self.peak_lateral_g,
            peak_slip_angle_deg: self.peak_slip_angle_deg,
            slip_fraction,
            collision_count: self.state.collision_count,
            sensor_ticks: self.sensor_ticks,
        }
    }

    pub fn to_replay(&self) -> ReplayRecording {
        ReplayRecording {
            summary: self.summary(),
            maze: self.maze.clone(),
            robot: self.robot.clone(),
            cad: self.cad.clone(),
            frames: self.frames.clone(),
        }
    }
}
