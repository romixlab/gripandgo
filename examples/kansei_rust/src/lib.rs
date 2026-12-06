//! A micromouse solver whose fast run drifts through the corners: kansei drift, for the show.
//!
//! The solver is the reference solver (`examples/reference_rust`) with a fast run of its own: it searches the maze,
//! drives back to the start and plans the fast run's line the same way, through the reference solver's library. Its
//! [`Kansei`] then drives that line sideways through the corners.
//!
//! A robot with two driven wheels has no steering: it turns its body with the difference of its wheels' speeds, and
//! while its tyres grip, its path follows its body. A drifted corner breaks that grip on purpose. Where the corner
//! starts, the robot flicks: it turns its body as fast as its motors allow, and the tyres slide. From then on they push
//! with their kinetic grip, and the robot holds its body turned into the turn, the drift, while the slide carries it
//! round. Over the corner's last part it turns the body back along the line, and the tyres grip again.
//!
//! `corner.rs` redraws each corner of the planned line as an arc a slide can hold, with the drift along it, where the
//! body so turned clears the walls. `stage.rs` decides at each tick whether the robot grips, flicks, holds the drift
//! or catches the line. The solver knows the robot only from the contract: its size, mass, yaw inertia and downforce,
//! its tyres' friction and its motors.

mod corner;
mod stage;

use corner::Drift;
use micromouse_sdk::mm_api::{Command, SolverFault};
use rust_reference_solver::units::{mps, speed, yaw_rate};
use rust_reference_solver::{Clearance, FastRun, Geometry, LineTick, Plan, SAMPLE_M, Solver, wrap};
use stage::{Corner, Drifting, FLICK_AHEAD_SHARE, FLICK_RATE, Stage};

/// The body turns this late after the robot asks, in seconds, while the tyres slide: the robot asks for the drift
/// planned this far ahead.
const BODY_LAG_S: f32 = 0.04;

/// While it catches the line, the robot slows toward the line's speed by at most this much a tick, in m/s: braking
/// hard in a slide spins it.
const CATCH_SPEED_DOWN_MPS: f32 = 0.1;

/// The driver looks this many ticks ahead for the drift.
const PREDICT_TICKS: f32 = 2.0;

/// The yaw rate that turns the body `off_rad` farther left of the line, the line turning at `line_rate`, at `gain`
/// rad/s per radian off.
fn hold(gain: f32, off_rad: f32, line_rate: f32) -> f32 {
    gain.mul_add(off_rad, line_rate)
        .clamp(-FLICK_RATE, FLICK_RATE)
}

/// The solver's name, as it reports it.
pub const NAME: &str = "Rust Kansei Solver (drift)";

/// The kansei solver before its first run.
pub fn solver() -> Solver<Kansei> {
    Solver::with(Kansei::default())
}

/// The kansei solver's fast run: the reference solver's line, driven sideways through the corners.
#[derive(Debug, Clone, Default)]
pub struct Kansei {
    /// How the robot drifts, from what the contract says of it; `None` grips through every corner.
    drift: Option<Drift>,
    /// How far the body turns from the line at each of its samples, left positive, in radians.
    body: Vec<f32>,
    /// How far the run got with its drifts.
    drifting: Drifting,
    /// How far the body turned left of the line at the last tick, in radians.
    body_left_rad: Option<f32>,
}

impl FastRun for Kansei {
    fn name(&self) -> &'static str {
        NAME
    }

    fn prepare(&mut self, plan: &mut Plan, geometry: &Geometry, clearance: &Clearance<'_>) {
        self.drift = Drift::of(geometry);
        self.drifting = Drifting::On;
        self.body_left_rad = None;
        self.body = match &self.drift {
            Some(drift) => drift.plan(&mut plan.line, clearance),
            None => vec![0.0; plan.line.len()],
        };
    }

    fn drive(&mut self, tick: &LineTick<'_>) -> Result<Option<Command>, SolverFault> {
        let Some(drift) = &self.drift else {
            return Ok(None);
        };
        let body = |i: usize| self.body.get(i).copied().unwrap_or(0.0);
        let speed_mps = mps(tick.motion.forward);
        // how far the body turns left of where the robot moves
        let drift_rad = -tick.motion.lateral_mps.atan2(speed_mps.abs().max(0.05));
        // the body's turn from the line a little ahead, where the robot's turn takes effect: the body turns late in a
        // slide
        let body_left_rad = -tick.facing_away_rad;
        let body_rate = self
            .body_left_rad
            .map_or(0.0, |last| (body_left_rad - last) / tick.tick_s);
        let body_ahead_rad = self.body_left_rad.map_or(body_left_rad, |last| {
            PREDICT_TICKS.mul_add(body_left_rad - last, body_left_rad)
        });
        self.body_left_rad = Some(body_left_rad);
        // the line's own turn a little ahead: on an arc, the turn the slide gives
        let line_rate = speed_mps * tick.curvature;
        let ahead = tick.nearest + (FLICK_AHEAD_SHARE * tick.preview as f32) as usize;
        let corner = Corner {
            here_rad: body(tick.nearest),
            target_rad: body(tick.nearest + (speed_mps.abs() * BODY_LAG_S / SAMPLE_M) as usize),
            ahead_rad: body(ahead),
            arc_mps: tick.line.get(ahead).map_or(0.0, |s| s.speed_mps_max),
            body_left_rad,
            body_rate,
            course_left_rad: wrap(body_left_rad - drift_rad),
            off_left_m: tick.off_left_m,
        };
        let (speed_mps, rate) = match stage::stage(
            &corner,
            (tick.motion, speed_mps),
            drift,
            tick.tick_s,
            &mut self.drifting,
        ) {
            Stage::Grip => return Ok(None),
            Stage::Flick { rate } => (speed_mps, rate),
            Stage::Rise { rate } => (speed_mps, line_rate + rate),
            Stage::Hold {
                drift_rad: target_rad,
                speed_mps,
            } => (
                speed_mps,
                hold(drift.gain, target_rad - body_ahead_rad, line_rate),
            ),
            Stage::Catch => (
                tick.speed_target_mps
                    .clamp(speed_mps - CATCH_SPEED_DOWN_MPS, speed_mps),
                hold(drift.gain, -body_ahead_rad, line_rate),
            ),
        };
        Ok(Some(Command::Twist {
            speed: speed(speed_mps)?,
            yaw_rate: yaw_rate(rate)?,
            accel: drift.accel,
        }))
    }
}
