//! Driving a route: a line through its cells, straight on and round each corner, as fast as the corners and the
//! stops allow.
//!
//! The route is a list of cells. Each cell adds its piece of line: straight through it, a quarter turn where the
//! route turns, or up to its centre where the robot stops, at the route's end or where the route turns back. A
//! quarter turn is a clothoid: its curvature rises evenly to a peak and falls back, so the robot's yaw rate changes
//! no faster than its motors can change it. The line is sampled every few millimetres, each sample with its heading,
//! its curvature and the fastest the robot may pass it. The fast run's route comes with its whole line planned
//! (`plan.rs`), diagonals and wide turns included.
//!
//! Each tick, the robot finds the sample nearest to it; on a planned line, only a little ahead of the last one. It turns at the rate the line's curvature asks for a little
//! ahead, which makes up for the time it takes to react, and corrects for how far it is off the line and how far its
//! heading is off. Its speed is the sample's limit, lowered so that it can brake in time for every slower sample
//! ahead. Where the robot stands still and faces away from the line, it turns on the spot first.

use crate::geometry::{Geometry, Pose, wrap};
use crate::maze::Dir;
use crate::plan::NEAREST_WINDOW_M;
use crate::units::{acceleration, mps, mps2, seconds, speed, yaw_rate};
use micromouse_sdk::mm_api::{Acceleration, Cell, Command, Period, SolverFault, Speed};
use std::collections::VecDeque;
use std::f32::consts::{PI, TAU};

/// How fast and how hard the robot drives.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Driving {
    /// The top speed, on a straight.
    pub(crate) cruise: Speed,
    /// The fastest through a corner, lowered where the robot's grip or its yaw acceleration allows less.
    pub(crate) corner: Speed,
    /// The hardest the robot speeds up or slows down.
    pub(crate) accel: Acceleration,
}

impl Driving {
    /// This driving with its acceleration lowered to [`GRIP_SHARE_AHEAD`] of what the tyres' grip gives.
    pub(crate) fn within_grip(self, geometry: &Geometry) -> Self {
        let grip_mps2 = GRIP_SHARE_AHEAD * geometry.grip_mps2;
        if mps2(self.accel) <= grip_mps2 {
            return self;
        }
        Self {
            accel: acceleration(grip_mps2)
                .expect("a grip below the acceleration of a contract value fits the contract"),
            ..self
        }
    }
}

/// Driving while searching. The robot decides where to go from a cell once it has seen the cell's side walls, which
/// it does a little before a corner there starts; the corners are slow, so that they start late and short.
pub(crate) const SEARCH: Driving = Driving {
    cruise: Speed::bounded(550_000),
    corner: Speed::bounded(400_000),
    accel: Acceleration::bounded(3_000),
};

/// Driving the fast run on a route known to be open: fast on the straights, and corners as fast as the robot's grip
/// and yaw acceleration allow in a cell.
pub(crate) const FAST: Driving = Driving {
    cruise: Speed::bounded(3_000_000),
    corner: Speed::bounded(3_000_000),
    accel: Acceleration::bounded(5_000),
};

/// A corner plans with this share of the yaw acceleration the wheels give: the lower of the command's bound,
/// `2 * accel / track` as each wheel's rim accelerates at most `accel`, and the motors'. The rest steers the robot
/// back onto its line.
const TURN_ACCEL_SHARE: f32 = 0.7;
/// A corner plans with this share of the tyres' static grip sideways; the rest is a margin for corrections.
const GRIP_SHARE: f32 = 0.6;
/// The robot speeds up and brakes with at most this share of the tyres' static grip.
const GRIP_SHARE_AHEAD: f32 = 0.8;
/// A corner starts this share of its length before the point where its two straights meet, and ends as far past it.
/// The share comes from integrating the clothoid once.
const TURN_REACH_SHARE: f32 = 0.595;
/// The spacing of the line's samples, in metres.
pub const SAMPLE_M: f32 = 0.005;
/// The robot counts as standing still below this speed, in m/s.
const STILL_MPS: f32 = 0.05;
/// The slowest the robot creeps toward a stop it has not reached yet, in m/s.
const CREEP_MPS: f32 = 0.06;
/// The robot plans to brake a little more gently than it may, this share of its acceleration, to make up for the
/// tick it takes to react.
pub(crate) const BRAKING_SHARE: f32 = 0.8;
/// How far ahead the robot takes the line's curvature, in seconds of driving: the time it takes to answer a turn.
const PREVIEW_S: f32 = 0.04;
/// Heading correction: yaw rate per radian off the line's heading, in 1/s.
const HEADING_GAIN: f32 = 12.0;
/// Line correction: the square of the rate, in 1/s, at which an offset from the line dies away; the yaw rate per
/// metre off is this over the speed.
const OFFSET_GAIN: f32 = 36.0;
/// A robot standing still turns on the spot when it faces more than this away from the line, 35 degrees...
const PIVOT_START_RAD: f32 = 0.6;
/// ...until it faces less than this away, 2 degrees.
const PIVOT_DONE_RAD: f32 = 0.035;
/// Turning on the spot: yaw rate per radian left to turn, and the fastest turn, in rad/s.
const PIVOT_GAIN: f32 = 8.0;
pub(crate) const PIVOT_RATE_MAX: f32 = 7.0;
/// The fastest the robot turns while driving, in rad/s.
pub const YAW_RATE_MAX: f32 = 16.0;

/// The robot still takes a corner when it comes this much faster than its line allows there, in m/s: about what it
/// overshoots the line's speed by while it brakes for a corner.
const TURN_SPEED_MARGIN_MPS: f32 = 0.05;

/// How the robot drives up to the stop at the route's end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Arrival {
    /// At corner speed from where a corner in the last cell would start: the robot may still turn there.
    MayTurn,
    /// At cruise speed, braking only to stop at the last cell's centre: the robot will not turn in the cell while it
    /// moves. It drives straight on once the route goes on, or stops at the centre first.
    NoTurn,
}

/// What the robot does at a tick, for its status line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Doing {
    /// Standing at the route's end.
    Holding,
    /// Turning on the spot.
    Turning,
    /// Driving along the route.
    Driving,
}

/// The cells the robot drives through, each a neighbour of the one before.
#[derive(Debug, Clone)]
pub(crate) struct Route {
    /// From the cell the robot is in to the route's end; never empty.
    cells: VecDeque<Cell>,
    /// The direction the robot entered the first cell in, `None` once it stands at its centre.
    entered: Option<Dir>,
    /// The robot is turning on the spot to face the line.
    pivoting: bool,
    /// The robot stands at the route's end.
    finished: bool,
    /// The direction the robot faces while it stands at the route's end; square to the maze when `None`.
    facing: Option<Dir>,
    /// How the robot drives up to the stop at the route's end.
    arrival: Arrival,
    /// The line planned whole, for the fast run; `None` while the line is made from the cells as they come.
    planned: Option<Planned>,
}

/// A line planned whole, and how far along it the robot is.
#[derive(Debug, Clone)]
struct Planned {
    line: Vec<Sample>,
    /// The sample nearest to the robot at the last tick.
    at: usize,
}

impl Planned {
    /// The sample nearest to the robot, at most [`NEAREST_WINDOW_M`] ahead of the one at the last tick: the robot
    /// never mistakes a later stretch of the line passing near for the one it is on.
    fn nearest(&mut self, pose: &Pose) -> usize {
        let window = (NEAREST_WINDOW_M / SAMPLE_M) as usize;
        let ahead = self.line.get(self.at..).unwrap_or_default();
        let ahead = ahead.get(..window).unwrap_or(ahead);
        self.at += nearest(ahead, pose);
        self.at
    }
}

/// How the robot moves, from its odometry.
#[derive(Debug, Clone, Copy)]
pub struct Motion {
    /// Along the chassis, forward positive.
    pub forward: Speed,
    /// Across the chassis, left positive, in m/s.
    pub lateral_mps: f32,
    /// The tyres slide.
    pub slipping: bool,
}

/// A point on the line the robot follows, one every [`SAMPLE_M`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// East of the maze's south-west corner, in metres.
    pub x_m: f32,
    /// North of the maze's south-west corner, in metres.
    pub y_m: f32,
    /// The line's heading: 0 east, counter-clockwise positive, in radians.
    pub heading_rad: f32,
    /// Left positive, in 1/m.
    pub curvature: f32,
    /// The fastest the robot may pass here.
    pub speed_mps_max: f32,
}

/// A tick of the fast run as the driver sees it, with how it would follow the line: what [`crate::FastRun::drive`]
/// decides on.
#[derive(Debug, Clone, Copy)]
pub struct LineTick<'a> {
    /// The fast run's line.
    pub line: &'a [Sample],
    /// The index of the sample nearest to the robot.
    pub nearest: usize,
    /// How many samples ahead of `nearest` the robot's turn takes effect.
    pub preview: usize,
    /// How the robot moves.
    pub motion: &'a Motion,
    /// The speed the robot would drive at, braking in time for every slower sample ahead, in m/s.
    pub speed_target_mps: f32,
    /// The yaw rate that follows the line, left positive and before the bound on the fastest turn, in rad/s.
    pub rate: f32,
    /// The line's curvature `preview` samples ahead, left positive, in 1/m.
    pub curvature: f32,
    /// How far the line's heading at `nearest` turns left of the body's, in radians.
    pub facing_away_rad: f32,
    /// How far the robot is left of the line at `nearest`, in metres.
    pub off_left_m: f32,
    /// How long a tick lasts, in seconds.
    pub tick_s: f32,
}

impl Route {
    /// A route that starts and ends at `cell`: the robot stands at its centre.
    pub(crate) fn at(cell: Cell) -> Self {
        Self::through(vec![cell]).expect("a route of one cell is not empty")
    }

    /// The route through `cells` from the centre of the first, or `None` when it has none.
    pub(crate) fn through(cells: Vec<Cell>) -> Option<Self> {
        (!cells.is_empty()).then(|| Self {
            cells: cells.into(),
            entered: None,
            pivoting: false,
            finished: false,
            facing: None,
            arrival: Arrival::MayTurn,
            planned: None,
        })
    }

    /// The route along `line`, planned whole, from its first sample; `None` when it has no sample.
    pub(crate) fn planned(geometry: &Geometry, line: Vec<Sample>) -> Option<Self> {
        let mut cells: Vec<Cell> = Vec::new();
        for cell in line.iter().filter_map(|s| geometry.cell_at(s.x_m, s.y_m)) {
            if cells.last() != Some(&cell) {
                cells.push(cell);
            }
        }
        let mut route = Self::through(cells)?;
        route.planned = Some(Planned { line, at: 0 });
        Some(route)
    }

    /// The route's last cell.
    pub(crate) fn last(&self) -> Cell {
        *self.cells.back().expect("a route is never empty")
    }

    /// The cell the robot drives to now: the next one on the route, or the last when it is in it.
    pub(crate) fn next(&self) -> Cell {
        self.cells.get(1).copied().unwrap_or_else(|| self.last())
    }

    /// The cells ahead of the one the robot is in.
    pub(crate) fn cells_ahead(&self) -> usize {
        self.cells.len() - 1
    }

    /// The direction the route enters its last cell in, if it is known: `None` when the robot stands at the end.
    pub(crate) fn end_heading(&self) -> Option<Dir> {
        let mut back = self.cells.iter().rev();
        match (back.next(), back.next()) {
            (Some(&last), Some(&before)) => Dir::between(before, last),
            _ => self.entered,
        }
    }

    /// Adds `cell` at the end of the route.
    ///
    /// # Panics
    ///
    /// When `cell` is no neighbour of the route's last cell: a route is driven cell by cell.
    pub(crate) fn push(&mut self, cell: Cell) {
        assert!(
            Dir::between(self.last(), cell).is_some(),
            "a route goes from a cell to its neighbour"
        );
        self.cells.push_back(cell);
        self.finished = false;
        self.facing = None;
    }

    /// Has the robot face `dir` while it stands at the route's end, to look that way.
    pub(crate) fn face(&mut self, dir: Dir) {
        self.facing = Some(dir);
    }

    /// Has the robot drive up to the stop at the route's end as `arrival` says.
    pub(crate) fn arrive(&mut self, arrival: Arrival) {
        self.arrival = arrival;
    }

    /// Whether the robot, at `pose` and `speed_mps` ahead, can still drive on from the route's last cell to `cell`:
    /// it is slow enough for the corner there, if there is one, within [`TURN_SPEED_MARGIN_MPS`].
    pub(crate) fn can_drive_on_to(
        &self,
        cell: Cell,
        geometry: &Geometry,
        pose: &Pose,
        speed_mps: f32,
        driving: &Driving,
    ) -> bool {
        let mut route = self.clone();
        route.push(cell);
        route.arrival = Arrival::MayTurn;
        let line = route.line(geometry, driving);
        let profile = braking_profile(&line, driving);
        profile
            .get(nearest(&line, pose))
            .is_some_and(|&limit| speed_mps <= limit + TURN_SPEED_MARGIN_MPS)
    }

    /// Whether the robot has driven the whole route and stands at its end.
    pub(crate) fn is_finished(&self) -> bool {
        self.finished
    }

    /// The command that drives the robot along the route for one tick of `tick_period`, from `pose` moving as
    /// `motion` says. On a line planned whole, `fast_run` may answer the tick with a command of its own.
    ///
    /// # Errors
    ///
    /// [`SolverFault::BadAnswer`] when a speed or yaw rate does not fit the contract, which a broken pose can cause.
    pub(crate) fn drive(
        &mut self,
        geometry: &Geometry,
        (pose, motion): (&Pose, &Motion),
        driving: &Driving,
        tick_period: Period,
        mut fast_run: impl FnMut(&LineTick<'_>) -> Result<Option<Command>, SolverFault>,
    ) -> Result<(Command, Doing), SolverFault> {
        let speed_mps = mps(motion.forward);
        self.advance(geometry, pose);
        let (mut line, mut nearest) = if let Some(planned) = self.planned.as_mut() {
            let at = planned.nearest(pose);
            (planned.line.clone(), at)
        } else {
            let line = self.line(geometry, driving);
            let at = nearest(&line, pose);
            (line, at)
        };
        if nearest + 1 >= line.len() && speed_mps.abs() < STILL_MPS {
            if self.planned.is_some() {
                self.finished = true;
            } else {
                // stopped at the end of the line: the robot sets out from this cell's centre now
                self.entered = None;
                self.finished = self.cells.len() == 1;
                line = self.line(geometry, driving);
                nearest = 0;
            }
        }
        if self.finished {
            // square up to the maze, or face where the solver wants to look
            let facing = self.facing.unwrap_or_else(|| pose.nearest_dir().0);
            let facing_away = wrap(facing.heading_rad() - pose.yaw_rad);
            if facing_away.abs() < PIVOT_DONE_RAD {
                return Ok((twist(0.0, 0.0, driving)?, Doing::Holding));
            }
            return Ok((pivot(facing_away, driving)?, Doing::Turning));
        }
        let Some(&here) = line.get(nearest) else {
            return Ok((twist(0.0, 0.0, driving)?, Doing::Holding));
        };

        let facing_away = wrap(here.heading_rad - pose.yaw_rad);
        if !self.pivoting {
            self.pivoting = speed_mps.abs() < STILL_MPS && facing_away.abs() > PIVOT_START_RAD;
        } else if facing_away.abs() < PIVOT_DONE_RAD {
            self.pivoting = false;
        }
        if self.pivoting {
            return Ok((pivot(facing_away, driving)?, Doing::Turning));
        }

        // the speed: the limit a tick's drive ahead, where the command takes effect
        let reaction = (speed_mps.abs() * seconds(tick_period) / SAMPLE_M) as usize;
        let profile = braking_profile(&line, driving);
        let limit = profile
            .get(nearest + reaction)
            .or_else(|| profile.last())
            .copied()
            .unwrap_or(0.0);
        let to_stop_m = (line.len() - 1 - nearest) as f32 * SAMPLE_M;
        let speed_target = if limit < CREEP_MPS && to_stop_m > SAMPLE_M {
            CREEP_MPS
        } else {
            limit
        };

        // the yaw rate: the line's own turn a little ahead, and corrections back onto the line
        let preview = (speed_mps.abs() * PREVIEW_S / SAMPLE_M) as usize;
        let curvature = line.get(nearest + preview).map_or(0.0, |s| s.curvature);
        let off_left_m = offset_left(pose, &here);
        let offset_gain = OFFSET_GAIN / speed_mps.abs().max(0.2);
        let rate =
            speed_target.mul_add(curvature, HEADING_GAIN * facing_away) - offset_gain * off_left_m;
        if self.planned.is_some() {
            let tick = LineTick {
                line: &line,
                nearest,
                preview,
                motion,
                speed_target_mps: speed_target,
                rate,
                curvature,
                facing_away_rad: facing_away,
                off_left_m,
                tick_s: seconds(tick_period),
            };
            if let Some(command) = fast_run(&tick)? {
                return Ok((command, Doing::Driving));
            }
        }
        let rate = rate.clamp(-YAW_RATE_MAX, YAW_RATE_MAX);
        Ok((twist(speed_target, rate, driving)?, Doing::Driving))
    }

    /// Drops the first cell once the robot has driven into the next.
    fn advance(&mut self, geometry: &Geometry, pose: &Pose) {
        let Some(cell) = geometry.cell_at(pose.x_m, pose.y_m) else {
            return;
        };
        if let (Some(&from), Some(&to)) = (self.cells.front(), self.cells.get(1))
            && to == cell
        {
            self.cells.pop_front();
            self.entered = Dir::between(from, to);
        }
    }

    /// The line from the robot's cell up to where it stops next: the route's end, or the cell where it turns back.
    fn line(&self, geometry: &Geometry, driving: &Driving) -> Vec<Sample> {
        let mut line = Vec::new();
        for (i, &cell) in self.cells.iter().enumerate() {
            let into = match i.checked_sub(1).and_then(|before| self.cells.get(before)) {
                Some(&before) => Dir::between(before, cell),
                None => self.entered,
            };
            let out_of = self
                .cells
                .get(i + 1)
                .and_then(|&after| Dir::between(cell, after));
            // a stop to turn back on the way is no stop at the route's end
            let arrival = if i + 1 == self.cells.len() {
                self.arrival
            } else {
                Arrival::MayTurn
            };
            let piece = piece(&mut line, geometry, driving, (cell, arrival), into, out_of);
            if piece == Piece::Stops {
                break;
            }
        }
        line
    }
}

/// Whether the robot drives on after a cell's piece of line or stops at its centre.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Piece {
    DrivesOn,
    Stops,
}

/// Adds the piece of line through `cell` to `line`, entered in direction `into` (from its centre when `None`) and
/// left in direction `out_of` (to stop at its centre when `None`, driving up to the stop as `arrival` says).
fn piece(
    line: &mut Vec<Sample>,
    geometry: &Geometry,
    driving: &Driving,
    (cell, arrival): (Cell, Arrival),
    into: Option<Dir>,
    out_of: Option<Dir>,
) -> Piece {
    let centre = geometry.centre(cell);
    let half_m = 0.5 * geometry.cell_m;
    let cruise_mps = mps(driving.cruise);
    match (into, out_of) {
        // from the centre on, as at the start or after turning on the spot
        (None, Some(out_of)) => {
            straight(line, centre, out_of, (0.0, half_m), cruise_mps);
            Piece::DrivesOn
        }
        (Some(into), Some(out_of)) if out_of == into => {
            straight(line, centre, into, (-half_m, half_m), cruise_mps);
            Piece::DrivesOn
        }
        (Some(into), Some(out_of)) if out_of != into.back() => {
            let (length_m, corner_mps) = corner(driving, geometry, half_m);
            let reach_m = TURN_REACH_SHARE * length_m;
            straight(line, centre, into, (-half_m, -reach_m), cruise_mps);
            turn(line, centre, (into, out_of), length_m, corner_mps);
            straight(line, centre, out_of, (reach_m, half_m), cruise_mps);
            Piece::DrivesOn
        }
        // up to the centre and stop: at the route's end, or to turn back; at corner speed where a corner would
        // start, since the end of a route still searched may turn out to be one, unless the robot will not turn there
        (Some(into), _) => {
            let (length_m, corner_mps) = corner(driving, geometry, half_m);
            let corner_mps = match arrival {
                Arrival::MayTurn => corner_mps,
                Arrival::NoTurn => cruise_mps,
            };
            let reach_m = TURN_REACH_SHARE * length_m;
            straight(line, centre, into, (-half_m, -reach_m), cruise_mps);
            straight(line, centre, into, (-reach_m, 0.0), corner_mps);
            line.push(Sample {
                x_m: centre.0,
                y_m: centre.1,
                heading_rad: into.heading_rad(),
                curvature: 0.0,
                speed_mps_max: 0.0,
            });
            Piece::Stops
        }
        (None, None) => Piece::Stops,
    }
}

/// Adds samples along `dir` through `centre`, `span` from and up to how far ahead of it.
fn straight(
    line: &mut Vec<Sample>,
    centre: (f32, f32),
    dir: Dir,
    (from_m, to_m): (f32, f32),
    speed_mps_max: f32,
) {
    let (ux, uy) = dir.unit();
    let count = ((to_m - from_m) / SAMPLE_M).round() as usize;
    line.extend((0..count).map(|i| {
        let along_m = (i as f32).mul_add(SAMPLE_M, from_m);
        Sample {
            x_m: ux.mul_add(along_m, centre.0),
            y_m: uy.mul_add(along_m, centre.1),
            heading_rad: dir.heading_rad(),
            curvature: 0.0,
            speed_mps_max,
        }
    }));
}

/// How hard the robot may turn: what a turn plans with, a margin left for corrections.
#[derive(Debug, Clone, Copy)]
pub(crate) struct TurnLimits {
    /// The yaw acceleration, in rad/s².
    pub(crate) yaw_accel: f32,
    /// The sideways acceleration, in m/s².
    pub(crate) lateral_mps2: f32,
    /// The yaw rate, in rad/s.
    pub(crate) yaw_rate: f32,
}

impl TurnLimits {
    /// The limits of a robot of `geometry` whose wheels' rims accelerate at most `accel`, within its motors.
    pub(crate) fn of(accel: Acceleration, geometry: &Geometry) -> Self {
        let command = 2.0 * mps2(accel) / geometry.track_m;
        let wheels = geometry
            .motor_yaw_accel
            .map_or(command, |motors| command.min(motors));
        Self {
            yaw_accel: TURN_ACCEL_SHARE * wheels,
            lateral_mps2: GRIP_SHARE * geometry.grip_mps2,
            yaw_rate: TURN_ACCEL_SHARE * YAW_RATE_MAX,
        }
    }
}

/// A corner's length and speed: as short as `driving.corner` allows at the robot's yaw acceleration, but reaching
/// no farther than `reach_max_m` from where its straights meet; as fast as the robot's grip and yaw acceleration
/// allow on that length, `driving.corner` at most.
fn corner(driving: &Driving, geometry: &Geometry, reach_max_m: f32) -> (f32, f32) {
    // the yaw rate rises for half the corner and falls for the other half, so at speed v and a yaw acceleration a
    // the corner is v * sqrt(2 pi / a) long
    let limits = TurnLimits::of(driving.accel, geometry);
    let length_per_mps = (TAU / limits.yaw_accel).sqrt();
    let length_m = (mps(driving.corner) * length_per_mps).min(reach_max_m / TURN_REACH_SHARE);
    // the curvature peaks at pi / length halfway, where the tyres push the robot sideways at v² pi / length
    let curvature_max = PI / length_m;
    let corner_mps = mps(driving.corner)
        .min(length_m / length_per_mps)
        .min((limits.lateral_mps2 / curvature_max).sqrt());
    (length_m, corner_mps)
}

/// Adds samples on the quarter turn of `length_m` from `into` to `out_of` in the cell at `centre`.
///
/// The curvature rises evenly from none to its peak halfway and falls back to none, so the yaw rate changes at a
/// steady rate at a steady speed: a clothoid turn, which the robot can follow where it cannot jump onto an arc. The
/// turn starts and ends [`TURN_REACH_SHARE`] of its length from the cell's centre.
fn turn(
    line: &mut Vec<Sample>,
    centre: (f32, f32),
    (into, out_of): (Dir, Dir),
    length_m: f32,
    speed_mps_max: f32,
) {
    let (ux, uy) = into.unit();
    let (wx, wy) = out_of.unit();
    let left: f32 = if out_of == into.left() { 1.0 } else { -1.0 };
    let count = (length_m / SAMPLE_M).round().max(2.0) as usize;
    let step_m = length_m / count as f32;
    let peak = PI / length_m;
    let reach_m = TURN_REACH_SHARE * length_m;
    // ahead along `into` and over toward `out_of`, from where the turn starts
    let (mut ahead_m, mut over_m, mut turned) = (0.0f32, 0.0f32, 0.0f32);
    for i in 0..count {
        let s_m = (i as f32 + 0.5) * step_m;
        let curvature = peak * (1.0 - (2.0 * s_m / length_m - 1.0).abs());
        line.push(Sample {
            x_m: ux.mul_add(ahead_m - reach_m, wx.mul_add(over_m, centre.0)),
            y_m: uy.mul_add(ahead_m - reach_m, wy.mul_add(over_m, centre.1)),
            heading_rad: wrap(left.mul_add(turned, into.heading_rad())),
            curvature: left * curvature,
            speed_mps_max,
        });
        let mid = curvature.mul_add(0.5 * step_m, turned);
        ahead_m = mid.cos().mul_add(step_m, ahead_m);
        over_m = mid.sin().mul_add(step_m, over_m);
        turned = curvature.mul_add(step_m, turned);
    }
}

/// The index of the sample of `line` nearest to the robot.
fn nearest(line: &[Sample], pose: &Pose) -> usize {
    let distance_m = |s: &Sample| (s.x_m - pose.x_m).hypot(s.y_m - pose.y_m);
    line.iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| distance_m(a).total_cmp(&distance_m(b)))
        .map_or(0, |(i, _)| i)
}

/// How far the robot is to the left of the line at `sample`.
fn offset_left(pose: &Pose, sample: &Sample) -> f32 {
    let (dx, dy) = (pose.x_m - sample.x_m, pose.y_m - sample.y_m);
    let (sin, cos) = sample.heading_rad.sin_cos();
    dy.mul_add(cos, -dx * sin)
}

/// The fastest the robot may be at each sample: its own limit, lowered so the robot can brake in time for every
/// slower sample after it.
fn braking_profile(line: &[Sample], driving: &Driving) -> Vec<f32> {
    let braking_mps2 = BRAKING_SHARE * mps2(driving.accel);
    let mut profile: Vec<f32> = line.iter().map(|s| s.speed_mps_max).collect();
    let mut after_mps = 0.0f32;
    for limit in profile.iter_mut().rev() {
        after_mps = limit.min(
            after_mps
                .mul_add(after_mps, 2.0 * braking_mps2 * SAMPLE_M)
                .sqrt(),
        );
        *limit = after_mps;
    }
    profile
}

/// Turning on the spot toward a heading `facing_away` radians to the left.
fn pivot(facing_away: f32, driving: &Driving) -> Result<Command, SolverFault> {
    let rate = (PIVOT_GAIN * facing_away).clamp(-PIVOT_RATE_MAX, PIVOT_RATE_MAX);
    twist(0.0, rate, driving)
}

/// A twist command: `speed_mps` ahead while turning at `rate`, rad/s left.
fn twist(speed_mps: f32, rate: f32, driving: &Driving) -> Result<Command, SolverFault> {
    Ok(Command::Twist {
        speed: speed(speed_mps)?,
        yaw_rate: yaw_rate(rate)?,
        accel: driving.accel,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_corner_plans_within_the_lower_of_the_command_and_the_motor_bound() {
        let accel = Acceleration::bounded(5_000);
        let classic = Geometry::CLASSIC;
        let command = 2.0 * 5.0 / classic.track_m;
        let strong = TurnLimits::of(accel, &classic).yaw_accel;
        assert!(
            (strong - TURN_ACCEL_SHARE * command).abs() < 1e-3,
            "{strong} rad/s²: motors of 610 rad/s² leave the command's {command} rad/s²"
        );
        let weak = Geometry {
            motor_yaw_accel: Some(100.0),
            ..classic
        };
        let weak = TurnLimits::of(accel, &weak).yaw_accel;
        assert!(
            (weak - TURN_ACCEL_SHARE * 100.0).abs() < 1e-3,
            "{weak} rad/s²: motors of 100 rad/s² bound the turn"
        );
        let unsaid = Geometry {
            motor_yaw_accel: None,
            ..classic
        };
        assert!(
            (TurnLimits::of(accel, &unsaid).yaw_accel - strong).abs() < 1e-6,
            "without the motors' bound, the command's holds"
        );
    }
}
