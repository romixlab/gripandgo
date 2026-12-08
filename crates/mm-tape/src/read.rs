//! A recorded run read back: the robot at any physics step, the trail of a stretch of steps, and the run's setup.
//!
//! [`RecordedRun`] reads one run of a project, closed or still written in this process. A run being written shows up
//! to the recorder's last [`flush`](crate::RunRecorder::flush) once [`RecordedRun::read_on`] took it in. Physics
//! steps count from the run's start: step 0 is the robot as it starts, step k the robot after k physics steps, at
//! the tick [`StepClock::tick_of`] gives on the project's `sim` axis, where the run starts at [`StepClock::start`].

use std::ops::Range;
use std::sync::Arc;

use eventfull_core::{RunId, TrackId};
use eventfull_store::describe::track_def_id;
use eventfull_store::{EventItem, HeldRun, Store, StoreError};
use eventfull_time::{Tick, TickSpan};
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::record::{CadOwned, MazeOwned, RobotOwned, SolverSettingsOwned, SummaryOwned};
use mm_core::render2d::TrailPoint;
use mm_core::sensor::Pose;
use mm_core::sim::RunSummary;
use mm_core::solver::SettingValue;
use ww_api::prelude::DeserializeShrinkWrapOwned;
use ww_api::ww_version::FullVersion;
use ww_tape::{ItemsOwned, Sample, StoredType, TrackDefOwned, TrackKindOwned, WireLineError};

use crate::TICKS_PER_S;
use crate::tracks::Wires;

/// The `sim` clock of a run's physics steps: step k ends at the run's start plus k × 10⁹ / the physics rate ticks,
/// rounded down, as the recorder writes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepClock {
    /// Physics steps a second, above 0.
    physics_hz: u64,
    /// The tick of step 0 on the project's `sim` axis.
    start: Tick,
}

impl StepClock {
    /// The clock of a run at `physics_hz` steps a second, starting at tick 0; none for 0.
    pub const fn new(physics_hz: u64) -> Option<Self> {
        if physics_hz == 0 {
            return None;
        }
        Some(Self {
            physics_hz,
            start: Tick(0),
        })
    }

    /// The same clock for a run that starts at tick `start`.
    #[must_use]
    pub const fn starting_at(self, start: Tick) -> Self {
        Self { start, ..self }
    }

    /// Physics steps a second.
    pub const fn physics_hz(self) -> u64 {
        self.physics_hz
    }

    /// The tick of step 0: where the run starts on the project's `sim` axis.
    pub const fn start(self) -> Tick {
        self.start
    }

    /// The tick of the end of physics step `step`.
    pub fn tick_of(self, step: u64) -> Tick {
        Tick(self.start.0.saturating_add(self.since_start(step)))
    }

    /// The seconds from the run's start to the end of physics step `step`.
    pub fn seconds_of(self, step: u64) -> f64 {
        self.since_start(step) as f64 / TICKS_PER_S as f64
    }

    /// The ticks from the run's start to the end of physics step `step`.
    fn since_start(self, step: u64) -> i64 {
        let ns = u128::from(step) * u128::from(TICKS_PER_S) / u128::from(self.physics_hz);
        // i64::MAX ns is 292 years of simulated time
        i64::try_from(ns).unwrap_or(i64::MAX)
    }

    /// The last step whose tick is at or before `t`; step 0 for a tick before the run's start.
    pub fn step_at(self, t: Tick) -> u64 {
        let Ok(t) = u128::try_from(i128::from(t.0) - i128::from(self.start.0)) else {
            return 0;
        };
        // the last k with floor(k × 10⁹ / hz) <= t: k × 10⁹ < (t + 1) × hz
        let k = ((t + 1) * u128::from(self.physics_hz) - 1) / u128::from(TICKS_PER_S);
        u64::try_from(k).unwrap_or(u64::MAX)
    }

    /// The steps whose ticks `span` holds, both of its ends included.
    pub fn steps_in(self, span: TickSpan) -> Range<u64> {
        let first = if span.start() > self.start {
            self.step_at(Tick(span.start().0 - 1)) + 1
        } else {
            0
        };
        let end = if span.end() < self.start {
            0
        } else {
            self.step_at(span.end()) + 1
        };
        first..end.max(first)
    }
}

/// The robot at one physics step, as the tape holds it.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotAt {
    /// The physics step.
    pub step: u64,
    pub pose: Pose,
    /// Speed along the heading and across it.
    pub forward_mps: f32,
    pub lateral_mps: f32,
    pub yaw_rate_rps: f32,
    pub lateral_g: f32,
    /// The tyres' load over their grip: 1 at the grip's limit.
    pub traction_use: f32,
    pub slip_angle_deg: f32,
    /// The tyres slide.
    pub slipping: bool,
    /// The chassis touches a wall.
    pub wall_contact: bool,
    /// The wall contacts begun up to here.
    pub wall_hits: u32,
    /// The solver's status line in force.
    pub status: String,
}

impl RobotAt {
    /// Speed over the floor, forward and lateral together.
    pub fn speed_mps(&self) -> f32 {
        self.forward_mps.hypot(self.lateral_mps)
    }
}

/// Why a run could not be read back.
#[derive(Debug)]
pub enum ReadError {
    /// The store refused a read.
    Store(StoreError),
    /// The run lacks a track the recorder writes, by label.
    Track(&'static str),
    /// A read of the track of this label stopped at damage.
    Damaged(&'static str),
    /// The track of this label holds no sample of the step.
    Missing { track: &'static str, step: u64 },
    /// The physics series' period is no whole number of steps a second.
    Rate,
    /// The run's setup of this label is not there.
    NoSetup(&'static str),
    /// An item of the track of this label did not decode as its type.
    Decode(&'static str, ww_api::shrink_wrap::Error),
    /// The typed track of this label holds values of a crate on a wire line this build does not read.
    WireLine { track: String, error: WireLineError },
}

impl std::fmt::Display for ReadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Store(_) => f.write_str("the eventfull store refused a read"),
            Self::Track(label) => write!(f, "the run has no track {label}"),
            Self::Damaged(label) => write!(f, "track {label} is damaged"),
            Self::Missing { track, step } => {
                write!(f, "track {track} holds no sample of step {step}")
            }
            Self::Rate => {
                f.write_str("the physics series' period is no whole number of steps a second")
            }
            Self::NoSetup(label) => write!(f, "the run holds no {label}"),
            Self::Decode(label, e) => write!(f, "an item of track {label} did not decode: {e:?}"),
            Self::WireLine { track, error } => write!(f, "track {track} is refused: {error}"),
        }
    }
}

impl std::error::Error for ReadError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Store(e) => Some(e),
            Self::WireLine { error, .. } => Some(error),
            Self::Track(_)
            | Self::Decode(..)
            | Self::Damaged(_)
            | Self::Missing { .. }
            | Self::Rate
            | Self::NoSetup(_) => None,
        }
    }
}

impl From<StoreError> for ReadError {
    fn from(e: StoreError) -> Self {
        Self::Store(e)
    }
}

/// The tracks a read takes, by label.
const POSITION: &str = "physics.position";
const HEADING: &str = "physics.heading";
const VELOCITY: &str = "physics.velocity";
const YAW_RATE: &str = "physics.yaw_rate";
const LATERAL_G: &str = "physics.lateral_g";
const TRACTION: &str = "physics.traction_use";
const SLIP_ANGLE: &str = "physics.slip_angle";
const FLAGS: &str = "physics.flags";
const STATUS: &str = "solver.status";
const GOAL: &str = "maze.goal";
const WALL_CONTACT: &str = "events.wall_contact";
const MAZE: &str = "run.maze";
const CAD: &str = "run.cad";
const ROBOT: &str = "run.robot";
const SUMMARY: &str = "run.summary";
const SETTINGS: &str = "run.settings";
/// The label a read of a kept series names.
const KEPT: &str = "a series kept in memory";

/// The ids of the tracks a read takes.
#[derive(Debug, Clone, Copy)]
struct Ids {
    position: TrackId,
    heading: TrackId,
    velocity: TrackId,
    yaw_rate: TrackId,
    lateral_g: TrackId,
    traction: TrackId,
    slip_angle: TrackId,
    flags: TrackId,
    status: TrackId,
    goal: TrackId,
    wall_contact: TrackId,
    maze: TrackId,
    cad: TrackId,
    robot: TrackId,
    summary: TrackId,
    /// None in a run recorded before the solver's settings were.
    settings: Option<TrackId>,
}

/// A series of a run kept in memory only ([`RunRecorder::keep_series`](crate::RunRecorder::keep_series)): its track
/// and its samples a second, the first at the run's start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeptSeries {
    /// The series' track.
    pub id: TrackId,
    /// Samples a second.
    pub rate_hz: u32,
}

/// One recorded run, read back.
pub struct RecordedRun {
    store: Arc<Store>,
    id: RunId,
    run: HeldRun,
    ids: Ids,
    clock: StepClock,
    /// The series kept in memory only, by label.
    kept: Vec<(String, KeptSeries)>,
    /// The pieces the bound dropped of them, as of the last read on.
    dropped: u64,
}

impl std::fmt::Debug for RecordedRun {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RecordedRun")
            .field("id", &self.id)
            .field("clock", &self.clock)
            .finish_non_exhaustive()
    }
}

impl RecordedRun {
    /// Run `id` of `store`, closed or still written in this process.
    pub fn open(store: &Arc<Store>, id: RunId) -> Result<Self, ReadError> {
        let described = store.described(id)?;
        let defs: Vec<_> = described.tracks.values().collect();
        defs.iter().try_for_each(|d| check_wire_line(d))?;
        let find = |label: &'static str| {
            defs.iter()
                .find(|d| d.label == label)
                .map(|d| track_def_id(d))
                .ok_or(ReadError::Track(label))
        };
        let ids = Ids {
            position: find(POSITION)?,
            heading: find(HEADING)?,
            velocity: find(VELOCITY)?,
            yaw_rate: find(YAW_RATE)?,
            lateral_g: find(LATERAL_G)?,
            traction: find(TRACTION)?,
            slip_angle: find(SLIP_ANGLE)?,
            flags: find(FLAGS)?,
            status: find(STATUS)?,
            goal: find(GOAL)?,
            wall_contact: find(WALL_CONTACT)?,
            maze: find(MAZE)?,
            cad: find(CAD)?,
            robot: find(ROBOT)?,
            summary: find(SUMMARY)?,
            settings: find(SETTINGS).ok(),
        };
        let period = defs
            .iter()
            .find(|d| d.label == POSITION)
            .and_then(|d| match &d.kind {
                TrackKindOwned::Series(grid) => Some(grid.period),
                _ => None,
            })
            .ok_or(ReadError::Track(POSITION))?;
        let clock = per_second(period)
            .and_then(StepClock::new)
            .ok_or(ReadError::Rate)?;
        let run = store.read_run(id)?;
        let kept = defs
            .iter()
            .filter(|d| run.memory.contains(&track_def_id(d)))
            .filter_map(|d| {
                let TrackKindOwned::Series(grid) = &d.kind else {
                    return None;
                };
                let rate_hz = per_second(grid.period).and_then(|hz| u32::try_from(hz).ok())?;
                let id = track_def_id(d);
                Some((d.label.clone(), KeptSeries { id, rate_hz }))
            })
            .collect();
        let mut run = Self {
            store: Arc::clone(store),
            id,
            run,
            ids,
            clock,
            kept,
            dropped: 0,
        };
        run.dropped = run.kept_dropped();
        // the setup goes in at the run's start, before its first step
        let start = run
            .items((MAZE, ids.maze))?
            .first()
            .map(|setup| Tick(setup.start))
            .ok_or(ReadError::NoSetup(MAZE))?;
        run.clock = clock.starting_at(start);
        Ok(run)
    }

    /// The run's id.
    pub fn id(&self) -> RunId {
        self.id
    }

    /// The run's clock.
    pub fn clock(&self) -> StepClock {
        self.clock
    }

    /// The run's live edge: the tick up to which its recorder in this process has written every track, as of its last
    /// [`flush`](crate::RunRecorder::flush) ([`Store::covered`]). None for a run written elsewhere, or not flushed yet.
    pub fn covered(&self) -> Option<Tick> {
        self.store.covered(self.id, crate::sim_clock_key())
    }

    /// Take in what the run's recorder handed over since the run was opened or last read on.
    pub fn read_on(&mut self) -> Result<(), ReadError> {
        // the writer's open frames, taken before the chains: a seal between leaves no frame out
        let open = self.store.open_series(self.id);
        let dropped = self.kept_dropped();
        if dropped != self.dropped {
            // the bound let go of the oldest pieces of a kept series: read the run from what is held
            self.run = self.store.read_run(self.id)?;
            self.dropped = dropped;
        }
        self.run.events.refresh()?;
        for chain in self.run.streams.values_mut() {
            chain.refresh()?;
        }
        if let Some(open) = open {
            self.run.set_open_series(open)?;
        }
        Ok(())
    }

    /// The series at `label` the run keeps in memory only ([`RunRecorder::keep_series`](crate::RunRecorder::keep_series));
    /// none where it keeps none there, or the bound dropped all of it before the run was opened.
    pub fn kept(&self, label: &str) -> Option<KeptSeries> {
        self.kept.iter().find(|(l, _)| l == label).map(|(_, k)| *k)
    }

    /// The samples of kept series `kept` in `range` that are held, added to `out`, from the first held on as far as
    /// they follow each other: the index of the first. Samples the bound dropped are not there, so it may be later
    /// than asked; none held gives `range.end`.
    pub fn kept_samples(
        &self,
        kept: KeptSeries,
        range: Range<u64>,
        out: &mut Vec<f32>,
    ) -> Result<u64, ReadError> {
        let read = self
            .run
            .chain_of(kept.id)
            .samples::<f32>(kept.id, Some(range.clone()))?;
        if read.stopped.is_some() {
            return Err(ReadError::Damaged(KEPT));
        }
        let (mut first, before) = (None, out.len());
        for run in read.runs {
            let at = *first.get_or_insert(run.first_index);
            if run.first_index != at + (out.len() - before) as u64 {
                break;
            }
            out.extend_from_slice(&run.values);
        }
        Ok(first.unwrap_or(range.end))
    }

    /// The index past the last sample of kept series `kept` held: where its keeper goes on while the run is written.
    pub fn kept_end(&self, kept: KeptSeries) -> Result<u64, ReadError> {
        let (timeline, _) = self.run.chain_of(kept.id).series_timeline(kept.id)?;
        Ok(timeline.stretches().last().map_or(0, |s| s.end_item.get()))
    }

    /// The pieces the bound dropped of the run's kept series, all of them.
    fn kept_dropped(&self) -> u64 {
        let project = self.store.project();
        self.kept
            .iter()
            .filter_map(|(_, k)| project.memory_track_held(self.id, k.id)?.ok())
            .map(|held| held.dropped_pieces)
            .sum()
    }

    /// The physics steps the run holds: the start and every step after it, none before the recorder wrote the start.
    pub fn steps(&self) -> Result<u64, ReadError> {
        let (timeline, _) = self
            .run
            .chain_of(self.ids.position)
            .series_timeline(self.ids.position)?;
        Ok(timeline.stretches().last().map_or(0, |s| s.end_item.get()))
    }

    /// The tick the run ends at on the `sim` axis: [`RUN_TAIL`](crate::RUN_TAIL) past its last step once it ended,
    /// else its newest step as far as it is read, its start before the recorder wrote one.
    pub fn end(&self) -> Result<Tick, ReadError> {
        let newest = self.clock.tick_of(self.steps()?.saturating_sub(1));
        if self.summary()?.is_none() {
            return Ok(newest);
        }
        // the recorder refused an end past the axis's last tick
        Ok(Tick(newest.0.saturating_add(crate::RUN_TAIL_TICKS)))
    }

    /// The robot at each step of `steps`.
    pub fn robots(&self, steps: Range<u64>) -> Result<Vec<RobotAt>, ReadError> {
        let ids = self.ids;
        let position = self.values::<f32>((POSITION, ids.position), 2, steps.clone())?;
        let heading = self.values::<f32>((HEADING, ids.heading), 1, steps.clone())?;
        let velocity = self.values::<f32>((VELOCITY, ids.velocity), 2, steps.clone())?;
        let yaw_rate = self.values::<f32>((YAW_RATE, ids.yaw_rate), 1, steps.clone())?;
        let lateral_g = self.values::<f32>((LATERAL_G, ids.lateral_g), 1, steps.clone())?;
        let traction = self.values::<f32>((TRACTION, ids.traction), 1, steps.clone())?;
        let slip_angle = self.values::<f32>((SLIP_ANGLE, ids.slip_angle), 1, steps.clone())?;
        let flags = self.values::<bool>((FLAGS, ids.flags), 2, steps.clone())?;
        let statuses = self.items((STATUS, ids.status))?;
        let contacts = self.items((WALL_CONTACT, ids.wall_contact))?;

        let mut out = Vec::with_capacity(usize::try_from(steps.end - steps.start).unwrap_or(0));
        for (i, step) in steps.enumerate() {
            let tick = self.clock.tick_of(step).0;
            let at = |v: &[f32], n: usize, c: usize| v.get(i * n + c).copied().unwrap_or(f32::NAN);
            let flag = |c: usize| flags.get(i * 2 + c).copied().unwrap_or(false);
            let wall_contact = flag(1);
            // spans start in order: those begun by now, and the one still open, which goes in once it ends. A span
            // ends at the first step out of contact, or at the run's last step, which is in contact.
            let begun = contacts.partition_point(|s| s.start <= tick);
            let covered = begun
                .checked_sub(1)
                .and_then(|k| contacts.get(k))
                .is_some_and(|s| tick <= s.end);
            let open = usize::from(wall_contact && !covered);
            let status = statuses
                .partition_point(|s| s.start <= tick)
                .checked_sub(1)
                .and_then(|k| statuses.get(k))
                .map(|s| String::from_utf8_lossy(&s.payload).into_owned())
                .unwrap_or_default();
            out.push(RobotAt {
                step,
                pose: Pose {
                    x_m: at(&position, 2, 0),
                    y_m: at(&position, 2, 1),
                    yaw_rad: at(&heading, 1, 0),
                },
                forward_mps: at(&velocity, 2, 0),
                lateral_mps: at(&velocity, 2, 1),
                yaw_rate_rps: at(&yaw_rate, 1, 0),
                lateral_g: at(&lateral_g, 1, 0),
                traction_use: at(&traction, 1, 0),
                slip_angle_deg: at(&slip_angle, 1, 0),
                slipping: flag(0),
                wall_contact,
                wall_hits: u32::try_from(begun + open).unwrap_or(u32::MAX),
                status,
            });
        }
        Ok(out)
    }

    /// The robot at step `step`.
    pub fn robot_at(&self, step: u64) -> Result<RobotAt, ReadError> {
        self.robots(step..step + 1)?
            .pop()
            .ok_or(ReadError::Missing {
                track: POSITION,
                step,
            })
    }

    /// The pose at step `step`.
    pub fn pose_at(&self, step: u64) -> Result<Pose, ReadError> {
        let range = step..step + 1;
        let xy = self.values::<f32>((POSITION, self.ids.position), 2, range.clone())?;
        let yaw = self.values::<f32>((HEADING, self.ids.heading), 1, range)?;
        match (xy.as_slice(), yaw.as_slice()) {
            (&[x_m, y_m], &[yaw_rad]) => Ok(Pose { x_m, y_m, yaw_rad }),
            _ => Err(ReadError::Missing {
                track: POSITION,
                step,
            }),
        }
    }

    /// The trail of `steps`, a point a step, added to `out`.
    pub fn trail(&self, steps: Range<u64>, out: &mut Vec<TrailPoint>) -> Result<(), ReadError> {
        let ids = self.ids;
        let position = self.values::<f32>((POSITION, ids.position), 2, steps.clone())?;
        let velocity = self.values::<f32>((VELOCITY, ids.velocity), 2, steps.clone())?;
        let flags = self.values::<bool>((FLAGS, ids.flags), 2, steps)?;
        let points = position
            .as_chunks::<2>()
            .0
            .iter()
            .zip(velocity.as_chunks::<2>().0)
            .zip(flags.as_chunks::<2>().0);
        out.extend(points.map(
            |((&[x_m, y_m], &[forward, lateral]), &[slipping, _])| TrailPoint {
                x_m,
                y_m,
                speed_mps: forward.hypot(lateral),
                slipping,
            },
        ));
        Ok(())
    }

    /// The tick of the run's first goal arrival; none before it reached one.
    pub fn first_goal(&self) -> Result<Option<Tick>, ReadError> {
        let goals = self.items((GOAL, self.ids.goal))?;
        Ok(goals.first().map(|g| Tick(g.start)))
    }

    /// The ticks of the run's goal arrivals, in order.
    pub fn goals(&self) -> Result<Vec<Tick>, ReadError> {
        let goals = self.items((GOAL, self.ids.goal))?;
        Ok(goals.iter().map(|g| Tick(g.start)).collect())
    }

    /// The robot profile the run drove, its acoustics the defaults where the run recorded none.
    pub fn robot(&self) -> Result<RobotProfile, ReadError> {
        let bytes = self.setup((ROBOT, self.ids.robot))?;
        Ok(decode::<RobotOwned>(ROBOT, &bytes)?.to_profile())
    }

    /// The maze the run was driven in.
    pub fn maze(&self) -> Result<Maze, ReadError> {
        let bytes = self.setup((MAZE, self.ids.maze))?;
        Ok(decode::<MazeOwned>(MAZE, &bytes)?.to_maze())
    }

    /// The robot's CAD model.
    pub fn cad(&self) -> Result<CadModel, ReadError> {
        let bytes = self.setup((CAD, self.ids.cad))?;
        Ok(decode::<CadOwned>(CAD, &bytes)?.to_cad())
    }

    /// The run's summary, with the solver's settings it used; none before the run ended.
    pub fn summary(&self) -> Result<Option<RunSummary>, ReadError> {
        let summary = self.items((SUMMARY, self.ids.summary))?;
        let Some(last) = summary.last() else {
            return Ok(None);
        };
        let mut summary = decode::<SummaryOwned>(SUMMARY, &last.payload)?.to_summary();
        summary.solver_settings = self.solver_settings()?;
        Ok(Some(summary))
    }

    /// The solver's settings the run used, in the order the solver declares them; none for a solver without settings
    /// or in a run recorded before the settings were.
    pub fn solver_settings(&self) -> Result<Vec<SettingValue>, ReadError> {
        let Some(id) = self.ids.settings else {
            return Ok(vec![]);
        };
        let bytes = self.setup((SETTINGS, id))?;
        Ok(decode::<SolverSettingsOwned>(SETTINGS, &bytes)?.to_values())
    }

    /// The item of setup track `track`, put at the run's start.
    fn setup(&self, track: (&'static str, TrackId)) -> Result<Vec<u8>, ReadError> {
        let mut items = self.items(track)?;
        if items.is_empty() {
            return Err(ReadError::NoSetup(track.0));
        }
        Ok(items.swap_remove(0).payload)
    }

    /// The samples of `steps` of series `track`, `channels` values each.
    fn values<T: Sample + Copy>(
        &self,
        (label, id): (&'static str, TrackId),
        channels: usize,
        steps: Range<u64>,
    ) -> Result<Vec<T>, ReadError> {
        let first = steps.start;
        let want = usize::try_from(steps.end.saturating_sub(steps.start)).unwrap_or(usize::MAX);
        let read = self.run.chain_of(id).samples::<T>(id, Some(steps))?;
        if read.stopped.is_some() {
            return Err(ReadError::Damaged(label));
        }
        let mut out = Vec::with_capacity(want.saturating_mul(channels));
        for run in read.runs {
            let at = first + (out.len() / channels) as u64;
            if run.first_index != at {
                return Err(ReadError::Missing {
                    track: label,
                    step: at,
                });
            }
            out.extend_from_slice(&run.values);
        }
        if out.len() != want.saturating_mul(channels) {
            let step = first + (out.len() / channels) as u64;
            return Err(ReadError::Missing { track: label, step });
        }
        Ok(out)
    }

    /// Every item of events track `track`, those a writer in this process holds still among them.
    fn items(&self, (label, id): (&'static str, TrackId)) -> Result<Vec<EventItem>, ReadError> {
        let snapshot = self.store.snapshot()?;
        let read = match snapshot.runs.get(&self.id).and_then(|r| r.tracks.get(&id)) {
            Some(live) => live.items(None, self.store.cache())?,
            None => self.run.chain_of(id).items(id, None)?,
        };
        if read.stopped.is_some() {
            return Err(ReadError::Damaged(label));
        }
        Ok(read.items)
    }
}

/// `bytes`, an item of the track labelled `label`, as a `T`.
/// Refuses the typed track `def` of the solver contract or the run records when its crate's wire line is not the one
/// this build reads, as `ww_tape`'s [`StoredType::check_read`] rules: any revision of the line reads.
fn check_wire_line(def: &TrackDefOwned) -> Result<(), ReadError> {
    let ItemsOwned::ShrinkWrap(ty) = &def.items else {
        return Ok(());
    };
    let Some(read) = Wires::read(&ty.krate.crate_id) else {
        return Ok(());
    };
    let stored = StoredType {
        krate: FullVersion {
            crate_id: &ty.krate.crate_id,
            version: ty.krate.version.as_ref(),
        },
        path: &ty.path,
        wire: ty.wire,
    };
    stored
        .check_read(read)
        .map_err(|error| ReadError::WireLine {
            track: def.label.clone(),
            error,
        })
}

fn decode<T: DeserializeShrinkWrapOwned>(
    label: &'static str,
    bytes: &[u8],
) -> Result<T, ReadError> {
    T::from_ww_bytes_owned(bytes).map_err(|e| ReadError::Decode(label, e))
}

/// Samples a second of a series every `period` ticks of the `sim` clock: none where that is no whole number.
fn per_second(period: ww_tape::Ratio64) -> Option<u64> {
    // a period of 10⁹ / hz ticks: hz = 10⁹ × den / num
    let (num, den) = period.parts();
    let ticks = u128::from(TICKS_PER_S) * u128::from(den);
    let whole = num != 0 && ticks % u128::from(num) == 0;
    whole
        .then(|| u64::try_from(ticks / u128::from(num)).ok())
        .flatten()
}
