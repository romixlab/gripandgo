//! Records simulation runs at full rate as eventfull runs on `ww_tape`.
//!
//! A [`TapeProject`] is one eventfull project file: a single run, or every run of a sweep. [`TapeProject::begin`] starts
//! the run of a session; the [`RunRecorder`] it returns observes the session
//! ([`SessionObserver`]) and writes each physics step and each solver tick as it
//! comes. [`RunRecorder::finish`] closes the run.
//!
//! The runs of a project lie one after another on its time axis: the first starts at tick 0, and each later run starts
//! where the run before it ended, plus the project's run gap ([`TapeProject::with_run_gap`]). Each run is shown on the
//! project's timeline over its own span alone, so every track stays one lane across the runs and the gap between two
//! runs shows nothing, state tracks included. A reader in the recording process, such as an eventfull timeline over
//! [`TapeProject::store`], sees the run as it is written, up to the last [`RunRecorder::flush`]. Each flush moves the
//! run's live edge, [`Store::covered`] on the `sim` clock, to the newest physics step flushed: every track is written
//! up to there. Once the run ends, it is shown from its start to [`RUN_TAIL`] past its last step, where its sound's
//! end beep rings; an aborted run to its last step.
//!
//! The tracks run on one clock, `sim`: nanoseconds from the start of the project's first run, which count the
//! session's physics steps exactly. A run's [`StepClock`] gives the tick of each of its steps. The tracks' identities
//! depend on their names alone, so every run of a project holds the same tracks:
//!
//! | Tracks | Kind | What |
//! |---|---|---|
//! | `physics.*` | series at the physics rate | position, heading, velocity, yaw rate, acceleration, wheel travel, traction use, lateral g, slip angle: f32 in SI units |
//! | `physics.flags` | series at the physics rate | the tyres slide, the chassis touches a wall |
//! | `sensors.*` | series at the step period | the sensor frame as the solver got it: ranges, walls, IMU, odometry, cell, state flags |
//! | `command.*` | series at the step period | the solver's command: steer, speed, yaw rate, wheel speeds, acceleration; 0 where the drive mode has none |
//! | `solver.phase`, `solver.status`, `drive.mode` | state | the solver's phase, its status line, the command's drive mode ([`DriveMode`]) |
//! | `events.slipping`, `events.wall_contact` | spans | the tyres slide ([`FLAG_SLIPPING`], a warning); the chassis touches a wall ([`FLAG_WALL_CONTACT`], an error) |
//! | `maze.cell`, `maze.goal`, `run.done` | instants | a cell entered, the first goal arrival, the end of the run ([`RunEnd`]) |
//! | `run.maze`, `run.robot`, `run.cad`, `run.settings`, `run.summary` | state, instant | the maze, the robot profile, its CAD model, the solver's settings and the run summary |
//!
//! Every events item but the status line and the spans is a typed `shrink_wrap` value: the contract's `Cell` and
//! `Phase`, and `mm-core`'s run records ([`mm_core::record`]). Each run carries the API bundles that describe them,
//! [`CONTRACT_BUNDLE`] and [`RECORDS_BUNDLE`], with every definition in-line, so a reader sees their fields by name
//! from the run alone. Both crates are on a stable wire line, which each typed track states; [`RecordedRun::open`]
//! refuses a run with a track of another line than this build reads ([`ReadError::WireLine`]).
//!
//! The run's record holds the solver contract's `Config` of the run, so the runs of a sweep have ids of their own.
//! Writes are deterministic: the same run gives the same bytes.

mod error;
mod read;
mod tracks;

use std::num::NonZeroU32;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::time::Duration;

use eventfull_core::{FactRef, ProducerOwned, RunRecordOwned, TrackHints, TypedItemOwned};
use eventfull_store::describe::track_def_id;
use eventfull_store::{
    Aborted, CloseAs, EventsWriter, Follow, MemoryBound, RunOptions, SeriesChain, SeriesWriter,
    Store, StoreOptions, StoreWriter,
};
use eventfull_time::{Clock, ClockKey, ClockOrigin, ClockSpan, Rate};
use mm_api::{Cell, Phase, SensorFrame};
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::PhysicsState;
use mm_core::record::{
    CadOwned, DriveMode, MazeOwned, RobotOwned, RunEnd, SolverSettingsOwned, SummaryOwned,
};
use mm_core::sim::SimulationSession;
use tracks::{CommandFields, Payload, Scalar, SeriesTable, Shape, Wires};
use ww_api::prelude::SerializeShrinkWrapOwned;
use ww_tape::{Magnitude, Ratio64, Segment, TrackDefOwned};

pub use error::TapeError;
/// The id of a run, as [`RecordedRun::open`] takes it, and of a track, as [`KeptSeries`] gives it.
pub use eventfull_core::{RunId, TrackId};
/// A time on the `sim` clock, and a span of it, as [`StepClock`] takes them.
pub use eventfull_time::{Tick, TickSpan};
pub use read::{KeptSeries, ReadError, RecordedRun, RobotAt, StepClock};
pub use tracks::{
    API_ROOT, CONTRACT_BUNDLE, CONTRACT_BUNDLE_HASH, FLAG_SLIPPING, FLAG_WALL_CONTACT,
    RECORDS_BUNDLE, RECORDS_BUNDLE_HASH, SeriesInfo, series_tracks,
};

/// Ticks of the `sim` clock per second: nanoseconds.
const TICKS_PER_S: u64 = 1_000_000_000;

/// Bytes a project kept in memory holds at most: about 50 runs of 140 s. Past it, the oldest runs' pieces go.
const MEMORY_PROJECT_BYTES_MAX: u64 = 256 << 20;

/// Values a series buffers before it hands them to its writer.
const BUFFER_VALUES: usize = 4096;

/// The name of the run's producer in its record.
const PRODUCER: &str = "mmsim";

/// The time from the end of one run of a project to the start of the next, unless [`TapeProject::with_run_gap`] sets
/// another.
pub const RUN_GAP_DEFAULT: Duration = Duration::from_secs(1);

/// The time a run that ended lasts past its last step on its project's axis: its sound's end beep rings there. A run
/// aborted ends at its last step.
pub const RUN_TAIL: Duration = Duration::from_nanos(RUN_TAIL_TICKS.unsigned_abs());

/// [`RUN_TAIL`] in ticks of the `sim` clock.
const RUN_TAIL_TICKS: i64 = 250_000_000;

/// An eventfull project file holding recorded runs.
#[derive(Debug)]
pub struct TapeProject {
    store: Arc<Store>,
    /// Each run gets an id of its own and the wall time, instead of the same bytes for the same run.
    live: bool,
    /// Where the runs recorded lie on the `sim` axis.
    axis: Arc<Axis>,
    /// The time from the end of one run to the start of the next.
    run_gap: Duration,
}

/// Where the runs of a project lie on its `sim` axis, shared by the project and the recorder of its open run.
#[derive(Debug)]
struct Axis {
    /// The tick the newest run ends at; [`Axis::EMPTY`] before the first run.
    end: AtomicI64,
    /// A recorder of the project is open.
    writing: AtomicBool,
}

impl Axis {
    /// The end of an axis that holds no run yet.
    const EMPTY: i64 = i64::MIN;

    fn new() -> Self {
        Self {
            end: AtomicI64::new(Self::EMPTY),
            writing: AtomicBool::new(false),
        }
    }
}

/// The place of the open run on its project's axis. When the recorder goes, the axis ends where the run ended and
/// takes the next run.
#[derive(Debug)]
struct Placed {
    axis: Arc<Axis>,
    /// The tick the run ends at so far; the end before it until the run is begun in the store.
    end: i64,
}

impl Drop for Placed {
    fn drop(&mut self) {
        self.axis.end.store(self.end, Ordering::Release);
        self.axis.writing.store(false, Ordering::Release);
    }
}

impl TapeProject {
    /// A new project file at `path`, with its stream folder beside it; refused when `path` is there already. The
    /// same run writes the same bytes, so a run's setup names it: a second run of one setup is refused.
    pub fn create(path: &Path) -> Result<Self, TapeError> {
        Self::open_new(path, false)
    }

    /// [`create`](Self::create) for an app that records one setup again and again: each run gets an id of its own
    /// and the wall time, so its bytes differ from run to run.
    pub fn create_live(path: &Path) -> Result<Self, TapeError> {
        Self::open_new(path, true)
    }

    /// A project kept in memory, gone when it closes, for a run read back in this process alone; the same run writes
    /// the same bytes, as in [`create`](Self::create).
    pub fn in_memory() -> Result<Self, TapeError> {
        let bound = MemoryBound {
            bytes_max: MEMORY_PROJECT_BYTES_MAX,
        };
        Ok(Self::of(
            Store::memory(StoreOptions::deterministic(), bound)?,
            false,
        ))
    }

    /// The project file at `path`, to read its runs: nothing can be recorded into it.
    pub fn open_read(path: &Path) -> Result<Self, TapeError> {
        let options = StoreOptions::deterministic();
        Ok(Self::of(
            Store::open_read(path, options, Follow::OnRefresh)?,
            false,
        ))
    }

    /// The project with the run gap `gap`: the time from the end of one run to the start of the next.
    #[must_use]
    pub fn with_run_gap(self, gap: Duration) -> Self {
        Self {
            run_gap: gap,
            ..self
        }
    }

    /// The time from the end of one run to the start of the next.
    pub fn run_gap(&self) -> Duration {
        self.run_gap
    }

    /// The project open in `store`, holding no run recorded here yet.
    fn of(store: Store, live: bool) -> Self {
        Self {
            store: Arc::new(store),
            live,
            axis: Arc::new(Axis::new()),
            run_gap: RUN_GAP_DEFAULT,
        }
    }

    /// The project's runs, in the order they began.
    pub fn runs(&self) -> Vec<RunId> {
        let state = self.store.project().state();
        let mut runs: Vec<(u64, RunId)> = state.runs.iter().map(|(id, r)| (r.began, *id)).collect();
        runs.sort_unstable();
        runs.into_iter().map(|(_, id)| id).collect()
    }

    /// Run `id`, read back.
    pub fn read(&self, id: RunId) -> Result<RecordedRun, ReadError> {
        RecordedRun::open(&self.store, id)
    }

    fn open_new(path: &Path, live: bool) -> Result<Self, TapeError> {
        if path.exists() {
            return Err(TapeError::Exists(path.to_owned()));
        }
        Ok(Self::of(
            Store::open(path, StoreOptions::deterministic())?,
            live,
        ))
    }

    /// Start recording the run of `session`, which has not stepped yet: it starts where the run before it ended, plus
    /// the run gap, and at tick 0 when it is the first.
    ///
    /// # Errors
    ///
    /// [`TapeError::Writing`] while the recorder of another run of the project is still open.
    pub fn begin(&self, session: &SimulationSession) -> Result<RunRecorder, TapeError> {
        self.begin_as(session, Wires::BUILT)
    }

    /// [`Self::begin`], the typed tracks stating the wire versions `wires`.
    fn begin_as(
        &self,
        session: &SimulationSession,
        wires: Wires,
    ) -> Result<RunRecorder, TapeError> {
        let mut options = if self.live {
            RunOptions::live()
        } else {
            RunOptions::deterministic()
        };
        options.bundles = tracks::bundles();
        if self.axis.writing.swap(true, Ordering::Acquire) {
            return Err(TapeError::Writing);
        }
        let end = self.axis.end.load(Ordering::Acquire);
        let place = Placed {
            axis: Arc::clone(&self.axis),
            end,
        };
        let gap = i64::try_from(self.run_gap.as_nanos()).unwrap_or(i64::MAX);
        let start = if end == Axis::EMPTY {
            Tick(0)
        } else {
            Tick(end.saturating_add(gap))
        };
        RunRecorder::begin(&self.store, session, (options, wires), (start, place))
    }

    /// The store the project is open in, to read its runs; a timeline keeps a handle to it.
    pub fn store(&self) -> &Arc<Store> {
        &self.store
    }

    /// Close the project file; refused while another handle to its store is held.
    pub fn close(self) -> Result<(), TapeError> {
        let store = Arc::into_inner(self.store).ok_or(TapeError::Shared)?;
        Ok(store.close()?)
    }
}

/// One series track's writer and the values it holds back.
struct Buffered<T> {
    writer: SeriesWriter,
    values: Vec<T>,
}

/// The series tracks of one table, read from a source `S`.
struct SeriesSet<S: 'static, T: Scalar> {
    tables: &'static [SeriesTable<S, T>],
    tracks: Vec<Buffered<T>>,
}

impl<S: 'static, T: Scalar> SeriesSet<S, T> {
    /// The tracks of `tables` added to `run`, a sample every `period` ticks from the run's start.
    fn add(
        run: &mut Tracks<'_>,
        tables: &'static [SeriesTable<S, T>],
        period: Ratio64,
    ) -> Result<Self, TapeError> {
        let mut tracks = Vec::with_capacity(tables.len());
        for table in tables {
            let channels = u32::try_from(table.channels.len()).expect("a table has a few channels");
            let def = tracks::series_def::<T>(
                (run.next_number(), run.clock),
                table.path,
                channels,
                (period, table.unit.map(|unit| unit()), table.scale),
            );
            run.hint(table.path, &def)?;
            let writer = run
                .writer
                .add_series_track(&def, run.start, None, SeriesChain::Shared)?;
            run.ids.push(writer.id());
            tracks.push(Buffered {
                writer,
                values: Vec::with_capacity(BUFFER_VALUES + 8),
            });
        }
        Ok(Self { tables, tracks })
    }

    /// One sample of each track, read from `source`.
    fn push(&mut self, source: &S) -> Result<(), TapeError> {
        for (table, track) in self.tables.iter().zip(&mut self.tracks) {
            track
                .values
                .extend(table.channels.iter().map(|(_, get)| get(source)));
            if track.values.len() >= BUFFER_VALUES {
                track.writer.push_samples(&track.values)?;
                track.values.clear();
            }
        }
        Ok(())
    }

    /// Hand every value held back to the writers.
    fn flush(&mut self) -> Result<(), TapeError> {
        for track in &mut self.tracks {
            if !track.values.is_empty() {
                track.writer.push_samples(&track.values)?;
                track.values.clear();
            }
        }
        Ok(())
    }
}

/// The run's writer while its tracks are added: its clock, where the run starts, the last track number given and the
/// tracks added.
struct Tracks<'a> {
    writer: &'a mut StoreWriter,
    clock: u32,
    start: Tick,
    number: u32,
    ids: Vec<TrackId>,
    /// The wire versions the typed tracks state.
    wires: Wires,
}

impl Tracks<'_> {
    fn next_number(&mut self) -> u32 {
        self.number += 1;
        self.number
    }

    /// Give the track `def` at `path` its lane's colour family, before it is added.
    fn hint(&self, path: &[&str], def: &TrackDefOwned) -> Result<(), TapeError> {
        let Some(colour) = tracks::colour(path) else {
            return Ok(());
        };
        let hints = TrackHints::default().with_colour(colour);
        Ok(self.writer.hint(track_def_id(def), hints)?)
    }

    fn events(
        &mut self,
        path: &[&str],
        payload: Payload,
        shape: Shape,
    ) -> Result<EventsWriter, TapeError> {
        let numbers = (self.next_number(), self.clock);
        let def = tracks::events_def(numbers, path, (payload, self.wires), shape);
        self.hint(path, &def)?;
        let writer = self.writer.add_events_track(&def)?;
        self.ids.push(writer.id());
        Ok(writer)
    }
}

/// The run's events tracks.
struct Events {
    maze: EventsWriter,
    robot: EventsWriter,
    cad: EventsWriter,
    settings: EventsWriter,
    summary: EventsWriter,
    done: EventsWriter,
    phase: EventsWriter,
    status: EventsWriter,
    mode: EventsWriter,
    cell: EventsWriter,
    goal: EventsWriter,
    slipping: EventsWriter,
    wall_contact: EventsWriter,
}

impl Events {
    fn add(run: &mut Tracks<'_>) -> Result<Self, TapeError> {
        let (record, text, cell) = (Payload::Record, Payload::Text, Payload::Contract("Cell"));
        let spans = (Payload::Empty, Shape::FlaggedSpans);
        Ok(Self {
            maze: run.events(&["run", "maze"], record("record::Maze"), Shape::State)?,
            robot: run.events(&["run", "robot"], record("record::Robot"), Shape::State)?,
            cad: run.events(&["run", "cad"], record("record::Cad"), Shape::State)?,
            settings: run.events(
                &["run", "settings"],
                record("record::SolverSettings"),
                Shape::State,
            )?,
            summary: run.events(
                &["run", "summary"],
                record("record::Summary"),
                Shape::Instants,
            )?,
            done: run.events(&["run", "done"], record("record::RunEnd"), Shape::Instants)?,
            phase: run.events(
                &["solver", "phase"],
                Payload::Contract("Phase"),
                Shape::State,
            )?,
            status: run.events(&["solver", "status"], text, Shape::State)?,
            mode: run.events(
                &["drive", "mode"],
                record("record::DriveMode"),
                Shape::State,
            )?,
            cell: run.events(&["maze", "cell"], cell, Shape::Instants)?,
            goal: run.events(&["maze", "goal"], cell, Shape::Instants)?,
            slipping: run.events(&["events", "slipping"], spans.0, spans.1)?,
            wall_contact: run.events(&["events", "wall_contact"], spans.0, spans.1)?,
        })
    }
}

/// What the recorder last wrote to the tracks that change only now and then.
#[derive(Debug, Default)]
struct Last {
    /// The physics steps recorded.
    step: u64,
    phase: Option<Phase>,
    status: Option<String>,
    mode: Option<DriveMode>,
    cell: (u32, u32),
    /// Where the open slipping span starts.
    slipping: Option<Tick>,
    /// Where the open wall contact span starts.
    wall_contact: Option<Tick>,
}

/// The recorder of one run: a [`SessionObserver`] that writes what the session reports.
///
/// A write that fails stops the recording; [`finish`](Self::finish) says why.
pub struct RunRecorder {
    /// The store the run is shown in.
    store: Arc<Store>,
    writer: StoreWriter,
    /// The run's tracks the puts name: all but those kept in memory only.
    ids: Vec<TrackId>,
    /// The number of the `sim` clock in the run, and the last track number given.
    numbers: (u32, u32),
    /// The put that shows the run from its start on while it is written.
    from_start: FactRef,
    /// The `sim` clock, which the live edge is said on.
    sim: Clock,
    /// The ticks of the physics steps.
    steps: StepClock,
    /// Physics steps from one solver tick to the next.
    sensor_every: u64,
    physics: SeriesSet<PhysicsState, f32>,
    physics_flags: SeriesSet<PhysicsState, bool>,
    sensors: SeriesSet<SensorFrame, i32>,
    sensor_flags: SeriesSet<SensorFrame, bool>,
    sensor_cell: SeriesSet<SensorFrame, u8>,
    command: SeriesSet<CommandFields, i32>,
    events: Events,
    last: Last,
    failed: Option<TapeError>,
    /// The run's place on the project's axis.
    place: Placed,
}

impl RunRecorder {
    /// Begin the run of `session` in `store` with `options`, the typed tracks stating the wire versions `wires`, at
    /// tick `start`, its place on the project's axis `place`.
    fn begin(
        store: &Arc<Store>,
        session: &SimulationSession,
        (options, wires): (RunOptions, Wires),
        (start, mut place): (Tick, Placed),
    ) -> Result<Self, TapeError> {
        if session.physics_steps() != 0 {
            return Err(TapeError::Started(session.physics_steps()));
        }
        let (steps, sensor_every) = rates(session)?;
        let steps = steps.starting_at(start);
        let physics_hz = steps.physics_hz();
        let step_period = period(physics_hz, 1)?;
        let tick_period = period(physics_hz, sensor_every)?;

        let mut writer = store.begin_run(&run_record(session)?, options)?;
        place.end = start.0;
        let sim = sim_clock()?;
        let clock = writer.add_clock(&sim)?;
        let mut run = Tracks {
            writer: &mut writer,
            clock,
            start,
            number: 0,
            ids: Vec::new(),
            wires,
        };
        let physics = SeriesSet::add(&mut run, tracks::PHYSICS, step_period)?;
        let physics_flags = SeriesSet::add(&mut run, tracks::PHYSICS_FLAGS, step_period)?;
        let sensors = SeriesSet::add(&mut run, tracks::SENSORS, tick_period)?;
        let sensor_flags = SeriesSet::add(&mut run, tracks::SENSOR_FLAGS, tick_period)?;
        let sensor_cell = SeriesSet::add(&mut run, tracks::SENSOR_CELL, tick_period)?;
        let command = SeriesSet::add(&mut run, tracks::COMMAND, tick_period)?;
        let events = Events::add(&mut run)?;
        let (ids, numbers) = (run.ids, (run.clock, run.number));
        let from_start = show(store, (writer.id(), &ids), start, Tick(i64::MAX))?;
        let mut recorder = Self {
            store: Arc::clone(store),
            writer,
            ids,
            numbers,
            from_start,
            sim,
            steps,
            sensor_every,
            physics,
            physics_flags,
            sensors,
            sensor_flags,
            sensor_cell,
            command,
            events,
            last: Last::default(),
            failed: None,
            place,
        };
        recorder.start(session)?;
        Ok(recorder)
    }

    /// The run's setup, and the robot at the run's start.
    fn start(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        let zero = self.steps.start();
        let maze = MazeOwned::of(&session.maze)?.to_ww_bytes_owned()?;
        self.events.maze.push(zero, zero, 0, &maze)?;
        let robot = RobotOwned::of(&session.robot).to_ww_bytes_owned()?;
        self.events.robot.push(zero, zero, 0, &robot)?;
        let cad = CadOwned::of(&session.cad)?.to_ww_bytes_owned()?;
        self.events.cad.push(zero, zero, 0, &cad)?;
        let settings = SolverSettingsOwned::of(&session.solver_settings).to_ww_bytes_owned()?;
        self.events.settings.push(zero, zero, 0, &settings)?;
        self.physics.push(&session.state)?;
        self.physics_flags.push(&session.state)?;
        let cell = session
            .maze
            .world_to_cell(session.state.x.raw(), session.state.y.raw());
        self.events.cell.push(zero, zero, 0, &cell_bytes(cell)?)?;
        self.last.cell = cell;
        Ok(())
    }

    /// The run's id.
    pub fn id(&self) -> RunId {
        self.writer.id()
    }

    /// The store the run is written to, to read it back while it is written.
    pub fn store(&self) -> &Arc<Store> {
        &self.store
    }

    /// The ticks of the run's physics steps on the project's `sim` axis.
    pub fn steps(&self) -> StepClock {
        self.steps
    }

    /// The tick of the newest step recorded: where the run ends so far.
    pub fn newest_tick(&self) -> Tick {
        self.steps.tick_of(self.last.step)
    }

    /// Add a series of one `f32` value at `path` to the run, `rate_hz` samples a second from the run's start, kept in
    /// memory only: never written to the project file, bounded by the project's bound for such tracks
    /// ([`ProjectFile::set_memory_tracks_bound`](eventfull_store::ProjectFile::set_memory_tracks_bound)).
    ///
    /// The track is shown wherever its run is. Its writer is the caller's to drop before the run closes
    /// ([`StoppedRun::close`]): a series still written then is never finished.
    pub fn keep_series(
        &mut self,
        path: &[&str],
        rate_hz: NonZeroU32,
    ) -> Result<SeriesWriter, TapeError> {
        let (clock, number) = self.numbers;
        let number = number + 1;
        let period = period(u64::from(rate_hz.get()), 1)?;
        let def =
            tracks::series_def::<f32>((number, clock), path, 1, (period, None, Magnitude::ONE));
        let start = self.steps.start();
        let writer = self
            .writer
            .add_series_track(&def, start, None, SeriesChain::Memory)?;
        self.numbers.1 = number;
        Ok(writer)
    }

    fn tick(&mut self, t: &SolverTick<'_>) -> Result<(), TapeError> {
        if t.step != t.tick * self.sensor_every {
            return Err(TapeError::OffGrid {
                tick: t.tick,
                step: t.step,
            });
        }
        self.sensors.push(t.frame)?;
        self.sensor_flags.push(t.frame)?;
        self.sensor_cell.push(t.frame)?;
        self.command.push(&CommandFields::of(&t.reply.command))?;
        let at = self.steps.tick_of(t.step);
        if self.last.phase != Some(t.phase) {
            let phase = t.phase.to_ww_bytes_owned()?;
            self.events.phase.push(at, at, 0, &phase)?;
            self.last.phase = Some(t.phase);
        }
        if self.last.status.as_deref() != Some(t.reply.status.as_str()) {
            let status = t.reply.status.as_bytes();
            self.events.status.push(at, at, 0, status)?;
            self.last.status = Some(t.reply.status.clone());
        }
        let mode = DriveMode::of(&t.reply.command);
        if self.last.mode != Some(mode) {
            self.events
                .mode
                .push(at, at, 0, &mode.to_ww_bytes_owned()?)?;
            self.last.mode = Some(mode);
        }
        Ok(())
    }

    fn step(&mut self, s: &PhysicsStep<'_>) -> Result<(), TapeError> {
        self.physics.push(s.state)?;
        self.physics_flags.push(s.state)?;
        let at = self.steps.tick_of(s.step);
        if s.cell != self.last.cell {
            self.events.cell.push(at, at, 0, &cell_bytes(s.cell)?)?;
            self.last.cell = s.cell;
        }
        if s.goal_reached {
            self.events.goal.push(at, at, 0, &cell_bytes(s.cell)?)?;
        }
        let slipping = (s.state.is_slipping, at);
        span(
            &mut self.events.slipping,
            &mut self.last.slipping,
            slipping,
            FLAG_SLIPPING,
        )?;
        let contact = (s.state.wall_contact, at);
        span(
            &mut self.events.wall_contact,
            &mut self.last.wall_contact,
            contact,
            FLAG_WALL_CONTACT,
        )?;
        self.last.step = s.step;
        self.place.end = at.0;
        Ok(())
    }

    /// Close the run: the open spans end, the end of the run and its summary go in, the tracks are sealed. Its id.
    ///
    /// # Errors
    ///
    /// A write failed during the run or now: the run is closed as aborted, with what it holds.
    pub fn finish(self, session: &SimulationSession) -> Result<RunId, TapeError> {
        self.stop(session).close()
    }

    /// Close the run of a session that failed, for `why`, as aborted with what it holds. Its id.
    ///
    /// # Errors
    ///
    /// A write failed during the run or now.
    pub fn abort(self, why: &str) -> Result<RunId, TapeError> {
        self.stop_aborted(why).close()
    }

    /// End the run as [`finish`](Self::finish) does, but leave it open: the open spans end, the end of the run and
    /// its summary go in. The tracks kept in memory ([`keep_series`](Self::keep_series)) are finished from what it
    /// holds, then [`StoppedRun::close`] closes it.
    pub fn stop(mut self, session: &SimulationSession) -> StoppedRun {
        let ended = match self.failed.take() {
            Some(e) => Err(e),
            None => self.end(session),
        };
        StoppedRun {
            recorder: self,
            ended,
            aborted: None,
        }
    }

    /// End the run as [`abort`](Self::abort) does, for `why`, but leave it open, as [`stop`](Self::stop) does.
    pub fn stop_aborted(mut self, why: &str) -> StoppedRun {
        let ended = match self.failed.take() {
            Some(e) => Err(e),
            None => self
                .flush_series()
                .and_then(|()| self.show_own_span(Duration::ZERO)),
        };
        StoppedRun {
            recorder: self,
            ended,
            aborted: Some(why.to_owned()),
        }
    }

    /// Close the run as `how` says, every track's handle given back first.
    fn close(self, how: CloseAs<'_>) -> Result<RunId, TapeError> {
        let Self {
            mut writer,
            physics,
            physics_flags,
            sensors,
            sensor_flags,
            sensor_cell,
            command,
            events,
            ..
        } = self;
        drop((
            physics,
            physics_flags,
            sensors,
            sensor_flags,
            sensor_cell,
            command,
            events,
        ));
        Ok(writer.close(how)?.id)
    }

    /// Hand every series value held back to the writers, so readers in this process see the run up to now, and move
    /// the run's live edge ([`Store::covered`]) to the newest step. A write that fails stops the recording, as one
    /// during the run does.
    pub fn flush(&mut self) {
        self.record(Self::flush_series);
    }

    /// Why the recording stopped: the write that failed. [`finish`](Self::finish) then closes the run as aborted.
    pub fn failure(&self) -> Option<&TapeError> {
        self.failed.as_ref()
    }

    /// Hand every series value held back to the writers, then say the run is written up to the newest step: values
    /// still held back are never covered.
    fn flush_series(&mut self) -> Result<(), TapeError> {
        self.physics.flush()?;
        self.physics_flags.flush()?;
        self.sensors.flush()?;
        self.sensor_flags.flush()?;
        self.sensor_cell.flush()?;
        self.command.flush()?;
        self.writer
            .cover_to(&self.sim, self.steps.tick_of(self.last.step));
        Ok(())
    }

    /// The end of the run at the last step recorded.
    fn end(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        let at = self.steps.tick_of(self.last.step);
        let off = (false, at);
        span(
            &mut self.events.slipping,
            &mut self.last.slipping,
            off,
            FLAG_SLIPPING,
        )?;
        span(
            &mut self.events.wall_contact,
            &mut self.last.wall_contact,
            off,
            FLAG_WALL_CONTACT,
        )?;
        let why = if session.solver_completed {
            RunEnd::SolverStopped
        } else if session.is_finished() {
            RunEnd::TimeLimit
        } else {
            RunEnd::Stopped
        };
        self.events
            .done
            .push(at, at, 0, &why.to_ww_bytes_owned()?)?;
        let summary = SummaryOwned::of(&session.summary())?.to_ww_bytes_owned()?;
        self.events.summary.push(at, at, 0, &summary)?;
        self.flush_series()?;
        self.show_own_span(RUN_TAIL)
    }

    /// Show the run over its own span alone, from its start to `tail` past its last step, and take back the put from
    /// its start on: its last state ends there instead of reaching into the gap to the next run. The next run starts
    /// the run gap after it.
    fn show_own_span(&mut self, tail: Duration) -> Result<(), TapeError> {
        let last = self.newest_tick();
        let end = i64::try_from(tail.as_nanos())
            .ok()
            .and_then(|tail| last.0.checked_add(tail))
            .ok_or(TapeError::Axis(last))?;
        let shown = end.checked_add(1).ok_or(TapeError::Axis(last))?;
        let run = (self.id(), self.ids.as_slice());
        show(&self.store, run, self.steps.start(), Tick(shown))?;
        self.store.withdraw(self.from_start, &self.ids)?;
        self.place.end = end;
        Ok(())
    }

    /// Run `write` unless a write failed before; keep its failure.
    fn record(&mut self, write: impl FnOnce(&mut Self) -> Result<(), TapeError>) {
        if self.failed.is_none()
            && let Err(e) = write(self)
        {
            self.failed = Some(e);
        }
    }
}

/// A run whose end is written but which is still open ([`RunRecorder::stop`]): what it holds reads in full, for the
/// tracks kept in memory to be finished from it before it closes.
pub struct StoppedRun {
    recorder: RunRecorder,
    /// Whether its end went in: a write failed during the run or at its end, it closes as aborted.
    ended: Result<(), TapeError>,
    /// Why the session failed, for a run closed as aborted.
    aborted: Option<String>,
}

impl StoppedRun {
    /// The run's id.
    pub fn id(&self) -> RunId {
        self.recorder.id()
    }

    /// The tick of the run's last step.
    pub fn newest_tick(&self) -> Tick {
        self.recorder.newest_tick()
    }

    /// The tick the run ends at on the project's axis: [`RUN_TAIL`] past its last step once its end went in, else its
    /// last step.
    pub fn end(&self) -> Tick {
        Tick(self.recorder.place.end)
    }

    /// Close the run: as closed once its end went in, as aborted for the session's failure or a write that failed.
    /// Its id.
    ///
    /// # Errors
    ///
    /// A write failed during the run, at its end or now.
    pub fn close(self) -> Result<RunId, TapeError> {
        let Self {
            recorder,
            ended,
            aborted,
        } = self;
        match (aborted, ended) {
            (None, Ok(())) => recorder.close(CloseAs::Closed),
            (None, Err(e)) => {
                recorder.close(CloseAs::Aborted {
                    why: &e.to_string(),
                })?;
                Err(e)
            }
            (Some(why), ended) => {
                let id = recorder.close(CloseAs::Aborted { why: &why })?;
                ended.map(|()| id)
            }
        }
    }
}

impl SessionObserver for RunRecorder {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        self.record(|r| r.tick(tick));
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        self.record(|r| r.step(step));
    }
}

/// The clock of the physics steps, at a whole number of steps a second, and the physics steps from one solver tick
/// to the next.
fn rates(session: &SimulationSession) -> Result<(StepClock, u64), TapeError> {
    let rate = session.settings.physics_rate_hz();
    // the session keeps its rate at 200 Hz and up
    let clock = (rate.fract() == 0.0)
        .then(|| StepClock::new(rate as u64))
        .flatten()
        .ok_or(TapeError::PhysicsRate(rate))?;
    Ok((clock, u64::from(session.settings.sensor_every_steps())))
}

/// Show run `run` over its tracks from tick `start` to `end`, `end` excluded, on top of the runs before it: the put.
fn show(
    store: &Store,
    (run, ids): (RunId, &[TrackId]),
    start: Tick,
    end: Tick,
) -> Result<FactRef, TapeError> {
    let range = ClockSpan {
        clock: sim_clock_key(),
        span: TickSpan::new(start, end).ok_or(TapeError::Axis(start))?,
    };
    Ok(store.put(run, ids, Some(range), Aborted::Refuse)?)
}

/// Open a span at `at` when `on` turns true; push it, with `flags`, when `on` turns false.
fn span(
    track: &mut EventsWriter,
    open: &mut Option<Tick>,
    (on, at): (bool, Tick),
    flags: u32,
) -> Result<(), TapeError> {
    match (on, *open) {
        (true, None) => *open = Some(at),
        (false, Some(start)) => {
            track.push(start, at, flags, &[])?;
            *open = None;
        }
        _ => {}
    }
    Ok(())
}

/// `cell` as the contract's [`Cell`], encoded.
fn cell_bytes((col, row): (u32, u32)) -> Result<Vec<u8>, TapeError> {
    let (Ok(c), Ok(r)) = (u8::try_from(col), u8::try_from(row)) else {
        return Err(TapeError::Cell((col, row)));
    };
    Ok(Cell { col: c, row: r }.to_ww_bytes_owned()?)
}

/// Ticks of the `sim` clock from one sample to the next of a series every `steps` physics steps at `physics_hz`.
fn period(physics_hz: u64, steps: u64) -> Result<Ratio64, TapeError> {
    TICKS_PER_S
        .checked_mul(steps)
        .and_then(|ns| Ratio64::new(ns, physics_hz))
        .ok_or(TapeError::Period { physics_hz, steps })
}

/// The `sim` clock every track runs on: nanoseconds from the start of the project's first run, the same clock in every
/// run.
pub fn sim_clock() -> Result<Clock, TapeError> {
    let rate = Rate::new(Magnitude::pow10(9));
    Ok(Clock::with_tick_resolution(
        sim_clock_key(),
        ClockOrigin::RunStart,
        rate,
        "sim".to_owned(),
    )?)
}

/// The key of the `sim` clock: the same in every run, from its name alone.
fn sim_clock_key() -> ClockKey {
    let root = ww_tape::api_root_id(API_ROOT);
    ClockKey(ww_tape::clock_key(root, &[Segment::Name("sim")], 0).get())
}

/// The run's record: the producer and the solver contract's `Config` of the run.
fn run_record(session: &SimulationSession) -> Result<RunRecordOwned, TapeError> {
    let config = mm_core::contract::config(
        &session.maze,
        &session.robot,
        &session.cad,
        &session.settings,
    )?;
    Ok(RunRecordOwned {
        producer: ProducerOwned {
            id: PRODUCER.to_owned(),
            version: tracks::workspace_version("mm-tape"),
            git_sha: String::new(),
        },
        settings: Some(TypedItemOwned {
            ty: tracks::contract_type("Config", Wires::BUILT.contract),
            value: config.to_ww_bytes_owned()?,
        }),
        inputs: Vec::new(),
        covers: None,
        application: None,
        aliases: Vec::new(),
    })
}

#[cfg(test)]
mod tests;
