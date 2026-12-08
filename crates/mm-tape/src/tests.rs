use super::*;
use crate::tracks::Wires;
use eventfull_core::TrackId;
use eventfull_store::RunReader;
use eventfull_store::describe::track_def_id;
use eventfull_store::timeline::Timeline;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::quantity::Mass;
use mm_core::record::{DriveMode, MazeOwned, RobotOwned, RunEnd, SummaryOwned};
use mm_core::sim::{RunSummary, SimSettings};
use mm_core::solver::{SettingValue, SolverLink};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::Duration;
use ww_api::prelude::DeserializeShrinkWrapOwned;
use ww_api::ww_version::WireVersion;
use ww_tape::{ItemsOwned, TrackDefOwned, TrackKindOwned};

/// Every track a run holds, by label.
const LABELS: [&str; 38] = [
    "physics.position",
    "physics.heading",
    "physics.velocity",
    "physics.yaw_rate",
    "physics.acceleration",
    "physics.wheel_travel",
    "physics.traction_use",
    "physics.lateral_g",
    "physics.slip_angle",
    "physics.flags",
    "sensors.ranges",
    "sensors.imu.yaw",
    "sensors.imu.yaw_rate",
    "sensors.imu.acceleration",
    "sensors.odometry.travel",
    "sensors.odometry.velocity",
    "sensors.odometry.position",
    "sensors.walls",
    "sensors.state",
    "sensors.odometry.cell",
    "command.steer",
    "command.speed",
    "command.yaw_rate",
    "command.wheels",
    "command.accel",
    "run.maze",
    "run.robot",
    "run.cad",
    "run.settings",
    "run.summary",
    "run.done",
    "solver.phase",
    "solver.status",
    "drive.mode",
    "maze.cell",
    "maze.goal",
    "events.slipping",
    "events.wall_contact",
];

/// A scratch folder of its own for test `name`, emptied.
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("mm_tape_{name}_{}", std::process::id()));
    std::fs::remove_dir_all(&dir).ok();
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// A file the store will not open is reported as the store's failure, never as a refused write.
#[test]
fn a_file_the_store_will_not_open_is_not_called_a_refused_write() {
    let path = scratch("not_a_project").join("not_a_project.wwt");
    std::fs::write(&path, b"not an eventfull project").unwrap();
    let err = TapeProject::open_read(&path).expect_err("not a project");
    assert!(matches!(err, TapeError::Store(_)), "{err:?}");
    assert_eq!(err.to_string(), "the eventfull store failed");
}

/// A session of the built-in demo on a small maze, `mass_kg` heavy, at most `max_time_s` long.
fn session(mass_kg: f32, max_time_s: f32) -> SimulationSession {
    let settings = SimSettings {
        max_time_s,
        ..SimSettings::default()
    };
    let robot = RobotProfile {
        mass: Mass::bounded(mass_kg),
        ..RobotProfile::default()
    };
    SimulationSession::new(
        Maze::generate_solvable(8, 8, 7),
        robot,
        CadModel::default_classic_chassis(),
        settings,
        SolverLink::builtin_demo().unwrap(),
    )
    .unwrap()
}

/// `session` run to its end and recorded into `project`: its id, summary and physics steps.
fn record(project: &TapeProject, mut session: SimulationSession) -> (RunId, RunSummary, u64) {
    let mut recorder = project.begin(&session).unwrap();
    let summary = session.run_observed(false, &mut recorder).unwrap();
    let id = recorder.finish(&session).unwrap();
    (id, summary, session.physics_steps())
}

/// The run's tracks by label, state tracks included: id and definition.
fn tracks(run: &RunReader) -> BTreeMap<String, (TrackId, TrackDefOwned)> {
    run.events
        .described()
        .tracks
        .values()
        .map(|d| (d.label.clone(), (track_def_id(d), d.clone())))
        .collect()
}

/// The samples of series `id`, every channel, and how many stretches of consecutive samples hold them.
fn samples<T: ww_tape::Sample>(run: &RunReader, id: TrackId) -> (Vec<T>, usize) {
    let read = run.chain_of(id).samples::<T>(id, None).unwrap();
    assert!(read.stopped.is_none(), "every chunk reads");
    let stretches = read.runs.len();
    (
        read.runs.into_iter().flat_map(|r| r.values).collect(),
        stretches,
    )
}

fn items(run: &RunReader, id: TrackId) -> Vec<eventfull_store::EventItem> {
    let read = run.chain_of(id).items(id, None).unwrap();
    assert!(read.stopped.is_none(), "every chunk reads");
    read.items
}

fn period(def: &TrackDefOwned) -> Ratio64 {
    match &def.kind {
        TrackKindOwned::Series(grid) => grid.period,
        _ => panic!("{} is a series", def.label),
    }
}

/// The run's tracks by label; panics on a label it lacks.
struct Tracks(BTreeMap<String, (TrackId, TrackDefOwned)>);

impl Tracks {
    fn get(&self, label: &str) -> (TrackId, TrackDefOwned) {
        self.0.get(label).cloned().expect("a track of the run")
    }
}

/// The series of a run of `steps` physics steps and `ticks` solver ticks: their periods, units and counts.
fn check_series(run: &RunReader, tracks: &Tracks, (steps, ticks): (u64, u64)) {
    let (position, def) = tracks.get("physics.position");
    assert_eq!(
        period(&def),
        Ratio64::new(1_000_000, 1).unwrap(),
        "1 ms on a ns clock"
    );
    let ItemsOwned::Numbers {
        unit: Some(unit), ..
    } = &def.items
    else {
        panic!("a unit");
    };
    assert_eq!(
        unit.path,
        "Point<MazeCorner, Fixed<Meter, One, f32, MaybeNan>>"
    );
    let (xy, stretches) = samples::<f32>(run, position);
    assert_eq!(stretches, 1, "no gap");
    assert_eq!(xy.len() as u64, 2 * (steps + 1), "the start and every step");

    let (ranges, def) = tracks.get("sensors.ranges");
    assert_eq!(period(&def), Ratio64::new(20_000_000, 1).unwrap(), "20 ms");
    assert_eq!(samples::<i32>(run, ranges).0.len() as u64, 5 * ticks);
    let (walls, _) = tracks.get("sensors.walls");
    assert_eq!(samples::<bool>(run, walls).0.len() as u64, 5 * ticks);
    let (speed, def) = tracks.get("command.speed");
    let (speeds, _) = samples::<i32>(run, speed);
    assert_eq!(speeds.len() as u64, ticks);
    assert!(speeds.contains(&650_000), "the demo cruises at 0.65 m/s");
    check_speed_reads_in_si(&def, 650_000);
}

/// The command speed's track is in m/s, a stored number worth 1 µm/s, so `stored` reads back in metres per second.
fn check_speed_reads_in_si(def: &TrackDefOwned, stored: i32) {
    let TrackKindOwned::Series(grid) = &def.kind else {
        panic!("{} is a series", def.label);
    };
    assert_eq!(
        grid.scale,
        ww_tape::Magnitude::ratio(1, 1_000_000),
        "1 µm/s a count"
    );
    let info = series_tracks()
        .into_iter()
        .find(|i| i.label == "command.speed")
        .expect("listed");
    assert_eq!((info.symbol, info.scale), ("m/s", grid.scale));
    let read = eventfull_view::series::value_text(
        ww_tape::Element::I32,
        f64::from(stored),
        grid.scale,
        info.symbol,
    );
    assert_eq!(read, "0.65 m/s");
}

/// The events of a run that ended at tick `end` after `ticks` solver ticks.
fn check_events(run: &RunReader, tracks: &Tracks, (end, ticks): (i64, u64)) {
    let (done, _) = tracks.get("run.done");
    let done = items(run, done);
    let time_limit = RunEnd::TimeLimit.to_ww_bytes_owned().unwrap();
    let last = done.first().map(|d| (d.start, d.payload.clone()));
    assert_eq!((done.len(), last), (1, Some((end, time_limit))));
    let (summary, _) = tracks.get("run.summary");
    let summary = items(run, summary).pop().expect("a summary");
    let summary = SummaryOwned::from_ww_bytes_owned(&summary.payload).unwrap();
    assert_eq!(summary.sensor_ticks, ticks);

    let (phase, _) = tracks.get("solver.phase");
    let at_start = run
        .chain_of(phase)
        .state_at(phase, Tick(0))
        .unwrap()
        .expect("a state track");
    let explore = Phase::Exploring.to_ww_bytes_owned().unwrap();
    assert_eq!(at_start.item.map(|i| i.payload), Some(explore));
    let (maze, _) = tracks.get("run.maze");
    let late = run
        .chain_of(maze)
        .state_at(maze, Tick(end))
        .unwrap()
        .expect("a state track");
    let maze = MazeOwned::from_ww_bytes_owned(&late.item.unwrap().payload).unwrap();
    assert_eq!(maze.width, 8);

    let (cells, _) = tracks.get("maze.cell");
    assert!(items(run, cells).len() > 5, "the demo drives through cells");
    let (contacts, _) = tracks.get("events.wall_contact");
    for span in items(run, contacts) {
        assert_eq!(span.flags, FLAG_WALL_CONTACT);
        assert!(span.end > span.start, "a span");
    }
}

#[test]
fn a_recorded_run_reads_back_with_every_track_at_its_exact_period() {
    let dir = scratch("read_back");
    let project = TapeProject::create(&dir.join("run.wwt")).unwrap();
    let (id, summary, steps) = record(&project, session(0.095, 20.0));
    let run = project.store().read_run(id).unwrap();
    let tracks = Tracks(tracks(&run));
    for label in LABELS {
        assert!(tracks.0.contains_key(label), "{label} is recorded");
    }
    let clocks = &run.events.described().clocks;
    let ns = Rate::new(Magnitude::pow10(9));
    assert!(
        clocks
            .values()
            .any(|c| c.label() == "sim" && c.rate() == ns)
    );
    check_series(&run, &tracks, (steps, summary.sensor_ticks));
    let end = i64::try_from(steps).unwrap() * 1_000_000;
    check_events(&run, &tracks, (end, summary.sensor_ticks));
    drop(run);
    project.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Every file under `dir`, by path, with its bytes.
fn files(dir: &Path) -> Vec<(PathBuf, Vec<u8>)> {
    let mut out = Vec::new();
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            out.extend(files(&path));
        } else {
            let bytes = std::fs::read(&path).unwrap();
            out.push((path.strip_prefix(dir).unwrap().to_owned(), bytes));
        }
    }
    out.sort();
    out
}

#[test]
fn two_recordings_of_one_run_are_the_same_bytes() {
    let dirs = [scratch("same_a"), scratch("same_b")];
    for dir in &dirs {
        let project = TapeProject::create(&dir.join("run.wwt")).unwrap();
        record(&project, session(0.095, 8.0));
        project.close().unwrap();
    }
    let (a, b) = (files(&dirs[0]), files(&dirs[1]));
    assert_ne!(a.len(), 0, "the project file at least");
    assert!(a == b, "the same run writes the same bytes");
    for dir in dirs {
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[test]
fn the_runs_of_a_sweep_line_up_by_track_id() {
    let dir = scratch("sweep");
    let path = dir.join("sweep.wwt");
    let project = TapeProject::create(&path).unwrap();
    let (light, _, _) = record(&project, session(0.06, 3.0));
    let (heavy, _, _) = record(&project, session(0.16, 3.0));
    assert_ne!(light, heavy, "each point is a run of its own");
    let ids = |id| {
        let run = project.store().read_run(id).unwrap();
        tracks(&run)
            .into_values()
            .map(|(t, _)| t)
            .collect::<Vec<_>>()
    };
    assert_eq!(ids(light), ids(heavy));
    project.close().unwrap();
    assert!(matches!(
        TapeProject::create(&path),
        Err(TapeError::Exists(_))
    ));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_session_that_stepped_is_refused() {
    let dir = scratch("stepped");
    let project = TapeProject::create(&dir.join("run.wwt")).unwrap();
    let mut sim = session(0.095, 3.0);
    sim.advance_by(0.1).unwrap();
    assert!(matches!(project.begin(&sim), Err(TapeError::Started(100))));
    project.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Drives on the spot until tick 10, then refuses to answer.
struct FaultsAtTen;

impl micromouse_sdk::MicromouseSolver for FaultsAtTen {
    fn name(&self) -> &'static str {
        "FaultsAtTen"
    }

    fn init(&mut self, _config: &mm_api::ConfigOwned) -> Result<(), mm_api::SolverFault> {
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<mm_api::ReplyOwned, mm_api::SolverFault> {
        if frame.tick == 10 {
            return Err(mm_api::SolverFault::BadAnswer);
        }
        Ok(mm_api::ReplyOwned {
            command: mm_api::Command::Twist {
                speed: mm_api::Speed::bounded(0),
                yaw_rate: mm_api::YawRate::bounded(1_000_000),
                accel: mm_api::Acceleration::bounded(1_000),
            },
            status: String::new(),
        })
    }
}

#[test]
fn a_run_the_solver_ended_is_kept_aborted_with_what_it_holds() {
    let dir = scratch("aborted");
    let project = TapeProject::create(&dir.join("run.wwt")).unwrap();
    let mut sim = SimulationSession::new(
        Maze::generate_solvable(8, 8, 7),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        SimSettings::default(),
        SolverLink::in_process(FaultsAtTen).unwrap(),
    )
    .unwrap();
    let mut recorder = project.begin(&sim).unwrap();
    let failed = sim.run_observed(false, &mut recorder).unwrap_err();
    let past_end = Tick(recorder.newest_tick().0 + 1);
    let id = recorder.abort(&failed.to_string()).unwrap();
    let state = project.store().project().state();
    assert!(
        state.runs.get(&id).is_some_and(|r| r.aborted),
        "kept as aborted"
    );
    let run = project.store().read_run(id).unwrap();
    let (position, _) = Tracks(tracks(&run)).get("physics.position");
    assert_eq!(
        samples::<f32>(&run, position).0.len(),
        2 * 201,
        "the start and 200 steps"
    );
    let timeline = project.store().timeline().unwrap();
    let whole = TickSpan::new(Tick(0), Tick(10_000_000_000)).unwrap();
    assert_eq!(
        owners(&timeline, position, whole),
        [
            (TickSpan::new(Tick(0), past_end).unwrap(), Some(id)),
            (TickSpan::new(past_end, whole.end()).unwrap(), None)
        ],
        "shown to its last step alone"
    );
    drop((run, timeline));
    project.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The values of track `def` and its items: samples times channels of a series, items of events.
fn count(run: &RunReader, id: TrackId, def: &TrackDefOwned) -> (usize, u32) {
    let TrackKindOwned::Series(grid) = &def.kind else {
        return (items(run, id).len(), 1);
    };
    let values = match &def.items {
        ItemsOwned::Numbers { element, .. }
            if *element == <bool as ww_tape::SeriesValue>::ELEMENT =>
        {
            samples::<bool>(run, id).0.len()
        }
        ItemsOwned::Numbers { element, .. }
            if *element == <u8 as ww_tape::SeriesValue>::ELEMENT =>
        {
            samples::<u8>(run, id).0.len()
        }
        ItemsOwned::Numbers { element, .. }
            if *element == <i32 as ww_tape::SeriesValue>::ELEMENT =>
        {
            samples::<i32>(run, id).0.len()
        }
        _ => samples::<f32>(run, id).0.len(),
    };
    (values, grid.channels.0)
}

/// Lists the runs of the project at `MM_TAPE_PROJECT`, each track with its count: samples of a series, items of
/// events.
#[test]
#[ignore = "reads a recording named by MM_TAPE_PROJECT"]
fn list_a_recording() {
    let path = PathBuf::from(std::env::var("MM_TAPE_PROJECT").unwrap());
    let store = Store::open_read(
        &path,
        StoreOptions::deterministic(),
        eventfull_store::Follow::OnRefresh,
    )
    .unwrap();
    let runs = store.project().state().runs.clone();
    println!("{} runs", runs.len());
    for (id, state) in runs {
        let run = store.read_run(id).unwrap();
        println!("run {id:?} aborted={}", state.aborted);
        for (label, (track, def)) in tracks(&run) {
            let (values, channels) = count(&run, track, &def);
            let per = values / channels as usize;
            println!("  {label:28} {per:>8} x {channels}");
        }
    }
}

/// The stretches of `span` on `track` and the run that owns each; None for a stretch no run owns.
fn owners(timeline: &Timeline, track: TrackId, span: TickSpan) -> Vec<(TickSpan, Option<RunId>)> {
    timeline
        .coverage(track, span)
        .unwrap()
        .into_iter()
        .map(|c| (c.span, c.owner.map(|o| o.run)))
        .collect()
}

#[test]
fn the_runs_of_a_project_lie_one_after_another_with_the_gap_between() {
    let dir = scratch("in_order");
    let gap = Duration::from_millis(750);
    let project = TapeProject::create(&dir.join("runs.wwt"))
        .unwrap()
        .with_run_gap(gap);
    assert_eq!(project.run_gap(), gap);
    let (first, _, first_steps) = record(&project, session(0.095, 8.0));
    let position = {
        let run = project.store().read_run(first).unwrap();
        tracks(&run).get("physics.position").expect("recorded").0
    };
    let ms = |n: u64| Tick(i64::try_from(n).unwrap() * 1_000_000);
    let tail = i64::try_from(RUN_TAIL.as_nanos()).unwrap();
    let first_end = Tick(ms(first_steps).0 + tail);
    assert_eq!(
        project.read(first).unwrap().end().unwrap(),
        first_end,
        "its end beep past its last step"
    );

    let mut second = session(0.12, 8.0);
    let mut recorder = project.begin(&second).unwrap();
    let start = Tick(first_end.0 + 750_000_000);
    assert_eq!(
        recorder.steps().start(),
        start,
        "the end before it, plus the gap"
    );
    second.advance_observed(1.0, &mut recorder).unwrap();
    recorder.flush();
    assert!(recorder.failure().is_none(), "every write went in");

    let timeline = project.store().timeline().unwrap();
    let whole = TickSpan::new(Tick(0), Tick(start.0 + 10_000_000_000)).unwrap();
    let span = |a: Tick, b: Tick| TickSpan::new(a, b).unwrap();
    let past_first = Tick(first_end.0 + 1);
    let newer = recorder.id();
    assert_eq!(
        owners(&timeline, position, whole),
        [
            (span(Tick(0), past_first), Some(first)),
            (span(past_first, start), None),
            (span(start, whole.end()), Some(newer))
        ],
        "the first run to its end beep's end, the gap shows no run, the second from its start on"
    );

    let merge = timeline.track(position).unwrap().series_merge().unwrap();
    let last = merge.stretches.last().and_then(|s| s.last_tick());
    let end = start.0 + i64::try_from(second.physics_steps()).unwrap() * 1_000_000;
    assert_eq!(last, Some(end), "a reader sees every step written so far");

    let id = recorder.finish(&second).unwrap();
    assert_eq!(newer, id);
    let timeline = project.store().timeline().unwrap();
    let past_end = Tick(end + tail + 1);
    assert_eq!(
        owners(&timeline, position, whole).get(2..),
        Some(
            [
                (span(start, past_end), Some(id)),
                (span(past_end, whole.end()), None)
            ]
            .as_slice()
        ),
        "once ended, the second run to its end beep's end alone"
    );
    let read = project.read(id).unwrap();
    assert_eq!(read.clock().start(), start, "the run reads its start");
    let steps: Vec<u64> = read.robots(0..1).unwrap().iter().map(|r| r.step).collect();
    assert_eq!(steps, [0], "steps count from it");
    let older = project.read(first).unwrap();
    assert_eq!(
        older.steps().unwrap(),
        first_steps + 1,
        "the first run reads whole"
    );
    assert_eq!(older.clock().start(), Tick(0));
    drop((timeline, read, older));
    let held = Arc::clone(project.store());
    assert!(matches!(project.close(), Err(TapeError::Shared)));
    drop(held);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_live_project_takes_one_setup_again_as_a_run_of_its_own() {
    let dir = scratch("live");
    let deterministic = TapeProject::create(&dir.join("same.wwt")).unwrap();
    record(&deterministic, session(0.095, 2.0));
    assert!(
        deterministic.begin(&session(0.095, 2.0)).is_err(),
        "the same setup names the same run"
    );
    deterministic.close().unwrap();

    let live = TapeProject::create_live(&dir.join("live.wwt")).unwrap();
    let (a, _, _) = record(&live, session(0.095, 2.0));
    let (b, _, _) = record(&live, session(0.095, 2.0));
    assert_ne!(a, b, "each run of a live project has an id of its own");
    live.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn the_series_tracks_listed_are_those_a_run_holds() {
    let dir = scratch("series_list");
    let project = TapeProject::create(&dir.join("run.wwt")).unwrap();
    let (id, _, _) = record(&project, session(0.095, 1.0));
    let run = project.store().read_run(id).unwrap();
    let held = tracks(&run);
    let listed = series_tracks();
    for info in &listed {
        let (_, def) = held.get(&info.label).expect("a listed track is recorded");
        let TrackKindOwned::Series(grid) = &def.kind else {
            panic!("{} is a series", info.label);
        };
        assert_eq!(
            grid.channels.0 as usize,
            info.channels.len(),
            "{}",
            info.label
        );
        assert_eq!(grid.scale, info.scale, "{}", info.label);
        assert!(
            ["", "m", "m/s", "m/s²", "rad", "rad/s", "g_n", "°"].contains(&info.symbol),
            "{}: {} is a unit without a prefix",
            info.label,
            info.symbol
        );
        let ItemsOwned::Numbers { unit, .. } = &def.items else {
            panic!("{} holds numbers", info.label);
        };
        assert!(
            unit.is_some() || info.symbol.is_empty(),
            "{} has a symbol, so a unit",
            info.label
        );
    }
    let series = held
        .values()
        .filter(|(_, d)| matches!(d.kind, TrackKindOwned::Series(_)));
    assert_eq!(series.count(), listed.len(), "every series is listed");
    drop(run);
    project.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Drives straight ahead at 0.6 m/s into the wall before it, its status the tick it is at.
struct Rams;

impl micromouse_sdk::MicromouseSolver for Rams {
    fn name(&self) -> &'static str {
        "Rams"
    }

    fn init(&mut self, _config: &mm_api::ConfigOwned) -> Result<(), mm_api::SolverFault> {
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<mm_api::ReplyOwned, mm_api::SolverFault> {
        Ok(mm_api::ReplyOwned {
            command: mm_api::Command::Twist {
                speed: mm_api::Speed::bounded(600_000),
                yaw_rate: mm_api::YawRate::bounded(0),
                accel: mm_api::Acceleration::bounded(4_000_000),
            },
            status: format!("tick {}", frame.tick / 10),
        })
    }
}

/// The robot after each physics step as a session had it, and each status line with the step it came at.
#[derive(Default)]
struct Watch {
    /// Pose, slipping, wall contact and wall hits after each step; the start first.
    robots: Vec<(mm_core::sensor::Pose, bool, bool, u32)>,
    statuses: Vec<(u64, String)>,
}

impl Watch {
    fn robot(&mut self, s: &mm_core::physics::PhysicsState) {
        let pose = mm_core::sensor::Pose {
            x_m: s.x.raw(),
            y_m: s.y.raw(),
            yaw_rad: s.yaw.get(),
        };
        self.robots
            .push((pose, s.is_slipping, s.wall_contact, s.collision_count));
    }

    /// The status in force at step `step`.
    fn status_at(&self, step: u64) -> &str {
        self.statuses
            .iter()
            .rev()
            .find(|(at, _)| *at <= step)
            .map_or("", |(_, s)| s.as_str())
    }

    /// Checks each robot `read` back against the one seen.
    fn check(&self, read: &[RobotAt]) {
        for r in read {
            let at = usize::try_from(r.step).unwrap();
            let (pose, slipping, contact, hits) = *self.robots.get(at).expect("a step seen");
            assert_eq!(r.pose, pose, "the pose of step {}", r.step);
            assert_eq!(
                (r.slipping, r.wall_contact, r.wall_hits),
                (slipping, contact, hits),
                "the flags and wall hits of step {}",
                r.step
            );
            assert_eq!(
                r.status,
                self.status_at(r.step),
                "status at step {}",
                r.step
            );
        }
    }
}

/// A recorder and what the session it observes did.
struct Seen {
    recorder: RunRecorder,
    watch: Watch,
}

impl Seen {
    /// The run of `session` recorded into `project`, and watched.
    fn begin(project: &TapeProject, session: &SimulationSession) -> Self {
        let mut watch = Watch::default();
        watch.robot(&session.state);
        Self {
            recorder: project.begin(session).unwrap(),
            watch,
        }
    }
}

impl mm_core::observe::SessionObserver for Seen {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        let status = (tick.step, tick.reply.status.clone());
        self.watch.statuses.push(status);
        self.recorder.solver_tick(tick);
    }

    fn physics_step(&mut self, step: &PhysicsStep<'_>) {
        self.watch.robot(step.state);
        self.recorder.physics_step(step);
    }
}

/// A session of `solver` on a small maze, at most `max_time_s` long.
fn session_of(solver: SolverLink, max_time_s: f32) -> SimulationSession {
    let settings = SimSettings {
        max_time_s,
        ..SimSettings::default()
    };
    SimulationSession::new(
        Maze::generate_solvable(8, 8, 7),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        settings,
        solver,
    )
    .unwrap()
}

/// Checks the trail of steps 10 to 29 of `run`, read in two parts, against `all` its robots.
fn check_trail(run: &RecordedRun, all: &[RobotAt]) {
    let mut trail = Vec::new();
    run.trail(10..20, &mut trail).unwrap();
    run.trail(20..30, &mut trail).unwrap();
    assert_eq!(trail.len(), 20);
    for (point, robot) in trail.iter().zip(all.get(10..30).expect("30 steps")) {
        assert_eq!((point.x_m, point.y_m), (robot.pose.x_m, robot.pose.y_m));
        assert_eq!(point.speed_mps.to_bits(), robot.speed_mps().to_bits());
        assert_eq!(point.slipping, robot.slipping);
    }
}

#[test]
fn every_step_reads_back_as_the_session_had_it() {
    let project = TapeProject::in_memory().unwrap();
    let mut sim = session_of(SolverLink::in_process(Rams).unwrap(), 3.0);
    let mut seen = Seen::begin(&project, &sim);
    sim.run_observed(false, &mut seen).unwrap();
    assert!(sim.state.collision_count > 0, "it ran into the wall");
    let steps = sim.physics_steps();
    let id = seen.recorder.id();
    assert_eq!(seen.recorder.finish(&sim).unwrap(), id);

    let run = RecordedRun::open(project.store(), id).unwrap();
    assert_eq!(run.steps().unwrap(), steps + 1, "the start and every step");
    let all = run.robots(0..steps + 1).unwrap();
    assert_eq!(all.len() as u64, steps + 1);
    seen.watch.check(&all);
    let one = run.robot_at(1234).unwrap();
    assert_eq!(
        Some(&one),
        all.get(1234),
        "one step reads as that step of all"
    );
    assert_eq!(run.pose_at(1234).unwrap(), one.pose);
    assert!(matches!(
        run.robot_at(steps + 1),
        Err(ReadError::Missing { .. })
    ));

    check_trail(&run, &all);
    assert_eq!(run.maze().unwrap().width, 8);
    assert_eq!(run.cad().unwrap().source_name, sim.cad.source_name);
    let summary = run.summary().unwrap().expect("the run ended");
    assert_eq!(summary.collision_count, sim.state.collision_count);
    assert_eq!(run.first_goal().unwrap(), None, "it never left the start");
    drop(run);
    project.close().unwrap();
}

#[test]
fn a_run_reads_back_while_it_is_written() {
    let dir = scratch("read_live");
    let project = TapeProject::create_live(&dir.join("runs.wwt")).unwrap();
    let mut sim = session_of(SolverLink::in_process(Rams).unwrap(), 10.0);
    let mut seen = Seen::begin(&project, &sim);
    let mut run = RecordedRun::open(project.store(), seen.recorder.id()).unwrap();
    for _ in 0..5 {
        sim.advance_observed(0.9, &mut seen).unwrap();
        seen.recorder.flush();
        run.read_on().unwrap();
        let newest = sim.physics_steps();
        assert_eq!(run.steps().unwrap(), newest + 1, "every step flushed");
        let robots = run.robots(newest - 50..newest + 1).unwrap();
        seen.watch.check(&robots);
        let last = robots.last().unwrap();
        assert_eq!(last.status, sim.last_status, "the status in force now");
    }
    assert!(sim.state.collision_count > 0, "it ran into the wall");
    let id = seen.recorder.finish(&sim).unwrap();
    run.read_on().unwrap();
    assert_eq!(
        run.steps().unwrap(),
        sim.physics_steps() + 1,
        "closed whole"
    );
    assert_eq!(run.id(), id);
    drop(run);
    project.close().unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The run's live edge is the newest physics step flushed: values still held back are not covered, and every track
/// holds data up to the edge.
#[test]
fn the_live_edge_is_the_newest_step_flushed() {
    let project = TapeProject::in_memory().unwrap();
    let mut sim = session(0.1, 10.0);
    let mut recorder = project.begin(&sim).unwrap();
    let mut run = RecordedRun::open(project.store(), recorder.id()).unwrap();
    let ms = |n: u64| Tick(i64::try_from(n).unwrap() * 1_000_000);
    assert_eq!(run.covered(), None, "nothing flushed yet");
    recorder.flush();
    assert_eq!(run.covered(), Some(ms(0)), "the start");
    for seconds in [0.5, 0.25, 0.37] {
        let before = run.covered();
        sim.advance_observed(seconds, &mut recorder).unwrap();
        assert_eq!(run.covered(), before, "held back: not covered");
        recorder.flush();
        let newest = sim.physics_steps();
        assert_eq!(run.covered(), Some(ms(newest)), "the newest step flushed");
        run.read_on().unwrap();
        assert_eq!(
            run.steps().unwrap(),
            newest + 1,
            "every step up to the edge"
        );
    }
    recorder.finish(&sim).unwrap();
    drop(run);
    project.close().unwrap();
}

#[test]
fn a_run_dropped_unfinished_ends_where_it_got_to_and_the_next_follows() {
    let project = TapeProject::in_memory()
        .unwrap()
        .with_run_gap(Duration::from_millis(250));
    let (first, _, _) = record(&project, session(0.095, 1.0));
    let first_end = project.read(first).unwrap().end().unwrap();
    let mut second = session(0.13, 1.0);
    let mut recorder = project.begin(&second).unwrap();
    assert_eq!(
        recorder.steps().start(),
        Tick(first_end.0 + 250_000_000),
        "each run after the one before"
    );
    assert!(
        matches!(project.begin(&session(0.15, 1.0)), Err(TapeError::Writing)),
        "one run of a project is written at a time"
    );
    second.advance_observed(0.2, &mut recorder).unwrap();
    let second_end = recorder.newest_tick();
    assert_eq!(second_end, recorder.steps().tick_of(second.physics_steps()));
    drop(recorder);
    let third = project.begin(&session(0.14, 1.0)).unwrap();
    assert_eq!(
        third.steps().start(),
        Tick(second_end.0 + 250_000_000),
        "a recorder dropped unfinished ends its run where it got to"
    );
}

#[test]
fn a_step_is_the_tick_the_recorder_writes_and_back() {
    let khz = StepClock::new(1000).unwrap();
    let ms = |n: i64| Tick(n * 1_000_000);
    assert_eq!(khz.tick_of(1500), ms(1500));
    assert_eq!(khz.step_at(ms(1500)), 1500);
    assert_eq!(
        khz.step_at(Tick(1_500_999_999)),
        1500,
        "the step at or before"
    );
    assert_eq!(khz.step_at(Tick(-3)), 0, "before the start: the start");
    let span = |a, b| TickSpan::new(a, b).unwrap();
    assert_eq!(khz.steps_in(span(ms(250), ms(750))), 250..751, "both ends");
    assert_eq!(khz.steps_in(span(Tick(250_000_001), ms(260))), 251..261);
    assert_eq!(khz.steps_in(TickSpan::instant(ms(5))), 5..6);
    assert_eq!(khz.steps_in(span(Tick(1), Tick(2))), 1..1, "none inside");

    let odd = StepClock::new(600).unwrap();
    assert_eq!(
        odd.tick_of(1),
        Tick(1_666_666),
        "floored, as the tape writes it"
    );
    for step in [0, 1, 2, 3, 599, 600, 601, 123_457] {
        let t = odd.tick_of(step);
        assert_eq!(odd.step_at(t), step, "step {step} at its own tick");
        assert_eq!(
            odd.step_at(Tick(t.0 - 1)),
            step.saturating_sub(1),
            "before it"
        );
    }
    assert_eq!(StepClock::new(0), None);
}

#[test]
fn a_run_later_on_the_axis_counts_its_steps_from_its_start() {
    let ms = |n: i64| Tick(n * 1_000_000);
    let span = |a, b| TickSpan::new(a, b).unwrap();
    let later = StepClock::new(1000).unwrap().starting_at(ms(5000));
    assert_eq!(later.start(), ms(5000));
    assert_eq!(later.tick_of(0), ms(5000), "step 0 at the run's start");
    assert_eq!(later.tick_of(1500), ms(6500));
    assert_eq!(later.seconds_of(1500), 1.5, "seconds from the run's start");
    assert_eq!(later.step_at(ms(6500)), 1500);
    assert_eq!(later.step_at(ms(4000)), 0, "before the run: its start");
    assert_eq!(later.steps_in(span(ms(4000), ms(5002))), 0..3);
    assert_eq!(later.steps_in(span(ms(5250), ms(5750))), 250..751);
    assert_eq!(later.steps_in(span(ms(1), ms(2))), 0..0, "before the run");
}

/// The item of setup track `label`, put at the run's start.
fn setup_item(run: &RunReader, tracks: &Tracks, label: &str) -> Vec<u8> {
    let (id, _) = tracks.get(label);
    let at = run
        .chain_of(id)
        .state_at(id, Tick(0))
        .unwrap()
        .expect("a state track");
    at.item.expect("put at the start").payload
}

#[test]
fn every_typed_track_round_trips_through_a_tape() {
    let project = TapeProject::in_memory().unwrap();
    let sim = session(0.095, 5.0);
    let (maze, robot, cad) = (sim.maze.clone(), sim.robot.clone(), sim.cad.clone());
    let (id, summary, _) = record(&project, sim);

    let read = RecordedRun::open(project.store(), id).unwrap();
    assert_eq!(read.maze().unwrap(), maze);
    assert_eq!(
        read.maze().unwrap().id.map(|i| i.to_string()).as_deref(),
        Some("g1-8x8-7"),
        "the generated maze's id"
    );
    assert_eq!(read.cad().unwrap(), cad);
    assert_eq!(read.summary().unwrap(), Some(summary));
    assert_eq!(
        read.robot().unwrap(),
        robot,
        "the profile, acoustics and all"
    );

    let run = project.store().read_run(id).unwrap();
    let tracks = Tracks(tracks(&run));
    let robot_item = setup_item(&run, &tracks, "run.robot");
    let decoded = RobotOwned::from_ww_bytes_owned(&robot_item).unwrap();
    assert_eq!(decoded, RobotOwned::of(&robot));
    assert_eq!(
        decoded.mass, robot.mass,
        "the mass in kg, as the profile has it"
    );

    let (mode, _) = tracks.get("drive.mode");
    let modes: Vec<DriveMode> = items(&run, mode)
        .iter()
        .map(|i| DriveMode::from_ww_bytes_owned(&i.payload).unwrap())
        .collect();
    assert_eq!(modes.first(), Some(&DriveMode::Vector), "the demo steers");
    let (done, _) = tracks.get("run.done");
    let done = items(&run, done).pop().expect("the end of the run");
    assert_eq!(
        RunEnd::from_ww_bytes_owned(&done.payload).unwrap(),
        RunEnd::TimeLimit
    );
}

/// Whether a run whose typed tracks state the wire versions `wires` opens.
fn opens_as(wires: Wires) -> Result<(), ReadError> {
    let project = TapeProject::in_memory().unwrap();
    let mut sim = session(0.095, 0.5);
    let mut recorder = project.begin_as(&sim, wires).unwrap();
    sim.run_observed(false, &mut recorder).unwrap();
    let id = recorder.finish(&sim).unwrap();
    RecordedRun::open(project.store(), id).map(|_| ())
}

#[test]
fn a_run_of_another_wire_line_is_refused_by_track() {
    let built = Wires::BUILT;
    let records = built.records.expect("mm-core declares its wire");
    assert!(opens_as(built).is_ok(), "this build's wire versions");
    let next_line = Wires {
        records: Some(records.next_line()),
        ..built
    };
    let refused = opens_as(next_line).unwrap_err();
    assert!(
        matches!(&refused, ReadError::WireLine { track, error }
            if track.starts_with("run.") && error.krate == "mm-core"
                && error.wire == next_line.records && error.read == Some(records)),
        "{refused:?}"
    );
    let message = refused.to_string();
    let expected = format!(
        "on wire {}: this reader reads line w{}",
        records.next_line(),
        records.line.0
    );
    assert!(
        message.starts_with("track run.") && message.ends_with(&expected),
        "{message}"
    );
    let contract = built.contract.expect("mm_api declares its wire");
    let other = Wires {
        contract: Some(contract.next_line()),
        ..built
    };
    assert!(
        matches!(opens_as(other), Err(ReadError::WireLine { error, .. }) if error.krate == "mm_api"),
        "another line of the contract"
    );
}

#[test]
fn every_revision_of_the_line_reads_and_the_writer_refuses_a_design_line() {
    let built = Wires::BUILT;
    let records = built.records.expect("mm-core declares its wire");
    for revision in [records.next_revision(), WireVersion::new(records.line.0, 0)] {
        let wires = Wires {
            records: Some(revision),
            ..built
        };
        assert!(opens_as(wires).is_ok(), "{revision} reads");
    }
    let project = TapeProject::in_memory().unwrap();
    let sim = session(0.095, 0.5);
    for contract in [Some(WireVersion::new(0, 3)), None] {
        let wires = Wires { contract, ..built };
        assert!(
            project.begin_as(&sim, wires).is_err(),
            "{contract:?}: a stored type comes from a crate on wire w1.0 or later"
        );
    }
}

/// The typed tracks and a field each must name.
const TYPED: [(&str, &str, &str); 9] = [
    ("run.maze", "record::Maze", "cell_size"),
    ("run.robot", "record::Robot", "mu_static"),
    ("run.cad", "record::Cad", "unit_yaw_inertia"),
    ("run.settings", "record::SolverSettings", "settings"),
    ("run.summary", "record::Summary", "peak_speed"),
    ("run.done", "record::RunEnd", ""),
    ("drive.mode", "record::DriveMode", ""),
    ("solver.phase", "Phase", ""),
    ("maze.cell", "Cell", "row"),
];

#[test]
fn the_runs_bundles_name_the_fields_of_every_typed_track() {
    use eventfull_view::decode::{DecoderKind, Decoders, Tooltip};
    let project = TapeProject::in_memory().unwrap();
    let (id, _, _) = record(&project, session(0.095, 2.0));
    let run = project.store().read_run(id).unwrap();
    let described = run.events.described();
    for hash in [CONTRACT_BUNDLE_HASH, RECORDS_BUNDLE_HASH] {
        assert!(
            described.bundles.contains(&hash.to_vec()),
            "the run carries it"
        );
    }
    // a reader with the run's bundles alone, no decoder of this workspace's
    let mut decoders = Decoders::default();
    for bytes in [CONTRACT_BUNDLE, RECORDS_BUNDLE] {
        decoders
            .add_bundle(bytes)
            .expect("a bundle with every definition in-line");
    }
    let tracks = Tracks(tracks(&run));
    let mut shown = BTreeMap::new();
    for (label, path, field) in TYPED {
        let (id, def) = tracks.get(label);
        let ItemsOwned::ShrinkWrap(ty) = &def.items else {
            panic!("{label} is typed: {:?}", def.items);
        };
        assert_eq!(ty.path, path);
        let decoder = decoders.for_track(&def.items);
        assert_eq!(decoder.kind(), DecoderKind::Fields, "{label}");
        let item = items(&run, id).into_iter().next().expect("an item");
        let mut tooltip = Tooltip::default();
        decoder.tooltip(&item.payload, 0, &mut tooltip);
        let names: Vec<String> = tooltip
            .items()
            .flat_map(|i| i.lines().map(|(n, _)| n.to_owned()).collect::<Vec<_>>())
            .collect();
        assert!(
            !names.iter().any(|n| n == "bytes"),
            "{label} decodes by its fields, not as bytes: {names:?}"
        );
        for (name, value) in tooltip.items().flat_map(|i| i.lines().collect::<Vec<_>>()) {
            shown.insert(format!("{label} {name}"), value.to_owned());
        }
        if !field.is_empty() {
            // a quantity shows as its stored number, `field.value`
            let named = |n: &String| {
                n == field || n.strip_prefix(field).is_some_and(|r| r.starts_with('.'))
            };
            assert!(names.iter().any(named), "{label} names {field}: {names:?}");
        }
    }
    // a quantity with its unit, in the prefix it takes, from the exact_units definitions the bundle holds in-line
    for (line, value) in [
        ("run.maze cell_size", "180.0 mm"),
        ("run.robot mass", "95.00 g"),
        ("run.robot wheel_speed_max", "3.500 m/s"),
        ("run.summary sensor_rate", "50.00 Hz"),
        ("run.summary total_sim_time", "2.000 s"),
        // standard gravities take no prefix
        ("run.summary peak_lateral_g", "0.1590 g_n"),
        // a prefix on a power unit scales by its power: 61.3e-6 m³, 740.1e-6 m²
        ("run.cad volume", "61.30 cm³"),
        ("run.cad unit_yaw_inertia", "740.1 mm²"),
        ("run.cad length", "94.00 mm"),
    ] {
        assert_eq!(shown.get(line).map(String::as_str), Some(value), "{line}");
    }
}

#[test]
fn every_typed_track_states_its_crates_wire_version() {
    let project = TapeProject::in_memory().unwrap();
    let (id, _, _) = record(&project, session(0.095, 0.5));
    let run = project.store().read_run(id).unwrap();
    let mut typed = 0;
    for (label, (_, def)) in tracks(&run) {
        let ItemsOwned::ShrinkWrap(ty) = &def.items else {
            continue;
        };
        let wire = match ty.krate.crate_id.as_str() {
            "mm_api" => mm_api::SOURCE_WIRE,
            "mm-core" => mm_core::SOURCE_WIRE,
            other => panic!("{label}: a type of {other}"),
        };
        assert!(wire.is_some(), "{label}: the crate declares its wire");
        assert_eq!(ty.wire, wire, "{label}: its crate's SOURCE_WIRE");
        typed += 1;
    }
    assert_eq!(typed, 10, "the typed tracks");
}

#[test]
fn each_lane_takes_its_family_colour_keyed_by_its_track() {
    use eventfull_core::{ColourFamily, ColourHint};
    let project = TapeProject::in_memory().unwrap();
    let (id, _, _) = record(&project, session(0.095, 0.5));
    let run = project.store().read_run(id).unwrap();
    let described = run.events.described();
    let colour = |label: &str| {
        let (id, _) = tracks(&run)
            .remove(label)
            .unwrap_or_else(|| panic!("track {label}"));
        described.hints.get(&id).and_then(|h| h.colour)
    };
    for (label, family) in [
        ("physics.position", ColourFamily::Motion),
        ("physics.velocity", ColourFamily::Motion),
        ("physics.yaw_rate", ColourFamily::Motion),
        ("sensors.ranges", ColourFamily::Sensors),
        ("sensors.imu.yaw_rate", ColourFamily::Sensors),
        ("command.speed", ColourFamily::Commands),
        ("solver.phase", ColourFamily::States),
        ("solver.status", ColourFamily::States),
        ("drive.mode", ColourFamily::States),
        ("events.slipping", ColourFamily::Faults),
        ("events.wall_contact", ColourFamily::Faults),
        ("physics.flags", ColourFamily::Faults),
    ] {
        assert_eq!(
            colour(label),
            Some(ColourHint::named(family, label)),
            "{label}"
        );
    }
    for label in ["run.maze", "maze.cell", "run.done"] {
        assert_eq!(colour(label), None, "{label} keeps the view's palette");
    }
}

#[test]
fn a_run_reads_back_the_solver_settings_it_used() {
    let project = TapeProject::in_memory().unwrap();
    let mut sim = session(0.095, 0.3);
    let used = vec![
        SettingValue {
            name: "per_cell_braking".to_owned(),
            value: "false".to_owned(),
        },
        SettingValue {
            name: "cruise_speed".to_owned(),
            value: "0.9 m/s".to_owned(),
        },
    ];
    sim.solver_settings.clone_from(&used);
    let (id, _, _) = record(&project, sim);
    let run = RecordedRun::open(project.store(), id).unwrap();
    assert_eq!(
        run.solver_settings().unwrap(),
        used,
        "the run.settings track"
    );
    assert_eq!(
        run.summary().unwrap().unwrap().solver_settings,
        used,
        "the summary read back holds them"
    );

    // another robot, for a run id of its own
    let (id, _, _) = record(&project, session(0.12, 0.3));
    let run = RecordedRun::open(project.store(), id).unwrap();
    assert!(
        run.solver_settings().unwrap().is_empty(),
        "a solver without settings"
    );
}
