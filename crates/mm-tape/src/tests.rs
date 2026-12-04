use super::*;
use eventfull_core::TrackId;
use eventfull_store::RunReader;
use eventfull_store::describe::track_def_id;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::quantity::Mass;
use mm_core::sim::{RunSummary, SimSettings};
use mm_core::solver::SolverLink;
use std::collections::BTreeMap;
use std::path::PathBuf;
use ww_tape::{ItemsOwned, TrackDefOwned, TrackKindOwned};

/// Every track a run holds, by label.
const LABELS: [&str; 35] = [
    "physics.position",
    "physics.heading",
    "physics.velocity",
    "physics.yaw_rate",
    "physics.acceleration",
    "physics.wheel_travel",
    "physics.traction_use",
    "physics.lateral_g",
    "physics.slip_angle",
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
    let last = done.first().map(|d| (d.start, d.payload.as_slice()));
    assert_eq!((done.len(), last), (1, Some((end, &b"the time limit"[..]))));
    let (summary, _) = tracks.get("run.summary");
    let summary = items(run, summary).pop().expect("a summary");
    let summary: RunSummary = serde_json::from_slice(&summary.payload).unwrap();
    assert_eq!(summary.sensor_ticks, ticks);

    let (phase, _) = tracks.get("solver.phase");
    let at_start = run.chain_of(phase).state_at(phase, Tick(0)).unwrap();
    let explore = Phase::Exploring.to_ww_bytes_owned().unwrap();
    assert_eq!(at_start.item.map(|i| i.payload), Some(explore));
    let (maze, _) = tracks.get("run.maze");
    let late = run.chain_of(maze).state_at(maze, Tick(end)).unwrap();
    let maze: Maze = serde_json::from_slice(&late.item.unwrap().payload).unwrap();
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
    drop(run);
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

#[test]
fn a_run_shows_from_its_start_over_the_runs_before_it_while_it_is_written() {
    let dir = scratch("shown");
    let project = TapeProject::create(&dir.join("runs.wwt")).unwrap();
    let (first, _, _) = record(&project, session(0.095, 8.0));
    let position = {
        let run = project.store().read_run(first).unwrap();
        tracks(&run).get("physics.position").expect("recorded").0
    };

    let mut second = session(0.12, 8.0);
    let mut recorder = project.begin(&second).unwrap();
    second.advance_observed(1.0, &mut recorder).unwrap();
    recorder.flush();
    assert!(recorder.failure().is_none(), "every write went in");

    let timeline = project.store().timeline().unwrap();
    let whole = TickSpan::new(Tick(0), Tick(10_000_000_000)).unwrap();
    let owners: Vec<RunId> = timeline
        .coverage(position, whole)
        .unwrap()
        .into_iter()
        .map(|c| c.owner.expect("the newest run reaches every tick").run)
        .collect();
    let &[owner] = owners.as_slice() else {
        panic!("one run owns the whole range, not {owners:?}");
    };
    assert_ne!(owner, first, "the first run's longer tail is hidden");

    let merge = timeline.track(position).unwrap().series_merge().unwrap();
    let last = merge.stretches.last().and_then(|s| s.last_tick());
    let end = i64::try_from(second.physics_steps()).unwrap() * 1_000_000;
    assert_eq!(last, Some(end), "a reader sees every step written so far");

    let id = recorder.finish(&second).unwrap();
    assert_eq!(owner, id);
    drop(timeline);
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
            ["", "m", "m/s", "m/s²", "rad", "rad/s", "g", "°"].contains(&info.symbol),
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
