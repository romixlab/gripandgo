//! A recorded run's sound, read from its tape.

mod keep;
mod tape;

use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_core::solver::SolverLink;
use mm_sound::{RunSound, SAMPLE_RATE_HZ, write_wav};
use mm_tape::{RecordedRun, TapeProject};

/// The built-in demo's run of `seconds` in a generated maze, recorded into `project`.
fn recorded(project: &TapeProject, seconds: f32) -> RecordedRun {
    recorded_in(project, seconds, 7)
}

/// The built-in demo's session of `seconds` in the maze generated from `seed`.
pub(crate) fn demo_session(seconds: f32, seed: u64) -> SimulationSession {
    let settings = SimSettings {
        max_time_s: seconds,
        ..SimSettings::default()
    };
    SimulationSession::new(
        Maze::generate_solvable(8, 8, seed),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        settings,
        SolverLink::builtin_demo().expect("the demo is built in"),
    )
    .expect("a session of the demo")
}

/// The built-in demo's session of `seconds` down a long empty corridor: it cruises straight ahead.
pub(crate) fn straight_session(seconds: f32) -> SimulationSession {
    let settings = SimSettings {
        max_time_s: seconds,
        ..SimSettings::default()
    };
    SimulationSession::new(
        Maze::empty_enclosed(2, 64),
        RobotProfile::default(),
        CadModel::default_classic_chassis(),
        settings,
        SolverLink::builtin_demo().expect("the demo is built in"),
    )
    .expect("a session of the demo")
}

/// [`recorded`] in the maze generated from `seed`.
fn recorded_in(project: &TapeProject, seconds: f32, seed: u64) -> RecordedRun {
    let mut session = demo_session(seconds, seed);
    let mut recorder = project.begin(&session).expect("recording begins");
    session
        .run_observed(false, &mut recorder)
        .expect("the demo runs");
    let id = recorder.finish(&session).expect("recording ends");
    project.read(id).expect("the run reads back")
}

fn rms(x: &[f32]) -> f64 {
    (x.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
}

#[test]
fn a_recorded_run_sounds_from_its_first_step_to_its_end_beep_past_its_last() {
    let project = TapeProject::in_memory().unwrap();
    let run = recorded(&project, 3.0);
    let sound = RunSound::open(&run).unwrap();
    let steps = run.steps().unwrap();
    assert_eq!(sound.steps(), 0..steps);
    let per_step = u64::from(SAMPLE_RATE_HZ) / run.clock().physics_hz();
    let tail = u64::from(SAMPLE_RATE_HZ) / 4;
    assert_eq!(sound.samples(), (steps - 1) * per_step + tail);

    let mut all = vec![0.0; sound.samples() as usize + 10];
    let n = sound.stream(0).read(&run, &mut all).unwrap();
    all.truncate(n);
    assert_eq!(n as u64, sound.samples());
    assert!(all.iter().all(|x| x.is_finite() && x.abs() <= 1.0));
    let driving = all.get(48_000..72_000).expect("the run's second second");
    assert!(rms(driving) > 0.005, "the robot drives: its motors whine");

    let mut again = vec![0.0; 4_800];
    let mut stream = sound.stream(0);
    stream.read(&run, &mut again).unwrap();
    assert_eq!(
        again,
        all.get(..4_800).expect("0.1 s"),
        "a run sounds the same each time"
    );
}

#[test]
fn a_run_writes_to_a_wav_file_that_reads_back() {
    let project = TapeProject::in_memory().unwrap();
    let run = recorded(&project, 1.0);
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("mm-sound-run.wav");
    let written = write_wav(&run, &path).unwrap();
    assert_eq!(written.samples, RunSound::open(&run).unwrap().samples());
    let reader = hound::WavReader::open(&path).unwrap();
    let spec = reader.spec();
    assert_eq!(
        (spec.channels, spec.sample_rate, spec.bits_per_sample),
        (1, 48_000, 16)
    );
    assert_eq!(u64::from(reader.duration()), written.samples);
    assert!(
        (written.seconds() - 1.25).abs() < 0.01,
        "the run's second and its end beep: {} s",
        written.seconds()
    );
}
