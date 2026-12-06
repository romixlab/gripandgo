//! A tape's sound along its time axis, as a player reads it.

use std::num::{NonZeroU16, NonZeroU32};
use std::sync::{Arc, Mutex};

use eventfull_sound::{SoundRead, SoundShape, SoundStream};
use mm_sound::{Loudness, RunOnTape, RunSound, TapeRuns, TapeSound};
use mm_tape::{RecordedRun, TapeProject, Tick, TickSpan};

use crate::{demo_session, recorded_in};

pub(crate) const RATE_HZ: u32 = 48_000;

pub(crate) fn shape(channels: u16) -> SoundShape {
    SoundShape {
        rate: NonZeroU32::new(RATE_HZ).expect("above 0"),
        channels: NonZeroU16::new(channels).expect("at least one channel"),
    }
}

/// A span from tick 0 that ends far past any run.
pub(crate) fn from_start() -> TickSpan {
    TickSpan::new(Tick(0), Tick(i64::MAX / 2)).expect("a span forward")
}

fn on_tape(run: &RecordedRun) -> RunOnTape {
    RunOnTape {
        id: run.id(),
        start: run.clock().start(),
    }
}

/// Every sample of `run`'s sound at the test's rate, one channel.
pub(crate) fn sound_of(run: &RecordedRun) -> Vec<f32> {
    let sound = RunSound::open(run)
        .expect("the run's sound")
        .at_rate(NonZeroU32::new(RATE_HZ).expect("above 0"));
    let mut out = vec![0.0; sound.samples() as usize];
    let n = sound
        .into_stream(0)
        .read(run, &mut out)
        .expect("the run reads");
    assert_eq!(n, out.len());
    out
}

/// Reads `stream` to its end, at most `max` values.
pub(crate) fn read_all(stream: &mut impl SoundStream, max: usize) -> Vec<f32> {
    let mut out = vec![0.0; max];
    let mut at = 0;
    while at < max {
        let room = out.get_mut(at..).expect("at is below max");
        let n = stream.read(room).expect("the tape reads");
        if n == 0 {
            break;
        }
        at += n;
    }
    out.truncate(at);
    out
}

/// A new live project in a folder `name` of its own: each run an id of its own, where a project in memory names a run
/// by its setup.
pub(crate) fn live_project(name: &str) -> TapeProject {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    if dir.exists() {
        std::fs::remove_dir_all(&dir).expect("an old folder goes");
    }
    std::fs::create_dir_all(&dir).expect("a folder");
    TapeProject::create_live(&dir.join("runs.wwt")).expect("a project")
}

/// The sample of `run`'s start in a sound from tick 0.
fn start_sample(run: &RecordedRun) -> usize {
    usize::try_from(run.clock().start().0 * i64::from(RATE_HZ) / 1_000_000_000)
        .expect("on the axis")
}

#[test]
fn each_run_sounds_at_its_start_with_silence_between_and_none_after() {
    let project = live_project("mm-sound-two-runs");
    let a = recorded_in(&project, 1.0, 7);
    let b = recorded_in(&project, 1.0, 8);
    let runs = vec![on_tape(&a), on_tape(&b)];
    let list: TapeRuns = Arc::new(move || runs.clone());
    let mut tape = TapeSound::new(Arc::clone(project.store()), list, Loudness::new(1.0));

    let stereo = read_all(&mut tape.sound(from_start(), shape(2)).unwrap(), 10_000_000);
    let left: Vec<f32> = stereo.iter().step_by(2).copied().collect();
    let right: Vec<f32> = stereo.iter().skip(1).step_by(2).copied().collect();
    assert_eq!(left, right, "one channel copied to both");

    let (sa, sb) = (sound_of(&a), sound_of(&b));
    let b_at = start_sample(&b);
    assert!(b_at > sa.len(), "a gap lies between the runs");
    let (first, rest) = left.split_at(sa.len());
    let (gap, second) = rest.split_at(b_at - sa.len());
    assert_eq!(first, sa, "the first run from tick 0");
    assert!(gap.iter().all(|&x| x == 0.0), "silence between");
    assert_eq!(second, sb, "the second run from its start, then the end");
}

#[test]
fn more_runs_than_stay_open_each_sound_where_they_lie_read_again() {
    let project = live_project("mm-sound-many-runs");
    let runs: Vec<RecordedRun> = (1..=10)
        .map(|seed| recorded_in(&project, 0.1, seed))
        .collect();
    let listed: Vec<RunOnTape> = runs.iter().map(on_tape).collect();
    let mut tape = TapeSound::new(
        Arc::clone(project.store()),
        Arc::new(move || listed.clone()),
        Loudness::new(1.0),
    );
    for pass in ["first", "again"] {
        let got = read_all(&mut tape.sound(from_start(), shape(1)).unwrap(), 10_000_000);
        for (k, run) in runs.iter().enumerate() {
            let want = sound_of(run);
            let at = start_sample(run);
            assert_eq!(
                got.get(at..at + want.len()),
                Some(want.as_slice()),
                "run {k}, {pass}"
            );
        }
    }
}

#[test]
fn loudness_scales_the_sound_and_a_tick_inside_a_run_starts_there() {
    let project = TapeProject::in_memory().unwrap();
    let a = recorded_in(&project, 1.0, 7);
    let runs = vec![on_tape(&a)];
    let loudness = Loudness::new(0.5);
    let mut tape = TapeSound::new(
        Arc::clone(project.store()),
        Arc::new(move || runs.clone()),
        loudness,
    );
    let half_s = TickSpan::new(Tick(500_000_000), Tick(i64::MAX / 2)).unwrap();
    let got = read_all(&mut tape.sound(half_s, shape(1)).unwrap(), 10_000_000);

    let sound = RunSound::open(&a)
        .unwrap()
        .at_rate(NonZeroU32::new(RATE_HZ).unwrap());
    let from = u64::from(RATE_HZ / 2);
    let mut there = vec![0.0; usize::try_from(sound.samples() - from).unwrap()];
    sound.into_stream(from).read(&a, &mut there).unwrap();
    let half: Vec<f32> = there.iter().map(|x| 0.5 * x).collect();
    assert_eq!(
        got, half,
        "the run's sound from its sample at the tick, at half"
    );
}

#[test]
fn a_run_still_written_reads_on_as_it_grows_as_if_read_at_once() {
    let project = TapeProject::in_memory().unwrap();
    let mut session = demo_session(1.5, 7);
    let mut recorder = project.begin(&session).unwrap();
    let runs = Arc::new(Mutex::new(vec![RunOnTape {
        id: recorder.id(),
        start: recorder.steps().start(),
    }]));
    let listed = Arc::clone(&runs);
    let list: TapeRuns = Arc::new(move || listed.lock().unwrap().clone());
    let mut tape = TapeSound::new(Arc::clone(project.store()), list, Loudness::new(1.0));

    session.advance_observed(0.5, &mut recorder).unwrap();
    recorder.flush();
    let edge = project
        .store()
        .covered(recorder.id(), mm_tape::sim_clock().unwrap().key())
        .unwrap();
    let before_edge = usize::try_from(edge.0 * i64::from(RATE_HZ) / 1_000_000_000).unwrap();

    let mut stream = tape.sound(from_start(), shape(1)).unwrap();
    let mut live = vec![0.0; before_edge];
    let mut at = 0;
    while at < before_edge {
        let (_, room) = live.split_at_mut(at);
        let n = stream.read(room).unwrap();
        assert!(
            n > 0,
            "the run holds its sound up to its live edge: {at} of {before_edge}"
        );
        at += n;
    }

    session.run_observed(false, &mut recorder).unwrap();
    let id = recorder.finish(&session).unwrap();
    let rest = read_all(&mut stream, 10_000_000);
    live.extend(rest);

    let full = sound_of(&project.read(id).unwrap());
    assert_eq!(live.len(), full.len(), "to the run's last step");
    // the end beep is known only once the run ended: up to it, the sound is the one read at once
    let beep = full.len() - RATE_HZ as usize / 4 - 1;
    assert_eq!(live.get(..beep), full.get(..beep));
}
