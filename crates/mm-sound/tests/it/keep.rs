//! A run's sound kept as tracks of the run while it is recorded.

use std::num::NonZeroU32;
use std::sync::Arc;

use eventfull_sound::SoundRead;
use eventfull_store::{MEMORY_BYTES_MIN, MemoryBound};
use mm_sound::{
    KEPT_MIX, KEPT_PARTS, KeptTail, Loudness, RunOnTape, SoundKeeper, TapeRuns, TapeSound,
};
use mm_tape::{RecordedRun, RunId, TapeProject};

use crate::demo_session;
use crate::tape::{RATE_HZ, from_start, live_project, read_all, shape, sound_of};

/// Seconds of the run each frame records.
const FRAME_S: f32 = 0.1;

fn rate() -> NonZeroU32 {
    NonZeroU32::new(RATE_HZ).expect("above 0")
}

/// The demo's run of `seconds` recorded into `project` a frame at a time, its sound kept, with its parts when `parts`;
/// `each` sees the tape after every frame.
fn kept_run(project: &TapeProject, seconds: f32, parts: bool, mut each: impl FnMut()) -> RunId {
    let mut session = demo_session(seconds, 7);
    let mut recorder = project.begin(&session).expect("recording begins");
    let mut keeper = SoundKeeper::begin(&mut recorder, rate(), parts, KeptTail::new())
        .expect("the keeper begins");
    while !session.is_finished() {
        session
            .advance_observed(FRAME_S, &mut recorder)
            .expect("the demo runs");
        recorder.flush();
        keeper.advance().expect("the keeper keeps");
        each();
    }
    let stopped = recorder.stop(&session);
    keeper.finish().expect("the keeper finishes");
    stopped.close().expect("the run closes")
}

/// Every sample run `run` keeps at `path`, and the index of the first.
fn kept(run: &RecordedRun, path: [&str; 2]) -> (u64, Vec<f32>) {
    let series = run.kept(&path.join(".")).expect("the run keeps the series");
    assert_eq!(series.rate_hz, RATE_HZ);
    let mut out = Vec::new();
    let first = run
        .kept_samples(series, 0..u64::MAX, &mut out)
        .expect("the kept samples read");
    (first, out)
}

#[test]
fn the_kept_mix_is_the_runs_sound_each_part_beside_it() {
    let project = live_project("kept-mix");
    let id = kept_run(&project, 1.5, true, || {});
    let run = project.read(id).expect("the run reads back");
    let full = sound_of(&run);
    assert_eq!(kept(&run, KEPT_MIX), (0, full.clone()), "with the end beep");
    for path in KEPT_PARTS {
        let (first, part) = kept(&run, path);
        assert_eq!((first, part.len()), (0, full.len()), "{path:?}");
    }
    let (_, motors) = kept(&run, KEPT_PARTS[0]);
    assert!(motors.iter().any(|&x| x != 0.0), "the motors whine");
}

#[test]
fn without_its_parts_a_run_keeps_the_mix_alone() {
    let project = live_project("kept-mix-alone");
    let id = kept_run(&project, 0.5, false, || {});
    let run = project.read(id).expect("the run reads back");
    assert!(run.kept(&KEPT_MIX.join(".")).is_some());
    assert!(KEPT_PARTS.iter().all(|p| run.kept(&p.join(".")).is_none()));
}

#[test]
fn a_live_run_plays_its_kept_sound_and_the_tail_not_kept_yet() {
    let project = live_project("kept-live");
    let mut session = demo_session(1.5, 7);
    let mut recorder = project.begin(&session).expect("recording begins");
    let tail = KeptTail::new();
    let mut keeper =
        SoundKeeper::begin(&mut recorder, rate(), false, tail.clone()).expect("the keeper begins");
    let on = RunOnTape {
        id: recorder.id(),
        start: recorder.steps().start(),
    };
    let list: TapeRuns = Arc::new(move || vec![on]);
    let mut tape =
        TapeSound::new(Arc::clone(project.store()), list, Loudness::new(1.0)).with_tail(tail);
    let mut stream = tape.sound(from_start(), shape(1)).expect("the tape sounds");
    let mut live = Vec::new();
    while !session.is_finished() {
        session
            .advance_observed(FRAME_S, &mut recorder)
            .expect("the demo runs");
        recorder.flush();
        keeper.advance().expect("the keeper keeps");
        // what the run holds now plays at once: the kept samples, then the tail
        live.extend(read_all(&mut stream, 10_000_000));
    }
    let stopped = recorder.stop(&session);
    keeper.finish().expect("the keeper finishes");
    let id = stopped.close().expect("the run closes");
    live.extend(read_all(&mut stream, 10_000_000));

    let run = project.read(id).expect("the run reads back");
    let full = sound_of(&run);
    assert_eq!(live.len(), full.len(), "to the run's last step");
    // the end beep is known only once the run ended: up to it, what played live is what the run keeps
    let beep = full.len() - RATE_HZ as usize / 4 - 1;
    assert_eq!(
        first_difference(
            live.get(..beep).expect("played to the beep"),
            full.get(..beep).expect("the run is past its beep"),
        ),
        None
    );
    assert_eq!(kept(&run, KEPT_MIX).1, full);
}

#[test]
fn past_the_bound_the_oldest_kept_sound_goes_and_plays_made_again() {
    let project = live_project("kept-bound");
    let bound = MemoryBound {
        bytes_max: 4 * MEMORY_BYTES_MIN,
    };
    project
        .store()
        .project()
        .set_memory_tracks_bound(bound)
        .expect("4 MiB is above the least");
    let mut held_max = 0;
    let id = kept_run(&project, 5.0, true, || {
        let held = project
            .store()
            .project()
            .memory_tracks_held()
            .expect("what is held");
        held_max = held_max.max(held.bytes);
    });
    // a track's piece being written stays: an eighth of the bound and its head
    let writing = (1 + KEPT_PARTS.len() as u64) * bound.bytes_max / 4;
    assert!(
        held_max <= bound.bytes_max + writing,
        "{held_max} bytes held"
    );
    let held = project
        .store()
        .project()
        .memory_tracks_held()
        .expect("what is held");
    assert!(held.dropped_pieces > 0, "six tracks of 5 s are past 4 MiB");

    let run = project.read(id).expect("the run reads back");
    let full = sound_of(&run);
    let (first, mix) = kept(&run, KEPT_MIX);
    assert!(first > 0, "the oldest samples went");
    let first = usize::try_from(first).expect("a short run");
    assert_eq!(
        first_difference(&mix, full.get(first..).expect("held within the run")),
        None,
        "what is held is as kept"
    );

    let on = RunOnTape {
        id,
        start: run.clock().start(),
    };
    let list: TapeRuns = Arc::new(move || vec![on]);
    let mut tape = TapeSound::new(Arc::clone(project.store()), list, Loudness::new(1.0));
    let mut stream = tape.sound(from_start(), shape(1)).expect("the tape sounds");
    let played = read_all(&mut stream, 10_000_000);
    let start = played.len() - full.len();
    assert!(
        played
            .get(..start)
            .expect("before the run")
            .iter()
            .all(|&x| x == 0.0),
        "silence before the run"
    );
    assert_eq!(
        played.get(start + first..).expect("the held part played"),
        mix.as_slice(),
        "the held part plays as kept"
    );
}

/// The index of the first sample where `a` and `b` differ, their lengths where one ends first; none for the same.
fn first_difference(a: &[f32], b: &[f32]) -> Option<(usize, usize, usize)> {
    let at = a
        .iter()
        .zip(b)
        .position(|(x, y)| x.to_bits() != y.to_bits());
    let at = at.or((a.len() != b.len()).then_some(a.len().min(b.len())))?;
    Some((at, a.len(), b.len()))
}
