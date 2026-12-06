//! A run's sound kept as tracks of the run while it is recorded: the mix as heard and each part of the robot, made
//! from the tape and held in memory only, for a timeline to draw and a player to play.
//!
//! A sample goes into its track once nothing to come changes it: its step and the next are recorded, and, while the
//! run goes on, it lies before where the run's end beep could start. The samples made past that, up to the newest
//! step, wait in a [`KeptTail`] a live player reads from, so it plays what the track will hold. Only the end beep,
//! known once the run ends, makes the track's last 0.25 s differ from the tail heard live.

use std::collections::VecDeque;
use std::num::NonZeroU32;
use std::sync::{Arc, Mutex};

use eventfull_store::SeriesWriter;
use mm_tape::{RecordedRun, RunId, RunRecorder};

use crate::SoundError;
use crate::run::{RunSound, RunStream};
use crate::synth::Parts;

/// The path of the kept track of the sound as heard.
pub const KEPT_MIX: [&str; 2] = ["sound", "mix"];

/// The paths of the kept tracks of each part of the robot, in the order of [`Parts`]' fields after the mix.
pub const KEPT_PARTS: [[&str; 2]; 5] = [
    ["sound", "motors"],
    ["sound", "tyres"],
    ["sound", "fan"],
    ["sound", "walls"],
    ["sound", "buzzer"],
];

/// Each part of a sample, in the order of [`KEPT_PARTS`].
const PART_OF: [fn(&Parts) -> f32; 5] = [
    |p| p.motors,
    |p| p.tyres,
    |p| p.fan,
    |p| p.walls,
    |p| p.buzzer,
];

/// The samples of the mix a keeper made but has not put in its track yet, shared with a player of the live run.
#[derive(Debug, Clone, Default)]
pub struct KeptTail(Arc<Mutex<Tail>>);

/// The mix's samples of run `run` at `rate_hz` from index `first` on.
#[derive(Debug, Default)]
struct Tail {
    run: Option<RunId>,
    rate_hz: u32,
    first: u64,
    mix: Vec<f32>,
}

impl KeptTail {
    /// An empty tail.
    pub fn new() -> Self {
        Self::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Tail> {
        self.0.lock().expect("no panic holds the kept tail")
    }

    /// Copies the samples of run `run` at `rate_hz` from index `from` on into `out`: how many, 0 where the tail does
    /// not hold sample `from`.
    pub(crate) fn read(&self, (run, rate_hz): (RunId, u32), from: u64, out: &mut [f32]) -> usize {
        let tail = self.lock();
        if tail.run != Some(run) || tail.rate_hz != rate_hz || from < tail.first {
            return 0;
        }
        let at = usize::try_from(from - tail.first).unwrap_or(usize::MAX);
        let held = tail.mix.get(at..).unwrap_or_default();
        out.iter_mut().zip(held).map(|(o, &x)| *o = x).count()
    }

    /// The index past the last sample of run `run` at `rate_hz` it holds; none while it holds no run's: a player of the
    /// run waits there for more.
    pub(crate) fn end_of(&self, (run, rate_hz): (RunId, u32)) -> Option<u64> {
        let tail = self.lock();
        (tail.run == Some(run) && tail.rate_hz == rate_hz)
            .then(|| tail.first + tail.mix.len() as u64)
    }

    /// Holds the mix of `pending`, the samples of run `run` at `rate_hz` from index `first` on.
    fn set(&self, (run, rate_hz): (RunId, u32), first: u64, pending: &VecDeque<Parts>) {
        let mut tail = self.lock();
        tail.run = Some(run);
        tail.rate_hz = rate_hz;
        tail.first = first;
        tail.mix.clear();
        tail.mix.extend(pending.iter().map(|p| p.mix));
    }

    /// Holds nothing.
    fn clear(&self) {
        *self.lock() = Tail::default();
    }
}

/// The writers of a run's kept sound tracks.
struct Writers {
    mix: SeriesWriter,
    parts: Vec<SeriesWriter>,
}

/// Makes a run's sound as it is recorded and keeps it in tracks of the run, in memory only
/// ([`RunRecorder::keep_series`]).
pub struct SoundKeeper {
    run: RecordedRun,
    rate_hz: u32,
    /// The sound made so far: its position is past the last sample made.
    stream: RunStream,
    /// The sound's state at points from the last sample kept on, the first at it: the samples past it may be made
    /// again from there once the run ends.
    marks: VecDeque<RunStream>,
    /// The samples made and not kept yet, from the first not kept on.
    pending: VecDeque<Parts>,
    writers: Writers,
    tail: KeptTail,
    /// One track's samples, before they go in.
    column: Vec<f32>,
}

impl std::fmt::Debug for SoundKeeper {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SoundKeeper")
            .field("run", &self.run.id())
            .field("rate_hz", &self.rate_hz)
            .field("made", &self.stream.position())
            .field("pending", &self.pending.len())
            .finish_non_exhaustive()
    }
}

impl SoundKeeper {
    /// Keeps the sound of the run `recorder` records at `rate_hz` samples a second: the mix, and with `parts` each
    /// part of the robot too, the samples made but not kept shared in `tail`. Called right after the run began.
    pub fn begin(
        recorder: &mut RunRecorder,
        rate_hz: NonZeroU32,
        parts: bool,
        tail: KeptTail,
    ) -> Result<Self, SoundError> {
        let mix = recorder.keep_series(&KEPT_MIX, rate_hz)?;
        let parts = if parts {
            KEPT_PARTS
                .iter()
                .map(|path| recorder.keep_series(path, rate_hz))
                .collect::<Result<_, _>>()?
        } else {
            Vec::new()
        };
        let run = RecordedRun::open(recorder.store(), recorder.id())?;
        let stream = RunSound::open(&run)?.at_rate(rate_hz).into_stream(0);
        tail.set((run.id(), rate_hz.get()), 0, &VecDeque::new());
        Ok(Self {
            run,
            rate_hz: rate_hz.get(),
            marks: VecDeque::from([stream.mark()]),
            stream,
            pending: VecDeque::new(),
            writers: Writers { mix, parts },
            tail,
            column: Vec::new(),
        })
    }

    /// Makes the sound of the steps the run holds now, keeps the samples nothing to come changes and shares the rest
    /// with a live player. Called after each flush of the recorder.
    pub fn advance(&mut self) -> Result<(), SoundError> {
        self.run.read_on()?;
        self.stream.read_on(&self.run)?;
        let before = self.stream.position();
        let mut made = Vec::new();
        self.stream
            .read_parts(&self.run, self.stream.held_to(), &mut made)?;
        self.pending.extend(made);
        if self.stream.position() > before {
            self.marks.push_back(self.stream.mark());
        }
        let settled = self.stream.settled_to();
        while self.marks.get(1).is_some_and(|m| m.position() <= settled) {
            self.marks.pop_front();
        }
        let keep = self.marks.front().map_or(0, RunStream::position);
        self.keep_to(keep)?;
        self.tail
            .set((self.run.id(), self.rate_hz), keep, &self.pending);
        Ok(())
    }

    /// Makes the rest of the sound once the run's end is written ([`RunRecorder::stop`]) and keeps all of it: the
    /// samples not kept yet are made again from the last kept, with the end beep. The tracks are finished as the
    /// keeper goes, before the run closes.
    pub fn finish(mut self) -> Result<(), SoundError> {
        self.run.read_on()?;
        if let Some(from) = self.marks.pop_front() {
            self.stream = from;
            self.pending.clear();
        }
        self.stream.read_on(&self.run)?;
        let mut made = Vec::new();
        self.stream.read_parts(&self.run, u64::MAX, &mut made)?;
        self.pending.extend(made);
        // the tail is heard till the end is kept
        let kept = self.keep_to(self.stream.position());
        self.tail.clear();
        kept
    }

    /// The run whose sound it keeps.
    pub fn run(&self) -> RunId {
        self.run.id()
    }

    /// Hands the pending samples before index `to` to the tracks.
    fn keep_to(&mut self, to: u64) -> Result<(), SoundError> {
        let kept = self.stream.position() - self.pending.len() as u64;
        let n = usize::try_from(to.saturating_sub(kept))
            .unwrap_or(usize::MAX)
            .min(self.pending.len());
        if n == 0 {
            return Ok(());
        }
        let column = &mut self.column;
        column.clear();
        column.extend(self.pending.iter().take(n).map(|p| p.mix));
        self.writers.mix.push_samples(column)?;
        for (writer, part) in self.writers.parts.iter_mut().zip(PART_OF) {
            column.clear();
            column.extend(self.pending.iter().take(n).map(part));
            writer.push_samples(column)?;
        }
        self.pending.drain(..n);
        Ok(())
    }
}

impl Drop for SoundKeeper {
    /// A keeper that stops early shares no tail: a player makes the rest of the run's sound.
    fn drop(&mut self) {
        self.tail.clear();
    }
}
