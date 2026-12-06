//! A run's sound kept as tracks of the run while it is recorded: the mix as heard and each part of the robot, made
//! from the tape and held in memory only, for a timeline to draw and a player to play.
//!
//! A sample goes into its track as soon as its step and the next are recorded: nothing to come changes it, the run's
//! end beep included, which rings past the last step. The kept tracks reach the run's newest step, and once the run
//! ends, its end beep after it.

use std::num::NonZeroU32;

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

/// The writers of a run's kept sound tracks.
struct Writers {
    mix: SeriesWriter,
    parts: Vec<SeriesWriter>,
}

/// Makes a run's sound as it is recorded and keeps it in tracks of the run, in memory only
/// ([`RunRecorder::keep_series`]).
pub struct SoundKeeper {
    run: RecordedRun,
    /// The sound made and kept so far: its position is past the last sample kept.
    stream: RunStream,
    writers: Writers,
    /// The samples made, before they go in.
    made: Vec<Parts>,
    /// One track's samples, before they go in.
    column: Vec<f32>,
}

impl std::fmt::Debug for SoundKeeper {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SoundKeeper")
            .field("run", &self.run.id())
            .field("kept", &self.stream.position())
            .finish_non_exhaustive()
    }
}

impl SoundKeeper {
    /// Keeps the sound of the run `recorder` records at `rate_hz` samples a second: the mix, and with `parts` each
    /// part of the robot too. Called right after the run began.
    pub fn begin(
        recorder: &mut RunRecorder,
        rate_hz: NonZeroU32,
        parts: bool,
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
        Ok(Self {
            run,
            stream,
            writers: Writers { mix, parts },
            made: Vec::new(),
            column: Vec::new(),
        })
    }

    /// Makes and keeps the sound of the steps the run holds now, up to its newest step. Called after each flush of
    /// the recorder.
    pub fn advance(&mut self) -> Result<(), SoundError> {
        self.keep()
    }

    /// Makes and keeps the rest of the sound once the run's end is written ([`RunRecorder::stop`]): its last steps and
    /// its end beep. The tracks are finished as the keeper goes, before the run closes.
    pub fn finish(mut self) -> Result<(), SoundError> {
        self.keep()
    }

    /// The run whose sound it keeps.
    pub fn run(&self) -> RunId {
        self.run.id()
    }

    /// Takes in what the run holds now, makes its sound up to there and hands it to the tracks.
    fn keep(&mut self) -> Result<(), SoundError> {
        self.run.read_on()?;
        self.stream.read_on(&self.run)?;
        let made = &mut self.made;
        made.clear();
        self.stream.read_parts(&self.run, self.stream.end(), made)?;
        if made.is_empty() {
            return Ok(());
        }
        let column = &mut self.column;
        column.clear();
        column.extend(made.iter().map(|p| p.mix));
        self.writers.mix.push_samples(column)?;
        for (writer, part) in self.writers.parts.iter_mut().zip(PART_OF) {
            column.clear();
            column.extend(made.iter().map(part));
            writer.push_samples(column)?;
        }
        Ok(())
    }
}
