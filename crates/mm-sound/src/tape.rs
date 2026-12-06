//! A tape's sound along its time axis: each run's sound where the run lies, silence between runs, as an eventfull
//! [`SoundRead`] a player reads.

use std::collections::{BTreeMap, VecDeque};
use std::num::NonZeroU16;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use eventfull_sound::{AudioInfo, SoundRead, SoundShape, SoundStream};
use eventfull_store::Store;
use mm_tape::{ReadError, RecordedRun, RunId, Tick, TickSpan};

use crate::run::{RunSound, RunStream};
use crate::synth::DEFAULT_RATE;

/// Samples of one channel made at a time.
const BLOCK_SAMPLES: usize = 1_024;
/// Runs kept open at most; the one opened longest ago is closed first, read again when asked for again.
const OPENED_MAX: usize = 8;
/// Ticks a second of the tape's `sim` clock.
const TICKS_PER_S: i128 = 1_000_000_000;

/// A run on a tape's time axis: its id and the tick it starts at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunOnTape {
    pub id: RunId,
    pub start: Tick,
}

/// The runs of a tape in the order they lie on its time axis, as its host knows them now: a run is listed once the
/// store holds its start.
pub type TapeRuns = Arc<dyn Fn() -> Vec<RunOnTape> + Send + Sync>;

/// A loudness a host turns while the sound plays, shared with the reader: 0 silent, 1 as made.
#[derive(Debug, Clone)]
pub struct Loudness(Arc<AtomicU32>);

impl Loudness {
    /// A loudness of `share`, from 0 to 1.
    pub fn new(share: f32) -> Self {
        Self(Arc::new(AtomicU32::new(share.clamp(0.0, 1.0).to_bits())))
    }

    /// Sets it to `share`, from 0 to 1: sound read from now on takes it.
    pub fn set(&self, share: f32) {
        self.0
            .store(share.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }

    /// The share of full loudness.
    pub fn get(&self) -> f32 {
        f32::from_bits(self.0.load(Ordering::Relaxed))
    }
}

/// A run read back with its sound's setup, read once.
struct Opened {
    run: RecordedRun,
    sound: RunSound,
}

/// The sound of a tape's runs along its time axis: a run's sound from its start to its last step, silence before the
/// first run and in the gap between two, the end after the last run's last step.
///
/// The sound of a run still written ends at its newest step as the store holds it now; a stream reads on as the run
/// grows. A player reads it only up to the run's live edge, where every track is written.
pub struct TapeSound {
    store: Arc<Store>,
    runs: TapeRuns,
    loudness: Loudness,
    info: AudioInfo,
    opened: BTreeMap<RunId, Opened>,
    /// The runs open, the one opened longest ago first.
    order: VecDeque<RunId>,
}

impl std::fmt::Debug for TapeSound {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TapeSound")
            .field("info", &self.info)
            .field("opened", &self.opened.keys().collect::<Vec<_>>())
            .finish_non_exhaustive()
    }
}

impl TapeSound {
    /// The sound of the runs of `store` that `runs` lists, at `loudness`.
    pub fn new(store: Arc<Store>, runs: TapeRuns, loudness: Loudness) -> Self {
        Self {
            store,
            runs,
            loudness,
            info: AudioInfo {
                rate: DEFAULT_RATE,
                channels: NonZeroU16::MIN,
                length: None,
            },
            opened: BTreeMap::new(),
            order: VecDeque::new(),
        }
    }

    /// Run `id`, opened at the first ask; at most [`OPENED_MAX`] stay open.
    fn open(&mut self, id: RunId) -> Result<&mut Opened, ReadError> {
        if !self.opened.contains_key(&id) {
            let run = RecordedRun::open(&self.store, id)?;
            let sound = RunSound::open(&run)?;
            while self.order.len() >= OPENED_MAX {
                if let Some(old) = self.order.pop_front() {
                    self.opened.remove(&old);
                }
            }
            self.order.push_back(id);
            self.opened.insert(id, Opened { run, sound });
        }
        Ok(self.opened.get_mut(&id).expect("opened above"))
    }
}

impl SoundRead for TapeSound {
    type Error = ReadError;
    type Stream<'r> = TapeStream<'r>;

    fn info(&self) -> &AudioInfo {
        &self.info
    }

    fn sound(&mut self, span: TickSpan, shape: SoundShape) -> Result<TapeStream<'_>, ReadError> {
        Ok(TapeStream {
            tape: self,
            shape,
            start: span.start(),
            samples: samples_to(shape, span.start(), span.end()),
            next: 0,
            part: Part::Find,
            mono: vec![0.0; BLOCK_SAMPLES],
        })
    }
}

/// What a stream reads now.
enum Part {
    /// Not known yet: where the next sample falls is looked up.
    Find,
    /// Silence up to sample `until` of the stream.
    Silence { until: u64 },
    /// Run `id`'s sound; past its end, silence up to the next run's start, `next` of the stream, or the end.
    Run {
        id: RunId,
        stream: Box<RunStream>,
        next: Option<u64>,
    },
    /// No sound after: the last run ended.
    End,
}

/// A tape's sound from a tick on, one channel copied to each of its shape's.
pub struct TapeStream<'r> {
    tape: &'r mut TapeSound,
    shape: SoundShape,
    /// The tick of sample 0.
    start: Tick,
    /// The samples of the span.
    samples: u64,
    /// The index of the next sample.
    next: u64,
    part: Part,
    /// One channel's samples of a run, before they are copied out.
    mono: Vec<f32>,
}

impl TapeStream<'_> {
    /// The index of the first sample at or after `t`.
    fn sample_at(&self, t: Tick) -> u64 {
        samples_to(self.shape, self.start, t)
    }

    /// What sample `self.next` falls in: before the first run, in a run, between two or after the last.
    fn find(&mut self) -> Result<Part, ReadError> {
        let runs = (self.tape.runs)();
        let Some(t) = self
            .shape
            .tick_of(self.start, i64::try_from(self.next).unwrap_or(i64::MAX))
        else {
            return Ok(Part::End);
        };
        let after = runs.partition_point(|r| r.start <= t);
        let next = runs.get(after).map(|r| self.sample_at(r.start));
        let Some(here) = after.checked_sub(1).and_then(|i| runs.get(i)) else {
            return Ok(next.map_or(Part::End, |until| Part::Silence { until }));
        };
        let rate = self.shape.rate;
        // the run's own sample at `t`, counted from its start
        let first = samples_to(
            SoundShape {
                rate,
                channels: NonZeroU16::MIN,
            },
            here.start,
            t,
        );
        let id = here.id;
        let opened = self.tape.open(id)?;
        let mut stream = Box::new(opened.sound.clone().at_rate(rate).into_stream(first));
        stream.read_on(&opened.run)?;
        Ok(Part::Run { id, stream, next })
    }

    /// Writes `n` samples of silence to `out` from sample `at`, every channel.
    fn silence(&self, out: &mut [f32], at: usize, n: usize) {
        let channels = usize::from(self.shape.channels.get());
        if let Some(slots) = out.get_mut(at * channels..(at + n) * channels) {
            slots.fill(0.0);
        }
    }
}

impl SoundStream for TapeStream<'_> {
    type Error = ReadError;

    fn shape(&self) -> SoundShape {
        self.shape
    }

    fn start(&self) -> Tick {
        self.start
    }

    fn read(&mut self, out: &mut [f32]) -> Result<usize, ReadError> {
        let channels = usize::from(self.shape.channels.get());
        let room = out.len() / channels;
        let mut done = 0;
        while done < room && self.next < self.samples {
            let left =
                (room - done).min(usize::try_from(self.samples - self.next).unwrap_or(usize::MAX));
            match &mut self.part {
                Part::Find => self.part = self.find()?,
                Part::End => break,
                &mut Part::Silence { until } => {
                    if self.next >= until {
                        self.part = Part::Find;
                        continue;
                    }
                    let n = left.min(usize::try_from(until - self.next).unwrap_or(usize::MAX));
                    self.silence(out, done, n);
                    done += n;
                    self.next += n as u64;
                }
                Part::Run { id, stream, next } => {
                    if stream.position() >= stream.end() && !stream.is_ended() {
                        let opened = self.tape.open(*id)?;
                        opened.run.read_on()?;
                        stream.read_on(&opened.run)?;
                    }
                    if stream.position() >= stream.end() {
                        match (*next, stream.is_ended()) {
                            (Some(until), _) => self.part = Part::Silence { until },
                            (None, true) => self.part = Part::End,
                            // the run holds no more yet
                            (None, false) => break,
                        }
                        continue;
                    }
                    let n = left.min(self.mono.len());
                    let mono = self.mono.get_mut(..n).expect("n is at most the block");
                    let n = stream.read(&self.tape.open(*id)?.run, mono)?;
                    let gain = self.tape.loudness.get();
                    let at = done * channels;
                    let slots = out
                        .get_mut(at..at + n * channels)
                        .expect("n is at most the room");
                    for (frame, &x) in slots.chunks_exact_mut(channels).zip(self.mono.iter()) {
                        frame.fill(gain * x);
                    }
                    done += n;
                    self.next += n as u64;
                }
            }
        }
        Ok(done * channels)
    }
}

/// The samples of `shape` from `start` before `t`: the index of the first sample at or after `t`, 0 for a `t` before
/// `start`.
fn samples_to(shape: SoundShape, start: Tick, t: Tick) -> u64 {
    let ticks = i128::from(t.0) - i128::from(start.0);
    if ticks <= 0 {
        return 0;
    }
    let n = (ticks * i128::from(shape.rate.get()) + TICKS_PER_S - 1) / TICKS_PER_S;
    u64::try_from(n).unwrap_or(u64::MAX)
}
