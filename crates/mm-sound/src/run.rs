//! A recorded run's sound: its setup read once, then a stream of samples from any step on.

use std::num::NonZeroU32;
use std::ops::Range;

use mm_core::cad::CadModel;
use mm_core::physics::RobotProfile;
use mm_tape::{ReadError, RecordedRun, RobotAt};

use crate::controls::{Controls, Drivetrain};
use crate::synth::{DEFAULT_RATE, Moment, Parts, Synth, Voices};

/// Physics steps read from the tape at a time.
const CHUNK_STEPS: u64 = 1_024;
/// The buzzer's rise and fall, in seconds, so a beep starts and stops without a click.
const BEEP_EDGE_S: f64 = 0.003;
/// The beep as a run starts.
const START_BEEP: Beep = Beep {
    start_s: 0.0,
    length_s: 0.06,
};
/// Each of the two beeps at a goal arrival, and the gap between them.
const GOAL_BEEP_S: f64 = 0.07;
const GOAL_GAP_S: f64 = 0.05;
/// The long beep that ends a run, sounding up to its last step.
const END_BEEP_S: f64 = 0.25;

/// Reads the robot at each of a stretch of steps: a recorded run's, or a test's.
pub(crate) type Robots<'r> = dyn Fn(Range<u64>) -> Result<Vec<RobotAt>, ReadError> + 'r;

/// What a run's sound is made from besides its steps: the robot, its chassis and the physics rate.
#[derive(Debug, Clone)]
pub(crate) struct Setup {
    pub robot: RobotProfile,
    pub cad: CadModel,
    /// Physics steps a second, above 0.
    pub physics_hz: u64,
}

/// A beep of the buzzer.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Beep {
    /// Seconds from the run's start.
    start_s: f64,
    length_s: f64,
}

impl Beep {
    /// The buzzer's loudness of this beep at `t` seconds from the run's start, 0 to 1.
    fn gate(&self, t: f64) -> f32 {
        let into = t - self.start_s;
        let left = self.start_s + self.length_s - t;
        if into < 0.0 || left <= 0.0 {
            return 0.0;
        }
        (into.min(left) / BEEP_EDGE_S).min(1.0) as f32
    }
}

/// A recorded run's sound: what the robot sounds like, its beeps, how long the run is and the rate it is made at.
#[derive(Debug, Clone)]
pub struct RunSound {
    drivetrain: Drivetrain,
    voices: Voices,
    beeps: Vec<Beep>,
    /// The physics steps of the run.
    steps: Range<u64>,
    physics_hz: u64,
    /// Samples a second.
    rate_hz: NonZeroU32,
    /// The run is over: it holds every step it will.
    ended: bool,
}

impl RunSound {
    /// The sound of `run` as it is now, at [`SAMPLE_RATE_HZ`](crate::SAMPLE_RATE_HZ): a run still written sounds up to the steps it holds.
    pub fn open(run: &RecordedRun) -> Result<Self, ReadError> {
        let setup = Setup {
            robot: run.robot()?,
            cad: run.cad()?,
            physics_hz: run.clock().physics_hz(),
        };
        let (steps, goals, ended) = held(run)?;
        Ok(Self::new(&setup, steps, &goals, ended))
    }

    /// The sound of `steps` of a run of `setup`, its goal arrivals at steps `goals`; `ended` where the run is over.
    pub(crate) fn new(setup: &Setup, steps: Range<u64>, goals: &[u64], ended: bool) -> Self {
        Self {
            drivetrain: Drivetrain::new(&setup.robot, &setup.cad, setup.physics_hz),
            voices: Voices::of(&setup.robot),
            beeps: beeps(&steps, goals, ended, setup.physics_hz),
            steps,
            physics_hz: setup.physics_hz,
            rate_hz: DEFAULT_RATE,
            ended,
        }
    }

    /// The same sound made at `rate_hz` samples a second.
    #[must_use]
    pub fn at_rate(self, rate_hz: NonZeroU32) -> Self {
        Self { rate_hz, ..self }
    }

    /// The physics steps the sound covers.
    pub fn steps(&self) -> Range<u64> {
        self.steps.clone()
    }

    /// Samples a second.
    pub fn sample_rate_hz(&self) -> u32 {
        self.rate_hz.get()
    }

    /// The samples of the whole run: from its first step to its last.
    pub fn samples(&self) -> u64 {
        match self.steps.end.checked_sub(1) {
            Some(last) if last >= self.steps.start => self.sample_at(last) + 1,
            _ => 0,
        }
    }

    /// The index of the first sample at or after step `step`, from the run's start.
    pub fn sample_at(&self, step: u64) -> u64 {
        let from_start = u128::from(step.saturating_sub(self.steps.start));
        let n = (from_start * u128::from(self.rate_hz.get())).div_ceil(u128::from(self.physics_hz));
        u64::try_from(n).unwrap_or(u64::MAX)
    }

    /// The sound from step `step` on, to the run's last step.
    pub fn stream(&self, step: u64) -> RunStream {
        let first = self.sample_at(step.max(self.steps.start));
        self.clone().into_stream(first)
    }

    /// The sound from its sample `first` on, counted from the run's start, to the run's last step.
    pub fn into_stream(self, first: u64) -> RunStream {
        RunStream {
            synth: Synth::new(self.voices, self.rate_hz),
            next: first,
            end: self.samples(),
            sound: self,
            chunk: Chunk::default(),
            step_heard: None,
        }
    }

    /// The buzzer's loudness at `t` seconds from the run's start.
    fn beep(&self, t: f64) -> f32 {
        self.beeps.iter().map(|b| b.gate(t)).fold(0.0, f32::max)
    }

    /// Where sample `index` falls: the step before it and how far it is toward the next.
    fn position(&self, index: u64) -> (u64, f32) {
        let scaled = u128::from(index) * u128::from(self.physics_hz);
        let rate = u128::from(self.rate_hz.get());
        let step = u64::try_from(scaled / rate).unwrap_or(u64::MAX);
        let frac = (scaled % rate) as f32 / self.rate_hz.get() as f32;
        (self.steps.start.saturating_add(step), frac)
    }
}

/// What `run` holds now: its steps, counted from its own start, the steps of its goal arrivals, and whether it ended.
fn held(run: &RecordedRun) -> Result<(Range<u64>, Vec<u64>, bool), ReadError> {
    let clock = run.clock();
    let goals = run.goals()?.into_iter().map(|t| clock.step_at(t)).collect();
    Ok((0..run.steps()?, goals, run.summary()?.is_some()))
}

/// The beeps of a run of `steps` at `physics_hz`, its goal arrivals at steps `goals`; `ended` where the run is over.
fn beeps(steps: &Range<u64>, goals: &[u64], ended: bool, physics_hz: u64) -> Vec<Beep> {
    let seconds = |step: u64| step.saturating_sub(steps.start) as f64 / physics_hz as f64;
    let mut beeps = vec![START_BEEP];
    for &goal in goals {
        let at = seconds(goal.clamp(steps.start, steps.end));
        beeps.push(Beep {
            start_s: at,
            length_s: GOAL_BEEP_S,
        });
        beeps.push(Beep {
            start_s: at + GOAL_BEEP_S + GOAL_GAP_S,
            length_s: GOAL_BEEP_S,
        });
    }
    if ended && !steps.is_empty() {
        let end = seconds(steps.end - 1);
        beeps.push(Beep {
            start_s: (end - END_BEEP_S).max(0.0),
            length_s: END_BEEP_S,
        });
    }
    beeps
}

/// The controls of a stretch of steps, read from the tape.
#[derive(Debug, Clone, Default)]
struct Chunk {
    first: u64,
    controls: Vec<Controls>,
}

impl Chunk {
    fn get(&self, step: u64) -> Option<&Controls> {
        let i = usize::try_from(step.checked_sub(self.first)?).ok()?;
        self.controls.get(i)
    }
}

/// A run's sound from one of its steps on, read sample by sample; a run still written reads on as it grows.
#[derive(Debug, Clone)]
pub struct RunStream {
    sound: RunSound,
    synth: Synth,
    /// The index of the next sample, from the run's start.
    next: u64,
    /// The index past the run's last sample.
    end: u64,
    chunk: Chunk,
    /// The step whose start the stream sounded last: a knock sounds once, at its step's first sample.
    step_heard: Option<u64>,
}

impl RunStream {
    /// The index of the next sample, from the run's start.
    pub fn position(&self) -> u64 {
        self.next
    }

    /// The index past the last sample the run holds now, from the run's start.
    pub fn end(&self) -> u64 {
        self.end
    }

    /// The run is over: its sound ends at [`RunStream::end`], and no step comes after.
    pub fn is_ended(&self) -> bool {
        self.sound.ended
    }

    /// Takes in what `run`, the run the sound was opened on, holds now: its steps, goal arrivals and end. The run
    /// sounds on from where it was, its sources' state kept.
    pub fn read_on(&mut self, run: &RecordedRun) -> Result<(), ReadError> {
        let (steps, goals, ended) = held(run)?;
        self.sound.beeps = beeps(&steps, &goals, ended, self.sound.physics_hz);
        self.sound.steps = steps;
        self.sound.ended = ended;
        self.end = self.sound.samples();
        Ok(())
    }

    /// Fills `out` with the next samples of `run`, the run the sound was opened on: the samples written, 0 at the
    /// run's end.
    pub fn read(&mut self, run: &RecordedRun, out: &mut [f32]) -> Result<usize, ReadError> {
        self.read_from(&|steps| run.robots(steps), out)
    }

    /// Fills `out` with the next samples, the robot at each step read by `robots`.
    pub(crate) fn read_from(
        &mut self,
        robots: &Robots<'_>,
        out: &mut [f32],
    ) -> Result<usize, ReadError> {
        let mut written = 0;
        for slot in out.iter_mut() {
            if self.next >= self.end {
                break;
            }
            let moment = self.moment(robots)?;
            *slot = self.synth.sample(&moment);
            self.next += 1;
            written += 1;
        }
        Ok(written)
    }

    /// Makes the samples of `run`, the run the sound was opened on, up to index `to` or the run's end, each with
    /// what each part gives it, added to `out`. The mix is the sample [`RunStream::read`] gives.
    pub fn read_parts(
        &mut self,
        run: &RecordedRun,
        to: u64,
        out: &mut Vec<Parts>,
    ) -> Result<(), ReadError> {
        self.read_parts_from(&|steps| run.robots(steps), to, out)
    }

    /// [`RunStream::read_parts`], the robot at each step read by `robots`.
    pub(crate) fn read_parts_from(
        &mut self,
        robots: &Robots<'_>,
        to: u64,
        out: &mut Vec<Parts>,
    ) -> Result<(), ReadError> {
        let to = to.min(self.end);
        out.reserve(usize::try_from(to.saturating_sub(self.next)).unwrap_or(0));
        while self.next < to {
            let moment = self.moment(robots)?;
            out.push(self.synth.sample_parts(&moment));
            self.next += 1;
        }
        Ok(())
    }

    /// The index past the last sample the steps held now settle: its step and the one after are held, or the run
    /// ended. Up to it a sample reads the same now as once more steps came in, but for the end beep.
    pub fn held_to(&self) -> u64 {
        if self.sound.ended {
            return self.end;
        }
        let steps = &self.sound.steps;
        match steps.end.checked_sub(1) {
            Some(last) if last > steps.start => self.sound.sample_at(last),
            _ => 0,
        }
    }

    /// The index past the last sample nothing to come changes: [`RunStream::held_to`], and while the run goes on,
    /// before the earliest start of its end beep.
    pub fn settled_to(&self) -> u64 {
        let held = self.held_to();
        if self.sound.ended {
            return held;
        }
        let beep = (END_BEEP_S * f64::from(self.sound.rate_hz.get())).ceil() as u64 + 1;
        held.saturating_sub(beep)
    }

    /// The stream as it is now, to go on from here again: the steps read are left out and read again when needed.
    pub(crate) fn mark(&self) -> Self {
        Self {
            sound: self.sound.clone(),
            synth: self.synth.clone(),
            next: self.next,
            end: self.end,
            chunk: Chunk::default(),
            step_heard: self.step_heard,
        }
    }

    /// The input of the next sample: the controls there, the buzzer's loudness.
    fn moment(&mut self, robots: &Robots<'_>) -> Result<Moment, ReadError> {
        let (step, frac) = self.sound.position(self.next);
        let controls = self.controls(robots, step, frac)?;
        Ok(Moment {
            controls,
            index: self.next,
            beep: self
                .sound
                .beep(self.next as f64 / f64::from(self.sound.rate_hz.get())),
        })
    }

    /// The controls `frac` of the way from step `step` to the next, the knock of `step` at its first sample.
    fn controls(
        &mut self,
        robots: &Robots<'_>,
        step: u64,
        frac: f32,
    ) -> Result<Controls, ReadError> {
        let last = self.sound.steps.end.saturating_sub(1);
        let next = (step + 1).min(last);
        if self.chunk.get(step).is_none() || self.chunk.get(next).is_none() {
            self.read_chunk(robots, step)?;
        }
        let here = self.chunk.get(step).copied().unwrap_or_default();
        let there = self.chunk.get(next).copied().unwrap_or(here);
        let mut controls = here.lerp(&there, frac);
        if self.step_heard != Some(step) {
            self.step_heard = Some(step);
            controls.knock = here.knock;
        }
        Ok(controls)
    }

    /// Reads the controls of the steps from `step` on, with the step before for the accelerations.
    fn read_chunk(&mut self, robots: &Robots<'_>, step: u64) -> Result<(), ReadError> {
        let steps = &self.sound.steps;
        let from = step.saturating_sub(1).max(steps.start);
        let to = step.saturating_add(CHUNK_STEPS).min(steps.end);
        let robots: Vec<RobotAt> = robots(from..to)?;
        let drivetrain = &self.sound.drivetrain;
        let mut controls = Vec::with_capacity(robots.len());
        // the first step of a run has no step before: the robot stood as it is
        if let Some(first) = robots.first().filter(|_| from == step) {
            controls.push(drivetrain.controls(first, first));
        }
        controls.extend(
            robots
                .iter()
                .zip(robots.iter().skip(1))
                .map(|(before, now)| drivetrain.controls(before, now)),
        );
        self.chunk = Chunk {
            first: step,
            controls,
        };
        Ok(())
    }
}
