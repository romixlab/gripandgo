//! A recorded run's sound: its setup read once, then a stream of samples from any step on.

use std::ops::Range;

use mm_core::cad::CadModel;
use mm_core::physics::RobotProfile;
use mm_tape::{ReadError, RecordedRun, RobotAt};

use crate::controls::{Controls, Drivetrain};
use crate::synth::{Moment, SAMPLE_RATE_HZ, Synth, Voices};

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

/// A recorded run's sound: what the robot sounds like, its beeps, and how long the run is.
#[derive(Debug, Clone)]
pub struct RunSound {
    drivetrain: Drivetrain,
    voices: Voices,
    beeps: Vec<Beep>,
    /// The physics steps of the run.
    steps: Range<u64>,
    physics_hz: u64,
}

impl RunSound {
    /// The sound of `run` as it is now: a run still written sounds up to the steps it holds.
    pub fn open(run: &RecordedRun) -> Result<Self, ReadError> {
        let clock = run.clock();
        // a run's steps count from its own start, whenever on the project's clock that is
        let steps = 0..run.steps()?;
        let goals: Vec<u64> = run.goals()?.into_iter().map(|t| clock.step_at(t)).collect();
        let setup = Setup {
            robot: run.robot()?,
            cad: run.cad()?,
            physics_hz: clock.physics_hz(),
        };
        Ok(Self::new(&setup, steps, &goals, run.summary()?.is_some()))
    }

    /// The sound of `steps` of a run of `setup`, its goal arrivals at steps `goals`; `ended` where the run is over.
    pub(crate) fn new(setup: &Setup, steps: Range<u64>, goals: &[u64], ended: bool) -> Self {
        let physics_hz = setup.physics_hz;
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
        Self {
            drivetrain: Drivetrain::new(&setup.robot, &setup.cad, physics_hz),
            voices: Voices::of(&setup.robot),
            beeps,
            steps,
            physics_hz,
        }
    }

    /// The physics steps the sound covers.
    pub fn steps(&self) -> Range<u64> {
        self.steps.clone()
    }

    /// Samples a second.
    pub fn sample_rate_hz(&self) -> u32 {
        SAMPLE_RATE_HZ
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
        let n = (from_start * u128::from(SAMPLE_RATE_HZ)).div_ceil(u128::from(self.physics_hz));
        u64::try_from(n).unwrap_or(u64::MAX)
    }

    /// The sound from step `step` on, to the run's last step.
    pub fn stream(&self, step: u64) -> RunStream<'_> {
        RunStream {
            sound: self,
            synth: Synth::new(self.voices),
            next: self.sample_at(step.max(self.steps.start)),
            end: self.samples(),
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
        let rate = u128::from(SAMPLE_RATE_HZ);
        let step = u64::try_from(scaled / rate).unwrap_or(u64::MAX);
        let frac = (scaled % rate) as f32 / SAMPLE_RATE_HZ as f32;
        (self.steps.start.saturating_add(step), frac)
    }
}

/// The controls of a stretch of steps, read from the tape.
#[derive(Debug, Default)]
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

/// A run's sound from one of its steps on, read sample by sample.
#[derive(Debug)]
pub struct RunStream<'s> {
    sound: &'s RunSound,
    synth: Synth,
    /// The index of the next sample, from the run's start.
    next: u64,
    /// The index past the run's last sample.
    end: u64,
    chunk: Chunk,
    /// The step whose start the stream sounded last: a knock sounds once, at its step's first sample.
    step_heard: Option<u64>,
}

impl RunStream<'_> {
    /// The index of the next sample, from the run's start.
    pub fn position(&self) -> u64 {
        self.next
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
            let (step, frac) = self.sound.position(self.next);
            let controls = self.controls(robots, step, frac)?;
            let moment = Moment {
                controls,
                index: self.next,
                beep: self
                    .sound
                    .beep(self.next as f64 / f64::from(SAMPLE_RATE_HZ)),
            };
            *slot = self.synth.sample(&moment);
            self.next += 1;
            written += 1;
        }
        Ok(written)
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
