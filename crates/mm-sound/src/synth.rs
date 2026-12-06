//! The sources of sound and their mix: oscillators with a few harmonics and a slow jitter, filtered noise, damped
//! resonators and a small room's reverb, one sample at a time.
//!
//! Everything random is a hash of the sample's index from the run's start, and the buzzer's tone a function of the
//! time, so a run sounds the same on every render. Oscillator phases, filters and the reverb carry state from one
//! sample to the next.

use core::f64::consts::TAU;
use core::num::NonZeroU32;

use mm_core::physics::RobotProfile;

use crate::controls::Controls;

/// Samples a second of a run's sound unless it is asked for at another rate: a WAV file's rate.
pub const SAMPLE_RATE_HZ: u32 = 48_000;
/// [`SAMPLE_RATE_HZ`], as the rate a sound is made at.
pub(crate) const DEFAULT_RATE: NonZeroU32 =
    NonZeroU32::new(SAMPLE_RATE_HZ).expect("the default rate is above 0");

/// No harmonic at or above this share of the sample rate sounds: it would fold back below.
const NYQUIST_SHARE: f64 = 0.45;
/// The gear whine's harmonics, by their gain.
const MESH_HARMONICS: [f32; 3] = [1.0, 0.45, 0.2];
/// The gear whine's loudness at a motor's full current, before its level.
const MOTOR_GAIN: f32 = 0.09;
/// The share of the gear whine a turning wheel makes without current.
const MOTOR_IDLE: f32 = 0.15;
/// Below this mesh frequency the gear whine fades out: the wheels stand still.
const MESH_FADE_HZ: f32 = 40.0;
/// The PWM tone's loudness at full duty on both motors, before its level.
const PWM_GAIN: f32 = 0.012;
/// The fan's blade-pass whine and its hum at the fan's own turns, before its level.
const FAN_GAIN: f32 = 0.035;
/// The fan's air noise, before its level.
const FAN_AIR_GAIN: f32 = 0.025;
/// The cut-off of the one-pole low-pass that shapes the fan's air.
const FAN_AIR_HZ: f64 = 1_500.0;
/// Seconds the fan takes to spin up from the run's start.
const FAN_SPIN_UP_S: f64 = 0.5;
/// The tyre scrub's loudness at full slide, before its level.
const SCRUB_GAIN: f32 = 0.16;
/// The knock's loudness at full strength, before its level.
const KNOCK_GAIN: f32 = 0.5;
/// The chassis' modes a knock rings: frequency, decay time constant and gain.
const KNOCK_MODES: [(f32, f32, f32); 3] = [
    (650.0, 0.025, 1.0),
    (1_900.0, 0.012, 0.6),
    (4_300.0, 0.006, 0.35),
];
/// The buzzer's loudness, before its level.
const BUZZER_GAIN: f32 = 0.18;
/// How far each oscillator's frequency wanders, as a share of it.
const JITTER_SHARE: f64 = 0.004;
/// The rate of the jitter's random knots.
const JITTER_KNOTS_HZ: f64 = 25.0;
/// The cut-off of the smoothing of every source's loudness, so a step's change sounds as no click.
const LEVEL_SMOOTHING_HZ: f32 = 40.0;
/// The reverb's share of the mix.
const REVERB_WET: f32 = 0.14;
/// The whole mix's gain before its soft limit.
const MASTER_GAIN: f32 = 1.6;

/// The robot's sources of sound, as its acoustics set them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Voices {
    motor: f32,
    pwm: f32,
    pwm_hz: f64,
    scrub: f32,
    knock: f32,
    buzzer: f32,
    buzzer_hz: f64,
    /// The fan's blade-pass and turn frequencies and its level; none for a robot without downforce.
    fan: Option<(f64, f64, f32)>,
}

impl Voices {
    /// The voices of `robot`.
    pub(crate) fn of(robot: &RobotProfile) -> Self {
        let a = &robot.acoustics;
        let turns = f64::from(a.fan.get().max(0.0));
        let has_fan = robot.downforce.get() > 0.0 && a.fan_blades > 0 && turns > 0.0;
        Self {
            motor: a.motor_level.get().max(0.0),
            pwm: a.pwm_level.get().max(0.0),
            pwm_hz: f64::from(a.pwm.get().max(0.0)),
            scrub: a.scrub_level.get().max(0.0),
            knock: a.knock_level.get().max(0.0),
            buzzer: a.buzzer_level.get().max(0.0),
            buzzer_hz: f64::from(a.buzzer.get().max(0.0)),
            fan: has_fan.then(|| {
                (
                    turns * f64::from(a.fan_blades),
                    turns,
                    a.fan_level.get().max(0.0),
                )
            }),
        }
    }
}

/// One sample's input: the controls there, where it is and whether the buzzer sounds.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Moment {
    pub controls: Controls,
    /// The sample's index from the run's start.
    pub index: u64,
    /// The buzzer's loudness, 0 to 1.
    pub beep: f32,
}

/// One sample of the sound, and each part's share of it before the room and the limiter: the part as it goes into
/// the mix.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Parts {
    /// The sample as heard.
    pub mix: f32,
    /// Both motors: the gear whine and the PWM tone.
    pub motors: f32,
    /// The tyres' scrub.
    pub tyres: f32,
    /// The suction fan.
    pub fan: f32,
    /// The knocks of the chassis on the walls.
    pub walls: f32,
    /// The buzzer's beeps.
    pub buzzer: f32,
}

/// The sound's state from one sample to the next.
#[derive(Debug, Clone)]
pub(crate) struct Synth {
    voices: Voices,
    /// The gear whine's phase of each wheel, in turns.
    mesh_phase: [f64; 2],
    mesh_level: [f32; 2],
    pwm_phase: f64,
    pwm_level: f32,
    fan_phase: [f64; 2],
    fan_air: f32,
    scrub: Bandpass,
    scrub_level: f32,
    knock: [Resonator; 3],
    reverb: Reverb,
    smoothing: f32,
    /// The fan air's low-pass coefficient.
    air: f32,
    /// Samples a second.
    fs: f64,
}

impl Synth {
    /// A synth of `voices` at rest, `rate_hz` samples a second.
    pub(crate) fn new(voices: Voices, rate_hz: NonZeroU32) -> Self {
        let fs = f64::from(rate_hz.get());
        Self {
            voices,
            mesh_phase: [0.0; 2],
            mesh_level: [0.0; 2],
            pwm_phase: 0.0,
            pwm_level: 0.0,
            fan_phase: [0.0; 2],
            fan_air: 0.0,
            scrub: Bandpass::default(),
            scrub_level: 0.0,
            knock: KNOCK_MODES.map(|(hz, decay_s, _)| Resonator::new(hz, decay_s, fs)),
            reverb: Reverb::new(fs),
            smoothing: one_pole(f64::from(LEVEL_SMOOTHING_HZ), fs),
            air: one_pole(FAN_AIR_HZ, fs),
            fs,
        }
    }

    /// The next sample.
    pub(crate) fn sample(&mut self, m: &Moment) -> f32 {
        self.sample_parts(m).mix
    }

    /// The next sample and what each part of the robot gives it.
    pub(crate) fn sample_parts(&mut self, m: &Moment) -> Parts {
        let t = m.index as f64 / self.fs;
        let (whine, pwm) = (self.motors(m, t), self.pwm(m));
        let (fan, scrub, knock, buzzer) = (
            self.fan(m, t),
            self.scrub(m),
            self.knock(m),
            self.buzzer(m, t),
        );
        let dry = whine + pwm + fan + scrub + knock + buzzer;
        let wet = self.reverb.process(dry);
        Parts {
            mix: soft_limit(MASTER_GAIN * (dry + REVERB_WET * wet)),
            motors: MASTER_GAIN * (whine + pwm),
            tyres: MASTER_GAIN * scrub,
            fan: MASTER_GAIN * fan,
            walls: MASTER_GAIN * knock,
            buzzer: MASTER_GAIN * buzzer,
        }
    }

    /// `level` moved toward `target` by one sample's smoothing.
    fn smooth(&self, level: &mut f32, target: f32) {
        *level += (target - *level) * self.smoothing;
    }

    /// The gear whine of both wheels.
    fn motors(&mut self, m: &Moment, t: f64) -> f32 {
        let mut out = 0.0;
        let wheels = m
            .controls
            .wheels
            .iter()
            .zip(&mut self.mesh_level)
            .zip(&mut self.mesh_phase);
        for (stream, ((wheel, level), phase)) in (0u64..).zip(wheels) {
            let fade = smoothstep(wheel.mesh_hz / MESH_FADE_HZ);
            let target = self.voices.motor * MOTOR_GAIN * fade * (MOTOR_IDLE + wheel.current);
            *level += (target - *level) * self.smoothing;
            let hz = f64::from(wheel.mesh_hz) * (1.0 + JITTER_SHARE * drift(stream, t));
            let at = advance(phase, hz, self.fs);
            if *level != 0.0 {
                out += *level * harmonics(at, hz, &MESH_HARMONICS, self.fs);
            }
        }
        out
    }

    /// The PWM tone, louder at a higher duty.
    fn pwm(&mut self, m: &Moment) -> f32 {
        let [l, r] = m.controls.wheels;
        let target = self.voices.pwm * PWM_GAIN * (l.duty + r.duty);
        let mut level = self.pwm_level;
        self.smooth(&mut level, target);
        self.pwm_level = level;
        let phase = advance(&mut self.pwm_phase, self.voices.pwm_hz, self.fs);
        if level == 0.0 {
            return 0.0;
        }
        level * harmonics(phase, self.voices.pwm_hz, &[1.0], self.fs)
    }

    /// The fan's blade-pass whine, its hum and its air, spinning up from the run's start.
    fn fan(&mut self, m: &Moment, t: f64) -> f32 {
        let Some((blade_hz, turn_hz, level)) = self.voices.fan else {
            return 0.0;
        };
        let spin = (t / FAN_SPIN_UP_S).min(1.0);
        let jitter = 1.0 + JITTER_SHARE * drift(2, t);
        let blade = advance(&mut self.fan_phase[0], blade_hz * spin * jitter, self.fs);
        let turn = advance(&mut self.fan_phase[1], turn_hz * spin * jitter, self.fs);
        let tone = harmonics(blade, blade_hz, &[1.0, 0.3], self.fs)
            + 0.4 * harmonics(turn, turn_hz, &[1.0], self.fs);
        self.fan_air += (noise(m.index, 1) - self.fan_air) * self.air;
        level * spin as f32 * (FAN_GAIN * tone + FAN_AIR_GAIN * self.fan_air)
    }

    /// The tyres' scrub: band-passed noise, higher as they slide harder.
    fn scrub(&mut self, m: &Moment) -> f32 {
        let drive = m.controls.scrub;
        let mut level = self.scrub_level;
        self.smooth(&mut level, self.voices.scrub * SCRUB_GAIN * drive);
        self.scrub_level = level;
        let band = self.scrub.process(
            noise(m.index, 2),
            2_500.0 + 2_500.0 * drive.min(1.0),
            self.fs,
        );
        level * band
    }

    /// The chassis' modes, struck where a wall contact begins.
    fn knock(&mut self, m: &Moment) -> f32 {
        let strike = self.voices.knock * KNOCK_GAIN * m.controls.knock;
        self.knock
            .iter_mut()
            .zip(KNOCK_MODES)
            .map(|(mode, (_, _, gain))| mode.process(strike * gain))
            .sum()
    }

    /// The buzzer: a square-ish tone, its phase from the time, so a beep sounds the same from any start.
    fn buzzer(&self, m: &Moment, t: f64) -> f32 {
        if m.beep == 0.0 {
            return 0.0;
        }
        let phase = t * self.voices.buzzer_hz;
        let tone = harmonics(phase, self.voices.buzzer_hz, &[1.0, 0.0, 0.3], self.fs);
        self.voices.buzzer * BUZZER_GAIN * m.beep * tone
    }
}

/// `phase` moved on by one sample of `fs` a second at `hz`, wrapped to a turn; the phase before the move.
fn advance(phase: &mut f64, hz: f64, fs: f64) -> f64 {
    let now = *phase;
    *phase = (now + hz / fs).fract();
    now
}

/// The coefficient of a one-pole low-pass at `hz`, `fs` samples a second.
fn one_pole(hz: f64, fs: f64) -> f32 {
    (1.0 - libm::exp(-TAU * hz / fs)) as f32
}

/// The sum of the harmonics of a tone at `hz` at `phase` turns, each by its gain in `gains`, from the fundamental up;
/// those that would fold back at `fs` samples a second left out.
fn harmonics(phase: f64, hz: f64, gains: &[f32], fs: f64) -> f32 {
    let top = NYQUIST_SHARE * fs;
    let mut out = 0.0;
    for (k, &gain) in (1u32..).zip(gains) {
        if hz * f64::from(k) >= top {
            break;
        }
        if gain != 0.0 {
            out += gain * libm::sin(TAU * phase * f64::from(k)) as f32;
        }
    }
    out
}

/// 0 at or below 0, 1 at or above 1, a smooth step between.
fn smoothstep(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// A mix past ±1 bent back into it, nearly straight below 0.5.
fn soft_limit(x: f32) -> f32 {
    let x = x.clamp(-3.0, 3.0);
    let x2 = x * x;
    (x * (27.0 + x2) / (27.0 + 9.0 * x2)).clamp(-1.0, 1.0)
}

/// 64 random bits of `index` in stream `stream`: splitmix64.
fn hash(index: u64, stream: u64) -> u64 {
    let mut z = index ^ stream.wrapping_mul(0x9E37_79B9_7F4A_7C15).rotate_left(17);
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// White noise from -1 to 1: sample `index` of stream `stream`.
fn noise(index: u64, stream: u64) -> f32 {
    let bits = (hash(index, stream) >> 40) as u32;
    bits as f32 / (1u32 << 23) as f32 - 1.0
}

/// A slow random wander from -1 to 1 at time `t`, one for each `stream`: random knots, straight between.
fn drift(stream: u64, t: f64) -> f64 {
    let at = t * JITTER_KNOTS_HZ;
    let knot = at as u64;
    let knot_value = |k: u64| f64::from(noise(k, 100 + stream));
    let (a, b) = (knot_value(knot), knot_value(knot + 1));
    a + (b - a) * at.fract()
}

/// A band-pass filter: a state-variable filter of fixed damping, its centre set each sample.
#[derive(Debug, Clone, Copy, Default)]
struct Bandpass {
    low: f32,
    band: f32,
}

impl Bandpass {
    /// Damping: about a Q of 1.2.
    const DAMPING: f32 = 0.8;

    fn process(&mut self, x: f32, centre_hz: f32, fs: f64) -> f32 {
        let f = 2.0 * libm::sinf(core::f32::consts::PI * centre_hz / fs as f32);
        let high = x - self.low - Self::DAMPING * self.band;
        self.band += f * high;
        self.low += f * self.band;
        self.band
    }
}

/// A damped resonator: a two-pole filter that rings at its frequency after a strike, its peak the strike's size.
#[derive(Debug, Clone, Copy)]
struct Resonator {
    a1: f32,
    a2: f32,
    gain: f32,
    y1: f32,
    y2: f32,
}

impl Resonator {
    fn new(hz: f32, decay_s: f32, fs: f64) -> Self {
        let w = TAU * f64::from(hz) / fs;
        let r = libm::exp(-1.0 / (f64::from(decay_s) * fs));
        Self {
            a1: (2.0 * r * libm::cos(w)) as f32,
            a2: (-r * r) as f32,
            gain: libm::sin(w) as f32,
            y1: 0.0,
            y2: 0.0,
        }
    }

    fn process(&mut self, x: f32) -> f32 {
        let y = self.gain * x + self.a1 * self.y1 + self.a2 * self.y2;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// A small room's reverb: four damped feedback combs in parallel, then two all-passes (Schroeder).
#[derive(Debug, Clone)]
struct Reverb {
    combs: [Delay; 4],
    comb_damp: [f32; 4],
    allpasses: [Delay; 2],
}

impl Reverb {
    /// The combs' delays, in seconds: a room a few metres across.
    const COMB_S: [f32; 4] = [0.0113, 0.0137, 0.0151, 0.0169];
    /// The combs' feedback: about a 0.3 s decay.
    const COMB_FEEDBACK: f32 = 0.72;
    /// The share of the high end each comb's feedback loses.
    const COMB_DAMPING: f32 = 0.3;
    const ALLPASS_S: [f32; 2] = [0.005, 0.0017];
    const ALLPASS_GAIN: f32 = 0.5;

    fn new(fs: f64) -> Self {
        Self {
            combs: Self::COMB_S.map(|s| Delay::of_seconds(s, fs)),
            comb_damp: [0.0; 4],
            allpasses: Self::ALLPASS_S.map(|s| Delay::of_seconds(s, fs)),
        }
    }

    fn process(&mut self, x: f32) -> f32 {
        let mut sum = 0.0;
        for (comb, damp) in self.combs.iter_mut().zip(&mut self.comb_damp) {
            let out = comb.read();
            *damp += (out - *damp) * (1.0 - Self::COMB_DAMPING);
            comb.write(x + *damp * Self::COMB_FEEDBACK);
            sum += out;
        }
        let mut y = sum / 4.0;
        for allpass in &mut self.allpasses {
            let delayed = allpass.read();
            let into = y + Self::ALLPASS_GAIN * delayed;
            allpass.write(into);
            y = delayed - Self::ALLPASS_GAIN * into;
        }
        y
    }
}

/// A delay line of whole samples.
#[derive(Debug, Clone)]
struct Delay {
    line: Vec<f32>,
    at: usize,
}

impl Delay {
    fn of_seconds(s: f32, fs: f64) -> Self {
        let len = ((s * fs as f32) as usize).max(1);
        Self {
            line: vec![0.0; len],
            at: 0,
        }
    }

    /// The sample written a line's length ago.
    fn read(&self) -> f32 {
        self.line.get(self.at).copied().unwrap_or(0.0)
    }

    /// Writes the next sample, over the oldest.
    fn write(&mut self, x: f32) {
        if let Some(slot) = self.line.get_mut(self.at) {
            *slot = x;
        }
        self.at = (self.at + 1) % self.line.len();
    }
}
