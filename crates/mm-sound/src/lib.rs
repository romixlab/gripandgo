//! The robot's sound, synthesized from a recorded run: no samples, each source driven by what the physics recorded.
//!
//! | Source | Driven by |
//! |---|---|
//! | Gear whine of each motor | The wheel's speed sets the gear-mesh frequency (its turns a second times the spur gear's teeth, the motor's turns times the pinion's); the motor's current, from the body's acceleration and yaw acceleration, its loudness |
//! | PWM tone | The robot's PWM frequency, louder at a higher duty |
//! | Suction fan | Its blade-pass whine, hum and air, spinning up from the run's start; only a robot with downforce has one |
//! | Tyre scrub | Band-passed noise while the tyres slide, stronger at a larger slip angle and sideways speed |
//! | Wall knock | A damped resonator of three modes, struck where a wall contact begins, harder at a faster impact |
//! | Buzzer | A beep at the run's start, two at each goal arrival, a long one ending the run |
//!
//! The 1 kHz controls are interpolated to the sound's rate, [`SAMPLE_RATE_HZ`] unless asked for another, mixed, and put through a small room's reverb. The
//! robot profile's `[acoustics]` table sets the gears, frequencies and a level per source (`record::Acoustics`).
//!
//! [`RunSound`] reads a run's setup; [`RunSound::stream`] gives its samples from any step on, at any rate, and reads on
//! as a run still written grows. [`write_wav`] writes a whole run to a WAV file. [`TapeSound`] is the sound of a
//! tape's runs along its time axis for an eventfull player, silence between runs. A run's steps count from its own
//! start, so a run laid after others sounds the same.

mod controls;
mod keep;
mod run;
mod synth;
mod tape;
mod wav;

#[cfg(test)]
mod tests;

pub use keep::{KEPT_MIX, KEPT_PARTS, KeptTail, SoundKeeper};
pub use run::{RunSound, RunStream};
pub use synth::{Parts, SAMPLE_RATE_HZ};
pub use tape::{Loudness, RunOnTape, TapeRuns, TapeSound, TapeStream};
pub use wav::{WavWritten, write_wav};

use eventfull_store::StoreError;
use mm_tape::{ReadError, TapeError};

/// Why a run's sound could not be made or written.
#[derive(Debug)]
pub enum SoundError {
    /// The run could not be read.
    Read(ReadError),
    /// The WAV file could not be written.
    Wav(hound::Error),
    /// The run refused a track of its kept sound.
    Tape(TapeError),
    /// The store refused the kept sound's samples.
    Store(StoreError),
}

impl std::fmt::Display for SoundError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Read(_) => f.write_str("the run could not be read"),
            Self::Wav(_) => f.write_str("the WAV file could not be written"),
            Self::Tape(_) => f.write_str("the run refused a track of its kept sound"),
            Self::Store(_) => f.write_str("the store refused the kept sound"),
        }
    }
}

impl std::error::Error for SoundError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Read(e) => Some(e),
            Self::Wav(e) => Some(e),
            Self::Tape(e) => Some(e),
            Self::Store(e) => Some(e),
        }
    }
}

impl From<ReadError> for SoundError {
    fn from(e: ReadError) -> Self {
        Self::Read(e)
    }
}

impl From<hound::Error> for SoundError {
    fn from(e: hound::Error) -> Self {
        Self::Wav(e)
    }
}

impl From<TapeError> for SoundError {
    fn from(e: TapeError) -> Self {
        Self::Tape(e)
    }
}

impl From<StoreError> for SoundError {
    fn from(e: StoreError) -> Self {
        Self::Store(e)
    }
}
