//! A run's sound as a WAV file: mono, 16-bit, at the sound's rate.

use std::path::Path;

use mm_tape::RecordedRun;

use crate::SoundError;
use crate::run::RunSound;

/// Samples rendered at a time.
const BLOCK_SAMPLES: usize = 4_800;

/// What a WAV file holds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WavWritten {
    /// Samples, one channel.
    pub samples: u64,
    pub sample_rate_hz: u32,
}

impl WavWritten {
    /// How long the sound plays, in seconds.
    pub fn seconds(&self) -> f64 {
        self.samples as f64 / f64::from(self.sample_rate_hz)
    }
}

/// Writes the sound of `run`, from its first step to its last, to a WAV file at `path`.
pub fn write_wav(run: &RecordedRun, path: &Path) -> Result<WavWritten, SoundError> {
    let sound = RunSound::open(run)?;
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: sound.sample_rate_hz(),
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut writer = hound::WavWriter::create(path, spec)?;
    let mut stream = sound.stream(sound.steps().start);
    let mut block = vec![0.0; BLOCK_SAMPLES];
    let mut samples = 0;
    loop {
        let n = stream.read(run, &mut block)?;
        if n == 0 {
            break;
        }
        for &x in block.iter().take(n) {
            writer.write_sample(pcm16(x))?;
        }
        samples += n as u64;
    }
    writer.finalize()?;
    Ok(WavWritten {
        samples,
        sample_rate_hz: sound.sample_rate_hz(),
    })
}

/// `x`, from -1 to 1, as a 16-bit sample, rounded to the nearest.
fn pcm16(x: f32) -> i16 {
    (x.clamp(-1.0, 1.0) * f32::from(i16::MAX)).round() as i16
}
