# mm-sound

The robot's sound, synthesized from a run recorded with mm-tape: no samples, each source driven by what the 1 kHz physics recorded.

| Source | Driven by |
|---|---|
| Gear whine of each motor | Wheel speed sets the gear-mesh frequency; motor current, from the body's acceleration, sets its loudness |
| PWM tone | The robot's PWM frequency, louder at a higher duty |
| Suction fan | Blade-pass whine, hum and air; only a robot with downforce has one |
| Tyre scrub | Band-passed noise while the tyres slide |
| Wall knock | A damped resonator struck where a wall contact begins, harder at a faster impact |
| Buzzer | Beeps at the run's start, each goal arrival and its end |

The sound is mixed at 48 kHz with a small room's reverb. The robot profile's `[acoustics]` table sets gears, frequencies and a level per source.

```rust,ignore
let sound = mm_sound::RunSound::open(&run)?;
let mut stream = sound.stream(0);
let mut block = vec![0.0; 4800];
let n = stream.read(&run, &mut block)?;
```

`mm_sound::write_wav(&run, path)` writes a whole run to a 16-bit mono WAV file; `mmsim run --audio PATH.wav` does it from the command line.
