//! The sound device's period: the setting's bounds, and what the sound popover says the device runs at.

use super::demo_app;
use crate::sound::{PERIOD_FRAMES_MAX, PERIOD_FRAMES_MIN, period_text};
use eventfull_audio_out::{OutputPeriod, PERIOD_FRAMES_DEFAULT, PeriodRange};
use std::num::NonZeroU32;

#[test]
fn the_period_setting_stays_within_its_bounds() {
    let mut app = demo_app();
    assert_eq!(app.sound.settings().period_frames, PERIOD_FRAMES_DEFAULT);
    app.sound.set_period(4);
    assert_eq!(app.sound.settings().period_frames, PERIOD_FRAMES_MIN);
    app.sound.set_period(100_000);
    assert_eq!(app.sound.settings().period_frames, PERIOD_FRAMES_MAX);
    app.sound.set_period(512);
    assert_eq!(app.sound.settings().period_frames, 512);
    assert!(
        app.sound.period().is_none(),
        "a fake device is not the system's"
    );
}

#[test]
fn the_lag_settings_say_the_period_the_device_runs_at() {
    let rate = NonZeroU32::new(48_000).expect("above 0");
    let range = Some(PeriodRange {
        min: 16,
        max: 262_144,
    });
    let at = |asked, run| OutputPeriod {
        asked,
        range,
        set: Some(asked),
        stream: Some(run),
        callback: Some(run),
    };
    assert_eq!(
        period_text(Some((at(256, 256), rate))),
        "Runs at 256 frames, 5.3 ms at 48.0 kHz; the device takes 16 to 262144"
    );
    assert_eq!(
        period_text(Some((at(256, 1024), rate))),
        "Runs at 1024 frames, 21.3 ms at 48.0 kHz; 256 asked; the device takes 16 to 262144"
    );
    let unknown = OutputPeriod {
        asked: 256,
        range: None,
        set: None,
        stream: None,
        callback: None,
    };
    assert_eq!(
        period_text(Some((unknown, rate))),
        "Not started yet; the device names no range: its own period"
    );
    assert_eq!(period_text(None), "Not the system's sound device");
}
