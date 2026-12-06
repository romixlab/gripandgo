//! Play after a pause, frame by frame: the cursor on each frame after the press, on an injected wall clock, with the
//! sound on a device that keeps a real one's time and muted, live and in replay.

use super::{SOUND_HZ, demo_app, ms};
use crate::app::MicromouseGuiApp;
use crate::sound::Sound;
use eframe::egui::{self, Pos2, Rect, Vec2};
use eventfull_player::{AudioOut, DevicePace, PacedAudioOut};
use eventfull_time::Tick;
use eventfull_view::{ManualPlayClock, PlayClock};
use std::fmt::Write as _;
use std::sync::Arc;

/// The frame time of a 60 Hz display, in seconds.
const FRAME_S: f64 = 1.0 / 60.0;

/// A real device's time: its first callback 30 ms after it starts, a period of 10 ms, two periods queued.
const PACE: DevicePace = DevicePace {
    start_latency_s: 0.030,
    period: 480,
    delay_s: 0.020,
    misreport_s: 0.0,
};

/// The app's frames on a wall clock the test moves, the sound on a paced device on that clock.
struct Frames {
    ctx: egui::Context,
    clock: ManualPlayClock,
    device: Arc<PacedAudioOut>,
}

impl Frames {
    /// `app`'s frames, its sound on a paced device, `muted` or not.
    fn new(app: &mut MicromouseGuiApp, muted: bool) -> Self {
        let clock = ManualPlayClock::new();
        clock.step(100.0);
        let shape = eventfull_sound::SoundShape {
            rate: std::num::NonZeroU32::new(SOUND_HZ).expect("above 0"),
            channels: std::num::NonZeroU16::new(2).expect("above 0"),
        };
        let device = Arc::new(PacedAudioOut::new(
            shape,
            PACE,
            Arc::new(clock.clone()),
            std::time::Duration::from_secs(10),
        ));
        let out: Arc<dyn AudioOut> = device.clone();
        app.sound = Sound::new(Ok(out), Arc::new(clock.clone()));
        app.sound.set_muted(muted);
        Self {
            ctx: egui::Context::default(),
            clock,
            device,
        }
    }

    /// Moves the wall clock on by `ds`, the device calling back as it goes.
    fn wait(&self, ds: f64) {
        let ms = (ds * 1000.0).floor();
        for _ in 0..ms as u32 {
            self.clock.step(0.001);
            self.device.run();
        }
        self.clock.step(ds - ms / 1000.0);
        self.device.run();
    }

    /// One frame of `app` at the clock's time, with `events`: the place shown after it.
    fn frame(&self, app: &mut MicromouseGuiApp, events: Vec<egui::Event>) -> Tick {
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(super::SCREEN_W, super::SCREEN_H),
            )),
            time: Some(self.clock.now_s()),
            predicted_dt: FRAME_S as f32,
            events,
            ..Default::default()
        };
        let mut out = self.ctx.run_ui(raw, |ui| app.render_ui(ui));
        out.textures_delta.clear();
        app.playhead().at
    }

    /// K pressed after the app stood paused for a while, then `frames` frames at 60 Hz: the wall time of each frame
    /// after the press and the place shown on it, the press frame first.
    fn press_play(&self, app: &mut MicromouseGuiApp, frames: usize) -> Vec<(f64, Tick)> {
        // a paused app asks for no frame: the window idles until the key comes, 5 ms after a display refresh
        self.wait(2.0 + 0.005);
        let pressed = self.clock.now_s();
        let key = egui::Event::Key {
            key: egui::Key::K,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        };
        let mut seen = vec![(0.0, self.frame(app, vec![key]))];
        for _ in 0..frames {
            self.wait(FRAME_S);
            let at = self.frame(app, Vec::new());
            seen.push((self.clock.now_s() - pressed, at));
        }
        seen
    }
}

/// The demo app with 2 s of tape, paused at 500 ms on it, its frames: a replay waits for play.
fn replay(muted: bool) -> (MicromouseGuiApp, Frames, Tick) {
    let mut app = demo_app();
    let frames = Frames::new(&mut app, muted);
    app.advance(2.0);
    frames.frame(&mut app, Vec::new());
    frames.frame(&mut app, Vec::new());
    app.cursor_put(ms(500));
    let from = frames.frame(&mut app, Vec::new());
    (app, frames, from)
}

/// The demo app paused live 500 ms into its run, its frames.
fn live(muted: bool) -> (MicromouseGuiApp, Frames, Tick) {
    let mut app = demo_app();
    let frames = Frames::new(&mut app, muted);
    app.advance(0.5);
    frames.frame(&mut app, Vec::new());
    let from = frames.frame(&mut app, Vec::new());
    (app, frames, from)
}

/// Each frame's wall time after the press, the cursor's move since the press and since the frame before, in ms.
fn table(from: Tick, seen: &[(f64, Tick)]) -> String {
    let mut out = String::from("frame, wall ms, cursor ms, step ms\n");
    let mut last = from;
    for (i, (wall, at)) in seen.iter().enumerate() {
        let ms_of = |t: i64| t as f64 / 1e6;
        writeln!(
            out,
            "{i:2} {:7.2} {:7.2} {:6.2}",
            wall * 1e3,
            ms_of(at.0 - from.0),
            ms_of(at.0 - last.0)
        )
        .expect("writing to a String does not fail");
        last = *at;
    }
    out
}

/// The press frame leaves the cursor where it stood, and every frame after moves it by its own time: within `near_s`
/// a frame, and with the frames before it within `near_s` of the wall's time since the press.
fn assert_moves_with_the_wall(case: &str, from: Tick, seen: &[(f64, Tick)], near_s: f64) {
    let table = table(from, seen);
    assert_eq!(
        seen.first().expect("the press frame").1,
        from,
        "{case}: the press frame moves nothing\n{table}"
    );
    let near = (near_s * 1e9) as i64;
    let mut last = (0.0, from);
    for (k, &(wall, at)) in seen.iter().enumerate().skip(1) {
        let frame = ((wall - last.0) * 1e9) as i64;
        let step = at.0 - last.1.0;
        assert!(
            (step - frame).abs() <= near,
            "{case}: frame {k} moves {step} ticks in {frame}\n{table}"
        );
        let since = (wall * 1e9) as i64;
        assert!(
            (at.0 - from.0 - since).abs() <= near,
            "{case}: frame {k} is off the wall\n{table}"
        );
        last = (wall, at);
    }
}

/// A replay moves on the wall's time to the nanosecond the ticks round to.
const REPLAY_NEAR_S: f64 = 1e-6;
/// A live run moves in whole steps of its 1 kHz physics.
const LIVE_NEAR_S: f64 = 0.001;
/// Frames after the press: 1.33 s, short of the replay's end 1.5 s on.
const FRAMES: usize = 80;

#[test]
fn play_after_a_pause_moves_the_replay_cursor_from_the_next_frame_by_its_time() {
    for muted in [false, true] {
        let (mut app, frames, from) = replay(muted);
        let seen = frames.press_play(&mut app, FRAMES);
        assert_moves_with_the_wall(
            &format!("replay, muted {muted}"),
            from,
            &seen,
            REPLAY_NEAR_S,
        );
        if !muted {
            assert!(app.sound.is_playing(), "the sound plays");
            assert_eq!(
                app.sound.position(),
                Some(app.playhead().at),
                "the cursor is the sound's clock"
            );
        }
    }
}

#[test]
fn play_after_a_pause_moves_the_live_cursor_from_the_next_frame_by_its_time() {
    for muted in [false, true] {
        let (mut app, frames, from) = live(muted);
        let seen = frames.press_play(&mut app, FRAMES);
        assert_moves_with_the_wall(&format!("live, muted {muted}"), from, &seen, LIVE_NEAR_S);
        assert_eq!(
            app.sound.is_playing(),
            !muted,
            "the sound plays unless muted"
        );
    }
}
