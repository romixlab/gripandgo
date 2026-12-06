//! The robot's sound while a run plays: the tape's sound ([`TapeSound`]) played on the sound device by an eventfull
//! player, following the place the app shows.
//!
//! Live, the sound plays a little behind the tape's live edge and never past it: the player's extent ends at the
//! edge, and its reader reads only what the store holds before it. In replay the sound device's clock moves the place
//! shown. Paused, muted, slower than 1x, without a device or after a device fault, the sound is quiet, the player
//! stands at the place shown, and the place moves by the frame's time.

use crate::app::MicromouseGuiApp;
use crate::recording::{KeepSound, Recording};
use crate::theme::C;
use crate::timeline::link::Place;
use eframe::egui::{self, RichText};
use eventfull_audio_out::{CpalOut, OutputPeriod, OutputSettings, PERIOD_FRAMES_DEFAULT};
use eventfull_player::{AudioOut, Extent, NoVideo, Player, PlayerInput, PlayerSettings};
use eventfull_store::{MemoryHeld, Store, StoreError};
use eventfull_time::{ClockKey, Tick, TickSpan};
use eventfull_view::{PlayClock, Speed, SystemPlayClock};
use mm_sound::{Loudness, RunOnTape, SAMPLE_RATE_HZ, TapeRuns, TapeSound};
use std::num::NonZeroU32;
use std::sync::{Arc, Mutex};

/// The shortest output period the person may set, in frames.
pub(crate) const PERIOD_FRAMES_MIN: u32 = 16;

/// The longest output period the person may set, in frames: 171 ms at 48 kHz.
pub(crate) const PERIOD_FRAMES_MAX: u32 = 8192;

/// The volume the app starts at, a share of the sound as made.
const VOLUME_DEFAULT: f32 = 0.8;

/// The live lag the app starts at, in ms.
const LIVE_LAG_MS_DEFAULT: u32 = 25;

/// The lag past which live sound starts again that the app starts at, in ms.
const LIVE_LAG_MS_MAX_DEFAULT: u32 = 100;

/// The longest lag either live lag setting takes, in ms.
const LAG_SETTING_MS_MAX: u32 = 2_000;

/// The MiB all runs' kept sound may hold that the app starts at: about 7 minutes of the mix and its five parts at
/// 48 kHz, 44 of the mix alone.
const KEPT_MIB_DEFAULT: u32 = 512;

/// The most MiB the kept sound's bound takes.
const KEPT_MIB_MAX: u32 = 16_384;

/// The least MiB the kept sound's bound takes: the store's least.
const KEPT_MIB_MIN: u32 = (eventfull_store::MEMORY_BYTES_MIN >> 20) as u32;

/// What the kept sound's bound does, shown beside it.
const KEPT_BOUND_HELP: &str = "Past this the oldest kept sound is let go: its lanes start later, and its replay is made again from the tape.";

/// Why the parts' toggle is off while no sound is kept.
const PARTS_NEED_KEEP: &str = "Only kept sound has parts: turn on Keep the sound";

/// Why the sound is quiet before a device is opened: the app made without a window, as tests make it.
const NO_DEVICE_OPENED: &str = "No sound device is open";

/// Why the sound is quiet at a speed below 1x.
const SLOWER_THAN_1X: &str = "Sound plays at 1x and faster";

/// How each run's sound is kept, the person's to set in the Kept menu.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Keeping {
    /// Whether it is kept.
    pub(crate) keep: bool,
    /// Whether each part of the robot is kept beside the mix.
    pub(crate) parts: bool,
    /// The MiB the kept sound of all runs may hold.
    pub(crate) mib_max: u32,
}

/// What the app shows now, for the sound to follow.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Show {
    /// The tick of the place shown.
    pub(crate) at: Tick,
    /// Whether the place is the tape's live edge.
    pub(crate) live: bool,
    /// Whether the run plays or replays.
    pub(crate) playing: bool,
    /// The playback speed, real time times this.
    pub(crate) speed: f32,
}

/// How the sound plays, the person's to set in the Sound view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SoundSettings {
    /// Whether the person muted the sound.
    pub(crate) muted: bool,
    /// The volume, a share of the sound as made, from 0 to 1.
    pub(crate) volume: f32,
    /// How far behind the tape's live edge live sound starts, in ms: room for the next frame's steps to reach the
    /// store before the device needs them.
    pub(crate) live_lag_ms: u32,
    /// How far live sound may fall behind the live edge before it starts again `live_lag_ms` behind, in ms: the run
    /// went on faster than its sound.
    pub(crate) live_lag_ms_max: u32,
    /// Whether each run's sound is kept as tracks of the run, in memory only, from the next run on.
    pub(crate) keep: bool,
    /// Whether each part of the robot is kept too, a track each, beside the mix.
    pub(crate) keep_parts: bool,
    /// The MiB all runs' kept sound may hold: past them the oldest is let go.
    pub(crate) kept_mib_max: u32,
    /// The frames the system's sound device takes each period, asked of it and clamped to its range: the shorter, the
    /// sooner sound follows play.
    pub(crate) period_frames: u32,
}

impl Default for SoundSettings {
    fn default() -> Self {
        Self {
            muted: false,
            volume: VOLUME_DEFAULT,
            live_lag_ms: LIVE_LAG_MS_DEFAULT,
            live_lag_ms_max: LIVE_LAG_MS_MAX_DEFAULT,
            keep: true,
            keep_parts: true,
            kept_mib_max: KEPT_MIB_DEFAULT,
            period_frames: PERIOD_FRAMES_DEFAULT,
        }
    }
}

/// The robot's sound: the device, the player over the app's tape, and its settings.
pub(crate) struct Sound {
    /// The sound device, or why there is none.
    device: Result<Arc<dyn AudioOut>, String>,
    /// The system's sound device when `device` is it: the period setting opens it again.
    system: Option<Arc<CpalOut>>,
    wall: Arc<dyn PlayClock>,
    /// The player, made once the tape has a store.
    player: Option<Player>,
    /// The extent the player plays over: the tape from its first run to its live edge or its end.
    extent: Arc<Mutex<Extent>>,
    /// The tape's runs, as the sound reads them.
    runs: Arc<Mutex<Vec<RunOnTape>>>,
    loudness: Loudness,
    settings: SoundSettings,
    /// The tick the place shown was at when the sound last moved it or was put there in replay; none live.
    followed: Option<Tick>,
}

impl Sound {
    /// The sound on `device`, or quiet for the reason it holds, the player's wall clock `wall`.
    pub(crate) fn new(device: Result<Arc<dyn AudioOut>, String>, wall: Arc<dyn PlayClock>) -> Self {
        Self {
            device,
            system: None,
            wall,
            player: None,
            extent: Arc::new(Mutex::new(Extent {
                span: TickSpan::instant(Tick(0)),
                live: false,
            })),
            runs: Arc::new(Mutex::new(Vec::new())),
            loudness: Loudness::new(VOLUME_DEFAULT),
            settings: SoundSettings::default(),
            followed: None,
        }
    }

    /// The sound on the system's default device, or quiet saying why it did not open.
    pub(crate) fn on_default_device() -> Self {
        let mut sound = Self::new(
            Err(NO_DEVICE_OPENED.to_owned()),
            Arc::new(SystemPlayClock::new()),
        );
        sound.open_system();
        sound
    }

    /// Opens the system's default device at the period set, or stays quiet saying why it did not open.
    fn open_system(&mut self) {
        let settings = OutputSettings {
            period_frames: self.settings.period_frames,
        };
        match CpalOut::open_default(settings) {
            Ok(out) => {
                let out = Arc::new(out);
                self.device = Ok(Arc::clone(&out) as Arc<dyn AudioOut>);
                self.system = Some(out);
            }
            Err(e) => self.device = Err(format!("No sound device: {e}")),
        }
    }

    /// Sets the output period to `frames`, from [`PERIOD_FRAMES_MIN`] to [`PERIOD_FRAMES_MAX`]. On the system's
    /// device the device opens again at it, and the player starts again where the app shows.
    pub(crate) fn set_period(&mut self, frames: u32) {
        let frames = frames.clamp(PERIOD_FRAMES_MIN, PERIOD_FRAMES_MAX);
        if frames == self.settings.period_frames {
            return;
        }
        self.settings.period_frames = frames;
        if self.system.is_none() {
            return;
        }
        self.player = None;
        self.system = None;
        self.device = Err(NO_DEVICE_OPENED.to_owned());
        self.open_system();
    }

    /// The system device's output period and its rate: none on another device or without one.
    pub(crate) fn period(&self) -> Option<(OutputPeriod, NonZeroU32)> {
        self.system
            .as_ref()
            .map(|out| (out.period(), out.shape().rate))
    }

    /// The sound without a device, quiet until one is given.
    #[cfg(test)]
    pub(crate) fn unopened() -> Self {
        Self::new(
            Err(NO_DEVICE_OPENED.to_owned()),
            Arc::new(SystemPlayClock::new()),
        )
    }

    /// Stops the player, which holds the tape's store, and stays quiet from now on: the tape closes after it.
    pub(crate) fn close(&mut self) {
        self.player = None;
        self.system = None;
        self.device = Err(NO_DEVICE_OPENED.to_owned());
    }

    /// Why the sound is quiet at `speed` whatever the person sets: no device, a device fault, or too slow.
    pub(crate) fn why_quiet(&self, speed: f32) -> Option<String> {
        if let Err(why) = &self.device {
            return Some(why.clone());
        }
        if let Some(fault) = self.player.as_ref().and_then(Player::sound_fault) {
            return Some(format!("The sound device failed: {}", fault.message));
        }
        speed_of(speed).is_none().then(|| SLOWER_THAN_1X.to_owned())
    }

    /// The sound's settings now.
    pub(crate) fn settings(&self) -> SoundSettings {
        self.settings
    }

    /// Mutes or unmutes the sound.
    pub(crate) fn set_muted(&mut self, muted: bool) {
        self.settings.muted = muted;
    }

    /// Sets the volume to `share` of the sound as made. Sound read from now on takes it; once `settled`, the sound
    /// read ahead is read again, so it is heard at once.
    pub(crate) fn set_volume(&mut self, share: f32, settled: bool) {
        self.settings.volume = share.clamp(0.0, 1.0);
        self.loudness.set(self.settings.volume);
        if settled && let Some(player) = self.player.as_mut().filter(|p| p.speed().is_some()) {
            let t = player.position();
            player.seek(t);
        }
    }

    /// Sets the live lag to `lag_ms` and the lag past which live sound starts again to `lag_ms_max`, each at most
    /// 2 s; the second is never below the first.
    pub(crate) fn set_live_lag(&mut self, lag_ms: u32, lag_ms_max: u32) {
        self.settings.live_lag_ms = lag_ms.min(LAG_SETTING_MS_MAX);
        self.settings.live_lag_ms_max =
            lag_ms_max.clamp(self.settings.live_lag_ms, LAG_SETTING_MS_MAX);
    }

    /// Sets how each run's sound is kept from the next run on, the bound from 1 MiB to 16 GiB.
    pub(crate) fn set_keeping(&mut self, keeping: Keeping) {
        self.settings.keep = keeping.keep;
        self.settings.keep_parts = keeping.parts;
        self.settings.kept_mib_max = keeping.mib_max.clamp(KEPT_MIB_MIN, KEPT_MIB_MAX);
    }

    /// How a run's sound is kept as its settings say: at the device's rate, so the player plays what is kept; at
    /// [`SAMPLE_RATE_HZ`] without a device. None while not kept.
    fn keep_sound(&self) -> Option<KeepSound> {
        let rate_hz = match &self.device {
            Ok(device) => device.shape().rate,
            Err(_) => NonZeroU32::new(SAMPLE_RATE_HZ).expect("the sound's rate is above 0"),
        };
        self.settings.keep.then_some(KeepSound {
            rate_hz,
            parts: self.settings.keep_parts,
        })
    }

    /// Tells `recording` how to keep the sound of the runs it begins from now on, and the bound of all kept sound.
    pub(crate) fn apply_keeping(&self, recording: &mut Recording) {
        recording.keep_sound(self.keep_sound());
        recording.set_kept_bound(u64::from(self.settings.kept_mib_max) << 20);
    }

    /// The tick the sound plays at while it moves the place shown: in replay, playing. None otherwise.
    pub(crate) fn heard(&mut self) -> Option<Tick> {
        self.followed?;
        let player = self.player.as_mut()?;
        player.speed()?;
        let t = player.position();
        self.followed = Some(t);
        Some(t)
    }

    /// The tick the player stands or plays at; none without a player.
    #[cfg(test)]
    pub(crate) fn position(&mut self) -> Option<Tick> {
        self.player.as_mut().map(Player::position)
    }

    /// Whether the player plays now.
    #[cfg(test)]
    pub(crate) fn is_playing(&self) -> bool {
        self.player.as_ref().is_some_and(|p| p.speed().is_some())
    }

    /// Follows the app: the tape of `recording` as it is now, and what the app shows.
    pub(crate) fn sync(&mut self, recording: &Recording, show: Show) {
        let Some(store) = recording.store() else {
            return;
        };
        let clock = sim_clock_key();
        let runs: Vec<RunOnTape> = recording
            .runs()
            .iter()
            .map(|r| RunOnTape {
                id: r.id,
                start: r.start,
            })
            .collect();
        let extent = extent_of(store, recording, &runs, clock);
        let newest = runs.last().map_or(extent.span.start(), |r| r.start);
        *self.runs.lock().expect("no panic holds the run list") = runs;
        *self.extent.lock().expect("no panic holds the extent") = extent;
        self.open(store, clock);
        let speed = speed_of(show.speed);
        let want = show.playing && !self.settings.muted && self.why_quiet(show.speed).is_none();
        let Some(player) = self.player.as_mut() else {
            return;
        };
        let Some(speed) = speed.filter(|_| want) else {
            if player.speed().is_some() {
                player.pause();
            }
            if player.position() != show.at {
                player.seek(show.at);
            }
            self.followed = None;
            return;
        };
        if show.live {
            self.followed = None;
            let lag = ticks_of_ms(self.settings.live_lag_ms);
            let lag_max = ticks_of_ms(self.settings.live_lag_ms_max);
            if !keep_live(player, newest, extent.span.end(), lag, lag_max) {
                return;
            }
        } else {
            if player.speed().is_none() || self.followed != Some(show.at) {
                player.seek(show.at);
            }
            self.followed = Some(show.at);
        }
        if player.speed() != Some(speed) {
            player.play(speed);
        }
    }

    /// Makes the player over the tape of `store` once there is a device and none yet; a player that does not start
    /// leaves the sound quiet, saying why.
    fn open(&mut self, store: &Arc<Store>, clock: ClockKey) {
        let (None, Ok(device)) = (&self.player, &self.device) else {
            return;
        };
        let runs = Arc::clone(&self.runs);
        let listed: TapeRuns =
            Arc::new(move || runs.lock().expect("no panic holds the run list").clone());
        let extent = Arc::clone(&self.extent);
        let input = PlayerInput::<NoVideo, TapeSound> {
            video: None,
            sound: Some(TapeSound::new(
                Arc::clone(store),
                listed,
                self.loudness.clone(),
            )),
            out: Some(Arc::clone(device)),
            wall: Arc::clone(&self.wall),
            clock,
            extent: Some(Arc::new(move || {
                *extent.lock().expect("no panic holds the extent")
            })),
            settings: PlayerSettings::default(),
            repaint: None,
        };
        match Player::new(input) {
            Ok(player) => self.player = Some(player),
            Err(e) => self.device = Err(format!("The sound player did not start: {e}")),
        }
    }
}

/// Keeps `player` behind the live edge `edge` of the run from `start`: the sound it gives the device starts `lag` ticks
/// behind the edge, and again once it falls more than `lag_max` behind. The player starts the sound its device's
/// latency ahead of the playhead, so the playhead trails the edge by that latency more. While the run is younger than
/// `lag`, the player waits at its start, paused: false.
fn keep_live(player: &mut Player, start: Tick, edge: Tick, lag: i64, lag_max: i64) -> bool {
    let latency = i64::try_from(player.latency().as_nanos()).unwrap_or(i64::MAX);
    let behind = edge
        .0
        .saturating_sub(player.position().0)
        .saturating_sub(latency);
    if player.speed().is_some() && behind <= lag_max {
        return true;
    }
    let from = Tick(edge.0.saturating_sub(lag).saturating_sub(latency));
    if from < start {
        if player.speed().is_some() {
            player.pause();
        }
        if player.position() != start {
            player.seek(start);
        }
        return false;
    }
    player.seek(from);
    true
}

/// The player's speed at the playback speed `speed`: whole times real time from 1x on, none slower.
fn speed_of(speed: f32) -> Option<Speed> {
    if speed < 1.0 || speed.fract() != 0.0 {
        return None;
    }
    // the bar's speeds reach 10x, far inside i8
    Speed::new(speed as i8)
}

/// The ticks of `ms` milliseconds.
fn ticks_of_ms(ms: u32) -> i64 {
    i64::from(ms) * 1_000_000
}

/// The key of the tape's `sim` clock, which the sound plays on.
fn sim_clock_key() -> ClockKey {
    mm_tape::sim_clock()
        .expect("the sim clock is a constant")
        .key()
}

/// The tape the sound plays over: from its first run to the newest run's live edge while it is recorded, else to the
/// end of the last run.
fn extent_of(store: &Store, recording: &Recording, runs: &[RunOnTape], clock: ClockKey) -> Extent {
    let start = runs.first().map_or(Tick(0), |r| r.start);
    let live = recording.is_recording();
    let end = if live {
        runs.last().and_then(|r| store.covered(r.id, clock))
    } else {
        recording.end()
    };
    let span = end
        .and_then(|end| TickSpan::new(start, end))
        .unwrap_or(TickSpan::instant(start));
    Extent { span, live }
}

impl MicromouseGuiApp {
    /// Lets the sound follow what the app shows now.
    pub(crate) fn sync_sound(&mut self) {
        let at = self.shown.steps().map_or(Tick(0), |s| s.tick(self.place));
        let show = Show {
            at,
            live: self.place == Place::Live,
            playing: self.playing && !self.edit_walls_mode,
            speed: self.playback_speed,
        };
        self.sound.sync(&self.recording, show);
    }

    /// The sound's toggle, volume, live lag and device period in the Sound view; while the sound cannot play the
    /// toggle and volume are off, saying why.
    pub(crate) fn sound_controls(&mut self, ui: &mut egui::Ui) {
        let quiet = self.sound.why_quiet(self.playback_speed);
        let on = quiet.is_none();
        let why = quiet.unwrap_or_default();
        let settings = self.sound.settings();
        let mut sound = !settings.muted;
        let toggle = ui
            .add_enabled(on, egui::Checkbox::new(&mut sound, "Sound"))
            .on_hover_text("The robot's sound while the run plays")
            .on_disabled_hover_text(&why);
        if toggle.changed() {
            self.sound.set_muted(!sound);
        }
        let mut volume = settings.volume;
        let slider = ui
            .scope(|ui| {
                ui.spacing_mut().slider_width = 64.0;
                ui.add_enabled(
                    on && sound,
                    egui::Slider::new(&mut volume, 0.0..=1.0).show_value(false),
                )
                .on_hover_text(RichText::new("Volume").color(C.ink2))
                .on_disabled_hover_text(if on { "Muted" } else { why.as_str() })
            })
            .inner;
        if slider.changed() || slider.drag_stopped() {
            self.sound
                .set_volume(volume, !slider.dragged() || slider.drag_stopped());
        }
        self.live_lag_menu(ui, settings);
        self.kept_menu(ui, settings);
    }

    /// The menu of the live lag settings and the sound device's period, `settings` the sound's now, saying what the
    /// device runs at.
    fn live_lag_menu(&mut self, ui: &mut egui::Ui, settings: SoundSettings) {
        let (mut lag_ms, mut lag_ms_max) = (settings.live_lag_ms, settings.live_lag_ms_max);
        let mut frames = settings.period_frames;
        let runs = period_text(self.sound.period());
        let menu = ui.menu_button(RichText::new("Lag").size(12.0).color(C.ink3), |ui| {
            let changed = egui::Grid::new("live_lag")
                .num_columns(2)
                .show(ui, |ui| {
                    ui.label("Starts behind the live edge");
                    let lag = ui.add(
                        egui::DragValue::new(&mut lag_ms)
                            .range(0..=LAG_SETTING_MS_MAX)
                            .suffix(" ms"),
                    );
                    ui.end_row();
                    ui.label("Starts again past");
                    let max = ui.add(
                        egui::DragValue::new(&mut lag_ms_max)
                            .range(0..=LAG_SETTING_MS_MAX)
                            .suffix(" ms"),
                    );
                    ui.end_row();
                    ui.label("Device period").on_hover_text(PERIOD_HELP);
                    let period = ui
                        .add(
                            egui::DragValue::new(&mut frames)
                                .range(PERIOD_FRAMES_MIN..=PERIOD_FRAMES_MAX)
                                .suffix(" frames"),
                        )
                        .on_hover_text(PERIOD_HELP);
                    ui.end_row();
                    // the device opens again at a new period: once a drag ends, not on each of its steps
                    let period_set =
                        (period.changed() && !period.dragged()) || period.drag_stopped();
                    (lag.changed() || max.changed(), period_set)
                })
                .inner;
            ui.label(RichText::new(&runs).color(C.ink2));
            changed
        });
        menu.response.on_hover_text(
            "How far sound keeps behind the run: the live lag and the device's period",
        );
        if let Some((lag_set, period_set)) = menu.inner {
            if lag_set {
                self.sound.set_live_lag(lag_ms, lag_ms_max);
            }
            if period_set {
                self.sound.set_period(frames);
            }
        }
    }
}

impl MicromouseGuiApp {
    /// The menu of how each run's sound is kept as its lanes, `settings` the sound's now: whether it is kept, with its
    /// parts, the bound of all kept sound and what it holds.
    fn kept_menu(&mut self, ui: &mut egui::Ui, settings: SoundSettings) {
        let (mut keep, mut parts, mut mib) =
            (settings.keep, settings.keep_parts, settings.kept_mib_max);
        let held = self.recording.kept_held();
        let fault = self.recording.kept_fault().map(str::to_owned);
        let menu = ui.menu_button(RichText::new("Kept").size(12.0).color(C.ink3), |ui| {
            let mut changed = ui
                .checkbox(&mut keep, "Keep the sound")
                .on_hover_text(
                    "Each run's sound as lanes of the run, in memory only, from the next run on",
                )
                .changed();
            changed |= ui
                .add_enabled(keep, egui::Checkbox::new(&mut parts, "With its parts"))
                .on_hover_text("Motors, tyres, fan, walls and buzzer, a lane each, beside the mix")
                .on_disabled_hover_text(PARTS_NEED_KEEP)
                .changed();
            ui.horizontal(|ui| {
                ui.label("At most").on_hover_text(KEPT_BOUND_HELP);
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut mib)
                            .range(KEPT_MIB_MIN..=KEPT_MIB_MAX)
                            .suffix(" MiB"),
                    )
                    .on_hover_text(KEPT_BOUND_HELP)
                    .changed();
            });
            ui.label(RichText::new(held_text(held)).color(C.ink2));
            if let Some(why) = &fault {
                ui.label(RichText::new(why).color(C.error));
            }
            changed
        });
        menu.response
            .on_hover_text("The robot's sound kept as lanes of each run");
        if menu.inner == Some(true) {
            self.sound.set_keeping(Keeping {
                keep,
                parts,
                mib_max: mib,
            });
            self.sound.apply_keeping(&mut self.recording);
        }
    }
}

/// The hover of the period setting.
const PERIOD_HELP: &str =
    "Frames the sound device takes each period: the shorter, the sooner sound follows play";

/// What the system's sound device runs at, of its `period` and rate: the frames and ms of a period, what was asked
/// when the device gave another, and the periods it takes.
pub(crate) fn period_text(period: Option<(OutputPeriod, NonZeroU32)>) -> String {
    let Some((period, rate)) = period else {
        return "Not the system's sound device".to_owned();
    };
    let runs = period.callback.or(period.stream);
    let run = runs.map_or_else(
        || "Not started yet".to_owned(),
        |frames| {
            format!(
                "Runs at {frames} frames, {:.1} ms at {:.1} kHz",
                f64::from(frames) * 1e3 / f64::from(rate.get()),
                f64::from(rate.get()) / 1e3
            )
        },
    );
    let asked = runs
        .filter(|&frames| frames != period.asked)
        .map(|_| format!("; {} asked", period.asked))
        .unwrap_or_default();
    let range = period.range.map_or_else(
        || "; the device names no range: its own period".to_owned(),
        |r| format!("; the device takes {} to {}", r.min, r.max),
    );
    format!("{run}{asked}{range}")
}

/// What the kept sound holds, and what its bound let go of.
pub(crate) fn held_text(held: Option<Result<MemoryHeld, StoreError>>) -> String {
    let mib = |bytes: u64| bytes as f64 / f64::from(1_u32 << 20);
    match held {
        None => "No tape".to_owned(),
        Some(Err(e)) => format!("Not known: {e}"),
        Some(Ok(h)) if h.dropped_bytes == 0 => format!("Holds {:.1} MiB", mib(h.bytes)),
        Some(Ok(h)) => format!(
            "Holds {:.1} MiB; {:.1} MiB of the oldest let go",
            mib(h.bytes),
            mib(h.dropped_bytes)
        ),
    }
}
