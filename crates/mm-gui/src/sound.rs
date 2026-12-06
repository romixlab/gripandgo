//! The robot's sound while a run plays: the tape's sound ([`TapeSound`]) played on the sound device by an eventfull
//! player, following the place the app shows.
//!
//! Live, the sound plays a little behind the tape's live edge and never past it: the player's extent ends at the
//! edge, and its reader reads only what the store holds before it. In replay the sound device's clock moves the place
//! shown. Paused, muted, slower than 1x, without a device or after a device fault, the sound is quiet, the player
//! stands at the place shown, and the place moves by the frame's time.

use crate::app::MicromouseGuiApp;
use crate::recording::Recording;
use crate::theme::C;
use crate::timeline::link::Place;
use eframe::egui::{self, RichText};
use eventfull_audio_out::CpalOut;
use eventfull_player::{AudioOut, Extent, NoVideo, Player, PlayerInput, PlayerSettings};
use eventfull_store::Store;
use eventfull_time::{ClockKey, Tick, TickSpan};
use eventfull_view::{PlayClock, Speed, SystemPlayClock};
use mm_sound::{Loudness, RunOnTape, TapeRuns, TapeSound};
use std::sync::{Arc, Mutex};

/// Ticks live sound starts behind the live edge: room for the next frame's steps to reach the store before the device
/// needs them, 100 ms.
const LIVE_LAG_TICKS: i64 = 100_000_000;

/// Ticks live sound may fall behind the live edge before it starts again [`LIVE_LAG_TICKS`] behind: the run went on
/// faster than its sound, 400 ms.
const LIVE_LAG_TICKS_MAX: i64 = 400_000_000;

/// The volume the app starts at, a share of the sound as made.
const VOLUME_DEFAULT: f32 = 0.8;

/// Why the sound is quiet before a device is opened: the app made without a window, as tests make it.
const NO_DEVICE_OPENED: &str = "No sound device is open";

/// Why the sound is quiet at a speed below 1x.
const SLOWER_THAN_1X: &str = "Sound plays at 1x and faster";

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

/// The robot's sound: the device, the player over the app's tape, the volume and mute.
pub(crate) struct Sound {
    /// The sound device, or why there is none.
    device: Result<Arc<dyn AudioOut>, String>,
    wall: Arc<dyn PlayClock>,
    /// The player, made once the tape has a store.
    player: Option<Player>,
    /// The extent the player plays over: the tape from its first run to its live edge or its end.
    extent: Arc<Mutex<Extent>>,
    /// The tape's runs, as the sound reads them.
    runs: Arc<Mutex<Vec<RunOnTape>>>,
    loudness: Loudness,
    /// The volume set, a share of the sound as made.
    volume: f32,
    /// Whether the person muted the sound.
    muted: bool,
    /// The tick the place shown was at when the sound last moved it or was put there in replay; none live.
    followed: Option<Tick>,
}

impl Sound {
    /// The sound on `device`, or quiet for the reason it holds, the player's wall clock `wall`.
    pub(crate) fn new(device: Result<Arc<dyn AudioOut>, String>, wall: Arc<dyn PlayClock>) -> Self {
        Self {
            device,
            wall,
            player: None,
            extent: Arc::new(Mutex::new(Extent {
                span: TickSpan::instant(Tick(0)),
                live: false,
            })),
            runs: Arc::new(Mutex::new(Vec::new())),
            loudness: Loudness::new(VOLUME_DEFAULT),
            volume: VOLUME_DEFAULT,
            muted: false,
            followed: None,
        }
    }

    /// The sound on the system's default device, or quiet saying why it did not open.
    pub(crate) fn on_default_device() -> Self {
        let device = CpalOut::open_default()
            .map(|out| Arc::new(out) as Arc<dyn AudioOut>)
            .map_err(|e| format!("No sound device: {e}"));
        Self::new(device, Arc::new(SystemPlayClock::new()))
    }

    /// The sound without a device, quiet until one is given.
    pub(crate) fn unopened() -> Self {
        Self::new(
            Err(NO_DEVICE_OPENED.to_owned()),
            Arc::new(SystemPlayClock::new()),
        )
    }

    /// Stops the player, which holds the tape's store, and stays quiet from now on: the tape closes after it.
    pub(crate) fn close(&mut self) {
        self.player = None;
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

    /// Whether the person muted the sound.
    pub(crate) fn is_muted(&self) -> bool {
        self.muted
    }

    /// Mutes or unmutes the sound.
    pub(crate) fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
    }

    /// The volume, a share of the sound as made.
    pub(crate) fn volume(&self) -> f32 {
        self.volume
    }

    /// Sets the volume to `share` of the sound as made. Sound read from now on takes it; once `settled`, the sound
    /// read ahead is read again, so it is heard at once.
    pub(crate) fn set_volume(&mut self, share: f32, settled: bool) {
        self.volume = share.clamp(0.0, 1.0);
        self.loudness.set(self.volume);
        if settled && let Some(player) = self.player.as_mut().filter(|p| p.speed().is_some()) {
            let t = player.position();
            player.seek(t);
        }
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
        *self.runs.lock().expect("no panic holds the run list") = runs;
        *self.extent.lock().expect("no panic holds the extent") = extent;
        self.open(store, clock);
        let speed = speed_of(show.speed);
        let want = show.playing && !self.muted && self.why_quiet(show.speed).is_none();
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
            let edge = extent.span.end();
            let behind = edge.0.saturating_sub(player.position().0);
            if player.speed().is_none() || behind > LIVE_LAG_TICKS_MAX {
                player.seek(Tick(edge.0.saturating_sub(LIVE_LAG_TICKS)));
            }
            self.followed = None;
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

/// The player's speed at the playback speed `speed`: whole times real time from 1x on, none slower.
fn speed_of(speed: f32) -> Option<Speed> {
    if speed < 1.0 || speed.fract() != 0.0 {
        return None;
    }
    // the bar's speeds reach 10x, far inside i8
    Speed::new(speed as i8)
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

    /// The sound's toggle and volume on the playback bar; while the sound cannot play they are off, saying why.
    pub(crate) fn sound_controls(&mut self, ui: &mut egui::Ui) {
        let quiet = self.sound.why_quiet(self.playback_speed);
        let on = quiet.is_none();
        let why = quiet.unwrap_or_default();
        let mut sound = !self.sound.is_muted();
        let toggle = ui
            .add_enabled(on, egui::Checkbox::new(&mut sound, "Sound"))
            .on_hover_text("The robot's sound while the run plays")
            .on_disabled_hover_text(&why);
        if toggle.changed() {
            self.sound.set_muted(!sound);
        }
        let mut volume = self.sound.volume();
        let slider = ui
            .scope(|ui| {
                ui.spacing_mut().slider_width = 64.0;
                ui.add_enabled(
                    on && sound,
                    egui::Slider::new(&mut volume, 0.0..=1.0).show_value(false),
                )
            })
            .inner
            .on_hover_text(RichText::new("Volume").color(C.ink2))
            .on_disabled_hover_text(if on { "Muted" } else { why.as_str() });
        if slider.changed() || slider.drag_stopped() {
            self.sound
                .set_volume(volume, !slider.dragged() || slider.drag_stopped());
        }
    }
}
