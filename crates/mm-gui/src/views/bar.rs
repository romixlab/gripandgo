//! The run's controls on the shell's bottom bar (GUI-20): play or pause, reset, step, the speed, the place in the
//! run with its scrubber, and the robot's sound with its settings.
//!
//! The bar draws its items and the contents of their popovers while the shell draws the views, so the contents
//! read what they show from values taken before ([`Scrub`], [`SoundPanel`]) and say what the person changed; the
//! app applies that once the shell is drawn.

use super::{PHYSICS_STEP, PICKER_OPEN, PLAY, RESET, STEP};
use crate::app::MicromouseGuiApp;
use crate::sound::{
    KEPT_BOUND_HELP, KEPT_MIB_MAX, KEPT_MIB_MIN, Keeping, LAG_SETTING_MS_MAX, PARTS_NEED_KEEP,
    PERIOD_FRAMES_MAX, PERIOD_FRAMES_MIN, PERIOD_HELP, SoundSettings, held_text, period_text,
};
use crate::theme::C;
use crate::timeline::link::{Place, Steps};
use eframe::egui::{self, RichText};
use ve_app::Slots;
use ve_dash::{BarOutput, Item};

/// The speed choice on the bar.
pub(crate) const SPEED: &str = "run.speed";
/// The popover with the scrubber across the run's steps.
pub(crate) const POSITION: &str = "run.position";
/// The readout of the run time shown and the run's length.
pub(crate) const TIME: &str = "run.time";
/// The popover with the sound's toggle, volume, live lag and kept lanes.
pub(crate) const SOUND: &str = "sound";

/// The playback speeds the speed choice offers; the speed set with Slower and Faster joins them while it is another.
const SPEED_PRESETS: [f32; 6] = [0.25, 0.5, 1.0, 2.0, 5.0, 10.0];

/// The characters the time readout keeps room for: "999.999 s / 999.999 s".
const TIME_CHARS: usize = 21;

/// Why the scrubber is off before the run holds a step.
const NO_STEPS: &str = "The run has no step on the tape yet";

/// The hover of the time readout.
const TIME_HELP: &str = "The run time shown and the run's length";

/// The place in the run: the scrubber across its physics steps, and the place it was put at.
pub(crate) struct Scrub {
    steps: Steps,
    step: u64,
    /// The place the person scrubbed to this frame.
    put: Option<Place>,
}

impl Scrub {
    /// The scrubber over `steps`, at `place`.
    fn new(steps: Steps, place: Place) -> Self {
        Self {
            step: steps.step(place),
            steps,
            put: None,
        }
    }

    /// The run time at the scrubber and the run's length.
    fn time_text(&self) -> String {
        let at = self.steps.clock.seconds_of(self.step);
        let end = self.steps.clock.seconds_of(self.steps.newest);
        format!("{at:.3} s / {end:.3} s")
    }

    /// The scrubber across the popover's width, the time under it.
    fn ui(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().slider_width = ui.available_width();
        if ui
            .add(egui::Slider::new(&mut self.step, 0..=self.steps.newest).show_value(false))
            .on_hover_text("Scrub across the run's physics steps; the run pauses")
            .changed()
        {
            self.put = Some(self.steps.scrubbed(self.step));
        }
        ui.label(
            RichText::new(self.time_text())
                .monospace()
                .size(11.5)
                .color(C.ink3),
        );
    }
}

/// What the person changed in the sound's popover this frame.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct SoundEdit {
    /// The sound muted or not.
    muted: Option<bool>,
    /// The volume, and whether it is settled (not a drag's step).
    volume: Option<(f32, bool)>,
    /// The live lag and the lag past which live sound starts again, in ms.
    lag_ms: Option<(u32, u32)>,
    /// The sound device's period, in frames.
    period_frames: Option<u32>,
    /// How each run's sound is kept.
    keeping: Option<Keeping>,
}

/// The sound's popover: its settings now, why it is quiet, what the device runs at and what the kept sound holds;
/// and what the person changed.
pub(crate) struct SoundPanel {
    settings: SoundSettings,
    /// Why the sound cannot play now; none while it can.
    quiet: Option<String>,
    /// What the sound device runs at.
    device: String,
    /// What the kept sound holds.
    held: String,
    /// Why the kept sound failed, when it did.
    fault: Option<String>,
    edit: SoundEdit,
}

impl SoundPanel {
    /// The bar's item: the sound's state on its hover.
    fn item(&self) -> Item {
        let state = match (&self.quiet, self.settings.muted) {
            (Some(why), _) => format!("quiet: {why}"),
            (None, true) => "muted".to_owned(),
            (None, false) => format!("on at {:.0} %", self.settings.volume * 100.0),
        };
        Item::popover(SOUND, "Sound").hover(format!(
            "The robot's sound, {state}; click for its volume, live lag and kept lanes"
        ))
    }

    /// The toggle and volume, the live lag and the kept lanes; while the sound cannot play the toggle and volume
    /// are off, saying why.
    fn ui(&mut self, ui: &mut egui::Ui) {
        self.toggle_and_volume(ui);
        ui.separator();
        self.live_lag(ui);
        ui.separator();
        self.kept(ui);
    }

    fn toggle_and_volume(&mut self, ui: &mut egui::Ui) {
        let on = self.quiet.is_none();
        let why = self.quiet.clone().unwrap_or_default();
        ui.horizontal(|ui| {
            let mut sound = !self.settings.muted;
            if ui
                .add_enabled(on, egui::Checkbox::new(&mut sound, "Sound"))
                .on_hover_text("The robot's sound while the run plays")
                .on_disabled_hover_text(&why)
                .changed()
            {
                self.edit.muted = Some(!sound);
            }
            let mut volume = self.settings.volume;
            let slider = ui
                .add_enabled(
                    on && sound,
                    egui::Slider::new(&mut volume, 0.0..=1.0).show_value(false),
                )
                .on_hover_text(RichText::new("Volume").color(C.ink2))
                .on_disabled_hover_text(if on { "Muted" } else { why.as_str() });
            if slider.changed() || slider.drag_stopped() {
                self.edit.volume = Some((volume, !slider.dragged() || slider.drag_stopped()));
            }
        });
    }

    /// The live lag settings and the sound device's period, saying what the device runs at.
    fn live_lag(&mut self, ui: &mut egui::Ui) {
        let settings = self.settings;
        let (mut lag_ms, mut lag_ms_max) = (settings.live_lag_ms, settings.live_lag_ms_max);
        let mut frames = settings.period_frames;
        heading(ui, "Lag").on_hover_text(
            "How far sound keeps behind the run: the live lag and the device's period",
        );
        let (lag_set, period_set) = egui::Grid::new("live_lag")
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
                let period_set = (period.changed() && !period.dragged()) || period.drag_stopped();
                (lag.changed() || max.changed(), period_set)
            })
            .inner;
        ui.label(RichText::new(&self.device).color(C.ink2));
        if lag_set {
            self.edit.lag_ms = Some((lag_ms, lag_ms_max));
        }
        if period_set {
            self.edit.period_frames = Some(frames);
        }
    }

    /// How each run's sound is kept as its lanes: whether it is kept, with its parts, the bound of all kept sound
    /// and what it holds.
    fn kept(&mut self, ui: &mut egui::Ui) {
        let settings = self.settings;
        let (mut keep, mut parts, mut mib) =
            (settings.keep, settings.keep_parts, settings.kept_mib_max);
        heading(ui, "Kept").on_hover_text("The robot's sound kept as lanes of each run");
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
        ui.label(RichText::new(&self.held).color(C.ink2));
        if let Some(why) = &self.fault {
            ui.label(RichText::new(why).color(C.error));
        }
        if changed {
            self.edit.keeping = Some(Keeping {
                keep,
                parts,
                mib_max: mib,
            });
        }
    }
}

/// A section's name in a popover.
fn heading(ui: &mut egui::Ui, text: &str) -> egui::Response {
    ui.label(RichText::new(text).size(12.0).color(C.ink3))
}

/// A speed as the speed choice names it: `0.25x`, `16x`.
fn speed_label(speed: f32) -> String {
    format!("{speed}x")
}

/// The speeds the choice offers with `speed` among them, and the index of `speed`.
fn speed_options(speed: f32) -> (Vec<f32>, usize) {
    let mut options = SPEED_PRESETS.to_vec();
    if let Some(at) = options.iter().position(|&s| (s - speed).abs() < 0.01) {
        return (options, at);
    }
    let at = options.partition_point(|&s| s < speed);
    options.insert(at, speed);
    (options, at)
}

/// The bar's items and popovers of one frame, and what the person did with them.
pub(crate) struct Bar {
    /// Why the run's controls rest now; none while they work.
    resting: Option<&'static str>,
    playing: bool,
    step_help: String,
    speeds: (Vec<f32>, usize),
    scrub: Option<Scrub>,
    sound: SoundPanel,
}

impl Bar {
    /// The bar's items into `slots`, their popovers drawing into `self`.
    pub(crate) fn slots<'a>(&'a mut self, slots: Slots<'a>) -> Slots<'a> {
        let rest = |item: Item| match self.resting {
            Some(why) => item.disabled_because(why),
            None => item,
        };
        let play_label = if self.playing {
            "⏸ Pause"
        } else {
            "▶ Play"
        };
        let play = Item::toggle(PLAY, play_label, self.playing)
            .hover("Play or pause the run; a finished run plays again. Keys Space, K");
        let reset = Item::button(RESET, "⏮ Reset").hover("Start the run again, paused. Key R");
        let step = Item::button(STEP, "⏭ Step").hover(self.step_help.clone());
        let (speeds, at) = &self.speeds;
        let speed = Item::choice(SPEED, "Speed", speeds.iter().map(|&s| speed_label(s)), *at)
            .hover("The playback speed; keys Minus and Plus halve and double it");
        let mut slots = slots
            .bottom_left(rest(play))
            .bottom_left(rest(reset))
            .bottom_left(rest(step))
            .bottom_left(rest(speed));
        let position = Item::popover(POSITION, "Position")
            .hover("The scrubber across the run's physics steps");
        let Self { scrub, sound, .. } = self;
        slots = match scrub {
            Some(scrub) => slots
                .bottom_left(position)
                .bottom_right(
                    Item::readout(TIME, "", scrub.time_text(), TIME_CHARS).hover(TIME_HELP),
                )
                .bottom_content(POSITION, |ui| scrub.ui(ui)),
            None => slots.bottom_left(position.disabled_because(NO_STEPS)),
        };
        slots
            .bottom_left(sound.item())
            .bottom_content(SOUND, |ui| sound.ui(ui))
    }
}

impl MicromouseGuiApp {
    /// The bottom bar's items as the app stands this frame.
    pub(crate) fn bar(&self) -> Bar {
        let settings = &self.session.settings;
        let tick_ms = 1000.0 * settings.sensor_every_steps() as f32 / settings.physics_rate_hz();
        let step_ms = 1000.0 / settings.physics_rate_hz();
        let step_help = format!(
            "Advance to the next sensor tick ({tick_ms:.0} ms), key L; J steps back\nShift+click, Shift+L, Shift+J: one physics step ({step_ms:.0} ms)\nK plays and pauses"
        );
        let scrub = self
            .shown
            .steps()
            .filter(|s| s.newest > 0)
            .map(|steps| Scrub::new(steps, self.place));
        let sound = SoundPanel {
            settings: self.sound.settings(),
            quiet: self.sound.why_quiet(self.playback_speed),
            device: period_text(self.sound.period()),
            held: held_text(self.recording.kept_held()),
            fault: self.recording.kept_fault().map(str::to_owned),
            edit: SoundEdit::default(),
        };
        Bar {
            resting: self.picker.as_ref().map(|_| PICKER_OPEN),
            playing: self.playing,
            step_help,
            speeds: speed_options(self.playback_speed),
            scrub,
            sound,
        }
    }

    /// Does what the person did on the bar this frame: `out` is the bar's output, `shift` whether Shift was held.
    pub(crate) fn bar_done(&mut self, bar: Bar, out: &BarOutput, shift: bool) {
        match out.clicked.as_deref() {
            Some(STEP) if shift => self.run_action(PHYSICS_STEP),
            Some(id @ (PLAY | RESET | STEP)) => self.run_action(id),
            _ => {}
        }
        if let Some((SPEED, at)) = out.chosen.as_ref().map(|(id, at)| (id.as_str(), *at))
            && let Some(&speed) = bar.speeds.0.get(at)
        {
            self.playback_speed = speed;
        }
        if let Some(place) = bar.scrub.and_then(|s| s.put) {
            self.playing = false;
            self.show_place(place);
        }
        self.sound_edited(bar.sound.edit);
    }

    /// Applies what the person changed in the sound's popover.
    fn sound_edited(&mut self, edit: SoundEdit) {
        if let Some(muted) = edit.muted {
            self.sound.set_muted(muted);
        }
        if let Some((volume, settled)) = edit.volume {
            self.sound.set_volume(volume, settled);
        }
        if let Some((lag_ms, lag_ms_max)) = edit.lag_ms {
            self.sound.set_live_lag(lag_ms, lag_ms_max);
        }
        if let Some(frames) = edit.period_frames {
            self.sound.set_period(frames);
        }
        if let Some(keeping) = edit.keeping {
            self.sound.set_keeping(keeping);
            self.sound.apply_keeping(&mut self.recording);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::speed_options;

    #[test]
    fn the_speed_choice_offers_the_presets_and_the_speed_set_by_key() {
        assert_eq!(
            speed_options(1.0),
            (vec![0.25, 0.5, 1.0, 2.0, 5.0, 10.0], 2)
        );
        assert_eq!(
            speed_options(0.125),
            (vec![0.125, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0], 0)
        );
        assert_eq!(
            speed_options(16.0),
            (vec![0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 16.0], 6)
        );
        assert_eq!(
            speed_options(2.5),
            (vec![0.25, 0.5, 1.0, 2.0, 2.5, 5.0, 10.0], 4)
        );
    }
}
