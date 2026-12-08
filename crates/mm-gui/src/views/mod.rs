//! The window's shell and the app's views in it (GUI-20): `ve_app`'s top bar, bottom bar and settings around tiles
//! the person arranges, resizes, tabs, closes and opens again, the arrangement kept across starts.
//!
//! Each part of the window is a view of [`VIEWS`], drawn from the app's own state through [`Views`]. A view closed
//! keeps its state, since the app holds it. The run's keys are actions of the shell's registry ([`ACTIONS`]): they
//! sit in its *Run* menu with their keys, and a text field or a focused widget keeps the keys it types or moves with.
//! The run's controls and the sound sit on the bottom bar ([`bar`]).

mod bar;

use crate::app::MicromouseGuiApp;
use crate::theme::{self, C};
use crate::timeline::link::Place;
use eframe::egui;
use ve_app::{Layout, Shell, ShellOptions, ViewInfo, Views};
use ve_basics::actions::Action;
use ve_dash::Message;
use ve_theme::{ColorSource, Tone};

/// The maze with the robot, its trail and rays.
pub(crate) const MAZE_VIEW: &str = "maze_view";
/// The timeline over the tape.
pub(crate) const TIMELINE: &str = "timeline";
/// The maze's presets, files, generated ids and the wall editor.
pub(crate) const MAZE: &str = "maze";
/// The robot's preset, CAD model and physics.
pub(crate) const ROBOT: &str = "robot";
/// The solver's preset, files and reload.
pub(crate) const SOLVER: &str = "solver";
/// The robot's readings at the step shown.
pub(crate) const TELEMETRY: &str = "telemetry";
/// What the maze view draws, and its picture.
pub(crate) const DISPLAY: &str = "display";

/// The app's views, in the order *View → Open widget* lists them within a group.
pub(crate) const VIEWS: &[ViewInfo] = &[
    ViewInfo {
        key: MAZE_VIEW,
        title: "Maze view",
        about: "The maze with the robot, its trail and sensor rays; scroll zooms, a right drag pans, a double click resets.",
        group_path: "Run",
    },
    ViewInfo {
        key: TIMELINE,
        title: "Timeline",
        about: "Every run of the tape, one lane per track; putting the cursor shows the step there.",
        group_path: "Run",
    },
    ViewInfo {
        key: TELEMETRY,
        title: "Telemetry",
        about: "The robot's status, times, speed, cornering, wall hits and tyre grip at the step shown.",
        group_path: "Run",
    },
    ViewInfo {
        key: MAZE,
        title: "Maze",
        about: "The maze: a preset, a file, a generated maze by id, and the wall editor.",
        group_path: "Setup",
    },
    ViewInfo {
        key: ROBOT,
        title: "Robot",
        about: "The robot: a preset, its 3D CAD model, weight, tyre grip and sensor rate.",
        group_path: "Setup",
    },
    ViewInfo {
        key: SOLVER,
        title: "Solver",
        about: "The solver: a built-in one or one built from C, C++ or Rust source, and reload.",
        group_path: "Setup",
    },
    ViewInfo {
        key: DISPLAY,
        title: "Display",
        about: "What the maze view draws: the rangefinder rays and the trail's colours; the run as a PNG.",
        group_path: "Setup",
    },
];

/// Plays or pauses the run; a finished run plays again from the start.
pub(crate) const PLAY: &str = "run.play";
/// Starts the run again, paused.
pub(crate) const RESET: &str = "run.reset";
/// Halves the playback speed.
pub(crate) const SLOWER: &str = "run.slower";
/// Doubles the playback speed.
pub(crate) const FASTER: &str = "run.faster";
/// To the next sensor tick.
pub(crate) const STEP: &str = "run.step";
/// Back to the sensor tick before.
pub(crate) const STEP_BACK: &str = "run.step_back";
/// One physics step on.
pub(crate) const PHYSICS_STEP: &str = "run.physics_step";
/// One physics step back.
pub(crate) const PHYSICS_STEP_BACK: &str = "run.physics_step_back";

/// The menu the run's actions sit in.
const RUN_MENU: &str = "Run";

/// The run's actions with their keys; as in a video editor, L steps on and J back.
pub(crate) const ACTIONS: [Action; 8] = [
    Action::new(PLAY, "Play")
        .group(RUN_MENU)
        .order(10)
        .keys(&["Space", "K"])
        .toggle()
        .help("Play or pause the run; a finished run plays again"),
    Action::new(RESET, "Reset")
        .group(RUN_MENU)
        .order(20)
        .keys(&["R"])
        .help("Start the run again, paused"),
    Action::new(STEP, "Step")
        .group(RUN_MENU)
        .order(30)
        .keys(&["L"])
        .repeats()
        .help("To the next sensor tick"),
    Action::new(STEP_BACK, "Step back")
        .group(RUN_MENU)
        .order(31)
        .keys(&["J"])
        .repeats()
        .help("Back to the sensor tick before"),
    Action::new(PHYSICS_STEP, "Physics step")
        .group(RUN_MENU)
        .order(32)
        .keys(&["Shift+L"])
        .repeats()
        .help("One physics step on"),
    Action::new(PHYSICS_STEP_BACK, "Physics step back")
        .group(RUN_MENU)
        .order(33)
        .keys(&["Shift+J"])
        .repeats()
        .help("One physics step back"),
    Action::new(SLOWER, "Slower")
        .group(RUN_MENU)
        .order(40)
        .keys(&["Minus"])
        .help("Half the playback speed, down to 1/8x"),
    Action::new(FASTER, "Faster")
        .group(RUN_MENU)
        .order(41)
        .keys(&["Plus", "Equals"])
        .help("Twice the playback speed, up to 16x"),
];

/// The playback speeds [`SLOWER`] and [`FASTER`] stop at.
const SPEED_MIN: f32 = 0.125;
const SPEED_MAX: f32 = 16.0;

/// Why the run's keys rest while the file dialog is open.
const PICKER_OPEN: &str = "A file dialog is open";
/// Why the shell's light and dark switch is off.
const DARK_ONLY: &str = "The app draws in the timeline's dark look only";

/// The version of the saved layout's views: a layout saved with another opens as the default layout. Version 1
/// has no Playback and Sound views; their controls sit on the bottom bar.
const LAYOUT_VERSION: u32 = 1;

/// The storage key of the timeline's layout, one for every tape: its lanes are keyed by track identity.
pub(crate) const TIMELINE_LAYOUT_KEY: &str = "mmsim-gui.timeline-layout";

/// The shell's options: the app's name, its build, views, actions and default layout, the colours of the
/// timeline's dark look.
pub(crate) fn options() -> ShellOptions {
    let build = ve_basics::BuildInfo {
        name: "mmsim-gui",
        ..ve_basics::build_info!()
    };
    let mut options = ShellOptions::new("Micromouse Sim", build)
        .description("Cornering physics and solver studio")
        .views(VIEWS)
        .actions(ACTIONS)
        .default_layout(default_layout)
        .layout_version(LAYOUT_VERSION);
    options.shell = options.shell.fixed_colors(ColorSource::Fixed(C.accent));
    options
}

/// The timeline across the whole width at the bottom; above it the maze view, the setup as tabs on its left and the
/// readings on its right. The shares are points at the window's first size, 1260 by 820.
fn default_layout() -> Layout {
    let view = |share: f32, key: &'static str| (share, Layout::View(key));
    let setup = [MAZE, ROBOT, SOLVER, DISPLAY].map(Layout::View);
    Layout::Vertical(vec![
        (
            360.0,
            Layout::Horizontal(vec![
                (312.0, Layout::Tabs(setup.into())),
                view(668.0, MAZE_VIEW),
                view(280.0, TELEMETRY),
            ]),
        ),
        view(382.0, TIMELINE),
    ])
}

impl MicromouseGuiApp {
    /// The shell on `ctx`, its layout and settings and the timeline's layout restored from `load` when given.
    pub(crate) fn open_shell(
        &mut self,
        ctx: &egui::Context,
        load: Option<&dyn ve_app::ve_shell::Load>,
    ) {
        self.open_shell_with(ctx, load, options());
    }

    /// [`Self::open_shell`] with `options` in place of the app's.
    pub(crate) fn open_shell_with(
        &mut self,
        ctx: &egui::Context,
        load: Option<&dyn ve_app::ve_shell::Load>,
        options: ShellOptions,
    ) {
        let cx = ve_app::prelude::Context::new(Box::new(()));
        let mut shell = Shell::with_load(ctx, load, cx, options);
        let actions = shell.actions_mut();
        // spirit-level: allow(U0005) the Err is the reason, shown on the action's menu entry
        actions.set_enabled(ve_app::THEME, Err(DARK_ONLY.into()));
        let saved = load.and_then(|l| l.get_string(TIMELINE_LAYOUT_KEY));
        if let Some(Err(why)) = saved.map(|s| self.timeline.load_layout(&s)) {
            let text = format!(
                "The timeline starts with its default layout: the saved one does not read, {why}"
            );
            shell.messages().push(Message::new(Tone::Warn, text));
        }
        self.shell = Some(shell);
    }

    /// Saves the shell's layout and settings and the timeline's layout into `store`.
    pub(crate) fn save_state(&mut self, store: &mut dyn ve_app::ve_shell::Save) {
        if let Some(shell) = &mut self.shell {
            shell.save(store);
        }
        match self.timeline.save_layout() {
            Ok(saved) => store.set_string(TIMELINE_LAYOUT_KEY, saved),
            Err(e) => {
                let why = format!("Cannot save the timeline's layout: {e:?}");
                self.banner_message = Some((why, true));
            }
        }
    }

    /// Draws the shell with the views and the bottom bar's run controls into the root `ui`, then runs the actions
    /// fired in it and does what was done on the bar.
    pub(crate) fn show_shell(&mut self, ui: &mut egui::Ui) {
        if self.shell.is_none() {
            self.open_shell(&ui.ctx().clone(), None);
        }
        let Some(mut shell) = self.shell.take() else {
            return;
        };
        self.tell_banner(&shell);
        self.sync_actions(&mut shell);
        let mut bar = self.bar();
        let out = shell.show_views(ui, bar.slots(ve_app::Slots::new()), self);
        self.shell = Some(shell);
        for fired in out.fired {
            self.run_action(fired.id);
        }
        let shift = ui.input(|i| i.modifiers.shift);
        self.bar_done(bar, &out.bottom, shift);
    }

    /// Puts a new banner on the bottom bar's messages.
    fn tell_banner(&mut self, shell: &Shell) {
        if self.banner_told == self.banner_message {
            return;
        }
        if let Some((text, is_err)) = &self.banner_message {
            let tone = if *is_err { Tone::Crit } else { Tone::Neutral };
            shell.messages().push(Message::new(tone, text.clone()));
        }
        self.banner_told.clone_from(&self.banner_message);
    }

    /// The run's actions as the app stands: Play checked while it plays, every one resting while the file dialog
    /// is open.
    fn sync_actions(&self, shell: &mut Shell) {
        let actions = shell.actions_mut();
        actions.set_checked(PLAY, self.playing);
        let enabled = match self.picker {
            Some(_) => Err(PICKER_OPEN.into()),
            None => Ok(()),
        };
        for action in &ACTIONS {
            // spirit-level: allow(U0005) the Err of `enabled` is the reason, shown on the action's menu entry
            actions.set_enabled(action.id(), enabled.clone());
        }
    }

    /// Runs the app's action `id`.
    pub(crate) fn run_action(&mut self, id: &str) {
        match id {
            PLAY => self.play_pause(),
            RESET => self.rebuild_simulation(false),
            SLOWER => self.playback_speed = (self.playback_speed * 0.5).max(SPEED_MIN),
            FASTER => self.playback_speed = (self.playback_speed * 2.0).min(SPEED_MAX),
            STEP => self.step_tick(),
            STEP_BACK => self.step_tick_back(),
            PHYSICS_STEP => self.step_once(),
            PHYSICS_STEP_BACK => self.step_once_back(),
            _ => {}
        }
    }

    /// Plays or pauses the run; a finished live run starts again, playing.
    pub(crate) fn play_pause(&mut self) {
        if self.session.is_finished() && self.place == Place::Live {
            self.rebuild_simulation(true);
        } else {
            self.playing = !self.playing;
        }
    }
}

impl Views for MicromouseGuiApp {
    fn ui(&mut self, key: &str, ui: &mut egui::Ui) {
        match key {
            MAZE_VIEW => {
                egui::Frame::NONE
                    .fill(theme::CANVAS)
                    .show(ui, |ui| self.draw_maze_canvas(ui));
            }
            TIMELINE => self.show_timeline(ui),
            MAZE => padded(ui, |ui| self.maze_card(ui)),
            ROBOT => padded(ui, |ui| self.robot_card(ui)),
            SOLVER => padded(ui, |ui| {
                self.solver_card(ui);
                self.show_starting(ui);
            }),
            TELEMETRY => padded(ui, |ui| self.telemetry_card(ui)),
            DISPLAY => padded(ui, |ui| self.display_card(ui)),
            _ => {
                ui.weak(format!("mmsim-gui has no view {key}"));
            }
        }
    }

    fn frame_spec(&self, key: &str) -> ve_app::prelude::FrameSpec {
        // the maze view and the timeline take the room they are given; the rest scroll in a small tile
        let scroll = !matches!(key, MAZE_VIEW | TIMELINE);
        ve_app::prelude::FrameSpec {
            scroll: egui::Vec2b::new(false, scroll),
            ..Default::default()
        }
    }
}

/// `contents` with a margin.
fn padded(ui: &mut egui::Ui, contents: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::NONE
        .inner_margin(egui::Margin::same(10))
        .show(ui, |ui| {
            contents(ui);
        });
}

#[cfg(test)]
mod tests;
