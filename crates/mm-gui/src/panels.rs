//! The side panel with the maze, robot, solver and telemetry cards, and the playback bar.

use crate::app::MicromouseGuiApp;
use crate::picker::{FilePickerModal, PickerPurpose};
use crate::presets::{SolverEntry, default_algo_browse_dir};
use crate::theme::{self, C, THEME};
use crate::timeline::Playhead;
use crate::timeline::link::Place;
use eframe::egui::text::LayoutJob;
use eframe::egui::{
    self, Align, Color32, CornerRadius, FontSelection, Rect, RichText, Sense, Stroke, Vec2,
    WidgetText,
};
use eventfull_time::Tick;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::quantity::of_number;
use mm_core::render2d::{RenderOptions, RobotMark, RunPicture, render_run_png};
use mm_core::sim::TrailColorMode;
use mm_tape::{RobotAt, StepClock};
use std::path::Path;

/// The playback speeds the bar offers, with their labels.
const SPEED_PRESETS: [(f32, &str); 6] = [
    (0.25, "0.25x"),
    (0.5, "0.5x"),
    (1.0, "1x"),
    (2.0, "2x"),
    (5.0, "5x"),
    (10.0, "10x"),
];

/// How often the window looks for a solver being started.
const STARTING_POLL: std::time::Duration = std::time::Duration::from_millis(50);

/// The sensor rate slider's hint.
const SENSOR_RATE_HINT: &str = "The solver's tick rate. The solver takes it when a run starts, so a new rate restarts the run.";

/// What the robot's sliders changed.
#[derive(Default)]
struct SliderChanges {
    /// The weight or the grip, which the run takes as it goes.
    robot: bool,
    /// The sensor rate set, which takes a new run.
    sensor_hz: Option<f32>,
}

impl MicromouseGuiApp {
    pub(crate) fn render_ui(&mut self, ui: &mut egui::Ui) {
        let ctx = &ui.ctx().clone();
        // the panels write in eventfull's fonts: nothing is drawn until they are bound, from the second frame on
        if !theme::apply(ctx) {
            return;
        }
        if self.take_screenshot(ctx) {
            return;
        }
        self.take_started();
        if self.starter.starting().is_some() {
            ctx.request_repaint_after(STARTING_POLL);
        }
        self.handle_shortcuts(ctx);
        self.advance_playback(ctx);
        self.sync_shown();
        self.sync_sound();

        self.show_sidebar(ui);
        self.show_playback_bar(ui);
        self.show_timeline(ui);

        // Main 2D Rendered Maze View
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(theme::CANVAS))
            .show(ui, |ui| {
                self.draw_maze_canvas(ui);
            });

        // Optional clean built-in File Picker Modal
        self.show_file_picker_modal(ctx);
    }

    /// Asks for the `--screenshot-after-sec` capture once the run is that far, or has stopped short of it, and saves it
    /// when it comes; true when saved, and the window closes.
    fn take_screenshot(&mut self, ctx: &egui::Context) -> bool {
        let Some((trigger_sec, ref out_path, ref mut requested)) = self.auto_screenshot else {
            return false;
        };
        let out_clone = out_path.clone();
        let got_shot = ctx.input(|i| {
            for ev in &i.events {
                if let egui::Event::Screenshot { image, .. } = ev {
                    save_screenshot(&out_clone, image);
                    return true;
                }
            }
            false
        });
        if got_shot {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return true;
        }
        // a run that stopped before the time asked for, at its end or paused, is captured as it stands
        let stopped = !self.playing && self.starter.starting().is_none();
        if !*requested && (self.session.sim_time_s >= trigger_sec || stopped) {
            *requested = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
        }
        if *requested {
            // the capture comes with a later frame, also when nothing else asks for one
            ctx.request_repaint();
        }
        false
    }

    /// Advance simulation or playback scrubber smoothly.
    fn advance_playback(&mut self, ctx: &egui::Context) {
        let raw_dt = ctx.input(|i| i.stable_dt).clamp(0.001, 0.05);
        if !self.playing || self.edit_walls_mode {
            return;
        }
        if self.place != Place::Live {
            // replay the tape up to its newest step before the run goes on, on the sound's clock while it plays
            let seconds = f64::from(raw_dt * self.playback_speed);
            let heard = self.sound.heard();
            let place = self.shown.steps().map_or(Place::Live, |s| match heard {
                Some(t) => s.played(Place::At(t), 0.0),
                None => s.played(self.place, seconds),
            });
            self.show_place(place);
        } else if !self.session.is_finished() {
            let sim_dt = (raw_dt * self.playback_speed).min(0.25);
            self.advance(sim_dt);
        } else {
            self.playing = false;
        }
        ctx.request_repaint();
    }

    /// Left Control Panel — clean, well-organized, zero clutter
    fn show_sidebar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::left("controls_sidebar")
            .exact_size(292.0)
            .resizable(false)
            .frame(
                egui::Frame::NONE
                    .fill(C.surface)
                    .inner_margin(egui::Margin::same(14)),
            )
            .show(ui, |ui| {
                ui.label(
                    RichText::new("Micromouse Sim")
                        .font(theme::title_font())
                        .color(C.ink),
                );
                ui.add_space(2.0);
                ui.label(
                    RichText::new("Cornering Physics & Solver Studio")
                        .size(11.5)
                        .color(C.ink3),
                );
                ui.add_space(10.0);

                egui::ScrollArea::vertical().show(ui, |ui| {
                    card_frame(ui, "1. Maze", |ui| self.maze_card(ui));
                    ui.add_space(10.0);
                    card_frame(ui, "2. Robot (3D CAD & Grip)", |ui| self.robot_card(ui));
                    ui.add_space(10.0);
                    card_frame(ui, "3. Solver (C / C++ / Rust)", |ui| self.solver_card(ui));
                    ui.add_space(10.0);
                    card_frame(ui, "4. Live Run Telemetry", |ui| {
                        self.telemetry_card(ui);
                    });
                    self.show_starting(ui);
                    self.show_banner(ui);
                });
            });
    }

    fn maze_card(&mut self, ui: &mut egui::Ui) {
        let current_label = self
            .maze_presets
            .get(self.selected_maze_idx)
            .map(|e| e.label.as_str())
            .unwrap_or(&self.maze.name);
        let picked_maze = preset_combo(
            ui,
            "maze_combo",
            self.maze_presets.iter().map(|e| e.label.as_str().into()),
            self.selected_maze_idx,
            current_label.into(),
        );
        if let Some(idx) = picked_maze
            && let Some(p) = self.maze_presets.get(idx).and_then(|e| e.path.as_deref())
            && let Ok(m) = Maze::load_from_path(p)
        {
            self.selected_maze_idx = idx;
            self.maze = m;
            self.rebuild_simulation(false);
        }

        ui.add_space(6.0);
        ui.horizontal(|ui| self.maze_buttons(ui));
        self.maze_id_row(ui);

        if self.edit_walls_mode {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Click any cell border to toggle walls.")
                        .size(11.0)
                        .color(theme::EDIT),
                );
                if ui.small_button("Save…").clicked() {
                    self.picker = Some(FilePickerModal {
                        purpose: PickerPurpose::SaveMaze,
                        current_dir: self.root_dir.join("assets").join("mazes"),
                        save_filename: "custom_16x16.maze".to_owned(),
                        extensions: &["maze", "toml", "json"],
                        title: "Save Custom Maze",
                    });
                }
            });
        }
    }

    fn maze_buttons(&mut self, ui: &mut egui::Ui) {
        if ui.button("Load…").clicked() {
            self.picker = Some(FilePickerModal {
                purpose: PickerPurpose::LoadMaze,
                current_dir: self.root_dir.join("assets").join("mazes"),
                save_filename: String::new(),
                extensions: &["maze", "txt", "toml", "json"],
                title: "Select Maze File (.maze, .toml, .json)",
            });
        }
        if ui
            .button("Random")
            .on_hover_text("A 16x16 maze of a random seed")
            .clicked()
        {
            self.random_maze();
        }
        if ui
            .button("Next")
            .on_hover_text(
                "The 16x16 maze of the next seed in order, from 1: the same sequence every session",
            )
            .clicked()
        {
            self.next_maze();
        }
        let edit_btn = if self.edit_walls_mode {
            egui::Button::new(RichText::new("Done Editing").color(C.on_accent)).fill(theme::EDIT)
        } else {
            egui::Button::new("Edit Walls")
        };
        if ui.add(edit_btn).clicked() {
            self.edit_walls_mode = !self.edit_walls_mode;
            if self.edit_walls_mode {
                self.playing = false;
            } else {
                self.rebuild_simulation(false);
            }
        }
    }

    fn robot_card(&mut self, ui: &mut egui::Ui) {
        let cur_robot_lbl = self
            .robot_presets
            .get(self.selected_robot_idx)
            .map(|e| e.label.as_str())
            .unwrap_or(&self.robot.name);
        let picked_robot = preset_combo(
            ui,
            "robot_combo",
            self.robot_presets.iter().map(|e| e.label.as_str().into()),
            self.selected_robot_idx,
            cur_robot_lbl.into(),
        );
        if let Some(idx) = picked_robot
            && let Some(p) = self.robot_presets.get(idx).and_then(|e| e.path.as_deref())
            && let Ok((prof, cad_m)) = RobotProfile::load_toml(p)
        {
            self.selected_robot_idx = idx;
            self.kinetic_grip_ratio =
                (prof.mu_kinetic.get() / prof.mu_static.get().max(0.1)).clamp(0.5, 0.9);
            self.robot = prof;
            self.cad = cad_m;
            self.rebuild_simulation(false);
        }

        ui.add_space(5.0);
        ui.label(
            RichText::new(format!(
                "{} • {:.0} × {:.0} × {:.0} mm",
                self.cad.source_name,
                self.cad.length_m * 1000.0,
                self.cad.width_m * 1000.0,
                self.cad.height_m * 1000.0
            ))
            .size(11.0)
            .color(C.ink3),
        );
        ui.add_space(4.0);
        if ui
            .add_sized(
                [ui.available_width(), 24.0],
                egui::Button::new("Load 3D CAD (.stl / .obj)…"),
            )
            .clicked()
        {
            self.picker = Some(FilePickerModal {
                purpose: PickerPurpose::LoadCad,
                current_dir: self.root_dir.join("assets").join("models"),
                save_filename: String::new(),
                extensions: &["stl", "obj", "toml"],
                title: "Load 3D CAD Model (.stl, .obj) or Profile (.toml)",
            });
        }

        ui.add_space(8.0);
        let changed = self.robot_sliders(ui);
        if changed.robot {
            self.session.robot = self.robot.clone();
        }
        if let Some(sensor_hz) = changed.sensor_hz {
            self.set_sensor_hz(sensor_hz);
        }
    }

    /// The weight, grip and sensor rate sliders, and what changed.
    fn robot_sliders(&mut self, ui: &mut egui::Ui) -> SliderChanges {
        let mut mass_g = self.robot.mass.get() * 1000.0;
        let mut mu_static = self.robot.mu_static.get();
        let mut changed = SliderChanges::default();

        ui.spacing_mut().slider_width = 112.0;
        egui::Grid::new("robot_physics_sliders")
            .num_columns(2)
            .spacing([10.0, 6.0])
            .show(ui, |ui| {
                ui.label("Weight");
                if ui
                    .add(
                        egui::Slider::new(&mut mass_g, 30.0..=260.0)
                            .suffix(" g")
                            .fixed_decimals(0),
                    )
                    .changed()
                {
                    self.robot.mass = of_number(mass_g / 1000.0);
                    changed.robot = true;
                }
                ui.end_row();

                ui.label("Tire Grip");
                if ui
                    .add(
                        egui::Slider::new(&mut mu_static, 0.25..=1.50)
                            .prefix("μ=")
                            .fixed_decimals(2),
                    )
                    .changed()
                {
                    self.robot.mu_static = of_number(mu_static);
                    self.robot.mu_kinetic =
                        of_number((mu_static * self.kinetic_grip_ratio).max(0.05));
                    changed.robot = true;
                }
                ui.end_row();

                ui.label("Sensors").on_hover_text(SENSOR_RATE_HINT);
                let rate = ui
                    .add(
                        egui::Slider::new(&mut self.sensor_hz, 20.0..=200.0)
                            .suffix(" Hz")
                            .fixed_decimals(0),
                    )
                    .on_hover_text(SENSOR_RATE_HINT);
                // a drag restarts the run once, where it ends
                if rate.drag_stopped() || (rate.changed() && !rate.dragged()) {
                    changed.sensor_hz = Some(self.sensor_hz);
                }
                ui.end_row();
            });
        changed
    }

    fn solver_card(&mut self, ui: &mut egui::Ui) {
        let style = ui.style().clone();
        let current = self.algo_presets.get(self.selected_algo_idx).map_or_else(
            || self.session.algorithm_name.as_str().into(),
            |e| solver_label(&style, e),
        );
        let picked_algo = preset_combo(
            ui,
            "algo_combo",
            self.algo_presets.iter().map(|e| solver_label(&style, e)),
            self.selected_algo_idx,
            current,
        );
        if let Some(idx) = picked_algo {
            self.selected_algo_idx = idx;
            self.banner_message = None;
            self.rebuild_simulation(false);
        }

        ui.add_space(5.0);
        ui.horizontal(|ui| {
            if ui.button("Load .c / .cpp / .rs / .so…").clicked() {
                self.picker = Some(FilePickerModal {
                    purpose: PickerPurpose::LoadAlgo,
                    current_dir: default_algo_browse_dir(&self.root_dir),
                    save_filename: String::new(),
                    extensions: &["c", "cpp", "cc", "toml", "rs", "so"],
                    title: "Select C, C++, Rust (Cargo.toml), or .so Algorithm",
                });
            }
            if ui.button("Reload").clicked() {
                self.banner_message = None;
                self.rebuild_simulation(false);
            }
        });
    }

    fn telemetry_card(&mut self, ui: &mut egui::Ui) {
        if let (Some(robot), Some(steps)) = (self.shown.robot(), self.shown.steps()) {
            self.telemetry(ui, robot, steps.clock);
        }

        ui.add_space(8.0);
        ui.separator();
        ui.add_space(4.0);

        ui.checkbox(&mut self.show_sensors, "Show rangefinder rays");
        ui.horizontal(|ui| {
            ui.label("Trail:");
            ui.selectable_value(
                &mut self.trail_mode,
                TrailColorMode::RunProgress,
                "Run Progress",
            );
            ui.selectable_value(
                &mut self.trail_mode,
                TrailColorMode::SpeedAndGrip,
                "Speed & Grip",
            );
        });

        ui.add_space(4.0);
        if ui.small_button("Export 2D Run PNG").clicked() {
            self.export_png();
        }
    }

    /// The status line, the metrics and the tyre grip bar of `robot`, at tick `at`.
    /// The robot of the run shown at its step, times from the run's start on `clock`.
    fn telemetry(&self, ui: &mut egui::Ui, robot: &RobotAt, clock: StepClock) {
        let at = clock.tick_of(robot.step);
        let status_color = if robot.slipping { C.error } else { C.ink };

        ui.label(
            RichText::new(&robot.status)
                .strong()
                .size(12.5)
                .color(status_color),
        );
        ui.add_space(6.0);

        egui::Grid::new("telemetry_grid")
            .num_columns(2)
            .spacing([14.0, 4.0])
            .show(ui, |ui| {
                metric_row(
                    ui,
                    "Run Time",
                    &format!("{:.3} s", clock.seconds_of(robot.step)),
                );
                let goal_txt = self
                    .shown
                    .first_goal()
                    .filter(|&goal| goal <= at)
                    .map(|goal| format!("{:.2} s", since_start(clock, goal)))
                    .unwrap_or_else(|| "Searching...".into());
                metric_row(ui, "First Goal", &goal_txt);
                metric_row(ui, "Speed", &format!("{:.2} m/s", robot.speed_mps()));
                metric_row(
                    ui,
                    "Cornering",
                    &cornering(robot.lateral_g, robot.slip_angle_deg),
                );
                metric_row(ui, "Wall Hits", &format!("{}", robot.wall_hits));
            });

        ui.add_space(8.0);
        grip_bar(ui, robot);
    }

    /// Saves the run up to the step shown as a PNG, its trail and robot read from the tape.
    fn export_png(&mut self) {
        let out = self.root_dir.join("last_run_trail.png");
        let opts = RenderOptions {
            width_px: 1200,
            height_px: 1200,
            trail_mode: self.trail_mode,
            show_sensors: self.show_sensors,
        };
        let robot = self.shown.robot();
        let step = robot.map_or(0, |r| r.step);
        let picture = RunPicture {
            maze: &self.session.maze,
            cad: &self.session.cad,
            trail: self.shown.trail(0..=step),
            robot: robot.map(|r| RobotMark {
                pose: r.pose,
                slipping: r.slipping,
            }),
        };
        match render_run_png(&out, &picture, &opts) {
            Ok(()) => {
                self.banner_message = Some((format!("Saved {}", out.display()), false));
            }
            Err(e) => self.banner_message = Some((e, true)),
        }
    }

    /// The solver being built and started, while one is.
    fn show_starting(&self, ui: &mut egui::Ui) {
        let Some(solver) = self.starter.starting() else {
            return;
        };
        ui.add_space(8.0);
        note_frame(C.raised, C.line).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spinner();
                let text = format!("Building and starting {solver}…");
                ui.label(RichText::new(text).size(11.0).color(C.ink2));
            });
        });
    }

    fn show_banner(&self, ui: &mut egui::Ui) {
        let Some((ref msg, is_err)) = self.banner_message else {
            return;
        };
        ui.add_space(8.0);
        let (fill, ink) = if is_err {
            (C.error_bg, C.error)
        } else {
            (C.raised, C.ink2)
        };
        note_frame(fill, if is_err { C.error } else { C.line }).show(ui, |ui| {
            ui.label(RichText::new(msg).size(11.0).color(ink));
        });
    }

    /// Bottom Playback & Timeline Bar
    fn show_playback_bar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::bottom("playback_bar")
            .exact_size(54.0)
            .frame(
                egui::Frame::NONE
                    .fill(C.surface)
                    .inner_margin(egui::Margin::symmetric(16, 10)),
            )
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    self.transport_buttons(ui);

                    ui.add_space(10.0);
                    ui.label(RichText::new("Speed:").size(12.0).color(C.ink3));
                    for &(spd, lbl) in &SPEED_PRESETS {
                        let active = (self.playback_speed - spd).abs() < 0.01;
                        if ui.selectable_label(active, lbl).clicked() {
                            self.playback_speed = spd;
                        }
                    }

                    ui.add_space(10.0);
                    self.sound_controls(ui);

                    ui.add_space(12.0);
                    self.scrubber(ui);
                });
            });
    }

    /// The timeline over the tape, its cursor at the place shown; a cursor the person puts there pauses the run and
    /// shows the step at its tick.
    fn show_timeline(&mut self, ui: &mut egui::Ui) {
        let playhead = self.playhead();
        self.stepped = false;
        let Some(store) = self.recording.store() else {
            return;
        };
        let bounds = crate::timeline::maze_bounds(&self.maze);
        let starts = self.recording.runs().iter().map(|r| r.start);
        self.timeline.mark_runs(starts);
        if let Some(t) = self.timeline.show(ui, store, playhead, bounds) {
            self.cursor_put(t);
        }
    }

    /// The person put the timeline's cursor at `t`: the run pauses and the maze view shows the step there, the cursor
    /// staying at `t`.
    pub(crate) fn cursor_put(&mut self, t: Tick) {
        self.playing = false;
        self.show_place(Place::At(t));
    }

    /// Where the timeline's cursor goes: at the place shown, the tape's live edge in view while the run plays live;
    /// the tape ends at the newest step of its newest run.
    pub(crate) fn playhead(&self) -> Playhead {
        let at = self.shown.steps().map_or(Tick(0), |s| s.tick(self.place));
        Playhead {
            at,
            end: self.recording.end().unwrap_or(at).max(at),
            live: self.playing && self.place == Place::Live && !self.edit_walls_mode,
            stepped: self.stepped,
        }
    }

    /// Play or pause, reset and step.
    fn transport_buttons(&mut self, ui: &mut egui::Ui) {
        let play_label = if self.playing {
            "⏸  Pause"
        } else {
            "▶  Play"
        };
        // the accent marks a run playing live, as it marks Live on the timeline
        let play = if self.playing {
            egui::Button::new(RichText::new(play_label).color(C.on_accent)).fill(C.accent)
        } else {
            egui::Button::new(RichText::new(play_label).color(C.ink))
        };
        if ui.add_sized([96.0, 32.0], play).clicked() {
            if self.session.is_finished() && self.place == Place::Live {
                self.rebuild_simulation(true);
            } else {
                self.playing = !self.playing;
            }
        }

        if ui
            .add_sized([68.0, 32.0], egui::Button::new("⏮ Reset"))
            .clicked()
        {
            self.rebuild_simulation(false);
        }

        let settings = &self.session.settings;
        let tick_ms = 1000.0 * settings.sensor_every_steps() as f32 / settings.physics_rate_hz();
        let step_ms = 1000.0 / settings.physics_rate_hz();
        let step_tip = format!(
            "Advance to the next sensor tick ({tick_ms:.0} ms), key L; J steps back\nShift+click, Shift+L, Shift+J: one physics step ({step_ms:.0} ms)\nK plays and pauses"
        );
        if ui
            .add_sized([64.0, 32.0], egui::Button::new("⏭ Step"))
            .on_hover_text(step_tip)
            .clicked()
        {
            if ui.input(|i| i.modifiers.shift) {
                self.step_once();
            } else {
                self.step_tick();
            }
        }
    }

    /// The scrubber across the run's physics steps on the tape.
    fn scrubber(&mut self, ui: &mut egui::Ui) {
        let Some(steps) = self.shown.steps().filter(|s| s.newest > 0) else {
            return;
        };
        let mut step = steps.step(self.place);
        ui.spacing_mut().slider_width = (ui.available_width() - 130.0).max(80.0);
        if ui
            .add(egui::Slider::new(&mut step, 0..=steps.newest).show_value(false))
            .changed()
        {
            self.playing = false;
            self.show_place(steps.scrubbed(step));
        }
        let cur_t = steps.clock.seconds_of(steps.step(self.place));
        let max_t = steps.clock.seconds_of(steps.newest);
        ui.label(
            RichText::new(format!("{cur_t:.3}s / {max_t:.3}s"))
                .monospace()
                .size(11.5)
                .color(C.ink3),
        );
    }
}

/// A combo box of the presets `labels` with `selected` marked, showing `current_label`; the preset picked, if any.
fn preset_combo(
    ui: &mut egui::Ui,
    id: &str,
    labels: impl Iterator<Item = WidgetText>,
    selected: usize,
    current_label: WidgetText,
) -> Option<usize> {
    let mut picked = None;
    egui::ComboBox::from_id_salt(id)
        .width(ui.available_width())
        .selected_text(current_label)
        .show_ui(ui, |ui| {
            for (idx, label) in labels.enumerate() {
                if ui.selectable_label(selected == idx, label).clicked() {
                    picked = Some(idx);
                }
            }
        });
    picked
}

/// The solver's name in the solver list, a built-in solver's marked so: it starts at once, with nothing to build.
fn solver_label(style: &egui::Style, entry: &SolverEntry) -> WidgetText {
    if !entry.is_builtin() {
        return entry.label.as_str().into();
    }
    let mut job = LayoutJob::default();
    let (name, mark) = (RichText::new(&entry.label), RichText::new("  built-in"));
    name.append_to(&mut job, style, FontSelection::Default, Align::Center);
    mark.small()
        .color(C.ink3)
        .append_to(&mut job, style, FontSelection::Default, Align::Center);
    job.into()
}

/// The cornering readout: lateral acceleration in g and the slip angle in degrees.
fn cornering(lateral_g: f32, slip_deg: f32) -> String {
    format!(
        "{} G (slip {}°)",
        rounded(lateral_g, 2),
        rounded(slip_deg, 0)
    )
}

/// `value` to `decimals` places, with no sign on a value that rounds to zero: "0", not "-0".
fn rounded(value: f32, decimals: usize) -> String {
    let text = format!("{value:.decimals$}");
    match text.strip_prefix('-') {
        Some(digits) if digits.bytes().all(|b| matches!(b, b'0' | b'.')) => digits.to_owned(),
        _ => text,
    }
}

/// Seconds from the run's start of tick `t`.
fn since_start(clock: StepClock, t: Tick) -> f64 {
    t.0.saturating_sub(clock.start().0) as f64 / 1e9
}

/// The tyre grip load of `robot` as a bar, red while slipping.
fn grip_bar(ui: &mut egui::Ui, robot: &RobotAt) {
    let grip_frac = robot.traction_use.clamp(0.0, 1.0);
    let (bar_col, text_col) = if robot.slipping {
        (C.error, C.error)
    } else if robot.traction_use > 0.75 {
        (C.warn, C.warn)
    } else {
        (C.ink3, C.ink2)
    };
    ui.horizontal(|ui| {
        ui.label(RichText::new("Tire Grip Load").size(11.0).color(C.ink3));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let right_txt = if robot.slipping {
                format!("SLIPPING ({:.0}%)", robot.traction_use * 100.0)
            } else {
                format!("{:.0}%", robot.traction_use * 100.0)
            };
            ui.label(
                RichText::new(right_txt)
                    .size(11.0)
                    .monospace()
                    .color(text_col),
            );
        });
    });
    let (bar_rect, _) =
        ui.allocate_exact_size(Vec2::new(ui.available_width(), 10.0), Sense::hover());
    let corner = THEME.sizes.corner_px;
    ui.painter().rect_filled(bar_rect, corner, C.raised);
    if grip_frac > 0.005 {
        let fill_w = (bar_rect.width() * grip_frac).max(6.0);
        let fill_rect = Rect::from_min_size(
            bar_rect.min,
            Vec2::new(fill_w.min(bar_rect.width()), bar_rect.height()),
        );
        ui.painter().rect_filled(fill_rect, corner, bar_col);
    }
}

/// Save a `--screenshot-after-sec` capture as PNG; a failure goes to stderr, as the app closes next.
#[expect(
    clippy::print_stderr,
    reason = "the app closes right after the capture, so stderr is the only place to report a failed save"
)]
fn save_screenshot(path: &Path, image: &egui::ColorImage) {
    let w = image.width() as u32;
    let h = image.height() as u32;
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for px in &image.pixels {
        rgba.extend_from_slice(&px.to_array());
    }
    let saved = std::fs::File::create(path)
        .map_err(|e| e.to_string())
        .and_then(|f| {
            let mut enc = png::Encoder::new(std::io::BufWriter::new(f), w, h);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header()
                .and_then(|mut wr| wr.write_image_data(&rgba))
                .map_err(|e| e.to_string())
        });
    if let Err(e) = saved {
        eprintln!("Failed to save screenshot '{}': {e}", path.display());
    }
}

pub(crate) fn card_frame(ui: &mut egui::Ui, title: &str, add_contents: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::NONE
        .fill(C.bg)
        .corner_radius(CornerRadius::same(THEME.sizes.corner_px as u8))
        .inner_margin(egui::Margin::same(10))
        .stroke(Stroke::new(THEME.sizes.hairline_px, C.line))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(title).font(THEME.caption_font()).color(C.ink));
            ui.add_space(5.0);
            add_contents(ui);
        });
}

pub(crate) fn metric_row(ui: &mut egui::Ui, key: &str, val: &str) {
    ui.label(RichText::new(key).size(11.5).color(C.ink3));
    ui.label(RichText::new(val).size(11.5).monospace().color(C.ink));
    ui.end_row();
}

/// The frame of a note under the cards: the solver being started, the banner.
fn note_frame(fill: Color32, stroke: Color32) -> egui::Frame {
    egui::Frame::NONE
        .fill(fill)
        .corner_radius(CornerRadius::same(THEME.sizes.corner_px as u8))
        .inner_margin(egui::Margin::same(8))
        .stroke(Stroke::new(THEME.sizes.hairline_px, stroke))
}

#[cfg(test)]
mod tests {
    use super::cornering;

    #[test]
    fn a_reading_that_rounds_to_zero_shows_no_sign() {
        assert_eq!(cornering(-0.001, -0.3), "0.00 G (slip 0°)");
        assert_eq!(cornering(-0.25, -4.6), "-0.25 G (slip -5°)");
        assert_eq!(cornering(0.5, 12.0), "0.50 G (slip 12°)");
    }
}
