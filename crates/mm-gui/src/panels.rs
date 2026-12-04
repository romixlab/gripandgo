//! The side panel with the maze, robot, solver and telemetry cards, and the playback bar.

use crate::app::{MicromouseGuiApp, NamedEntry};
use crate::picker::{FilePickerModal, PickerPurpose};
use crate::presets::default_algo_browse_dir;
use crate::theme::{self, C, THEME};
use crate::timeline::Playhead;
use crate::timeline::link::FrameClock;
use eframe::egui::{self, Color32, CornerRadius, Rect, RichText, Sense, Stroke, Vec2};
use eventfull_time::Tick;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::quantity::of_number;
use mm_core::render2d::{RenderOptions, render_run_png};
use mm_core::sim::{FrameSnapshot, TrailColorMode};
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

    /// Asks for the `--screenshot-after-sec` capture once the run is that far, and saves it when it comes; true when
    /// saved, and the window closes.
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
        if !*requested && self.session.sim_time_s >= trigger_sec {
            *requested = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
        }
        false
    }

    /// Advance simulation or playback scrubber smoothly.
    fn advance_playback(&mut self, ctx: &egui::Context) {
        let raw_dt = ctx.input(|i| i.stable_dt).clamp(0.001, 0.05);
        if !self.playing || self.edit_walls_mode {
            return;
        }
        if let Some(cur_idx) = self.scrub_frame {
            // Replay historical frames first before resuming live physics
            let target_t = self
                .session
                .frames
                .get(cur_idx)
                .map(|f| f.time_s + raw_dt * self.playback_speed)
                .unwrap_or(0.0);
            self.scrub_frame = self
                .session
                .frames
                .iter()
                .position(|f| f.time_s >= target_t);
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
            &self.maze_presets,
            self.selected_maze_idx,
            current_label,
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
        if ui.button("Random 16x16").clicked() {
            self.random_seed_counter += 7;
            self.maze = Maze::generate_solvable(16, 16, self.random_seed_counter);
            self.selected_maze_idx = usize::MAX;
            self.rebuild_simulation(false);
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
            &self.robot_presets,
            self.selected_robot_idx,
            cur_robot_lbl,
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
        let cur_algo_lbl = self
            .algo_presets
            .get(self.selected_algo_idx)
            .map(|e| e.label.as_str())
            .unwrap_or(&self.session.algorithm_name);
        let picked_algo = preset_combo(
            ui,
            "algo_combo",
            &self.algo_presets,
            self.selected_algo_idx,
            cur_algo_lbl,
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
        if let Some(f) = self.active_frame().cloned() {
            self.telemetry(ui, &f);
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

    /// The status line, the metrics and the tyre grip bar of frame `f`.
    fn telemetry(&self, ui: &mut egui::Ui, f: &FrameSnapshot) {
        let status_color = if f.is_slipping { C.error } else { C.ink };

        ui.label(
            RichText::new(&f.status_text)
                .strong()
                .size(12.5)
                .color(status_color),
        );
        ui.add_space(6.0);

        egui::Grid::new("telemetry_grid")
            .num_columns(2)
            .spacing([14.0, 4.0])
            .show(ui, |ui| {
                metric_row(ui, "Run Time", &format!("{:.2} s", f.time_s));
                let goal_txt = self
                    .session
                    .first_goal_time_s
                    .map(|t| format!("{t:.2} s"))
                    .unwrap_or_else(|| "Searching...".into());
                metric_row(ui, "First Goal", &goal_txt);
                metric_row(ui, "Speed", &format!("{:.2} m/s", f.speed_mps));
                metric_row(
                    ui,
                    "Cornering",
                    &format!("{:.2} G (slip {:.0}°)", f.lateral_g, f.slip_angle_deg),
                );
                metric_row(ui, "Wall Hits", &format!("{}", f.collision_count));
            });

        ui.add_space(8.0);
        grip_bar(ui, f);
    }

    fn export_png(&mut self) {
        let out = self.root_dir.join("last_run_trail.png");
        let opts = RenderOptions {
            width_px: 1200,
            height_px: 1200,
            trail_mode: self.trail_mode,
            show_sensors: self.show_sensors,
            up_to_frame: Some(self.active_frame_index()),
        };
        match render_run_png(
            &out,
            &self.session.maze,
            &self.session.cad,
            &self.session.frames,
            &opts,
        ) {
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

                    ui.add_space(12.0);
                    self.scrubber(ui);
                });
            });
    }

    /// The timeline over the tape, its cursor at the frame shown; a cursor the person puts there scrubs the maze view
    /// to the frame at its time.
    fn show_timeline(&mut self, ui: &mut egui::Ui) {
        let clock = FrameClock::of(&self.session.settings);
        let playhead = Playhead {
            at: self
                .active_frame()
                .map_or(Tick(0), |f| clock.tick_of(f.time_s)),
            end: clock.tick_of(self.session.sim_time_s),
            live: self.playing && self.scrub_frame.is_none() && !self.edit_walls_mode,
        };
        let Some(store) = self.recording.store() else {
            return;
        };
        if let Some(t) = self.timeline.show(ui, store, playhead) {
            self.playing = false;
            self.scrub_frame = clock.scrub_frame_at(&self.session.frames, t);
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
            if self.session.is_finished() && self.scrub_frame.is_none() {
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

        if ui
            .add_sized([64.0, 32.0], egui::Button::new("⏭ Step"))
            .on_hover_text("Advance one sensor tick")
            .clicked()
        {
            self.playing = false;
            match self.scrub_frame {
                Some(idx) if idx + 1 < self.session.frames.len() => {
                    self.scrub_frame = Some(idx + 1);
                }
                _ => {
                    self.scrub_frame = None;
                    self.advance(self.session.settings.sensor_period_s());
                }
            }
        }
    }

    /// Timeline scrubber across recorded trail frames
    fn scrubber(&mut self, ui: &mut egui::Ui) {
        let total_frames = self.session.frames.len();
        let mut cur_idx = self.active_frame_index();
        let cur_frame = self.session.frames.get(cur_idx);
        let (true, Some(cur_frame), Some(last_frame)) =
            (total_frames > 1, cur_frame, self.session.frames.last())
        else {
            return;
        };
        let max_idx = total_frames - 1;
        let cur_t = cur_frame.time_s;
        let max_t = last_frame.time_s;
        ui.spacing_mut().slider_width = (ui.available_width() - 115.0).max(80.0);
        if ui
            .add(egui::Slider::new(&mut cur_idx, 0..=max_idx).show_value(false))
            .changed()
        {
            self.playing = false;
            self.scrub_frame = if cur_idx >= max_idx {
                None
            } else {
                Some(cur_idx)
            };
        }
        ui.label(
            RichText::new(format!("{cur_t:.1}s / {max_t:.1}s"))
                .monospace()
                .size(11.5)
                .color(C.ink3),
        );
    }
}

/// A combo box of `presets` with `selected` marked, showing `current_label`; the preset picked, if any.
fn preset_combo(
    ui: &mut egui::Ui,
    id: &str,
    presets: &[NamedEntry],
    selected: usize,
    current_label: &str,
) -> Option<usize> {
    let mut picked = None;
    egui::ComboBox::from_id_salt(id)
        .width(ui.available_width())
        .selected_text(current_label)
        .show_ui(ui, |ui| {
            for (idx, item) in presets.iter().enumerate() {
                if ui.selectable_label(selected == idx, &item.label).clicked() {
                    picked = Some(idx);
                }
            }
        });
    picked
}

/// The tyre grip load of frame `f` as a bar, red while slipping.
fn grip_bar(ui: &mut egui::Ui, f: &FrameSnapshot) {
    let grip_frac = f.traction_utilization.clamp(0.0, 1.0);
    let (bar_col, text_col) = if f.is_slipping {
        (C.error, C.error)
    } else if f.traction_utilization > 0.75 {
        (C.warn, C.warn)
    } else {
        (C.ink3, C.ink2)
    };
    ui.horizontal(|ui| {
        ui.label(RichText::new("Tire Grip Load").size(11.0).color(C.ink3));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let right_txt = if f.is_slipping {
                format!("SLIPPING ({:.0}%)", f.traction_utilization * 100.0)
            } else {
                format!("{:.0}%", f.traction_utilization * 100.0)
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
