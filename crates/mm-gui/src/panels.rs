//! The side panel with the maze, robot, solver and telemetry cards, and the playback bar.

use crate::app::MicromouseGuiApp;
use crate::picker::{FilePickerModal, PickerPurpose};
use crate::presets::default_algo_browse_dir;
use eframe::egui::{self, Color32, CornerRadius, Rect, RichText, Sense, Stroke, Vec2};
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use mm_core::quantity::of_number;
use mm_core::render2d::{RenderOptions, render_run_png};
use mm_core::sim::{SimulationSession, TrailColorMode};
use std::path::Path;

impl MicromouseGuiApp {
    pub(crate) fn render_ui(&mut self, ui: &mut egui::Ui) {
        let ctx = &ui.ctx().clone();
        // Save screenshot if requested via `--screenshot-after-sec`
        if let Some((trigger_sec, ref out_path, ref mut requested)) = self.auto_screenshot {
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
                return;
            }
            if !*requested && self.session.sim_time_s >= trigger_sec {
                *requested = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
            }
        }

        self.handle_shortcuts(ctx);

        // Advance simulation or playback scrubber smoothly
        let raw_dt = ctx.input(|i| i.stable_dt).clamp(0.001, 0.05);
        if self.playing && !self.edit_walls_mode {
            if let Some(cur_idx) = self.scrub_frame {
                // Replay historical frames first before resuming live physics
                let target_t = self
                    .session
                    .frames
                    .get(cur_idx)
                    .map(|f| f.time_s + raw_dt * self.playback_speed)
                    .unwrap_or(0.0);
                if let Some(next_idx) = self
                    .session
                    .frames
                    .iter()
                    .position(|f| f.time_s >= target_t)
                {
                    self.scrub_frame = Some(next_idx);
                } else {
                    self.scrub_frame = None;
                }
            } else if !self.session.is_finished() {
                let sim_dt = (raw_dt * self.playback_speed).min(0.25);
                self.advance(|session| session.advance_by(sim_dt));
            } else {
                self.playing = false;
            }
            ctx.request_repaint();
        }

        // Left Control Panel — clean, well-organized, zero clutter
        egui::Panel::left("controls_sidebar")
            .exact_size(292.0)
            .resizable(false)
            .frame(
                egui::Frame::NONE
                    .fill(Color32::from_rgb(18, 26, 43))
                    .inner_margin(egui::Margin::same(14))
                    .stroke(Stroke::new(1.0, Color32::from_rgb(38, 52, 79))),
            )
            .show(ui, |ui| {
                ui.label_header("Micromouse Sim");
                ui.add_space(2.0);
                ui.label(
                    RichText::new("Cornering Physics & Solver Studio")
                        .size(11.5)
                        .color(Color32::from_rgb(148, 163, 184)),
                );
                ui.add_space(10.0);

                egui::ScrollArea::vertical().show(ui, |ui| {
                    // 1. MAZE CARD
                    card_frame(ui, "1. Maze", |ui| {
                        let current_label = self
                            .maze_presets
                            .get(self.selected_maze_idx)
                            .map(|e| e.label.as_str())
                            .unwrap_or(&self.maze.name);

                        let mut picked_maze = None;
                        egui::ComboBox::from_id_salt("maze_combo")
                            .width(ui.available_width())
                            .selected_text(current_label)
                            .show_ui(ui, |ui| {
                                for (idx, item) in self.maze_presets.iter().enumerate() {
                                    if ui
                                        .selectable_label(
                                            self.selected_maze_idx == idx,
                                            &item.label,
                                        )
                                        .clicked()
                                    {
                                        picked_maze = Some(idx);
                                    }
                                }
                            });

                        if let Some(idx) = picked_maze
                            && let Some(p) =
                                self.maze_presets.get(idx).and_then(|e| e.path.as_deref())
                            && let Ok(m) = Maze::load_from_path(p)
                        {
                            self.selected_maze_idx = idx;
                            self.maze = m;
                            self.rebuild_simulation(false);
                        }

                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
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
                                self.maze =
                                    Maze::generate_solvable(16, 16, self.random_seed_counter);
                                self.selected_maze_idx = usize::MAX;
                                self.rebuild_simulation(false);
                            }
                            let edit_btn = egui::Button::new(
                                RichText::new(if self.edit_walls_mode {
                                    "Done Editing"
                                } else {
                                    "Edit Walls"
                                })
                                .color(if self.edit_walls_mode {
                                    Color32::from_rgb(16, 24, 39)
                                } else {
                                    Color32::from_rgb(226, 232, 240)
                                }),
                            )
                            .fill(if self.edit_walls_mode {
                                Color32::from_rgb(251, 191, 36)
                            } else {
                                Color32::from_rgb(38, 52, 79)
                            });
                            if ui.add(edit_btn).clicked() {
                                self.edit_walls_mode = !self.edit_walls_mode;
                                if self.edit_walls_mode {
                                    self.playing = false;
                                } else {
                                    self.rebuild_simulation(false);
                                }
                            }
                        });

                        if self.edit_walls_mode {
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new("Click any cell border to toggle walls.")
                                        .size(11.0)
                                        .color(Color32::from_rgb(251, 191, 36)),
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
                    });

                    ui.add_space(10.0);

                    // 2. ROBOT CAD & TRACTION CARD
                    card_frame(ui, "2. Robot (3D CAD & Grip)", |ui| {
                        let cur_robot_lbl = self
                            .robot_presets
                            .get(self.selected_robot_idx)
                            .map(|e| e.label.as_str())
                            .unwrap_or(&self.robot.name);

                        let mut picked_robot = None;
                        egui::ComboBox::from_id_salt("robot_combo")
                            .width(ui.available_width())
                            .selected_text(cur_robot_lbl)
                            .show_ui(ui, |ui| {
                                for (idx, item) in self.robot_presets.iter().enumerate() {
                                    if ui
                                        .selectable_label(
                                            self.selected_robot_idx == idx,
                                            &item.label,
                                        )
                                        .clicked()
                                    {
                                        picked_robot = Some(idx);
                                    }
                                }
                            });

                        if let Some(idx) = picked_robot
                            && let Some(p) =
                                self.robot_presets.get(idx).and_then(|e| e.path.as_deref())
                            && let Ok((prof, cad_m)) = RobotProfile::load_toml(p)
                        {
                            self.selected_robot_idx = idx;
                            self.kinetic_grip_ratio = (prof.mu_kinetic.get()
                                / prof.mu_static.get().max(0.1))
                            .clamp(0.5, 0.9);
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
                            .color(Color32::from_rgb(125, 211, 252)),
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
                        let mut mass_g = self.robot.mass.get() * 1000.0;
                        let mut mu_static = self.robot.mu_static.get();
                        let mut physics_changed = false;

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
                                    physics_changed = true;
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
                                    physics_changed = true;
                                }
                                ui.end_row();

                                ui.label("Sensors");
                                if ui
                                    .add(
                                        egui::Slider::new(&mut self.sensor_hz, 20.0..=200.0)
                                            .suffix(" Hz")
                                            .fixed_decimals(0),
                                    )
                                    .changed()
                                {
                                    physics_changed = true;
                                }
                                ui.end_row();
                            });

                        if physics_changed {
                            // Apply live to active session AND offer instant restart if run already started
                            self.session.robot = self.robot.clone();
                            self.session.settings.sensor_hz = self.sensor_hz;
                            if self.session.sim_time_s < 0.05 {
                                self.rebuild_simulation(self.playing);
                            }
                        }
                    });

                    ui.add_space(10.0);

                    // 3. ALGORITHM CARD (C / C++ / Rust)
                    card_frame(ui, "3. Solver (C / C++ / Rust)", |ui| {
                        let cur_algo_lbl = self
                            .algo_presets
                            .get(self.selected_algo_idx)
                            .map(|e| e.label.as_str())
                            .unwrap_or(&self.session.algorithm_name);

                        let mut picked_algo = None;
                        egui::ComboBox::from_id_salt("algo_combo")
                            .width(ui.available_width())
                            .selected_text(cur_algo_lbl)
                            .show_ui(ui, |ui| {
                                for (idx, item) in self.algo_presets.iter().enumerate() {
                                    if ui
                                        .selectable_label(
                                            self.selected_algo_idx == idx,
                                            &item.label,
                                        )
                                        .clicked()
                                    {
                                        picked_algo = Some(idx);
                                    }
                                }
                            });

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
                    });

                    ui.add_space(10.0);

                    // 4. LIVE TELEMETRY & DISPLAY CARD
                    card_frame(ui, "4. Live Run Telemetry", |ui| {
                        if let Some(f) = self.active_frame().cloned() {
                            let status_color = if f.is_slipping {
                                Color32::from_rgb(251, 113, 133)
                            } else if self.session.first_goal_time_s.is_some() {
                                Color32::from_rgb(52, 211, 153)
                            } else {
                                Color32::from_rgb(56, 189, 248)
                            };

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
                                        &format!(
                                            "{:.2} G (slip {:.0}°)",
                                            f.lateral_g, f.slip_angle_deg
                                        ),
                                    );
                                    metric_row(ui, "Wall Hits", &format!("{}", f.collision_count));
                                });

                            ui.add_space(8.0);
                            let grip_frac = f.traction_utilization.clamp(0.0, 1.0);
                            let bar_col = if f.is_slipping {
                                Color32::from_rgb(244, 63, 94)
                            } else if f.traction_utilization > 0.75 {
                                Color32::from_rgb(251, 191, 36)
                            } else {
                                Color32::from_rgb(16, 185, 129)
                            };
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new("Tire Grip Load")
                                        .size(11.0)
                                        .color(Color32::from_rgb(148, 163, 184)),
                                );
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        let right_txt = if f.is_slipping {
                                            format!(
                                                "SLIPPING ({:.0}%)",
                                                f.traction_utilization * 100.0
                                            )
                                        } else {
                                            format!("{:.0}%", f.traction_utilization * 100.0)
                                        };
                                        ui.label(
                                            RichText::new(right_txt)
                                                .size(11.0)
                                                .monospace()
                                                .strong()
                                                .color(bar_col),
                                        );
                                    },
                                );
                            });
                            let (bar_rect, _) = ui.allocate_exact_size(
                                Vec2::new(ui.available_width(), 10.0),
                                Sense::hover(),
                            );
                            ui.painter()
                                .rect_filled(bar_rect, 5.0, Color32::from_rgb(13, 20, 34));
                            if grip_frac > 0.005 {
                                let fill_w = (bar_rect.width() * grip_frac).max(6.0);
                                let fill_rect = Rect::from_min_size(
                                    bar_rect.min,
                                    Vec2::new(fill_w.min(bar_rect.width()), bar_rect.height()),
                                );
                                ui.painter().rect_filled(fill_rect, 5.0, bar_col);
                            }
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
                                    self.banner_message =
                                        Some((format!("Saved {}", out.display()), false));
                                }
                                Err(e) => self.banner_message = Some((e, true)),
                            }
                        }
                    });

                    if let Some((ref msg, is_err)) = self.banner_message {
                        ui.add_space(8.0);
                        let bg = if is_err {
                            Color32::from_rgb(127, 29, 29)
                        } else {
                            Color32::from_rgb(6, 78, 59)
                        };
                        egui::Frame::NONE
                            .fill(bg)
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(egui::Margin::same(8))
                            .show(ui, |ui| {
                                ui.label(RichText::new(msg).size(11.0).color(Color32::WHITE));
                            });
                    }
                });
            });

        // Bottom Playback & Timeline Bar
        egui::Panel::bottom("playback_bar")
            .exact_size(54.0)
            .frame(
                egui::Frame::NONE
                    .fill(Color32::from_rgb(18, 26, 43))
                    .inner_margin(egui::Margin::symmetric(16, 10))
                    .stroke(Stroke::new(1.0, Color32::from_rgb(38, 52, 79))),
            )
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    let play_label = if self.playing {
                        "⏸  Pause"
                    } else {
                        "▶  Play"
                    };
                    let play_fill = if self.playing {
                        Color32::from_rgb(245, 158, 11)
                    } else {
                        Color32::from_rgb(16, 185, 129)
                    };
                    if ui
                        .add_sized(
                            [96.0, 32.0],
                            egui::Button::new(
                                RichText::new(play_label)
                                    .strong()
                                    .color(Color32::from_rgb(10, 15, 28)),
                            )
                            .fill(play_fill),
                        )
                        .clicked()
                    {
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
                        if let Some(idx) = self.scrub_frame {
                            if idx + 1 < self.session.frames.len() {
                                self.scrub_frame = Some(idx + 1);
                            } else {
                                self.scrub_frame = None;
                                self.advance(SimulationSession::step_one_sensor_tick);
                            }
                        } else {
                            self.advance(SimulationSession::step_one_sensor_tick);
                        }
                    }

                    ui.add_space(10.0);
                    ui.label(
                        RichText::new("Speed:")
                            .size(12.0)
                            .color(Color32::from_rgb(148, 163, 184)),
                    );
                    for &(spd, lbl) in &[
                        (0.25f32, "0.25x"),
                        (0.5, "0.5x"),
                        (1.0, "1x"),
                        (2.0, "2x"),
                        (5.0, "5x"),
                        (10.0, "10x"),
                    ] {
                        let active = (self.playback_speed - spd).abs() < 0.01;
                        if ui.selectable_label(active, lbl).clicked() {
                            self.playback_speed = spd;
                        }
                    }

                    ui.add_space(12.0);
                    // Timeline scrubber across recorded trail frames
                    let total_frames = self.session.frames.len();
                    let mut cur_idx = self.active_frame_index();
                    let cur_frame = self.session.frames.get(cur_idx);
                    if let (true, Some(cur_frame), Some(last_frame)) =
                        (total_frames > 1, cur_frame, self.session.frames.last())
                    {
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
                                .color(Color32::from_rgb(148, 163, 184)),
                        );
                    }
                });
            });

        // Main 2D Rendered Maze View
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(Color32::from_rgb(11, 18, 32)))
            .show(ui, |ui| {
                self.draw_maze_canvas(ui);
            });

        // Optional clean built-in File Picker Modal
        self.show_file_picker_modal(ctx);
    }
}

trait UiHeaderExt {
    fn label_header(&mut self, text: &str);
}

impl UiHeaderExt for egui::Ui {
    fn label_header(&mut self, text: &str) {
        self.label(
            RichText::new(text)
                .size(18.0)
                .strong()
                .color(Color32::from_rgb(248, 250, 252)),
        );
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
        .fill(Color32::from_rgb(26, 37, 58))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(egui::Margin::same(10))
        .stroke(Stroke::new(1.0, Color32::from_rgb(45, 62, 92)))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(
                RichText::new(title)
                    .size(12.5)
                    .strong()
                    .color(Color32::from_rgb(203, 213, 225)),
            );
            ui.add_space(5.0);
            add_contents(ui);
        });
}

pub(crate) fn metric_row(ui: &mut egui::Ui, key: &str, val: &str) {
    ui.label(
        RichText::new(key)
            .size(11.5)
            .color(Color32::from_rgb(148, 163, 184)),
    );
    ui.label(
        RichText::new(val)
            .size(11.5)
            .monospace()
            .color(Color32::from_rgb(241, 245, 249)),
    );
    ui.end_row();
}

pub(crate) fn configure_dark_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = Color32::from_rgb(20, 29, 47);
    visuals.panel_fill = Color32::from_rgb(18, 26, 43);
    visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(30, 41, 59);
    visuals.widgets.inactive.bg_fill = Color32::from_rgb(38, 52, 79);
    visuals.widgets.hovered.bg_fill = Color32::from_rgb(51, 70, 105);
    visuals.widgets.active.bg_fill = Color32::from_rgb(56, 189, 248);
    ctx.set_visuals(visuals);
}
