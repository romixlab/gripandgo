//! The built-in file picker: load or save a maze, load a CAD model or robot profile, load a solver.

use crate::app::{MicromouseGuiApp, NamedEntry};
use crate::presets::discover_mazes;
use eframe::egui::{self, Color32, RichText};
use mm_core::cad::{CadModel, CadUnits};
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use std::fs;
use std::path::PathBuf;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum PickerPurpose {
    LoadMaze,
    SaveMaze,
    LoadCad,
    LoadAlgo,
}

pub(crate) struct FilePickerModal {
    pub(crate) purpose: PickerPurpose,
    pub(crate) current_dir: PathBuf,
    pub(crate) save_filename: String,
    pub(crate) extensions: &'static [&'static str],
    pub(crate) title: &'static str,
}

impl MicromouseGuiApp {
    pub(crate) fn show_file_picker_modal(&mut self, ctx: &egui::Context) {
        let Some(mut modal) = self.picker.take() else {
            return;
        };

        let mut keep_open = true;
        let mut chosen_path: Option<PathBuf> = None;

        egui::Window::new(modal.title)
            .collapsible(false)
            .resizable(true)
            .default_size([540.0, 380.0])
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .open(&mut keep_open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.button("⬆ Up").clicked()
                        && let Some(p) = modal.current_dir.parent()
                    {
                        modal.current_dir = p.to_path_buf();
                    }
                    ui.label(
                        RichText::new(modal.current_dir.to_string_lossy())
                            .monospace()
                            .size(11.5)
                            .color(Color32::from_rgb(148, 163, 184)),
                    );
                });
                ui.separator();

                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        if let Ok(rd) = fs::read_dir(&modal.current_dir) {
                            let mut entries: Vec<PathBuf> =
                                rd.flatten().map(|e| e.path()).collect();
                            entries.sort_by(|a, b| {
                                b.is_dir()
                                    .cmp(&a.is_dir())
                                    .then_with(|| a.file_name().cmp(&b.file_name()))
                            });

                            for path in entries {
                                let fname = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
                                if fname.starts_with('.') {
                                    continue;
                                }
                                if path.is_dir() {
                                    if ui
                                        .selectable_label(false, format!("📁  {fname}/"))
                                        .clicked()
                                    {
                                        modal.current_dir = path;
                                    }
                                } else {
                                    let ext = path
                                        .extension()
                                        .and_then(|s| s.to_str())
                                        .unwrap_or("")
                                        .to_ascii_lowercase();
                                    if modal.extensions.contains(&ext.as_str())
                                        && ui
                                            .selectable_label(false, format!("📄  {fname}"))
                                            .clicked()
                                    {
                                        if modal.purpose == PickerPurpose::SaveMaze {
                                            modal.save_filename = fname.to_owned();
                                        } else {
                                            chosen_path = Some(path);
                                        }
                                    }
                                }
                            }
                        }
                    });

                if modal.purpose == PickerPurpose::SaveMaze {
                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.label("File name:");
                        ui.text_edit_singleline(&mut modal.save_filename);
                        if ui.button("Save").clicked() && !modal.save_filename.trim().is_empty() {
                            chosen_path = Some(modal.current_dir.join(modal.save_filename.trim()));
                        }
                    });
                }
            });

        if let Some(path) = chosen_path {
            self.apply_picked_file(modal.purpose, path);
        } else if keep_open {
            self.picker = Some(modal);
        }
    }

    fn apply_picked_file(&mut self, purpose: PickerPurpose, path: PathBuf) {
        match purpose {
            PickerPurpose::LoadMaze => match Maze::load_from_path(&path) {
                Ok(m) => {
                    let lbl = m.name.clone();
                    self.maze = m;
                    self.maze_presets.push(NamedEntry {
                        label: lbl,
                        path: Some(path),
                    });
                    self.selected_maze_idx = self.maze_presets.len() - 1;
                    self.banner_message = None;
                    self.rebuild_simulation(false);
                }
                Err(e) => self.banner_message = Some((e, true)),
            },
            PickerPurpose::SaveMaze => match self.maze.save_to_path(&path) {
                Ok(()) => {
                    self.banner_message =
                        Some((format!("Saved maze to {}", path.display()), false));
                    self.maze_presets = discover_mazes(&self.root_dir);
                }
                Err(e) => self.banner_message = Some((e, true)),
            },
            PickerPurpose::LoadCad => {
                let ext = path
                    .extension()
                    .and_then(|s| s.to_str())
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if ext == "toml" {
                    match RobotProfile::load_toml(&path) {
                        Ok((prof, cad_m)) => {
                            let lbl = prof.name.clone();
                            self.kinetic_grip_ratio = (prof.mu_kinetic.get()
                                / prof.mu_static.get().max(0.1))
                            .clamp(0.5, 0.9);
                            self.robot = prof;
                            self.cad = cad_m;
                            self.robot_presets.push(NamedEntry {
                                label: lbl,
                                path: Some(path),
                            });
                            self.selected_robot_idx = self.robot_presets.len() - 1;
                            self.banner_message = None;
                            self.rebuild_simulation(false);
                        }
                        Err(e) => self.banner_message = Some((e, true)),
                    }
                } else {
                    match CadModel::load_from_path(&path, CadUnits::Auto) {
                        Ok(cad_m) => {
                            self.robot.name = format!("Custom CAD ({})", cad_m.source_name);
                            self.robot.cad_file = Some(path.to_string_lossy().into_owned());
                            self.cad = cad_m;
                            self.selected_robot_idx = usize::MAX;
                            self.banner_message = None;
                            self.rebuild_simulation(false);
                        }
                        Err(e) => self.banner_message = Some((e, true)),
                    }
                }
            }
            PickerPurpose::LoadAlgo => {
                let lbl = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("Custom Solver")
                    .to_owned();
                self.algo_presets.push(NamedEntry {
                    label: lbl,
                    path: Some(path),
                });
                self.selected_algo_idx = self.algo_presets.len() - 1;
                self.banner_message = None;
                self.rebuild_simulation(false);
            }
        }
    }
}
