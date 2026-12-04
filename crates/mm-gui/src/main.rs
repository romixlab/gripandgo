//! `mmsim-gui`: the desktop app that plays a micromouse run with its trail, sensor rays and playback controls.

use eframe::egui::{
    self, Color32, CornerRadius, FontId, Key, PointerButton, Pos2, Rect, RichText, Sense, Shape,
    Stroke, StrokeKind, Vec2,
};
use mm_core::cad::{CadModel, CadUnits};
use mm_core::find_simulation_root;
use mm_core::maze::{CardinalDir, Maze};
use mm_core::physics::RobotProfile;
use mm_core::quantity::of_number;
use mm_core::render2d::{RenderOptions, render_run_png};
use mm_core::sim::{
    FrameSnapshot, SimSettings, SimulationSession, TrailColorMode, trail_gradient_rgba,
};
use mm_core::solver::{SolverError, SolverLink};
use mm_launch::{Host, launch};
use mm_solver_host::Invocation;
use std::fs;
use std::path::{Path, PathBuf};

/// Why the app ended with an error.
#[derive(Debug)]
enum MainError {
    /// The window failed.
    Gui(eframe::Error),
    /// The solver host subcommand failed.
    Host(mm_solver_host::HostError),
}

impl std::fmt::Display for MainError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Gui(e) => write!(f, "{e}"),
            Self::Host(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for MainError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Gui(e) => Some(e),
            Self::Host(e) => std::error::Error::source(e),
        }
    }
}

#[expect(
    clippy::print_stdout,
    reason = "--help prints the usage on stdout and exits"
)]
fn main() -> Result<(), MainError> {
    // a C or C++ solver runs in this executable's solver host subcommand, started by `mm_launch`
    if let Some(host) = Invocation::from_args(std::env::args_os()) {
        return host.and_then(|h| h.run()).map_err(MainError::Host);
    }
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("mmsim-gui — Micromouse Physics & Maze-Solving Desktop Simulator");
        println!("Usage: mmsim-gui [--maze <file>] [--algo <file>] [--cad <file>] [--paused]");
        return Ok(());
    }

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Micromouse Physics Simulator")
            .with_inner_size([1260.0, 820.0])
            .with_min_inner_size([920.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "Micromouse Physics Simulator",
        options,
        Box::new(move |cc| Ok(Box::new(MicromouseGuiApp::new(cc, &args)))),
    )
    .map_err(MainError::Gui)
}

#[derive(Clone)]
struct NamedEntry {
    label: String,
    path: Option<PathBuf>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PickerPurpose {
    LoadMaze,
    SaveMaze,
    LoadCad,
    LoadAlgo,
}

struct FilePickerModal {
    purpose: PickerPurpose,
    current_dir: PathBuf,
    save_filename: String,
    extensions: &'static [&'static str],
    title: &'static str,
}

struct MicromouseGuiApp {
    root_dir: PathBuf,
    sdk_dir: PathBuf,

    maze_presets: Vec<NamedEntry>,
    selected_maze_idx: usize,
    maze: Maze,
    edit_walls_mode: bool,
    random_seed_counter: u64,

    robot_presets: Vec<NamedEntry>,
    selected_robot_idx: usize,
    robot: RobotProfile,
    cad: CadModel,
    kinetic_grip_ratio: f32,

    algo_presets: Vec<NamedEntry>,
    selected_algo_idx: usize,

    sensor_hz: f32,
    session: SimulationSession,

    // Playback & timeline scrubbing state
    playing: bool,
    playback_speed: f32,
    scrub_frame: Option<usize>,

    // View options
    trail_mode: TrailColorMode,
    show_sensors: bool,
    zoom: f32,
    pan_px: Vec2,

    // Status / error toast
    banner_message: Option<(String, bool)>,
    picker: Option<FilePickerModal>,
    auto_screenshot: Option<(f32, PathBuf, bool)>,
}

impl MicromouseGuiApp {
    fn new(cc: &eframe::CreationContext<'_>, args: &[String]) -> Self {
        configure_dark_theme(&cc.egui_ctx);
        Self::new_with_args(args)
    }

    fn new_with_args(args: &[String]) -> Self {
        Self::new_in(find_simulation_root(), args)
    }

    /// The app with the mazes, robots and solvers found under `root_dir`.
    fn new_in(root_dir: PathBuf, args: &[String]) -> Self {
        let sdk_dir = root_dir.join("sdk");

        let maze_presets = discover_mazes(&root_dir);
        let robot_presets = discover_robots(&root_dir);
        let algo_presets = discover_algos(&root_dir);

        let mut selected_maze_idx = 0usize;
        let mut maze = maze_presets
            .first()
            .and_then(|e| e.path.as_ref())
            .and_then(|p| Maze::load_from_path(p).ok())
            .unwrap_or_else(|| Maze::generate_solvable(16, 16, 2019));

        let mut selected_robot_idx = 0usize;
        let (mut robot, mut cad) = robot_presets
            .first()
            .and_then(|e| e.path.as_ref())
            .and_then(|p| RobotProfile::load_toml(p).ok())
            .unwrap_or_else(|| (RobotProfile::default(), CadModel::default_classic_chassis()));

        let mut selected_algo_idx = 0usize;
        let mut playing = true;
        let mut auto_screenshot: Option<(f32, PathBuf, bool)> = None;

        // Parse simple optional startup CLI flags
        let mut rest = args.iter().skip(1);
        while let Some(arg) = rest.next() {
            match arg.as_str() {
                "--paused" => playing = false,
                "--screenshot-after-sec" => {
                    if let (Some(sec), Some(path)) = (rest.next(), rest.next())
                        && let Ok(sec) = sec.parse::<f32>()
                    {
                        auto_screenshot = Some((sec, PathBuf::from(path), false));
                    }
                }
                "--maze" => {
                    let Some(path) = rest.next() else { continue };
                    let p = PathBuf::from(path);
                    if let Ok(m) = Maze::load_from_path(&p) {
                        maze = m;
                        selected_maze_idx = usize::MAX;
                    }
                }
                "--cad" => {
                    let Some(path) = rest.next() else { continue };
                    let p = PathBuf::from(path);
                    if let Ok(c) = CadModel::load_from_path(&p, CadUnits::Auto) {
                        cad = c;
                        robot.cad_file = Some(p.to_string_lossy().into_owned());
                        selected_robot_idx = usize::MAX;
                    }
                }
                "--algo" => {
                    let Some(path) = rest.next() else { continue };
                    let p = PathBuf::from(path);
                    selected_algo_idx = algo_presets.len();
                    let label = p
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("Custom Solver")
                        .to_owned();
                    let mut presets_tmp = algo_presets.clone();
                    presets_tmp.push(NamedEntry {
                        label,
                        path: Some(p),
                    });
                }
                _ => {}
            }
        }

        let kinetic_grip_ratio =
            (robot.mu_kinetic.get() / robot.mu_static.get().max(0.1)).clamp(0.50, 0.90);
        let sensor_hz = 50.0f32;

        let settings = SimSettings {
            physics_hz: 1000.0,
            sensor_hz,
            max_time_s: 140.0,
            trail_record_hz: 60.0,
        };

        let (session, init_err) = start_session(
            &algo_presets,
            selected_algo_idx.min(algo_presets.len() - 1),
            &sdk_dir,
            (&maze, &robot, &cad),
            &settings,
        );

        Self {
            root_dir,
            sdk_dir,
            maze_presets,
            selected_maze_idx: selected_maze_idx.min(100),
            maze,
            edit_walls_mode: false,
            random_seed_counter: 100,
            robot_presets,
            selected_robot_idx: selected_robot_idx.min(100),
            robot,
            cad,
            kinetic_grip_ratio,
            algo_presets,
            selected_algo_idx: selected_algo_idx.min(100),
            sensor_hz,
            session,
            playing,
            playback_speed: 1.0,
            scrub_frame: None,
            trail_mode: TrailColorMode::RunProgress,
            show_sensors: true,
            zoom: 1.0,
            pan_px: Vec2::ZERO,
            banner_message: init_err.map(|e| (e, true)),
            picker: None,
            auto_screenshot,
        }
    }

    fn rebuild_simulation(&mut self, auto_play: bool) {
        let idx = self
            .selected_algo_idx
            .min(self.algo_presets.len().saturating_sub(1));
        let settings = SimSettings {
            physics_hz: 1000.0,
            sensor_hz: self.sensor_hz,
            max_time_s: 140.0,
            trail_record_hz: 60.0,
        };
        let (session, err) = start_session(
            &self.algo_presets,
            idx,
            &self.sdk_dir,
            (&self.maze, &self.robot, &self.cad),
            &settings,
        );
        self.session = session;
        if let Some(e) = err {
            self.banner_message = Some((e, true));
        }
        self.scrub_frame = None;
        self.playing = auto_play;
    }

    /// Runs the session on; a solver that fails stops playback and shows why.
    fn advance(&mut self, step: impl FnOnce(&mut SimulationSession) -> Result<(), SolverError>) {
        if let Err(e) = step(&mut self.session) {
            self.playing = false;
            self.banner_message = Some((format!("Solver stopped: {}", error_chain(&e)), true));
        }
    }

    fn active_frame_index(&self) -> usize {
        if let Some(idx) = self.scrub_frame {
            idx.min(self.session.frames.len().saturating_sub(1))
        } else {
            self.session.frames.len().saturating_sub(1)
        }
    }

    fn active_frame(&self) -> Option<&FrameSnapshot> {
        self.session.frames.get(self.active_frame_index())
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if self.picker.is_some() {
            if ctx.input(|i| i.key_pressed(Key::Escape)) {
                self.picker = None;
            }
            return;
        }
        ctx.input(|i| {
            if i.key_pressed(Key::Space) {
                if self.session.is_finished() && self.scrub_frame.is_none() {
                    self.rebuild_simulation(true);
                } else {
                    self.playing = !self.playing;
                }
            }
            if i.key_pressed(Key::R) {
                self.rebuild_simulation(false);
            }
            if i.key_pressed(Key::Minus) {
                self.playback_speed = (self.playback_speed * 0.5).max(0.125);
            }
            if i.key_pressed(Key::Plus) || i.key_pressed(Key::Equals) {
                self.playback_speed = (self.playback_speed * 2.0).min(16.0);
            }
        });
    }
}

impl eframe::App for MicromouseGuiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.render_ui(ui);
    }
}

impl MicromouseGuiApp {
    fn render_ui(&mut self, ui: &mut egui::Ui) {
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

impl MicromouseGuiApp {
    fn draw_maze_canvas(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_rect_before_wrap();
        let (response, raw_painter) = ui.allocate_painter(avail.size(), Sense::click_and_drag());
        let painter = raw_painter.with_clip_rect(avail);

        // Pan & zoom controls
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.1 {
                let factor = (1.0 + scroll * 0.0018).clamp(0.8, 1.25);
                self.zoom = (self.zoom * factor).clamp(0.65, 5.0);
            }
        }
        if response.dragged_by(PointerButton::Secondary)
            || response.dragged_by(PointerButton::Middle)
        {
            self.pan_px += response.drag_delta();
        }
        if response.double_clicked() {
            self.zoom = 1.0;
            self.pan_px = Vec2::ZERO;
        }

        let maze = if self.edit_walls_mode {
            &self.maze
        } else {
            &self.session.maze
        };

        let pad = 34.0f32;
        let arena_w_m = maze.width as f32 * maze.cell_size_m;
        let arena_h_m = maze.height as f32 * maze.cell_size_m;
        let base_scale = ((avail.width() - 2.0 * pad) / arena_w_m)
            .min((avail.height() - 2.0 * pad) / arena_h_m)
            .max(20.0);
        let scale = base_scale * self.zoom;

        let arena_px_w = arena_w_m * scale;
        let arena_px_h = arena_h_m * scale;
        let origin_x = avail.center().x - 0.5 * arena_px_w + self.pan_px.x;
        let origin_y = avail.center().y + 0.5 * arena_px_h + self.pan_px.y;

        let view = CanvasView {
            origin_x,
            origin_y,
            scale,
        };

        // 1. Maze floor plate
        let floor_rect = Rect::from_two_pos(
            view.world_to_screen(0.0, arena_h_m),
            view.world_to_screen(arena_w_m, 0.0),
        );
        painter.rect_filled(floor_rect, 4.0, Color32::from_rgb(20, 30, 48));

        // 2. Cell grid + Start / Goal cells
        draw_cells(&painter, &view, maze);

        // 3. Interactive Wall Editing (when `Edit Walls` is toggled on)
        let mut pending_toggle: Option<(u32, u32, CardinalDir)> = None;
        if self.edit_walls_mode
            && let Some(hover_pos) = response.hover_pos()
        {
            let (wx, wy) = view.screen_to_world(hover_pos);
            if let Some(WallEdge {
                col: c,
                row: r,
                dir,
                p0: edge_p0,
                p1: edge_p1,
            }) = nearest_editable_wall(maze, wx, wy)
            {
                painter.line_segment(
                    [
                        view.world_to_screen(edge_p0.0, edge_p0.1),
                        view.world_to_screen(edge_p1.0, edge_p1.1),
                    ],
                    Stroke::new(
                        (maze.wall_thickness_m * scale * 1.6).max(5.0),
                        Color32::from_rgba_unmultiplied(251, 191, 36, 190),
                    ),
                );
                if response.clicked_by(PointerButton::Primary) {
                    pending_toggle = Some((c, r, dir));
                }
            }
        }

        // 4. Gradient Color Trail (spatially deduplicated continuous GPU ribbon mesh)
        if !self.edit_walls_mode {
            let frames = &self.session.frames;
            let active_frames = frames.get(..=self.active_frame_index()).unwrap_or(frames);
            draw_trail(&painter, &view, maze, active_frames, self.trail_mode);
        }

        // 5. Physical Maze Walls & Corner Posts
        draw_walls_and_posts(&painter, &view, maze);

        // 6. Current 3D CAD Projected Mouse & Sensor Beams
        if let Some(cur) = self.active_frame() {
            let show_sensors = self.show_sensors && !self.edit_walls_mode;
            draw_mouse(&painter, &view, cur, &self.session.cad, show_sensors);
        }

        // 7. Compact Trail Legend Pill in top-right corner of canvas
        draw_trail_legend(&painter, avail, self.trail_mode);

        if let Some((c, r, dir)) = pending_toggle {
            self.maze.toggle_wall(c, r, dir);
            self.session.maze = self.maze.clone();
        }
    }

    fn show_file_picker_modal(&mut self, ctx: &egui::Context) {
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

/// Maps maze coordinates (meters, +Y north) to screen pixels and back.
struct CanvasView {
    origin_x: f32,
    origin_y: f32,
    scale: f32,
}

impl CanvasView {
    fn world_to_screen(&self, xm: f32, ym: f32) -> Pos2 {
        Pos2::new(
            self.origin_x + xm * self.scale,
            self.origin_y - ym * self.scale,
        )
    }

    fn screen_to_world(&self, p: Pos2) -> (f32, f32) {
        (
            (p.x - self.origin_x) / self.scale,
            (self.origin_y - p.y) / self.scale,
        )
    }
}

/// Draw the cell grid with the start and goal cells marked.
fn draw_cells(painter: &egui::Painter, view: &CanvasView, maze: &Maze) {
    let scale = view.scale;
    let cell_px = maze.cell_size_m * scale;
    for r in 0..maze.height {
        for c in 0..maze.width {
            let x0 = c as f32 * maze.cell_size_m;
            let y0 = r as f32 * maze.cell_size_m;
            let cell_rect = Rect::from_two_pos(
                view.world_to_screen(x0, y0 + maze.cell_size_m),
                view.world_to_screen(x0 + maze.cell_size_m, y0),
            );

            if (c, r) == maze.start {
                painter.rect_filled(
                    cell_rect.shrink(1.0),
                    2.0,
                    Color32::from_rgba_unmultiplied(16, 185, 129, 48),
                );
                painter.text(
                    cell_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "S",
                    FontId::proportional((cell_px * 0.36).clamp(10.0, 22.0)),
                    Color32::from_rgb(110, 231, 183),
                );
            } else if maze.is_goal(c, r) {
                painter.rect_filled(
                    cell_rect.shrink(1.0),
                    2.0,
                    Color32::from_rgba_unmultiplied(245, 158, 11, 55),
                );
                painter.text(
                    cell_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "G",
                    FontId::proportional((cell_px * 0.34).clamp(10.0, 20.0)),
                    Color32::from_rgb(253, 224, 71),
                );
            }

            painter.rect_stroke(
                cell_rect,
                0.0,
                Stroke::new(0.8, Color32::from_rgba_unmultiplied(51, 65, 85, 110)),
                StrokeKind::Inside,
            );
        }
    }
}

/// Draw the gradient trail of `active_frames` as a smooth ribbon.
fn draw_trail(
    painter: &egui::Painter,
    view: &CanvasView,
    maze: &Maze,
    active_frames: &[FrameSnapshot],
    trail_mode: TrailColorMode,
) {
    let scale = view.scale;
    if active_frames.len() >= 2 {
        let denom = (active_frames.len() - 1).max(1) as f32;
        let trail_w = (maze.cell_size_m * scale * 0.13).clamp(2.6, 6.2);

        // Filter out sub-pixel stationary/pivot jitter so turns & straights are silky smooth
        let mut pts: Vec<(Pos2, Color32)> = Vec::with_capacity(active_frames.len().min(2048));
        for (i, f) in active_frames.iter().enumerate() {
            let p = view.world_to_screen(f.x_m, f.y_m);
            let keep = match pts.last() {
                None => true,
                Some((prev_p, _)) => {
                    (*prev_p - p).length_sq() >= 9.0 || i + 1 == active_frames.len()
                }
            };
            if keep {
                let rgba =
                    trail_gradient_rgba((i as f32) / denom, f.speed_mps, f.is_slipping, trail_mode);
                let col = Color32::from_rgba_unmultiplied(rgba[0], rgba[1], rgba[2], 235);
                if let Some((last_p, last_c)) = pts.last_mut()
                    && (*last_p - p).length_sq() < 1.0
                {
                    *last_p = p;
                    *last_c = col;
                    continue;
                }
                pts.push((p, col));
            }
        }

        if pts.len() >= 2 {
            painter.add(Shape::mesh(build_smooth_ribbon_mesh(
                &pts,
                trail_w * 2.1,
                0.18,
            )));
            painter.add(Shape::mesh(build_smooth_ribbon_mesh(&pts, trail_w, 1.0)));
        }
    }
}

/// Draw the maze walls and corner posts, at least a few pixels wide at any zoom.
fn draw_walls_and_posts(painter: &egui::Painter, view: &CanvasView, maze: &Maze) {
    let wall_col = Color32::from_rgb(244, 63, 94);
    for rect in maze.all_wall_rects() {
        let mut r_px = Rect::from_two_pos(
            view.world_to_screen(rect.min_x, rect.max_y),
            view.world_to_screen(rect.max_x, rect.min_y),
        );
        if r_px.width() < 2.5 {
            let cx = r_px.center().x;
            r_px.min.x = cx - 1.25;
            r_px.max.x = cx + 1.25;
        }
        if r_px.height() < 2.5 {
            let cy = r_px.center().y;
            r_px.min.y = cy - 1.25;
            r_px.max.y = cy + 1.25;
        }
        painter.rect_filled(r_px, 0.5, wall_col);
    }
    let ht = 0.5 * maze.wall_thickness_m;
    let post_col = Color32::from_rgb(253, 164, 175);
    for pr in 0..=maze.height {
        for pc in 0..=maze.width {
            if maze.post_exists(pc, pr) {
                let px = pc as f32 * maze.cell_size_m;
                let py = pr as f32 * maze.cell_size_m;
                let mut p_rect = Rect::from_two_pos(
                    view.world_to_screen(px - ht, py + ht),
                    view.world_to_screen(px + ht, py - ht),
                );
                if p_rect.width() < 3.0 {
                    let cx = p_rect.center().x;
                    p_rect.min.x = cx - 1.5;
                    p_rect.max.x = cx + 1.5;
                }
                if p_rect.height() < 3.0 {
                    let cy = p_rect.center().y;
                    p_rect.min.y = cy - 1.5;
                    p_rect.max.y = cy + 1.5;
                }
                painter.rect_filled(p_rect, 0.5, post_col);
            }
        }
    }
}

/// Draw the mouse of frame `cur`: its CAD projection, slip halo, hull outline, nose and, if asked, sensor rays.
fn draw_mouse(
    painter: &egui::Painter,
    view: &CanvasView,
    cur: &FrameSnapshot,
    cad: &CadModel,
    show_sensors: bool,
) {
    let scale = view.scale;
    if show_sensors {
        for ray in &cur.rays {
            let a = view.world_to_screen(ray.origin[0], ray.origin[1]);
            let b = view.world_to_screen(ray.hit[0], ray.hit[1]);
            painter.line_segment(
                [a, b],
                Stroke::new(1.2, Color32::from_rgba_unmultiplied(56, 189, 248, 130)),
            );
            painter.circle_filled(b, 2.4, Color32::from_rgb(56, 189, 248));
        }
    }

    let (sy, cy) = cur.yaw_rad.sin_cos();

    // Subtle slip warning halo around robot when breaking tire traction!
    if cur.is_slipping {
        let center_px = view.world_to_screen(cur.x_m, cur.y_m);
        let halo_r = 0.62 * cad.length_m * scale;
        painter.circle_stroke(
            center_px,
            halo_r,
            Stroke::new(2.2, Color32::from_rgba_unmultiplied(251, 113, 133, 210)),
        );
    }

    let base_rgb: [f32; 3] = if cur.is_slipping {
        [251.0, 146.0, 60.0]
    } else {
        [56.0, 189.0, 248.0]
    };

    // Render 3D-shaded CAD triangles via hardware `egui::Mesh` (zero epaint miter/feather
    // spikes regardless of triangle aspect ratio or screen-space winding!)
    let mut cad_mesh = egui::Mesh::default();
    for tri in &cad.projected_tris {
        let map_pt = |p: [f32; 2]| -> Pos2 {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            view.world_to_screen(wx, wy)
        };
        let p0 = map_pt(tri.pts[0]);
        let p1 = map_pt(tri.pts[1]);
        let p2 = map_pt(tri.pts[2]);
        let fill = Color32::from_rgb(
            (base_rgb[0] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_rgb[1] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_rgb[2] * tri.shade).clamp(0.0, 255.0) as u8,
        );
        let base_v = cad_mesh.vertices.len() as u32;
        cad_mesh.colored_vertex(p0, fill);
        cad_mesh.colored_vertex(p1, fill);
        cad_mesh.colored_vertex(p2, fill);
        cad_mesh.add_triangle(base_v, base_v + 1, base_v + 2);
    }
    if !cad_mesh.indices.is_empty() {
        painter.add(Shape::mesh(cad_mesh));
    }

    // Crisp hull outline + forward nose arrow
    let hull_pts: Vec<Pos2> = cad
        .footprint_hull
        .iter()
        .map(|p| {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            view.world_to_screen(wx, wy)
        })
        .collect();
    if hull_pts.len() >= 3 {
        let outline_stroke = Stroke::new(1.3, Color32::from_rgb(241, 245, 249));
        for (&a, &b) in hull_pts.iter().zip(hull_pts.iter().cycle().skip(1)) {
            painter.line_segment([a, b], outline_stroke);
        }
    }

    let c_px = view.world_to_screen(cur.x_m, cur.y_m);
    let nose_px = view.world_to_screen(
        cur.x_m + 0.52 * cad.length_m * cy,
        cur.y_m + 0.52 * cad.length_m * sy,
    );
    painter.line_segment(
        [c_px, nose_px],
        Stroke::new(2.2, Color32::from_rgb(255, 255, 255)),
    );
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

fn card_frame(ui: &mut egui::Ui, title: &str, add_contents: impl FnOnce(&mut egui::Ui)) {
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

fn metric_row(ui: &mut egui::Ui, key: &str, val: &str) {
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

fn build_smooth_ribbon_mesh(pts: &[(Pos2, Color32)], width: f32, alpha_scale: f32) -> egui::Mesh {
    let mut mesh = egui::Mesh::default();
    if pts.len() < 2 {
        return mesh;
    }
    let half = 0.5 * width;
    let n = pts.len();
    mesh.vertices.reserve(n * 2);
    mesh.indices.reserve((n - 1) * 6);

    let seg_normal = |a: Pos2, b: Pos2| -> Vec2 {
        let d = b - a;
        let len = d.length();
        if len > 1e-4 {
            Vec2::new(-d.y / len, d.x / len)
        } else {
            Vec2::new(0.0, 1.0)
        }
    };

    for (i, &(p, base_col)) in pts.iter().enumerate() {
        let prev = i.checked_sub(1).and_then(|j| pts.get(j)).map(|q| q.0);
        let next = pts.get(i + 1).map(|q| q.0);
        let normal = if let (Some(pv), Some(nx)) = (prev, next) {
            let n0 = seg_normal(pv, p);
            let n1 = seg_normal(p, nx);
            let sum = n0 + n1;
            let sum_len = sum.length();
            if sum_len > 0.35 {
                let dir = sum / sum_len;
                // Strictly clamp miter expansion to 1.35x half-width so sharp corners never spike
                let denom = dir.dot(n0).abs().max(0.74);
                dir * (1.0 / denom)
            } else {
                // 180-deg reversal: fall back cleanly to incoming segment normal
                n0
            }
        } else {
            // An end point: the normal of its only segment.
            match (prev, next) {
                (Some(pv), _) => seg_normal(pv, p),
                (_, Some(nx)) => seg_normal(p, nx),
                (None, None) => Vec2::new(0.0, 1.0),
            }
        };

        let [r, g, b, a] = base_col.to_srgba_unmultiplied();
        let col = Color32::from_rgba_unmultiplied(
            r,
            g,
            b,
            ((a as f32) * alpha_scale).clamp(0.0, 255.0) as u8,
        );

        let offset = normal * half;
        mesh.colored_vertex(p + offset, col);
        mesh.colored_vertex(p - offset, col);
    }

    for i in 0..(n - 1) {
        let b = (i * 2) as u32;
        mesh.add_triangle(b, b + 1, b + 2);
        mesh.add_triangle(b + 1, b + 3, b + 2);
    }
    mesh
}

fn draw_trail_legend(painter: &egui::Painter, rect: Rect, mode: TrailColorMode) {
    let box_w = 196.0;
    let box_h = 38.0;
    let r = Rect::from_min_size(
        Pos2::new(rect.right() - box_w - 14.0, rect.top() + 12.0),
        Vec2::new(box_w, box_h),
    );
    painter.rect_filled(r, 6.0, Color32::from_rgba_unmultiplied(15, 23, 42, 215));
    painter.rect_stroke(
        r,
        6.0,
        Stroke::new(1.0, Color32::from_rgb(45, 62, 92)),
        StrokeKind::Inside,
    );

    let (left_lbl, right_lbl) = match mode {
        TrailColorMode::RunProgress => ("Start", "Latest"),
        TrailColorMode::SpeedAndGrip => ("Slow", "Fast / Red=Slip"),
    };

    painter.text(
        Pos2::new(r.left() + 8.0, r.top() + 10.0),
        egui::Align2::LEFT_CENTER,
        left_lbl,
        FontId::proportional(10.5),
        Color32::from_rgb(148, 163, 184),
    );
    painter.text(
        Pos2::new(r.right() - 8.0, r.top() + 10.0),
        egui::Align2::RIGHT_CENTER,
        right_lbl,
        FontId::proportional(10.5),
        Color32::from_rgb(148, 163, 184),
    );

    let bar_y = r.bottom() - 10.0;
    let x0 = r.left() + 8.0;
    let x1 = r.right() - 8.0;
    let steps = 28;
    for i in 0..steps {
        let u0 = (i as f32) / (steps as f32);
        let u1 = ((i + 1) as f32) / (steps as f32);
        let slip = mode == TrailColorMode::SpeedAndGrip && i >= steps - 4;
        let rgba = trail_gradient_rgba(u0, u0 * 1.8, slip, mode);
        painter.line_segment(
            [
                Pos2::new(x0 + (x1 - x0) * u0, bar_y),
                Pos2::new(x0 + (x1 - x0) * u1, bar_y),
            ],
            Stroke::new(5.0, Color32::from_rgb(rgba[0], rgba[1], rgba[2])),
        );
    }
}

/// A wall slot the editor can toggle: its cell, side, and end points in meters.
struct WallEdge {
    col: u32,
    row: u32,
    dir: CardinalDir,
    p0: (f32, f32),
    p1: (f32, f32),
}

fn nearest_editable_wall(maze: &Maze, wx: f32, wy: f32) -> Option<WallEdge> {
    let cs = maze.cell_size_m;
    if wx < 0.0 || wy < 0.0 || wx > maze.width as f32 * cs || wy > maze.height as f32 * cs {
        return None;
    }
    let col = (wx / cs).floor().clamp(0.0, (maze.width - 1) as f32) as u32;
    let row = (wy / cs).floor().clamp(0.0, (maze.height - 1) as f32) as u32;
    let lx = wx - col as f32 * cs;
    let ly = wy - row as f32 * cs;

    let candidates = [
        (CardinalDir::North, (cs - ly).abs()),
        (CardinalDir::South, ly.abs()),
        (CardinalDir::East, (cs - lx).abs()),
        (CardinalDir::West, lx.abs()),
    ];
    let (dir, dist) = candidates.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?;

    if dist > cs * 0.24 {
        return None;
    }
    // Skip locked outer perimeter walls
    if (col == 0 && dir == CardinalDir::West)
        || (col + 1 == maze.width && dir == CardinalDir::East)
        || (row == 0 && dir == CardinalDir::South)
        || (row + 1 == maze.height && dir == CardinalDir::North)
    {
        return None;
    }

    let x0 = col as f32 * cs;
    let y0 = row as f32 * cs;
    let seg = match dir {
        CardinalDir::North => ((x0, y0 + cs), (x0 + cs, y0 + cs)),
        CardinalDir::South => ((x0, y0), (x0 + cs, y0)),
        CardinalDir::East => ((x0 + cs, y0), (x0 + cs, y0 + cs)),
        CardinalDir::West => ((x0, y0), (x0, y0 + cs)),
    };
    Some(WallEdge {
        col,
        row,
        dir,
        p0: seg.0,
        p1: seg.1,
    })
}

fn configure_dark_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = Color32::from_rgb(20, 29, 47);
    visuals.panel_fill = Color32::from_rgb(18, 26, 43);
    visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(30, 41, 59);
    visuals.widgets.inactive.bg_fill = Color32::from_rgb(38, 52, 79);
    visuals.widgets.hovered.bg_fill = Color32::from_rgb(51, 70, 105);
    visuals.widgets.active.bg_fill = Color32::from_rgb(56, 189, 248);
    ctx.set_visuals(visuals);
}

fn discover_mazes(root: &Path) -> Vec<NamedEntry> {
    let mut out = Vec::new();
    let dir = root.join("assets").join("mazes");
    if let Ok(rd) = fs::read_dir(&dir) {
        let mut paths: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
        paths.sort();
        for p in paths {
            if let Ok(m) = Maze::load_from_path(&p) {
                out.push(NamedEntry {
                    label: format!("{} ({}×{})", m.name, m.width, m.height),
                    path: Some(p),
                });
            }
        }
    }
    if out.is_empty() {
        out.push(NamedEntry {
            label: "Generated 16×16".into(),
            path: None,
        });
    }
    out
}

fn discover_robots(root: &Path) -> Vec<NamedEntry> {
    let mut out = Vec::new();
    let dir = root.join("assets").join("models");
    if let Ok(rd) = fs::read_dir(&dir) {
        let mut paths: Vec<PathBuf> = rd
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("toml"))
            .collect();
        paths.sort();
        for p in paths {
            if let Ok((prof, _)) = RobotProfile::load_toml(&p) {
                out.push(NamedEntry {
                    label: prof.name,
                    path: Some(p),
                });
            }
        }
    }
    if out.is_empty() {
        out.push(NamedEntry {
            label: "Classic Micromouse (95g)".into(),
            path: None,
        });
    }
    out
}

/// Directory of private, out-of-repo solvers that sits next to the public simulator
/// (e.g. `PROJECT_micromouse/algorithms/`). Never committed to the simulator repo.
fn private_algorithms_dir(root: &Path) -> Option<PathBuf> {
    let sibling = root.parent()?.join("algorithms");
    sibling.is_dir().then_some(sibling)
}

fn default_algo_browse_dir(root: &Path) -> PathBuf {
    private_algorithms_dir(root).unwrap_or_else(|| root.join("examples"))
}

/// Find a loadable solver entry point (Cargo.toml, .c, .cpp, .so) inside `dir`.
fn find_solver_entry(dir: &Path) -> Option<PathBuf> {
    let cargo = dir.join("Cargo.toml");
    if cargo.exists() {
        return Some(cargo);
    }
    let mut files: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .collect();
    files.sort();
    files.into_iter().find(|p| {
        matches!(
            p.extension().and_then(|s| s.to_str()),
            Some("c" | "cpp" | "cc" | "cxx" | "so")
        )
    })
}

fn discover_algos(root: &Path) -> Vec<NamedEntry> {
    let mut out = Vec::new();

    // 1. Auto-discover your private solvers in a sibling `../algorithms/` folder (if present)
    if let Some(private_dir) = private_algorithms_dir(root)
        && let Ok(rd) = fs::read_dir(&private_dir)
    {
        let mut dirs: Vec<PathBuf> = rd
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.is_dir()
                    && !p
                        .file_name()
                        .is_none_or(|n| n.to_string_lossy().starts_with('.'))
            })
            .collect();
        dirs.sort();
        for dir in dirs {
            if let Some(entry) = find_solver_entry(&dir) {
                let dir_name = dir
                    .file_name()
                    .expect("only directories with a file name pass the filter")
                    .to_string_lossy()
                    .into_owned();
                out.push(NamedEntry {
                    label: format!("{dir_name} (private)"),
                    path: Some(entry),
                });
            }
        }
    }

    // 2. Public SDK starter templates bundled with the simulator
    let templates = [
        (
            "C11 SDK Template",
            root.join("examples/c_template/template.c"),
        ),
        (
            "C++20 SDK Template",
            root.join("examples/cpp_template/template.cpp"),
        ),
        (
            "Rust SDK Template",
            root.join("examples/rust_template/Cargo.toml"),
        ),
    ];
    for (lbl, p) in templates {
        if p.exists() {
            out.push(NamedEntry {
                label: lbl.to_owned(),
                path: Some(p),
            });
        }
    }

    // 3. Always-available zero-file fallback
    out.push(NamedEntry {
        label: "Built-in Demo (no mapping)".to_owned(),
        path: None,
    });
    out
}

/// A session with the solver of preset `idx`, or with the built-in demo and the reason when that solver fails.
fn start_session(
    presets: &[NamedEntry],
    idx: usize,
    sdk_dir: &Path,
    (maze, robot, cad): (&Maze, &RobotProfile, &CadModel),
    settings: &SimSettings,
) -> (SimulationSession, Option<String>) {
    let session = |solver: SolverLink| {
        SimulationSession::new(
            maze.clone(),
            robot.clone(),
            cad.clone(),
            settings.clone(),
            solver,
        )
    };
    let chosen = presets.get(idx).and_then(|entry| entry.path.as_ref());
    let err = match chosen {
        None => None,
        Some(path) => {
            let started = Host::this_program()
                .map_err(|e| format!("cannot find this executable to host the solver: {e}"))
                .and_then(|host| launch(path, sdk_dir, &host).map_err(|e| error_chain(&e)))
                .and_then(|solver| session(solver).map_err(|e| error_chain(&e)));
            match started {
                Ok(session) => return (session, None),
                Err(e) => Some(format!("{e} (running the built-in demo instead)")),
            }
        }
    };
    let demo = SolverLink::builtin_demo()
        .and_then(session)
        .expect("the built-in demo runs in this process on any maze the loader accepts");
    (demo, err)
}

/// An error and its causes, one after the other.
fn error_chain(err: &dyn std::error::Error) -> String {
    let mut text = err.to_string();
    let mut cause = err.source();
    while let Some(e) = cause {
        text.push_str(": ");
        text.push_str(&e.to_string());
        cause = e.source();
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCREEN_W: f32 = 1260.0;
    const SCREEN_H: f32 = 820.0;

    fn render_primitives(
        ctx: &egui::Context,
        app: &mut MicromouseGuiApp,
    ) -> Vec<egui::epaint::ClippedPrimitive> {
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(SCREEN_W, SCREEN_H),
            )),
            ..Default::default()
        };
        let mut out = ctx.run_ui(raw, |ui| {
            app.render_ui(ui);
        });
        // No renderer applies texture updates here; a dropped unapplied delta panics.
        out.textures_delta.clear();
        ctx.tessellate(out.shapes, 1.0)
    }

    fn assert_vertices_on_screen(mesh: &egui::Mesh, what: &str) {
        for v in &mesh.vertices {
            assert!(
                v.pos.x.is_finite() && v.pos.y.is_finite(),
                "Non-finite vertex in egui mesh ({what})"
            );
            assert!(
                v.pos.x >= -20.0
                    && v.pos.x <= SCREEN_W + 20.0
                    && v.pos.y >= -20.0
                    && v.pos.y <= SCREEN_H + 20.0,
                "Out-of-bounds vertex spike ({what}): {:?}",
                v.pos
            );
        }
    }

    /// Check the triangles of the maze canvas (x > 300) and count the red wall triangles.
    fn check_canvas_triangles(mesh: &egui::Mesh) -> usize {
        let mut red_wall_tris = 0usize;
        for idx_tri in mesh.indices.as_chunks::<3>().0 {
            let [v0, v1, v2] =
                idx_tri.map(|i| *mesh.vertices.get(i as usize).expect("mesh index in range"));
            if v0.pos.x > 300.0 && v1.pos.x > 300.0 && v2.pos.x > 300.0 {
                let span_x =
                    v0.pos.x.max(v1.pos.x).max(v2.pos.x) - v0.pos.x.min(v1.pos.x).min(v2.pos.x);
                let span_y =
                    v0.pos.y.max(v1.pos.y).max(v2.pos.y) - v0.pos.y.min(v1.pos.y).min(v2.pos.y);
                let col = v0.color.to_array();
                // Red wall color (#F43F5E -> [244, 63, 94])
                if col[0] > 220 && col[1] < 100 && col[2] > 70 {
                    red_wall_tris += 1;
                }
                // CAD shaded blue/cyan triangles must NEVER span more than the robot chassis (~40 px)!
                let is_cad_tint = col[0] < 90
                    && col[1] > 60
                    && col[2] > 85
                    && col[3] == 255
                    && !(col[0] == 20 && col[1] == 30 && col[2] == 48);
                assert!(
                    !(is_cad_tint && span_y > 80.0),
                    "Detected oversized teal/cyan triangle ({span_x:.1}x{span_y:.1} px, color={col:?})!"
                );
            }
        }
        red_wall_tris
    }

    #[test]
    fn verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls() {
        let ctx = egui::Context::default();
        configure_dark_theme(&ctx);
        // A root without presets: the built-in demo runs in this process. A solver preset would start this
        // test binary as its solver host, which it cannot be.
        let mut app = MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[]);
        assert_eq!(
            app.banner_message, None,
            "the built-in demo starts without an error"
        );
        app.playing = false;

        // Advance simulation to 9.70s (matching the user's screenshot timestamp!)
        app.session.advance_by(9.70).unwrap();

        // Run two frames so egui layout stabilizes completely
        let mut final_primitives = Vec::new();
        for _ in 0..2 {
            final_primitives = render_primitives(&ctx, &mut app);
        }

        assert!(
            !final_primitives.is_empty(),
            "Expected tessellated primitives"
        );

        let mut red_wall_tris = 0usize;
        for prim in &final_primitives {
            if let egui::epaint::Primitive::Mesh(ref mesh) = prim.primitive {
                assert_vertices_on_screen(mesh, "default robot");
                red_wall_tris += check_canvas_triangles(mesh);
            }
        }
        assert!(
            red_wall_tris > 100,
            "Expected >100 red maze wall triangles in canvas, got {red_wall_tris}"
        );

        // Also test every bundled robot 3D CAD profile (.stl & .obj) across 16 yaw angles
        let presets = app.robot_presets.clone();
        for (idx, entry) in presets.iter().enumerate() {
            let Some(ref p) = entry.path else { continue };
            let (prof, cad_m) = RobotProfile::load_toml(p).expect("load bundled robot");
            app.selected_robot_idx = idx;
            app.robot = prof;
            app.cad = cad_m;
            app.rebuild_simulation(false);
            app.session.advance_by(2.5).unwrap();

            for step_yaw in 0..16 {
                if let Some(last_f) = app.session.frames.last_mut() {
                    last_f.yaw_rad = (step_yaw as f32) * std::f32::consts::TAU / 16.0;
                }
                for prim in render_primitives(&ctx, &mut app) {
                    if let egui::epaint::Primitive::Mesh(mesh) = prim.primitive {
                        let what = format!("'{}' at yaw step {step_yaw}", entry.label);
                        assert_vertices_on_screen(&mesh, &what);
                    }
                }
            }
        }
    }
}
