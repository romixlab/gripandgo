//! `mmsim`: headless micromouse simulation runs, renders, sweeps, and maze and project tools.

use clap::{Parser, Subcommand, ValueEnum};
use micromouse_sdk::MicromouseSolver;
use mm_core::cad::{
    encode_binary_stl, encode_obj, generate_parametric_mouse_tris, CadModel, CadUnits,
};
use mm_core::find_simulation_root;
use mm_core::maze::{CardinalDir, Maze};
use mm_core::physics::RobotProfile;
use mm_core::plugin::{compile_if_needed, BuiltinDemoSolver, DynamicPluginSolver};
use mm_core::render2d::{render_run_png, render_run_svg, RenderOptions};
use mm_core::sim::{ReplayRecording, RunSummary, SimSettings, SimulationSession, TrailColorMode};
use std::fs;
use std::path::{Path, PathBuf};

#[derive(Parser)]
#[command(
    name = "mmsim",
    version,
    about = "Micromouse Physics & Multi-Language Maze-Solving Simulator CLI"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Clone, Copy, ValueEnum)]
enum CliTrailMode {
    Progress,
    Speed,
}

impl From<CliTrailMode> for TrailColorMode {
    fn from(v: CliTrailMode) -> Self {
        match v {
            CliTrailMode::Progress => TrailColorMode::RunProgress,
            CliTrailMode::Speed => TrailColorMode::SpeedAndGrip,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum CliLang {
    C,
    Cpp,
    Rust,
}

#[derive(Clone, Copy, ValueEnum)]
enum CliWallDir {
    North,
    East,
    South,
    West,
}

impl From<CliWallDir> for CardinalDir {
    fn from(d: CliWallDir) -> Self {
        match d {
            CliWallDir::North => CardinalDir::North,
            CliWallDir::East => CardinalDir::East,
            CliWallDir::South => CardinalDir::South,
            CliWallDir::West => CardinalDir::West,
        }
    }
}

#[derive(Subcommand)]
enum Commands {
    /// Run a Micromouse simulation headless with optional 2D PNG/SVG trail rendering and telemetry export
    Run {
        /// Path or preset name for `.maze` / `.toml` / `.json` maze (omit to use default 16x16 classic maze)
        #[arg(short, long)]
        maze: Option<String>,

        /// Generate an on-the-fly solvable maze of size WxH (e.g. `16x16` or `8x8`) instead of loading a file
        #[arg(long)]
        gen_maze: Option<String>,

        /// Seed used with `--gen-maze`
        #[arg(long, default_value_t = 42)]
        seed: u64,

        /// Algorithm path (`.c`, `.cpp`, `Cargo.toml`, crate dir, `.so`, or `builtin`)
        #[arg(short, long, default_value = "builtin")]
        algo: String,

        /// Robot `.toml` profile path or preset name
        #[arg(short, long)]
        robot: Option<String>,

        /// Override 3D CAD model file (`.stl` or `.obj`)
        #[arg(long)]
        cad: Option<PathBuf>,

        /// Override robot weight in grams (e.g. `95.0`)
        #[arg(long)]
        mass_g: Option<f32>,

        /// Override static tire friction coefficient (e.g. `0.85`)
        #[arg(long)]
        mu_static: Option<f32>,

        /// Override kinetic (sliding) tire friction coefficient (e.g. `0.60`)
        #[arg(long)]
        mu_kinetic: Option<f32>,

        /// Optional vacuum fan downforce in Newtons
        #[arg(long)]
        downforce_n: Option<f32>,

        /// Sensor & algorithm polling frequency in Hz
        #[arg(long, default_value_t = 50.0)]
        sensor_hz: f32,

        /// Maximum simulated duration in seconds
        #[arg(long, default_value_t = 120.0)]
        max_time: f32,

        /// Stop immediately upon first reaching the goal cell (skip return & fast run)
        #[arg(long)]
        stop_on_first_goal: bool,

        /// Color gradient mode for rendered trail
        #[arg(long, value_enum, default_value_t = CliTrailMode::Progress)]
        trail_mode: CliTrailMode,

        /// Render 2D maze + gradient trail + 3D CAD chassis to a PNG image
        #[arg(long)]
        render_png: Option<PathBuf>,

        /// Render 2D maze + gradient trail + 3D CAD chassis to an SVG vector file
        #[arg(long)]
        render_svg: Option<PathBuf>,

        /// Image resolution in pixels for `--render-png` / `--render-svg`
        #[arg(long, default_value_t = 1080)]
        image_size: u32,

        /// Export step-by-step physics & trajectory telemetry to CSV
        #[arg(long)]
        export_csv: Option<PathBuf>,

        /// Export full replay recording JSON (can be opened or rendered later)
        #[arg(long)]
        export_replay: Option<PathBuf>,

        /// Emit machine-readable JSON summary to stdout
        #[arg(long)]
        json: bool,
    },

    /// Run a batch parameter sweep across weights and traction coefficients to benchmark cornering
    Sweep {
        #[arg(short, long)]
        maze: Option<String>,

        #[arg(short, long, default_value = "builtin")]
        algo: String,

        #[arg(long)]
        cad: Option<PathBuf>,

        /// Comma-separated robot masses in grams (e.g. `55,95,150`)
        #[arg(long, default_value = "58,95,165")]
        masses_g: String,

        /// Comma-separated static friction coefficients (e.g. `0.45,0.75,1.10`)
        #[arg(long, default_value = "0.50,0.85,1.15")]
        mu_statics: String,

        /// Ratio `mu_kinetic / mu_static` for swept friction points
        #[arg(long, default_value_t = 0.70)]
        kinetic_ratio: f32,

        #[arg(long, default_value_t = 50.0)]
        sensor_hz: f32,

        #[arg(long, default_value_t = 90.0)]
        max_time: f32,

        #[arg(long)]
        stop_on_first_goal: bool,

        /// Optional CSV path to save sweep benchmark results
        #[arg(long)]
        export_csv: Option<PathBuf>,
    },

    /// Create, inspect, validate, and edit Micromouse mazes
    Maze {
        #[command(subcommand)]
        action: MazeCommands,
    },

    /// Inspect or generate 3D CAD chassis models (`.stl` & `.obj`)
    Cad {
        #[command(subcommand)]
        action: CadCommands,
    },

    /// List SDK templates, compile/verify, or scaffold C, C++, and Rust maze-solving algorithms
    Algo {
        #[command(subcommand)]
        action: AlgoCommands,
    },

    /// Inspect a saved `.json` replay recording and render any timestamp to PNG/SVG
    Replay {
        /// Path to replay `.json`
        replay: PathBuf,

        /// Optional timestamp in seconds to render up to (defaults to end of run)
        #[arg(long)]
        at_time: Option<f32>,

        #[arg(long, value_enum, default_value_t = CliTrailMode::Progress)]
        trail_mode: CliTrailMode,

        #[arg(long)]
        render_png: Option<PathBuf>,

        #[arg(long)]
        render_svg: Option<PathBuf>,
    },
}

#[derive(Subcommand)]
enum MazeCommands {
    /// List bundled mazes in `assets/mazes/`
    List,
    /// Print ASCII diagram and shortest-path analysis of a maze
    Show { maze: String },
    /// Generate a deterministic solvable competition maze
    Generate {
        #[arg(long, default_value_t = 16)]
        width: u32,
        #[arg(long, default_value_t = 16)]
        height: u32,
        #[arg(long, default_value_t = 42)]
        seed: u64,
        #[arg(long)]
        name: Option<String>,
        #[arg(short, long)]
        output: PathBuf,
    },
    /// Add or remove a wall on an existing maze file
    SetWall {
        maze: PathBuf,
        #[arg(long)]
        col: u32,
        #[arg(long)]
        row: u32,
        #[arg(long, value_enum)]
        dir: CliWallDir,
        #[arg(long, action = clap::ArgAction::Set)]
        present: bool,
    },
}

#[derive(Subcommand)]
enum CadCommands {
    /// Inspect dimensions, volume, CoM, rotational inertia I_zz, and 2D hull of a 3D CAD file
    Info {
        cad: PathBuf,
        #[arg(long, default_value_t = 95.0)]
        mass_g: f32,
    },
    /// Generate a parametric 3D Micromouse CAD mesh in `.stl` or `.obj` format
    Generate {
        #[arg(long, default_value_t = 94.0)]
        length_mm: f32,
        #[arg(long, default_value_t = 74.0)]
        width_mm: f32,
        #[arg(long, default_value_t = 28.0)]
        height_mm: f32,
        #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
        tapered: bool,
        #[arg(short, long)]
        output: PathBuf,
    },
}

#[derive(Subcommand)]
enum AlgoCommands {
    /// List bundled C, C++, and Rust SDK starter templates
    List,
    /// Compile a `.c`, `.cpp`, or Rust crate into a C-ABI `.so` plugin and verify symbols
    Build { path: PathBuf },
    /// Scaffold a new starter C, C++, or Rust Micromouse algorithm project
    Init {
        #[arg(long, value_enum)]
        lang: CliLang,
        target_dir: PathBuf,
    },
}

fn main() {
    let cli = Cli::parse();
    if let Err(err) = run_cli(cli) {
        eprintln!("Error: {}", err);
        std::process::exit(1);
    }
}

fn run_cli(cli: Cli) -> Result<(), String> {
    let root = find_simulation_root();
    let sdk_root = root.join("sdk");

    match cli.command {
        Commands::Run {
            maze,
            gen_maze,
            seed,
            algo,
            robot,
            cad,
            mass_g,
            mu_static,
            mu_kinetic,
            downforce_n,
            sensor_hz,
            max_time,
            stop_on_first_goal,
            trail_mode,
            render_png,
            render_svg,
            image_size,
            export_csv,
            export_replay,
            json,
        } => {
            let maze_obj = if let Some(spec) = gen_maze {
                let (w, h) = parse_dims(&spec)?;
                Maze::generate_solvable(w, h, seed)
            } else {
                resolve_maze(&root, maze.as_deref())?
            };

            let (mut profile, mut cad_model) = resolve_robot(&root, robot.as_deref())?;
            if let Some(cad_path) = cad {
                cad_model = CadModel::load_from_path(&cad_path, profile.cad_units)?;
                profile.cad_file = Some(cad_path.to_string_lossy().into_owned());
            }
            if let Some(mg) = mass_g {
                profile.mass_kg = (mg / 1000.0).max(0.010);
            }
            if let Some(ms) = mu_static {
                profile.mu_static = ms.max(0.05);
                if mu_kinetic.is_none() {
                    profile.mu_kinetic = profile.mu_kinetic.min(profile.mu_static * 0.90);
                }
            }
            if let Some(mk) = mu_kinetic {
                profile.mu_kinetic = mk.max(0.03);
            }
            if let Some(df) = downforce_n {
                profile.downforce_n = df.max(0.0);
            }

            let (algo_name, solver) = resolve_solver(&root, &sdk_root, &algo)?;
            let settings = SimSettings {
                physics_hz: 1000.0,
                sensor_hz,
                max_time_s: max_time,
                trail_record_hz: 60.0,
            };

            let mut session =
                SimulationSession::new(maze_obj, profile, cad_model, settings, algo_name, solver);
            let summary = session.run_to_completion(stop_on_first_goal);

            let render_opts = RenderOptions {
                width_px: image_size,
                height_px: image_size,
                trail_mode: trail_mode.into(),
                show_sensors: false,
                up_to_frame: None,
            };

            if let Some(ref png_path) = render_png {
                if let Some(p) = png_path.parent() {
                    let _ = fs::create_dir_all(p);
                }
                render_run_png(
                    png_path,
                    &session.maze,
                    &session.cad,
                    &session.frames,
                    &render_opts,
                )?;
            }
            if let Some(ref svg_path) = render_svg {
                if let Some(p) = svg_path.parent() {
                    let _ = fs::create_dir_all(p);
                }
                render_run_svg(
                    svg_path,
                    &session.maze,
                    &session.cad,
                    &session.frames,
                    &render_opts,
                )?;
            }
            if let Some(ref csv_path) = export_csv {
                write_telemetry_csv(csv_path, &session)?;
            }
            if let Some(ref rep_path) = export_replay {
                let rep = session.to_replay();
                let txt = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                fs::write(rep_path, txt).map_err(|e| e.to_string())?;
            }

            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&summary).map_err(|e| e.to_string())?
                );
            } else {
                print_summary(&summary, &session.cad);
                if let Some(p) = render_png {
                    println!("  Saved PNG   : {}", p.display());
                }
                if let Some(p) = render_svg {
                    println!("  Saved SVG   : {}", p.display());
                }
                if let Some(p) = export_csv {
                    println!("  Saved CSV   : {}", p.display());
                }
                if let Some(p) = export_replay {
                    println!("  Saved Replay: {}", p.display());
                }
            }
        }

        Commands::Sweep {
            maze,
            algo,
            cad,
            masses_g,
            mu_statics,
            kinetic_ratio,
            sensor_hz,
            max_time,
            stop_on_first_goal,
            export_csv,
        } => {
            let maze_obj = resolve_maze(&root, maze.as_deref())?;
            let cad_model = if let Some(cp) = cad {
                CadModel::load_from_path(&cp, CadUnits::Auto)?
            } else {
                resolve_robot(&root, None)?.1
            };

            let masses: Vec<f32> = masses_g
                .split(',')
                .filter_map(|s| s.trim().parse::<f32>().ok())
                .collect();
            let mus: Vec<f32> = mu_statics
                .split(',')
                .filter_map(|s| s.trim().parse::<f32>().ok())
                .collect();

            if masses.is_empty() || mus.is_empty() {
                return Err("Provide at least one mass and one mu_static value".into());
            }

            println!(
                "=== Physics & Cornering Sweep on '{}' (Algo: {}) ===",
                maze_obj.name, algo
            );
            println!(
                "{:>8} | {:>6} | {:>6} | {:>7} | {:>9} | {:>9} | {:>8} | {:>7} | {:>5}",
                "Mass(g)",
                "mu_s",
                "mu_k",
                "Solved",
                "Goal(s)",
                "Total(s)",
                "Peak(G)",
                "Slip(%)",
                "Hits"
            );
            println!("{}", "-".repeat(86));

            let mut csv_rows = String::from(
                "mass_g,mu_static,mu_kinetic,goal_reached,first_goal_time_s,total_time_s,peak_speed_mps,peak_lateral_g,slip_percent,collisions\n",
            );

            for &mg in &masses {
                for &ms in &mus {
                    let mk = (ms * kinetic_ratio).clamp(0.04, ms * 0.95);
                    let profile = RobotProfile {
                        name: format!("{:.0}g_mu{:.2}", mg, ms),
                        mass_kg: (mg / 1000.0).max(0.010),
                        mu_static: ms,
                        mu_kinetic: mk,
                        ..RobotProfile::default()
                    };
                    let (algo_name, solver) = resolve_solver(&root, &sdk_root, &algo)?;
                    let settings = SimSettings {
                        physics_hz: 1000.0,
                        sensor_hz,
                        max_time_s: max_time,
                        trail_record_hz: 30.0,
                    };
                    let mut sim = SimulationSession::new(
                        maze_obj.clone(),
                        profile,
                        cad_model.clone(),
                        settings,
                        algo_name,
                        solver,
                    );
                    let sum = sim.run_to_completion(stop_on_first_goal);
                    let goal_str = sum
                        .first_goal_time_s
                        .map(|t| format!("{:.2}", t))
                        .unwrap_or_else(|| "   --".into());
                    println!(
                        "{:>8.1} | {:>6.2} | {:>6.2} | {:>7} | {:>9} | {:>9.2} | {:>8.2} | {:>6.1}% | {:>5}",
                        mg,
                        ms,
                        mk,
                        if sum.goal_reached { "YES" } else { "NO" },
                        goal_str,
                        sum.total_sim_time_s,
                        sum.peak_lateral_g,
                        sum.slip_fraction * 100.0,
                        sum.collision_count
                    );
                    csv_rows.push_str(&format!(
                        "{:.1},{:.3},{:.3},{},{:.3},{:.3},{:.3},{:.3},{:.2},{}\n",
                        mg,
                        ms,
                        mk,
                        sum.goal_reached,
                        sum.first_goal_time_s.unwrap_or(-1.0),
                        sum.total_sim_time_s,
                        sum.peak_speed_mps,
                        sum.peak_lateral_g,
                        sum.slip_fraction * 100.0,
                        sum.collision_count
                    ));
                }
            }

            if let Some(csv_path) = export_csv {
                fs::write(&csv_path, csv_rows).map_err(|e| e.to_string())?;
                println!("\nSaved sweep report to {}", csv_path.display());
            }
        }

        Commands::Maze { action } => match action {
            MazeCommands::List => {
                let dir = root.join("assets").join("mazes");
                println!("Bundled Mazes in {}:", dir.display());
                if let Ok(entries) = fs::read_dir(&dir) {
                    let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
                    paths.sort();
                    for p in paths {
                        if let Ok(m) = Maze::load_from_path(&p) {
                            let sp = m
                                .shortest_path()
                                .map(|v| format!("{} cells", v.len() - 1))
                                .unwrap_or_else(|| "UNSOLVABLE".into());
                            println!(
                                "  - {:<28} ({:>2}x{:<2}, shortest path: {})",
                                p.file_name().unwrap().to_string_lossy(),
                                m.width,
                                m.height,
                                sp
                            );
                        }
                    }
                }
            }
            MazeCommands::Show { maze } => {
                let m = resolve_maze(&root, Some(&maze))?;
                println!("{}", m.to_ascii());
                match m.shortest_path() {
                    Some(path) => println!(
                        "Maze '{}': {}x{}, Start {:?}, Goals {:?}, Shortest Path = {} steps (SOLVABLE)",
                        m.name,
                        m.width,
                        m.height,
                        m.start,
                        m.goals,
                        path.len().saturating_sub(1)
                    ),
                    None => println!("Maze '{}': UNSOLVABLE (no path from Start to Goal)", m.name),
                }
            }
            MazeCommands::Generate {
                width,
                height,
                seed,
                name,
                output,
            } => {
                let mut m = Maze::generate_solvable(width, height, seed);
                if let Some(n) = name {
                    m.name = n;
                }
                if let Some(parent) = output.parent() {
                    if !parent.as_os_str().is_empty() {
                        let _ = fs::create_dir_all(parent);
                    }
                }
                m.save_to_path(&output)?;
                let steps = m.shortest_path().map(|p| p.len() - 1).unwrap_or(0);
                println!(
                    "Generated {}x{} maze '{}' (shortest path = {} cells) -> {}",
                    m.width,
                    m.height,
                    m.name,
                    steps,
                    output.display()
                );
            }
            MazeCommands::SetWall {
                maze,
                col,
                row,
                dir,
                present,
            } => {
                let mut m = Maze::load_from_path(&maze)?;
                m.set_wall(col, row, dir.into(), present);
                m.save_to_path(&maze)?;
                println!(
                    "Updated wall ({}, {}) {:?} = {} in {}",
                    col,
                    row,
                    dir as u8,
                    present,
                    maze.display()
                );
            }
        },

        Commands::Cad { action } => match action {
            CadCommands::Info { cad, mass_g } => {
                let model = CadModel::load_from_path(&cad, CadUnits::Auto)?;
                let mass_kg = (mass_g / 1000.0).max(0.001);
                let izz = model.yaw_inertia_kgm2(mass_kg);
                println!("=== 3D CAD Chassis Analysis: {} ===", model.source_name);
                println!("  Triangles        : {}", model.triangle_count);
                println!(
                    "  Bounding Box     : {:.1} mm (L) x {:.1} mm (W) x {:.1} mm (H)",
                    model.length_m * 1000.0,
                    model.width_m * 1000.0,
                    model.height_m * 1000.0
                );
                println!("  Mesh Volume      : {:.2} cm^3", model.volume_m3 * 1e6);
                println!(
                    "  CoM Offset       : ({:+.2}, {:+.2}, {:+.2}) mm",
                    model.com_offset_m[0] * 1000.0,
                    model.com_offset_m[1] * 1000.0,
                    model.com_offset_m[2] * 1000.0
                );
                println!(
                    "  Yaw Inertia I_zz : {:.3e} kg*m^2 (at {:.1} g)",
                    izz, mass_g
                );
                println!(
                    "  2D Hull Vertices : {} convex polygon vertices",
                    model.footprint_hull.len()
                );
            }
            CadCommands::Generate {
                length_mm,
                width_mm,
                height_mm,
                tapered,
                output,
            } => {
                let tris = generate_parametric_mouse_tris(length_mm, width_mm, height_mm, tapered);
                if let Some(p) = output.parent() {
                    if !p.as_os_str().is_empty() {
                        let _ = fs::create_dir_all(p);
                    }
                }
                let ext = output
                    .extension()
                    .and_then(|e| e.to_str())
                    .unwrap_or("stl")
                    .to_ascii_lowercase();
                if ext == "obj" {
                    let obj = encode_obj("Micromouse 3D CAD Chassis", &tris);
                    fs::write(&output, obj).map_err(|e| e.to_string())?;
                } else {
                    let stl = encode_binary_stl("Micromouse 3D CAD Chassis", &tris);
                    fs::write(&output, stl).map_err(|e| e.to_string())?;
                }
                println!(
                    "Generated 3D CAD model ({:.0}x{:.0}x{:.0} mm, {} tris) -> {}",
                    length_mm,
                    width_mm,
                    height_mm,
                    tris.len(),
                    output.display()
                );
            }
        },

        Commands::Algo { action } => {
            match action {
                AlgoCommands::List => {
                    println!("Bundled SDK Starter Templates (non-solving demos — bring your own algorithm!):");
                    println!("  - builtin                                    (Built-in Demo: corridor cruiser, no mapping)");
                    println!(
                        "  - examples/c_template/template.c             (C11 SDK starter template)"
                    );
                    println!("  - examples/cpp_template/template.cpp         (C++20 SDK starter template)");
                    println!("  - examples/rust_template/Cargo.toml          (Rust SDK starter template)");
                    println!();
                    println!(
                        "Run your own solver from anywhere: mmsim run --algo /path/to/my_solver.c"
                    );
                    println!("Scaffold a new one:                 mmsim algo init --lang <c|cpp|rust> ./my_solver");
                }
                AlgoCommands::Build { path } => {
                    let resolved = if path.exists() {
                        path
                    } else {
                        root.join(&path)
                    };
                    let so = compile_if_needed(&resolved, &sdk_root)?;
                    let plugin = DynamicPluginSolver::load_any(&so, &sdk_root)?;
                    println!("Successfully built & verified C-ABI solver plugin!");
                    println!("  Algorithm Name : {}", plugin.display_name());
                    println!("  Shared Library : {}", plugin.so_path().display());
                }
                AlgoCommands::Init { lang, target_dir } => {
                    scaffold_algorithm(&root, lang, &target_dir)?;
                }
            }
        }

        Commands::Replay {
            replay,
            at_time,
            trail_mode,
            render_png,
            render_svg,
        } => {
            let txt = fs::read_to_string(&replay).map_err(|e| e.to_string())?;
            let rec: ReplayRecording =
                serde_json::from_str(&txt).map_err(|e| format!("Invalid replay JSON: {}", e))?;
            print_summary(&rec.summary, &rec.cad);

            let up_to = at_time.map(|t| {
                rec.frames
                    .iter()
                    .position(|f| f.time_s >= t)
                    .unwrap_or_else(|| rec.frames.len().saturating_sub(1))
            });
            let opts = RenderOptions {
                width_px: 1080,
                height_px: 1080,
                trail_mode: trail_mode.into(),
                show_sensors: at_time.is_some(),
                up_to_frame: up_to,
            };
            if let Some(p) = render_png {
                render_run_png(&p, &rec.maze, &rec.cad, &rec.frames, &opts)?;
                println!("Rendered replay PNG -> {}", p.display());
            }
            if let Some(p) = render_svg {
                render_run_svg(&p, &rec.maze, &rec.cad, &rec.frames, &opts)?;
                println!("Rendered replay SVG -> {}", p.display());
            }
        }
    }

    Ok(())
}

fn parse_dims(spec: &str) -> Result<(u32, u32), String> {
    let mut parts = spec.split(['x', 'X']);
    let w = parts
        .next()
        .and_then(|s| s.parse::<u32>().ok())
        .ok_or_else(|| {
            format!(
                "Invalid maze dimensions '{}', expected WxH (e.g. 16x16)",
                spec
            )
        })?;
    let h = parts
        .next()
        .and_then(|s| s.parse::<u32>().ok())
        .unwrap_or(w);
    Ok((w, h))
}

fn resolve_maze(root: &Path, spec: Option<&str>) -> Result<Maze, String> {
    let mazes_dir = root.join("assets").join("mazes");
    match spec {
        None => {
            let def = mazes_dir.join("apec_classic_16x16.maze");
            if def.exists() {
                Maze::load_from_path(&def)
            } else {
                Ok(Maze::generate_solvable(16, 16, 2026))
            }
        }
        Some(s) => {
            let direct = PathBuf::from(s);
            if direct.exists() {
                return Maze::load_from_path(&direct);
            }
            let in_root = root.join(s);
            if in_root.exists() {
                return Maze::load_from_path(&in_root);
            }
            let in_assets = mazes_dir.join(s);
            if in_assets.exists() {
                return Maze::load_from_path(&in_assets);
            }
            let with_ext = mazes_dir.join(format!("{}.maze", s));
            if with_ext.exists() {
                return Maze::load_from_path(&with_ext);
            }
            Err(format!("Could not find maze '{}'", s))
        }
    }
}

fn resolve_robot(root: &Path, spec: Option<&str>) -> Result<(RobotProfile, CadModel), String> {
    let models_dir = root.join("assets").join("models");
    match spec {
        None => {
            let def = models_dir.join("classic_mouse.toml");
            if def.exists() {
                RobotProfile::load_toml(&def)
            } else {
                Ok((RobotProfile::default(), CadModel::default_classic_chassis()))
            }
        }
        Some(s) => {
            for candidate in [
                PathBuf::from(s),
                root.join(s),
                models_dir.join(s),
                models_dir.join(format!("{}.toml", s)),
            ] {
                if candidate.exists() {
                    return RobotProfile::load_toml(&candidate);
                }
            }
            Err(format!("Could not find robot profile '{}'", s))
        }
    }
}

fn resolve_solver(
    root: &Path,
    sdk_root: &Path,
    spec: &str,
) -> Result<(String, Box<dyn MicromouseSolver>), String> {
    if spec.eq_ignore_ascii_case("builtin") {
        return Ok((
            "Built-in Demo (Corridor Cruiser)".to_string(),
            Box::new(BuiltinDemoSolver::new()),
        ));
    }

    let candidates = [
        PathBuf::from(spec),
        root.join(spec),
        root.join("examples").join(spec),
    ];
    for c in candidates {
        if c.exists() {
            let plugin = DynamicPluginSolver::load_any(&c, sdk_root)?;
            let name = plugin.display_name().to_string();
            return Ok((name, Box::new(plugin)));
        }
    }
    Err(format!(
        "Could not locate solver '{}'. Pass a path to .c, .cpp, Cargo.toml, .so, or 'builtin'.",
        spec
    ))
}

fn write_telemetry_csv(path: &Path, session: &SimulationSession) -> Result<(), String> {
    let mut out = String::with_capacity(session.frames.len() * 80);
    out.push_str(
        "time_s,x_m,y_m,yaw_deg,speed_mps,vx_mps,vy_mps,omega_dps,lateral_g,traction_util,slip_angle_deg,is_slipping,collisions,status\n",
    );
    for f in &session.frames {
        out.push_str(&format!(
            "{:.4},{:.5},{:.5},{:.2},{:.4},{:.4},{:.4},{:.2},{:.4},{:.4},{:.2},{},{},\"{}\"\n",
            f.time_s,
            f.x_m,
            f.y_m,
            f.yaw_rad.to_degrees(),
            f.speed_mps,
            f.vx_mps,
            f.vy_mps,
            f.omega_rps.to_degrees(),
            f.lateral_g,
            f.traction_utilization,
            f.slip_angle_deg,
            f.is_slipping as u8,
            f.collision_count,
            f.status_text.replace('"', "'")
        ));
    }
    fs::write(path, out).map_err(|e| format!("Failed to write CSV '{}': {}", path.display(), e))
}

fn print_summary(s: &RunSummary, cad: &CadModel) {
    println!("=== Micromouse Simulation Summary ===");
    println!("  Maze           : {}", s.maze_name);
    println!(
        "  Robot / CAD    : {} ({}, {:.0}x{:.0}x{:.0} mm)",
        s.robot_name,
        cad.source_name,
        cad.length_m * 1000.0,
        cad.width_m * 1000.0,
        cad.height_m * 1000.0
    );
    println!(
        "  Physics Config : {:.1} g | mu_static = {:.2} | mu_kinetic = {:.2}",
        s.mass_g, s.mu_static, s.mu_kinetic
    );
    println!(
        "  Algorithm      : {} (@ {:.0} Hz, {} ticks)",
        s.algorithm_name, s.sensor_hz, s.sensor_ticks
    );
    println!(
        "  Goal Reached   : {}",
        if s.goal_reached {
            format!(
                "YES (first goal arrival at {:.2} s)",
                s.first_goal_time_s.unwrap_or(0.0)
            )
        } else {
            "NO".to_string()
        }
    );
    println!("  Total Sim Time : {:.2} s", s.total_sim_time_s);
    println!("  Distance Driven: {:.2} m", s.total_distance_m);
    println!("  Peak Speed     : {:.2} m/s", s.peak_speed_mps);
    println!(
        "  Peak Cornering : {:.2} G (max slip angle {:.1} deg)",
        s.peak_lateral_g, s.peak_slip_angle_deg
    );
    println!(
        "  Traction Slip  : {:.1}% of active travel",
        s.slip_fraction * 100.0
    );
    println!("  Wall Collisions: {}", s.collision_count);
}

fn scaffold_algorithm(root: &Path, lang: CliLang, target_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(target_dir).map_err(|e| e.to_string())?;
    let sdk_c =
        fs::canonicalize(root.join("sdk").join("c")).unwrap_or_else(|_| root.join("sdk").join("c"));
    let sdk_rust = fs::canonicalize(root.join("sdk").join("rust"))
        .unwrap_or_else(|_| root.join("sdk").join("rust"));

    match lang {
        CliLang::C => {
            let file = target_dir.join("my_solver.c");
            let code = r#"#include "micromouse_api.h"

uint32_t mm_abi_version(void) { return MM_ABI_VERSION; }
const char* mm_algorithm_name(void) { return "Custom C Micromouse Solver"; }

void mm_init(const MmConfig* cfg) {
    (void)cfg;
}

MmCommand mm_step(const MmSensorReading* s) {
    if (s->goal_reached) {
        return mm_cmd_stop("Goal Reached!");
    }
    if (!s->wall_left) {
        return mm_cmd_vector(24.0f, 0.55f, 4.5f, "Turning Left");
    }
    if (!s->wall_front) {
        float center_corr = (s->wall_left && s->wall_right) ? (s->left_m - s->right_m) * 80.0f : 0.0f;
        return mm_cmd_vector(center_corr, 0.75f, 5.0f, "Driving Straight");
    }
    return mm_cmd_twist(0.0f, -220.0f, 5.5f, "Pivoting Right");
}
"#;
            fs::write(&file, code).map_err(|e| e.to_string())?;
            println!(
                "Scaffolded C solver at {} (SDK headers at {})",
                file.display(),
                sdk_c.display()
            );
        }
        CliLang::Cpp => {
            let file = target_dir.join("my_solver.cpp");
            let code = r#"#include "micromouse_cpp.hpp"

class CustomCppSolver final : public mm::Solver {
public:
    const char* name() const override { return "Custom C++20 Micromouse Solver"; }

    void init(const MmConfig& cfg) override {
        (void)cfg;
    }

    MmCommand step(const MmSensorReading& s) override {
        if (s.goal_reached) {
            return mm_cmd_stop("Goal Reached!");
        }
        if (!s.wall_front) {
            return mm_cmd_vector(0.0f, 0.80f, 5.0f, "Cruising");
        }
        return mm_cmd_twist(0.0f, s.left_m > s.right_m ? 220.0f : -220.0f, 5.5f, "Turning");
    }
};

MM_EXPORT_CPP_SOLVER(CustomCppSolver)
"#;
            fs::write(&file, code).map_err(|e| e.to_string())?;
            println!(
                "Scaffolded C++20 solver at {} (SDK headers at {})",
                file.display(),
                sdk_c.display()
            );
        }
        CliLang::Rust => {
            let src_dir = target_dir.join("src");
            fs::create_dir_all(&src_dir).map_err(|e| e.to_string())?;
            let cargo_toml = format!(
                r#"[package]
name = "custom-micromouse-solver"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["cdylib"]

[dependencies]
micromouse-sdk = {{ path = "{}" }}
"#,
                sdk_rust.display()
            );
            fs::write(target_dir.join("Cargo.toml"), cargo_toml).map_err(|e| e.to_string())?;
            let lib_rs = r#"use micromouse_sdk::{export_solver, MicromouseSolver, MmCommand, MmConfig, MmSensorReading};

pub struct CustomRustSolver;

impl MicromouseSolver for CustomRustSolver {
    fn c_name(&self) -> &'static [u8] {
        b"Custom Rust Micromouse Solver\0"
    }

    fn init(&mut self, _cfg: &MmConfig) {}

    fn step(&mut self, s: &MmSensorReading) -> MmCommand {
        if s.goal_reached != 0 {
            return MmCommand::stop_solved("Goal Reached!");
        }
        if s.wall_front == 0 {
            MmCommand::vector(0.0, 0.80, 5.0, "Cruising")
        } else {
            let rate = if s.left_m > s.right_m { 220.0 } else { -220.0 };
            MmCommand::twist(0.0, rate, 5.5, "Turning")
        }
    }
}

export_solver!(CustomRustSolver);
"#;
            fs::write(src_dir.join("lib.rs"), lib_rs).map_err(|e| e.to_string())?;
            println!(
                "Scaffolded Rust cdylib solver crate at {}",
                target_dir.display()
            );
        }
    }
    Ok(())
}
