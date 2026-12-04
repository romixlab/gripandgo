//! `mmsim`: headless micromouse simulation runs, renders, sweeps, and maze and project tools.
#![expect(
    clippy::print_stdout,
    reason = "mmsim is a command-line tool: every command handler reports its result on stdout"
)]

use clap::{Args, Parser, Subcommand, ValueEnum};
use mm_core::cad::{
    CadModel, CadUnits, encode_binary_stl, encode_obj, generate_parametric_mouse_tris,
};
use mm_core::find_simulation_root;
use mm_core::maze::{CardinalDir, Maze};
use mm_core::physics::RobotProfile;
use mm_core::quantity::{Ratio, of_number};
use mm_core::render2d::{RenderOptions, render_run_png, render_run_svg};
use mm_core::sim::{ReplayRecording, RunSummary, SimSettings, SimulationSession, TrailColorMode};
use mm_core::solver::SolverLink;
use mm_launch::{Built, Host, build, launch, start};
use mm_solver_host::Invocation;
use mm_tape::TapeProject;
use std::fmt::{self, Write as _};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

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
            CliTrailMode::Progress => Self::RunProgress,
            CliTrailMode::Speed => Self::SpeedAndGrip,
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
            CliWallDir::North => Self::North,
            CliWallDir::East => Self::East,
            CliWallDir::South => Self::South,
            CliWallDir::West => Self::West,
        }
    }
}

#[derive(Subcommand)]
enum Commands {
    /// Run a Micromouse simulation headless with optional 2D PNG/SVG trail rendering and telemetry export
    Run(RunArgs),

    /// Run a batch parameter sweep across weights and traction coefficients to benchmark cornering
    Sweep(SweepArgs),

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

    /// List the bundled templates and reference solver, build, or scaffold C, C++, and Rust solvers
    Algo {
        #[command(subcommand)]
        action: AlgoCommands,
    },

    /// Inspect a saved `.json` replay recording and render any timestamp to PNG/SVG
    Replay(ReplayArgs),
}

#[derive(Args)]
struct RunArgs {
    /// Path or preset name for `.maze` / `.toml` / `.json` maze (omit to use default 16x16 classic maze)
    #[arg(short, long)]
    maze: Option<String>,

    /// Generate an on-the-fly solvable maze of size `WxH` (e.g. `16x16` or `8x8`) instead of loading a file
    #[arg(long)]
    gen_maze: Option<String>,

    /// Seed used with `--gen-maze`
    #[arg(long, default_value_t = 42)]
    seed: u64,

    /// Algorithm path (`.c`, `.cpp`, `Cargo.toml`, crate dir, `.so`), an `examples/` name
    /// (`reference_rust`), or `builtin`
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

    /// Record the run at full rate into a new eventfull project file (`.wwt`)
    #[arg(long, value_name = "PATH")]
    record: Option<PathBuf>,

    /// Emit machine-readable JSON summary to stdout
    #[arg(long)]
    json: bool,
}

#[derive(Args)]
struct SweepArgs {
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

    /// Record every sweep point at full rate into one new eventfull project file (`.wwt`), a run each
    #[arg(long, value_name = "PATH")]
    record: Option<PathBuf>,
}

#[derive(Args)]
struct ReplayArgs {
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
    /// Inspect dimensions, volume, `CoM`, rotational inertia `I_zz`, and 2D hull of a 3D CAD file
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
    /// List the bundled C, C++, and Rust starter templates and the reference solver
    List,
    /// Build a `.c`, `.cpp` or Rust solver, start it and check that it answers
    Build { path: PathBuf },
    /// Scaffold a new starter C, C++, or Rust Micromouse algorithm project
    Init {
        #[arg(long, value_enum)]
        lang: CliLang,
        target_dir: PathBuf,
    },
}

#[expect(
    clippy::print_stderr,
    reason = "main reports a failed command to the user on stderr"
)]
fn main() -> ExitCode {
    // a C or C++ solver runs in this executable's solver host subcommand, started by `launch`
    if let Some(host) = Invocation::from_args(std::env::args_os()) {
        return match host.and_then(|h| h.run()) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("Error: {}", error_chain(&err));
                ExitCode::FAILURE
            }
        };
    }
    let cli = Cli::parse();
    match run_cli(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("Error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn run_cli(cli: Cli) -> Result<(), String> {
    let root = find_simulation_root();
    let sdk_root = root.join("sdk");

    match cli.command {
        Commands::Run(args) => run_simulation(&root, &sdk_root, args),
        Commands::Sweep(args) => run_sweep(&root, &sdk_root, args),
        Commands::Maze { action } => run_maze_command(&root, action),
        Commands::Cad { action } => run_cad_command(action),
        Commands::Algo { action } => run_algo_command(&root, &sdk_root, action),
        Commands::Replay(args) => run_replay(args),
    }
}

fn run_simulation(root: &Path, sdk_root: &Path, args: RunArgs) -> Result<(), String> {
    let RunArgs {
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
        record,
        json,
    } = args;
    let maze_obj = if let Some(spec) = gen_maze {
        let (w, h) = parse_dims(&spec)?;
        Maze::generate_solvable(w, h, seed)
    } else {
        resolve_maze(root, maze.as_deref())?
    };

    let (mut profile, mut cad_model) = resolve_robot(root, robot.as_deref())?;
    if let Some(cad_path) = cad {
        cad_model = CadModel::load_from_path(&cad_path, profile.cad_units)?;
        profile.cad_file = Some(cad_path.to_string_lossy().into_owned());
    }
    apply_robot_overrides(&mut profile, mass_g, mu_static, mu_kinetic, downforce_n);

    let solver = resolve_solver(root, sdk_root, &algo)?;
    let settings = SimSettings {
        physics_hz: 1000.0,
        sensor_hz,
        max_time_s: max_time,
        trail_record_hz: 60.0,
    };

    let mut session = SimulationSession::new(maze_obj, profile, cad_model, settings, solver)
        .map_err(|e| error_chain(&e))?;
    let summary = run_recorded(&mut session, stop_on_first_goal, record.as_deref())?;

    let render_opts = RenderOptions {
        width_px: image_size,
        height_px: image_size,
        trail_mode: trail_mode.into(),
        show_sensors: false,
        up_to_frame: None,
    };

    if let Some(ref png_path) = render_png {
        create_parent_dir(png_path)?;
        render_run_png(
            png_path,
            &session.maze,
            &session.cad,
            &session.frames,
            &render_opts,
        )?;
    }
    if let Some(ref svg_path) = render_svg {
        create_parent_dir(svg_path)?;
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
        let saved = [
            ("PNG   ", render_png),
            ("SVG   ", render_svg),
            ("CSV   ", export_csv),
            ("Replay", export_replay),
            ("Tape  ", record),
        ];
        for (what, path) in saved {
            if let Some(p) = path {
                println!("  Saved {what}: {}", p.display());
            }
        }
    }
    Ok(())
}

fn run_sweep(root: &Path, sdk_root: &Path, args: SweepArgs) -> Result<(), String> {
    let SweepArgs {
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
        record,
    } = args;
    let maze_obj = resolve_maze(root, maze.as_deref())?;
    let cad_model = if let Some(cp) = cad {
        CadModel::load_from_path(&cp, CadUnits::Auto)?
    } else {
        resolve_robot(root, None)?.1
    };

    let (masses, mus) = sweep_points(&masses_g, &mu_statics)?;

    println!(
        "=== Physics & Cornering Sweep on '{}' (Algo: {}) ===",
        maze_obj.name, algo
    );
    println!(
        "{:>8} | {:>6} | {:>6} | {:>7} | {:>9} | {:>9} | {:>8} | {:>7} | {:>5}",
        "Mass(g)", "mu_s", "mu_k", "Solved", "Goal(s)", "Total(s)", "Peak(G)", "Slip(%)", "Hits"
    );
    println!("{}", "-".repeat(86));

    let mut csv_rows = String::from(
        "mass_g,mu_static,mu_kinetic,goal_reached,first_goal_time_s,total_time_s,peak_speed_mps,peak_lateral_g,slip_percent,collisions\n",
    );

    let tape = record.as_deref().map(create_tape).transpose()?;
    // one solver process for the whole sweep: each run starts it over with `init`
    let mut solver = Some(resolve_solver(root, sdk_root, &algo)?);
    for &mg in &masses {
        for &ms in &mus {
            let profile = sweep_profile(mg, ms, kinetic_ratio)?;
            let mk = profile.mu_kinetic.get();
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
                solver.take().expect("each run gives the solver back"),
            )
            .map_err(|e| error_chain(&e))?;
            let sum = run_session(&mut sim, stop_on_first_goal, tape.as_ref())?;
            solver = Some(sim.into_solver());
            report_sweep_run(&mut csv_rows, [mg, ms, mk], &sum)?;
        }
    }

    save_sweep(export_csv.as_deref(), &csv_rows, tape.zip(record))
}

/// Write the sweep's report to `export_csv` when given, and close its tape with the path it is at.
fn save_sweep(
    export_csv: Option<&Path>,
    csv_rows: &str,
    tape: Option<(TapeProject, PathBuf)>,
) -> Result<(), String> {
    if let Some(csv_path) = export_csv {
        fs::write(csv_path, csv_rows).map_err(|e| e.to_string())?;
        println!("\nSaved sweep report to {}", csv_path.display());
    }
    if let Some((tape, path)) = tape {
        close_tape(Some(tape))?;
        println!("Saved the sweep's runs to {}", path.display());
    }
    Ok(())
}

/// A new eventfull project file at `path` to record runs into.
fn create_tape(path: &Path) -> Result<TapeProject, String> {
    create_parent_dir(path)?;
    TapeProject::create(path)
        .map_err(|e| format!("Recording to {}: {}", path.display(), error_chain(&e)))
}

/// Run `session` to its end, recorded into a new project at `record` when given.
fn run_recorded(
    session: &mut SimulationSession,
    stop_on_first_goal: bool,
    record: Option<&Path>,
) -> Result<RunSummary, String> {
    let tape = record.map(create_tape).transpose()?;
    let summary = run_session(session, stop_on_first_goal, tape.as_ref())?;
    close_tape(tape)?;
    Ok(summary)
}

/// Close `tape` when there is one.
fn close_tape(tape: Option<TapeProject>) -> Result<(), String> {
    tape.map_or(Ok(()), |t| t.close().map_err(|e| error_chain(&e)))
}

/// Run `session` to its end, recorded into `tape` as a run of its own when given. A run the solver ends early is
/// kept in the tape as aborted.
fn run_session(
    session: &mut SimulationSession,
    stop_on_first_goal: bool,
    tape: Option<&TapeProject>,
) -> Result<RunSummary, String> {
    let Some(tape) = tape else {
        return session
            .run_to_completion(stop_on_first_goal)
            .map_err(|e| error_chain(&e));
    };
    let mut recorder = tape.begin(session).map_err(|e| error_chain(&e))?;
    match session.run_observed(stop_on_first_goal, &mut recorder) {
        Ok(summary) => {
            recorder.finish(session).map_err(|e| error_chain(&e))?;
            Ok(summary)
        }
        Err(e) => {
            let why = error_chain(&e);
            recorder.abort(&why).map_err(|e| error_chain(&e))?;
            Err(why)
        }
    }
}

fn run_maze_command(root: &Path, action: MazeCommands) -> Result<(), String> {
    match action {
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
                            p.file_name()
                                .expect("read_dir yields entries with a file name")
                                .to_string_lossy(),
                            m.width,
                            m.height,
                            sp
                        );
                    }
                }
            }
        }
        MazeCommands::Show { maze } => {
            let m = resolve_maze(root, Some(&maze))?;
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
            create_parent_dir(&output)?;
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
    }
    Ok(())
}

fn run_cad_command(action: CadCommands) -> Result<(), String> {
    match action {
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
            println!("  Yaw Inertia I_zz : {izz:.3e} kg*m^2 (at {mass_g:.1} g)");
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
            create_parent_dir(&output)?;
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
    }
    Ok(())
}

fn run_algo_command(root: &Path, sdk_root: &Path, action: AlgoCommands) -> Result<(), String> {
    match action {
        AlgoCommands::List => {
            println!("Bundled SDK Starter Templates (starting points that do not solve the maze):");
            println!(
                "  - builtin                                    (Built-in Demo: corridor cruiser, no mapping)"
            );
            println!("  - examples/c_template/template.c             (C11 SDK starter template)");
            println!("  - examples/cpp_template/template.cpp         (C++20 SDK starter template)");
            println!("  - examples/rust_template/Cargo.toml          (Rust SDK starter template)");
            println!();
            println!("Reference solver (solves the maze: search, return, fast run):");
            println!("  - reference_rust                             (Rust flood-fill solver)");
            println!();
            println!("Run your own solver from anywhere: mmsim run --algo /path/to/my_solver.c");
            println!(
                "Scaffold a new one:                 mmsim algo init --lang <c|cpp|rust> ./my_solver"
            );
        }
        AlgoCommands::Build { path } => {
            let resolved = if path.exists() {
                path
            } else {
                root.join(&path)
            };
            let built = build(&resolved, sdk_root).map_err(|e| error_chain(&e))?;
            let solver = start(&built, &host()?).map_err(|e| error_chain(&e))?;
            println!("Built the solver, started it and connected.");
            println!("  Algorithm Name : {}", solver.name());
            match built {
                Built::Library(p) => println!("  Shared Library : {}", p.display()),
                Built::Program(p) => println!("  Program        : {}", p.display()),
            }
        }
        AlgoCommands::Init { lang, target_dir } => {
            scaffold_algorithm(root, lang, &target_dir)?;
        }
    }
    Ok(())
}

fn run_replay(args: ReplayArgs) -> Result<(), String> {
    let ReplayArgs {
        replay,
        at_time,
        trail_mode,
        render_png,
        render_svg,
    } = args;
    let txt = fs::read_to_string(&replay).map_err(|e| e.to_string())?;
    let rec: ReplayRecording =
        serde_json::from_str(&txt).map_err(|e| format!("Invalid replay JSON: {e}"))?;
    rec.maze
        .validate()
        .map_err(|e| format!("Invalid maze in replay: {e}"))?;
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
    Ok(())
}

/// The masses in grams and the static friction coefficients a sweep runs, from their comma-separated lists.
fn sweep_points(masses_g: &str, mu_statics: &str) -> Result<(Vec<f32>, Vec<f32>), String> {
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
    Ok((masses, mus))
}

/// Prints one sweep run's row and adds it to `csv_rows`: the run's mass in grams, static and kinetic friction, then
/// its summary.
fn report_sweep_run(
    csv_rows: &mut String,
    [mg, ms, mk]: [f32; 3],
    sum: &RunSummary,
) -> Result<(), String> {
    let goal_str = sum
        .first_goal_time_s
        .map(|t| format!("{t:.2}"))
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
    writeln!(
        csv_rows,
        "{:.1},{:.3},{:.3},{},{:.3},{:.3},{:.3},{:.3},{:.2},{}",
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
    )
    .map_err(|e| format!("Failed to format the sweep CSV: {e}"))
}

/// The robot of one sweep run: `mass_g` grams, static friction `mu_static`, kinetic friction that share of it.
fn sweep_profile(mass_g: f32, mu_static: f32, kinetic_ratio: f32) -> Result<RobotProfile, String> {
    let mu_kinetic = (mu_static * kinetic_ratio).clamp(0.04, mu_static * 0.95);
    Ok(RobotProfile {
        name: format!("{mass_g:.0}g_mu{mu_static:.2}"),
        mass: of_number((mass_g / 1000.0).max(0.010)),
        mu_static: Ratio::try_new(mu_static).map_err(|e| e.to_string())?,
        mu_kinetic: Ratio::try_new(mu_kinetic).map_err(|e| e.to_string())?,
        ..RobotProfile::default()
    })
}

/// Apply the robot overrides given on the command line to `profile`.
fn apply_robot_overrides(
    profile: &mut RobotProfile,
    mass_g: Option<f32>,
    mu_static: Option<f32>,
    mu_kinetic: Option<f32>,
    downforce_n: Option<f32>,
) {
    if let Some(mg) = mass_g {
        profile.mass = of_number((mg / 1000.0).max(0.010));
    }
    if let Some(ms) = mu_static {
        profile.mu_static = of_number(ms.max(0.05));
        if mu_kinetic.is_none() {
            profile.mu_kinetic =
                of_number(profile.mu_kinetic.get().min(profile.mu_static.get() * 0.90));
        }
    }
    if let Some(mk) = mu_kinetic {
        profile.mu_kinetic = of_number(mk.max(0.03));
    }
    if let Some(df) = downforce_n {
        profile.downforce = of_number(df.max(0.0));
    }
}

/// Create the directory that will hold `path`, if it names one.
fn create_parent_dir(path: &Path) -> Result<(), String> {
    match path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => fs::create_dir_all(parent)
            .map_err(|e| format!("Failed to create directory '{}': {e}", parent.display())),
        _ => Ok(()),
    }
}

fn parse_dims(spec: &str) -> Result<(u32, u32), String> {
    let mut parts = spec.split(['x', 'X']);
    let w = parts
        .next()
        .and_then(|s| s.parse::<u32>().ok())
        .ok_or_else(|| format!("Invalid maze dimensions '{spec}', expected WxH (e.g. 16x16)"))?;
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
            let with_ext = mazes_dir.join(format!("{s}.maze"));
            if with_ext.exists() {
                return Maze::load_from_path(&with_ext);
            }
            Err(format!("Could not find maze '{s}'"))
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
                models_dir.join(format!("{s}.toml")),
            ] {
                if candidate.exists() {
                    return RobotProfile::load_toml(&candidate);
                }
            }
            Err(format!("Could not find robot profile '{s}'"))
        }
    }
}

fn resolve_solver(root: &Path, sdk_root: &Path, spec: &str) -> Result<SolverLink, String> {
    if spec.eq_ignore_ascii_case("builtin") {
        return SolverLink::builtin_demo().map_err(|e| error_chain(&e));
    }

    let candidates = [
        PathBuf::from(spec),
        root.join(spec),
        root.join("examples").join(spec),
    ];
    for c in candidates {
        if c.exists() {
            return launch(&c, sdk_root, &host()?).map_err(|e| error_chain(&e));
        }
    }
    Err(format!(
        "Could not locate solver '{spec}'. Pass a path to .c, .cpp, Cargo.toml, .so, or 'builtin'."
    ))
}

/// This executable, whose solver host subcommand runs C and C++ solvers.
fn host() -> Result<Host, String> {
    Host::this_program().map_err(|e| format!("cannot find this executable to host the solver: {e}"))
}

/// An error and its causes, one after the other.
fn error_chain(err: &dyn std::error::Error) -> String {
    let mut text = err.to_string();
    let mut cause = err.source();
    while let Some(e) = cause {
        write!(text, ": {e}").expect("writing to a String");
        cause = e.source();
    }
    text
}

fn write_telemetry_csv(path: &Path, session: &SimulationSession) -> Result<(), String> {
    let out = telemetry_csv(session).map_err(|e| format!("Failed to format the CSV: {e}"))?;
    fs::write(path, out).map_err(|e| format!("Failed to write CSV '{}': {}", path.display(), e))
}

fn telemetry_csv(session: &SimulationSession) -> Result<String, fmt::Error> {
    let mut out = String::with_capacity(session.frames.len() * 80);
    out.push_str(
        "time_s,x_m,y_m,yaw_deg,speed_mps,vx_mps,vy_mps,omega_dps,lateral_g,traction_util,slip_angle_deg,is_slipping,collisions,status\n",
    );
    for f in &session.frames {
        writeln!(
            out,
            "{:.4},{:.5},{:.5},{:.2},{:.4},{:.4},{:.4},{:.2},{:.4},{:.4},{:.2},{},{},\"{}\"",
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
        )?;
    }
    Ok(out)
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
            "NO".to_owned()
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
    let examples = root.join("examples");
    let copy = |from: PathBuf, to: &Path| {
        fs::copy(&from, to)
            .map(|_| ())
            .map_err(|e| format!("copying {} to {}: {e}", from.display(), to.display()))
    };

    match lang {
        CliLang::C | CliLang::Cpp => {
            let (template, file) = match lang {
                CliLang::C => ("c_template/template.c", "my_solver.c"),
                _ => ("cpp_template/template.cpp", "my_solver.cpp"),
            };
            let file = target_dir.join(file);
            copy(examples.join(template), &file)?;
            println!(
                "Scaffolded a solver at {} (SDK headers at {})",
                file.display(),
                sdk_c.display()
            );
        }
        CliLang::Rust => {
            let src_dir = target_dir.join("src");
            fs::create_dir_all(&src_dir).map_err(|e| e.to_string())?;
            // `[workspace]` keeps the crate its own, wherever it is put
            let cargo_toml = format!(
                r#"[package]
name = "custom-micromouse-solver"
version = "0.1.0"
edition = "2021"

[dependencies]
micromouse-sdk = {{ path = "{}" }}

[workspace]
"#,
                sdk_rust.display()
            );
            fs::write(target_dir.join("Cargo.toml"), cargo_toml).map_err(|e| e.to_string())?;
            copy(
                examples.join("rust_template/src/main.rs"),
                &src_dir.join("main.rs"),
            )?;
            println!(
                "Scaffolded a Rust solver program crate at {}",
                target_dir.display()
            );
        }
    }
    Ok(())
}
