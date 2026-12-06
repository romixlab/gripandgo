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
use mm_core::maze_id::MazeId;
use mm_core::physics::RobotProfile;
use mm_core::quantity::{Ratio, of_number};
use mm_core::render2d::{RenderOptions, RobotMark, RunPicture, render_run_png, render_run_svg};
use mm_core::sim::{RunSummary, SimSettings, SimulationSession, TrailColorMode};
use mm_core::solver::{SettingKind, SolverLink, SolverSettings};
use mm_launch::{Built, Host, build, launch, start};
use mm_solver_host::Invocation;
use mm_tape::{RUN_GAP_DEFAULT, RecordedRun, RunId, TapeProject, Tick};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

#[derive(Parser)]
#[command(
    name = "mmsim",
    version = env!("MM_VERSION"),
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

    /// List the built-in solvers and the bundled templates, build, or scaffold C, C++, and Rust solvers
    Algo {
        #[command(subcommand)]
        action: AlgoCommands,
    },

    /// Inspect a run recorded with `--record` and render it at any time to PNG/SVG
    Replay(ReplayArgs),
}

#[derive(Args)]
struct RunArgs {
    /// Path or preset name for `.maze` / `.toml` / `.json` maze, or a generated maze's id such as `g1-16x16-2026`
    /// (omit to use default 16x16 classic maze)
    #[arg(short, long)]
    maze: Option<String>,

    /// Generate an on-the-fly solvable maze of size `WxH` (e.g. `16x16` or `8x8`) instead of loading a file
    #[arg(long)]
    gen_maze: Option<String>,

    /// Seed used with `--gen-maze`
    #[arg(long, default_value_t = 42)]
    seed: u64,

    /// A built-in solver (`reference_rust`, `kansei_rust`, `demo`), a solver path (`.c`, `.cpp`, `Cargo.toml`, crate dir,
    /// `.so`) or an `examples/` name (`rust_template`)
    #[arg(short, long, default_value = "demo")]
    algo: String,

    /// Set a setting of the solver for the run, `NAME=VALUE` (`per_cell_braking=false`, `explore_speed=0.7 m/s`);
    /// repeat for more. `mmsim algo settings ALGO` lists them
    #[arg(long = "set", value_name = "NAME=VALUE", value_parser = setting_arg)]
    set: Vec<(String, String)>,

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

    /// Export the physics telemetry of every physics step to CSV
    #[arg(long)]
    export_csv: Option<PathBuf>,

    /// Thin the CSV to N rows a second: the physics step nearest to each 1/N s, N above 0 and at most the physics
    /// rate (1000 Hz)
    #[arg(long, value_name = "N", requires = "export_csv")]
    csv_hz: Option<f64>,

    /// Record the run at full rate into a new eventfull project file (`.wwt`)
    #[arg(long, value_name = "PATH")]
    record: Option<PathBuf>,

    /// Write the robot's sound, synthesized from the run, to a WAV file (48 kHz, 16-bit mono)
    #[arg(long, value_name = "PATH")]
    audio: Option<PathBuf>,

    /// Emit machine-readable JSON summary to stdout
    #[arg(long)]
    json: bool,
}

#[derive(Args)]
struct SweepArgs {
    #[arg(short, long)]
    maze: Option<String>,

    /// A built-in solver, a solver path or an `examples/` name, as `run --algo` takes
    #[arg(short, long, default_value = "demo")]
    algo: String,

    /// Set a setting of the solver for every run of the sweep, `NAME=VALUE` (`per_cell_braking=false`, `explore_speed=0.7 m/s`);
    /// repeat for more. `mmsim algo settings ALGO` lists them
    #[arg(long = "set", value_name = "NAME=VALUE", value_parser = setting_arg)]
    set: Vec<(String, String)>,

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

    /// Seconds from the end of one recorded run to the start of the next on the project's time axis
    #[arg(long, default_value_t = RUN_GAP_DEFAULT.as_secs_f64(), value_parser = run_gap)]
    run_gap_s: f64,
}

/// `text`, a setting as `NAME=VALUE`: the name and the value's text.
fn setting_arg(text: &str) -> Result<(String, String), String> {
    let (name, value) = text
        .split_once('=')
        .ok_or_else(|| format!("`{text}`: expected NAME=VALUE"))?;
    let name = name.trim();
    if name.is_empty() {
        return Err(format!("`{text}`: the setting's name is missing"));
    }
    Ok((name.to_owned(), value.trim().to_owned()))
}

/// Sets each of `set` on `solver`, in order.
fn apply_settings(solver: &mut SolverLink, set: &[(String, String)]) -> Result<(), String> {
    for (name, value) in set {
        solver.set(name, value).map_err(|e| error_chain(&e))?;
    }
    Ok(())
}

/// `text`, a run gap in seconds: a time of 0 s or more.
fn run_gap(text: &str) -> Result<f64, String> {
    let seconds: f64 = text.parse().map_err(|e| format!("{e}"))?;
    Duration::try_from_secs_f64(seconds)
        .map(|_| seconds)
        .map_err(|e| format!("{e}: a time of 0 s or more"))
}

#[derive(Args)]
struct ReplayArgs {
    /// The project file (`.wwt`) `mmsim run --record` or `mmsim sweep --record` wrote
    tape: PathBuf,

    /// The run to show, counted from 1 in the order the project recorded them; the newest when not given
    #[arg(long)]
    run: Option<usize>,

    /// Optional time in seconds to render up to (defaults to end of run)
    #[arg(long)]
    at_time: Option<f64>,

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
    /// List the built-in solvers and the bundled C, C++, and Rust starter templates
    List,
    /// Build a `.c`, `.cpp` or Rust solver, start it and check that it answers
    Build { path: PathBuf },
    /// List a solver's settings: name, value, range and what each does, as `run --set` takes them
    Settings {
        /// A built-in solver, a solver path or an `examples/` name, as `run --algo` takes
        algo: String,
        /// Print them as JSON
        #[arg(long)]
        json: bool,
    },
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
        set,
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
        csv_hz,
        record,
        audio,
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

    let mut solver = resolve_solver(root, sdk_root, &algo)?;
    apply_settings(&mut solver, &set)?;
    let settings = SimSettings {
        physics_hz: 1000.0,
        sensor_hz,
        max_time_s: max_time,
    };
    let csv_every = csv_hz
        .map(|hz| CsvRate::new(hz, settings.physics_hz.into()))
        .transpose()?;

    let mut session = SimulationSession::new(maze_obj, profile, cad_model, settings, solver)
        .map_err(|e| error_chain(&e))?;
    // the renders, the CSV and the sound read the run from its tape: the one to keep, else one in memory
    let reads_tape =
        render_png.is_some() || render_svg.is_some() || export_csv.is_some() || audio.is_some();
    let tape = match (&record, reads_tape) {
        (Some(path), _) => Some(create_tape(path)?),
        (None, true) => Some(TapeProject::in_memory().map_err(|e| error_chain(&e))?),
        (None, false) => None,
    };
    let (summary, recorded) = run_session(&mut session, stop_on_first_goal, tape.as_ref())?;

    if let (Some(tape), Some(id)) = (&tape, recorded) {
        let run = tape.read(id).map_err(|e| error_chain(&e))?;
        let render_opts = RenderOptions {
            width_px: image_size,
            height_px: image_size,
            trail_mode: trail_mode.into(),
            show_sensors: false,
        };
        let renders = (render_png.as_deref(), render_svg.as_deref());
        let newest = newest_step(&run)?;
        render_run(
            &run,
            (&session.maze, &session.cad),
            newest,
            &render_opts,
            renders,
        )?;
        if let Some(ref csv_path) = export_csv {
            write_telemetry_csv(csv_path, &run, csv_every)?;
        }
        if let Some(ref wav_path) = audio {
            mm_sound::write_wav(&run, wav_path)
                .map_err(|e| format!("{}: {}", wav_path.display(), error_chain(&e)))?;
        }
    }
    close_tape(tape)?;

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
            ("Audio ", audio),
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
        run_gap_s,
        set,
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

    let gap = Duration::from_secs_f64(run_gap_s);
    let tape = record
        .as_deref()
        .map(|path| create_tape(path).map(|t| t.with_run_gap(gap)))
        .transpose()?;
    // one solver process for the whole sweep: each run starts it over with `init`
    let mut solver = resolve_solver(root, sdk_root, &algo)?;
    apply_settings(&mut solver, &set)?;
    let mut solver = Some(solver);
    for &mg in &masses {
        for &ms in &mus {
            let profile = sweep_profile(mg, ms, kinetic_ratio)?;
            let mk = profile.mu_kinetic.get();
            let settings = SimSettings {
                physics_hz: 1000.0,
                sensor_hz,
                max_time_s: max_time,
            };
            let mut sim = SimulationSession::new(
                maze_obj.clone(),
                profile,
                cad_model.clone(),
                settings,
                solver.take().expect("each run gives the solver back"),
            )
            .map_err(|e| error_chain(&e))?;
            let (sum, _) = run_session(&mut sim, stop_on_first_goal, tape.as_ref())?;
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

/// Close `tape` when there is one.
fn close_tape(tape: Option<TapeProject>) -> Result<(), String> {
    tape.map_or(Ok(()), |t| t.close().map_err(|e| error_chain(&e)))
}

/// Run `session` to its end, recorded into `tape` as a run of its own when given: its summary and the run's id. A
/// run the solver ends early is kept in the tape as aborted.
fn run_session(
    session: &mut SimulationSession,
    stop_on_first_goal: bool,
    tape: Option<&TapeProject>,
) -> Result<(RunSummary, Option<RunId>), String> {
    let Some(tape) = tape else {
        return session
            .run_to_completion(stop_on_first_goal)
            .map(|summary| (summary, None))
            .map_err(|e| error_chain(&e));
    };
    let mut recorder = tape.begin(session).map_err(|e| error_chain(&e))?;
    match session.run_observed(stop_on_first_goal, &mut recorder) {
        Ok(summary) => {
            let id = recorder.finish(session).map_err(|e| error_chain(&e))?;
            Ok((summary, Some(id)))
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
        AlgoCommands::List => print!("{}", algo_list()),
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
        AlgoCommands::Settings { algo, json } => {
            let solver = resolve_solver(root, sdk_root, &algo)?;
            print!("{}", settings_text(&solver, json)?);
        }
    }
    Ok(())
}

fn run_replay(args: ReplayArgs) -> Result<(), String> {
    let ReplayArgs {
        tape,
        run,
        at_time,
        trail_mode,
        render_png,
        render_svg,
    } = args;
    let project = TapeProject::open_read(&tape)
        .map_err(|e| format!("Reading {}: {}", tape.display(), error_chain(&e)))?;
    let runs = project.runs();
    let id = match run {
        None => runs.last(),
        Some(n) => n.checked_sub(1).and_then(|k| runs.get(k)),
    };
    let id = *id.ok_or_else(|| format!("{} holds {} runs", tape.display(), runs.len()))?;
    let recorded = project.read(id).map_err(|e| error_chain(&e))?;
    let read = |e: mm_tape::ReadError| error_chain(&e);
    let maze = recorded.maze().map_err(read)?;
    maze.validate()
        .map_err(|e| format!("Invalid maze in the tape: {e}"))?;
    let cad = recorded.cad().map_err(read)?;
    if let Some(summary) = recorded.summary().map_err(read)? {
        print_summary(&summary, &cad);
    }

    let newest = newest_step(&recorded)?;
    // a time past i64's nanoseconds saturates, past the run's end
    let clock = recorded.clock();
    // `--at-time` counts from the run's start; a time past i64's nanoseconds saturates, past the run's end
    let step = at_time.map_or(newest, |t| {
        let at = Tick(clock.start().0.saturating_add((t * 1e9).round() as i64));
        clock.step_at(at).min(newest)
    });
    let opts = RenderOptions {
        width_px: 1080,
        height_px: 1080,
        trail_mode: trail_mode.into(),
        show_sensors: at_time.is_some(),
    };
    let renders = (render_png.as_deref(), render_svg.as_deref());
    render_run(&recorded, (&maze, &cad), step, &opts, renders)?;
    for (what, path) in [("PNG", render_png), ("SVG", render_svg)] {
        if let Some(p) = path {
            println!("Rendered replay {what} -> {}", p.display());
        }
    }
    Ok(())
}

/// The newest physics step `run` holds.
fn newest_step(run: &RecordedRun) -> Result<u64, String> {
    let steps = run.steps().map_err(|e| error_chain(&e))?;
    steps
        .checked_sub(1)
        .ok_or_else(|| "the run holds no step".to_owned())
}

/// Renders `run` in `maze` with `cad` up to step `step`, its trail and the robot there, to the PNG and the SVG
/// `renders` name.
fn render_run(
    run: &RecordedRun,
    (maze, cad): (&Maze, &CadModel),
    step: u64,
    opts: &RenderOptions,
    renders: (Option<&Path>, Option<&Path>),
) -> Result<(), String> {
    if renders == (None, None) {
        return Ok(());
    }
    let read = |e: mm_tape::ReadError| error_chain(&e);
    let mut trail = Vec::new();
    run.trail(0..step + 1, &mut trail).map_err(read)?;
    let robot = run.robot_at(step).map_err(read)?;
    let picture = RunPicture {
        maze,
        cad,
        trail: &trail,
        robot: Some(RobotMark {
            pose: robot.pose,
            slipping: robot.slipping,
        }),
    };
    if let Some(png) = renders.0 {
        create_parent_dir(png)?;
        render_run_png(png, &picture, opts)?;
    }
    if let Some(svg) = renders.1 {
        create_parent_dir(svg)?;
        render_run_svg(svg, &picture, opts)?;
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
            // no such file: a maze id, which gives its generated maze
            s.parse::<MazeId>()
                .map(MazeId::maze)
                .map_err(|e| format!("Could not find maze '{s}', and it is no maze id: {e}"))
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

/// What `mmsim algo settings` prints for `solver`: a line per setting with its default, kind and doc, or JSON.
fn settings_text(solver: &SolverLink, json: bool) -> Result<String, String> {
    let settings = solver.settings().map_or(&[][..], SolverSettings::all);
    if json {
        let list: Vec<_> = settings
            .iter()
            .map(|s| {
                let (kind, extra) = match &s.kind {
                    SettingKind::Switch => ("switch", serde_json::Value::Null),
                    SettingKind::Choice(names) => {
                        ("choice", serde_json::json!({ "choices": names }))
                    }
                    SettingKind::Number { unit, min, max } => (
                        "number",
                        serde_json::json!({ "unit": unit, "min": min, "max": max }),
                    ),
                    SettingKind::Count => ("count", serde_json::Value::Null),
                    SettingKind::Other => ("other", serde_json::Value::Null),
                };
                let mut entry = serde_json::json!({
                    "name": s.name, "kind": kind, "default": s.default, "doc": s.doc,
                });
                if let (Some(entry), serde_json::Value::Object(extra)) =
                    (entry.as_object_mut(), extra)
                {
                    entry.extend(extra);
                }
                entry
            })
            .collect();
        let text = serde_json::to_string_pretty(&serde_json::json!({
            "solver": solver.name(),
            "settings": list,
        }))
        .map_err(|e| format!("Failed to write the settings as JSON: {e}"))?;
        return Ok(format!("{text}\n"));
    }
    let mut out = format!("Settings of {}:\n", solver.name());
    if settings.is_empty() {
        out.push_str("  (none)\n");
    }
    for s in settings {
        let kind = match &s.kind {
            SettingKind::Switch => "true or false".to_owned(),
            SettingKind::Choice(names) => format!("one of {}", names.join(", ")),
            SettingKind::Number { unit, min, max } => match (min, max) {
                (Some(min), Some(max)) => format!("{min} to {max} {unit}"),
                (Some(min), None) => format!("at least {min} {unit}"),
                (None, Some(max)) => format!("at most {max} {unit}"),
                (None, None) => format!("a number in {unit}"),
            },
            SettingKind::Count => "a whole number".to_owned(),
            SettingKind::Other => "a value".to_owned(),
        };
        writeln!(out, "\n  {} = {}  ({kind})", s.name, s.default).expect("writing to a String");
        for line in s.doc.lines() {
            writeln!(out, "      {line}").expect("writing to a String");
        }
    }
    Ok(out)
}

/// What `mmsim algo list` prints: the built-in solvers, then the templates built from source.
fn algo_list() -> String {
    let mut out = String::from("Built in (run in this process, ready at once):\n");
    for builtin in mm_builtin::ALL {
        writeln!(
            out,
            "  - {:<16}{}: {}",
            builtin.id, builtin.name, builtin.about
        )
        .expect("writing to a String");
    }
    out.push_str(concat!(
        "\nStarter templates, built from source (they do not solve the maze):\n",
        "  - examples/c_template/template.c             (C11 SDK starter template)\n",
        "  - examples/cpp_template/template.cpp         (C++20 SDK starter template)\n",
        "  - examples/rust_template/Cargo.toml          (Rust SDK starter template)\n",
        "\nThe reference solver from source, as a program: mmsim run --algo examples/reference_rust\n",
        "Run your own solver from anywhere:             mmsim run --algo /path/to/my_solver.c\n",
        "Scaffold a new one:                            mmsim algo init --lang <c|cpp|rust> ./my_solver\n",
    ));
    out
}

/// The solver `spec` names: a built-in solver, served in this process, or a solver built from source and started.
fn resolve_solver(root: &Path, sdk_root: &Path, spec: &str) -> Result<SolverLink, String> {
    if let Some(builtin) = mm_builtin::find(spec) {
        return builtin.link().map_err(|e| error_chain(&e));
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
        "Could not locate solver '{spec}'. Pass a built-in solver (`mmsim algo list`) or a path to .c, .cpp, Cargo.toml or .so."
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

/// Physics steps the CSV export reads from the tape at a time.
const CSV_STEPS_A_READ: u64 = 10_000;

/// The rows a second of a thinned CSV export, `--csv-hz`, against the run's physics rate.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CsvRate {
    /// Physics steps from one row to the next, 1 and up; not a whole number in general.
    steps_a_row: f64,
}

impl CsvRate {
    /// `hz` rows a second of a run at `physics_hz` steps a second; refused for no rate above 0 or past the physics
    /// rate, which has a row at every step.
    fn new(hz: f64, physics_hz: f64) -> Result<Self, String> {
        if hz.is_nan() || hz <= 0.0 {
            return Err(format!("--csv-hz {hz}: the rate must be above 0 Hz"));
        }
        if hz > physics_hz {
            return Err(format!(
                "--csv-hz {hz}: the rate must be at most the physics rate, {physics_hz} Hz"
            ));
        }
        Ok(Self {
            steps_a_row: physics_hz / hz,
        })
    }

    /// Whether step `step` has a row: it is the step nearest to the time of a row.
    fn keeps(self, step: u64) -> bool {
        let row = (step as f64 / self.steps_a_row).round();
        (row * self.steps_a_row).round() == step as f64
    }
}

/// Writes the physics telemetry of `run` to a CSV file at `path`: every step, or the steps `every` keeps.
fn write_telemetry_csv(
    path: &Path,
    run: &RecordedRun,
    every: Option<CsvRate>,
) -> Result<(), String> {
    let out = telemetry_csv(run, every)?;
    fs::write(path, out).map_err(|e| format!("Failed to write CSV '{}': {}", path.display(), e))
}

/// The CSV of the physics telemetry of `run`, a row a step, or a row for each step `every` keeps.
fn telemetry_csv(run: &RecordedRun, every: Option<CsvRate>) -> Result<String, String> {
    let steps = run.steps().map_err(|e| error_chain(&e))?;
    let mut out = String::with_capacity(usize::try_from(steps).unwrap_or(0) * 100);
    out.push_str(
        "time_s,x_m,y_m,yaw_deg,speed_mps,vx_mps,vy_mps,omega_dps,lateral_g,traction_util,slip_angle_deg,is_slipping,collisions,status\n",
    );
    let clock = run.clock();
    let mut from = 0;
    while from < steps {
        let to = (from + CSV_STEPS_A_READ).min(steps);
        let robots = run.robots(from..to).map_err(|e| error_chain(&e))?;
        for r in robots
            .iter()
            .filter(|r| every.is_none_or(|e| e.keeps(r.step)))
        {
            let time_s = clock.seconds_of(r.step);
            writeln!(
                out,
                "{:.4},{:.5},{:.5},{:.2},{:.4},{:.4},{:.4},{:.2},{:.4},{:.4},{:.2},{},{},\"{}\"",
                time_s,
                r.pose.x_m,
                r.pose.y_m,
                r.pose.yaw_rad.to_degrees(),
                r.speed_mps(),
                r.forward_mps,
                r.lateral_mps,
                r.yaw_rate_rps.to_degrees(),
                r.lateral_g,
                r.traction_use,
                r.slip_angle_deg,
                u8::from(r.slipping),
                r.wall_hits,
                r.status.replace('"', "'")
            )
            .map_err(|e| format!("Failed to format the CSV: {e}"))?;
        }
        from = to;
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
    for setting in &s.solver_settings {
        println!("    {} = {}", setting.name, setting.value);
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_algo_list_names_each_builtin_solver_under_built_in() {
        let list = algo_list();
        let (built_in, from_source) = list
            .split_once("Starter templates")
            .expect("a section of templates");
        assert!(built_in.starts_with("Built in"), "{list}");
        for builtin in mm_builtin::ALL {
            assert!(
                built_in.contains(builtin.id),
                "{} is listed: {list}",
                builtin.id
            );
            assert!(built_in.contains(builtin.name), "{list}");
        }
        assert!(from_source.contains("examples/c_template/template.c"));
    }

    #[test]
    fn a_builtin_solver_runs_in_process_with_nothing_to_build() {
        // a root with no examples and no SDK: nothing can be built from it
        let nowhere = Path::new("/nonexistent-mmsim-root");
        for builtin in mm_builtin::ALL {
            let solver = resolve_solver(nowhere, nowhere, builtin.id).unwrap();
            assert_eq!(solver.name(), builtin.name);
        }
        let solver = resolve_solver(nowhere, nowhere, "Reference_Rust").unwrap();
        assert_eq!(solver.name(), mm_builtin::REFERENCE.name, "ids in any case");
        assert!(resolve_solver(nowhere, nowhere, "no_such_solver").is_err());
    }

    #[test]
    fn a_csv_rate_of_none_or_past_the_physics_rate_is_refused() {
        for hz in [0.0, -5.0, f64::NAN] {
            let e = CsvRate::new(hz, 1000.0).unwrap_err();
            assert!(e.contains("above 0 Hz"), "{e}");
        }
        let e = CsvRate::new(1001.0, 1000.0).unwrap_err();
        assert!(e.contains("at most the physics rate, 1000 Hz"), "{e}");
        assert!(CsvRate::new(1000.0, 1000.0).is_ok());
    }

    #[test]
    fn a_thinned_csv_has_a_row_at_the_step_nearest_each_period() {
        let kept = |hz: f64| -> Vec<u64> {
            let rate = CsvRate::new(hz, 1000.0).unwrap();
            (0..=1000).filter(|&s| rate.keeps(s)).collect()
        };
        assert_eq!(kept(1000.0).len(), 1001, "a row every step");
        let tens = kept(100.0);
        assert_eq!(tens.len(), 101);
        assert!(tens.starts_with(&[0, 10, 20]), "{tens:?}");
        // 3 Hz: rows at 0, 333.3, 666.7 and 1000 ms, each at its nearest step
        assert_eq!(kept(3.0), [0, 333, 667, 1000]);
    }

    #[test]
    fn the_csv_export_keeps_a_row_a_step_unless_thinned() {
        let maze = Maze::generate_solvable(4, 4, 1);
        let settings = SimSettings {
            physics_hz: 1000.0,
            sensor_hz: 50.0,
            max_time_s: 1.0,
        };
        let (profile, cad) = (RobotProfile::default(), CadModel::default_classic_chassis());
        let solver = SolverLink::builtin_demo().unwrap();
        let mut session = SimulationSession::new(maze, profile, cad, settings, solver).unwrap();
        let tape = TapeProject::in_memory().unwrap();
        let (_, id) = run_session(&mut session, false, Some(&tape)).unwrap();
        let run = tape.read(id.unwrap()).unwrap();
        let rows = |every| telemetry_csv(&run, every).unwrap().lines().count() - 1;
        let steps = usize::try_from(run.steps().unwrap()).unwrap();
        assert_eq!(rows(None), steps, "a row every physics step");
        let ten = CsvRate::new(10.0, 1000.0).unwrap();
        assert_eq!(
            rows(Some(ten)),
            steps.div_ceil(100),
            "a row every 100 steps"
        );
    }
}
