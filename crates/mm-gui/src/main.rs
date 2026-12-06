//! `mmsim-gui`: the desktop app that plays a micromouse run with its trail, sensor rays and playback controls.

mod app;
mod canvas;
mod maze_ids;
mod panels;
mod picker;
mod presets;
mod recording;
mod session;
mod shown;
mod sound;
#[cfg(test)]
mod tests;
mod theme;
mod timeline;
mod views;
mod worker;

use app::MicromouseGuiApp;
use eframe::egui;
use mm_solver_host::Invocation;
use recording::{Recording, RecordingError};
use std::path::Path;
use std::time::Duration;

/// Why the app ended with an error.
#[derive(Debug)]
enum MainError {
    /// The window failed.
    Gui(eframe::Error),
    /// The solver host subcommand failed.
    Host(mm_solver_host::HostError),
    /// The tape the runs are recorded to could not be made.
    Record(RecordingError),
    /// An option without the value it takes, and what it takes.
    Usage {
        option: &'static str,
        takes: &'static str,
    },
}

impl std::fmt::Display for MainError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Gui(e) => write!(f, "{e}"),
            Self::Host(e) => write!(f, "{e}"),
            Self::Record(_) => f.write_str("cannot record the runs"),
            Self::Usage { option, takes } => write!(f, "{option} takes {takes}"),
        }
    }
}

impl std::error::Error for MainError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Gui(e) => Some(e),
            Self::Host(e) => std::error::Error::source(e),
            Self::Record(e) => Some(e),
            Self::Usage { .. } => None,
        }
    }
}

#[expect(
    clippy::print_stdout,
    reason = "--help and --version print on stdout and exit"
)]
fn main() -> Result<(), MainError> {
    // a C or C++ solver runs in this executable's solver host subcommand, started by `mm_launch`
    if let Some(host) = Invocation::from_args(std::env::args_os()) {
        return host.and_then(|h| h.run()).map_err(MainError::Host);
    }
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("mmsim-gui — Micromouse Physics & Maze-Solving Desktop Simulator");
        println!(
            "Usage: mmsim-gui [--maze <file>] [--algo <file|id>] [--cad <file>] [--record <file.wwt>] [--run-gap-s <s>] [--paused]"
        );
        println!("       mmsim-gui --help | --version");
        println!();
        let builtins: Vec<&str> = mm_builtin::ALL.iter().map(|b| b.id).collect();
        println!(
            "--algo takes a solver to build from source, or a built-in solver: {}.",
            builtins.join(", ")
        );
        println!();
        println!(
            "Every run is recorded to an eventfull project: a temporary one removed at exit, or the new"
        );
        println!(
            "project at --record's path, kept. The runs lie one after another on the project's time axis,"
        );
        println!(
            "--run-gap-s seconds apart ({} s unless given).",
            mm_tape::RUN_GAP_DEFAULT.as_secs_f64()
        );
        return Ok(());
    }
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("mmsim-gui {}", env!("MM_VERSION"));
        return Ok(());
    }
    let recording = recording_of(&args)?;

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
        Box::new(move |cc| Ok(Box::new(MicromouseGuiApp::new(cc, &args, recording)))),
    )
    .map_err(MainError::Gui)
}

/// The tape to record the runs to: a new project at `--record`'s path, else a temporary one, its runs `--run-gap-s`
/// apart.
fn recording_of(args: &[String]) -> Result<Recording, MainError> {
    let gap = run_gap(args)?;
    let Some(at) = args.iter().position(|a| a == "--record") else {
        return Recording::temporary(gap).map_err(MainError::Record);
    };
    let path = args.get(at + 1).ok_or(MainError::Usage {
        option: "--record",
        takes: "a path",
    })?;
    Recording::at(Path::new(path), gap).map_err(MainError::Record)
}

/// The time from the end of one run to the start of the next: `--run-gap-s`'s seconds, else the default.
fn run_gap(args: &[String]) -> Result<Duration, MainError> {
    let Some(at) = args.iter().position(|a| a == "--run-gap-s") else {
        return Ok(mm_tape::RUN_GAP_DEFAULT);
    };
    args.get(at + 1)
        .and_then(|s| s.parse::<f64>().ok())
        .and_then(|s| Duration::try_from_secs_f64(s).ok())
        .ok_or(MainError::Usage {
            option: "--run-gap-s",
            takes: "a time in seconds, 0 or more",
        })
}
