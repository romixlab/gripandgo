//! `mmsim-gui`: the desktop app that plays a micromouse run with its trail, sensor rays and playback controls.

mod app;
mod canvas;
mod panels;
mod picker;
mod presets;
mod session;
#[cfg(test)]
mod tests;

use app::MicromouseGuiApp;
use eframe::egui;
use mm_solver_host::Invocation;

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
