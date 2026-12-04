//! The mazes, robots and solvers found under the simulation root.

use crate::app::NamedEntry;
use mm_builtin::Builtin;
use mm_core::maze::Maze;
use mm_core::physics::RobotProfile;
use std::fs;
use std::path::{Path, PathBuf};

pub(crate) fn discover_mazes(root: &Path) -> Vec<NamedEntry> {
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

pub(crate) fn discover_robots(root: &Path) -> Vec<NamedEntry> {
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

pub(crate) fn default_algo_browse_dir(root: &Path) -> PathBuf {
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

/// Where a solver comes from.
#[derive(Clone, Debug)]
pub(crate) enum SolverSource {
    /// Built into the app: served in this process, ready at once.
    Builtin(&'static Builtin),
    /// A source file, crate or library: built and started in a process of its own.
    File(PathBuf),
}

/// A solver in the solver list.
#[derive(Clone, Debug)]
pub(crate) struct SolverEntry {
    pub(crate) label: String,
    pub(crate) source: SolverSource,
}

impl SolverEntry {
    /// The entry of a built-in solver, under its own name.
    fn builtin(builtin: &'static Builtin) -> Self {
        Self {
            label: builtin.name.to_owned(),
            source: SolverSource::Builtin(builtin),
        }
    }

    /// The entry of the solver at `path`, built from source when it runs.
    pub(crate) fn file(label: String, path: PathBuf) -> Self {
        Self {
            label,
            source: SolverSource::File(path),
        }
    }

    /// The solver's source or library, unless it is built in.
    #[cfg(test)]
    pub(crate) fn path(&self) -> Option<&Path> {
        match &self.source {
            SolverSource::Builtin(_) => None,
            SolverSource::File(path) => Some(path),
        }
    }

    /// Whether the solver is built in.
    pub(crate) fn is_builtin(&self) -> bool {
        matches!(self.source, SolverSource::Builtin(_))
    }
}

/// The solvers to choose from: the private ones beside the simulator, the built-in ones, then the starter templates.
pub(crate) fn discover_algos(root: &Path) -> Vec<SolverEntry> {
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
                out.push(SolverEntry::file(format!("{dir_name} (private)"), entry));
            }
        }
    }

    // 2. The solvers built into the app, ready at once: the reference solver, which solves the maze, and the demo
    out.extend(mm_builtin::ALL.into_iter().map(SolverEntry::builtin));

    // 3. The starter templates bundled with the simulator, built from source; they do not solve the maze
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
            out.push(SolverEntry::file(lbl.to_owned(), p));
        }
    }
    out
}

/// Selects the solver `spec` names, a built-in solver's id or a path, adding an entry for a path not listed; its index.
pub(crate) fn select_solver(entries: &mut Vec<SolverEntry>, spec: &str) -> usize {
    if let Some(builtin) = mm_builtin::find(spec)
        && let Some(idx) = entries
            .iter()
            .position(|e| matches!(e.source, SolverSource::Builtin(b) if b.id == builtin.id))
    {
        return idx;
    }
    select_solver_file(entries, PathBuf::from(spec))
}

/// Selects the solver at `path`, adding an entry named after its file or crate when it is not listed; its index.
pub(crate) fn select_solver_file(entries: &mut Vec<SolverEntry>, path: PathBuf) -> usize {
    let solver = solver_file(&path);
    let listed = entries.iter().position(|e| match &e.source {
        SolverSource::File(p) => solver_file(p) == solver,
        SolverSource::Builtin(_) => false,
    });
    if let Some(idx) = listed {
        return idx;
    }
    let label = solver
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("Custom Solver")
        .to_owned();
    entries.push(SolverEntry::file(label, path));
    entries.len() - 1
}

/// What the solver at `path` is, the same for every path to it: a C or C++ source or library, or a Rust crate's
/// directory for its `Cargo.toml`, its directory or a source file in it.
fn solver_file(path: &Path) -> PathBuf {
    let path = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let crate_dir = if path.file_name().is_some_and(|n| n == "Cargo.toml") {
        path.parent()
    } else if path.extension().is_some_and(|e| e == "rs") {
        // the crate cargo builds for a source file, as `mm_launch::build` finds it
        path.ancestors().find(|d| d.join("Cargo.toml").is_file())
    } else {
        None
    };
    crate_dir.map_or(path.clone(), Path::to_path_buf)
}
