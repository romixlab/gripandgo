//! The mazes, robots and solvers found under the simulation root.

use crate::app::NamedEntry;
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

pub(crate) fn discover_algos(root: &Path) -> Vec<NamedEntry> {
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

    // 2. The examples bundled with the simulator: the starter templates, which do not solve the maze, and the
    //    reference solver, which does
    let examples = [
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
        (
            "Rust Reference Solver (flood fill)",
            root.join("examples/reference_rust/Cargo.toml"),
        ),
    ];
    for (lbl, p) in examples {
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
