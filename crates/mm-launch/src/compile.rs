//! Building a solver from source: C and C++ into a shared library, a Rust crate into a program.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

/// A solver ready to start.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Built {
    /// A shared library on the C contract, for the solver host.
    Library(PathBuf),
    /// A program that serves itself (`micromouse_sdk::run`).
    Program(PathBuf),
}

/// Why a solver could not be built.
#[derive(Debug)]
pub enum BuildError {
    /// The path doesn't exist.
    NotFound(PathBuf),
    /// The path is not a solver: not `.c`, `.cpp`, `.cc`, `.cxx`, `.so`, a Rust crate or a directory holding one.
    Unsupported(PathBuf),
    /// Reading a directory or making the output directory failed.
    Io(std::io::Error),
    /// The compiler or cargo could not be started.
    Spawn {
        tool: &'static str,
        error: std::io::Error,
    },
    /// The compiler or cargo failed, with what it printed on stderr.
    Failed { tool: &'static str, stderr: String },
    /// cargo built the crate but named no binary.
    NoBinary(PathBuf),
}

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotFound(p) => write!(f, "'{}' does not exist", p.display()),
            Self::Unsupported(p) => write!(
                f,
                "'{}' is not a solver: expected .c, .cpp, .cc, .cxx, .so, a Rust crate's Cargo.toml or a directory with one of them",
                p.display()
            ),
            Self::Io(_) => f.write_str("a file operation failed"),
            Self::Spawn { tool, .. } => write!(f, "`{tool}` could not be started"),
            Self::Failed { tool, stderr } => write!(f, "`{tool}` failed:\n{stderr}"),
            Self::NoBinary(p) => write!(
                f,
                "cargo built '{}' but it has no binary: a Rust solver is a program calling micromouse_sdk::run",
                p.display()
            ),
        }
    }
}

impl std::error::Error for BuildError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) | Self::Spawn { error: e, .. } => Some(e),
            _ => None,
        }
    }
}

/// Builds the solver at `path` if it is source; `sdk_root` is the SDK directory with `c/`.
///
/// # Errors
///
/// The path is no solver, or building it failed.
pub fn build(path: &Path, sdk_root: &Path) -> Result<Built, BuildError> {
    if !path.exists() {
        return Err(BuildError::NotFound(path.to_path_buf()));
    }
    if path.is_dir() {
        let cargo_toml = path.join("Cargo.toml");
        if cargo_toml.exists() {
            return build_rust(&cargo_toml);
        }
        for entry in fs::read_dir(path).map_err(BuildError::Io)? {
            let p = entry.map_err(BuildError::Io)?.path();
            if matches!(extension(&p).as_str(), "c" | "cpp" | "cc" | "cxx") {
                return build(&p, sdk_root);
            }
        }
        return Err(BuildError::Unsupported(path.to_path_buf()));
    }
    if path.file_name().is_some_and(|n| n == "Cargo.toml") {
        return build_rust(path);
    }
    match extension(path).as_str() {
        "so" => Ok(Built::Library(path.to_path_buf())),
        "c" => build_c(path, sdk_root, Language::C),
        "cpp" | "cc" | "cxx" => build_c(path, sdk_root, Language::Cpp),
        "rs" => path
            .ancestors()
            .map(|dir| dir.join("Cargo.toml"))
            .find(|c| c.exists())
            .map_or_else(
                || Err(BuildError::Unsupported(path.to_path_buf())),
                |c| build_rust(&c),
            ),
        _ => Err(BuildError::Unsupported(path.to_path_buf())),
    }
}

fn extension(path: &Path) -> String {
    path.extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
}

#[derive(Clone, Copy)]
enum Language {
    C,
    Cpp,
}

/// Runs `command`; its stderr is the error when it fails.
fn run(tool: &'static str, command: &mut Command) -> Result<std::process::Output, BuildError> {
    let output = command
        .output()
        .map_err(|error| BuildError::Spawn { tool, error })?;
    if output.status.success() {
        Ok(output)
    } else {
        Err(BuildError::Failed {
            tool,
            stderr: String::from_utf8_lossy(&output.stderr).into_owned(),
        })
    }
}

/// Compiles a C or C++ solver into `lib<stem>.so`, linked with the C requantize of `micromouse_units.h`.
fn build_c(src: &Path, sdk_root: &Path, language: Language) -> Result<Built, BuildError> {
    let include_dir = sdk_root.join("c");
    let out_dir = std::env::temp_dir().join(format!("mmsim_solvers_{}", std::process::id()));
    fs::create_dir_all(&out_dir).map_err(BuildError::Io)?;
    let stem = src.file_stem().and_then(|s| s.to_str()).unwrap_or("solver");
    let requantize = out_dir.join(format!("sw_requantize_{stem}.o"));
    run(
        "gcc",
        Command::new("gcc")
            .args(["-std=c99", "-O2", "-fPIC", "-c"])
            .arg(include_dir.join("sw_requantize.c"))
            .arg("-o")
            .arg(&requantize),
    )?;
    let out_so = out_dir.join(format!("lib{stem}.so"));
    let (tool, standard) = match language {
        Language::C => ("gcc", "-std=c11"),
        Language::Cpp => ("g++", "-std=c++20"),
    };
    run(
        tool,
        Command::new(tool)
            .args([standard, "-O2", "-shared", "-fPIC", "-Wall", "-I"])
            .arg(&include_dir)
            .arg(src)
            .arg(&requantize)
            .arg("-lm")
            .arg("-o")
            .arg(&out_so),
    )?;
    Ok(Built::Library(out_so))
}

/// Builds a Rust solver crate in release and finds its binary in cargo's messages.
fn build_rust(cargo_toml: &Path) -> Result<Built, BuildError> {
    let build = |offline: bool| {
        let mut command = Command::new("cargo");
        command.args([
            "build",
            "--release",
            "--message-format=json-render-diagnostics",
        ]);
        if offline {
            command.arg("--offline");
        }
        run("cargo", command.arg("--manifest-path").arg(cargo_toml))
    };
    // offline first, so a build with every dependency at hand doesn't touch the network
    let output = build(true).or_else(|_| build(false))?;
    String::from_utf8_lossy(&output.stdout)
        .lines()
        .filter_map(|line| serde_json::from_str::<serde_json::Value>(line).ok())
        .filter(|m| {
            m.get("reason").and_then(serde_json::Value::as_str) == Some("compiler-artifact")
                && m.pointer("/target/kind/0")
                    .and_then(serde_json::Value::as_str)
                    == Some("bin")
        })
        .filter_map(|m| m.get("executable")?.as_str().map(PathBuf::from))
        .next_back()
        .map(Built::Program)
        .ok_or_else(|| BuildError::NoBinary(cargo_toml.to_path_buf()))
}
