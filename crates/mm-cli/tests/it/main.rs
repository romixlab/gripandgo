//! `mmsim` driven through its binary, as a person runs it.

#[path = "../../../../build-info/check.rs"]
mod check;

use std::path::Path;
use std::process::{Command, Output};

/// `mmsim` run with `args` from the workspace root, without the build's `CARGO_*` variables.
fn mmsim(args: &[&str]) -> Output {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_mmsim"));
    for (key, _) in std::env::vars_os() {
        if key.to_string_lossy().starts_with("CARGO") {
            cmd.env_remove(key);
        }
    }
    cmd.args(args)
        .current_dir(root)
        .output()
        .expect("mmsim runs")
}

#[test]
fn a_maze_id_runs_its_generated_maze() {
    let run = |id| mmsim(&["run", "--maze", id, "--algo", "demo", "--max-time", "0.2"]);
    let out = run("g1-8x8-3");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "{stdout}{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout.contains("Maze           : g1-8x8-3"), "{stdout}");

    let out = run("g2-8x8-3");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success());
    assert!(
        stderr.contains("it is no maze id: generator g2 is not in this build, which has g1"),
        "{stderr}"
    );
}

#[test]
fn the_version_names_the_commit() {
    let out = mmsim(&["--version"]);
    assert!(out.status.success(), "{out:?}");
    let stdout = String::from_utf8_lossy(&out.stdout);
    check::assert_version_line(&stdout, "mmsim", env!("CARGO_PKG_VERSION"));
}
