//! `mmsim-gui` driven through its binary, where it answers without a window.

#[path = "../../../../build-info/check.rs"]
mod check;

use std::process::{Command, Output};

/// `mmsim-gui` run with `args`, without the build's `CARGO_*` variables and without a display, so a window it
/// tried to open would fail the run.
fn mmsim_gui(args: &[&str]) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_mmsim-gui"));
    for (key, _) in std::env::vars_os() {
        if key.to_string_lossy().starts_with("CARGO") {
            cmd.env_remove(key);
        }
    }
    for key in ["DISPLAY", "WAYLAND_DISPLAY", "WAYLAND_SOCKET"] {
        cmd.env_remove(key);
    }
    cmd.args(args).output().expect("mmsim-gui runs")
}

#[test]
fn the_version_names_the_commit() {
    for flag in ["--version", "-V"] {
        let out = mmsim_gui(&[flag]);
        assert!(out.status.success(), "{out:?}");
        let stdout = String::from_utf8_lossy(&out.stdout);
        check::assert_version_line(&stdout, "mmsim-gui", env!("CARGO_PKG_VERSION"));
    }
}

#[test]
fn help_prints_the_usage() {
    let out = mmsim_gui(&["--help"]);
    assert!(out.status.success(), "{out:?}");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("mmsim-gui --help | --version"), "{stdout}");
}
