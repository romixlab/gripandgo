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

#[test]
fn audio_writes_the_runs_sound_to_a_wav_file() {
    let wav = Path::new(env!("CARGO_TARGET_TMPDIR")).join("mmsim-run-audio.wav");
    let path = wav.to_str().expect("a UTF-8 temp path");
    let out = mmsim(&[
        "run",
        "--maze",
        "g1-8x8-3",
        "--algo",
        "demo",
        "--max-time",
        "0.5",
        "--audio",
        path,
    ]);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "{stdout}{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout.contains("Saved Audio : "), "{stdout}");
    let bytes = std::fs::read(&wav).unwrap();
    let field = |at: usize, len: usize| bytes.get(at..at + len).expect("the WAV header");
    assert_eq!(field(0, 4), b"RIFF");
    assert_eq!(field(8, 4), b"WAVE");
    assert_eq!(field(22, 2), 1u16.to_le_bytes(), "mono");
    assert_eq!(field(24, 4), 48_000u32.to_le_bytes(), "48 kHz");
    assert_eq!(field(34, 2), 16u16.to_le_bytes(), "16-bit");
    let samples = (bytes.len() - 44) / 2;
    assert!(
        (23_000..=24_100).contains(&samples),
        "about 0.5 s at 48 kHz: {samples} samples"
    );
}
