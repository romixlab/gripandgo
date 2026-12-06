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
fn a_recorded_sweep_lays_its_runs_one_after_another() {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("sweep_in_order");
    if dir.exists() {
        std::fs::remove_dir_all(&dir).expect("an old scratch folder goes");
    }
    std::fs::create_dir_all(&dir).expect("a scratch folder");
    let tape = dir.join("sweep.wwt");
    let tape_arg = tape.to_str().expect("a UTF-8 path");
    let out = mmsim(&[
        "sweep",
        "--maze",
        "g1-8x8-3",
        "--masses-g",
        "58,95",
        "--mu-statics",
        "1.0",
        "--max-time",
        "0.4",
        "--record",
        tape_arg,
        "--run-gap-s",
        "0.25",
    ]);
    assert!(out.status.success(), "{out:?}");

    let project = mm_tape::TapeProject::open_read(&tape).expect("the sweep's project");
    let runs: Vec<_> = project
        .runs()
        .into_iter()
        .map(|id| project.read(id).expect("each run reads"))
        .collect();
    let [first, second] = runs.as_slice() else {
        panic!("a run a point, not {}", runs.len());
    };
    assert_eq!(first.clock().start().0, 0, "the first run from tick 0");
    let gap = second.clock().start().0 - first.end().expect("an end").0;
    assert_eq!(gap, 250_000_000, "the second after the first, 0.25 s apart");

    let svg = dir.join("second.svg");
    let svg_arg = svg.to_str().expect("a UTF-8 path");
    let at = ["--run", "2", "--at-time", "0.2", "--render-svg", svg_arg];
    let out = mmsim(&[&["replay", tape_arg][..], &at[..]].concat());
    assert!(out.status.success(), "{out:?}");
    assert!(
        svg.exists(),
        "the second run renders at 0.2 s from its start"
    );

    let out = mmsim(&["sweep", "--run-gap-s=-1"]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success());
    assert!(stderr.contains("a time of 0 s or more"), "{stderr}");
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
        (35_000..=36_100).contains(&samples),
        "about 0.5 s at 48 kHz and the 0.25 s end beep after it: {samples} samples"
    );
}

#[test]
fn a_setting_set_on_the_command_line_is_the_one_the_run_records() {
    let out = mmsim(&["algo", "settings", "reference_rust", "--json"]);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let listed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    let field = |name: &str| listed.pointer(&format!("/settings/0/{name}")).cloned();
    let text = |s: &str| Some(serde_json::Value::from(s));
    assert_eq!(field("name"), text("per_cell_braking"), "{listed}");
    assert_eq!(field("kind"), text("switch"), "{listed}");
    assert_eq!(field("default"), text("true"), "{listed}");
    assert!(
        field("doc")
            .and_then(|d| d.as_str().map(str::to_owned))
            .is_some_and(|d| d.starts_with("Brake for every cell")),
        "{listed}"
    );

    let run = |set: &str| {
        mmsim(&[
            "run",
            "--algo",
            "reference_rust",
            "--maze",
            "g1-8x8-3",
            "--max-time",
            "0.3",
            "--json",
            "--set",
            set,
        ])
    };
    let out = run("per_cell_braking=false");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let summary: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(
        summary.get("solver_settings"),
        Some(&serde_json::json!([{ "name": "per_cell_braking", "value": "false" }])),
        "the run records the value set"
    );

    let out = run("per_cell_brakes=false");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "a wrong name fails the run");
    assert!(
        stderr.contains("no setting `per_cell_brakes`; it has per_cell_braking"),
        "{stderr}"
    );
}
