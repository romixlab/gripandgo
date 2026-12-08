mod follow;
mod period;
mod play;
mod saved;

use crate::app::MicromouseGuiApp;
use crate::presets::select_solver;
use crate::recording::{Recording, RunStart};
use crate::sound::Sound;
use crate::theme;
use crate::timeline::link::Place;
use eframe::egui::{self, Pos2, Rect, Vec2};
use eventfull_time::Tick;
use eventfull_timeline::surface::Body;
use eventfull_timeline::widget::{FOLDED_LABEL, SETTINGS_LABEL, TRUE_TIME_LABEL};
use eventfull_view::IdleMode;
use eventfull_view::series::CursorSample;
use mm_core::physics::RobotProfile;
use mm_core::sim::SimulationSession;
use mm_core::solver::SolverLink;
use std::path::PathBuf;
use std::sync::Arc;

const SCREEN_W: f32 = 1260.0;
const SCREEN_H: f32 = 820.0;

fn render_primitives(
    ctx: &egui::Context,
    app: &mut MicromouseGuiApp,
) -> Vec<egui::epaint::ClippedPrimitive> {
    let raw = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(
            Pos2::ZERO,
            Vec2::new(SCREEN_W, SCREEN_H),
        )),
        ..Default::default()
    };
    let mut out = ctx.run_ui(raw, |ui| {
        app.render_ui(ui);
    });
    // No renderer applies texture updates here; a dropped unapplied delta panics.
    out.textures_delta.clear();
    ctx.tessellate(out.shapes, 1.0)
}

fn assert_vertices_on_screen(mesh: &egui::Mesh, what: &str) {
    for v in &mesh.vertices {
        assert!(
            v.pos.x.is_finite() && v.pos.y.is_finite(),
            "Non-finite vertex in egui mesh ({what})"
        );
        assert!(
            v.pos.x >= -20.0
                && v.pos.x <= SCREEN_W + 20.0
                && v.pos.y >= -20.0
                && v.pos.y <= SCREEN_H + 20.0,
            "Out-of-bounds vertex spike ({what}): {:?}",
            v.pos
        );
    }
}

/// Whether `col` is `base` shaded: opaque, its channels in `base`'s proportions.
fn is_shade_of(col: [u8; 4], base: egui::Color32) -> bool {
    let [r, g, b, a] = col.map(f32::from);
    let [br, bg, bb] = [base.r(), base.g(), base.b()].map(f32::from);
    a == 255.0 && b > 0.0 && (r / b - br / bb).abs() < 0.04 && (g / b - bg / bb).abs() < 0.04
}

/// Check the triangles of the maze canvas (x > 300) and count the wall triangles.
fn check_canvas_triangles(mesh: &egui::Mesh) -> usize {
    let mut wall_tris = 0usize;
    for idx_tri in mesh.indices.as_chunks::<3>().0 {
        let [v0, v1, v2] =
            idx_tri.map(|i| *mesh.vertices.get(i as usize).expect("mesh index in range"));
        if v0.pos.x > 300.0 && v1.pos.x > 300.0 && v2.pos.x > 300.0 {
            let span_x =
                v0.pos.x.max(v1.pos.x).max(v2.pos.x) - v0.pos.x.min(v1.pos.x).min(v2.pos.x);
            let span_y =
                v0.pos.y.max(v1.pos.y).max(v2.pos.y) - v0.pos.y.min(v1.pos.y).min(v2.pos.y);
            let col = v0.color.to_array();
            if col == theme::WALL.to_array() {
                wall_tris += 1;
            }
            // the robot's shaded CAD triangles never span more than its chassis (~40 px)
            assert!(
                !(is_shade_of(col, theme::ROBOT) && span_y > 80.0),
                "Detected oversized robot triangle ({span_x:.1}x{span_y:.1} px, color={col:?})!"
            );
        }
    }
    wall_tris
}

#[test]
fn verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls() {
    let ctx = egui::Context::default();
    // A root without presets: the first built-in solver runs in this process. A solver preset would start this
    // test binary as its solver host, which it cannot be.
    let recording = Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    assert_eq!(
        app.banner_message, None,
        "the built-in solver starts without an error"
    );
    app.playing = false;

    // Advance simulation to 9.70s (matching the user's screenshot timestamp!)
    app.advance(9.70);

    // Run two frames so egui layout stabilizes completely
    let mut final_primitives = Vec::new();
    for _ in 0..2 {
        final_primitives = render_primitives(&ctx, &mut app);
    }

    assert!(
        !final_primitives.is_empty(),
        "Expected tessellated primitives"
    );

    let mut wall_tris = 0usize;
    for prim in &final_primitives {
        if let egui::epaint::Primitive::Mesh(ref mesh) = prim.primitive {
            assert_vertices_on_screen(mesh, "default robot");
            wall_tris += check_canvas_triangles(mesh);
        }
    }
    assert!(
        wall_tris > 100,
        "Expected >100 maze wall triangles in canvas, got {wall_tris}"
    );

    // Also test every bundled robot 3D CAD profile (.stl & .obj) across 16 yaw angles
    let presets = app.robot_presets.clone();
    for (idx, entry) in presets.iter().enumerate() {
        let Some(ref p) = entry.path else { continue };
        let (prof, cad_m) = RobotProfile::load_toml(p).expect("load bundled robot");
        app.selected_robot_idx = idx;
        app.robot = prof;
        app.cad = cad_m;
        app.rebuild_simulation(false);
        app.advance(2.5);
        app.sync_shown();

        for step_yaw in 0..16 {
            // the robot shown is read once a step: turned here, it stays turned while the run is paused
            if let Some(robot) = app.shown.robot_mut() {
                robot.pose.yaw_rad = (step_yaw as f32) * std::f32::consts::TAU / 16.0;
            }
            for prim in render_primitives(&ctx, &mut app) {
                if let egui::epaint::Primitive::Mesh(mesh) = prim.primitive {
                    let what = format!("'{}' at yaw step {step_yaw}", entry.label);
                    assert_vertices_on_screen(&mesh, &what);
                }
            }
        }
    }
}

#[test]
fn the_algo_argument_selects_that_solver() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let template = manifest.join("../../examples/c_template/template.c");
    let args = [
        "mmsim-gui".to_owned(),
        "--algo".to_owned(),
        template.display().to_string(),
    ];
    let app = MicromouseGuiApp::new_in(
        manifest,
        &args,
        Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
    );
    let selected = app.algo_presets.get(app.selected_algo_idx);
    assert_eq!(
        selected.and_then(|e| e.path()),
        Some(template.as_path()),
        "the solver --algo names is the one selected"
    );
}

#[test]
fn the_builtin_solvers_are_listed_and_start_at_once() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    for builtin in mm_builtin::ALL {
        let args = [
            "mmsim-gui".to_owned(),
            "--algo".to_owned(),
            builtin.id.to_owned(),
        ];
        let mut app = MicromouseGuiApp::new_in(
            manifest.clone(),
            &args,
            Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
        );
        let selected = app
            .algo_presets
            .get(app.selected_algo_idx)
            .expect("the solver selected is listed");
        assert!(selected.is_builtin(), "{} is marked built-in", builtin.id);
        assert_eq!(selected.label, builtin.name);
        assert_eq!(app.starter.starting(), None, "nothing to build or wait for");
        assert_eq!(app.banner_message, None);
        assert_eq!(
            app.session.algorithm_name, builtin.name,
            "its run is there at once"
        );
        assert!(
            app.recording.observer().is_some(),
            "and on the tape from its start"
        );
    }
}

#[test]
fn the_solver_list_offers_the_builtins_and_builds_only_the_templates() {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let entries = crate::presets::discover_algos(&repo);
    for builtin in mm_builtin::ALL {
        assert!(
            entries
                .iter()
                .any(|e| e.is_builtin() && e.label == builtin.name),
            "{} is listed",
            builtin.id
        );
    }
    let from_source: Vec<_> = entries.iter().filter_map(|e| e.path()).collect();
    assert!(
        from_source
            .iter()
            .all(|p| !p.to_string_lossy().contains("reference_rust")),
        "the reference solver is not built from source: {from_source:?}"
    );
    assert!(
        from_source
            .iter()
            .any(|p| p.ends_with("examples/c_template/template.c")),
        "the templates are: {from_source:?}"
    );
}

#[test]
fn a_solver_path_takes_its_listed_name_or_its_crate_name() {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut entries = crate::presets::discover_algos(&repo);
    let listed = entries.len();
    let spec = |p: &str| repo.join(p).display().to_string();

    let template = select_solver(&mut entries, &spec("examples/c_template/template.c"));
    assert_eq!(entries.len(), listed, "a listed solver is not listed twice");
    assert_eq!(
        entries.get(template).map(|e| e.label.as_str()),
        Some("C11 SDK Template")
    );

    let reference = select_solver(&mut entries, &spec("examples/reference_rust/Cargo.toml"));
    assert_eq!(
        entries.get(reference).map(|e| e.label.as_str()),
        Some("reference_rust"),
        "a crate goes by its directory's name, not Cargo.toml"
    );
    let again = select_solver(&mut entries, &spec("examples/reference_rust"));
    assert_eq!(again, reference, "the crate's directory is the same solver");
    let source = select_solver(&mut entries, &spec("examples/reference_rust/src/main.rs"));
    assert_eq!(source, reference, "and so is a source file of the crate");
    assert_eq!(entries.len(), listed + 1);
}

/// The longest a test waits for a solver to be built and started, in seconds.
const START_TIME_S_MAX: u64 = 60;

#[test]
fn a_solver_to_build_starts_on_a_worker_and_its_run_begins_when_installed() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let template = manifest.join("../../examples/c_template/template.c");
    let args = [
        "mmsim-gui".to_owned(),
        "--algo".to_owned(),
        template.display().to_string(),
    ];
    let mut app = MicromouseGuiApp::new_in(
        manifest,
        &args,
        Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
    );
    assert_eq!(
        app.starter.starting(),
        Some("template.c"),
        "the app does not wait for the build"
    );
    assert!(
        app.recording.observer().is_none(),
        "no run on the tape before its session is there"
    );
    app.advance(0.5);
    assert_eq!(
        app.session.sim_time_s.to_bits(),
        0.0f32.to_bits(),
        "nothing runs meanwhile"
    );

    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(START_TIME_S_MAX);
    while app.starter.starting().is_some() {
        assert!(std::time::Instant::now() < deadline, "the solver starts");
        std::thread::sleep(std::time::Duration::from_millis(10));
        app.take_started();
    }
    assert!(
        app.recording.observer().is_some(),
        "the run begins on the tape with its session"
    );
}

#[test]
fn every_run_the_app_plays_is_a_run_of_its_tape() {
    let dir = std::env::temp_dir().join(format!("mm_gui_app_tape_{}", std::process::id()));
    std::fs::remove_dir_all(&dir).ok();
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("runs.wwt");
    let recording = Recording::at(&path, mm_tape::RUN_GAP_DEFAULT).unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    app.advance(0.5);
    app.rebuild_simulation(false);
    app.advance(0.25);
    assert_eq!(app.banner_message, None, "the tape takes both runs");
    drop(app);

    let options = eventfull_store::StoreOptions::deterministic();
    let follow = eventfull_store::Follow::OnRefresh;
    let store = eventfull_store::Store::open_read(&path, options, follow).unwrap();
    assert_eq!(
        store.snapshot().unwrap().closed.len(),
        2,
        "the restart is a run of its own"
    );
    drop(store);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_new_sensor_rate_restarts_the_run_and_the_tape_takes_it() {
    let dir = std::env::temp_dir().join(format!("mm_gui_sensor_rate_{}", std::process::id()));
    std::fs::remove_dir_all(&dir).ok();
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("runs.wwt");
    let recording = Recording::at(&path, mm_tape::RUN_GAP_DEFAULT).unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    let playing = app.playing;
    app.advance(1.0);
    app.set_sensor_hz(100.0);
    assert_eq!(app.session.settings.sensor_hz.to_bits(), 100.0f32.to_bits());
    assert_eq!(
        app.session.sim_time_s.to_bits(),
        0.0f32.to_bits(),
        "a new run"
    );
    assert_eq!(app.playing, playing, "playing or paused as before");
    app.advance(1.0);
    assert_eq!(app.banner_message, None, "the tape takes the run at 100 Hz");
    drop(app);

    let options = eventfull_store::StoreOptions::deterministic();
    let follow = eventfull_store::Follow::OnRefresh;
    let store = eventfull_store::Store::open_read(&path, options, follow).unwrap();
    assert_eq!(
        store.snapshot().unwrap().closed.len(),
        2,
        "the run at 50 Hz and the one at 100 Hz"
    );
    drop(store);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Frames the headless app runs, a few milliseconds apart, for the timeline's worker to lay out its lanes.
const SETTLE_FRAMES_MAX: u32 = 60;
const SETTLE_PAUSE: std::time::Duration = std::time::Duration::from_millis(10);

/// The bottom part of the window the timeline panel takes at first, in pixels.
const TIMELINE_TOP_PX: u32 = 560;
/// Distinct colours the timeline's lanes draw at the least: series lines, state bars, texts.
const TIMELINE_COLOURS_MIN: usize = 24;

#[test]
fn the_app_renders_with_its_timeline_drawn_through_wgpu() {
    let (builder, render_state) = eventfull_headless::gpu_harness();
    let recording = Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    app.timeline = crate::timeline::TimelinePanel::new(Some(render_state));
    app.playing = false;
    app.advance(3.0);
    assert_eq!(
        app.banner_message, None,
        "the first built-in solver runs and records"
    );
    app.sync_shown();
    app.cursor_put(Tick(2_345_678_901));
    let second = |s: i64| eventfull_time::Tick(s * 1_000_000_000);
    let span = eventfull_time::TickSpan::new(second(1), second(2));
    let view = app.timeline.view_mut();
    view.select(eventfull_view::Selection::new([], span));
    view.set_skim(Some(eventfull_time::Tick(2_500_000_000)));
    let mut harness = builder
        .with_size(Vec2::new(SCREEN_W, SCREEN_H))
        .build_ui_state(|ui, app: &mut MicromouseGuiApp| app.render_ui(ui), app);
    for _ in 0..SETTLE_FRAMES_MAX {
        harness.run_steps(1);
        std::thread::sleep(SETTLE_PAUSE);
    }
    let image = harness.render().expect("a CPU rasteriser renders the app");
    if let Some(path) = std::env::var_os("MM_GUI_SHOT") {
        image.save(path).expect("the picture is written");
    }
    let mut colours = std::collections::BTreeSet::new();
    for y in TIMELINE_TOP_PX..image.height() {
        for x in 0..image.width() {
            colours.insert(image.get_pixel(x, y).0);
        }
    }
    assert!(
        colours.len() >= TIMELINE_COLOURS_MIN,
        "the timeline draws its lanes: {} colours",
        colours.len()
    );
}

/// The app with the built-in demo, paused, its runs on a temporary tape.
pub(crate) fn demo_app() -> MicromouseGuiApp {
    let mut app = MicromouseGuiApp::new_in(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")),
        &[
            "mmsim-gui".to_owned(),
            "--algo".to_owned(),
            "demo".to_owned(),
        ],
        Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
    );
    app.playing = false;
    app
}

/// The tick of the end of physics step `step` at 1 kHz.
fn tick_of(step: i64) -> Tick {
    Tick(step * 1_000_000)
}

#[test]
fn a_cursor_at_any_tick_shows_the_robot_of_that_tick() {
    let mut app = demo_app();
    app.advance(2.0);
    app.sync_shown();
    let put = Tick(1_234_567_891);
    app.playing = true;
    app.cursor_put(put);
    assert!(!app.playing, "a cursor put pauses the run");
    assert_eq!(app.playhead().at, put, "the cursor stays where it was put");
    let robot = app.shown.robot().expect("a robot on the tape").clone();
    assert_eq!(robot.step, 1234, "the step at or before the cursor");

    // the same run again, in a session of its own, to that step
    let mut again = SimulationSession::new(
        app.session.maze.clone(),
        app.session.robot.clone(),
        app.session.cad.clone(),
        app.session.settings.clone(),
        SolverLink::builtin_demo().unwrap(),
    )
    .unwrap();
    again.advance_by(1.234).unwrap();
    assert_eq!(again.physics_steps(), 1234);
    let pose = (
        again.state.x.raw(),
        again.state.y.raw(),
        again.state.yaw.get(),
    );
    assert_eq!((robot.pose.x_m, robot.pose.y_m, robot.pose.yaw_rad), pose);
    assert_eq!(robot.status, again.last_status, "the status in force then");

    let later = Tick(1_789_000_000);
    app.cursor_put(later);
    assert_eq!(app.shown.robot().map(|r| r.step), Some(1789));
    assert_eq!(
        app.shown.trail(0..=1789).len(),
        1790,
        "the trail up to the step shown"
    );
}

/// The tick `ms` milliseconds into the tape's time axis.
fn ms(ms: i64) -> Tick {
    Tick(ms * 1_000_000)
}

/// The demo app, paused, after a run of 0.5 s and a restart run for 0.3 s, its runs 250 ms apart on its tape; the
/// two runs.
fn two_runs_app() -> (MicromouseGuiApp, RunStart, RunStart) {
    two_runs_apart(std::time::Duration::from_millis(250))
}

/// [`two_runs_app`] with its runs `gap` apart.
fn two_runs_apart(gap: std::time::Duration) -> (MicromouseGuiApp, RunStart, RunStart) {
    let mut app = MicromouseGuiApp::new_in(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")),
        &[
            "mmsim-gui".to_owned(),
            "--algo".to_owned(),
            "demo".to_owned(),
        ],
        Recording::temporary(gap).expect("a temporary tape"),
    );
    app.playing = false;
    app.advance(0.5);
    app.rebuild_simulation(false);
    app.advance(0.3);
    app.sync_shown();
    assert_eq!(app.banner_message, None, "the tape takes both runs");
    let &[first, second] = app.recording.runs() else {
        panic!("two runs, not {:?}", app.recording.runs());
    };
    (app, first, second)
}

#[test]
fn a_restart_lies_after_the_run_before_it_and_the_cursor_shows_either() {
    let (mut app, first, second) = two_runs_app();
    assert_eq!(
        (first.start, second.start),
        (ms(0), ms(1_000)),
        "the restart 250 ms after the first run's end, its end beep 250 ms past its last step"
    );
    assert_eq!(app.shown.id(), Some(second.id), "live shows the newest run");
    assert_eq!(app.shown.robot().map(|r| r.step), Some(300));
    assert_eq!(
        app.playhead().end,
        ms(1_300),
        "the timeline draws both runs"
    );

    for (put, run, step) in [
        (250, first, 250),
        (600, first, 500),
        (900, first, 500),
        (1_150, second, 150),
    ] {
        app.cursor_put(ms(put));
        assert_eq!(app.shown.id(), Some(run.id), "the run at {put} ms");
        assert_eq!(app.shown.robot().map(|r| r.step), Some(step), "at {put} ms");
        assert_eq!(
            app.playhead().at,
            ms(put),
            "the cursor stays where it was put"
        );
    }
    let steps = app.shown.steps().expect("the second run's steps");
    assert!(
        (steps.clock.seconds_of(150) - 0.15).abs() < 1e-9,
        "times from the run's start"
    );

    let mut harness = tall_harness(app);
    harness.run_steps(2);
    let marks = harness.state().timeline.run_marks().to_vec();
    assert_eq!(
        marks,
        [(ms(0), "run 1".to_owned()), (ms(1_000), "run 2".to_owned())],
        "a numbered marker at each run's start"
    );
}

/// Two runs the default gap apart: the timeline folds the stretch between them into one band (TL-50), and the gear's
/// popover switches it to true time and back.
#[test]
fn the_gap_between_two_runs_folds() {
    use egui_kittest::kittest::Queryable as _;
    let (app, _, second) = two_runs_apart(mm_tape::RUN_GAP_DEFAULT);
    let mut harness = tall_harness(app);
    harness.run_steps(4);
    let folding = std::sync::Arc::clone(harness.state_mut().timeline.view_mut().folding());
    let [gap] = folding.as_slice() else {
        panic!("one fold, between the runs: {folding:?}");
    };
    assert_eq!(
        gap.end(),
        second.start,
        "the fold ends at the second run's start"
    );
    let gap_s = (gap.end().0 - gap.start().0) as f64 * 1e-9;
    assert!(
        (gap_s - 1.0).abs() < 0.01,
        "the fold spans the run gap: {gap_s} s"
    );

    harness.get_by_label(SETTINGS_LABEL).click();
    harness.run_steps(2);
    harness.get_by_label(TRUE_TIME_LABEL).click();
    harness.run_steps(2);
    let idle = harness.state_mut().timeline.view_mut().idle();
    assert_eq!(idle, IdleMode::TrueTime, "the popover's true time unfolds");
    harness.get_by_label(FOLDED_LABEL).click();
    harness.run_steps(2);
    let idle = harness.state_mut().timeline.view_mut().idle();
    assert_eq!(idle, IdleMode::Folded, "and folds again");
}

/// Points along a lane within which a drawing counts as at a sample's place.
const ALONG_SLACK_PX: f64 = 2.0;

/// The gap between two runs: from the first run's end to the second run's start. `ticks` and `along` run from the
/// first run's last sample to the second run's start, where the lanes draw them; `period` is the ticks the last
/// sample stands for.
#[derive(Debug, Clone, Copy)]
struct Gap {
    ticks: (i64, i64),
    along: (f64, f64),
    period: i64,
    /// The first run's end: its end beep's end, past its last sample.
    end: i64,
}

impl Gap {
    /// Whether `t` lies inside the gap, its ends not counted.
    fn holds_tick(self, t: i64) -> bool {
        t > self.end && t < self.ticks.1
    }

    /// Whether `along` lies inside the gap, [`ALONG_SLACK_PX`] off each end.
    fn holds_along(self, along: f64) -> bool {
        along > self.end_along() + ALONG_SLACK_PX && along < self.along.1 - ALONG_SLACK_PX
    }

    /// Where the first run ends, along the lanes.
    fn end_along(self) -> f64 {
        let per_tick = (self.along.1 - self.along.0) / (self.ticks.1 - self.ticks.0) as f64;
        self.along.0 + (self.end - self.ticks.0) as f64 * per_tick
    }

    /// Where the first run's last sample stops standing: a period past it, along the lanes.
    fn held_to(self) -> f64 {
        let per_tick = (self.along.1 - self.along.0) / (self.ticks.1 - self.ticks.0) as f64;
        self.along.0 + self.period as f64 * per_tick
    }
}

/// The gap on `timeline` from the first run's end at tick `end` to the second run's start at `ticks.1`, its first
/// run's last sample at `ticks.0` standing for `period` ticks; None while no lane draws a sample on each side.
fn gap_along(
    timeline: &eventfull_timeline::widget::Timeline,
    ticks: (i64, i64),
    end: i64,
    period: i64,
) -> Option<Gap> {
    let (mut before, mut after) = (None::<f64>, None::<f64>);
    for facts in timeline.tracks().facts() {
        let Some(Body::Series(lane)) = timeline.body(facts.id) else {
            continue;
        };
        for p in &lane.points {
            if p.tick <= ticks.0 {
                before = Some(before.map_or(p.along, |b| b.max(p.along)));
            } else if p.tick >= ticks.1 {
                after = Some(after.map_or(p.along, |a| a.min(p.along)));
            }
        }
    }
    Some(Gap {
        ticks,
        along: (before?, after?),
        period,
        end,
    })
}

/// What series lane `lane` draws inside `gap`: samples, lines across it, envelope columns, bits past the last
/// sample's period and restarts.
fn series_in_gap(lane: &eventfull_view::series::SeriesLane, gap: Gap) -> Vec<String> {
    let mut found = Vec::new();
    for t in &lane.traces {
        let points = lane.points_of(t);
        found.extend(
            points
                .iter()
                .filter(|p| gap.holds_tick(p.tick))
                .map(|p| format!("a sample at {}", p.tick)),
        );
        found.extend(
            points
                .windows(2)
                .filter(|w| matches!(w, [a, b] if a.tick <= gap.ticks.0 && b.tick >= gap.ticks.1))
                .map(|_| "a line across".to_owned()),
        );
    }
    found.extend(
        lane.columns
            .iter()
            .filter(|c| gap.holds_along(c.along))
            .map(|c| format!("a column at {}", c.along)),
    );
    found.extend(
        lane.bits
            .iter()
            .filter(|r| {
                r.along0 < gap.along.1 - ALONG_SLACK_PX && r.along1 > gap.held_to() + ALONG_SLACK_PX
            })
            .map(|r| format!("bits from {} to {}", r.along0, r.along1)),
    );
    found.extend(
        lane.cuts
            .iter()
            .filter(|c| c.along0 < gap.along.1 && c.along1 > gap.along.0)
            .map(|c| format!("a restart from {} to {}", c.along0, c.along1)),
    );
    found
}

/// The state bands state lane `lane` draws inside `gap`.
fn states_in_gap(lane: &eventfull_view::events::EventLane, gap: Gap) -> Vec<String> {
    lane.marks
        .iter()
        .filter(|m| matches!(m.glyph, eventfull_view::events::Glyph::State { .. }))
        .filter(|m| {
            m.along0 < gap.along.1 - ALONG_SLACK_PX && m.along1 > gap.end_along() + ALONG_SLACK_PX
        })
        .map(|m| format!("a state band from {:?} to {:?}", m.start, m.end))
        .collect()
}

/// Between two runs, from the first run's end beep's end to the second run's start, no series, icon or state lane
/// draws anything: no sample, envelope, icon or state band, no line across the gap from the first run's last sample
/// to the second run's first, and bits only for the last sample's period (SIM-5).
#[test]
fn no_lane_draws_in_the_gap_between_two_runs() {
    let (mut app, _, second) = two_runs_app();
    let period = std::time::Duration::from_secs_f32(app.session.settings.sensor_period_s());
    app.cursor_put(ms(1_050));
    let view = app.timeline.view_mut();
    let span = eventfull_time::TickSpan::new(ms(400), ms(1_100)).expect("a span");
    let window = eventfull_view::Window::of_ticks(view.clock(), span).expect("a window");
    view.set_window(window).expect("the window shown");
    let mut harness = tall_harness(app);
    harness.run_steps(2);
    let timeline = harness
        .state_mut()
        .timeline
        .widget_mut()
        .expect("the timeline shown");
    let period = i64::try_from(period.as_nanos()).expect("a sensor period in ticks");
    // the first run ends with its end beep, 250 ms past its last step
    let gap = gap_along(timeline, (ms(500).0, second.start.0), ms(750).0, period)
        .expect("samples drawn on both sides of the gap");
    assert!(
        gap.along.1 - gap.held_to() > 4.0 * ALONG_SLACK_PX,
        "the gap drawn wide enough to see into: {gap:?}"
    );
    let (mut series, mut states, mut drawn) = (0, 0, Vec::new());
    for facts in timeline.tracks().facts() {
        let found = match timeline.body(facts.id) {
            Some(Body::Series(lane)) => {
                series += 1;
                series_in_gap(lane, gap)
            }
            Some(Body::Icons(lane)) => lane
                .icons
                .iter()
                .filter(|i| gap.holds_tick(i.tick.0))
                .map(|i| format!("an icon at {:?}", i.tick))
                .collect(),
            Some(Body::Events(lane)) => {
                let bands = lane
                    .marks
                    .iter()
                    .any(|m| matches!(m.glyph, eventfull_view::events::Glyph::State { .. }));
                states += usize::from(bands);
                states_in_gap(lane, gap)
            }
            _ => continue,
        };
        if !found.is_empty() {
            drawn.push(format!("{}: {found:?}", facts.label));
        }
    }
    assert!(series > 0, "series lanes laid out");
    assert!(states > 0, "state lanes laid out");
    assert!(drawn.is_empty(), "drawn in {gap:?}:\n{}", drawn.join("\n"));
}

#[test]
fn a_step_past_a_runs_end_goes_to_the_next_runs_start() {
    let (mut app, _, second) = two_runs_app();
    app.cursor_put(ms(450));
    app.step_once();
    assert_eq!(
        app.shown.robot().map(|r| r.step),
        Some(451),
        "a step inside the first run"
    );
    app.cursor_put(ms(800));
    app.step_once();
    assert_eq!(
        app.place,
        Place::At(ms(1_000)),
        "the step after the first run's end"
    );
    assert_eq!(app.shown.id(), Some(second.id));
    assert_eq!(app.shown.robot().map(|r| r.step), Some(0));
    assert_eq!(
        app.session.physics_steps(),
        300,
        "the run takes no step for it"
    );
}

/// The tape's live edge: the tick up to which the recorder has written every track of the run shown.
fn covered(app: &MicromouseGuiApp) -> Option<Tick> {
    let store = app.recording.store()?;
    let clock = mm_tape::sim_clock().expect("a constant clock").key();
    store.covered(app.recording.newest()?, clock)
}

/// The run plays live, at the tape's live edge.
fn plays_live(app: &MicromouseGuiApp) -> bool {
    app.playing && app.place == Place::Live
}

/// The tick of the step the maze view shows.
fn shown_tick(app: &MicromouseGuiApp) -> Option<Tick> {
    let step = app.shown.robot()?.step;
    Some(tick_of(i64::try_from(step).expect("a short run")))
}

#[test]
fn the_live_cursor_is_the_covered_edge_the_maze_view_shows() {
    let mut app = demo_app();
    app.playing = true;
    for (seconds, newest) in [(0.5, 500), (0.25, 750), (0.013, 763)] {
        app.advance(seconds);
        app.sync_shown();
        let head = app.playhead();
        assert!(plays_live(&app), "the run plays live");
        assert_eq!(app.session.physics_steps(), newest);
        let newest_step = i64::try_from(newest).expect("a short run");
        assert_eq!(
            head.end,
            tick_of(newest_step),
            "the run drawn to its newest tick"
        );
        assert_eq!(
            Some(head.at),
            covered(&app),
            "the cursor at the covered edge"
        );
        assert_eq!(
            shown_tick(&app),
            Some(head.at),
            "the maze view at the cursor"
        );
    }
}

/// Frames a live run plays in the headless app, a display frame apart.
const LIVE_FRAMES: u32 = 40;
/// A window tall enough for a timeline of every lane, and that timeline's height.
pub(super) const TALL_H: f32 = 4000.0;
pub(super) const TIMELINE_TALL_H: f32 = 3600.0;

/// `app` in a headless window with a timeline tall enough for every lane, as if the person dragged its edge up.
pub(super) fn tall_harness(
    app: MicromouseGuiApp,
) -> egui_kittest::Harness<'static, MicromouseGuiApp> {
    let mut harness = egui_kittest::Harness::builder()
        .with_size(Vec2::new(SCREEN_W, TALL_H))
        .with_step_dt(1.0 / 60.0)
        .build_ui_state(|ui, app: &mut MicromouseGuiApp| app.render_ui(ui), app);
    let options = crate::views::options().default_layout(|| {
        use crate::views::{MAZE_VIEW, TIMELINE};
        use ve_app::Layout;
        Layout::Vertical(vec![
            (TALL_H - TIMELINE_TALL_H, Layout::View(MAZE_VIEW)),
            (TIMELINE_TALL_H, Layout::View(TIMELINE)),
        ])
    });
    let ctx = harness.ctx.clone();
    harness.state_mut().open_shell_with(&ctx, None, options);
    harness
}

#[test]
fn while_live_every_lane_holds_a_value_at_the_cursor() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    let mut read = std::collections::BTreeSet::new();
    let mut settled = 0;
    for _ in 0..LIVE_FRAMES {
        harness.step();
        let app = harness.state_mut();
        let head = app.playhead();
        assert!(plays_live(app), "the run plays live");
        let edge = covered(app).expect("the run is written up to an edge");
        assert!(head.at <= edge, "the live cursor never passes the edge");
        assert_eq!(head.at, edge, "the live cursor at the edge");
        assert_eq!(
            shown_tick(app),
            Some(head.at),
            "the maze view at the cursor"
        );
        let Some(timeline) = app.timeline.widget_mut() else {
            continue;
        };
        settled += 1;
        for facts in timeline.tracks().facts() {
            let Some(Body::Series(lane)) = timeline.body(facts.id) else {
                continue;
            };
            let cursor = lane.cursor.as_ref().expect("the cursor in view");
            assert_eq!(cursor.tick, head.at, "{}: the frame's cursor", facts.label);
            let texts: Vec<&str> = lane.list(cursor.texts).collect();
            assert!(
                cursor.at != CursorSample::NoData && texts.iter().all(|t| !t.contains("no data")),
                "{} at {:?}: {:?} {texts:?}",
                facts.label,
                head.at,
                cursor.at
            );
            read.insert(facts.label.clone());
        }
    }
    assert!(settled >= LIVE_FRAMES / 2, "{settled} frames laid out");
    let series: std::collections::BTreeSet<String> = mm_tape::series_tracks()
        .into_iter()
        .map(|s| s.label)
        .chain(kept_labels())
        .collect();
    assert_eq!(
        read, series,
        "every series lane read at the cursor, the kept sound's too"
    );
}

/// The labels of the tracks of a run's kept sound.
fn kept_labels() -> std::collections::BTreeSet<String> {
    let paths = std::iter::once(mm_sound::KEPT_MIX).chain(mm_sound::KEPT_PARTS);
    paths.map(|p| p.join(".")).collect()
}

/// One frame of `harness`, then every series lane against the store: the newest sample drawn is the store's newest
/// (GUI-3). Gives the lanes checked.
fn frame_draws_the_newest(
    harness: &mut egui_kittest::Harness<'static, MicromouseGuiApp>,
    what: &str,
) -> std::collections::BTreeSet<String> {
    harness.step();
    let mut checked = std::collections::BTreeSet::new();
    let ids: Vec<_> = match harness.state_mut().timeline.widget_mut() {
        Some(timeline) => timeline
            .tracks()
            .facts()
            .map(|f| (f.id, f.label.clone()))
            .collect(),
        None => return checked,
    };
    for (id, label) in ids {
        // the index of the newest sample the store holds of the track
        let app = harness.state();
        let merge = app
            .recording
            .store()
            .and_then(|s| s.timeline().ok()?.track(id).ok()?.series_merge().ok());
        let Some(newest) = merge.and_then(|m| m.stretches.last()?.samples().end.checked_sub(1))
        else {
            continue;
        };
        let timeline = harness.state_mut().timeline.widget_mut().expect("shown");
        let Some(Body::Series(lane)) = timeline.body(id) else {
            continue;
        };
        // drawn as its own point, or within a column of several samples
        let points = lane.points.iter().map(|p| p.index);
        let drawn = points.chain(lane.columns.iter().map(|c| c.last)).max();
        // a digital lane draws runs of bits, which name no sample: the live cursor reads its newest
        let drawn = match lane.cursor.as_ref().map(|c| c.at) {
            Some(CursorSample::Exact(i) | CursorSample::Past(i)) if lane.digital => Some(i),
            _ => drawn,
        };
        assert_eq!(
            drawn,
            Some(newest),
            "{what}, {label}: the newest sample drawn is the store's"
        );
        checked.insert(label);
    }
    checked
}

/// Every frame of a live run draws each series lane up to the store's newest sample: playing, stepping one physics
/// step and one sensor tick at a time, and paused (GUI-3).
#[test]
fn every_live_frame_draws_each_lane_s_newest_sample() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    // the lanes of the run come with its first frames
    harness.run_steps(4);
    let mut checked = std::collections::BTreeSet::new();
    for _ in 0..LIVE_FRAMES {
        checked.append(&mut frame_draws_the_newest(&mut harness, "playing"));
    }
    harness.state_mut().playing = false;
    for _ in 0..8 {
        harness.state_mut().step_once();
        checked.append(&mut frame_draws_the_newest(&mut harness, "a physics step"));
    }
    for _ in 0..4 {
        harness.state_mut().step_tick();
        checked.append(&mut frame_draws_the_newest(&mut harness, "a sensor tick"));
        checked.append(&mut frame_draws_the_newest(&mut harness, "paused"));
    }
    let series: std::collections::BTreeSet<String> = mm_tape::series_tracks()
        .into_iter()
        .map(|s| s.label)
        .collect();
    let series: std::collections::BTreeSet<_> = series.into_iter().chain(kept_labels()).collect();
    assert_eq!(checked, series, "every series lane checked");
}

#[test]
fn a_live_layout_draws_nothing_past_its_cursor() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    let mut checked = 0;
    for _ in 0..LIVE_FRAMES {
        harness.run_steps(2);
        let Some(timeline) = harness.state_mut().timeline.widget_mut() else {
            continue;
        };
        for facts in timeline.tracks().facts() {
            let Some(Body::Series(lane)) = timeline.body(facts.id) else {
                continue;
            };
            let Some(cursor) = lane.cursor.as_ref() else {
                continue;
            };
            assert!(
                !matches!(cursor.at, CursorSample::Between(..)),
                "{}: a sample past the live cursor at {:?}",
                facts.label,
                cursor.tick
            );
            if facts.label.starts_with("physics.") {
                assert!(
                    matches!(cursor.at, CursorSample::Exact(_)),
                    "{}: the step's own sample at the live edge, not {:?}",
                    facts.label,
                    cursor.at
                );
            }
            checked += 1;
        }
    }
    assert!(checked > 0, "lanes laid out");
}

/// While live, no series lane draws past the live line on any frame, and none gives an age while its next sample is
/// not yet due (GUI-3).
#[test]
fn while_live_no_series_lane_draws_past_the_live_line() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    let mut checked = 0;
    for _ in 0..LIVE_FRAMES {
        harness.run_steps(2);
        let Some(timeline) = harness.state_mut().timeline.widget_mut() else {
            continue;
        };
        for facts in timeline.tracks().facts() {
            let Some(Body::Series(lane)) = timeline.body(facts.id) else {
                continue;
            };
            let Some(cursor) = lane.cursor.as_ref() else {
                continue;
            };
            if lane.digital {
                continue;
            }
            let label = &facts.label;
            assert!(
                lane.points.iter().all(|p| p.along <= cursor.along),
                "{label}: drawn past the live line"
            );
            let age = cursor
                .held
                .and_then(|h| h.age)
                .map(|a| lane.text(a).to_owned());
            assert_eq!(age, None, "{label}: an age within the track's period");
            checked += 1;
        }
    }
    assert!(checked > 0, "lanes laid out");
}

/// The sample index each `sensors.*` lane of `app`'s timeline shows at the cursor, by label, once its lanes are laid
/// out with the cursor at `at`; none before they are.
fn sensor_samples_at(
    harness: &mut egui_kittest::Harness<'static, MicromouseGuiApp>,
    at: Tick,
) -> Option<Vec<(String, CursorSample)>> {
    let timeline = harness.state_mut().timeline.widget_mut()?;
    let mut samples = Vec::new();
    for facts in timeline.tracks().facts() {
        let Some(Body::Series(lane)) = timeline.body(facts.id) else {
            continue;
        };
        let cursor = lane.cursor.as_ref()?;
        if cursor.tick != at {
            return None;
        }
        if facts.label.starts_with("sensors.") {
            samples.push((facts.label.clone(), cursor.at));
        }
    }
    Some(samples)
}

#[test]
fn after_l_to_a_sensor_tick_the_sensor_lanes_show_its_sample() {
    let mut app = demo_app();
    app.advance(0.5);
    app.sync_shown();
    let mut harness = tall_harness(app);
    // the first frames bind the fonts before the app draws or takes keys
    harness.run_steps(2);
    harness.key_press(egui::Key::L);
    harness.step();
    let app = harness.state_mut();
    assert_eq!(
        app.session.physics_steps(),
        520,
        "L takes the run to a tick"
    );
    let at = app.playhead().at;
    assert_eq!(at, tick_of(520), "the cursor on the tick");
    let samples = (0..LIVE_FRAMES)
        .find_map(|_| {
            harness.step();
            sensor_samples_at(&mut harness, at)
        })
        .expect("the lanes laid out at the cursor");
    assert!(!samples.is_empty(), "the sensor lanes are drawn");
    for (label, sample) in samples {
        // the 27th sample, 520 ms from the first
        assert_eq!(
            sample,
            CursorSample::Exact(26),
            "{label}: the tick's own sample"
        );
    }
}

/// Where the timeline's cursor stands in its window: 0 at the start edge, 1 at the end.
pub(super) fn cursor_place(app: &mut MicromouseGuiApp) -> f64 {
    let at = app.playhead().at;
    let view = app.timeline.view_mut();
    let w = view.window();
    let s = w
        .seconds_of(view.clock(), at)
        .expect("the cursor on the clock");
    (s - w.start_s()) / w.span_s()
}

#[test]
fn stepping_keeps_the_cursor_in_view_as_live_follow_does() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    harness.run_steps(30);
    harness.state_mut().playing = false;
    harness.step();
    let follow = cursor_place(harness.state_mut());
    assert!(
        (follow - 0.9).abs() < 1e-3,
        "live: at the follow place, {follow}"
    );
    let (none, shift) = (egui::Modifiers::NONE, egui::Modifiers::SHIFT);
    // past the newest step the run takes the steps, along the tape it moves back
    for (key, modifiers) in [(egui::Key::L, none); 10].into_iter().chain([
        (egui::Key::L, shift),
        (egui::Key::J, none),
        (egui::Key::J, shift),
    ]) {
        harness.key_press_modifiers(modifiers, key);
        harness.step();
        let place = cursor_place(harness.state_mut());
        assert!(
            (place - follow).abs() < 1e-9,
            "{key:?} with {modifiers:?}: the cursor stays at {follow}, not {place}"
        );
    }

    // the person pans the window back 1.2 s: the cursor is past its end
    let vp = eventfull_view::Viewport::new(1000.0).expect("a viewport");
    let app = harness.state_mut();
    app.timeline.view_mut().pan_px(-120.0, vp).unwrap();
    let panned = app.timeline.view_mut().window();
    let mut entered = false;
    for _ in 0..20 {
        harness.key_press(egui::Key::J);
        harness.step();
        let app = harness.state_mut();
        let place = cursor_place(app);
        if app.timeline.view_mut().window() == panned {
            assert!(
                place > 1.0,
                "a panned view stays while the cursor is out of it: {place}"
            );
        } else {
            assert!(
                (place - follow).abs() < 1e-9,
                "stepped into the view: followed, {place}"
            );
            entered = true;
            break;
        }
    }
    assert!(entered, "the cursor stepped back into the view");
}

#[test]
fn a_step_moves_one_physics_step_along_the_tape_then_the_run_takes_one() {
    let mut app = demo_app();
    app.advance(0.5);
    app.sync_shown();
    app.cursor_put(Tick(250_400_000));
    assert_eq!(app.shown.robot().map(|r| r.step), Some(250));
    app.step_once();
    assert_eq!(app.shown.robot().map(|r| r.step), Some(251));
    assert_eq!(
        app.playhead().at,
        tick_of(251),
        "the cursor on the step's tick"
    );

    let steps = app.shown.steps().expect("the run on the tape");
    app.show_place(steps.scrubbed(499));
    assert_eq!(app.place, Place::At(tick_of(499)), "a scrub to step 499");
    app.step_once();
    assert_eq!(app.shown.robot().map(|r| r.step), Some(500), "the newest");
    app.step_once();
    assert_eq!(app.place, Place::Live, "past the tape: the run steps");
    assert_eq!(app.session.physics_steps(), 501, "one physics step");
    assert_eq!(app.shown.robot().map(|r| r.step), Some(501));
    assert_eq!(app.playhead().at, tick_of(501));
}

#[test]
fn a_step_moves_to_the_next_sensor_tick_along_the_tape_then_the_run_takes_it() {
    let mut app = demo_app();
    app.advance(0.5);
    app.sync_shown();
    app.cursor_put(Tick(250_400_000));
    app.step_tick();
    assert_eq!(
        app.shown.robot().map(|r| r.step),
        Some(260),
        "the next 20 ms tick"
    );
    app.step_tick();
    assert_eq!(app.playhead().at, tick_of(280), "the cursor on the tick");

    let steps = app.shown.steps().expect("the run on the tape");
    app.show_place(steps.scrubbed(499));
    app.step_tick();
    assert_eq!(app.shown.robot().map(|r| r.step), Some(500), "the newest");
    app.step_tick();
    assert_eq!(app.place, Place::Live, "past the tape: the run steps");
    assert_eq!(app.session.physics_steps(), 520, "to the next sensor tick");
    assert_eq!(app.shown.robot().map(|r| r.step), Some(520));
}

/// One frame of `app` in `ctx`, with `key` pressed with `modifiers` when given; a run of `extra` after the app.
fn frame_with_key(
    ctx: &egui::Context,
    app: &mut MicromouseGuiApp,
    key: Option<(egui::Key, egui::Modifiers)>,
    mut extra: impl FnMut(&mut egui::Ui),
) {
    // the held modifiers first, as a window reports them, then the key down and up again
    let events: Vec<egui::Event> = key
        .map(|(key, modifiers)| {
            let event = |pressed| egui::Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers,
            };
            [
                egui::Event::ModifiersChanged(modifiers),
                event(true),
                event(false),
            ]
        })
        .into_iter()
        .flatten()
        .collect();
    let raw = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(
            Pos2::ZERO,
            Vec2::new(SCREEN_W, SCREEN_H),
        )),
        events,
        ..Default::default()
    };
    let mut out = ctx.run_ui(raw, |ui| {
        app.render_ui(ui);
        extra(ui);
    });
    out.textures_delta.clear();
}

#[test]
fn l_and_j_step_a_sensor_tick_shift_a_physics_step_and_k_plays() {
    let mut app = demo_app();
    app.advance(0.5);
    app.sync_shown();
    let ctx = egui::Context::default();
    // the first frames bind the fonts before the app draws or takes keys
    for _ in 0..2 {
        frame_with_key(&ctx, &mut app, None, |_| {});
    }
    app.cursor_put(Tick(250_400_000));
    let step = |app: &MicromouseGuiApp| app.shown.robot().map(|r| r.step);
    let (none, shift) = (egui::Modifiers::NONE, egui::Modifiers::SHIFT);
    for (key, modifiers, want) in [
        (egui::Key::L, none, 260),
        (egui::Key::L, shift, 261),
        (egui::Key::J, none, 260),
        (egui::Key::J, none, 240),
        (egui::Key::J, shift, 239),
    ] {
        frame_with_key(&ctx, &mut app, Some((key, modifiers)), |_| {});
        assert_eq!(step(&app), Some(want), "{key:?} with {modifiers:?}");
    }
    frame_with_key(&ctx, &mut app, Some((egui::Key::K, none)), |_| {});
    assert!(app.playing, "K plays");
    frame_with_key(&ctx, &mut app, Some((egui::Key::K, none)), |_| {});
    assert!(!app.playing, "and pauses");
}

#[test]
fn a_key_typed_into_a_text_field_does_not_step() {
    let mut app = demo_app();
    app.advance(0.5);
    app.sync_shown();
    let ctx = egui::Context::default();
    let mut text = String::new();
    for _ in 0..3 {
        frame_with_key(&ctx, &mut app, None, |ui| {
            ui.text_edit_singleline(&mut text).request_focus();
        });
    }
    app.cursor_put(Tick(250_400_000));
    let none = egui::Modifiers::NONE;
    frame_with_key(&ctx, &mut app, Some((egui::Key::L, none)), |ui| {
        ui.text_edit_singleline(&mut text);
    });
    assert_eq!(
        app.shown.robot().map(|r| r.step),
        Some(250),
        "L went to the field"
    );
    frame_with_key(&ctx, &mut app, Some((egui::Key::K, none)), |ui| {
        ui.text_edit_singleline(&mut text);
    });
    assert!(!app.playing, "and so did K");
}

/// Whether `out` asks the window for a screenshot.
fn asks_for_screenshot(out: &egui::FullOutput) -> bool {
    out.viewport_output.values().any(|v| {
        v.commands
            .iter()
            .any(|c| matches!(c, egui::ViewportCommand::Screenshot(_)))
    })
}

#[test]
fn a_screenshot_due_after_the_run_ended_is_taken_at_its_end() {
    let shot = std::env::temp_dir().join(format!("mm_gui_shot_{}.png", std::process::id()));
    let args = [
        "mmsim-gui".to_owned(),
        "--screenshot-after-sec".to_owned(),
        "1000".to_owned(),
        shot.display().to_string(),
    ];
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let mut app = MicromouseGuiApp::new_in(
        manifest,
        &args,
        Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
    );
    while !app.session.is_finished() {
        app.advance(5.0);
    }
    assert!(
        app.session.sim_time_s < 1000.0,
        "the run ends before the time asked for"
    );
    let ctx = egui::Context::default();
    let asked = (0..4).any(|_| {
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(SCREEN_W, SCREEN_H),
            )),
            ..Default::default()
        };
        let mut out = ctx.run_ui(raw, |ui| app.render_ui(ui));
        out.textures_delta.clear();
        asks_for_screenshot(&out)
    });
    assert!(
        asked,
        "the capture is asked for at the run's end, not waited for"
    );
}

#[test]
fn random_and_next_make_mazes_by_id_and_a_typed_id_opens_its_maze() {
    use egui::accesskit::Role;
    use egui_kittest::kittest::Queryable as _;
    use mm_core::maze_id::MazeId;
    let mut harness = egui_kittest::Harness::builder()
        .with_size(Vec2::new(SCREEN_W, SCREEN_H))
        .build_ui_state(
            |ui, app: &mut MicromouseGuiApp| app.render_ui(ui),
            demo_app(),
        );
    harness.run_steps(2);
    let shown = |h: &egui_kittest::Harness<'_, MicromouseGuiApp>| {
        h.state().maze.id.map(|id| id.to_string())
    };
    for want in ["g1-16x16-1", "g1-16x16-2"] {
        harness.get_by_label("Next").click();
        harness.step();
        assert_eq!(shown(&harness).as_deref(), Some(want), "Next in order");
        assert_eq!(
            harness
                .state()
                .session
                .maze
                .id
                .map(|i| i.to_string())
                .as_deref(),
            Some(want)
        );
    }
    harness.get_by_label("Random").click();
    harness.step();
    let random = harness.state().maze.id.expect("a random maze has an id");
    assert_eq!((random.width(), random.height()), (16, 16));
    assert!((1..=999_999).contains(&random.seed()), "{random}");
    harness.get_by_label("Next").click();
    harness.step();
    assert_eq!(
        shown(&harness).as_deref(),
        Some("g1-16x16-3"),
        "Next goes on"
    );

    harness.get_by_label("Copy").click();
    harness.step();
    let copied = egui::OutputCommand::CopyText("g1-16x16-3".to_owned());
    assert!(
        harness.output().platform_output.commands.contains(&copied),
        "{:?}",
        harness.output().platform_output.commands
    );

    assert_eq!(
        harness.state().maze_ids.typed,
        "g1-16x16-3",
        "the field shows the id"
    );
    harness.get_by_role(Role::TextInput).focus();
    harness.step();
    // a person selects the field's text and types over it
    harness.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    harness.step();
    harness.get_by_role(Role::TextInput).type_text("g1-8x8-9");
    harness.step();
    harness.key_press(egui::Key::Enter);
    harness.step();
    let typed: MazeId = "g1-8x8-9".parse().unwrap();
    assert_eq!(harness.state().maze, typed.maze(), "the id's maze");
    assert_eq!(harness.state().session.maze, typed.maze(), "a run in it");

    harness.get_by_role(Role::TextInput).focus();
    harness.step();
    harness.get_by_role(Role::TextInput).type_text("x");
    harness.step();
    harness.key_press(egui::Key::Enter);
    harness.step();
    assert!(
        harness.state().maze_ids.refused.is_some(),
        "g1-8x8-9x is no id"
    );
    harness.get_by_label_contains("the seed is not a number");
    assert_eq!(harness.state().maze, typed.maze(), "the maze stays");
}

/// The lanes the app registers icon renderers for, by label, with the renderer's name.
const ICON_LANES: [(&str, &str); 3] = [
    ("physics.heading", "angle"),
    ("physics.position", "pose"),
    ("drive.mode", "state"),
];

#[test]
fn the_heading_pose_and_drive_mode_lanes_draw_as_icons() {
    use eventfull_view::icons::LaneForm;
    let mut app = demo_app();
    app.advance(2.0);
    app.sync_shown();
    let [x0, x1, y0, y1] = crate::timeline::maze_bounds(&app.maze);
    assert!(
        x0 == 0.0 && y0 == 0.0 && x1 > 1.0 && y1 > 1.0,
        "the maze's outline from its corner"
    );
    let mut harness = tall_harness(app);
    let ids = (0..LIVE_FRAMES)
        .find_map(|_| {
            harness.step();
            let timeline = harness.state_mut().timeline.widget_mut()?;
            let tracks = timeline.tracks();
            let id = |label: &str| tracks.facts().find(|f| f.label == label).map(|f| f.id);
            ICON_LANES
                .iter()
                .map(|(label, _)| id(label))
                .collect::<Option<Vec<_>>>()
        })
        .expect("the tracks are listed");
    for id in &ids {
        harness.state_mut().timeline.layout_mut().lane_mut(*id).form = LaneForm::Icons;
    }
    let drawn = (0..LIVE_FRAMES).any(|_| {
        harness.step();
        let Some(timeline) = harness.state_mut().timeline.widget_mut() else {
            return false;
        };
        let lanes: Vec<_> = ids
            .iter()
            .filter_map(|id| match timeline.body(*id) {
                Some(Body::Icons(lane)) => Some(lane),
                _ => None,
            })
            .collect();
        if lanes.len() < ICON_LANES.len() {
            return false;
        }
        for (lane, (label, name)) in lanes.into_iter().zip(ICON_LANES) {
            assert_icons_drawn(lane, label, name);
        }
        true
    });
    assert!(drawn, "the three lanes laid out as icons");
}

/// The heading, pose and drive mode lanes start drawn as icons and data, each icon row by the app's renderer over
/// the lane's data (GUI-19); a lane the person sets back to its kind stays so.
#[test]
fn the_heading_pose_and_drive_mode_lanes_start_paired() {
    use eventfull_view::icons::LaneForm;
    let mut app = demo_app();
    app.advance(2.0);
    app.sync_shown();
    let mut harness = tall_harness(app);
    let paired = |harness: &mut egui_kittest::Harness<'_, MicromouseGuiApp>| -> Option<Vec<_>> {
        let timeline = harness.state_mut().timeline.widget_mut()?;
        let tracks = std::sync::Arc::clone(timeline.tracks());
        let ids = ICON_LANES
            .iter()
            .map(|(label, _)| tracks.facts().find(|f| f.label == *label).map(|f| f.id))
            .collect::<Option<Vec<_>>>()?;
        let rows: Vec<_> = ids.iter().filter_map(|id| timeline.icon_row(*id)).collect();
        if rows.len() < ICON_LANES.len() || ids.iter().any(|id| timeline.body(*id).is_none()) {
            return None;
        }
        for (lane, (label, name)) in rows.into_iter().zip(ICON_LANES) {
            assert_icons_drawn(lane, label, name);
        }
        let data = |id| !matches!(timeline.body(id), Some(Body::Icons(_)));
        assert!(
            ids.iter().all(|id| data(*id)),
            "each lane's data under its icons"
        );
        Some(ids)
    };
    let ids = (0..LIVE_FRAMES)
        .find_map(|_| {
            harness.step();
            paired(&mut harness)
        })
        .expect("the three lanes laid out as icons and data");
    for id in &ids {
        let form = harness
            .state_mut()
            .timeline
            .layout_mut()
            .lane(*id)
            .map(|d| d.form);
        assert_eq!(form, Some(LaneForm::IconsAndData));
    }
    let heading = *ids.first().expect("the heading lane");
    harness
        .state_mut()
        .timeline
        .layout_mut()
        .lane_mut(heading)
        .form = LaneForm::Auto;
    harness.run_steps(LIVE_FRAMES as usize);
    let timeline = harness
        .state_mut()
        .timeline
        .widget_mut()
        .expect("the widget");
    assert!(
        timeline.icon_row(heading).is_none(),
        "the heading set back to its kind"
    );
    assert!(matches!(timeline.body(heading), Some(Body::Series(_))));
    let form = harness
        .state_mut()
        .timeline
        .layout_mut()
        .lane(heading)
        .map(|d| d.form);
    assert_eq!(form, Some(LaneForm::Auto), "the person's choice kept");
}

/// Asserts that `lane`, labelled `label`, is drawn by the app's renderer `name` and that each icon of a value paints
/// what that renderer shows: a needle, the robot inside the maze with its heading bound, the mode's name.
fn assert_icons_drawn(lane: &eventfull_view::icons::IconLane, label: &str, name: &str) {
    use eventfull_view::icons::{IconRecorder, IconRect, IconShape, IconStyle, Rgba};
    let style = IconStyle {
        colour: Rgba([200, 120, 40, 255]),
        value: Rgba([200, 120, 40, 255]),
        ink: Rgba([20, 20, 20, 255]),
        faint: Rgba([150, 150, 150, 255]),
        background: Rgba([255, 255, 255, 255]),
        line_px: 1.5,
        hairline_px: 1.0,
        at_cursor: false,
    };
    let renderer = lane.renderer.as_ref().expect("a renderer");
    assert_eq!(renderer.name(), name, "{label} by the app's renderer");
    if name == "pose" {
        let inputs: Vec<_> = lane.track.inputs.iter().map(|t| t.label.as_str()).collect();
        assert_eq!(inputs, ["physics.heading"], "the pose's heading bound");
    }
    let values: Vec<_> = lane.icons.iter().filter_map(|i| lane.value(i)).collect();
    assert!(!values.is_empty(), "{label} shows values");
    for value in values {
        let mut rec = IconRecorder::default();
        let rect = IconRect::square([20.0, 20.0], 32.0);
        renderer.paint(&lane.track, &value, (rect, &style), &mut rec);
        let shows = rec.shapes.iter().any(|s| match name {
            "angle" => matches!(s, IconShape::Polygon(..)),
            // a filled dot: the robot inside the maze's outline
            "pose" => matches!(s, IconShape::Circle(_, _, Some(_), _)),
            _ => matches!(s, IconShape::Text(..)),
        });
        assert!(shows, "{label} as {name}: {:?}", rec.shapes);
        if name == "pose" {
            assert!(
                value.inputs.get(0).is_some(),
                "the heading at the icon's tick"
            );
        }
    }
}

/// The demo app, paused, its sound played on a fake device of 48 kHz stereo that takes samples only when told, on a
/// manual wall clock; the device and the clock.
pub(crate) fn sounding_app() -> (
    MicromouseGuiApp,
    Arc<eventfull_player::FakeAudioOut>,
    eventfull_view::ManualPlayClock,
) {
    let mut app = demo_app();
    let shape = eventfull_sound::SoundShape {
        rate: std::num::NonZeroU32::new(SOUND_HZ).expect("above 0"),
        channels: std::num::NonZeroU16::new(2).expect("above 0"),
    };
    let fake = Arc::new(eventfull_player::FakeAudioOut::new(
        shape,
        0,
        std::time::Duration::from_secs(10),
    ));
    let clock = eventfull_view::ManualPlayClock::new();
    let device: Arc<dyn eventfull_player::AudioOut> = fake.clone();
    app.sound = Sound::new(Ok(device), Arc::new(clock.clone()));
    (app, fake, clock)
}

/// The fake device's rate.
const SOUND_HZ: u32 = 48_000;
/// The samples of a frame at 60 frames a second, the frame time of a headless frame.
const FRAME_SAMPLES: usize = 800;

/// One frame of the app, then the fake device plays the frame's sound and the wall clock moves a frame on: the
/// samples of sound it took.
fn sound_frame(
    ctx: &egui::Context,
    app: &mut MicromouseGuiApp,
    fake: &eventfull_player::FakeAudioOut,
    clock: &eventfull_view::ManualPlayClock,
) -> usize {
    render_primitives(ctx, app);
    let taken = fake.play(FRAME_SAMPLES);
    clock.step(1.0 / 60.0);
    taken
}

/// The left channel of stereo values.
fn left(stereo: &[f32]) -> Vec<f32> {
    stereo.iter().step_by(2).copied().collect()
}

#[test]
fn live_sound_plays_the_run_and_never_ahead_of_its_live_edge() {
    let (mut app, fake, clock) = sounding_app();
    let ctx = egui::Context::default();
    render_primitives(&ctx, &mut app);
    app.playing = true;
    let mut taken = 0;
    for frame in 0..90 {
        taken += sound_frame(&ctx, &mut app, &fake, &clock);
        let edge = covered(&app).expect("the run is written up to an edge");
        let at = app.sound.position().expect("a player");
        assert!(
            at <= edge,
            "the sound at {at:?} is past the live edge {edge:?}"
        );
        if frame > 10 {
            assert!(
                app.sound.is_playing(),
                "the sound plays once the run is the live lag old"
            );
        }
    }
    assert!(plays_live(&app), "the run played live");
    assert!(
        taken > 60 * FRAME_SAMPLES,
        "the run's sound came out: {taken}"
    );
    assert!(
        fake.played().iter().any(|&x| x != 0.0),
        "the robot is heard"
    );
}

#[test]
fn the_live_lag_settings_stay_within_2_s_and_the_restart_lag_at_or_above_the_lag() {
    let (mut app, _, _) = sounding_app();
    let lags = |app: &MicromouseGuiApp| {
        let s = app.sound.settings();
        (s.live_lag_ms, s.live_lag_ms_max)
    };
    assert_eq!(lags(&app), (25, 100), "the defaults");
    app.sound.set_live_lag(300, 500);
    assert_eq!(lags(&app), (300, 500));
    app.sound.set_live_lag(600, 100);
    assert_eq!(
        lags(&app),
        (600, 600),
        "the restart lag is never below the lag"
    );
    app.sound.set_live_lag(5_000, 9_000);
    assert_eq!(lags(&app), (2_000, 2_000), "at most 2 s");
}

#[test]
fn live_sound_waits_at_the_run_start_until_it_can_keep_the_live_lag_behind_the_edge() {
    let (mut app, fake, clock) = sounding_app();
    let ctx = egui::Context::default();
    render_primitives(&ctx, &mut app);
    let start = app.recording.runs().last().expect("a run").start;
    app.sound.set_live_lag(300, 500);
    app.playing = true;
    let mut heard_from = None;
    for frame in 0..90 {
        let taken = sound_frame(&ctx, &mut app, &fake, &clock);
        let edge = covered(&app).expect("the run is written up to an edge");
        let at = app.sound.position().expect("a player");
        if edge.0 - start.0 < 300_000_000 {
            assert_eq!(
                taken, 0,
                "frame {frame}: quiet while the run is younger than the lag"
            );
            assert_eq!(
                at, start,
                "frame {frame}: the sound waits at the run's start"
            );
            continue;
        }
        heard_from.get_or_insert(frame);
        let lag_ms = (edge.0 - at.0) / 1_000_000;
        assert!(
            (280..=500).contains(&lag_ms),
            "frame {frame}: the sound {lag_ms} ms behind the edge, the lag set 300 ms"
        );
    }
    assert!(
        heard_from.is_some_and(|f| f < 30),
        "the sound plays once the run is 300 ms old"
    );
}

#[test]
fn a_replay_plays_the_tape_on_the_sound_clock_and_a_pause_is_silent() {
    let (mut app, fake, clock) = sounding_app();
    let ctx = egui::Context::default();
    app.advance(2.0);
    render_primitives(&ctx, &mut app);
    app.cursor_put(ms(500));
    app.playing = true;
    render_primitives(&ctx, &mut app);
    let from = app.sound.position().expect("a player");
    assert_eq!(
        from,
        app.playhead().at,
        "the sound starts at the place shown"
    );
    for _ in 0..30 {
        fake.play(FRAME_SAMPLES);
        clock.step(1.0 / 60.0);
        render_primitives(&ctx, &mut app);
        assert_eq!(
            Some(app.playhead().at),
            app.sound.position(),
            "the place shown follows the sound"
        );
    }
    let heard = 30 * FRAME_SAMPLES;
    assert_eq!(
        app.playhead().at,
        Tick(from.0 + i64::try_from(heard).expect("short") * 1_000_000_000 / 48_000),
        "the place moved by the sound heard"
    );

    // the tape's own sound from where the replay began, at the app's volume
    let store = app.recording.store().expect("a tape").clone();
    let runs = app
        .recording
        .runs()
        .iter()
        .map(|r| mm_sound::RunOnTape {
            id: r.id,
            start: r.start,
        })
        .collect::<Vec<_>>();
    let mut tape = mm_sound::TapeSound::new(
        store,
        Arc::new(move || runs.clone()),
        mm_sound::Loudness::new(app.sound.settings().volume),
    );
    let span = eventfull_time::TickSpan::new(from, ms(2_000)).expect("forward");
    let mono = eventfull_sound::SoundShape {
        rate: std::num::NonZeroU32::new(SOUND_HZ).expect("above 0"),
        channels: std::num::NonZeroU16::MIN,
    };
    let mut want = vec![0.0; heard];
    let n = eventfull_sound::SoundStream::read(
        &mut eventfull_sound::SoundRead::sound(&mut tape, span, mono).expect("the tape's sound"),
        &mut want,
    )
    .expect("reads");
    assert_eq!(n, heard);
    assert_eq!(
        left(&fake.played()),
        want,
        "the tape's sound, sample for sample"
    );

    app.playing = false;
    render_primitives(&ctx, &mut app);
    let paused = app.sound.position();
    fake.clear_played();
    for _ in 0..5 {
        assert_eq!(
            sound_frame(&ctx, &mut app, &fake, &clock),
            0,
            "paused: no sound"
        );
    }
    assert!(fake.played().iter().all(|&x| x == 0.0), "silence");
    assert_eq!(
        app.sound.position(),
        paused,
        "the sound stands where it paused"
    );
}

#[test]
fn a_scrub_moves_the_sound_to_the_cursor_without_a_sound() {
    let (mut app, fake, clock) = sounding_app();
    let ctx = egui::Context::default();
    app.advance(2.0);
    render_primitives(&ctx, &mut app);
    for put in [ms(1_234), ms(300), ms(1_900)] {
        app.cursor_put(put);
        assert_eq!(
            sound_frame(&ctx, &mut app, &fake, &clock),
            0,
            "a scrub is silent"
        );
        assert_eq!(app.sound.position(), Some(put), "the sound at the cursor");
    }
    app.playing = true;
    sound_frame(&ctx, &mut app, &fake, &clock);
    assert!(
        fake.played().iter().any(|&x| x != 0.0),
        "play goes on from the cursor, heard"
    );
}

#[test]
fn muted_slower_than_1x_or_on_a_failed_device_the_sound_is_quiet_and_says_why() {
    let (mut app, fake, clock) = sounding_app();
    let ctx = egui::Context::default();
    app.advance(2.0);
    render_primitives(&ctx, &mut app);
    app.cursor_put(ms(200));
    app.playing = true;

    app.sound.set_muted(true);
    let at = app.playhead().at;
    for _ in 0..5 {
        assert_eq!(
            sound_frame(&ctx, &mut app, &fake, &clock),
            0,
            "muted: no sound"
        );
    }
    assert!(!app.sound.is_playing(), "the player rests while muted");
    assert!(
        app.playhead().at > at,
        "the replay goes on without its sound"
    );
    assert_eq!(
        app.sound.why_quiet(app.playback_speed),
        None,
        "a mute is the person's own"
    );

    app.sound.set_muted(false);
    assert!(
        sound_frame(&ctx, &mut app, &fake, &clock) > 0,
        "unmuted: heard again"
    );

    app.playback_speed = 0.5;
    assert_eq!(
        sound_frame(&ctx, &mut app, &fake, &clock),
        0,
        "at 0.5x: no sound"
    );
    assert_eq!(
        app.sound.why_quiet(0.5).as_deref(),
        Some("Sound plays at 1x and faster")
    );

    app.playback_speed = 1.0;
    sound_frame(&ctx, &mut app, &fake, &clock);
    fake.fail("the device went away");
    sound_frame(&ctx, &mut app, &fake, &clock);
    assert_eq!(
        app.sound.why_quiet(1.0).as_deref(),
        Some("The sound device failed: the device went away")
    );
    assert!(app.playing, "the replay goes on without its sound");
}

/// The id of the lane of `label` in `app`'s timeline; none before it is laid out.
fn lane_id(app: &mut MicromouseGuiApp, label: &str) -> Option<mm_tape::TrackId> {
    let timeline = app.timeline.widget_mut()?;
    let facts = timeline.tracks().facts().find(|f| f.label == label)?;
    Some(facts.id)
}

/// The first index and every sample the store gives the lane `id` of `app`'s newest run, from its start on: what the
/// lane draws.
fn lane_samples(app: &MicromouseGuiApp, id: mm_tape::TrackId) -> (u64, Vec<f32>) {
    let store = app.recording.store().expect("a tape");
    let timeline = store.timeline().expect("the timeline");
    let track = timeline.track(id).expect("the track");
    let series = track.series().expect("a series");
    let span = eventfull_time::TickSpan::new(Tick(0), Tick(i64::MAX / 2)).expect("forward");
    let (mut first, mut out) = (None, Vec::new());
    for part in series.samples::<f32>(span).expect("the samples") {
        for run in part.read.runs {
            let next = *first.get_or_insert(run.first_index) + out.len() as u64;
            assert_eq!(run.first_index, next, "the samples in order, none twice");
            out.extend(run.values);
        }
    }
    (first.unwrap_or(0), out)
}

/// The newest run's sound kept in the timeline: its lanes come with the run's first frames and grow every frame
/// it moves (SND-4, GUI-17).
#[test]
fn the_sound_lanes_come_live_and_grow() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    let (mut held, mut grew) = (0, 0);
    for _ in 0..LIVE_FRAMES {
        harness.step();
        let app = harness.state_mut();
        let ids: Vec<_> = kept_labels()
            .iter()
            .filter_map(|l| lane_id(app, l))
            .collect();
        if ids.is_empty() {
            continue;
        }
        assert_eq!(ids.len(), kept_labels().len(), "the mix and each part");
        let mix = ids.first().copied().expect("the mix first");
        let (first, samples) = lane_samples(app, mix);
        assert_eq!(first, 0, "from the run's start");
        assert!(samples.len() >= held, "the lane never shrinks");
        grew += usize::from(samples.len() > held);
        held = samples.len();
    }
    assert!(grew >= LIVE_FRAMES as usize / 4, "grew on {grew} frames");
    assert!(held > 0, "{held} samples kept");
}

/// The samples the sound lane draws are those the player plays at the same ticks: from the run's start and from a
/// tick within it, live (SND-4).
#[test]
fn the_sound_lane_holds_the_samples_heard() {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    harness.run_steps(LIVE_FRAMES as usize);
    let app = harness.state_mut();
    let id = lane_id(app, "sound.mix").expect("the sound lane");
    let (first, lane) = lane_samples(app, id);
    assert_eq!(first, 0);
    let store = Arc::clone(app.recording.store().expect("a tape"));
    let run = *app.recording.runs().last().expect("a run");
    let runs = vec![mm_sound::RunOnTape {
        id: run.id,
        start: run.start,
    }];
    let mut tape = mm_sound::TapeSound::new(
        store,
        Arc::new(move || runs.clone()),
        mm_sound::Loudness::new(1.0),
    );
    let mono = eventfull_sound::SoundShape {
        rate: std::num::NonZeroU32::new(SOUND_HZ).expect("above 0"),
        channels: std::num::NonZeroU16::MIN,
    };
    let half = i64::try_from(lane.len() / 2).expect("a short run");
    for from in [0, half] {
        let at = Tick(run.start.0 + from * 1_000_000_000 / i64::from(SOUND_HZ));
        let span = eventfull_time::TickSpan::new(at, Tick(i64::MAX / 2)).expect("forward");
        let mut heard = vec![0.0; lane.len() - from as usize];
        let n = eventfull_sound::SoundStream::read(
            &mut eventfull_sound::SoundRead::sound(&mut tape, span, mono)
                .expect("the tape's sound"),
            &mut heard,
        )
        .expect("reads");
        assert_eq!(
            n,
            heard.len(),
            "from sample {from}: the player has what the lane has"
        );
        let drawn = lane.get(from as usize..).expect("within the lane");
        let same = heard
            .iter()
            .zip(drawn)
            .all(|(a, b)| a.to_bits() == b.to_bits());
        assert!(same, "from sample {from}: the lane is what is heard");
    }
}

/// Past the memory bound the oldest kept sound is let go: what is held stays within the bound and the tracks being
/// written, the lane starts later, and the sound popover says how much went (SND-4, GUI-17).
#[test]
fn the_kept_sound_stays_within_its_bound() {
    let mut app = demo_app();
    let mib = 4;
    app.sound.set_keeping(crate::sound::Keeping {
        keep: true,
        parts: true,
        mib_max: mib,
    });
    app.sound.apply_keeping(&mut app.recording);
    app.playback_speed = 16.0;
    app.playing = true;
    let mut harness = tall_harness(app);
    let bound = u64::from(mib) << 20;
    // a track's piece being written stays: an eighth of the bound and its head
    let writing = kept_labels().len() as u64 * bound / 4;
    let mut held = None;
    for _ in 0..LIVE_FRAMES {
        harness.step();
        let h = harness
            .state()
            .recording
            .kept_held()
            .expect("a tape")
            .expect("held");
        assert!(h.bytes <= bound + writing, "{h:?} past {mib} MiB");
        held = Some(h);
    }
    let held = held.expect("frames ran");
    assert!(
        held.dropped_bytes > 0,
        "a run of seconds is past {mib} MiB: {held:?}"
    );
    let app = harness.state_mut();
    let id = lane_id(app, "sound.mix").expect("the lane outlives its oldest samples");
    let (first, lane) = lane_samples(app, id);
    assert!(first > 0 && !lane.is_empty(), "the lane starts at {first}");
    let text = crate::sound::held_text(Some(Ok(held)));
    assert!(text.contains("of the oldest let go"), "{text}");
}

#[test]
fn the_settings_form_shows_the_solver_s_settings_and_a_change_restarts_with_it() {
    use egui::accesskit::{Role, Toggled};
    use egui_kittest::kittest::{NodeT as _, Queryable as _};
    let args = [
        "mmsim-gui".to_owned(),
        "--algo".to_owned(),
        "reference_rust".to_owned(),
    ];
    let app = MicromouseGuiApp::new_in(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")),
        &args,
        Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap(),
    );
    // the window at the size the app starts at, its one view the Solver view, which holds the form
    let mut harness = egui_kittest::Harness::builder()
        .with_size(Vec2::new(SCREEN_W, SCREEN_H))
        .build_ui_state(|ui, app: &mut MicromouseGuiApp| app.render_ui(ui), app);
    let options =
        crate::views::options().default_layout(|| ve_app::Layout::View(crate::views::SOLVER));
    let ctx = harness.ctx.clone();
    harness.state_mut().open_shell_with(&ctx, None, options);
    harness.run_steps(2);
    assert!(
        harness.query_by_label("Solver settings").is_some(),
        "the form is in the Solver view"
    );
    harness.state_mut().playing = true;
    harness.state_mut().advance(0.5);
    harness.run_steps(2);
    let braking = |h: &egui_kittest::Harness<'_, MicromouseGuiApp>| {
        h.get_by_role_and_label(Role::CheckBox, "per_cell_braking")
            .accesskit_node()
            .toggled()
    };
    assert_eq!(
        braking(&harness),
        Some(Toggled::True),
        "the solver's default"
    );
    harness
        .get_by_role_and_label(Role::CheckBox, "per_cell_braking")
        .click();
    harness.run_steps(2);
    assert!(
        harness.state().solver_settings.is_empty(),
        "no change while the run plays"
    );

    harness.state_mut().playing = false;
    harness.run_steps(2);
    harness
        .get_by_role_and_label(Role::CheckBox, "per_cell_braking")
        .click();
    harness.run_steps(2);
    assert_eq!(
        braking(&harness),
        Some(Toggled::False),
        "paused, the click turns it off"
    );
    let app = harness.state();
    assert_eq!(
        app.solver_settings,
        [("per_cell_braking".to_owned(), "false".to_owned())],
        "the app keeps the value for its runs"
    );
    assert_eq!(
        app.session.sim_time_s.to_bits(),
        0.0f32.to_bits(),
        "a new run"
    );
    let values = app.session.solver().setting_values().unwrap();
    assert_eq!(
        values.first().map(|v| v.value.as_str()),
        Some("false"),
        "the solver runs with it"
    );
}
