use crate::app::MicromouseGuiApp;
use crate::panels::configure_dark_theme;
use crate::recording::Recording;
use eframe::egui::{self, Pos2, Rect, Vec2};
use mm_core::physics::RobotProfile;
use std::path::PathBuf;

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

/// Check the triangles of the maze canvas (x > 300) and count the red wall triangles.
fn check_canvas_triangles(mesh: &egui::Mesh) -> usize {
    let mut red_wall_tris = 0usize;
    for idx_tri in mesh.indices.as_chunks::<3>().0 {
        let [v0, v1, v2] =
            idx_tri.map(|i| *mesh.vertices.get(i as usize).expect("mesh index in range"));
        if v0.pos.x > 300.0 && v1.pos.x > 300.0 && v2.pos.x > 300.0 {
            let span_x =
                v0.pos.x.max(v1.pos.x).max(v2.pos.x) - v0.pos.x.min(v1.pos.x).min(v2.pos.x);
            let span_y =
                v0.pos.y.max(v1.pos.y).max(v2.pos.y) - v0.pos.y.min(v1.pos.y).min(v2.pos.y);
            let col = v0.color.to_array();
            // Red wall color (#F43F5E -> [244, 63, 94])
            if col[0] > 220 && col[1] < 100 && col[2] > 70 {
                red_wall_tris += 1;
            }
            // CAD shaded blue/cyan triangles must NEVER span more than the robot chassis (~40 px)!
            let is_cad_tint = col[0] < 90
                && col[1] > 60
                && col[2] > 85
                && col[3] == 255
                && !(col[0] == 20 && col[1] == 30 && col[2] == 48);
            assert!(
                !(is_cad_tint && span_y > 80.0),
                "Detected oversized teal/cyan triangle ({span_x:.1}x{span_y:.1} px, color={col:?})!"
            );
        }
    }
    red_wall_tris
}

#[test]
fn verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls() {
    let ctx = egui::Context::default();
    configure_dark_theme(&ctx);
    // A root without presets: the built-in demo runs in this process. A solver preset would start this
    // test binary as its solver host, which it cannot be.
    let recording = Recording::temporary().unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    assert_eq!(
        app.banner_message, None,
        "the built-in demo starts without an error"
    );
    app.playing = false;

    // Advance simulation to 9.70s (matching the user's screenshot timestamp!)
    app.session.advance_by(9.70).unwrap();

    // Run two frames so egui layout stabilizes completely
    let mut final_primitives = Vec::new();
    for _ in 0..2 {
        final_primitives = render_primitives(&ctx, &mut app);
    }

    assert!(
        !final_primitives.is_empty(),
        "Expected tessellated primitives"
    );

    let mut red_wall_tris = 0usize;
    for prim in &final_primitives {
        if let egui::epaint::Primitive::Mesh(ref mesh) = prim.primitive {
            assert_vertices_on_screen(mesh, "default robot");
            red_wall_tris += check_canvas_triangles(mesh);
        }
    }
    assert!(
        red_wall_tris > 100,
        "Expected >100 red maze wall triangles in canvas, got {red_wall_tris}"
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
        app.session.advance_by(2.5).unwrap();

        for step_yaw in 0..16 {
            if let Some(last_f) = app.session.frames.last_mut() {
                last_f.yaw_rad = (step_yaw as f32) * std::f32::consts::TAU / 16.0;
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
    let app = MicromouseGuiApp::new_in(manifest, &args, Recording::temporary().unwrap());
    let selected = app.algo_presets.get(app.selected_algo_idx);
    assert_eq!(
        selected.and_then(|e| e.path.as_deref()),
        Some(template.as_path()),
        "the solver --algo names is the one selected"
    );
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
    let mut app = MicromouseGuiApp::new_in(manifest, &args, Recording::temporary().unwrap());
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
    let recording = Recording::at(&path).unwrap();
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
    let recording = Recording::at(&path).unwrap();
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
    let recording = Recording::temporary().unwrap();
    let mut app =
        MicromouseGuiApp::new_in(PathBuf::from(env!("CARGO_MANIFEST_DIR")), &[], recording);
    app.timeline = crate::timeline::TimelinePanel::new(Some(render_state));
    app.playing = false;
    app.advance(3.0);
    assert_eq!(app.banner_message, None, "the demo runs and records");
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
