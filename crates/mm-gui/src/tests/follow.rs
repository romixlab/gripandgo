//! Follow taken back as a person does it during a live run: the timeline panned back with the wheel, or its cursor
//! dragged back, then play again or the follow button; the playhead stays at follow's place on every frame after.

use super::{cursor_place, demo_app, tall_harness};
use crate::app::MicromouseGuiApp;
use eframe::egui::{self, Pos2, Vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable as _;
use eventfull_timeline::ruler::FOLLOW_LABEL;

/// Where follow holds the playhead: the app's follow place.
const FOLLOW_PLACE: f64 = 0.9;
/// Frames the run plays after follow is taken back: a replay from the cursor, then live.
const FOLLOWED_FRAMES: usize = 60;

/// How the person moves the timeline away from the live edge.
#[derive(Debug, Clone, Copy)]
enum Away {
    /// The wheel over the lanes pans the window back; the run plays live on.
    Pan,
    /// A drag along the ruler puts the cursor back; the run pauses there.
    Scrub,
}

/// How the person takes follow back.
#[derive(Debug, Clone, Copy)]
enum Back {
    /// Play, paused first where the run played.
    Play,
    /// The follow button, then play where the run is paused.
    Button,
}

/// A point over the timeline's lanes, `x` of the window's width along.
fn over_lanes(x: f32) -> Pos2 {
    Pos2::new(
        super::SCREEN_W * x,
        super::TALL_H - super::TIMELINE_TALL_H * 0.5,
    )
}

/// A point over the timeline's ruler, `x` of the window's width along: level with the follow button in its head.
fn over_ruler(harness: &Harness<'static, MicromouseGuiApp>, x: f32) -> Pos2 {
    let y = harness.get_by_label(FOLLOW_LABEL).rect().center().y;
    Pos2::new(super::SCREEN_W * x, y)
}

/// The live run in a tall window, played until follow holds the live edge at its place.
fn following_live() -> Harness<'static, MicromouseGuiApp> {
    let mut app = demo_app();
    app.playing = true;
    let mut harness = tall_harness(app);
    harness.run_steps(30);
    let place = cursor_place(harness.state_mut());
    assert!(
        (place - FOLLOW_PLACE).abs() < 1e-3,
        "live: at the follow place, {place}"
    );
    harness
}

/// The person moves the view `away` from the live edge, and follow lets go.
fn move_away(harness: &mut Harness<'static, MicromouseGuiApp>, away: Away) {
    match away {
        Away::Pan => {
            harness.event(egui::Event::PointerMoved(over_lanes(0.6)));
            for _ in 0..10 {
                harness.event(egui::Event::MouseWheel {
                    unit: egui::MouseWheelUnit::Point,
                    delta: Vec2::new(200.0, 0.0),
                    modifiers: egui::Modifiers::NONE,
                    phase: egui::TouchPhase::Move,
                });
                harness.step();
            }
        }
        Away::Scrub => {
            let button = |pos, pressed| egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            };
            let from = over_ruler(harness, 0.7);
            harness.event(egui::Event::PointerMoved(from));
            harness.step();
            harness.event(button(from, true));
            harness.step();
            for k in 1..=10u8 {
                let x = 0.7 - 0.03 * f32::from(k);
                harness.event(egui::Event::PointerMoved(over_ruler(harness, x)));
                harness.step();
            }
            harness.event(button(over_ruler(harness, 0.4), false));
            harness.step();
        }
    }
    // egui spreads a wheel turn over later frames: the person acts once the view stands
    harness.run_steps(60);
    let app = harness.state_mut();
    assert_eq!(
        app.playing,
        matches!(away, Away::Pan),
        "{away:?}: a pan plays on, a scrub pauses"
    );
    let transport = app.timeline.view_mut().transport();
    assert!(transport.is_detached(), "{away:?}: follow let go");
}

/// The person takes follow `back`, leaving the run playing.
fn take_back(harness: &mut Harness<'static, MicromouseGuiApp>, back: Back) {
    match back {
        Back::Play => {
            if harness.state_mut().playing {
                harness.key_press(egui::Key::Space);
                harness.step();
            }
            harness.key_press(egui::Key::Space);
        }
        Back::Button => {
            harness.get_by_label(FOLLOW_LABEL).click();
            harness.step();
            if !harness.state_mut().playing {
                harness.key_press(egui::Key::Space);
            }
        }
    }
}

/// The playhead at follow's place on each of the next frames while the run plays, and moving on.
fn assert_followed(harness: &mut Harness<'static, MicromouseGuiApp>, case: &str) {
    let mut seen = Vec::new();
    for frame in 0..FOLLOWED_FRAMES {
        harness.step();
        let app = harness.state_mut();
        assert!(app.playing, "{case}: the run plays, frame {frame}");
        let at = app.playhead().at;
        seen.push(at);
        let place = cursor_place(app);
        assert!(
            (place - FOLLOW_PLACE).abs() < 1e-3,
            "{case}: frame {frame}, the playhead at {place} of the window, not at follow's place {FOLLOW_PLACE}"
        );
    }
    assert!(
        seen.first() < seen.last(),
        "{case}: the playhead moved on: {seen:?}"
    );
}

#[test]
fn play_or_the_follow_button_takes_a_view_moved_off_a_live_run_back() {
    for away in [Away::Pan, Away::Scrub] {
        for back in [Back::Play, Back::Button] {
            let mut harness = following_live();
            move_away(&mut harness, away);
            take_back(&mut harness, back);
            assert_followed(&mut harness, &format!("{away:?}, then {back:?}"));
        }
    }
}
