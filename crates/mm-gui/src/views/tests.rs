//! The app in its shell (GUI-20): the default layout shows every view, a closed view opens again as it was, and the
//! layout is kept across a restart through a store.

use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, Vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use ve_app::ve_shell::{Load, MemoryStorage};

use super::{DISPLAY, VIEWS};
use crate::app::MicromouseGuiApp;
use crate::tests::demo_app;

const SCREEN: Vec2 = Vec2::new(1260.0, 820.0);

/// `app` in a headless window of the size it starts at, its shell restored from `load` when given.
fn harness(
    app: MicromouseGuiApp,
    load: Option<&MemoryStorage>,
) -> Harness<'static, MicromouseGuiApp> {
    let mut h = Harness::builder()
        .with_size(SCREEN)
        .build_ui_state(|ui, app: &mut MicromouseGuiApp| app.render_ui(ui), app);
    if let Some(load) = load {
        let ctx = h.ctx.clone();
        h.state_mut().open_shell(&ctx, Some(load as &dyn Load));
    }
    h.run_steps(4);
    h
}

fn shell<'h>(h: &'h Harness<'_, MicromouseGuiApp>) -> &'h ve_app::Shell {
    h.state().shell.as_ref().expect("opened in the first frame")
}

/// A press and a release a frame apart at `p`, as a person clicks: the top bar's menus act on the pointer.
fn click_at(h: &mut Harness<'_, MicromouseGuiApp>, p: Pos2) {
    h.hover_at(p);
    h.step();
    h.drag_at(p);
    h.step();
    h.event(Event::PointerButton {
        pos: p,
        button: PointerButton::Primary,
        pressed: false,
        modifiers: Modifiers::NONE,
    });
    h.run_steps(4);
}

/// The centres of the buttons labelled `label`, the top bar's menu entries first.
fn buttons(h: &Harness<'_, MicromouseGuiApp>, label: &str) -> Vec<Pos2> {
    h.query_all_by_label(label)
        .filter(|n| n.accesskit_node().role() == egui::accesskit::Role::Button)
        .map(|n| n.rect().center())
        .collect()
}

/// The centre of the first button labelled `label`: a top bar menu's entry before a tab of that name.
fn button(h: &Harness<'_, MicromouseGuiApp>, label: &str) -> Pos2 {
    *buttons(h, label)
        .first()
        .unwrap_or_else(|| panic!("no button {label}"))
}

/// Close the view in front in the setup tabs, left of the maze view, with *Close* in its frame menu.
fn close_setup_view(h: &mut Harness<'_, MicromouseGuiApp>) {
    let menu = h
        .query_all_by_label("☰")
        .map(|n| n.rect().center())
        .min_by(|a, b| (a.x + a.y).total_cmp(&(b.x + b.y)))
        .expect("a frame menu");
    // each tab has a Close of its own: the menu's is the one the menu adds
    let tabs = buttons(h, "Close");
    click_at(h, menu);
    let close = buttons(h, "Close")
        .into_iter()
        .find(|p| !tabs.contains(p))
        .expect("the frame menu's Close");
    click_at(h, close);
}

/// Open the setup view `title` from *View → Open widget*, or bring its tab forward when it is open.
fn open_from_menu(h: &mut Harness<'_, MicromouseGuiApp>, title: &str) {
    click_at(h, button(h, "View"));
    h.hover_at(button(h, "Open widget"));
    h.run_steps(4);
    h.hover_at(button(h, "Setup"));
    h.run_steps(4);
    click_at(h, button(h, title));
}

#[test]
fn the_default_layout_shows_every_view() {
    let h = harness(demo_app(), None);
    for view in VIEWS {
        assert!(shell(&h).is_view_open(view.key), "{} is open", view.key);
        assert!(
            h.query_all_by_label(view.title).next().is_some(),
            "{} has its tab",
            view.title
        );
    }
    // the views in front draw their content
    for label in ["Play", "Run Time", "Load…", "eventfull"] {
        assert!(
            h.query_all_by_label_contains(label).next().is_some(),
            "{label} shown"
        );
    }
}

#[test]
fn a_closed_view_opens_again_as_it_was() {
    let mut h = harness(demo_app(), None);
    open_from_menu(&mut h, "Display");
    assert!(h.state().show_sensors, "the rays are shown at first");
    h.get_by_label("Show rangefinder rays").click();
    h.run_steps(4);
    assert!(!h.state().show_sensors, "the person hid the rays");

    close_setup_view(&mut h);
    assert!(!shell(&h).is_view_open(DISPLAY), "closed");
    assert!(
        h.query_by_label("Show rangefinder rays").is_none(),
        "not drawn"
    );

    open_from_menu(&mut h, "Display");
    assert!(shell(&h).is_view_open(DISPLAY), "open again");
    let rays = h.get_by_label("Show rangefinder rays");
    assert_eq!(
        rays.accesskit_node().toggled(),
        Some(egui::accesskit::Toggled::False),
        "still unticked"
    );
    let displays = shell(&h)
        .widgets()
        .filter(|w| w.app_view() == Some(DISPLAY))
        .count();
    assert_eq!(displays, 1, "one tab of it");
}

#[test]
fn the_layout_is_kept_across_a_restart() {
    let mut h = harness(demo_app(), None);
    open_from_menu(&mut h, "Display");
    close_setup_view(&mut h);
    assert!(!shell(&h).is_view_open(DISPLAY), "closed");
    let mut store = MemoryStorage::new();
    h.state_mut()
        .shell
        .as_mut()
        .expect("opened")
        .save(&mut store);

    let h = harness(demo_app(), Some(&store));
    assert!(
        !shell(&h).is_view_open(DISPLAY),
        "still closed after the restart"
    );
    for view in VIEWS.iter().filter(|v| v.key != DISPLAY) {
        assert!(shell(&h).is_view_open(view.key), "{} kept", view.key);
    }
}

/// The step shown, counted from the shown run's start.
fn step_shown(h: &Harness<'_, MicromouseGuiApp>) -> u64 {
    let app = h.state();
    app.shown.steps().expect("a run with steps").step(app.place)
}

/// Lets the paused demo play `frames` frames, so its run holds steps, then pauses it with the bar's Pause.
fn played(frames: usize) -> Harness<'static, MicromouseGuiApp> {
    let mut h = harness(demo_app(), None);
    h.get_by_label("▶ Play").click();
    h.run_steps(frames);
    assert!(h.state().playing, "the bar's Play plays");
    h.get_by_label("⏸ Pause").click();
    h.run_steps(2);
    assert!(!h.state().playing, "the bar's Pause pauses");
    h
}

#[test]
fn the_bottom_bar_plays_steps_and_resets_the_run() {
    let mut h = played(30);
    let every = u64::from(h.state().session.settings.sensor_every_steps());

    let before = step_shown(&h);
    h.get_by_label("⏭ Step").click();
    h.run_steps(2);
    let after = step_shown(&h);
    assert_eq!(
        after.div_ceil(every),
        before / every + 1,
        "Step goes to the next sensor tick"
    );
    assert_eq!(after % every, 0, "on a sensor tick");

    h.get_by_label("⏭ Step")
        .click_modifiers(egui::Modifiers::SHIFT);
    h.run_steps(2);
    assert_eq!(
        step_shown(&h),
        after + 1,
        "Shift+click steps one physics step"
    );

    let runs = h.state().recording.runs().len();
    h.get_by_label("⏮ Reset").click();
    h.run_steps(2);
    assert_eq!(
        h.state().recording.runs().len(),
        runs + 1,
        "Reset starts the run again"
    );
    assert!(!h.state().playing, "paused");
}

#[test]
fn the_bottom_bar_sets_the_speed_and_shows_the_speed_a_key_set() {
    let mut h = harness(demo_app(), None);
    h.get_by_label("Speed 1x").click();
    h.run_steps(2);
    h.get_by_label("2x").click();
    h.run_steps(2);
    assert!(
        (h.state().playback_speed - 2.0).abs() < f32::EPSILON,
        "2x picked"
    );

    for _ in 0..3 {
        h.state_mut().run_action(super::FASTER);
    }
    h.run_steps(2);
    assert!(
        h.query_by_label("Speed 16x").is_some(),
        "the choice shows the speed Faster set"
    );
}

#[test]
fn the_bottom_bar_s_scrubber_puts_the_run_at_a_step() {
    let mut h = played(30);
    assert!(
        h.query_all_by_label_contains(" s / ").next().is_some(),
        "the run time readout"
    );
    let sliders = |h: &Harness<'_, MicromouseGuiApp>| -> Vec<_> {
        h.query_all_by_role(egui::accesskit::Role::Slider)
            .map(|n| n.accesskit_node().locate())
            .collect()
    };
    let before = sliders(&h);
    h.get_by_label("Position").click();
    h.run_steps(2);
    let scrubber = sliders(&h)
        .into_iter()
        .find(|s| !before.contains(s))
        .expect("the Position popover's scrubber");
    h.state_mut().playing = true;
    h.event(Event::AccessKitActionRequest(
        egui::accesskit::ActionRequest {
            action: egui::accesskit::Action::SetValue,
            target_node: scrubber.0,
            target_tree: scrubber.1,
            data: Some(egui::accesskit::ActionData::NumericValue(10.0)),
        },
    ));
    h.run_steps(2);
    assert!(!h.state().playing, "a scrub pauses the run");
    assert_eq!(step_shown(&h), 10, "the scrubber put the run at step 10");
}

/// Opens the bottom bar's sound popover.
fn open_sound(h: &mut Harness<'_, MicromouseGuiApp>) {
    h.query_all_by_label("Sound")
        .find(|n| n.accesskit_node().role() == egui::accesskit::Role::Button)
        .expect("the bar's Sound")
        .click();
    h.run_steps(2);
    assert!(
        h.query_by_label("Device period").is_some(),
        "the popover is open"
    );
}

/// The check box `label` of the sound popover; whether it is disabled.
fn check_disabled(h: &Harness<'_, MicromouseGuiApp>, label: &str) -> bool {
    h.query_all_by_label(label)
        .find(|n| n.accesskit_node().role() == egui::accesskit::Role::CheckBox)
        .unwrap_or_else(|| panic!("the check box {label}"))
        .accesskit_node()
        .is_disabled()
}

#[test]
fn the_bottom_bar_s_sound_popover_sets_the_sound_and_says_why_it_is_off() {
    let (app, _fake, _clock) = crate::tests::sounding_app();
    let mut h = harness(app, None);
    open_sound(&mut h);
    assert!(
        !check_disabled(&h, "Sound"),
        "the toggle works with a device"
    );

    h.query_all_by_label("Keep the sound")
        .next()
        .expect("the keep toggle")
        .click();
    h.run_steps(2);
    assert!(
        !h.state().sound.settings().keep,
        "Keep the sound turned off"
    );
    assert!(
        h.query_by_label("Device period").is_some(),
        "a click inside keeps the popover open"
    );
    assert!(
        check_disabled(&h, "With its parts"),
        "no parts without the kept sound"
    );

    h.state_mut().playback_speed = 0.5;
    h.run_steps(2);
    assert!(check_disabled(&h, "Sound"), "off below 1x");
    h.query_all_by_label("Sound")
        .find(|n| n.accesskit_node().role() == egui::accesskit::Role::CheckBox)
        .expect("the toggle")
        .hover();
    h.run_steps(60);
    assert!(
        h.query_by_label_contains("Sound plays at 1x and faster")
            .is_some(),
        "the off toggle says why"
    );
}

/// The views of the layout before the bottom bar held the run's controls.
const OLD_VIEWS: &[ve_app::ViewInfo] = &[
    ve_app::ViewInfo {
        key: "playback",
        title: "Playback",
        about: "",
        group_path: "Run",
    },
    ve_app::ViewInfo {
        key: "sound",
        title: "Sound",
        about: "",
        group_path: "Run",
    },
];

#[test]
fn a_layout_saved_with_the_playback_and_sound_views_opens_as_the_default() {
    use ve_app::Layout;
    let mut h = harness(demo_app(), None);
    let old = ve_app::ShellOptions::new("Micromouse Sim", ve_basics::build_info!())
        .views(OLD_VIEWS)
        .default_layout(|| {
            Layout::Vertical(vec![
                (1.0, Layout::View(super::TIMELINE)),
                (1.0, Layout::View("playback")),
                (1.0, Layout::View("sound")),
            ])
        });
    let ctx = h.ctx.clone();
    h.state_mut().open_shell_with(&ctx, None, old);
    let mut store = MemoryStorage::new();
    h.state_mut()
        .shell
        .as_mut()
        .expect("opened")
        .save(&mut store);

    let h = harness(demo_app(), Some(&store));
    assert!(!shell(&h).is_view_open("playback"), "no Playback view");
    assert!(!shell(&h).is_view_open("sound"), "no Sound view");
    assert!(
        h.query_all_by_label_contains("(gone)").next().is_none(),
        "no tab of a view the app no longer has"
    );
    for view in VIEWS {
        assert!(shell(&h).is_view_open(view.key), "{} open", view.key);
    }
}
