//! The timeline's layout is kept across starts (GUI-3), through the store the shell's layout is saved in.

use eframe::egui::Vec2;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use eventfull_view::icons::LaneForm;
use eventfull_view::{FollowStyle, Window};
use ve_app::ve_shell::{MemoryStorage, Save};

use super::demo_app;
use crate::app::MicromouseGuiApp;
use crate::views::TIMELINE_LAYOUT_KEY;

/// The app started on `store` as the window starts it: restored before its first frame.
fn started(store: MemoryStorage) -> Harness<'static, MicromouseGuiApp> {
    let mut h = Harness::builder()
        .with_size(Vec2::new(1260.0, 820.0))
        .build_ui_state(
            move |ui, app: &mut MicromouseGuiApp| {
                if app.shell.is_none() {
                    app.open_shell(&ui.ctx().clone(), Some(&store));
                }
                app.render_ui(ui);
            },
            demo_app(),
        );
    h.run_steps(8);
    h
}

/// The form the layout holds for the lane labelled `label`.
fn form(h: &mut Harness<'_, MicromouseGuiApp>, label: &str) -> Option<LaneForm> {
    let timeline = &mut h.state_mut().timeline;
    let widget = timeline.widget_mut().expect("the timeline was shown");
    let id = widget
        .tracks()
        .facts()
        .find(|f| f.label == label)
        .map(|f| f.id)
        .expect("a track of the label");
    timeline.layout_mut().lane(id).map(|l| l.form)
}

/// Draws the lane labelled `label` as `form`, as a person chooses it in the lane's menu.
fn set_form(h: &mut Harness<'_, MicromouseGuiApp>, label: &str, form: LaneForm) {
    let timeline = &mut h.state_mut().timeline;
    let widget = timeline.widget_mut().expect("the timeline was shown");
    let id = widget
        .tracks()
        .facts()
        .find(|f| f.label == label)
        .map(|f| f.id)
        .expect("a track of the label");
    timeline.layout_mut().lane_mut(id).form = form;
}

fn messages(h: &Harness<'_, MicromouseGuiApp>) -> usize {
    let shell = h.state().shell.as_ref().expect("opened in the first frame");
    shell.messages().len()
}

#[test]
fn the_timeline_layout_is_kept_across_a_restart() {
    let mut h = started(MemoryStorage::new());
    assert_eq!(
        form(&mut h, "physics.heading"),
        Some(LaneForm::IconsAndData)
    );
    h.state_mut().timeline.layout_mut().follow = FollowStyle::Page;
    set_form(&mut h, "physics.heading", LaneForm::Auto);
    let view = h.state_mut().timeline.view_mut();
    let window = view.window();
    view.set_window(Window::new(window.anchor(), window.start_s(), 3.0).expect("a window"))
        .expect("it fits the clock");
    h.run_steps(4);
    let mut store = MemoryStorage::new();
    h.state_mut().save_state(&mut store);

    let mut h = started(store);
    let timeline = &mut h.state_mut().timeline;
    assert_eq!(timeline.layout_mut().follow, FollowStyle::Page);
    let span_s = timeline.window_span_s();
    assert!((span_s - 3.0).abs() < 1e-9, "the window kept: {span_s} s");
    assert_eq!(form(&mut h, "physics.heading"), Some(LaneForm::Auto));
    assert_eq!(
        form(&mut h, "drive.mode"),
        Some(LaneForm::IconsAndData),
        "a lane left alone"
    );
}

#[test]
fn a_damaged_saved_layout_starts_from_the_default_and_says_so_once() {
    let quiet = messages(&started(MemoryStorage::new()));
    let mut store = MemoryStorage::new();
    store.set_string(
        TIMELINE_LAYOUT_KEY,
        format!("{} not-a-layout", eventfull_view::VERSION),
    );
    let mut h = started(store);
    assert_eq!(messages(&h), quiet + 1, "one message");
    assert!(
        h.query_all_by_label_contains("saved one does not read")
            .next()
            .is_some(),
        "on the bottom bar"
    );
    assert_eq!(
        h.state_mut().timeline.layout_mut().follow,
        FollowStyle::Scroll
    );
    assert_eq!(
        form(&mut h, "physics.heading"),
        Some(LaneForm::IconsAndData)
    );
}
