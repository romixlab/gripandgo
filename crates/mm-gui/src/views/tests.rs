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
