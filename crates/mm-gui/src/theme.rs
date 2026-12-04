//! The app's look, taken from eventfull's dark theme: egui's visuals and fonts, and the colours the panels and the maze
//! canvas paint with.
//!
//! Every colour here comes from [`Colors::DARK`], so the side panel, the maze view and the playback bar read as one
//! app with the eventfull timeline under them. Neutral greys carry the surfaces and text, the red accent marks the
//! selection and the live run, and the category colours mark the start and goal cells, the robot and its sensor rays.
//! Only the trail's gradients, which encode run progress and speed, keep their own palette (`trail_gradient_rgba`).

use eframe::egui::style::{Selection, WidgetVisuals};
use eframe::egui::{self, Color32, CornerRadius, FontFamily, FontId, Stroke, Visuals};
use eventfull_timeline::theme::{
    Colors, FAMILY_MONO, FAMILY_SANS, FAMILY_SANS_SEMIBOLD, Theme, install_fonts,
    install_tooltip_delay,
};

/// eventfull's dark theme: the timeline draws with it, the rest of the app takes its colours and sizes from it.
pub(crate) const THEME: Theme = Theme::DARK;
/// The colour tokens of [THEME].
pub(crate) const C: Colors = THEME.colors;

/// The maze view's ground around the maze.
pub(crate) const CANVAS: Color32 = C.bg;
/// The maze's floor.
pub(crate) const FLOOR: Color32 = C.surface;
/// The cell grid on the floor.
pub(crate) const GRID: Color32 = C.line;
/// The maze's walls.
pub(crate) const WALL: Color32 = C.ink2;
/// The posts between the walls.
pub(crate) const POST: Color32 = C.ink;
/// The start cell's letter.
pub(crate) const START: Color32 = C.cat[2];
/// The start cell's fill.
pub(crate) const START_FILL: Color32 = C.cat_bg[2];
/// The goal cells' letter.
pub(crate) const GOAL: Color32 = C.cat[4];
/// The goal cells' fill.
pub(crate) const GOAL_FILL: Color32 = C.cat_bg[4];
/// The robot's body, shaded by its CAD model's faces.
pub(crate) const ROBOT: Color32 = C.cat[0];
/// The robot's body while it slips.
pub(crate) const ROBOT_SLIPPING: Color32 = C.warn;
/// The robot's outline and nose.
pub(crate) const ROBOT_OUTLINE: Color32 = C.ink;
/// The ring around a slipping robot.
pub(crate) const SLIP: Color32 = C.error;
/// The rangefinders' rays and their hit points.
pub(crate) const RAY: Color32 = C.cat[3];
/// What the timeline points at on the trail: its selection and the time under its pointer.
pub(crate) const TIMELINE_MARK: Color32 = C.ink;
/// The wall the editor would toggle, and the editor's hint.
pub(crate) const EDIT: Color32 = C.warn;

/// Point size of the app's title.
const TITLE_PT: f32 = 18.0;

/// Puts the app in eventfull's dark look: egui's visuals for every widget, the timeline's tooltip delay, and
/// eventfull's fonts; true once text may be drawn in them. Call it at the top of every frame, as egui binds new fonts
/// at the start of the next one; it is cheap once all is in place.
pub(crate) fn apply(ctx: &egui::Context) -> bool {
    if ctx.theme() != egui::Theme::Dark {
        ctx.set_theme(egui::Theme::Dark);
    }
    let visuals = visuals();
    if ctx.style_of(egui::Theme::Dark).visuals != visuals {
        ctx.set_visuals_of(egui::Theme::Dark, visuals);
    }
    install_tooltip_delay(ctx);
    fonts_ready(ctx)
}

/// Binds eventfull's fonts and makes its sans and mono egui's proportional and monospace fonts, egui's own kept for
/// the glyphs they lack; true once text may be drawn in them.
fn fonts_ready(ctx: &egui::Context) -> bool {
    if !install_fonts(ctx) {
        return false;
    }
    let pairs = [
        (FAMILY_SANS, FontFamily::Proportional),
        (FAMILY_MONO, FontFamily::Monospace),
    ];
    let fronted = ctx.fonts(|f| {
        let families = &f.definitions().families;
        pairs.iter().all(|(ours, egui_family)| {
            let first = |family: &FontFamily| families.get(family).and_then(|names| names.first());
            first(&FontFamily::Name((*ours).into())) == first(egui_family)
        })
    });
    if !fronted {
        let mut defs = ctx.fonts(|f| f.definitions().clone());
        for (ours, egui_family) in pairs {
            let Some(font) = defs
                .families
                .get(&FontFamily::Name(ours.into()))
                .and_then(|names| names.first())
                .cloned()
            else {
                continue;
            };
            let names = defs.families.entry(egui_family).or_default();
            names.retain(|n| *n != font);
            names.insert(0, font);
        }
        ctx.set_fonts(defs);
    }
    true
}

/// The app's title, in eventfull's semibold sans; only once [`apply`] answered true.
pub(crate) fn title_font() -> FontId {
    FontId::new(TITLE_PT, FontFamily::Name(FAMILY_SANS_SEMIBOLD.into()))
}

/// egui's visuals in eventfull's dark colours: surfaces for panels, raised fills for widgets and windows, hairline
/// strokes, the ink levels for text and the accent for the selection and the text cursor.
fn visuals() -> Visuals {
    let corner = CornerRadius::same(THEME.sizes.corner_px as u8);
    let hairline = THEME.sizes.hairline_px;
    // `fill` paints buttons and combo boxes, `rail` slider rails and check boxes, a step brighter to show on a card
    let widget =
        |fill: Color32, rail: Color32, stroke: Stroke, ink: Color32, ink_pt: f32| WidgetVisuals {
            bg_fill: rail,
            weak_bg_fill: fill,
            bg_stroke: stroke,
            corner_radius: corner,
            fg_stroke: Stroke::new(ink_pt, ink),
            expansion: 0.0,
        };
    let mut v = Visuals::dark();
    v.widgets.noninteractive = widget(
        C.surface,
        C.surface,
        Stroke::new(hairline, C.line),
        C.ink2,
        1.0,
    );
    v.widgets.inactive = widget(C.raised, C.line, Stroke::NONE, C.ink2, 1.0);
    v.widgets.hovered = WidgetVisuals {
        expansion: 1.0,
        ..widget(C.line, C.ink4, Stroke::new(hairline, C.ink4), C.ink, 1.5)
    };
    v.widgets.active = WidgetVisuals {
        expansion: 1.0,
        ..widget(C.ink4, C.ink4, Stroke::new(hairline, C.ink3), C.ink, 2.0)
    };
    v.widgets.open = widget(C.raised, C.line, Stroke::new(hairline, C.line), C.ink, 1.0);
    v.selection = Selection {
        bg_fill: C.accent_wash,
        stroke: Stroke::new(1.0, C.accent),
    };
    v.weak_text_color = Some(C.ink3);
    v.hyperlink_color = C.cat[0];
    v.faint_bg_color = C.stripe;
    v.extreme_bg_color = C.bg;
    v.code_bg_color = C.stripe;
    v.warn_fg_color = C.warn;
    v.error_fg_color = C.error;
    v.window_corner_radius = corner;
    v.menu_corner_radius = corner;
    v.window_fill = C.raised;
    v.window_stroke = Stroke::new(hairline, C.line);
    v.panel_fill = C.surface;
    v.text_cursor.stroke = Stroke::new(THEME.sizes.selection_px, C.accent);
    v
}
