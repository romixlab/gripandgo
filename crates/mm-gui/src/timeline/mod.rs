//! The eventfull timeline under the maze view, over the app's tape, its time linked to the trail.
//!
//! The timeline and the trail share time on the `sim` clock ([link]). The runs of the tape lie one after another on
//! it, each track one lane across them, a numbered marker at each run's start. The app puts the timeline's cursor at
//! the frame it shows and drives the timeline's transport as its playhead: follow keeps the cursor in view while the run
//! plays, live at the tape's live edge or replaying the tape; a cursor the person puts on the timeline scrubs the maze
//! view to the frame there. The canvas reads the time under the pointer on the timeline
//! and the timeline's selection, and marks them on the trail.

pub(crate) mod link;
mod looks;
mod saved;

pub(crate) use looks::maze_bounds;
pub(crate) use saved::Unread;

use crate::theme::THEME;
use eframe::egui_wgpu::RenderState;
use eventfull_gpu::{GpuLanes, NoWgpu};
use eventfull_store::Store;
use eventfull_time::{AxisAnchor, Tick, TickSpan};
use eventfull_timeline::surface::SurfaceProvider;
use eventfull_timeline::theme::{Theme, install_fonts};
use eventfull_timeline::widget::{Frame, Timeline};
use eventfull_timeline::window::Marker;
use eventfull_view::arrange::NarrowRuler;
use eventfull_view::{CursorBy, LayoutOwned, PlaySource, Speed, ViewState, Window, WindowError};
use std::sync::Arc;
use ww_api::prelude::shrink_wrap;

/// The seconds of the run the timeline shows at first.
const WINDOW_S: f64 = 10.0;
/// Where the cursor stands while the run plays: a fraction of the window from its start.
const FOLLOW_PLACE: f64 = 0.9;

/// Where the app's playhead is.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Playhead {
    /// The time of the frame the maze view shows; the tape's live edge while the run plays live.
    pub(crate) at: Tick,
    /// The newest tick of the tape's newest run: the end of the runs the timeline draws.
    pub(crate) end: Tick,
    /// The run plays, live or replaying the tape: follow keeps the cursor in view.
    pub(crate) playing: bool,
    /// The person stepped to `at` since the frame before: the cursor is kept in view as while playing, where follow
    /// holds the view, or takes it back once `at` is in a view the person panned away.
    pub(crate) stepped: bool,
}

/// The timeline panel: its view, layout and widget, and what draws its lane bodies.
pub(crate) struct TimelinePanel {
    view: ViewState,
    layout: LayoutOwned,
    /// Made at the first frame, over the tape's store.
    widget: Option<Timeline>,
    render_state: Option<RenderState>,
    /// Made at the first frame from the render state; none without wgpu, where lanes show their texts alone.
    lanes: Option<Result<GpuLanes, NoWgpu>>,
    theme: Theme,
    /// The playhead time last put on the cursor.
    shown: Option<Tick>,
    /// The maze outline the widget's decoders draw pose icons in; none before the widget is made.
    bounds: Option<[f64; 4]>,
    /// The heading, pose and drive mode lanes were set to draw as icons and data where the person had not set them.
    paired: bool,
    /// The start of each run of the tape, in order, and its marker's name.
    run_marks: Vec<(Tick, String)>,
    error: Option<String>,
}

impl TimelinePanel {
    /// A panel whose lane bodies draw through `render_state`, eframe's wgpu; without one they show their texts alone.
    pub(crate) fn new(render_state: Option<RenderState>) -> Self {
        let clock =
            mm_tape::sim_clock().expect("the sim clock is a constant every recorded run uses");
        let anchor = AxisAnchor::new(clock.key(), Tick(0));
        let window = Window::new(anchor, 0.0, WINDOW_S).expect("a finite span over 0");
        let mut view = ViewState::new(clock, window).expect("the window fits the clock");
        let transport = view.transport_mut();
        // the app plays the run and puts the playhead each frame
        transport.set_source(PlaySource::Host);
        transport
            .set_follow_place(FOLLOW_PLACE)
            .expect("a finite place");
        Self {
            view,
            layout: LayoutOwned::new("mmsim-gui"),
            widget: None,
            render_state,
            lanes: None,
            theme: THEME,
            shown: None,
            bounds: None,
            paired: false,
            run_marks: Vec::new(),
            error: None,
        }
    }

    /// The layout as it is saved between starts, with the window the view shows ([saved]).
    pub(crate) fn save_layout(&mut self) -> Result<String, shrink_wrap::Error> {
        self.view.to_layout(&mut self.layout);
        saved::write(&self.layout)
    }

    /// Takes the layout [`save_layout`](Self::save_layout) gave, its window too. One that does not read leaves the
    /// panel as it is.
    pub(crate) fn load_layout(&mut self, saved: &str) -> Result<(), Unread> {
        let layout = saved::read(saved)?;
        self.view.apply_layout(&layout).map_err(Unread::Window)?;
        self.layout = layout;
        // a lane it does not hold yet starts as the app sets it
        self.paired = false;
        Ok(())
    }

    /// The span of the timeline's window, in seconds, for a test to read.
    #[cfg(test)]
    pub(crate) fn window_span_s(&self) -> f64 {
        self.view.window().span_s()
    }

    /// Marks the start of each run of the tape, `starts` in the order the runs lie on the time axis.
    pub(crate) fn mark_runs(&mut self, starts: impl ExactSizeIterator<Item = Tick>) {
        if starts.len() == self.run_marks.len() {
            return;
        }
        self.run_marks = starts
            .enumerate()
            .map(|(k, at)| (at, format!("run {}", k + 1)))
            .collect();
    }

    /// The time under the pointer on the timeline.
    pub(crate) fn skim(&self) -> Option<Tick> {
        self.view.skim()
    }

    /// The timeline's view, for a test to point and select as a person would.
    #[cfg(test)]
    pub(crate) fn view_mut(&mut self) -> &mut ViewState {
        &mut self.view
    }

    /// The timeline's layout, for a test to draw a lane as a person would choose.
    #[cfg(test)]
    pub(crate) fn layout_mut(&mut self) -> &mut LayoutOwned {
        &mut self.layout
    }

    /// The timeline widget, once made, for a test to read its lanes.
    #[cfg(test)]
    pub(crate) fn widget_mut(&mut self) -> Option<&mut Timeline> {
        self.widget.as_mut()
    }

    /// The markers at the runs' starts: each start and its marker's name.
    #[cfg(test)]
    pub(crate) fn run_marks(&self) -> &[(Tick, String)] {
        &self.run_marks
    }

    /// The span selected on the timeline.
    pub(crate) fn selection(&self) -> Option<TickSpan> {
        self.view.selection().range()
    }

    /// Shows the timeline of `store` in all of `ui`, its cursor at `playhead`, pose icons in the maze outline `bounds`
    /// ([`maze_bounds`]); the tick the person put the cursor at, if they did.
    pub(crate) fn show(
        &mut self,
        ui: &mut egui::Ui,
        store: &Arc<Store>,
        playhead: Playhead,
        bounds: [f64; 4],
    ) -> Option<Tick> {
        let rect = ui.available_rect_before_wrap();
        ui.advance_cursor_after_rect(rect);
        if !install_fonts(ui.ctx()) {
            return None;
        }
        self.follow(playhead);
        let widget = self.widget.get_or_insert_with(|| {
            let mut w = Timeline::new(Arc::clone(store), ui.ctx(), &self.view);
            // Space plays and pauses the app, not the timeline's own transport
            w.set_transport_keys(false);
            w
        });
        // a maze of another size draws its poses in its own outline
        if self.bounds != Some(bounds) {
            widget.set_decoders(Arc::new(looks::tape_decoders(bounds)));
            self.bounds = Some(bounds);
        }
        if !self.paired {
            self.paired = looks::pair_by_default(widget.tracks(), &mut self.layout);
        }
        let lanes = self
            .lanes
            .get_or_insert_with(|| GpuLanes::new(ui.ctx(), self.render_state.as_ref()));
        let provider = lanes.as_mut().ok().map(|l| l as &mut dyn SurfaceProvider);
        // the markers at the runs' starts, numbered from 1 in their order
        let markers: Vec<Marker<'_>> = (1..)
            .zip(&self.run_marks)
            .map(|(number, (tick, name))| Marker {
                tick: *tick,
                number,
                name,
            })
            .collect();
        let frame = Frame {
            title: "the runs of the tape, the maze view playing one",
            clock_name: "sim · 1 ns",
            markers: &markers,
            run: TickSpan::new(Tick(0), playhead.end),
            narrow_ruler: NarrowRuler::AsSet,
        };
        let shown = widget.show(
            ui,
            rect,
            &self.theme,
            &mut self.view,
            &mut self.layout,
            &frame,
            provider,
        );
        let moved = match shown {
            Ok(response) => {
                self.error = None;
                response.cursor_moved
            }
            Err(e) => {
                self.error = Some(e.to_string());
                None
            }
        };
        if let Some(e) = &self.error {
            ui.label(e.as_str());
        }
        let by_person = moved.filter(|m| m.by == CursorBy::Pointer)?.to?;
        self.shown = Some(by_person);
        Some(by_person)
    }

    /// The transport plays while the run does, and the cursor is at the playhead: follow keeps it in view while the run
    /// plays, takes the view again each time play starts, and keeps a step in view as while playing.
    fn follow(&mut self, playhead: Playhead) {
        let transport = self.view.transport_mut();
        if playhead.playing != transport.playing().is_some() {
            if playhead.playing {
                // the app's own speed paces the playhead: the transport needs the direction alone
                transport.play(Speed::FORWARD);
            } else {
                transport.pause();
            }
        }
        let moved = self.shown != Some(playhead.at);
        let kept = if playhead.playing || moved {
            self.shown = Some(playhead.at);
            self.view.drive(playhead.at)
        } else {
            Ok(())
        };
        let kept = kept.and_then(|()| {
            if playhead.stepped && !playhead.playing {
                self.keep_stepped(playhead.at)
            } else {
                Ok(())
            }
        });
        if let Err(e) = kept {
            self.error = Some(e.to_string());
        }
    }

    /// Keeps the cursor a step put at `at` in view as follow does while playing, where follow holds the view; a view
    /// the person panned away stays where it is until `at` is in it, and follow then takes it back.
    fn keep_stepped(&mut self, at: Tick) -> Result<(), WindowError> {
        let transport = self.view.transport();
        if transport.holds() {
            self.view.follow_to(at)
        } else if transport.is_detached() && self.view.visible()?.contains(at) {
            self.view.set_following(true)
        } else {
            Ok(())
        }
    }
}
