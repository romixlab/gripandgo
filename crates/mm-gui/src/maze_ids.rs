//! Generated mazes by id: Random and Next make one, and the maze card shows its id in a field with a copy button; an
//! id typed or pasted into the field opens its maze.
//!
//! Random takes a seed from the system's entropy. Next takes seeds 1, 2, 3, ... in order from the app's start, so a
//! solver meets the same sequence of mazes in every session.

use crate::app::MicromouseGuiApp;
use crate::theme::C;
use eframe::egui::{self, RichText};
use mm_core::maze_id::{GENERATOR, MazeId, MazeIdError};
use std::hash::{BuildHasher, RandomState};

/// Cells a side of the mazes Random and Next make.
const GENERATED_SIDE: u32 = 16;
/// The largest seed Random takes: six digits, short to read out and type.
const RANDOM_SEED_MAX: u64 = 999_999;

/// The maze ids the app has made and been given.
#[derive(Debug)]
pub(crate) struct MazeIds {
    /// The seed Next takes.
    next_seed: u64,
    /// The field's text: the maze's id, or one typed or pasted in.
    pub(crate) typed: String,
    /// The maze id the field last took from the maze.
    shown: Option<MazeId>,
    /// Why the id typed was refused.
    pub(crate) refused: Option<MazeIdError>,
}

impl Default for MazeIds {
    fn default() -> Self {
        Self {
            next_seed: 1,
            typed: String::new(),
            shown: None,
            refused: None,
        }
    }
}

/// A seed of 1 to [`RANDOM_SEED_MAX`] from the system's entropy, which seeds each of std's `RandomState`s.
fn random_seed() -> u64 {
    RandomState::new().hash_one(()) % RANDOM_SEED_MAX + 1
}

/// The id of this build's maze of [`GENERATED_SIDE`] cells a side from `seed`.
fn generated(seed: u64) -> MazeId {
    MazeId::new(GENERATED_SIDE, GENERATED_SIDE, seed)
        .expect("a 16 x 16 maze is within the generator's sides")
}

impl MicromouseGuiApp {
    /// Opens the maze `id` gives, a new run in it.
    pub(crate) fn open_maze_id(&mut self, id: MazeId) {
        self.maze = id.maze();
        self.selected_maze_idx = usize::MAX;
        self.maze_ids.refused = None;
        self.rebuild_simulation(false);
    }

    /// Opens a maze of a random seed.
    pub(crate) fn random_maze(&mut self) {
        self.open_maze_id(generated(random_seed()));
    }

    /// Opens the maze of the next seed in order: 1 first.
    pub(crate) fn next_maze(&mut self) {
        let seed = self.maze_ids.next_seed;
        self.maze_ids.next_seed = seed.saturating_add(1);
        self.open_maze_id(generated(seed));
    }

    /// Opens the maze of the id typed, or says why it is refused.
    pub(crate) fn open_typed_maze_id(&mut self) {
        match self.maze_ids.typed.parse::<MazeId>() {
            Ok(id) => self.open_maze_id(id),
            Err(e) => self.maze_ids.refused = Some(e),
        }
    }

    /// The maze's id in a field that opens a maze by an id typed or pasted in, with Copy and Open.
    pub(crate) fn maze_id_row(&mut self, ui: &mut egui::Ui) {
        // the field shows the maze's id each time the maze changes
        if self.maze_ids.shown != self.maze.id {
            self.maze_ids.shown = self.maze.id;
            self.maze_ids.typed = self.maze.id.map(|id| id.to_string()).unwrap_or_default();
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Id").small().color(C.ink3));
            let field = ui
                .add(
                    egui::TextEdit::singleline(&mut self.maze_ids.typed)
                        .hint_text(format!("g{GENERATOR}-16x16-2026"))
                        .desired_width(130.0),
                )
                .on_hover_text("The maze's id; type or paste one to open its maze");
            if field.changed() {
                self.maze_ids.refused = None;
            }
            let entered = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            let id = self.maze.id.map(|id| id.to_string());
            let copy = ui
                .add_enabled(id.is_some(), egui::Button::new("Copy"))
                .on_disabled_hover_text(
                    "This maze has no id: it comes from a file or its walls were edited. Random and Next make mazes with ids.",
                );
            if let Some(id) = id
                && copy.on_hover_text("Copy the maze's id to share it").clicked()
            {
                ui.ctx().copy_text(id);
            }
            let typed = !self.maze_ids.typed.trim().is_empty();
            let open = ui
                .add_enabled(typed, egui::Button::new("Open"))
                .on_disabled_hover_text("Type or paste a maze id first")
                .on_hover_text("Open the maze of the id in the field");
            if typed && (entered || open.clicked()) {
                self.open_typed_maze_id();
            }
        });
        if let Some(e) = &self.maze_ids.refused {
            ui.label(RichText::new(e.to_string()).small().color(C.error));
        }
    }
}
