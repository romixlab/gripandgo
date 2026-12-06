//! How the timeline shows the tape's tracks: each series with its channels' names and unit, the heading wrapping at
//! ±π; the solver's phase, the cells entered, the drive mode and the end of the run by name instead of their bytes.
//! The maze, the robot, the CAD model and the summary show by the fields eventfull reads from the run's bundle, each
//! quantity with the unit its `exact_units` definition there gives.

use eventfull_store::Tracks;
use eventfull_view::LayoutOwned;
use eventfull_view::Texts;
use eventfull_view::decode::{Decoder, Decoders, ItemType, Tooltip};
use eventfull_view::icons::{AngleIcon, IconKey, LaneForm, PointIcon, StateIcon};
use eventfull_view::series::{SeriesLook, Wrap};
use mm_api::{Cell, Phase};
use mm_core::maze::Maze;
use mm_core::record::{DriveMode, RunEnd};
use std::collections::BTreeMap;
use std::sync::Arc;
use ww_api::prelude::DeserializeShrinkWrap;

/// The crate the contract's types are recorded under.
const CONTRACT_CRATE: &str = "mm_api";
/// The crate the run records are recorded under.
const RECORDS_CRATE: &str = "mm-core";

/// Series tracks whose values are angles that wrap at ±π.
const HEADINGS: [&str; 1] = [HEADING];

/// The track of the robot's position, drawn as icons of its pose on the maze's outline.
const POSITION: &str = "physics.position";
/// The track of the robot's heading, an angle in radians.
const HEADING: &str = "physics.heading";
/// The state track of the command's drive mode.
const DRIVE_MODE: &str = "drive.mode";

/// The lanes that start drawn as icons and data (eventfull's TL-186): the heading, the pose and the drive mode.
const PAIRED: [&str; 3] = [HEADING, POSITION, DRIVE_MODE];

/// Sets each lane of [`PAIRED`] listed in `tracks` to draw as icons and data, unless `layout` has its lane already:
/// a lane the person set keeps its form. True once every lane of [`PAIRED`] was listed.
pub(crate) fn pair_by_default(tracks: &Tracks, layout: &mut LayoutOwned) -> bool {
    let mut listed = 0;
    for label in PAIRED {
        let Some(id) = tracks.facts().find(|f| f.label == label).map(|f| f.id) else {
            continue;
        };
        listed += 1;
        if layout.lane(id).is_none() {
            layout.lane_mut(id).form = LaneForm::IconsAndData;
        }
    }
    listed == PAIRED.len()
}

/// The outline of `maze` in metres, x from 0 to its width and y from 0 to its height as the maze view draws it: the
/// box a pose icon spans.
pub(crate) fn maze_bounds(maze: &Maze) -> [f64; 4] {
    let cell = f64::from(maze.cell_size_m);
    [
        0.0,
        f64::from(maze.width) * cell,
        0.0,
        f64::from(maze.height) * cell,
    ]
}

/// The looks of the tape's series tracks, the decoders of its contract items and the icons of its lanes drawn as
/// icons (eventfull's TL-162): the heading as a needle, the pose in a box of `bounds` ([`maze_bounds`]), the drive mode
/// as its state.
pub(crate) fn tape_decoders(bounds: [f64; 4]) -> Decoders {
    let looks: BTreeMap<String, Arc<SeriesLook>> = mm_tape::series_tracks()
        .into_iter()
        .map(|info| {
            let wrap = HEADINGS
                .contains(&info.label.as_str())
                .then_some(Wrap::PlusMinusPi);
            let look = SeriesLook {
                names: info.channels.iter().map(|&n| n.to_owned()).collect(),
                unit: info.symbol.to_owned(),
                wrap,
                ..SeriesLook::default()
            };
            (info.label, Arc::new(look))
        })
        .chain(sound_looks())
        .collect();
    let mut decoders = Decoders::default();
    decoders.set_series_looks(Arc::new(move |label: &str| looks.get(label).cloned()));
    decoders.register(
        ItemType::new(CONTRACT_CRATE, "Phase"),
        Arc::new(PhaseDecoder),
    );
    decoders.register(ItemType::new(CONTRACT_CRATE, "Cell"), Arc::new(CellDecoder));
    let record = |path| ItemType::new(RECORDS_CRATE, path);
    decoders.register(record("record::DriveMode"), Arc::new(DriveModeDecoder));
    decoders.register(record("record::RunEnd"), Arc::new(RunEndDecoder));
    // every other typed item by its fields, from the bundles a run carries
    for bundle in [mm_tape::CONTRACT_BUNDLE, mm_tape::RECORDS_BUNDLE] {
        decoders
            .add_bundle(bundle)
            .expect("mm-tape's build script encodes its bundles");
    }
    let label = |l: &str| IconKey::Label(l.to_owned());
    decoders.register_icons(label(HEADING), Arc::new(AngleIcon::default()));
    let pose = PointIcon::pose_of(label(HEADING)).with_bounds(bounds);
    decoders.register_icons(label(POSITION), Arc::new(pose));
    decoders.register_icons(label(DRIVE_MODE), Arc::new(StateIcon));
    decoders
}

/// The solver's phase by name.
struct PhaseDecoder;

/// The name of `phase`, long and short, and its colour category.
fn phase_names(phase: Phase) -> (&'static str, &'static str, u8) {
    match phase {
        Phase::Idle => ("Idle", "Idle", 0),
        Phase::Exploring => ("Exploring", "Expl", 1),
        Phase::Returning => ("Returning", "Ret", 2),
        Phase::SpeedRun => ("Speed run", "Run", 3),
        Phase::Done => ("Done", "Done", 4),
        // a phase a newer solver contract added
        Phase::Unknown(_) => ("Unknown phase", "?", 5),
    }
}

impl Decoder for PhaseDecoder {
    fn labels(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Texts) {
        if let Ok(phase) = Phase::from_ww_bytes(payload) {
            let (long, short, _) = phase_names(phase);
            out.list_str(long);
            out.list_str(short);
        }
    }

    fn category(&self, payload: &[u8], _flags: u32) -> Option<u8> {
        Phase::from_ww_bytes(payload).ok().map(|p| phase_names(p).2)
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Tooltip) {
        if let Ok(phase) = Phase::from_ww_bytes(payload) {
            out.line("phase", format_args!("{}", phase_names(phase).0));
        }
    }
}

/// A cell as its column and row.
struct CellDecoder;

impl Decoder for CellDecoder {
    fn labels(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Texts) {
        if let Ok(cell) = Cell::from_ww_bytes(payload) {
            out.list_fmt(format_args!("({}, {})", cell.col, cell.row));
            out.list_fmt(format_args!("{},{}", cell.col, cell.row));
        }
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Tooltip) {
        if let Ok(cell) = Cell::from_ww_bytes(payload) {
            out.line("column", format_args!("{}", cell.col));
            out.line("row", format_args!("{}", cell.row));
        }
    }
}

/// The drive mode by name.
struct DriveModeDecoder;

/// The name of `mode`, long and short, and its colour category.
fn mode_names(mode: DriveMode) -> (&'static str, &'static str, u8) {
    match mode {
        DriveMode::Vector => ("Vector", "Vec", 0),
        DriveMode::Twist => ("Twist", "Tw", 1),
        DriveMode::Wheels => ("Wheels", "Wh", 2),
        DriveMode::Stop => ("Stop", "Stop", 3),
        // a mode a newer solver contract added
        DriveMode::Unknown(_) => ("Unknown mode", "?", 4),
    }
}

impl Decoder for DriveModeDecoder {
    fn labels(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Texts) {
        if let Ok(mode) = DriveMode::from_ww_bytes(payload) {
            let (long, short, _) = mode_names(mode);
            out.list_str(long);
            out.list_str(short);
        }
    }

    fn category(&self, payload: &[u8], _flags: u32) -> Option<u8> {
        DriveMode::from_ww_bytes(payload)
            .ok()
            .map(|m| mode_names(m).2)
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Tooltip) {
        if let Ok(mode) = DriveMode::from_ww_bytes(payload) {
            out.line("drive mode", format_args!("{}", mode_names(mode).0));
        }
    }
}

/// Why the run ended, by name.
struct RunEndDecoder;

/// Why the run ended, in words.
fn run_end(end: RunEnd) -> &'static str {
    match end {
        RunEnd::SolverStopped => "the solver stopped",
        RunEnd::TimeLimit => "the time limit",
        RunEnd::Stopped => "stopped before its end",
        RunEnd::Unknown(_) => "unknown",
    }
}

impl Decoder for RunEndDecoder {
    fn labels(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Texts) {
        if let Ok(end) = RunEnd::from_ww_bytes(payload) {
            out.list_str(run_end(end));
            out.list_str("End");
        }
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Tooltip) {
        if let Ok(end) = RunEnd::from_ww_bytes(payload) {
            out.line("ended by", format_args!("{}", run_end(end)));
        }
    }
}

/// The looks of a run's kept sound: the mix and each part, one channel named after it.
fn sound_looks() -> impl Iterator<Item = (String, Arc<SeriesLook>)> {
    std::iter::once(mm_sound::KEPT_MIX)
        .chain(mm_sound::KEPT_PARTS)
        .map(|path| {
            let look = SeriesLook {
                names: vec![path[1].to_owned()],
                ..SeriesLook::default()
            };
            (path.join("."), Arc::new(look))
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use ww_api::prelude::SerializeShrinkWrapOwned;

    /// A maze outline one metre square.
    const SQUARE_M: [f64; 4] = [0.0, 1.0, 0.0, 1.0];

    #[test]
    fn the_heading_wraps_and_every_series_has_its_unit() {
        let decoders = tape_decoders(SQUARE_M);
        let heading = decoders.series_look("physics.heading").expect("a look");
        assert_eq!(
            (heading.unit.as_str(), heading.wrap),
            ("rad", Some(Wrap::PlusMinusPi))
        );
        let speed = decoders.series_look("physics.velocity").expect("a look");
        assert_eq!(speed.unit, "m/s");
        assert_eq!(speed.names, ["forward", "lateral"]);
        let ranges = decoders.series_look("sensors.ranges").expect("a look");
        assert_eq!((ranges.unit.as_str(), ranges.wrap), ("m", None));
        let lateral = decoders.series_look("physics.lateral_g").expect("a look");
        assert_eq!(lateral.unit, "g_n", "standard gravities");
        let command = decoders.series_look("command.speed").expect("a look");
        assert_eq!(command.unit, "m/s", "the contract's µm/s as its base unit");
        assert_eq!(
            decoders.series_look("solver.phase"),
            None,
            "an events track"
        );
    }

    #[test]
    fn the_phase_and_cells_read_by_name() {
        let decoders = tape_decoders(SQUARE_M);
        let mut texts = Texts::default();
        let phase = Phase::SpeedRun.to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(CONTRACT_CRATE, "Phase");
        let start = texts.list_start();
        decoders.for_type(Some(&ty)).labels(&phase, 0, &mut texts);
        let labels: Vec<&str> = texts.list(texts.list_since(start)).collect();
        assert_eq!(labels, ["Speed run", "Run"]);

        texts.clear();
        let cell = Cell { col: 3, row: 12 }.to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(CONTRACT_CRATE, "Cell");
        let start = texts.list_start();
        decoders.for_type(Some(&ty)).labels(&cell, 0, &mut texts);
        let labels: Vec<&str> = texts.list(texts.list_since(start)).collect();
        assert_eq!(labels, ["(3, 12)", "3,12"]);
    }

    #[test]
    fn the_drive_mode_reads_by_name() {
        let decoders = tape_decoders(SQUARE_M);
        let mut texts = Texts::default();
        let mode = DriveMode::Twist.to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(RECORDS_CRATE, "record::DriveMode");
        let start = texts.list_start();
        decoders.for_type(Some(&ty)).labels(&mode, 0, &mut texts);
        let labels: Vec<&str> = texts.list(texts.list_since(start)).collect();
        assert_eq!(labels, ["Twist", "Tw"]);
    }
}
