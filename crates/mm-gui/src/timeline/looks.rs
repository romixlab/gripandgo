//! How the timeline shows the tape's tracks: each series with its channels' names and unit, the heading wrapping at
//! ±π; the solver's phase, the cells entered, the drive mode and the end of the run by name instead of their bytes;
//! the run's setup and summary by their fields, each with its unit.

use eventfull_view::Texts;
use eventfull_view::decode::{Decoder, Decoders, ItemType, Tooltip, float};
use eventfull_view::series::{SeriesLook, Wrap};
use mm_api::{Cell, Phase};
use mm_core::record::{CadOwned, DriveMode, Format, MazeOwned, RobotOwned, RunEnd, SummaryOwned};
use std::collections::BTreeMap;
use std::sync::Arc;
use ww_api::prelude::{DeserializeShrinkWrap, DeserializeShrinkWrapOwned};

/// The crate the contract's types are recorded under.
const CONTRACT_CRATE: &str = "mm_api";
/// The crate the run records are recorded under.
const RECORDS_CRATE: &str = "mm-core";

/// Series tracks whose values are angles that wrap at ±π.
const HEADINGS: [&str; 1] = ["physics.heading"];

/// The looks of the tape's series tracks and the decoders of its contract items.
pub(crate) fn tape_decoders() -> Decoders {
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
    decoders.register(record("record::Format"), Arc::new(FormatDecoder));
    decoders.register(record("record::Maze"), Arc::new(Fields(maze_fields)));
    decoders.register(record("record::Robot"), Arc::new(Fields(robot_fields)));
    decoders.register(record("record::Cad"), Arc::new(Fields(cad_fields)));
    decoders.register(record("record::Summary"), Arc::new(Fields(summary_fields)));
    // every other typed item by its fields, from the bundles a run carries
    for bundle in [mm_tape::CONTRACT_BUNDLE, mm_tape::RECORDS_BUNDLE] {
        decoders
            .add_bundle(bundle)
            .expect("mm-tape's build script encodes its bundles");
    }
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

/// The wire versions of a run's types.
struct FormatDecoder;

impl Decoder for FormatDecoder {
    fn labels(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Texts) {
        if let Ok(f) = Format::from_ww_bytes(payload) {
            out.list_fmt(format_args!(
                "contract {}, records {}",
                f.contract, f.records
            ));
            out.list_fmt(format_args!("{}, {}", f.contract, f.records));
        }
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, _digits: u8, out: &mut Tooltip) {
        if let Ok(f) = Format::from_ww_bytes(payload) {
            out.line("contract (mm_api)", format_args!("{}", f.contract));
            out.line("records (mm-core)", format_args!("{}", f.records));
        }
    }
}

/// A run record of type `T` by its fields, each with its unit: its name as the label, the fields in the tooltip.
struct Fields<T>(for<'a> fn(&'a T, u8, &mut Tooltip) -> &'a str);

impl<T: DeserializeShrinkWrapOwned + Send + Sync> Decoder for Fields<T> {
    fn labels(&self, payload: &[u8], _flags: u32, digits: u8, out: &mut Texts) {
        if let Ok(record) = T::from_ww_bytes_owned(payload) {
            let mut scratch = Tooltip::default();
            out.list_str(self.0(&record, digits, &mut scratch));
        }
    }

    fn tooltip(&self, payload: &[u8], _flags: u32, digits: u8, out: &mut Tooltip) {
        if let Ok(record) = T::from_ww_bytes_owned(payload) {
            self.0(&record, digits, out);
        }
    }
}

/// A line of `out`: `name`, `value` to `digits` significant digits and its `unit`.
fn quantity(out: &mut Tooltip, digits: u8, name: &str, (value, unit): (f32, &str)) {
    out.row(name, format_args!("{}", float(value.into(), digits)))
        .unit(unit);
}

/// The maze's fields; its name.
fn maze_fields<'m>(m: &'m MazeOwned, digits: u8, out: &mut Tooltip) -> &'m str {
    out.line("maze", format_args!("{}", m.name));
    out.line("cells", format_args!("{} × {}", m.width, m.height));
    quantity(out, digits, "cell size", (m.cell_size.get(), "m"));
    quantity(out, digits, "wall thickness", (m.wall_thickness.get(), "m"));
    out.line("start", format_args!("({}, {})", m.start.col, m.start.row));
    out.line("goals", format_args!("{}", m.goals.len()));
    &m.name
}

/// The robot profile's fields; its name.
fn robot_fields<'r>(r: &'r RobotOwned, digits: u8, out: &mut Tooltip) -> &'r str {
    out.line("robot", format_args!("{}", r.name));
    out.line(
        "CAD file",
        format_args!("{}", r.cad_file.as_deref().unwrap_or("built in")),
    );
    quantity(out, digits, "mass", (r.mass.get(), "kg"));
    quantity(out, digits, "static friction", (r.mu_static.get(), ""));
    quantity(out, digits, "kinetic friction", (r.mu_kinetic.get(), ""));
    quantity(
        out,
        digits,
        "rolling resistance",
        (r.rolling_resistance.get(), ""),
    );
    quantity(out, digits, "downforce", (r.downforce.get(), "N"));
    quantity(out, digits, "motor force", (r.motor_force_max.get(), "N"));
    quantity(out, digits, "wheel speed", (r.wheel_speed_max.get(), "m/s"));
    &r.name
}

/// The CAD model's fields; its file's name.
fn cad_fields<'c>(c: &'c CadOwned, digits: u8, out: &mut Tooltip) -> &'c str {
    out.line("CAD model", format_args!("{}", c.source_name));
    out.line("triangles", format_args!("{}", c.triangle_count));
    quantity(out, digits, "length", (c.length.get(), "m"));
    quantity(out, digits, "width", (c.width.get(), "m"));
    quantity(out, digits, "height", (c.height.get(), "m"));
    quantity(out, digits, "volume", (c.volume.get(), "m³"));
    quantity(
        out,
        digits,
        "yaw inertia per kg",
        (c.unit_yaw_inertia.get(), "m²"),
    );
    &c.source_name
}

/// The run summary's fields; the solver's name.
fn summary_fields<'s>(s: &'s SummaryOwned, digits: u8, out: &mut Tooltip) -> &'s str {
    out.line("solver", format_args!("{}", s.algorithm_name));
    out.line("goal reached", format_args!("{}", s.goal_reached));
    if let Some(t) = s.first_goal_time {
        quantity(out, digits, "first goal", (t.get(), "s"));
    }
    quantity(out, digits, "time", (s.total_sim_time.get(), "s"));
    quantity(out, digits, "distance", (s.total_distance.get(), "m"));
    quantity(out, digits, "peak speed", (s.peak_speed.get(), "m/s"));
    quantity(out, digits, "peak lateral", (s.peak_lateral_g.get(), "g"));
    quantity(
        out,
        digits,
        "peak slip angle",
        (s.peak_slip_angle.get(), "°"),
    );
    quantity(
        out,
        digits,
        "slipping",
        (s.slip_fraction.get() * 100.0, "%"),
    );
    out.line("wall contacts", format_args!("{}", s.collision_count));
    &s.algorithm_name
}

#[cfg(test)]
mod tests {
    use super::*;
    use ww_api::prelude::SerializeShrinkWrapOwned;

    #[test]
    fn the_heading_wraps_and_every_series_has_its_unit() {
        let decoders = tape_decoders();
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
        let decoders = tape_decoders();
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
    fn the_drive_mode_and_the_summary_read_by_name_and_unit() {
        let decoders = tape_decoders();
        let mut texts = Texts::default();
        let mode = DriveMode::Twist.to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(RECORDS_CRATE, "record::DriveMode");
        let start = texts.list_start();
        decoders.for_type(Some(&ty)).labels(&mode, 0, &mut texts);
        let labels: Vec<&str> = texts.list(texts.list_since(start)).collect();
        assert_eq!(labels, ["Twist", "Tw"]);

        let format = Format::CURRENT.to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(RECORDS_CRATE, "record::Format");
        let start = texts.list_start();
        decoders.for_type(Some(&ty)).labels(&format, 0, &mut texts);
        let labels: Vec<&str> = texts.list(texts.list_since(start)).collect();
        assert_eq!(labels, ["contract w1.1, records w1.1", "w1.1, w1.1"]);

        let maze = mm_core::maze::Maze::empty_enclosed(4, 4);
        let maze = MazeOwned::of(&maze).unwrap().to_ww_bytes_owned().unwrap();
        let ty = ItemType::new(RECORDS_CRATE, "record::Maze");
        let mut tooltip = Tooltip::default();
        decoders.for_type(Some(&ty)).tooltip(&maze, 0, &mut tooltip);
        let lines: Vec<(String, String)> = tooltip
            .items()
            .flat_map(|i| {
                i.lines()
                    .map(|(n, v)| (n.to_owned(), v.to_owned()))
                    .collect::<Vec<_>>()
            })
            .collect();
        assert!(
            lines.contains(&("cell size".to_owned(), "0.18".to_owned())),
            "{lines:?}"
        );
    }
}
