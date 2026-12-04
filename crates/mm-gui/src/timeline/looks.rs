//! How the timeline shows the tape's tracks: each series with its channels' names and unit, the heading wrapping at
//! ±π; the solver's phase and the cells entered by name instead of their bytes.

use eventfull_view::Texts;
use eventfull_view::decode::{Decoder, Decoders, ItemType, Tooltip};
use eventfull_view::series::{SeriesLook, Wrap};
use mm_api::{Cell, Phase};
use std::collections::BTreeMap;
use std::sync::Arc;
use ww_api::prelude::DeserializeShrinkWrap;

/// The crate the contract's types are recorded under.
const CONTRACT_CRATE: &str = "mm_api";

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
}
