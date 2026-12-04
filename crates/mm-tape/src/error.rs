//! Why a recording failed.

use std::path::PathBuf;

use eventfull_store::StoreError;
use eventfull_time::ClockError;
use mm_core::contract::ConvertError;

/// Why a run could not be recorded.
#[derive(Debug)]
pub enum TapeError {
    /// A file or folder is at the project's path already.
    Exists(PathBuf),
    /// The store refused a call.
    Store(StoreError),
    /// The run's clock.
    Clock(ClockError),
    /// The run's setup does not fit the solver contract, whose `Config` its record holds.
    Convert(ConvertError),
    /// A value did not encode as JSON.
    Json(serde_json::Error),
    /// A contract value did not encode.
    Encode(ww_api::shrink_wrap::Error),
    /// The physics rate is no whole number of steps a second, so its period has no exact tick count.
    PhysicsRate(f32),
    /// A series period past what the clock's ticks hold.
    Period { physics_hz: u64, steps: u64 },
    /// The session stepped before the recording began: steps taken.
    Started(u64),
    /// A solver tick off the step period's grid.
    OffGrid { tick: u64, step: u64 },
    /// A cell past the contract's 255 columns or rows.
    Cell((u32, u32)),
    /// The project was to close while another handle to its store, such as a timeline's, was held.
    Shared,
}

impl std::fmt::Display for TapeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Exists(path) => write!(f, "{} exists already", path.display()),
            Self::Store(_) => f.write_str("the eventfull store refused a write"),
            Self::Clock(_) => f.write_str("the run's clock was refused"),
            Self::Convert(_) => f.write_str("the run's setup does not fit the solver contract"),
            Self::Json(_) => f.write_str("a value did not encode as JSON"),
            Self::Encode(e) => write!(f, "a contract value did not encode: {e:?}"),
            Self::PhysicsRate(hz) => write!(
                f,
                "the physics rate {hz} Hz is no whole number of steps a second"
            ),
            Self::Period { physics_hz, steps } => write!(
                f,
                "a period of {steps} steps at {physics_hz} Hz does not fit the clock"
            ),
            Self::Started(steps) => write!(
                f,
                "the session took {steps} physics steps before the recording began"
            ),
            Self::OffGrid { tick, step } => write!(
                f,
                "solver tick {tick} came after physics step {step}, off the step period"
            ),
            Self::Cell((col, row)) => write!(f, "cell ({col}, {row}) is past 255"),
            Self::Shared => f.write_str("another handle to the project's store is still held"),
        }
    }
}

impl std::error::Error for TapeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Store(e) => Some(e),
            Self::Clock(e) => Some(e),
            Self::Convert(e) => Some(e),
            Self::Json(e) => Some(e),
            Self::Exists(_)
            | Self::Encode(_)
            | Self::PhysicsRate(_)
            | Self::Period { .. }
            | Self::Started(_)
            | Self::OffGrid { .. }
            | Self::Cell(_)
            | Self::Shared => None,
        }
    }
}

impl From<StoreError> for TapeError {
    fn from(e: StoreError) -> Self {
        Self::Store(e)
    }
}

impl From<ClockError> for TapeError {
    fn from(e: ClockError) -> Self {
        Self::Clock(e)
    }
}

impl From<ConvertError> for TapeError {
    fn from(e: ConvertError) -> Self {
        Self::Convert(e)
    }
}

impl From<serde_json::Error> for TapeError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}

impl From<ww_api::shrink_wrap::Error> for TapeError {
    fn from(e: ww_api::shrink_wrap::Error) -> Self {
        Self::Encode(e)
    }
}
