//! The recorder's tracks: their identities, definitions and the channels of each series.
//!
//! Every track's key comes from its name path under the API root [`API_ROOT`], with no dimensions, so a track has the
//! same [`TrackId`](eventfull_core::TrackId) in every run and the runs of a sweep line up.

use eventfull_core::{ColourFamily, ColourHint, Ends, EventsDef};
use mm_api::{Command, SensorFrame};
use mm_core::physics::PhysicsState;
use units::{scale_of, unit_of};
use ww_api::prelude::UNib32;
use ww_api::ww_version::{VersionOwned, WireVersion};
use ww_tape::summary::{SeriesStats, SeriesSummarySpec};
use ww_tape::{
    ClockNum, ForeignOwned, FullVersionOwned, GridDefOwned, ItemsOwned, Magnitude, Ratio64, Sample,
    Segment, SeriesValue, TrackDefOwned, TrackKindOwned, TrackNum, TrackRepeat, TypeRefOwned,
};

/// The name the track keys and the clock key hash: `ww_tape::api_root_id` of it.
pub const API_ROOT: &str = "gripandgo";

/// A level-0 summary node holds 2^this samples.
const SUMMARY_BASE_SHIFT: u8 = 6;

/// Flag of a wall contact span: an error.
pub const FLAG_WALL_CONTACT: u32 = 1 << 0;
/// Flag of a slipping span: a warning.
pub const FLAG_SLIPPING: u32 = 1 << 1;

/// The key of the track at `path`, under [`API_ROOT`].
fn key(path: &[&str]) -> ww_tape::TrackKey {
    let segments: Vec<Segment<'_>> = path.iter().map(|s| Segment::Name(s)).collect();
    ww_tape::track_key(ww_tape::api_root_id(API_ROOT), &segments)
}

/// A track of number `number` on clock `clock` at `path`, holding `items` as `kind` says.
fn track(
    (number, clock): (u32, u32),
    path: &[&str],
    items: ItemsOwned,
    (repeat, kind): (TrackRepeat, TrackKindOwned),
) -> TrackDefOwned {
    TrackDefOwned {
        number: TrackNum::new(number),
        key: key(path),
        clock: ClockNum::new(clock),
        dimensions: Vec::new(),
        items,
        label: path.join("."),
        repeat,
        kind,
        owner: [0; 32],
        relations: Vec::new(),
        defined_twice: false,
    }
}

/// A series of `channels` values of `T` at `path`, a sample every `period` ticks, each value of type `unit` and each
/// stored number worth `scale` of the unit's SI base unit.
pub(crate) fn series_def<T: SeriesValue>(
    (number, clock): (u32, u32),
    path: &[&str],
    channels: u32,
    (period, unit, scale): (Ratio64, Option<TypeRefOwned>, Magnitude),
) -> TrackDefOwned {
    let grid = GridDefOwned {
        channels: UNib32(channels),
        period,
        scale,
        // ww_tape keeps no summaries of a series of bits
        summaries: (T::ELEMENT != <bool as SeriesValue>::ELEMENT).then(|| SeriesSummarySpec {
            base_shift: SUMMARY_BASE_SHIFT,
            stats: SeriesStats::all(T::ELEMENT),
            clip: None,
        }),
        media: None,
        axes: Vec::new(),
    };
    let items = ItemsOwned::Numbers {
        element: T::ELEMENT,
        unit,
    };
    track(
        (number, clock),
        path,
        items,
        (TrackRepeat::Stream, TrackKindOwned::Series(grid)),
    )
}

/// The solver contract's API bundle (`mm_api`), every definition in-line.
pub const CONTRACT_BUNDLE: &[u8] = mm_api::SOURCE_BUNDLE;
/// The `ApiHash` of [`CONTRACT_BUNDLE`], as the contract items' types name it.
pub const CONTRACT_BUNDLE_HASH: [u8; 8] = mm_api::SOURCE_API_HASH;
/// The run records' API bundle (`mm-core`'s `record` module), every definition in-line.
pub const RECORDS_BUNDLE: &[u8] = mm_core::SOURCE_BUNDLE;
/// The `ApiHash` of [`RECORDS_BUNDLE`], as the record items' types name it.
pub const RECORDS_BUNDLE_HASH: [u8; 8] = mm_core::SOURCE_API_HASH;

/// The wire versions a run's typed tracks state, by crate: what `[package.metadata.wire_weaver]` declares for the
/// solver contract and for the run records, [`Self::BUILT`], but in a test of a reader.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Wires {
    pub contract: Option<WireVersion>,
    pub records: Option<WireVersion>,
}

impl Wires {
    /// The wire versions of this build's crates.
    pub(crate) const BUILT: Self = Self {
        contract: mm_api::SOURCE_WIRE,
        records: mm_core::SOURCE_WIRE,
    };

    /// The wire version this build reads the types of crate `krate` at; None for a crate whose types it does not
    /// read.
    pub(crate) fn read(krate: &str) -> Option<WireVersion> {
        match krate {
            CONTRACT_CRATE => Self::BUILT.contract,
            RECORDS_CRATE => Self::BUILT.records,
            _ => None,
        }
    }
}

/// The colour a viewer gives the lane of the track at `path` (TL-161): its family, keyed by the track's label, so a
/// lane keeps its shade in every run; None for the setup, the cells and the end of the run.
pub(crate) fn colour(path: &[&str]) -> Option<ColourHint> {
    let family = match path {
        ["physics", "flags"] | ["events", ..] => ColourFamily::Faults,
        ["physics", ..] => ColourFamily::Motion,
        ["sensors", ..] => ColourFamily::Sensors,
        ["command", ..] => ColourFamily::Commands,
        ["solver", "phase" | "status"] | ["drive", "mode"] => ColourFamily::States,
        _ => return None,
    };
    Some(ColourHint::named(family, &path.join(".")))
}

/// The crate of the solver contract's types, as a type reference names it.
pub(crate) const CONTRACT_CRATE: &str = "mm_api";
/// The crate of the run records' types, as a type reference names it.
pub(crate) const RECORDS_CRATE: &str = "mm-core";

/// The API bundles a run carries, as (`ApiHash`, bytes).
pub(crate) fn bundles() -> Vec<(Vec<u8>, Vec<u8>)> {
    vec![
        (CONTRACT_BUNDLE_HASH.to_vec(), CONTRACT_BUNDLE.to_vec()),
        (RECORDS_BUNDLE_HASH.to_vec(), RECORDS_BUNDLE.to_vec()),
    ]
}

/// What the items of an events track are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Payload {
    /// A value of the solver contract's type of this name, in its `shrink_wrap` encoding.
    Contract(&'static str),
    /// A value of the run records' type at this path in `mm-core`, in its `shrink_wrap` encoding.
    Record(&'static str),
    /// UTF-8 text.
    Text,
    /// Nothing: the item's time and flags say it all.
    Empty,
}

/// How an events track's items stand in time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Shape {
    /// Each item is the track's state from its time on.
    State,
    /// Instants.
    Instants,
    /// Spans with flags.
    FlaggedSpans,
}

/// An events track at `path` of `payload` items, typed ones stating the wire versions `wires`, shaped as `shape` says.
pub(crate) fn events_def(
    (number, clock): (u32, u32),
    path: &[&str],
    (payload, wires): (Payload, Wires),
    shape: Shape,
) -> TrackDefOwned {
    let items = match payload {
        Payload::Contract(name) => ItemsOwned::ShrinkWrap(contract_type(name, wires.contract)),
        Payload::Text => ItemsOwned::Foreign(ForeignOwned {
            name: String::new(),
            media_type: "text/plain; charset=utf-8".to_owned(),
            version: String::new(),
            schema: Vec::new(),
        }),
        Payload::Record(path) => ItemsOwned::ShrinkWrap(record_type(path, wires.records)),
        Payload::Empty => ItemsOwned::RawBytes,
    };
    let (repeat, def) = match shape {
        Shape::State => (TrackRepeat::STATE, EventsDef::INSTANTS),
        Shape::Instants => (TrackRepeat::Stream, EventsDef::INSTANTS),
        Shape::FlaggedSpans => (
            TrackRepeat::Stream,
            EventsDef {
                ends: Ends::Spans,
                flags: true,
            },
        ),
    };
    track(
        (number, clock),
        path,
        items,
        (repeat, TrackKindOwned::Events(def)),
    )
}

/// This crate's version, which is the workspace's and so `mm_api`'s.
pub(crate) fn workspace_version(krate: &str) -> FullVersionOwned {
    let part = |s: &str| {
        s.parse::<u32>()
            .expect("Cargo sets each version part to a number")
    };
    FullVersionOwned::new(
        krate.to_owned(),
        VersionOwned::new(
            part(env!("CARGO_PKG_VERSION_MAJOR")),
            part(env!("CARGO_PKG_VERSION_MINOR")),
            part(env!("CARGO_PKG_VERSION_PATCH")),
        ),
    )
}

/// The solver contract's type `name`, its crate on wire `wire`.
pub(crate) fn contract_type(name: &str, wire: Option<WireVersion>) -> TypeRefOwned {
    TypeRefOwned {
        bundle: CONTRACT_BUNDLE_HASH.to_vec(),
        krate: workspace_version(CONTRACT_CRATE),
        path: name.to_owned(),
        wire,
    }
}

/// The run records' type at `path` in `mm-core`, its crate on wire `wire`.
fn record_type(path: &str, wire: Option<WireVersion>) -> TypeRefOwned {
    TypeRefOwned {
        bundle: RECORDS_BUNDLE_HASH.to_vec(),
        krate: workspace_version(RECORDS_CRATE),
        path: path.to_owned(),
        wire,
    }
}

/// One series track: its name path, the unit of its values and how each channel is read from a source `S`.
pub(crate) struct SeriesTable<S: 'static, T: 'static> {
    pub path: &'static [&'static str],
    /// The `exact_units` type of a value; None for a plain number or a flag.
    pub unit: Option<fn() -> TypeRefOwned>,
    /// What one stored number is worth in [`Self::symbol`]'s unit: the scale of the value's type, 10^-6 for the
    /// contract's micrometres. The stored numbers are the type's own.
    pub scale: Magnitude,
    /// The symbol of the SI base unit the values are in once scaled, as a viewer writes it after a value with an SI
    /// prefix of its own: "m/s", not "µm/s". Empty for a plain number or a flag.
    pub symbol: &'static str,
    pub channels: &'static [Channel<S, T>],
}

/// A series track as the recorder writes it, for a viewer to label its lanes.
#[derive(Debug, Clone, PartialEq)]
pub struct SeriesInfo {
    /// The track's label: its name path, dots between.
    pub label: String,
    /// Its channels' names, in order.
    pub channels: Vec<&'static str>,
    /// What one stored number is worth in [`Self::symbol`]'s unit, as the track's grid says.
    pub scale: Magnitude,
    /// The symbol of its values' SI base unit, without a prefix; empty for plain numbers and flags.
    pub symbol: &'static str,
}

/// Every series track a run holds, in the order the recorder adds them.
pub fn series_tracks() -> Vec<SeriesInfo> {
    fn infos<S, T>(tables: &[SeriesTable<S, T>]) -> impl Iterator<Item = SeriesInfo> + '_ {
        tables.iter().map(|t| SeriesInfo {
            label: t.path.join("."),
            channels: t.channels.iter().map(|(name, _)| *name).collect(),
            scale: t.scale,
            symbol: t.symbol,
        })
    }
    infos(PHYSICS)
        .chain(infos(PHYSICS_FLAGS))
        .chain(infos(SENSORS))
        .chain(infos(SENSOR_FLAGS))
        .chain(infos(SENSOR_CELL))
        .chain(infos(COMMAND))
        .collect()
}

/// A channel of a series: its name and how its value is read from a source `S`.
pub(crate) type Channel<S, T> = (&'static str, fn(&S) -> T);

/// The physics after each step: f32 in SI units, at the physics rate.
pub(crate) const PHYSICS: &[SeriesTable<PhysicsState, f32>] = {
    use mm_core::quantity::{
        Acceleration, Angle, Degrees, Gravities, Length, MaybeNan, PathLength, Position, Ratio,
        Speed, YawRate,
    };
    &[
        SeriesTable {
            path: &["physics", "position"],
            unit: Some(unit_of::<Position<MaybeNan>>),
            scale: scale_of::<Position<MaybeNan>>(),
            symbol: "m",
            channels: &[("x", |s| s.x.raw()), ("y", |s| s.y.raw())],
        },
        SeriesTable {
            path: &["physics", "heading"],
            unit: Some(unit_of::<Angle<MaybeNan>>),
            scale: scale_of::<Angle<MaybeNan>>(),
            symbol: "rad",
            channels: &[("yaw", |s| s.yaw.get())],
        },
        SeriesTable {
            path: &["physics", "velocity"],
            unit: Some(unit_of::<Speed<MaybeNan>>),
            scale: scale_of::<Speed<MaybeNan>>(),
            symbol: "m/s",
            channels: &[("forward", |s| s.vx.get()), ("lateral", |s| s.vy.get())],
        },
        SeriesTable {
            path: &["physics", "yaw_rate"],
            unit: Some(unit_of::<YawRate<MaybeNan>>),
            scale: scale_of::<YawRate<MaybeNan>>(),
            symbol: "rad/s",
            channels: &[("yaw_rate", |s| s.omega.get())],
        },
        SeriesTable {
            path: &["physics", "acceleration"],
            unit: Some(unit_of::<Acceleration<MaybeNan>>),
            scale: scale_of::<Acceleration<MaybeNan>>(),
            symbol: "m/s²",
            channels: &[("forward", |s| s.ax.get()), ("lateral", |s| s.ay.get())],
        },
        SeriesTable {
            path: &["physics", "wheel_travel"],
            unit: Some(unit_of::<Length<PathLength, MaybeNan>>),
            scale: scale_of::<Length<PathLength, MaybeNan>>(),
            symbol: "m",
            channels: &[
                ("left", |s| s.encoder_left.get()),
                ("right", |s| s.encoder_right.get()),
            ],
        },
        SeriesTable {
            path: &["physics", "traction_use"],
            unit: Some(unit_of::<Ratio<MaybeNan>>),
            scale: scale_of::<Ratio<MaybeNan>>(),
            symbol: "",
            channels: &[("traction_use", |s| s.traction_utilization.get())],
        },
        SeriesTable {
            path: &["physics", "lateral_g"],
            unit: Some(unit_of::<Gravities<MaybeNan>>),
            scale: scale_of::<Gravities<MaybeNan>>(),
            symbol: "g_n",
            channels: &[("lateral_g", |s| s.lateral_g.get())],
        },
        SeriesTable {
            path: &["physics", "slip_angle"],
            unit: Some(unit_of::<Degrees<MaybeNan>>),
            scale: scale_of::<Degrees<MaybeNan>>(),
            symbol: "°",
            channels: &[("slip_angle", |s| s.slip_angle.get())],
        },
    ]
};

/// The physics' flags after each step, at the physics rate.
pub(crate) const PHYSICS_FLAGS: &[SeriesTable<PhysicsState, bool>] = &[SeriesTable {
    path: &["physics", "flags"],
    unit: None,
    scale: Magnitude::ONE,
    symbol: "",
    channels: &[
        ("slipping", |s| s.is_slipping),
        ("wall_contact", |s| s.wall_contact),
    ],
}];

/// The sensor frame's quantities, as the solver got them: the contract's integers, at the step period.
pub(crate) const SENSORS: &[SeriesTable<SensorFrame, i32>] = {
    use mm_api::{Acceleration, Angle, Distance, Length, PathLength, Position, Speed, YawRate};
    &[
        SeriesTable {
            path: &["sensors", "ranges"],
            unit: Some(unit_of::<Length<Distance>>),
            scale: scale_of::<Length<Distance>>(),
            symbol: "m",
            channels: &[
                ("front", |f| f.ranges.front.get()),
                ("front_left", |f| f.ranges.front_left.get()),
                ("front_right", |f| f.ranges.front_right.get()),
                ("left", |f| f.ranges.left.get()),
                ("right", |f| f.ranges.right.get()),
            ],
        },
        SeriesTable {
            path: &["sensors", "imu", "yaw"],
            unit: Some(unit_of::<Angle>),
            scale: scale_of::<Angle>(),
            symbol: "rad",
            channels: &[("yaw", |f| f.imu.yaw.get())],
        },
        SeriesTable {
            path: &["sensors", "imu", "yaw_rate"],
            unit: Some(unit_of::<YawRate>),
            scale: scale_of::<YawRate>(),
            symbol: "rad/s",
            channels: &[("yaw_rate", |f| f.imu.yaw_rate.get())],
        },
        SeriesTable {
            path: &["sensors", "imu", "acceleration"],
            unit: Some(unit_of::<Acceleration>),
            scale: scale_of::<Acceleration>(),
            symbol: "m/s²",
            channels: &[
                ("forward", |f| f.imu.accel_long.get()),
                ("lateral", |f| f.imu.accel_lat.get()),
            ],
        },
        SeriesTable {
            path: &["sensors", "odometry", "travel"],
            unit: Some(unit_of::<Length<PathLength>>),
            scale: scale_of::<Length<PathLength>>(),
            symbol: "m",
            channels: &[
                ("left", |f| f.odometry.left.get()),
                ("right", |f| f.odometry.right.get()),
            ],
        },
        SeriesTable {
            path: &["sensors", "odometry", "velocity"],
            unit: Some(unit_of::<Speed>),
            scale: scale_of::<Speed>(),
            symbol: "m/s",
            channels: &[
                ("forward", |f| f.odometry.forward_speed.get()),
                ("lateral", |f| f.odometry.lateral_speed.get()),
            ],
        },
        SeriesTable {
            path: &["sensors", "odometry", "position"],
            unit: Some(unit_of::<Position>),
            scale: scale_of::<Position>(),
            symbol: "m",
            channels: &[("x", |f| f.odometry.x.raw()), ("y", |f| f.odometry.y.raw())],
        },
    ]
};

/// The sensor frame's flags, at the step period.
pub(crate) const SENSOR_FLAGS: &[SeriesTable<SensorFrame, bool>] = &[
    SeriesTable {
        path: &["sensors", "walls"],
        unit: None,
        scale: Magnitude::ONE,
        symbol: "",
        channels: &[
            ("front", |f| f.walls.front),
            ("front_left", |f| f.walls.front_left),
            ("front_right", |f| f.walls.front_right),
            ("left", |f| f.walls.left),
            ("right", |f| f.walls.right),
        ],
    },
    SeriesTable {
        path: &["sensors", "state"],
        unit: None,
        scale: Magnitude::ONE,
        symbol: "",
        channels: &[
            ("slipping", |f| f.slipping),
            ("wall_contact", |f| f.wall_contact),
            ("in_goal", |f| f.in_goal),
        ],
    },
];

/// The sensor frame's cell, at the step period.
pub(crate) const SENSOR_CELL: &[SeriesTable<SensorFrame, u8>] = &[SeriesTable {
    path: &["sensors", "odometry", "cell"],
    unit: None,
    scale: Magnitude::ONE,
    symbol: "",
    channels: &[
        ("col", |f| f.odometry.cell.col),
        ("row", |f| f.odometry.cell.row),
    ],
}];

/// A command's fields, each 0 where its drive mode has none: the drive mode track says which hold.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct CommandFields {
    steer: i32,
    speed: i32,
    yaw_rate: i32,
    left: i32,
    right: i32,
    accel: i32,
}

impl CommandFields {
    /// The fields of `command`.
    pub(crate) fn of(command: &Command) -> Self {
        match *command {
            Command::Vector {
                steer,
                speed,
                accel,
            } => Self {
                steer: steer.get(),
                speed: speed.get(),
                accel: accel.get(),
                ..Self::default()
            },
            Command::Twist {
                speed,
                yaw_rate,
                accel,
            } => Self {
                speed: speed.get(),
                yaw_rate: yaw_rate.get(),
                accel: accel.get(),
                ..Self::default()
            },
            Command::Wheels { left, right, accel } => Self {
                left: left.get(),
                right: right.get(),
                accel: accel.get(),
                ..Self::default()
            },
            Command::Stop | Command::Unknown(_) => Self::default(),
        }
    }
}

/// The solver's command, at the step period.
pub(crate) const COMMAND: &[SeriesTable<CommandFields, i32>] = {
    use mm_api::{Acceleration, Angle, Speed, YawRate};
    &[
        SeriesTable {
            path: &["command", "steer"],
            unit: Some(unit_of::<Angle>),
            scale: scale_of::<Angle>(),
            symbol: "rad",
            channels: &[("steer", |c| c.steer)],
        },
        SeriesTable {
            path: &["command", "speed"],
            unit: Some(unit_of::<Speed>),
            scale: scale_of::<Speed>(),
            symbol: "m/s",
            channels: &[("speed", |c| c.speed)],
        },
        SeriesTable {
            path: &["command", "yaw_rate"],
            unit: Some(unit_of::<YawRate>),
            scale: scale_of::<YawRate>(),
            symbol: "rad/s",
            channels: &[("yaw_rate", |c| c.yaw_rate)],
        },
        SeriesTable {
            path: &["command", "wheels"],
            unit: Some(unit_of::<Speed>),
            scale: scale_of::<Speed>(),
            symbol: "m/s",
            channels: &[("left", |c| c.left), ("right", |c| c.right)],
        },
        SeriesTable {
            path: &["command", "accel"],
            unit: Some(unit_of::<Acceleration>),
            scale: scale_of::<Acceleration>(),
            symbol: "m/s²",
            channels: &[("accel", |c| c.accel)],
        },
    ]
};

/// An element a series of `T` stores, for the tables' scalars.
pub(crate) trait Scalar: SeriesValue + Sample + Copy + Send + Sync + 'static {}

impl<T: SeriesValue + Sample + Copy + Send + Sync + 'static> Scalar for T {}

/// Units as `exact_units` names its types.
mod units {
    use super::{FullVersionOwned, Magnitude, TypeRefOwned, VersionOwned};
    use exact_units::{Bounds, Fixed, FixedScale, Point, Storage};

    /// A quantity type that stores a fixed scale of its unit.
    pub(crate) trait Scaled {
        /// What one stored number is worth in the unit: its scale marker's.
        const SCALE: Magnitude;
    }

    impl<U, P: FixedScale, R: Storage, B: Bounds<R>> Scaled for Fixed<U, P, R, B> {
        const SCALE: Magnitude = P::SCALE;
    }

    impl<O, F: Scaled> Scaled for Point<O, F> {
        const SCALE: Magnitude = F::SCALE;
    }

    /// What one stored number of `T` is worth in its unit: 10^-6 for `Fixed<Speed, Micro, i32>`.
    pub(crate) const fn scale_of<T: Scaled>() -> Magnitude {
        T::SCALE
    }

    /// The `exact_units` release the quantities come from, as Cargo.lock has it.
    const EXACT_UNITS_VERSION: (u32, u32, u32) = (0, 1, 0);

    /// The unit of a value of `T`: its `exact_units` type as Rust writes it, module paths left out.
    pub(crate) fn unit_of<T>() -> TypeRefOwned {
        let (major, minor, patch) = EXACT_UNITS_VERSION;
        TypeRefOwned {
            bundle: Vec::new(),
            krate: FullVersionOwned::new(
                "exact_units".to_owned(),
                VersionOwned::new(major, minor, patch),
            ),
            path: short_type_name(std::any::type_name::<T>()),
            // a series' unit, whose values the tape does not store as this type: no wire line to state
            wire: None,
        }
    }

    /// `name` with every module path cut: `a::b::C<d::E>` is `C<E>`.
    pub(crate) fn short_type_name(name: &str) -> String {
        let mut out = String::with_capacity(name.len());
        let mut rest = name;
        while let Some(at) = rest.find("::") {
            let (before, after) = rest.split_at(at);
            out.push_str(before);
            // the path segment before `::` is the trailing identifier just written
            let keep = out
                .trim_end_matches(|c: char| c.is_alphanumeric() || c == '_')
                .len();
            out.truncate(keep);
            rest = after.get(2..).unwrap_or_default();
        }
        out.push_str(rest);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::units::{short_type_name, unit_of};

    #[test]
    fn a_unit_is_its_type_without_module_paths() {
        assert_eq!(short_type_name("a::b::C<d::E, f32>"), "C<E, f32>");
        assert_eq!(short_type_name("i32"), "i32");
        let speed = unit_of::<mm_api::Speed>();
        assert_eq!(speed.path, "Fixed<Speed, Micro, i32>");
        assert_eq!(speed.krate.crate_id, "exact_units");
    }
}
