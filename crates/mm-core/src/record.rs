//! The run's setup and outcome as a tape records them: `wire_weaver` types whose fields name their units.
//!
//! A recorded run holds the maze, the robot profile, its CAD model, the solver's settings and the run summary as
//! values of these types, in their `shrink_wrap` encoding, and the drive mode and the end of the run as the enums
//! here. The run carries this crate's API bundle, [`crate::SOURCE_BUNDLE`], made from its source with every
//! definition in-line, so a reader without this crate sees their fields by name. Lengths, masses, speeds and the rest
//! are `exact_units` f32 quantities in SI units, the numbers the simulator computes with; cells are the solver
//! contract's [`Cell`].
//!
//! The types are stored, so they are on a stable wire line, [`crate::SOURCE_WIRE`]: they change only as `wire_weaver`'s evolution
//! rules allow, which mm-tape's evolution test checks against the snapshots in `api_snapshots/`. Each typed track of a
//! run states its crate's wire version, which a reader checks before it reads anything else.
//!
//! Each type converts from the simulator's own value and back, losing nothing a run needs.

use mm_api::Cell;
use ww_api::prelude::*;

use crate::cad::{self, CadModel, ProjectedTri2D};
use crate::contract::ConvertError;
use crate::maze::{self, WALL_EAST, WALL_NORTH, WALL_SOUTH, WALL_WEST};
use crate::maze_id::MazeId;
use crate::physics::RobotProfile;
use crate::quantity::{
    BodyLength, Degrees, Distance, Force, Gravities, Length, Mass, PathLength, Ratio, Speed,
    Thickness, Time, Width,
};
use crate::solver::SettingValue;
use exact_units::prefix::One;
use exact_units::quantities::{Height, Radius};
use exact_units::units::{self as u, Meter};
use exact_units::{Fixed, Unbounded};

/// A length along an axis of the robot's body frame, in metres.
pub type BodyAxis = Fixed<Meter, One, f32>;
/// A volume, in cubic metres.
pub type Volume = Fixed<u::Volume, One, f32>;
/// An area, in square metres: a moment of inertia per unit of mass.
pub type Area = Fixed<u::Area, One, f32>;
/// A rate, in hertz.
pub type Rate = Fixed<u::Hertz, One, f32>;
/// A mass, in grams, as the summary gives it.
pub type Grams = Fixed<u::Gram, One, f32>;

/// The walls around one cell.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Eq, Clone, Copy))]
pub struct CellWalls {
    pub north: bool,
    pub east: bool,
    pub south: bool,
    pub west: bool,
}

/// The maze a run is driven in, walls and all.
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Clone))]
pub struct Maze<'i> {
    pub name: &'i str,
    /// Cells from west to east.
    pub width: u8,
    /// Cells from south to north.
    pub height: u8,
    /// From one post's centre to the next.
    pub cell_size: Length<Distance>,
    /// A wall from one face to the other.
    pub wall_thickness: Length<Thickness>,
    pub start: Cell,
    pub goals: RefVec<'i, Cell>,
    /// The walls of each cell, row by row from the south, west to east in a row.
    pub walls: RefVec<'i, CellWalls>,
    /// A flag for each post, `true` where the maze lacks it, as the solver contract orders them
    /// (`mm_api::post_index`); none in a run recorded before, when every post stood.
    #[since = "w1.1"]
    #[default = Default::default()]
    pub absent_posts: RefVec<'i, bool>,
    /// The generated maze this is, which its id gives again; none for a maze from a file, an edited one, or in a run
    /// recorded before.
    #[since = "w1.2"]
    #[default = None]
    pub id: Option<GeneratedMaze>,
}

/// A generated maze by its id's parts ([`crate::maze_id::MazeId`]): `g1-16x16-2026` is generator 1, 16 × 16 cells,
/// seed 2026.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Eq, Clone, Copy))]
pub struct GeneratedMaze {
    /// The generator version.
    pub generator: u16,
    /// Cells from west to east.
    pub width: u8,
    /// Cells from south to north.
    pub height: u8,
    /// The seed the generator starts from.
    pub seed: u64,
}

/// How a CAD file's numbers are read.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = u4)]
pub enum CadUnits {
    /// Millimetres or metres, from the model's size.
    Auto,
    Millimeters,
    Meters,
}

/// The robot profile a run drives.
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Clone))]
pub struct Robot<'i> {
    pub name: &'i str,
    /// The CAD file the chassis comes from, as the profile names it; none for the built-in chassis.
    pub cad_file: Option<&'i str>,
    pub cad_units: CadUnits,
    pub mass: Mass,
    /// Tyre-floor friction before the tyres break away.
    pub mu_static: Ratio,
    /// Tyre-floor friction while they slide.
    pub mu_kinetic: Ratio,
    pub rolling_resistance: Ratio,
    /// A suction fan's downforce.
    pub downforce: Force,
    pub motor_force_max: Force,
    pub wheel_speed_max: Speed,
    /// What the robot sounds like; none in a run recorded before, which sounds as [`Acoustics::default`].
    #[since = "w2.1"]
    #[default = None]
    pub acoustics: Option<Acoustics>,
}

/// What a robot sounds like: its drivetrain's gears, its motor drive's PWM, its fan and buzzer, and a level for
/// each source of sound.
///
/// A robot profile's `[acoustics]` table sets it, each number named with its unit (`wheel_radius_m`, `pwm_hz`); a
/// value left out takes its default, given by each field. A level is a gain on the source's own loudness: 1 is the
/// default mix, 0 mutes the source.
#[derive_shrink_wrap(
    borrowed,
    owned,
    derive(Debug, PartialEq, Clone, Copy, serde::Serialize, serde::Deserialize)
)]
#[serde(default)]
pub struct Acoustics {
    /// The drive wheels' radius: 12 mm.
    #[serde(rename = "wheel_radius_m")]
    pub wheel_radius: Length<Radius>,
    /// Teeth of the pinion on the motor shaft: 9.
    pub pinion_teeth: u16,
    /// Teeth of the spur gear on the wheel: 40. The gears' ratio is spur over pinion teeth.
    pub spur_teeth: u16,
    /// The motor drive's PWM frequency: 10 kHz.
    #[serde(rename = "pwm_hz")]
    pub pwm: Rate,
    /// The suction fan's blades: 7. Only a robot with downforce has a fan.
    pub fan_blades: u8,
    /// The suction fan's turns a second: 500, which is 30 000 rpm.
    #[serde(rename = "fan_hz")]
    pub fan: Rate,
    /// The buzzer's tone: 4 kHz.
    #[serde(rename = "buzzer_hz")]
    pub buzzer: Rate,
    /// The gear whine of each motor, louder with the motor's current: 1.
    pub motor_level: Ratio,
    /// The PWM tone, louder at a higher duty: 1.
    pub pwm_level: Ratio,
    /// The fan's blade-pass whine and its air: 1.
    pub fan_level: Ratio,
    /// The tyres' scrub while they slide: 1.
    pub scrub_level: Ratio,
    /// The knock of a wall contact, louder at a faster impact: 1.
    pub knock_level: Ratio,
    /// The buzzer's beeps at the run's start, each goal arrival and its end: 1.
    pub buzzer_level: Ratio,
}

impl Default for Acoustics {
    fn default() -> Self {
        let one = Ratio::bounded(1.0);
        Self {
            wheel_radius: Length::bounded(0.012),
            pinion_teeth: 9,
            spur_teeth: 40,
            pwm: Rate::bounded(10_000.0),
            fan_blades: 7,
            fan: Rate::bounded(500.0),
            buzzer: Rate::bounded(4_000.0),
            motor_level: one,
            pwm_level: one,
            fan_level: one,
            scrub_level: one,
            knock_level: one,
            buzzer_level: one,
        }
    }
}

/// A point of the robot's body frame, seen from above: x forward, y to the left.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, Default, PartialEq, Clone, Copy))]
pub struct BodyPoint {
    pub x: BodyAxis,
    pub y: BodyAxis,
}

/// A triangle of the chassis seen from above, as the maze view draws it.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Clone, Copy))]
pub struct Triangle {
    pub corners: [BodyPoint; 3],
    /// The mean height of its corners, which orders the triangles from below to above.
    pub height: BodyAxis,
    /// The light it reflects, 0.25 to 1.
    pub shade: Ratio,
}

/// The robot's CAD model: its size, mass distribution, collision hull and the triangles the maze view draws.
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Clone))]
pub struct Cad<'i> {
    /// The file it was read from.
    pub source_name: &'i str,
    /// The triangles of the mesh read.
    pub triangle_count: u32,
    pub length: Length<BodyLength>,
    pub width: Length<Width>,
    pub height: Length<Height>,
    pub volume: Volume,
    /// The centre of mass from the centre of the footprint: forward, left, up.
    pub com_offset: [BodyAxis; 3],
    /// The yaw moment of inertia per unit of mass.
    pub unit_yaw_inertia: Area,
    /// The convex hull of the footprint, counter-clockwise, which collides with walls.
    pub footprint_hull: RefVec<'i, BodyPoint>,
    /// The chassis seen from above, back to front.
    pub projected: RefVec<'i, Triangle>,
}

/// What a run did: its setup by name, how it ended and its peaks.
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Clone))]
pub struct Summary<'i> {
    pub algorithm_name: &'i str,
    pub robot_name: &'i str,
    pub maze_name: &'i str,
    pub mass: Grams,
    pub mu_static: Ratio,
    pub mu_kinetic: Ratio,
    pub sensor_rate: Rate,
    pub goal_reached: bool,
    /// When the robot first reached a goal.
    pub first_goal_time: Option<Time>,
    /// The solver ended the run.
    pub solver_completed: bool,
    pub total_sim_time: Time,
    pub total_distance: Length<PathLength>,
    pub peak_speed: Speed,
    /// The highest lateral acceleration, in standard gravities.
    pub peak_lateral_g: Gravities,
    pub peak_slip_angle: Degrees,
    /// The share of the moving steps the tyres slid in.
    pub slip_fraction: Ratio,
    /// Wall contacts begun.
    pub collision_count: u32,
    pub sensor_ticks: u64,
}

/// The drive mode of a solver's command: which of its fields hold.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = u4)]
pub enum DriveMode {
    /// Steer toward a heading at a speed.
    Vector,
    /// A speed and a yaw rate.
    Twist,
    /// Each wheel's speed.
    Wheels,
    /// Brake to a stop.
    Stop,
}

impl DriveMode {
    /// The drive mode of `command`.
    pub fn of(command: &mm_api::Command) -> Self {
        match command {
            mm_api::Command::Vector { .. } => Self::Vector,
            mm_api::Command::Twist { .. } => Self::Twist,
            mm_api::Command::Wheels { .. } => Self::Wheels,
            mm_api::Command::Stop => Self::Stop,
            mm_api::Command::Unknown(n) => Self::Unknown(*n),
        }
    }
}

/// One of the solver's settings as a run used it: its name and its value as text (`true`, `Fast`, `0.7 m/s`).
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Eq, Clone))]
pub struct SolverSetting<'i> {
    pub name: &'i str,
    pub value: &'i str,
}

/// The solver's settings a run used, in the order the solver declares them; none for a solver without settings.
#[derive_shrink_wrap(owned, derive(Debug, PartialEq, Eq, Clone))]
pub struct SolverSettings<'i> {
    pub settings: RefVec<'i, SolverSetting<'i>>,
}

/// Why a run ended.
#[derive_shrink_wrap(borrowed, owned, derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = u4)]
pub enum RunEnd {
    /// The solver stopped the robot.
    SolverStopped,
    /// The run reached its time limit.
    TimeLimit,
    /// The run was stopped before either.
    Stopped,
}

/// `value` as a quantity of its type; a NaN, which no recorded value may be, as the error naming `field`.
fn number<U, P>(
    field: &'static str,
    value: f32,
) -> Result<Fixed<U, P, f32, Unbounded>, ConvertError> {
    // the field and the value say all the bound's error would
    Fixed::try_new(value).ok().ok_or(ConvertError {
        field,
        value: value.into(),
    })
}

/// `value` as a cell side or index of the contract; past 255 as the error naming `field`.
fn side(field: &'static str, value: u32) -> Result<u8, ConvertError> {
    u8::try_from(value).ok().ok_or(ConvertError {
        field,
        value: value.into(),
    })
}

/// The cell at column and row `(col, row)`.
fn cell(field: &'static str, (col, row): (u32, u32)) -> Result<Cell, ConvertError> {
    Ok(Cell {
        col: side(field, col)?,
        row: side(field, row)?,
    })
}

impl MazeOwned {
    /// The record of `maze`.
    ///
    /// # Errors
    ///
    /// A side or a cell past the contract's 255, or a length that is not a number.
    pub fn of(maze: &maze::Maze) -> Result<Self, ConvertError> {
        let walls = maze
            .cells
            .iter()
            .map(|&bits| CellWalls {
                north: bits & WALL_NORTH != 0,
                east: bits & WALL_EAST != 0,
                south: bits & WALL_SOUTH != 0,
                west: bits & WALL_WEST != 0,
            })
            .collect();
        Ok(Self {
            name: maze.name.clone(),
            width: side("maze width", maze.width)?,
            height: side("maze height", maze.height)?,
            cell_size: number("cell size", maze.cell_size_m)?,
            wall_thickness: number("wall thickness", maze.wall_thickness_m)?,
            start: cell("start cell", maze.start)?,
            goals: maze
                .goals
                .iter()
                .map(|&g| cell("goal cell", g))
                .collect::<Result<_, _>>()?,
            walls,
            absent_posts: crate::contract::absent_posts(maze),
            id: maze.id.map(generated).transpose()?,
        })
    }

    /// The maze it records.
    pub fn to_maze(&self) -> maze::Maze {
        let bit = |on: bool, b: u8| if on { b } else { 0 };
        maze::Maze {
            name: self.name.clone(),
            width: self.width.into(),
            height: self.height.into(),
            cell_size_m: self.cell_size.get(),
            wall_thickness_m: self.wall_thickness.get(),
            start: (self.start.col.into(), self.start.row.into()),
            goals: self
                .goals
                .iter()
                .map(|g| (g.col.into(), g.row.into()))
                .collect(),
            cells: self
                .walls
                .iter()
                .map(|w| {
                    bit(w.north, WALL_NORTH)
                        | bit(w.east, WALL_EAST)
                        | bit(w.south, WALL_SOUTH)
                        | bit(w.west, WALL_WEST)
                })
                .collect(),
            absent_posts: (0..=u32::from(self.height))
                .flat_map(|row| (0..=u32::from(self.width)).map(move |col| (col, row)))
                .zip(&self.absent_posts)
                .filter_map(|(post, &absent)| absent.then_some(post))
                .collect(),
            // an id of a generator this build lacks names no maze it makes: the walls are the maze
            id: self.id.and_then(|g| {
                MazeId::from_parts(g.generator.into(), g.width.into(), g.height.into(), g.seed).ok()
            }),
        }
    }
}

/// The record of maze id `id`.
fn generated(id: MazeId) -> Result<GeneratedMaze, ConvertError> {
    Ok(GeneratedMaze {
        generator: u16::try_from(id.generator()).ok().ok_or(ConvertError {
            field: "maze generator",
            value: id.generator().into(),
        })?,
        width: side("maze width", id.width())?,
        height: side("maze height", id.height())?,
        seed: id.seed(),
    })
}

impl From<cad::CadUnits> for CadUnits {
    fn from(units: cad::CadUnits) -> Self {
        match units {
            cad::CadUnits::Auto => Self::Auto,
            cad::CadUnits::Millimeters => Self::Millimeters,
            cad::CadUnits::Meters => Self::Meters,
        }
    }
}

impl RobotOwned {
    /// The record of `robot`.
    pub fn of(robot: &RobotProfile) -> Self {
        Self {
            name: robot.name.clone(),
            cad_file: robot.cad_file.clone(),
            cad_units: robot.cad_units.into(),
            mass: robot.mass,
            mu_static: robot.mu_static,
            mu_kinetic: robot.mu_kinetic,
            rolling_resistance: robot.rolling_resistance,
            downforce: robot.downforce,
            motor_force_max: robot.motor_force_max,
            wheel_speed_max: robot.wheel_speed_max,
            acoustics: Some(robot.acoustics),
        }
    }

    /// The robot profile it records: the default acoustics where the run recorded none.
    pub fn to_profile(&self) -> RobotProfile {
        RobotProfile {
            name: self.name.clone(),
            cad_file: self.cad_file.clone(),
            cad_units: self.cad_units.into(),
            mass: self.mass,
            mu_static: self.mu_static,
            mu_kinetic: self.mu_kinetic,
            rolling_resistance: self.rolling_resistance,
            downforce: self.downforce,
            motor_force_max: self.motor_force_max,
            wheel_speed_max: self.wheel_speed_max,
            acoustics: self.acoustics.unwrap_or_default(),
        }
    }
}

impl From<CadUnits> for cad::CadUnits {
    fn from(units: CadUnits) -> Self {
        match units {
            CadUnits::Millimeters => Self::Millimeters,
            CadUnits::Meters => Self::Meters,
            // a newer writer's units read as this build reads a model of unknown units: from its size
            CadUnits::Auto | CadUnits::Unknown(_) => Self::Auto,
        }
    }
}

/// `[x, y]` as a point of the body frame.
fn body_point(field: &'static str, [x, y]: [f32; 2]) -> Result<BodyPoint, ConvertError> {
    Ok(BodyPoint {
        x: number(field, x)?,
        y: number(field, y)?,
    })
}

impl CadOwned {
    /// The record of `cad`.
    ///
    /// # Errors
    ///
    /// A value that is not a number, or more triangles than a `u32` counts.
    pub fn of(cad: &CadModel) -> Result<Self, ConvertError> {
        let [cx, cy, cz] = cad.com_offset_m;
        let projected = cad
            .projected_tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.pts;
                Ok(Triangle {
                    corners: [
                        body_point("CAD triangle", a)?,
                        body_point("CAD triangle", b)?,
                        body_point("CAD triangle", c)?,
                    ],
                    height: number("CAD triangle height", t.z_avg)?,
                    shade: number("CAD triangle shade", t.shade)?,
                })
            })
            .collect::<Result<_, ConvertError>>()?;
        Ok(Self {
            source_name: cad.source_name.clone(),
            triangle_count: u32::try_from(cad.triangle_count).ok().ok_or(ConvertError {
                field: "CAD triangle count",
                value: cad.triangle_count as f64,
            })?,
            length: number("CAD length", cad.length_m)?,
            width: number("CAD width", cad.width_m)?,
            height: number("CAD height", cad.height_m)?,
            volume: number("CAD volume", cad.volume_m3)?,
            com_offset: [
                number("centre of mass", cx)?,
                number("centre of mass", cy)?,
                number("centre of mass", cz)?,
            ],
            unit_yaw_inertia: number("unit yaw inertia", cad.unit_izz_m2)?,
            footprint_hull: cad
                .footprint_hull
                .iter()
                .map(|&p| body_point("footprint hull", p))
                .collect::<Result<_, _>>()?,
            projected,
        })
    }

    /// The CAD model it records.
    pub fn to_cad(&self) -> CadModel {
        let xy = |p: &BodyPoint| [p.x.get(), p.y.get()];
        let [cx, cy, cz] = self.com_offset;
        CadModel {
            source_name: self.source_name.clone(),
            triangle_count: self.triangle_count as usize,
            length_m: self.length.get(),
            width_m: self.width.get(),
            height_m: self.height.get(),
            volume_m3: self.volume.get(),
            com_offset_m: [cx.get(), cy.get(), cz.get()],
            unit_izz_m2: self.unit_yaw_inertia.get(),
            footprint_hull: self.footprint_hull.iter().map(xy).collect(),
            projected_tris: self
                .projected
                .iter()
                .map(|t| ProjectedTri2D {
                    pts: t.corners.each_ref().map(xy),
                    z_avg: t.height.get(),
                    shade: t.shade.get(),
                })
                .collect(),
        }
    }
}

impl SolverSettingsOwned {
    /// The record of the settings `values`.
    pub fn of(values: &[SettingValue]) -> Self {
        Self {
            settings: values
                .iter()
                .map(|v| SolverSettingOwned {
                    name: v.name.clone(),
                    value: v.value.clone(),
                })
                .collect(),
        }
    }

    /// The settings it records.
    pub fn to_values(&self) -> Vec<SettingValue> {
        self.settings
            .iter()
            .map(|s| SettingValue {
                name: s.name.clone(),
                value: s.value.clone(),
            })
            .collect()
    }
}

impl SummaryOwned {
    /// The record of `summary`.
    ///
    /// # Errors
    ///
    /// A value that is not a number.
    pub fn of(summary: &crate::sim::RunSummary) -> Result<Self, ConvertError> {
        let s = summary;
        Ok(Self {
            algorithm_name: s.algorithm_name.clone(),
            robot_name: s.robot_name.clone(),
            maze_name: s.maze_name.clone(),
            mass: number("mass", s.mass_g)?,
            mu_static: number("static friction", s.mu_static)?,
            mu_kinetic: number("kinetic friction", s.mu_kinetic)?,
            sensor_rate: number("sensor rate", s.sensor_hz)?,
            goal_reached: s.goal_reached,
            first_goal_time: s
                .first_goal_time_s
                .map(|t| number("first goal time", t))
                .transpose()?,
            solver_completed: s.solver_completed,
            total_sim_time: number("simulated time", s.total_sim_time_s)?,
            total_distance: number("distance", s.total_distance_m)?,
            peak_speed: number("peak speed", s.peak_speed_mps)?,
            peak_lateral_g: number("peak lateral g", s.peak_lateral_g)?,
            peak_slip_angle: number("peak slip angle", s.peak_slip_angle_deg)?,
            slip_fraction: number("slip fraction", s.slip_fraction)?,
            collision_count: s.collision_count,
            sensor_ticks: s.sensor_ticks,
        })
    }

    /// The summary it records.
    pub fn to_summary(&self) -> crate::sim::RunSummary {
        crate::sim::RunSummary {
            algorithm_name: self.algorithm_name.clone(),
            robot_name: self.robot_name.clone(),
            maze_name: self.maze_name.clone(),
            mass_g: self.mass.get(),
            mu_static: self.mu_static.get(),
            mu_kinetic: self.mu_kinetic.get(),
            sensor_hz: self.sensor_rate.get(),
            goal_reached: self.goal_reached,
            first_goal_time_s: self.first_goal_time.map(Fixed::get),
            solver_completed: self.solver_completed,
            total_sim_time_s: self.total_sim_time.get(),
            total_distance_m: self.total_distance.get(),
            peak_speed_mps: self.peak_speed.get(),
            peak_lateral_g: self.peak_lateral_g.get(),
            peak_slip_angle_deg: self.peak_slip_angle.get(),
            slip_fraction: self.slip_fraction.get(),
            collision_count: self.collision_count,
            sensor_ticks: self.sensor_ticks,
            // the run's settings are a record of their own, [SolverSettings]
            solver_settings: vec![],
        }
    }
}
