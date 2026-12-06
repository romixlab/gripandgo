//! The C contract of `sdk/c/micromouse_api.h`, ABI version 4: `#[repr(C)]` mirrors of its types, and their
//! conversions from and to the `wire_weaver` contract (`mm_api`). The integers are the same on both sides.

use mm_api::{
    Acceleration, Angle, Cell, Command, ConfigOwned, GOALS_MAX, POSTS_MAX, Phase, ReplyOwned,
    STATUS_LEN_MAX, SensorFrame, SolverFault, Speed, YawRate,
};

/// `MM_ABI_VERSION`: what `mm_abi_version` must return.
pub const MM_ABI_VERSION: u32 = 4;
/// `MM_OK`: `mm_init` accepts the run.
pub const MM_OK: i32 = 0;

/// `MmSettingKind`: what a setting holds, and its field's C type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingKind {
    Bool,
    Count,
    Choice,
    Length,
    Speed,
    Accel,
    Angle,
    YawRate,
    Period,
    Ratio,
}

impl SettingKind {
    /// The unit a field of this kind names last, as fields do (`top_speed_um_per_s`): the setting's name leaves it
    /// out, its type names the unit.
    pub(crate) fn unit_suffix(self) -> Option<&'static str> {
        match self {
            Self::Bool | Self::Count | Self::Choice => None,
            Self::Length => Some("_um"),
            Self::Speed => Some("_um_per_s"),
            Self::Accel => Some("_mm_per_s2"),
            Self::Angle => Some("_urad"),
            Self::YawRate => Some("_urad_per_s"),
            Self::Period => Some("_us"),
            Self::Ratio => Some("_permille"),
        }
    }

    /// The kind `MmSetting::kind` names, `None` for a number the header has no kind for.
    pub fn of(kind: u32) -> Option<Self> {
        [
            Self::Bool,
            Self::Count,
            Self::Choice,
            Self::Length,
            Self::Speed,
            Self::Accel,
            Self::Angle,
            Self::YawRate,
            Self::Period,
            Self::Ratio,
        ]
        .get(usize::try_from(kind).ok()?)
        .copied()
    }

    /// The bytes of the field: 1 for `bool` and `uint8_t`, else 4 (`int32_t`).
    pub fn size(self) -> usize {
        match self {
            Self::Bool | Self::Choice => 1,
            _ => 4,
        }
    }
}

/// `MM_SETTING_CHOICES_MAX`: the most choices a CHOICE setting has.
pub const MM_SETTING_CHOICES_MAX: usize = 255;

/// `MmSetting`
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmSetting {
    pub name: *const std::ffi::c_char,
    pub doc: *const std::ffi::c_char,
    pub kind: u32,
    pub offset: u32,
    pub min: i32,
    pub max: i32,
    pub choices: *const *const std::ffi::c_char,
}

/// `MmSettings`
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmSettings {
    pub values: *mut std::ffi::c_void,
    pub size_bytes: u32,
    pub count: u32,
    pub settings: *const MmSetting,
}

/// `MmCell`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MmCell {
    pub col: u8,
    pub row: u8,
}

/// `MM_POST_FLAG_BYTES_MAX`: the bytes of [`MmConfig::absent_posts`], a bit a post.
pub const MM_POST_FLAG_BYTES_MAX: usize = POSTS_MAX / 8;

/// `MmRobot`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmRobot {
    pub length_um: i32,
    pub width_um: i32,
    pub wheel_track_um: i32,
    pub wheelbase_um: i32,
    pub mass_mg: u32,
    pub mu_static_milli: u16,
    pub mu_kinetic_milli: u16,
    pub motor_force_max_mn: u32,
    pub yaw_inertia_g_mm2: u32,
    pub downforce_mn: u32,
}

/// `MmConfig`
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmConfig {
    pub maze_width: u8,
    pub maze_height: u8,
    pub goal_count: u8,
    pub start: MmCell,
    pub goals: [MmCell; GOALS_MAX],
    pub cell_size_um: i32,
    pub wall_thickness_um: i32,
    pub step_period_us: u32,
    pub robot: MmRobot,
    pub absent_posts: [u8; MM_POST_FLAG_BYTES_MAX],
}

/// `MmRanges`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmRanges {
    pub front_um: i32,
    pub front_left_um: i32,
    pub front_right_um: i32,
    pub left_um: i32,
    pub right_um: i32,
}

/// `MmWalls`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmWalls {
    pub front: u8,
    pub left: u8,
    pub right: u8,
    pub front_left: u8,
    pub front_right: u8,
}

/// `MmImu`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmImu {
    pub yaw_urad: i32,
    pub yaw_rate_urad_per_s: i32,
    pub accel_long_mm_per_s2: i32,
    pub accel_lat_mm_per_s2: i32,
}

/// `MmOdometry`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmOdometry {
    pub left_um: i32,
    pub right_um: i32,
    pub forward_speed_um_per_s: i32,
    pub lateral_speed_um_per_s: i32,
    pub x_um: i32,
    pub y_um: i32,
    pub cell: MmCell,
}

/// `MmSensorFrame`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct MmSensorFrame {
    pub tick: u32,
    pub time_us: u64,
    pub ranges: MmRanges,
    pub walls: MmWalls,
    pub slipping: u8,
    pub wall_contact: u8,
    pub in_goal: u8,
    pub imu: MmImu,
    pub odometry: MmOdometry,
}

/// `MmDriveMode` values of [`MmCommand::mode`].
pub const MM_DRIVE_VECTOR: u32 = 0;
pub const MM_DRIVE_TWIST: u32 = 1;
pub const MM_DRIVE_WHEELS: u32 = 2;
pub const MM_DRIVE_STOP: u32 = 3;

/// `MmCommand`
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmCommand {
    pub mode: u32,
    pub steer_urad: i32,
    pub speed_um_per_s: i32,
    pub yaw_rate_urad_per_s: i32,
    pub left_um_per_s: i32,
    pub right_um_per_s: i32,
    pub accel_mm_per_s2: i32,
    pub status: [u8; STATUS_LEN_MAX + 1],
}

fn cell(c: Cell) -> MmCell {
    MmCell {
        col: c.col,
        row: c.row,
    }
}

impl MmConfig {
    /// The C setup of a run.
    ///
    /// # Errors
    ///
    /// [`SolverFault::Unsupported`] for more goals than the C contract holds, or post flags that are not one a post.
    pub fn from_config(c: &ConfigOwned) -> Result<Self, SolverFault> {
        let mut goals = [MmCell::default(); GOALS_MAX];
        let goal_count = u8::try_from(c.goals.len())
            .ok()
            .filter(|&n| usize::from(n) <= GOALS_MAX)
            .ok_or(SolverFault::Unsupported)?;
        for (slot, &goal) in goals.iter_mut().zip(&c.goals) {
            *slot = cell(goal);
        }
        let posts = (usize::from(c.maze_width) + 1) * (usize::from(c.maze_height) + 1);
        if !c.absent_posts.is_empty() && c.absent_posts.len() != posts {
            return Err(SolverFault::Unsupported);
        }
        let mut absent_posts = [0u8; MM_POST_FLAG_BYTES_MAX];
        for (i, _) in c
            .absent_posts
            .iter()
            .enumerate()
            .filter(|&(_, &absent)| absent)
        {
            if let Some(byte) = absent_posts.get_mut(i / 8) {
                *byte |= 1 << (i % 8);
            }
        }
        Ok(Self {
            maze_width: c.maze_width,
            maze_height: c.maze_height,
            goal_count,
            start: cell(c.start),
            goals,
            cell_size_um: c.cell_size.get(),
            wall_thickness_um: c.wall_thickness.get(),
            step_period_us: c.step_period.get(),
            robot: MmRobot {
                length_um: c.robot.length.get(),
                width_um: c.robot.width.get(),
                wheel_track_um: c.robot.wheel_track.get(),
                wheelbase_um: c.robot.wheelbase.get(),
                mass_mg: c.robot.mass.get(),
                mu_static_milli: c.robot.mu_static.get(),
                mu_kinetic_milli: c.robot.mu_kinetic.get(),
                motor_force_max_mn: c.robot.motor_force_max.get(),
                yaw_inertia_g_mm2: c.robot.yaw_inertia.get(),
                downforce_mn: c.robot.downforce.get(),
            },
            absent_posts,
        })
    }
}

impl From<&SensorFrame> for MmSensorFrame {
    fn from(f: &SensorFrame) -> Self {
        let (r, w, i, o) = (&f.ranges, &f.walls, &f.imu, &f.odometry);
        Self {
            tick: f.tick,
            time_us: f.time.get(),
            ranges: MmRanges {
                front_um: r.front.get(),
                front_left_um: r.front_left.get(),
                front_right_um: r.front_right.get(),
                left_um: r.left.get(),
                right_um: r.right.get(),
            },
            walls: MmWalls {
                front: w.front.into(),
                left: w.left.into(),
                right: w.right.into(),
                front_left: w.front_left.into(),
                front_right: w.front_right.into(),
            },
            slipping: f.slipping.into(),
            wall_contact: f.wall_contact.into(),
            in_goal: f.in_goal.into(),
            imu: MmImu {
                yaw_urad: i.yaw.get(),
                yaw_rate_urad_per_s: i.yaw_rate.get(),
                accel_long_mm_per_s2: i.accel_long.get(),
                accel_lat_mm_per_s2: i.accel_lat.get(),
            },
            odometry: MmOdometry {
                left_um: o.left.get(),
                right_um: o.right.get(),
                forward_speed_um_per_s: o.forward_speed.get(),
                lateral_speed_um_per_s: o.lateral_speed.get(),
                x_um: o.x.raw(),
                y_um: o.y.raw(),
                cell: cell(o.cell),
            },
        }
    }
}

impl MmCommand {
    /// The solver's C answer as the contract's reply.
    ///
    /// # Errors
    ///
    /// [`SolverFault::BadAnswer`] for a drive mode that doesn't exist, or a status that isn't NUL-terminated UTF-8.
    pub fn to_reply(&self) -> Result<ReplyOwned, SolverFault> {
        let accel = Acceleration::bounded(self.accel_mm_per_s2);
        let command = match self.mode {
            MM_DRIVE_VECTOR => Command::Vector {
                steer: Angle::bounded(self.steer_urad),
                speed: Speed::bounded(self.speed_um_per_s),
                accel,
            },
            MM_DRIVE_TWIST => Command::Twist {
                speed: Speed::bounded(self.speed_um_per_s),
                yaw_rate: YawRate::bounded(self.yaw_rate_urad_per_s),
                accel,
            },
            MM_DRIVE_WHEELS => Command::Wheels {
                left: Speed::bounded(self.left_um_per_s),
                right: Speed::bounded(self.right_um_per_s),
                accel,
            },
            MM_DRIVE_STOP => Command::Stop,
            _ => return Err(SolverFault::BadAnswer),
        };
        // no NUL in the array, or bytes that aren't UTF-8: the answer breaks the contract
        let Ok(Ok(status)) =
            std::ffi::CStr::from_bytes_until_nul(&self.status).map(std::ffi::CStr::to_str)
        else {
            return Err(SolverFault::BadAnswer);
        };
        Ok(ReplyOwned {
            command,
            status: status.to_owned(),
        })
    }
}

/// The phase of `mm_phase`'s answer; `None` for a value that isn't an `MmPhase`.
pub fn phase(value: u32) -> Option<Phase> {
    Some(match value {
        0 => Phase::Idle,
        1 => Phase::Exploring,
        2 => Phase::Returning,
        3 => Phase::SpeedRun,
        4 => Phase::Done,
        _ => return None,
    })
}

/// The cell of `mm_target`'s answer.
pub fn target(c: MmCell) -> Cell {
    Cell {
        col: c.col,
        row: c.row,
    }
}
