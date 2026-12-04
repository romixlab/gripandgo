//! Cross-language C-ABI compatible SDK for Micromouse maze-solving algorithms.
//!
//! All `#[repr(C)]` types in this crate match `sdk/c/micromouse_api.h` byte-for-byte
//! so C, C++, and Rust algorithms share one deterministic simulation interface.

pub const MM_ABI_VERSION: u32 = 1;

#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MmDriveMode {
    Vector = 0,
    Twist = 1,
    Wheels = 2,
    StopSolved = 3,
}

impl MmDriveMode {
    pub fn from_u32(v: u32) -> Self {
        match v {
            0 => Self::Vector,
            1 => Self::Twist,
            2 => Self::Wheels,
            _ => Self::StopSolved,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmConfig {
    pub maze_width: u32,
    pub maze_height: u32,
    pub cell_size_m: f32,
    pub wall_thickness_m: f32,
    pub sensor_hz: f32,

    pub mouse_length_m: f32,
    pub mouse_width_m: f32,
    pub wheel_track_m: f32,
    pub wheelbase_m: f32,
    pub mass_kg: f32,
    pub mu_static: f32,
    pub mu_kinetic: f32,

    pub start_col: u32,
    pub start_row: u32,
    pub num_goals: u32,
    pub goal_cols: [u32; 4],
    pub goal_rows: [u32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmSensorReading {
    pub tick: u64,
    pub time_s: f32,
    pub dt_s: f32,

    pub front_m: f32,
    pub front_left_m: f32,
    pub front_right_m: f32,
    pub left_m: f32,
    pub right_m: f32,

    pub wall_front: u8,
    pub wall_left: u8,
    pub wall_right: u8,
    pub wall_front_left: u8,
    pub wall_front_right: u8,
    pub is_slipping: u8,
    pub wall_contact: u8,
    pub goal_reached: u8,

    pub gyro_yaw_rad: f32,
    pub gyro_yaw_rate_rps: f32,
    pub accel_long_mps2: f32,
    pub accel_lat_mps2: f32,
    pub forward_speed_mps: f32,
    pub lateral_speed_mps: f32,
    pub encoder_left_dist_m: f32,
    pub encoder_right_dist_m: f32,

    pub pose_x_m: f32,
    pub pose_y_m: f32,
    pub current_col: u32,
    pub current_row: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MmCommand {
    pub mode: u32,
    pub steer_angle_deg: f32,
    pub target_speed_mps: f32,
    pub angular_vel_dps: f32,
    pub left_speed_mps: f32,
    pub right_speed_mps: f32,
    pub max_accel_mps2: f32,
    pub status_text: [u8; 64],
}

impl Default for MmCommand {
    fn default() -> Self {
        Self {
            mode: MmDriveMode::Twist as u32,
            steer_angle_deg: 0.0,
            target_speed_mps: 0.0,
            angular_vel_dps: 0.0,
            left_speed_mps: 0.0,
            right_speed_mps: 0.0,
            max_accel_mps2: 4.0,
            status_text: [0u8; 64],
        }
    }
}

impl MmCommand {
    pub fn with_status(mut self, status: &str) -> Self {
        self.status_text = [0u8; 64];
        // The last byte stays 0 so C readers always find the terminator.
        for (dst, &src) in self.status_text.iter_mut().take(63).zip(status.as_bytes()) {
            *dst = src;
        }
        self
    }

    pub fn status_str(&self) -> &str {
        let text = match self.status_text.iter().position(|&b| b == 0) {
            Some(end) => self.status_text.split_at(end).0,
            None => &self.status_text,
        };
        core::str::from_utf8(text).unwrap_or("")
    }

    /// Accelerate along `steer_angle_deg` (relative to heading, +left / -right)
    /// toward `target_speed_mps` with max acceleration `max_accel_mps2`.
    pub fn vector(
        steer_angle_deg: f32,
        target_speed_mps: f32,
        max_accel_mps2: f32,
        status: &str,
    ) -> Self {
        Self {
            mode: MmDriveMode::Vector as u32,
            steer_angle_deg,
            target_speed_mps,
            max_accel_mps2,
            ..Self::default()
        }
        .with_status(status)
    }

    /// Drive with chassis forward velocity `target_speed_mps` and angular yaw rate `angular_vel_dps`.
    pub fn twist(
        target_speed_mps: f32,
        angular_vel_dps: f32,
        max_accel_mps2: f32,
        status: &str,
    ) -> Self {
        Self {
            mode: MmDriveMode::Twist as u32,
            target_speed_mps,
            angular_vel_dps,
            max_accel_mps2,
            ..Self::default()
        }
        .with_status(status)
    }

    /// Drive left and right wheels independently in m/s.
    pub fn wheels(
        left_speed_mps: f32,
        right_speed_mps: f32,
        max_accel_mps2: f32,
        status: &str,
    ) -> Self {
        Self {
            mode: MmDriveMode::Wheels as u32,
            left_speed_mps,
            right_speed_mps,
            max_accel_mps2,
            ..Self::default()
        }
        .with_status(status)
    }

    /// Brake to a stop and mark the run complete.
    pub fn stop_solved(status: &str) -> Self {
        Self {
            mode: MmDriveMode::StopSolved as u32,
            max_accel_mps2: 8.0,
            ..Self::default()
        }
        .with_status(status)
    }
}

/// Trait implemented by Rust Micromouse solver plugins.
pub trait MicromouseSolver: Send {
    /// Static null-terminated C string name (`b"My Solver\0"`).
    fn c_name(&self) -> &'static [u8] {
        b"Rust Micromouse Solver\0"
    }

    fn init(&mut self, config: &MmConfig);
    fn step(&mut self, sensors: &MmSensorReading) -> MmCommand;
}

/// Macro to export a `MicromouseSolver` implementation as a C-ABI `cdylib`.
#[macro_export]
macro_rules! export_solver {
    ($constructor:expr) => {
        static SOLVER_INSTANCE: ::std::sync::Mutex<Option<Box<dyn $crate::MicromouseSolver>>> =
            ::std::sync::Mutex::new(None);

        #[no_mangle]
        pub extern "C" fn mm_abi_version() -> u32 {
            $crate::MM_ABI_VERSION
        }

        #[no_mangle]
        pub extern "C" fn mm_algorithm_name() -> *const ::std::ffi::c_char {
            let mut guard = SOLVER_INSTANCE.lock().unwrap();
            if guard.is_none() {
                *guard = Some(Box::new($constructor));
            }
            let bytes = guard.as_ref().unwrap().c_name();
            bytes.as_ptr() as *const ::std::ffi::c_char
        }

        /// # Safety
        ///
        /// `config` is null or points to a valid `MmConfig` for the duration of the call.
        #[no_mangle]
        pub unsafe extern "C" fn mm_init(config: *const $crate::MmConfig) {
            let mut solver = Box::new($constructor);
            if !config.is_null() {
                // SAFETY: not null, and the caller guarantees it points to a valid MmConfig.
                let cfg_ref = unsafe { &*config };
                solver.init(cfg_ref);
            }
            let mut guard = SOLVER_INSTANCE.lock().unwrap();
            *guard = Some(solver);
        }

        /// # Safety
        ///
        /// `sensors` is null or points to a valid `MmSensorReading` for the duration of the call.
        #[no_mangle]
        pub unsafe extern "C" fn mm_step(
            sensors: *const $crate::MmSensorReading,
        ) -> $crate::MmCommand {
            if sensors.is_null() {
                return $crate::MmCommand::stop_solved("Null sensor ptr");
            }
            // SAFETY: not null, and the caller guarantees it points to a valid MmSensorReading.
            let sensor_ref = unsafe { &*sensors };
            let mut guard = SOLVER_INSTANCE.lock().unwrap();
            if let Some(solver) = guard.as_mut() {
                solver.step(sensor_ref)
            } else {
                $crate::MmCommand::stop_solved("Solver uninitialized")
            }
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::Command;

    #[test]
    fn verify_c_and_rust_abi_sizes_match() {
        let manifest_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let c_header_dir = manifest_dir.parent().unwrap().join("c");
        let tmp_c = std::env::temp_dir().join("mm_abi_check.c");
        let tmp_bin = std::env::temp_dir().join("mm_abi_check_bin");

        let code = r#"
#include "micromouse_api.h"
#include <stdio.h>
int main(void) {
    printf("%zu %zu %zu\n", sizeof(MmConfig), sizeof(MmSensorReading), sizeof(MmCommand));
    return 0;
}
"#;
        std::fs::write(&tmp_c, code).unwrap();
        let status = Command::new("gcc")
            .arg("-I")
            .arg(&c_header_dir)
            .arg(&tmp_c)
            .arg("-o")
            .arg(&tmp_bin)
            .status()
            .unwrap();
        assert!(status.success(), "gcc failed on micromouse_api.h");

        let out = Command::new(&tmp_bin).output().unwrap();
        let txt = String::from_utf8(out.stdout).unwrap();
        let sizes: Vec<usize> = txt
            .split_whitespace()
            .map(|s| s.parse::<usize>().unwrap())
            .collect();
        let [config_size, sensor_size, command_size] = sizes[..] else {
            panic!("expected 3 sizes from the C program, got {sizes:?}");
        };
        assert_eq!(
            config_size,
            core::mem::size_of::<MmConfig>(),
            "MmConfig size mismatch"
        );
        assert_eq!(
            sensor_size,
            core::mem::size_of::<MmSensorReading>(),
            "MmSensorReading size mismatch"
        );
        assert_eq!(
            command_size,
            core::mem::size_of::<MmCommand>(),
            "MmCommand size mismatch"
        );
    }
}
