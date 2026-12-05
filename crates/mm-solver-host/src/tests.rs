use super::abi::*;
use super::*;
use std::fmt::Write;
use std::mem::{offset_of, size_of};
use std::process::Command;

/// Each struct's size and each field's offset, as `(C expression, Rust value)`.
fn layout() -> Vec<(String, usize)> {
    macro_rules! fields {
        ($out:ident, $t:ident: $($f:ident),*) => {{
            $out.push((format!("sizeof({})", stringify!($t)), size_of::<$t>()));
            $($out.push((
                format!("offsetof({}, {})", stringify!($t), stringify!($f)),
                offset_of!($t, $f),
            ));)*
        }};
    }
    let mut out = Vec::new();
    fields!(out, MmCell: col, row);
    fields!(out, MmRobot: length_um, width_um, wheel_track_um, wheelbase_um, mass_mg, mu_static_milli, mu_kinetic_milli,
        motor_force_max_mn, yaw_inertia_g_mm2);
    fields!(out, MmConfig: maze_width, maze_height, goal_count, start, goals, cell_size_um, wall_thickness_um,
        step_period_us, robot);
    fields!(out, MmRanges: front_um, front_left_um, front_right_um, left_um, right_um);
    fields!(out, MmWalls: front, left, right, front_left, front_right);
    fields!(out, MmImu: yaw_urad, yaw_rate_urad_per_s, accel_long_mm_per_s2, accel_lat_mm_per_s2);
    fields!(out, MmOdometry: left_um, right_um, forward_speed_um_per_s, lateral_speed_um_per_s, x_um, y_um, cell);
    fields!(out, MmSensorFrame: tick, time_us, ranges, walls, slipping, wall_contact, in_goal, imu, odometry);
    fields!(out, MmCommand: mode, steer_urad, speed_um_per_s, yaw_rate_urad_per_s, left_um_per_s, right_um_per_s,
        accel_mm_per_s2, status);
    out
}

#[test]
fn rust_mirror_matches_the_c_header() {
    let header_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../sdk/c");
    let dir = std::env::temp_dir().join(format!("mm_abi_check_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let layout = layout();
    let mut program = String::from(
        "#include \"micromouse_api.h\"\n#include <stddef.h>\n#include <stdio.h>\nint main(void) {\n",
    );
    for (expr, _) in &layout {
        writeln!(program, "    printf(\"%zu\\n\", (size_t){expr});").unwrap();
    }
    writeln!(program, "    printf(\"%u %u %u\\n\", MM_ABI_VERSION, MM_GOALS_MAX, MM_STATUS_LEN_MAX);\n    return 0;\n}}").unwrap();
    let src = dir.join("abi.c");
    let bin = dir.join("abi");
    std::fs::write(&src, program).unwrap();
    let built = Command::new("gcc")
        .args(["-std=c11", "-Wall", "-Werror", "-I"])
        .arg(&header_dir)
        .arg(&src)
        .arg("-o")
        .arg(&bin)
        .status()
        .unwrap();
    assert!(built.success(), "gcc failed on micromouse_api.h");
    let out = String::from_utf8(Command::new(&bin).output().unwrap().stdout).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    let mut lines = out.lines();
    for (expr, rust) in &layout {
        assert_eq!(
            lines.next().unwrap().parse::<usize>().unwrap(),
            *rust,
            "{expr}"
        );
    }
    assert_eq!(
        lines.next().unwrap(),
        format!(
            "{MM_ABI_VERSION} {} {}",
            mm_api::GOALS_MAX,
            mm_api::STATUS_LEN_MAX
        )
    );
}

fn command(mode: u32, status: &[u8]) -> MmCommand {
    let mut c = MmCommand {
        mode,
        steer_urad: 1,
        speed_um_per_s: 2,
        yaw_rate_urad_per_s: 3,
        left_um_per_s: 4,
        right_um_per_s: 5,
        accel_mm_per_s2: 6,
        status: [0; mm_api::STATUS_LEN_MAX + 1],
    };
    c.status
        .get_mut(..status.len())
        .unwrap()
        .copy_from_slice(status);
    c
}

#[test]
fn a_c_answer_becomes_the_reply_or_a_fault() {
    let reply = command(MM_DRIVE_TWIST, "Turn \u{2192}".as_bytes())
        .to_reply()
        .unwrap();
    assert_eq!(reply.status, "Turn \u{2192}");
    assert!(matches!(
        reply.command,
        mm_api::Command::Twist { speed, yaw_rate, accel }
            if speed.get() == 2 && yaw_rate.get() == 3 && accel.get() == 6
    ));
    assert_eq!(
        command(MM_DRIVE_STOP, b"").to_reply().unwrap().command,
        mm_api::Command::Stop
    );
    assert_eq!(
        command(9, b"").to_reply(),
        Err(mm_api::SolverFault::BadAnswer)
    );
    // a status cut inside a character, as the v1 helper did
    assert_eq!(
        command(MM_DRIVE_STOP, &[b'a', 0xE2, 0x86]).to_reply(),
        Err(mm_api::SolverFault::BadAnswer)
    );
    // no terminating NUL
    assert_eq!(
        command(MM_DRIVE_STOP, &[b'x'; mm_api::STATUS_LEN_MAX + 1]).to_reply(),
        Err(mm_api::SolverFault::BadAnswer)
    );
}

/// `mm_set_status` cuts a long status at a character boundary, so the host takes it.
#[test]
fn c_status_helper_cuts_at_a_character_boundary() {
    let header_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../sdk/c");
    let dir = std::env::temp_dir().join(format!("mm_status_check_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // 62 ASCII bytes, then a 3-byte arrow: the cut at 63 falls inside it
    let msg = format!("{}\u{2192}", "a".repeat(62));
    let program = format!(
        "#include \"micromouse_api.h\"\n#include <stdio.h>\nint main(void) {{\n    MmCommand c = mm_cmd_stop(\"{msg}\");\n    fwrite(&c, sizeof c, 1, stdout);\n    return 0;\n}}\n"
    );
    let src = dir.join("status.c");
    let bin = dir.join("status");
    std::fs::write(&src, program).unwrap();
    let built = Command::new("gcc")
        .args(["-std=c11", "-Wall", "-Werror", "-I"])
        .arg(&header_dir)
        .arg(&src)
        .arg("-o")
        .arg(&bin)
        .status()
        .unwrap();
    assert!(built.success());
    let bytes = Command::new(&bin).output().unwrap().stdout;
    std::fs::remove_dir_all(&dir).unwrap();
    assert_eq!(bytes.len(), size_of::<MmCommand>());
    let status: Vec<u8> = bytes
        .iter()
        .skip(offset_of!(MmCommand, status))
        .copied()
        .collect();
    let mut c = command(MM_DRIVE_STOP, b"");
    c.status.copy_from_slice(&status);
    assert_eq!(c.to_reply().unwrap().status, "a".repeat(62));
}

#[test]
fn host_arguments() {
    let args = |list: &[&str]| {
        list.iter()
            .map(std::ffi::OsString::from)
            .collect::<Vec<_>>()
    };
    assert!(Invocation::from_args(args(&["mmsim", "run"])).is_none());
    assert!(Invocation::from_args(args(&["mmsim"])).is_none());
    let invocation =
        Invocation::from_args(args(&["mmsim", SUBCOMMAND, "lib.so", "--socket", "s.sock"]))
            .unwrap()
            .unwrap();
    assert_eq!(invocation.library, std::path::PathBuf::from("lib.so"));
    let mut again = vec![std::ffi::OsString::from("mmsim")];
    again.extend(invocation.args());
    assert_eq!(Invocation::from_args(again).unwrap().unwrap(), invocation);
    assert!(matches!(
        Invocation::from_args(args(&["mmsim", SUBCOMMAND, "lib.so"])),
        Some(Err(HostError::Usage))
    ));
}

#[test]
fn a_library_without_the_contract_is_refused() {
    assert!(matches!(
        CSolver::load(std::path::Path::new("/nonexistent/libsolver.so")),
        Err(LoadError::Open(_))
    ));
    // libm opens, but exports no solver
    assert!(matches!(
        CSolver::load(std::path::Path::new("libm.so.6")),
        Err(LoadError::Missing("mm_abi_version"))
    ));
}
