//! The simulator's engine: CAD import, maze, sensors, cornering physics, the simulation session, the solver client and the 2D renderer.

pub mod cad;
pub mod contract;
pub mod maze;
pub mod observe;
pub mod physics;
pub mod quantity;
pub mod record;
pub mod render2d;
pub mod sensor;
pub mod sim;
pub mod solver;

// SOURCE_BUNDLE and SOURCE_API_HASH: the API bundle of this crate's wire types (`record`) made from its source, every
// definition in-line, which a recorded run carries so a reader decodes its records without this crate
ww_api::source_bundle!();

use std::path::{Path, PathBuf};

/// Locate the `simulation/` repository root relative to the running executable or CWD
/// so built-in assets (`assets/mazes`, `assets/models`, `examples`, `sdk`) are always found.
pub fn find_simulation_root() -> PathBuf {
    let mut candidates = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        candidates.push(cwd.clone());
        candidates.push(cwd.join("simulation"));
        if let Some(p) = cwd.parent() {
            candidates.push(p.to_path_buf());
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        let mut cur: Option<&Path> = exe.parent();
        while let Some(d) = cur {
            candidates.push(d.to_path_buf());
            cur = d.parent();
        }
    }

    for c in candidates {
        if c.join("sdk").join("c").join("micromouse_api.h").exists() {
            return c;
        }
    }
    PathBuf::from(".")
}

#[cfg(test)]
mod tests {
    use crate::cad::{
        CadModel, CadUnits, encode_binary_stl, encode_obj, generate_parametric_mouse_tris,
    };
    use crate::maze::Maze;
    use crate::physics::{
        Drive, PhysicsState, RobotProfile, motor_yaw_accel_max, step_vehicle_physics,
    };
    use crate::quantity::{
        Acceleration, Angle, Force, Length, Mass, Position, Ratio, Speed, Time, YawRate,
    };
    use crate::sim::{SimSettings, SimulationSession};
    use crate::solver::{BUILTIN_DEMO_NAME, SolverLink};
    use exact_units::Fixed;

    #[test]
    fn test_cad_stl_and_obj_roundtrip() {
        let tris = generate_parametric_mouse_tris(96.0, 76.0, 30.0, true);
        let stl_bytes = encode_binary_stl("test_mouse", &tris);
        let parsed_stl = crate::cad::parse_stl(&stl_bytes).expect("parse binary STL");
        let model_stl =
            CadModel::from_triangles("test.stl".into(), &parsed_stl, CadUnits::Auto).unwrap();
        assert!((model_stl.length_m - 0.096).abs() < 0.002);
        assert!((model_stl.width_m - 0.076).abs() < 0.002);
        assert!((model_stl.height_m - 0.030).abs() < 0.002);
        assert!(model_stl.footprint_hull.len() >= 4);

        let obj_str = encode_obj("test_mouse_obj", &tris);
        let parsed_obj = crate::cad::parse_obj(obj_str.as_bytes()).expect("parse OBJ");
        let model_obj =
            CadModel::from_triangles("test.obj".into(), &parsed_obj, CadUnits::Auto).unwrap();
        assert!((model_obj.length_m - model_stl.length_m).abs() < 1e-4);
    }

    #[test]
    fn test_maze_file_with_inconsistent_grid_is_rejected() {
        let dir = std::env::temp_dir().join(format!("mm_core_maze_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        let mut short_cells = Maze::empty_enclosed(4, 4);
        short_cells.cells.truncate(3);
        let mut start_outside = Maze::empty_enclosed(4, 4);
        start_outside.start = (9, 0);
        let mut zero_width = Maze::empty_enclosed(4, 4);
        zero_width.width = 0;
        let mut five_goals = Maze::empty_enclosed(4, 4);
        five_goals.goals = vec![(0, 1), (1, 1), (2, 1), (3, 1), (3, 2)];
        let wider_than_a_u8 = Maze::empty_enclosed(256, 1);

        for (name, maze) in [
            ("short_cells", short_cells),
            ("start_outside", start_outside),
            ("zero_width", zero_width),
            ("five_goals", five_goals),
            ("wider_than_a_u8", wider_than_a_u8),
        ] {
            let path = dir.join(format!("{name}.json"));
            std::fs::write(&path, serde_json::to_string(&maze).unwrap()).unwrap();
            assert!(
                Maze::load_from_path(&path).is_err(),
                "{name} must be rejected on load"
            );
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn test_maze_ascii_roundtrip_and_solvability() {
        let m = Maze::generate_solvable(16, 16, 42);
        let path = m.shortest_path().expect("generated maze must be solvable");
        assert!(path.len() >= 14);
        let ascii = m.to_ascii();
        let m2 = Maze::from_ascii(&ascii, "roundtrip").expect("parse ASCII maze");
        assert_eq!(m.width, m2.width);
        assert_eq!(m.height, m2.height);
        assert_eq!(m.cells, m2.cells);
        assert_eq!(m.start, m2.start);
    }

    #[test]
    fn test_cornering_traction_breakaway_physics() {
        // Open 8x8 arena (only perimeter walls) so we isolate pure tire cornering physics
        let maze = Maze::empty_enclosed(8, 8);
        let cad = CadModel::default_classic_chassis();

        // Cornering at 1.05 m/s with 20 deg steering (~0.75 G lateral centripetal load):
        // High-grip mouse (mu_s = 1.35) holds static grip; low-grip heavy mouse (mu_s = 0.42) breaks traction!
        let cmd = Drive::Vector {
            steer: Angle::bounded(20.0f32.to_radians()),
            speed: Speed::bounded(1.05),
            accel: Acceleration::bounded(4.5),
        };

        // 1. High-traction featherweight racer (60g, mu_s = 1.35, mu_k = 1.05)
        let grip_mouse = RobotProfile {
            mass: Mass::bounded(0.060),
            mu_static: Ratio::bounded(1.35),
            mu_kinetic: Ratio::bounded(1.05),
            ..RobotProfile::default()
        };
        let start = Position::bounded(0.72);
        let mut s_grip = PhysicsState::new_at_pose(start, start, Angle::bounded(0.0));
        s_grip.vx = Fixed::of(1.05);

        // 2. Heavy low-traction prototype (180g, mu_s = 0.42, mu_k = 0.28)
        let slick_mouse = RobotProfile {
            mass: Mass::bounded(0.180),
            mu_static: Ratio::bounded(0.42),
            mu_kinetic: Ratio::bounded(0.28),
            ..RobotProfile::default()
        };
        let mut s_slick = PhysicsState::new_at_pose(start, start, Angle::bounded(0.0));
        s_slick.vx = Fixed::of(1.05);

        let mut grip_slipped = 0;
        let mut slick_slipped = 0;
        let dt = Time::bounded(0.001);
        for _ in 0..450 {
            step_vehicle_physics(&mut s_grip, &grip_mouse, &cad, &maze, &cmd, dt);
            step_vehicle_physics(&mut s_slick, &slick_mouse, &cad, &maze, &cmd, dt);
            if s_grip.is_slipping {
                grip_slipped += 1;
            }
            if s_slick.is_slipping {
                slick_slipped += 1;
            }
        }

        // Heavy low-grip mouse must slip significantly more and achieve less heading change
        assert!(
            slick_slipped > grip_slipped + 100,
            "Expected low-grip heavy mouse to break traction ({slick_slipped} vs {grip_slipped})"
        );
        assert!(s_slick.slip_angle.get().abs() > 5.0);
    }

    #[test]
    fn the_yaw_acceleration_limit_follows_motor_force_track_and_inertia() {
        let yaw_accel = |force_n: f32, track_m: f32, izz_kgm2: f32| {
            motor_yaw_accel_max(Force::bounded(force_n), Length::bounded(track_m), izz_kgm2).get()
        };
        // 1.35 N across a 63.6 mm track is a couple of 0.0429 N m; over 1.133e-4 kg m² that is 378.9 rad/s².
        let classic = yaw_accel(1.35, 0.0636, 1.133e-4);
        assert!((classic - 378.9).abs() < 0.5, "{classic} rad/s²");
        assert!((yaw_accel(2.7, 0.0636, 1.133e-4) - 2.0 * classic).abs() < 0.5);
        assert!((yaw_accel(1.35, 0.1272, 1.133e-4) - 2.0 * classic).abs() < 0.5);
        assert!((yaw_accel(1.35, 0.0636, 2.266e-4) - 0.5 * classic).abs() < 0.5);
    }

    #[test]
    fn a_spin_reaches_its_yaw_rate_sooner_than_the_old_58_rad_per_s2_cap_allowed() {
        let maze = Maze::empty_enclosed(8, 8);
        let cad = CadModel::default_classic_chassis();
        let profile = RobotProfile::default();
        let start = Position::bounded(0.72);
        let mut state = PhysicsState::new_at_pose(start, start, Angle::bounded(0.0));
        let target_rad_per_s = 10.0;
        let cmd = Drive::Twist {
            speed: Speed::bounded(0.0),
            yaw_rate: YawRate::bounded(target_rad_per_s),
            accel: Acceleration::bounded(5.0),
        };
        let dt = Time::bounded(0.001);
        let mut steps = 0u32;
        while state.omega.get() < 0.9 * target_rad_per_s && steps < 1000 {
            step_vehicle_physics(&mut state, &profile, &cad, &maze, &cmd, dt);
            steps += 1;
        }
        // At 58 rad/s² reaching 9 rad/s takes at least 155 ms.
        let old_cap_ms = 0.9 * target_rad_per_s / 58.0 * 1000.0;
        let reached_ms = steps as f32;
        assert!(
            reached_ms < 0.6 * old_cap_ms,
            "9 rad/s after {reached_ms} ms; the old cap needed {old_cap_ms} ms"
        );
        assert!(!state.is_slipping, "a spin on the spot keeps its grip");
    }

    #[test]
    fn a_robot_profile_reads_as_before_and_refuses_nan() {
        let text = "name = \"Mouse\"\nmass_kg = 0.095\nmu_static = 0.85\nmu_kinetic = 0.6\ndownforce_n = 0\n";
        let profile: RobotProfile = toml::from_str(text).unwrap();
        assert_eq!(profile.mass.get(), 0.095);
        assert_eq!(profile.downforce.get(), 0.0);
        assert_eq!(profile.wheel_speed_max.get(), 3.5);
        let nan = text.replace("mass_kg = 0.095", "mass_kg = nan");
        let err = toml::from_str::<RobotProfile>(&nan)
            .unwrap_err()
            .to_string();
        assert!(err.contains("NaN"), "{err}");
    }

    #[test]
    fn a_physics_rate_that_is_no_number_is_refused() {
        let settings = SimSettings {
            physics_hz: f32::NAN,
            ..SimSettings::default()
        };
        let solver = SolverLink::builtin_demo().unwrap();
        // the solver's step period is a whole number of physics steps: NaN too
        let refused = SimulationSession::new(
            Maze::generate_solvable(8, 8, 7),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            settings,
            solver,
        );
        assert!(matches!(
            refused,
            Err(crate::solver::SolverError::Convert(_))
        ));
    }

    /// Turns on the spot forever: a run that only the time limit ends.
    struct Spinner;

    impl micromouse_sdk::MicromouseSolver for Spinner {
        fn name(&self) -> &'static str {
            "Spinner"
        }

        fn init(&mut self, _config: &mm_api::ConfigOwned) -> Result<(), mm_api::SolverFault> {
            Ok(())
        }

        fn step(
            &mut self,
            _frame: &mm_api::SensorFrame,
        ) -> Result<mm_api::ReplyOwned, mm_api::SolverFault> {
            Ok(mm_api::ReplyOwned {
                command: mm_api::Command::Twist {
                    speed: mm_api::Speed::bounded(0),
                    yaw_rate: mm_api::YawRate::bounded(1_000_000),
                    accel: mm_api::Acceleration::bounded(1_000),
                },
                status: String::new(),
            })
        }
    }

    #[test]
    fn the_solver_ticks_every_twentieth_physics_step_for_a_whole_run() {
        let settings = SimSettings {
            max_time_s: 150.0,
            ..SimSettings::default()
        };
        let mut sim = SimulationSession::new(
            Maze::empty_enclosed(4, 4),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            settings,
            SolverLink::in_process(Spinner).unwrap(),
        )
        .unwrap();
        for step in 1..=150_000u64 {
            sim.advance_by(0.001).unwrap();
            // the tick before step n + 1 fires at n = 0, 20, 40, ...
            assert_eq!(sim.sensor_ticks, (step - 1) / 20 + 1, "after step {step}");
        }
        assert!(sim.is_finished());
    }

    #[test]
    fn test_builtin_demo_controller_drives_and_polls() {
        let maze = Maze::generate_solvable(8, 8, 7);
        let robot = RobotProfile::default();
        let cad = CadModel::default_classic_chassis();
        let settings = SimSettings {
            max_time_s: 45.0,
            ..SimSettings::default()
        };

        let solver = SolverLink::builtin_demo().unwrap();
        let mut sim = SimulationSession::new(maze, robot, cad, settings, solver).unwrap();
        sim.advance_by(10.0).unwrap();
        let summary = sim.summary();
        assert_eq!(summary.algorithm_name, BUILTIN_DEMO_NAME);
        assert!(
            summary.sensor_ticks >= 490,
            "Expected ~50 Hz solver polling"
        );
        assert!(
            summary.total_distance_m > 0.5,
            "Demo controller should drive the robot"
        );
    }
}
