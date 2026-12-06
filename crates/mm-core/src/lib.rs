//! The simulator's engine: CAD import, maze, sensors, cornering physics, the simulation session, the solver client and the 2D renderer.

pub mod cad;
pub mod contract;
pub mod maze;
pub mod maze_id;
pub mod observe;
pub mod physics;
pub mod quantity;
pub mod record;
pub mod render2d;
pub mod sensor;
pub mod sim;
pub mod solver;

// SOURCE_BUNDLE and SOURCE_API_HASH: the API bundle of this crate's wire types (`record`) made from its source, every
// definition in-line, which a recorded run carries so a reader decodes its records without this crate; SOURCE_WIRE:
// the wire version `[package.metadata.wire_weaver]` declares, which each recorded track of the records states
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
    use crate::maze::{CardinalDir, Maze};
    use crate::physics::{Drive, PhysicsState, RobotProfile, step_vehicle_physics};
    use crate::quantity::{
        Acceleration, Angle, Force, Mass, Position, Ratio, Speed, Time, YawRate,
    };
    use crate::record::{Acoustics, RobotOwned};
    use crate::sim::{SimSettings, SimulationSession};
    use crate::solver::{BUILTIN_DEMO_NAME, SolverLink};
    use exact_units::Fixed;

    /// A `width` by `height` arena with its outer walls and no post that no wall meets.
    pub(crate) fn open_arena(width: u32, height: u32) -> Maze {
        let mut maze = Maze::empty_enclosed(width, height);
        maze.absent_posts = (1..width)
            .flat_map(|col| (1..height).map(move |row| (col, row)))
            .filter(|&(col, row)| !maze.post_meets_wall(col, row))
            .collect();
        maze
    }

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
        let mut absent_post_on_a_wall = Maze::empty_enclosed(4, 4);
        absent_post_on_a_wall.absent_posts = vec![(1, 0)];

        for (name, maze) in [
            ("short_cells", short_cells),
            ("start_outside", start_outside),
            ("zero_width", zero_width),
            ("five_goals", five_goals),
            ("wider_than_a_u8", wider_than_a_u8),
            ("absent_post_on_a_wall", absent_post_on_a_wall),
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
    fn every_post_stands_unless_the_maze_says_it_does_not() {
        let apec = Maze::load_from_path(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../assets/mazes/apec_classic_16x16.maze"),
        )
        .unwrap();
        assert!(
            apec.post_exists(8, 8),
            "APEC's file draws the goal's centre post"
        );
        assert_eq!(apec.absent_posts, []);
        let generated = Maze::generate_solvable(16, 16, 2026);
        assert!(
            generated.post_exists(8, 8),
            "a maze with no file has every post"
        );
        let json = r#"{"name":"open","width":2,"height":2,"cell_size_m":0.18,"wall_thickness_m":0.012,
            "start":[0,0],"goals":[[1,1]],"cells":[12,6,9,3]}"#;
        let open: Maze = serde_json::from_str(json).unwrap();
        assert!(
            open.post_exists(1, 1),
            "a JSON maze without absent posts has every post"
        );

        // the goal's centre post left out: a space where the `+` stands, in the wall line of post row 8
        let centre_line = 2 + 2 * 8;
        let ascii: String = apec
            .to_ascii()
            .lines()
            .enumerate()
            .map(|(i, line)| {
                line.chars()
                    .enumerate()
                    .map(|(j, c)| if (i, j) == (centre_line, 32) { ' ' } else { c })
                    .collect::<String>()
            })
            .collect::<Vec<_>>()
            .join("\n");
        let lacking = Maze::from_ascii(&ascii, "lacking").unwrap();
        assert_eq!(lacking.absent_posts, vec![(8, 8)]);
        assert_eq!(lacking.cells, apec.cells);
        let again = Maze::from_ascii(&lacking.to_ascii(), "again").unwrap();
        assert_eq!(
            again.absent_posts,
            vec![(8, 8)],
            "ASCII keeps the absent post"
        );
        let json_again: Maze =
            serde_json::from_str(&serde_json::to_string(&lacking).unwrap()).unwrap();
        assert_eq!(json_again.absent_posts, vec![(8, 8)], "JSON keeps it");

        let at_centre = |maze: &Maze| {
            let p = 8.0 * maze.cell_size_m;
            maze.local_obstacles(8, 8, 1).iter().any(|r| {
                r.max_x - r.min_x < 0.02
                    && r.max_y - r.min_y < 0.02
                    && (r.min_x + r.max_x - 2.0 * p).abs() < 1e-4
                    && (r.min_y + r.max_y - 2.0 * p).abs() < 1e-4
            })
        };
        assert!(at_centre(&apec), "the physics and sensors meet the post");
        assert!(!at_centre(&lacking), "they pass where it is absent");

        let record = crate::record::MazeOwned::of(&lacking).unwrap();
        assert_eq!(record.to_maze(), lacking, "the tape keeps it");
        let mut walled = lacking.clone();
        walled.set_wall(7, 7, CardinalDir::North, true);
        assert!(
            walled.post_exists(8, 8),
            "a new wall puts back the posts at its ends"
        );
    }

    #[test]
    fn the_solver_gets_a_flag_for_each_post() {
        let mut lacking = Maze::load_from_path(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../assets/mazes/apec_classic_16x16.maze"),
        )
        .unwrap();
        lacking.absent_posts = vec![(8, 8)];
        lacking.validate().unwrap();
        let config = crate::contract::config(
            &lacking,
            &RobotProfile::default(),
            &CadModel::default_classic_chassis(),
            &SimSettings::default(),
        )
        .unwrap();
        let flagged: Vec<usize> = (0..config.absent_posts.len())
            .filter(|&i| config.absent_posts.get(i) == Some(&true))
            .collect();
        assert_eq!(
            flagged,
            [mm_api::post_index(16, 8, 8)],
            "the solver is told"
        );
        assert_eq!(config.absent_posts.len(), 17 * 17, "a flag for each post");
        let arena = open_arena(8, 8);
        let config = crate::contract::config(
            &arena,
            &RobotProfile::default(),
            &CadModel::default_classic_chassis(),
            &SimSettings::default(),
        )
        .unwrap();
        let absent = config.absent_posts.iter().filter(|&&a| a).count();
        assert_eq!(
            absent,
            arena.absent_posts.len(),
            "an open arena has no limit"
        );
    }

    #[test]
    fn test_cornering_traction_breakaway_physics() {
        // an open arena, outer walls only, so the tyres alone decide the cornering
        let maze = open_arena(8, 8);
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

    /// The classic mouse after one physics step of `cmd` from going straight ahead at `vx_mps`: its forward and yaw
    /// acceleration.
    fn one_step(profile: &RobotProfile, vx_mps: f32, cmd: &Drive) -> (f32, f32) {
        let maze = open_arena(8, 8);
        let cad = CadModel::default_classic_chassis();
        let start = Position::bounded(0.72);
        let mut state = PhysicsState::new_at_pose(start, start, Angle::bounded(0.0));
        state.vx = Fixed::of(vx_mps);
        let dt = 0.001;
        step_vehicle_physics(&mut state, profile, &cad, &maze, cmd, Time::bounded(dt));
        assert!(!state.is_slipping, "the tyres keep their grip");
        (state.ax.get(), state.omega.get() / dt)
    }

    /// The yaw acceleration a force of `force_n` at either wheel, forward at one and back at the other, gives the
    /// classic chassis: the couple `force_n * track` over the yaw inertia.
    fn couple_yaw_accel(profile: &RobotProfile, force_n: f32) -> f32 {
        let cad = CadModel::default_classic_chassis();
        force_n * profile.wheel_track(&cad).get() / cad.yaw_inertia_kgm2(profile.mass.get())
    }

    fn twist(speed_mps: f32, yaw_rate: f32, accel: f32) -> Drive {
        Drive::Twist {
            speed: Speed::bounded(speed_mps),
            yaw_rate: YawRate::bounded(yaw_rate),
            accel: Acceleration::bounded(accel),
        }
    }

    #[test]
    fn the_yaw_acceleration_limit_follows_motor_force_track_and_inertia() {
        // a spin from rest that asks for more than the motors give, with no cap from the command
        let classic = RobotProfile::default();
        let (_, yaw_accel) = one_step(&classic, 0.0, &twist(0.0, 28.0, 100.0));
        let expected = couple_yaw_accel(&classic, 0.5 * classic.motor_force_max.get());
        assert!(
            (yaw_accel - expected).abs() < 0.01 * expected,
            "{yaw_accel} rad/s², the couple of half the motor force at each wheel gives {expected} rad/s²"
        );
        let weak = RobotProfile {
            motor_force_max: Force::bounded(0.5 * classic.motor_force_max.get()),
            ..classic
        };
        let (_, weak_accel) = one_step(&weak, 0.0, &twist(0.0, 28.0, 100.0));
        assert!((weak_accel - 0.5 * expected).abs() < 0.01 * expected);
    }

    #[test]
    fn a_turn_while_speeding_up_takes_its_share_of_the_motors_first() {
        // motors weaker than the grip, so that they and not the tyres limit the classic mouse
        let classic = RobotProfile {
            motor_force_max: Force::bounded(0.6),
            ..RobotProfile::default()
        };
        let mass = classic.mass.get();
        let wheel_n = 0.5 * classic.motor_force_max.get();
        // flat out ahead: both wheels at their motor's force
        let (straight_accel, _) = one_step(&classic, 0.5, &twist(3.0, 0.0, 100.0));
        assert!(
            (straight_accel - 2.0 * wheel_n / mass).abs() < 0.02 * straight_accel,
            "{straight_accel} m/s²"
        );
        // flat out ahead while turning: the right wheel saturates; the turn gets all it asks, 4 rad/s over the yaw
        // servo's 25 ms, and the speed what is left of the right wheel's force
        let (accel, yaw_accel) = one_step(&classic, 0.5, &twist(3.0, 4.0, 100.0));
        assert!(
            (yaw_accel - 160.0).abs() < 0.5,
            "the turn takes its share first: {yaw_accel} rad/s²"
        );
        let turn_n = 160.0 / couple_yaw_accel(&classic, 1.0);
        let expected = 2.0 * (wheel_n - turn_n) / mass;
        assert!(
            (accel - expected).abs() < 0.02 * expected,
            "{accel} m/s², the wheels' force less the turn's gives {expected} m/s²"
        );
        assert!(accel < 0.8 * straight_accel);
    }

    #[test]
    fn the_commands_accel_caps_each_wheels_rim_and_the_turn_comes_first() {
        let classic = RobotProfile::default();
        let cad = CadModel::default_classic_chassis();
        let half_track = 0.5 * classic.wheel_track(&cad).get();
        let accel_cap = 5.0;
        // 1 rad/s over the yaw servo's 25 ms is 40 rad/s², which moves each rim by 40 * track / 2
        let (accel, yaw_accel) = one_step(&classic, 0.5, &twist(3.0, 1.0, accel_cap));
        assert!((yaw_accel - 40.0).abs() < 0.2, "{yaw_accel} rad/s²");
        // the rolling resistance's share of the force speeds the body up too
        let roll = classic.rolling_resistance.get() * 9.80665;
        let expected = accel_cap - 40.0 * half_track + roll;
        assert!(
            (accel - expected).abs() < 0.02,
            "{accel} m/s², the right rim at the cap gives {expected} m/s²"
        );
        // a turn that wants more than the rims give takes it all: no speeding up, the yaw at 2 * accel / track
        let (accel, yaw_accel) = one_step(&classic, 0.5, &twist(3.0, 10.0, accel_cap));
        assert!(
            (yaw_accel - accel_cap / half_track).abs() < 0.5,
            "{yaw_accel} rad/s²"
        );
        assert!((accel - roll).abs() < 0.02, "{accel} m/s²");
    }

    #[test]
    fn a_spin_reaches_its_yaw_rate_sooner_than_the_old_58_rad_per_s2_cap_allowed() {
        let maze = open_arena(8, 8);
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
    fn a_profile_without_acoustics_sounds_as_the_defaults_and_its_table_sets_them() {
        let text = "name = \"Mouse\"\nmass_kg = 0.095\nmu_static = 0.85\nmu_kinetic = 0.6\n";
        let plain: RobotProfile = toml::from_str(text).unwrap();
        assert_eq!(plain.acoustics, Acoustics::default());
        let tuned =
            format!("{text}[acoustics]\npinion_teeth = 12\npwm_hz = 20000\nfan_level = 0\n");
        let tuned: RobotProfile = toml::from_str(&tuned).unwrap();
        assert_eq!(tuned.acoustics.pinion_teeth, 12);
        assert_eq!(tuned.acoustics.pwm.get(), 20_000.0);
        assert_eq!(tuned.acoustics.fan_level.get(), 0.0);
        assert_eq!(tuned.acoustics.spur_teeth, Acoustics::default().spur_teeth);
        assert_eq!(tuned.acoustics.wheel_radius.get(), 0.012);
    }

    #[test]
    fn a_robot_record_gives_its_profile_back_and_an_old_one_the_default_acoustics() {
        let mut profile = RobotProfile::default();
        profile.acoustics.fan_blades = 5;
        let record = RobotOwned::of(&profile);
        assert_eq!(record.to_profile(), profile);
        let old = RobotOwned {
            acoustics: None,
            ..record
        };
        assert_eq!(old.to_profile().acoustics, Acoustics::default());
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
        for step in 1..150_000u64 {
            sim.advance_by(0.001).unwrap();
            // the ticks at n = 0, 20, 40, ...: one due at the end of step n is taken in it
            assert_eq!(sim.sensor_ticks, step / 20 + 1, "after step {step}");
        }
        sim.advance_by(0.001).unwrap();
        assert!(sim.is_finished());
        assert_eq!(sim.sensor_ticks, 7_500, "none after the run's last step");
    }

    #[test]
    fn frames_of_a_sixtieth_of_a_second_run_the_time_asked() {
        let mut sim = SimulationSession::new(
            Maze::empty_enclosed(4, 4),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            SimSettings::default(),
            SolverLink::in_process(Spinner).unwrap(),
        )
        .unwrap();
        for _ in 0..600 {
            sim.advance_by(1.0 / 60.0).unwrap();
        }
        // 10 s at 1 kHz: frames of 16 and 17 steps, never 17 each
        assert_eq!(sim.physics_steps(), 10_000);
        assert!((sim.sim_time_s - 10.0).abs() < 1e-3, "{} s", sim.sim_time_s);
        sim.advance_steps(3, None).unwrap();
        assert_eq!(sim.physics_steps(), 10_003, "whole steps exactly");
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
